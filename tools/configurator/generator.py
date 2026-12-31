"""DM-MC02 工程配置、导出与构建。正常使用不需要访问网络，也不启动 CubeMX。"""

import argparse
import hashlib
import json
import os
import shutil
import stat
import subprocess
import sys
import tempfile
import threading
from pathlib import Path

from jinja2 import Environment, FileSystemLoader, StrictUndefined

if __package__:
    from .geometry import wheel_rows
    from .validation import HERE, MANIFEST, MODULES, validate
else:  # 直接运行 generator.py
    from geometry import wheel_rows
    from validation import HERE, MANIFEST, MODULES, validate

ROOT = HERE.parents[1]
GENERATED = Path("User_File/3_Generated")
CONFIG = Path("project_config.json")
TASK = Path("User_File/4_Task")
TEMPLATES = ("app_modules.cmake", "app_config.h", "app_generated.c")
MANAGED = tuple(GENERATED / file for file in TEMPLATES) + (CONFIG,)
# 新工程按白名单复制固件底座。底层目录只做文件复制，不读取或改写配置内容。
BASE_DIRS = ("cmake", "Core", "Drivers", "Middlewares", "USB_DEVICE", "User_Config", "User_File")
BASE_FILES = ("CMakeLists.txt", "CMakePresets.json", "STM32H723xG_flash.ld",
              "startup_stm32h723xx.s", "Visual_Framework.ioc", ".gitignore", ".gitattributes", "README.md")
EXCLUDED = {".git", ".idea", ".vscode", ".venv", "build", "out", "__pycache__", ".cache"}
LOCK = threading.Lock()


class ConfigError(ValueError):
    """给页面显示可定位的输入或文件错误。"""


def read_config(path):
    if path.stat().st_size > 1024 * 1024:
        raise ConfigError("配置文件超过 1 MiB")
    return json.loads(path.read_text(encoding="utf-8-sig"))


def example_config():
    """独立保存三轴示例，避免更改根工程配置后丢失预设。"""
    return _checked(read_config(HERE / "examples/Three_Axis.json"))["config"]


def _checked(config):
    report = validate(config)
    if not report["ok"]:
        raise ConfigError("\n".join(report["errors"]))
    return report


def _compiled_modules(enabled):
    # Pure 附带可手动调用的库。源文件参与编译不会打开对应的上电任务。
    return set(enabled).union(*(MODULES[k].get("libraries", []) for k in enabled))


def render(config):
    """返回相对文件名和 UTF-8 字节串。先校验并完整渲染，再允许落盘。"""
    report = _checked(config)
    config = report["config"]
    enabled = report["enabled"]
    motors = config["motors"]
    env = Environment(loader=FileSystemLoader(HERE / "templates", encoding="utf-8"),
                      undefined=StrictUndefined, trim_blocks=True, lstrip_blocks=True,
                      keep_trailing_newline=True)
    env.filters["cf"] = lambda x: repr(float(x)) + "f"
    env.filters["hexid"] = lambda x: f"0x{x:03X}u"

    def sources(keys):
        return sorted({path for k in keys for path in MODULES[k]["files"] if path.endswith(".c")})

    context = dict(report, modules=MODULES, motors=motors, catalog=sources(MODULES),
                   deployment=MANIFEST["deployment"],
                   rows=wheel_rows(config["chassis"]) if "chassis" in enabled else [],
                   selected=sources(_compiled_modules(enabled)),
                   can_mask=sum(1 << (int(k[-1]) - 1) for k in enabled if "bus" in MODULES[k]),
                   serial_mask=sum(1 << MODULES[k]["index"] for k in enabled if "port" in MODULES[k]),
                   dji_pid=any(m["driver"] == "dji" and m["mode"] == "speed" for m in motors))
    output = {GENERATED / name: (env.get_template(name + ".j2").render(context).rstrip("\n") + "\n").encode("utf-8")
              for name in TEMPLATES}
    output[CONFIG] = (json.dumps(config, indent=2, ensure_ascii=False, allow_nan=False) + "\n").encode("utf-8")
    return output


def _link(path):
    """Windows 目录联接也可能绕过任务层边界，不能只检查符号链接。"""
    try:
        meta = path.lstat()
    except FileNotFoundError:
        return False
    return stat.S_ISLNK(meta.st_mode) or bool(
        getattr(meta, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT)


def _directory(value):
    if not isinstance(value, (str, Path)) or not str(value).strip():
        raise ConfigError("请填写完整的本地文件夹路径")
    path = Path(str(value).strip().strip('"')).expanduser()
    if not path.is_absolute() or str(path).startswith(("\\\\", "//")) or ".." in path.parts:
        raise ConfigError("请使用本地绝对路径，例如 D:\\STM32_Project\\Exports")
    if os.name == "nt":
        for part in path.parts[1:]:
            reserved = os.path.isreserved(part) if hasattr(os.path, "isreserved") else Path(part).is_reserved()
            if part.endswith((".", " ")) or ":" in part or reserved:
                raise ConfigError("目录中含 Windows 不支持的名称")
    if _link(path):
        raise ConfigError("请选择真实目录，不要使用符号链接或目录联接")
    resolved = path.resolve()
    # 也保护先前导出的工程。例如误把某工程的任务目录当作新工程的父目录。
    for candidate in (path, resolved):
        if any(Path(p.parent.name, p.name) == TASK for p in (candidate, *candidate.parents)):
            raise ConfigError("不能在 User_File/4_Task 下创建、更新或编译工程")
    return resolved


def _check_managed(project):
    """以固定路径为唯一写入目标。拒绝通过联接把目录指向 4_Task。"""
    for rel in (Path("User_File"), TASK, GENERATED, *MANAGED):
        path = project / rel
        if _link(path) or path.resolve() != path:
            raise ConfigError(f"托管路径含链接或重定向，已停止写入 {rel}")
        if rel in MANAGED and path.exists() and not path.is_file():
            raise ConfigError(f"托管路径不是普通文件 {rel}")


def _check_base(project):
    required = ["CMakeLists.txt", "CMakePresets.json", "User_File/CMakeLists.txt",
                "User_File/app_options.h", "User_File/4_Task/tsk_config_and_callback.c",
                "User_File/4_Task/tsk_background.c", "User_File/4_Task/tsk_motor.c",
                "cmake/gcc-arm-none-eabi.cmake", "cmake/stm32cubemx/CMakeLists.txt",
                "startup_stm32h723xx.s", "STM32H723xG_flash.ld"]
    missing = [p for p in BASE_DIRS if not (project / p).is_dir()]
    missing.extend(p for p in required if not (project / p).is_file())
    if missing:
        raise ConfigError("工程底座不完整，缺少 " + "、".join(missing))


def _check_modules(project, report):
    enabled = report["enabled"]
    options = (project / "User_File/app_options.h").read_text(encoding="utf-8-sig").splitlines()
    if f'#define DM02_CONFIG_VERSION {MANIFEST["schema_version"]}' not in options:
        raise ConfigError("该底座使用旧版电机单位，请先导出新版完整工程，再迁移手写任务并核对 rad/s")
    if "#define DM02_PURE_BSP_VERSION 1" not in options:
        raise ConfigError("旧版底座缺少 Pure C 外设和任务接口，请先另存为新工程并迁移手写任务")
    files = [path for k in _compiled_modules(enabled) for path in MODULES[k]["files"]]
    if "dsp" in enabled:
        spec = MODULES["dsp"]
        if not spec["library"] or not spec["include_dir"]:
            raise ConfigError("CMSIS-DSP 的头文件目录和库路径未指定")
        files += [spec["library"], spec["include_dir"] + "/arm_math.h"]
    missing = [p for p in files if not (project / "User_File" / p).is_file()]
    if missing:
        raise ConfigError("选中模块缺少文件 " + "、".join(missing))
    if "remote" in enabled:
        header = project / "User_File/2_Device/Remote/dvc_remote.h"
        if "#define REMOTE_FIXED_Y 1" not in header.read_text(encoding="utf-8-sig").splitlines():
            raise ConfigError("旧版遥控任务不支持右 Y 定角。请另存为新工程并迁移手写任务")
    if "chassis" in enabled:
        header = project / "User_File/3_Module/Chassis/chassis.h"
        if "#define CHASSIS_CONTROL_VERSION 2" not in header.read_text(encoding="utf-8-sig").splitlines():
            raise ConfigError("旧版底座不支持多布局底盘，请完整导出新工程并迁移手写任务")


def _revision(project):
    h = hashlib.sha256()
    for rel in MANAGED:
        path = project / rel
        if path.is_file():
            if path.stat().st_size > 1024 * 1024:
                raise ConfigError(f"托管文件超过 1 MiB，请检查 {rel}")
            h.update(rel.as_posix().encode())
            h.update(hashlib.sha256(path.read_bytes()).digest())
    return h.hexdigest()


def load_project(directory):
    project = _directory(directory)
    _check_managed(project)
    _check_base(project)
    if not (project / CONFIG).is_file():
        raise ConfigError("所选目录缺少 project_config.json，请选择已导出的工程根目录")
    rev = _revision(project)
    config = read_config(project / CONFIG)
    report = _checked(config)
    if rev != _revision(project):
        raise ConfigError("工程已被其他程序更新，请重新加载")
    options = (project / "User_File/app_options.h").read_text(encoding="utf-8-sig").splitlines()
    return dict(report, directory=str(project), revision=rev,
                legacy_bsp="#define DM02_PURE_BSP_VERSION 1" not in options)


def _ignore(folder, names):
    ignore = []
    for name in names:
        path = Path(folder) / name
        if (name.lower() in EXCLUDED or name.lower().startswith("cmake-build-")
                or path == ROOT / GENERATED):
            ignore.append(name)
        elif _link(path):
            raise ConfigError(f"底座含目录联接或符号链接，请检查 {path}")
    return ignore


def _create(target, output):
    if target == ROOT or ROOT in target.parents or target in ROOT.parents:
        raise ConfigError("请将新工程导出到当前框架目录之外")
    if target.exists() or _link(target):
        raise ConfigError("目标已存在，请换工程名，或选择“打开工程”进行增量更新")
    _check_base(ROOT)
    target.parent.mkdir(parents=True, exist_ok=True)
    # 暂存目录和目标在同一分区。复制失败不会留下半个目标工程。
    with tempfile.TemporaryDirectory(prefix=".dm02-", dir=target.parent) as tmp:
        staging = Path(tmp) / "project"
        staging.mkdir()
        for name in BASE_FILES:
            if _link(ROOT / name):
                raise ConfigError(f"底座文件不允许重定向 {name}")
            shutil.copy2(ROOT / name, staging / name)
        for name in BASE_DIRS:
            if _link(ROOT / name):
                raise ConfigError(f"底座目录不允许重定向 {name}")
            shutil.copytree(ROOT / name, staging / name, ignore=_ignore)
        (staging / GENERATED).mkdir()
        for rel, data in output.items():
            (staging / rel).write_bytes(data)
        if target.exists() or _link(target):
            raise ConfigError("目标在导出期间已创建，请重新检查路径")
        staging.rename(target)


def _update(target, output, revision):
    _check_managed(target)
    _check_base(target)
    if not (target / CONFIG).is_file():
        raise ConfigError("增量更新必须先加载已导出工程")
    if not revision or revision != _revision(target):
        raise ConfigError("托管文件已变化，请重新加载工程后再生成")
    (target / GENERATED).mkdir(exist_ok=True)
    # 只替换四个托管文件，绝不删除或重新复制 User_File。配置最后提交。
    with tempfile.TemporaryDirectory(prefix=".dm02-", dir=target / GENERATED) as tmp:
        stage = Path(tmp)
        for rel in MANAGED:
            (stage / rel.name).write_bytes(output[rel])
        _check_managed(target)
        if _revision(target) != revision:
            raise ConfigError("检测到并发修改，请重新加载")
        committed = []
        try:
            for rel in MANAGED:
                dest = target / rel
                backup = stage / (rel.name + ".bak")
                if dest.exists():
                    shutil.copy2(dest, backup)
                os.replace(stage / rel.name, dest)
                committed.append(rel)
        except OSError:
            for rel in reversed(committed):
                backup = stage / (rel.name + ".bak")
                if backup.exists():
                    os.replace(backup, target / rel)
                else:
                    (target / rel).unlink()
            raise


def generate(config, directory, *, update=False, revision=None):
    """新建传入父目录，增量传入工程根目录和 load_project 返回的版本。"""
    with LOCK:
        report = _checked(config)
        output = render(report["config"])
        parent = _directory(directory)
        if update:
            target = parent
            current = load_project(target)
            if current["config"]["project_name"] != config["project_name"]:
                raise ConfigError("增量更新不能更改工程名，请另存为新工程")
            _check_modules(target, report)
            _update(target, output, revision)
        else:
            target = parent / config["project_name"]
            _check_modules(ROOT, report)
            _create(target, output)
        return dict(directory=str(target), revision=_revision(target), config=report["config"],
                    managed=[rel.as_posix() for rel in MANAGED], updated=update)


def _decode(data):
    try:
        return data.decode("utf-8")
    except UnicodeDecodeError:
        return data.decode("mbcs" if os.name == "nt" else "utf-8", errors="replace")


def build_project(directory, preset="Debug", revision=None):
    """仅接受受信任的本地工程和预置构建类型，不从网页接收 shell 命令。"""
    if preset not in ("Debug", "Release"):
        raise ConfigError("仅支持 Debug 或 Release")
    with LOCK:
        loaded = load_project(directory)
        project = Path(loaded["directory"])
        if revision and revision != loaded["revision"]:
            raise ConfigError("工程已改变，请重新加载后编译")
        _check_modules(project, loaded)
        for rel, data in render(loaded["config"]).items():
            if rel != CONFIG and (not (project / rel).is_file()
                                  or (project / rel).read_bytes().replace(b"\r\n", b"\n") != data):
                raise ConfigError(f"{rel} 与配置不匹配，请先重新生成")
        missing = [cmd for cmd in ("cmake", "ninja", "arm-none-eabi-gcc",
                                    "arm-none-eabi-size", "arm-none-eabi-objcopy") if not shutil.which(cmd)]
        if missing:
            raise ConfigError("PATH 中缺少 " + "、".join(missing))
        logs = []
        for args in (["cmake", "--preset", preset],
                     ["cmake", "--build", "--preset", preset, "--parallel", "8"]):
            logs.append("> " + " ".join(args))
            try:
                run = subprocess.run(args, cwd=project, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, timeout=300, check=False)
            except subprocess.TimeoutExpired as exc:
                raise ConfigError("编译超时，请检查工具链或目录权限") from exc
            logs.append(_decode(run.stdout))
            if run.returncode:
                return dict(ok=False, log="\n".join(logs)[-32000:], artifacts=[])
        artifacts = [project / "build" / preset / (loaded["config"]["project_name"] + "." + ext)
                     for ext in ("elf", "hex", "bin")]
        if not all(p.is_file() and p.stat().st_size for p in artifacts):
            raise ConfigError("编译未产出完整的 ELF、HEX 和 BIN，请检查工程名及 CMake 设置")
        return dict(ok=True, log="\n".join(logs)[-32000:], artifacts=list(map(str, artifacts)))


def main():
    parser = argparse.ArgumentParser(description="DM-MC02 工程配置器")
    sub = parser.add_subparsers(dest="command", required=True)
    for action in ("validate", "generate", "update"):
        p = sub.add_parser(action)
        p.add_argument("config", type=Path, help="输入 JSON 配置文件")
        if action != "validate":
            p.add_argument("directory", help="生成父目录" if action == "generate" else "已有工程目录")
    sub.add_parser("load").add_argument("directory")
    build = sub.add_parser("build")
    build.add_argument("directory")
    build.add_argument("--preset", choices=["Debug", "Release"], default="Debug")
    args = parser.parse_args()
    try:
        if args.command == "load":
            result = load_project(args.directory)
        elif args.command == "build":
            result = build_project(args.directory, args.preset)
        elif args.command == "validate":
            result = validate(read_config(args.config))
        else:
            update = args.command == "update"
            rev = load_project(args.directory)["revision"] if update else None
            result = generate(read_config(args.config), args.directory, update=update, revision=rev)
    except (ValueError, OSError) as error:
        result = dict(ok=False, errors=[str(error)])
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result.get("ok", True) else 1


if __name__ == "__main__":
    sys.exit(main())
