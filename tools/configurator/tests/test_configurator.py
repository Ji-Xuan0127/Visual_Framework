"""本地测试，默认只使用临时目录。加 --build 调用 Arm 工具链，加 --host 调用桌面 GCC。"""

import copy
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import generator as gen
from validation import DRIVERS, validate

BUILD = "--build" in sys.argv
HOST = "--host" in sys.argv
MINIMAL = dict(schema_version=1, project_name="Small", modules=[], motors=[])


def motor(name, driver, bus, number, **options):
    preset = dict(
        dji=dict(model="DJI_M3508", mode="speed"),
        dm=dict(mode="DM_MODE_MIT", master_id=0),
        ht=dict(model="HT_4530", protocol="HT_S2", mode="HT_VELOCITY"),
        dm_group=dict(mode="DM_GROUP_CURRENT"))
    return dict(name=name, driver=driver, bus=f"CAN_BUS_{bus}", id=number,
                **(preset[driver] | options))


MULTI = dict(schema_version=1, project_name="Chassis", modules=["can1", "can2", "can3",
             "sbus", "bmi088", "w25q64", "usb", "uart7"], motors=[
    motor("left", "dji", 1, 1),
    motor("right", "dji", 1, 2, mode="raw", model="DJI_M2006"),
    motor("pitch", "dm", 2, 1),
    motor("yaw", "dm", 2, 2, master_id="0x10", mode="DM_MODE_POS_VEL"),
    motor("elbow", "dm", 2, 3, master_id=17, mode="DM_MODE_VELOCITY"),
    motor("wrist", "dm", 2, 4, master_id=18, mode="DM_MODE_EMIT"),
    motor("wheel", "ht", 3, 1),
    motor("joint", "ht", 3, 2, protocol="HT_SDK_217_8353", mode="HT_POSITION_LIMIT"),
    motor("a", "dm_group", 3, 1),
    motor("b", "dm_group", 3, 4, mode="DM_GROUP_POSITION"),
    motor("c", "dm_group", 3, 6, mode="DM_GROUP_VELOCITY"),
])


def hashes(root):
    return {p.relative_to(root): (hashlib.sha256(p.read_bytes()).hexdigest(), p.stat().st_mtime_ns)
            for p in root.rglob("*") if p.is_file()}


class Rules(unittest.TestCase):
    def test_groups_and_auto_dependencies(self):
        report = validate(MULTI)
        self.assertTrue(report["ok"], report["errors"])
        self.assertTrue({"serial", "uart5", "can", "pid", "dm_group"} <= set(report["added"]))
        self.assertEqual(report["groups"][0]["axes"], ["LEFT", "RIGHT", None, None])
        self.assertEqual(report["frames"][3]["tx_id"], 0x102)
        self.assertEqual(report["frames"][6]["tx_id"], 0x18001)
        self.assertEqual(report["frames"][7]["rx_extended"], [False, True])
        self.assertEqual(report["frames"][10]["tx_id"], 0x4FE)
        self.assertEqual(gen.render(report["config"]), gen.render(MULTI))

    def test_conflicts(self):
        a = motor("a", "dji", 1, 1)
        for motors, fragment in (
            ([a, motor("b", "dji", 1, 1)], "槽位"),
            ([a, motor("b", "ht", 1, 2, protocol="HT_SDK_217")], "TX/RX"),
            ([motor("a", "dji", 1, 5), motor("b", "dji", 1, 2, model="DJI_GM6020_VOLTAGE")], "协议"),
            ([motor("a", "dji", 1, 5), motor("b", "dji", 1, 1, model="DJI_GM6020_CURRENT")], "RX/RX"),
            ([motor("a", "dm", 1, 1), motor("b", "dm", 1, 2)], "RX/RX"),
            ([motor("a", "dm", 1, 1), motor("b", "ht", 1, 1, protocol="HT_SDK_217")], "TX/TX"),
            ([motor("a", "dm", 1, 1), motor("b", "dm", 1, 1, mode="DM_MODE_EMIT", master_id=5)], "重复"),
            ([a, motor("A", "ht", 2, 1)], "实例名"),
            ([dict(a, id=0)], "编号"),
            ([dict(a, mode="unknown")], "模式"),
            ([dict(a, tx_id=1)], "tx_id"),
            ([dict(a, id=8, model="DJI_GM6020_CURRENT")], "编号"),
            ([dict(a, limit=float("nan"))], "限幅"),
            ([dict(a, kp=True)], "速度环"),
            ([dict(a, name="x;\n#error")], "名称"),
            ([dict(a, bus="CAN_BUS_4")], "CAN1"),
            ([motor("a", "ht", 3, 1)], "未开启"),
        ):
            with self.subTest(fragment=fragment, motors=motors):
                report = validate(dict(MINIMAL, modules=["can1", "can2"], motors=motors))
                self.assertFalse(report["ok"])
                self.assertIn(fragment, " ".join(report["errors"]))
        separate = dict(MINIMAL, modules=["can1", "can2"], motors=[a, motor("b", "dji", 2, 1)])
        self.assertTrue(validate(separate)["ok"])

    def test_incomplete(self):
        for item in (None, {}, [], dict(MINIMAL, project_name="../test"),
                     dict(MINIMAL, modules=["dsp"]), dict(MINIMAL, modules=["fake"]),
                     dict(MINIMAL, motors=[{"name": "m"}]), dict(MINIMAL, project_name="COM1")):
            self.assertFalse(validate(item)["ok"])
        cfg = copy.deepcopy(MULTI)
        del cfg["motors"][2]["master_id"]
        self.assertIn("Master ID", " ".join(validate(cfg)["errors"]))

    def test_defaults(self):
        for rel, data in gen.render(gen.read_config(gen.ROOT / gen.CONFIG)).items():
            self.assertEqual((gen.ROOT / rel).read_bytes().replace(b"\r\n", b"\n"), data, rel)

    def test_all_modes(self):
        for driver, spec in DRIVERS.items():
            for mode in spec["modes"]:
                for model in spec.get("models", [None]):
                    for protocol in spec.get("protocols", [None]):
                        options = dict(mode=mode)
                        if model:
                            options["model"] = model
                        if protocol:
                            options["protocol"] = protocol
                        with self.subTest(driver=driver, **options):
                            axis = motor("t", driver, 1, 1, **options)
                            cfg = dict(MINIMAL, modules=["can1"], motors=[axis])
                            report = validate(cfg)
                            self.assertTrue(report["ok"], report["errors"])
                            addr = report["frames"][0]
                            axis["tx_id"] = hex(addr["tx_id"])
                            axis["rx_id"] = addr["rx_id"]
                            self.assertEqual(gen.render(cfg), gen.render(report["config"]))


class Export(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory(prefix="dm02-check-")
        self.addCleanup(folder.cleanup)
        self.base = Path(folder.name) / "中文 测试"
        self.cfg = copy.deepcopy(MULTI)

    def create(self, cfg):
        result = gen.generate(cfg, self.base)
        directory = Path(result["directory"])
        self.assertEqual(gen.load_project(directory)["config"], result["config"])
        self.assertFalse(any((directory / p).exists() for p in (
            "build", ".git", ".idea", "tools/configurator")))
        return directory

    def test_only_managed_files(self):
        target = self.create(MINIMAL)
        task = target / "User_File/4_Task"
        (task / "custom.c").write_text("/* 自己的任务 */\n", encoding="utf-8")
        with (task / "tsk_motor.c").open("a", encoding="utf-8") as f:
            f.write("\n/* 手写修改 */\n")
        sentinel = b"hand edited"
        (target / "User_File/notes.txt").write_bytes(sentinel)
        previous = hashes(task)
        user = target / "User_File"
        unmanaged = {k: v for k, v in hashes(user).items() if Path("User_File") / k not in gen.MANAGED}
        revision = gen.load_project(target)["revision"]
        cfg = dict(self.cfg, project_name="Small")
        result = gen.generate(cfg, target, update=True, revision=revision)
        self.assertTrue(result["updated"])
        self.assertEqual(hashes(task), previous)
        self.assertEqual(unmanaged, {k: v for k, v in hashes(user).items()
                                     if Path("User_File") / k not in gen.MANAGED})
        self.assertEqual((target / "User_File/notes.txt").read_bytes(), sentinel)
        self.assertEqual(gen.load_project(target)["config"], validate(cfg)["config"])
        with self.assertRaises(gen.ConfigError):
            gen.generate(MINIMAL, target, update=True, revision=revision)
        with self.assertRaises(gen.ConfigError):
            gen.generate(MINIMAL, self.base)
        self.assertEqual(hashes(task), previous)

    def test_bad_export_does_not_write(self):
        self.cfg["motors"][1]["id"] = 1
        with self.assertRaises(gen.ConfigError):
            gen.generate(self.cfg, self.base)
        self.assertFalse(self.base.exists())
        with self.assertRaises(gen.ConfigError):
            gen.generate(MINIMAL, gen.ROOT / "User_File/4_Task")

    def test_redirect_and_revision(self):
        target = self.create(MINIMAL)
        task = target / gen.TASK
        before = hashes(task)
        with self.assertRaises(gen.ConfigError):
            gen.generate(self.cfg, task / "subfolder")
        self.assertFalse((task / "subfolder").exists())
        rev = gen.load_project(target)["revision"]
        header = target / gen.GENERATED / "app_config.h"
        header.write_bytes(b"/* modified in editor */")
        with self.assertRaisesRegex(gen.ConfigError, "重新加载"):
            gen.generate(MINIMAL, target, update=True, revision=rev)
        self.assertEqual(header.read_bytes(), b"/* modified in editor */")
        # 测试真实的 Windows 目录联接。联接和被指向的任务目录都位于测试临时目录。
        generated = target / gen.GENERATED
        generated.rename(target / "held")
        if os.name == "nt":
            subprocess.run(["powershell.exe", "-NoProfile", "-NonInteractive", "-Command",
                            "$ErrorActionPreference='Stop'; New-Item -ItemType Junction "
                            "-Path $env:DM02_LINK -Target $env:DM02_TASK | Out-Null"],
                           env=dict(os.environ, DM02_LINK=str(generated), DM02_TASK=str(task)), check=True)
        else:
            generated.symlink_to(task, target_is_directory=True)
        self.assertTrue(gen._link(generated))
        with self.assertRaisesRegex(gen.ConfigError, "重定向"):
            gen.generate(MINIMAL, target, update=True, revision=rev)
        self.assertEqual(before, hashes(task))

    def test_rollback(self):
        target = self.create(MINIMAL)
        before = gen.load_project(target)["revision"]
        original = os.replace

        def fail_third(src, dst):
            if src.name == "app_generated.c":
                raise PermissionError("模拟占用")
            return original(src, dst)

        with patch.object(gen.os, "replace", fail_third), self.assertRaises(PermissionError):
            gen.generate(dict(self.cfg, project_name="Small"), target, update=True, revision=before)
        self.assertEqual(before, gen.load_project(target)["revision"])

    @unittest.skipUnless(BUILD, "加 --build 构建 CMake 固件")
    def test_arm_matrix(self):
        minimal = self.create(MINIMAL)
        multi = self.create(MULTI)

        def build(path, preset="Debug", expected=()):
            result = gen.build_project(path, preset)
            self.assertTrue(result["ok"], result["log"][-3200:])
            self.assertNotIn("warning:", result["log"].lower(), result["log"][-3200:])
            commands = (path / "build" / preset / "compile_commands.json").read_text(encoding="utf-8")
            for key, wanted in expected:
                self.assertEqual(key in commands, wanted, key)
            print(path.name, preset, "BIN", Path(result["artifacts"][2]).stat().st_size)

        build(minimal, expected=[(s, False) for s in ("drv_can.c", "alg_pid.c", "drv_serial.c",
              "dvc_motor_", "bsp_bmi088.c", "dvc_sbus.c")])
        build(multi, "Release", [(s, True) for s in ("dvc_dm_group_control.c", "dvc_sbus.c",
              "dvc_motor_dji.c", "dvc_motor_ht.c", "drv_can.c", "alg_pid.c")])
        task = minimal / "User_File/4_Task"
        (task / "added.c").write_text("int user_task(void) { return 5; }\n", encoding="utf-8")
        with (task / "tsk_config_and_callback.c").open("a", encoding="utf-8") as f:
            f.write("\n/* 保留用户任务 */\n")
        before = hashes(task)
        for index, motors in enumerate((
            [motor("a", "dji", 1, 1, mode="raw")],
            [motor("a", "ht", 1, 1)],
            [motor("a", "dm", 1, 1)],
            [motor("a", "dm_group", 1, 1)],
            [],
        )):
            cfg = dict(MINIMAL, motors=motors, modules=["can1"] if motors else ["sbus"])
            gen.generate(cfg, minimal, update=True, revision=gen.load_project(minimal)["revision"])
            self.assertEqual(before, hashes(task))
            build(minimal, expected=[("added.c", True), ("drv_can.c", bool(motors)),
                  ("alg_pid.c", index == 3), ("drv_serial.c", not motors)])
        # 模拟未生成配置时的回退，保留所有底层文件原样。
        (minimal / gen.GENERATED).rename(minimal.parent / "held")
        for cmd in (["cmake", "--preset", "Release"], ["cmake", "--build", "--preset", "Release"]):
            run = subprocess.run(cmd, cwd=minimal, capture_output=True)
            self.assertEqual(0, run.returncode, gen._decode(run.stdout + run.stderr)[-2400:])
        self.assertTrue((minimal / "build/Release/Small.elf").is_file())
        self.assertEqual(before, hashes(task))

    @unittest.skipUnless(HOST, "加 --host 运行桌面模拟 CAN")
    def test_host_motors(self):
        project = self.create(MULTI)
        user = project / "User_File"
        sources = [user / "4_Task/tsk_motor.c", user / gen.GENERATED.name / "app_generated.c",
                   user / "1_Middleware/Algorithm/PID/alg_pid.c", *user.glob("2_Device/Motor/*/*.c")]
        exe = project / "test-motor.exe"
        subprocess.run(["gcc", "-std=c11", "-DDM02_GENERATED", "-Wall", "-Wextra", "-Werror",
                        *["-I" + str(p) for p in sorted({p.parent for p in user.rglob("*.h")})],
                        str(Path(__file__).with_name("motor_test.c")), *map(str, sources),
                        "-o", str(exe), "-lm"], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]], verbosity=2)
