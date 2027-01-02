"""本地测试，默认只使用临时目录。加 --build 调用 Arm 工具链，加 --host 调用桌面 GCC。"""

import copy
import hashlib
import math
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
SANITIZE = "--sanitize" in sys.argv
MINIMAL = dict(schema_version=2, project_name="Small", modules=[], motors=[])
PURE = dict(MINIMAL, project_name="Pure", modules=["pure"])
PURE_HAL = dict(PURE, project_name="HalExt", modules=["pure", "can1", "uart5", "uart7",
                                                       "usb", "bmi088", "w25q64"])


def motor(name, driver, bus, number, **options):
    preset = dict(
        dji=dict(model="DJI_M3508", mode="speed"),
        dm=dict(mode="DM_MODE_MIT", master_id=0),
        ht=dict(model="HT_4530", protocol="HT_S2", mode="HT_VELOCITY"),
        dm_group=dict(mode="DM_GROUP_CURRENT"))
    return dict(name=name, driver=driver, bus=f"CAN_BUS_{bus}", id=number,
                **(preset[driver] | options))


MULTI = dict(schema_version=2, project_name="Chassis", modules=["can1", "can2", "can3",
             "sbus", "bmi088", "w25q64", "usb", "uart7"], motors=[
    motor("left", "dji", 1, 1, kp=200),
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


DEFAULT_CHASSIS = gen.read_config(gen.HERE / "examples/RC_Chassis.json")
VOFA_KEYS = "right_x left_y right_y left_x vra vrb swa swb swc swd vx vy w speed wheel_1 wheel_2 wheel_3 wheel_4 yaw target_yaw omega_ref gyro_z".split()


def with_vofa(cfg, channels=VOFA_KEYS, period=5):
    return dict(cfg, modules=[*cfg["modules"], "usb_vofa"],
                usb_vofa=dict(period_ms=period, channels=channels))


CHASSIS = copy.deepcopy(DEFAULT_CHASSIS)
del CHASSIS["chassis"]["profile"]  # 兼容没有模式字段的自定义底盘
LEGACY_REMOTE = dict(CHASSIS, remote=dict(CHASSIS["remote"], right_x_mid=1025,
                                          right_x_dir=-1, swb_dir=-1))


def direct_drive():
    cfg = copy.deepcopy(CHASSIS)
    cfg["chassis"]["heading"] = False
    cfg["chassis"]["wheels"][2]["direction"] = -1
    cfg["motors"][2]["limit"] = 1.0
    return cfg


def mixed_drive():
    cfg = copy.deepcopy(CHASSIS)
    cfg["project_name"] = "Mixed"
    cfg["modules"].extend(["can2", "can3"])
    cfg["motors"] = [
        motor("wheel_1", "dji", 1, 1, limit=2, kp=100),
        motor("wheel_2", "dm", 2, 2, mode="DM_MODE_VELOCITY", limit=2),
        motor("wheel_3", "dm_group", 3, 1, mode="DM_GROUP_VELOCITY", limit=2),
        motor("wheel_4", "ht", 3, 1, period_ms=1, limit=2),
    ]
    return cfg


def pure_mixed_drive():
    cfg = mixed_drive()
    cfg["modules"].extend(["pure", "usb", "bmi088", "w25q64"])
    return cfg


def layout_drive(key):
    cfg = copy.deepcopy(CHASSIS)
    c = cfg["chassis"]
    count = int(key[-1])
    cfg["motors"] = cfg["motors"][:count]
    c.update(wheels=c["wheels"][:count], profile="custom", wheel_radius_mm=100,
             wheel_distance_mm=250, layout=key)
    if key == "mecanum4":
        c.update(track_mm=480, wheelbase_mm=620)
    elif key == "omni4":
        c.update(mount_angle_rad=math.pi/6)
    elif key.startswith("custom"):
        c["layout"] = "custom"
        c["wheels"][0].update(x_mm=250, y_mm=-200, angle_rad=0)
        c["wheels"][1].update(x_mm=250, y_mm=200, angle_rad=math.pi/2)
        c["wheels"][2].update(x_mm=-300, y_mm=100, angle_rad=math.pi/2,
                              roller_rad=math.pi/4, radius_mm=50)
        if count == 4:
            c["wheels"][3].update(x_mm=-300, y_mm=-150, angle_rad=-math.pi/2, direction=-1)
    return cfg


LAYOUTS = ("omni3", "omni4", "mecanum4", "custom3", "custom4")
VOFA_THREE = [k for k in VOFA_KEYS if k != "wheel_4"]


def asymmetric_drive():
    cfg = layout_drive("custom4")
    for wheel, (x, y, angle, roller) in zip(cfg["chassis"]["wheels"], [
            (211.5, -152, 0.37, 0), (215, 197.8, 2.45, 0.29),
            (-246, 178, -2.88, -0.68), (-209.5, -191, -0.41, 0)], strict=True):
        wheel.update(x_mm=x, y_mm=y, angle_rad=angle, roller_rad=roller)
    return cfg


def invalid_deployments():
    for changes in (dict(layout="omni3"), dict(layout="other"), dict(layout=None),
                    dict(layout="omni4", mount_angle_rad=0), dict(layout="omni4", mount_angle_rad=math.pi/2),
                    dict(layout="mecanum4", track_mm=0), dict(layout="mecanum4", wheelbase_mm=False),
                    dict(layout="mecanum4", profile="default"), dict(layout="custom"),
                    dict(layout="omni4", mount_angle_rad=1, profile="default")):
        yield dict(CHASSIS, chassis=dict(CHASSIS["chassis"], **changes))
    yield with_vofa(layout_drive("omni3"), ["wheel_4"])
    for changes in (dict(x_mm=250, y_mm=200), dict(x_mm=None), dict(angle_rad=True),
                    dict(roller_rad=math.pi/2), dict(radius_mm=0)):
        bad = layout_drive("custom3")
        bad["chassis"]["wheels"][0].update(changes)
        yield bad
    bad = layout_drive("custom4")
    for wheel in bad["chassis"]["wheels"]:
        wheel.update(angle_rad=0, roller_rad=0)
    yield bad  # 所有轮平行，无法侧移
    bad = layout_drive("custom3")
    for wheel in bad["chassis"]["wheels"]:
        wheel.update(angle_rad=math.atan2(wheel["y_mm"], wheel["x_mm"]), roller_rad=0)
    yield bad  # 各轮滚动方向都指向径向，能平移但不能控制旋转
    for key, changes in (
        ("remote", dict(swa=1)), ("remote", dict(swa=17)), ("remote", dict(left_x=0)),
        ("remote", dict(swb_dir=False)), ("remote", dict(right_x_mid=2048)),
        ("remote", dict(right_y_dir=0)), ("remote", dict(right_y_mid=2048)),
        ("remote", dict(dead_zone=730)), ("remote", dict(timeout_ms=101)),
        ("remote", dict(angle_scale=None)), ("remote", dict(swa_dir=0)),
        ("chassis", dict(wheel_distance_mm=-1)), ("chassis", dict(wheel_radius_mm=0)),
        ("chassis", dict(v_max_m_s=True)), ("chassis", dict(w_max_rad_s=0)),
        ("chassis", dict(wheel_max_rad_s=0)), ("chassis", dict(heading=1)),
        ("chassis", dict(wheels=[])), ("chassis", dict(wheels=[{"axis": "wheel_1"}]*4)),
        ("chassis", dict(wheels=[None]*4)), ("chassis", dict(typo="1")),
        ("chassis", dict(profile="unknown")), ("chassis", dict(profile=True)),
    ):
        cfg = copy.deepcopy(CHASSIS)
        cfg[key].update(changes)
        yield cfg
    for field, bad in (("axis", "missing"), ("direction", 0), ("axis", []), ("other", 0)):
        cfg = copy.deepcopy(CHASSIS)
        cfg["chassis"]["wheels"][0][field] = bad
        yield cfg
    cfg = copy.deepcopy(CHASSIS)
    cfg["motors"][0] = motor("wheel_1", "dji", 1, 1, mode="raw")
    yield cfg
    yield dict(CHASSIS, schema_version=1)
    yield dict(MINIMAL, remote={})
    yield dict(MINIMAL, chassis={})
    yield dict(MINIMAL, modules=["remote"], remote=None)


def hashes(root):
    return {p.relative_to(root): (hashlib.sha256(p.read_bytes()).hexdigest(), p.stat().st_mtime_ns)
            for p in root.rglob("*") if p.is_file()}


class Rules(unittest.TestCase):
    def test_layouts(self):
        for key in LAYOUTS:
            cfg = layout_drive(key)
            clean = validate(cfg)["config"]
            self.assertEqual(gen.render(cfg), gen.render(clean))
            count = int(key[-1])
            self.assertEqual(len(clean["chassis"]["wheels"]), count)
            self.assertEqual(validate(cfg)["groups"][0]["axes"].count(None), 4 - count)
            self.assertIn(f"#define APP_CHASSIS_WHEELS {count}".encode(),
                          gen.render(cfg)[gen.GENERATED / "app_config.h"])
        self.assertTrue(validate(with_vofa(layout_drive("omni3"), VOFA_THREE))["ok"])
        cfg = layout_drive("omni3")
        cfg["chassis"]["mount_angle_rad"] = math.pi/2
        rows = gen.wheel_rows(validate(cfg)["config"]["chassis"])
        self.assertEqual(rows[0], (0, 1, 250))
        self.assertAlmostEqual(rows[1][0], -math.sqrt(3)/2)

    def test_asymmetric_projection(self):
        c = validate(asymmetric_drive())["config"]["chassis"]
        # 在各轮心计算刚体局部速度，再直接投影到自由滚动方向的法线。
        vx, vy, w = 1.31, -0.72, -2.3
        for (kx, ky, arm), wheel in zip(gen.wheel_rows(c), c["wheels"], strict=True):
            angle = wheel["angle_rad"] + wheel["roller_rad"]
            local_x = vx - w * wheel["y_mm"] / 1000
            local_y = vy + w * wheel["x_mm"] / 1000
            speed = (local_x * math.cos(angle) + local_y * math.sin(angle)) / math.cos(wheel["roller_rad"])
            self.assertAlmostEqual(kx * vx + ky * vy + arm * w / 1000, speed, places=7)

    def test_usb_vofa(self):
        cfg = with_vofa(DEFAULT_CHASSIS, list(reversed(VOFA_KEYS)))
        report = validate(cfg)
        self.assertTrue(report["ok"], report["errors"])
        self.assertTrue({"usb","serial","plotter"} <= set(report["enabled"]))
        self.assertEqual(report["config"]["usb_vofa"]["channels"], VOFA_KEYS)
        subset = with_vofa(DEFAULT_CHASSIS, ["wheel_4", "left_y", "vx"], 10)
        code = gen.render(subset)[gen.GENERATED / "app_generated.c"]
        for i, name in enumerate(("LEFT_Y", "VX", "WHEEL_4")):
            self.assertIn(f"VOFA_SIG_{name}, /* CH{i} */".encode(), code)
        self.assertNotIn(b"VOFA_SIG_WHEEL_1", code)
        for bad in ([], ["vx","vx"], ["missing"], [None], "vx"):
            self.assertFalse(validate(with_vofa(cfg, bad))["ok"])
        for bad in (0, 6, True, None):
            self.assertFalse(validate(with_vofa(cfg, ["vx"], bad))["ok"])
        self.assertFalse(validate(with_vofa(direct_drive(), ["yaw"]))["ok"])
        self.assertFalse(validate(with_vofa(PURE, ["vx"]))["ok"])
        self.assertFalse(validate(dict(DEFAULT_CHASSIS, usb_vofa=cfg["usb_vofa"]))["ok"])
        self.assertTrue(validate(with_vofa(dict(MINIMAL, modules=["remote"]), ["swa"]))["ok"])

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

    def test_legacy_radians(self):
        for model, ratio in (("DJI_M3508", 3591/187), ("DJI_M2006", 36), ("DJI_GM6020_CURRENT", 1)):
            old = motor("rotor", "dji", 1, 1, model=model, kp=2, ki=1.1, kd=0.2, limit=500)
            cfg = dict(MINIMAL, schema_version=1, modules=["can1"], motors=[old])
            report = validate(cfg)
            self.assertTrue(report["migrated"])
            converted = report["config"]
            self.assertEqual(converted["schema_version"], 2)
            axis = converted["motors"][0]
            self.assertAlmostEqual(axis["gear_ratio"], ratio)
            self.assertAlmostEqual(axis["limit"], 500*math.tau/(60*ratio))
            for k in ("kp", "ki", "kd"):
                self.assertAlmostEqual(axis[k]*axis["limit"], old[k]*old["limit"])
            self.assertEqual(gen.render(converted), gen.render(cfg))
            self.assertEqual(old["limit"], 500)
        self.assertFalse(validate(dict(converted, schema_version=1))["ok"])

    def test_deployment(self):
        self.assertTrue(validate(DEFAULT_CHASSIS)["ok"])
        header = gen.GENERATED / "app_config.h"
        self.assertIn(b"#define APP_CHASSIS_DEFAULT 1", gen.render(DEFAULT_CHASSIS)[header])
        for cfg in (CHASSIS, dict(CHASSIS, chassis=dict(CHASSIS["chassis"], profile="custom"))):
            self.assertIn(b"#define APP_CHASSIS_DEFAULT 0", gen.render(cfg)[header])
        edited = copy.deepcopy(DEFAULT_CHASSIS)
        edited["chassis"].update(wheel_radius_mm=80, wheel_distance_mm=320, v_max_m_s=1.2, heading=False)
        edited["chassis"]["wheels"][0]["direction"] = -1
        edited["remote"]["left_x_mid"] = 1010
        edited["motors"][0].update(limit=2.7266213, kp=500, ki=100)
        self.assertEqual(validate(edited)["config"], edited)
        self.assertIn(b"#define APP_CHASSIS_DEFAULT 1", gen.render(edited)[header])
        for change in ({"ki": 0}, {"kd": 1}, {"id": 5}, {"gear_ratio": 10}):
            other = copy.deepcopy(DEFAULT_CHASSIS)
            other["motors"][0].update(change)
            self.assertIn(b"#define APP_CHASSIS_DEFAULT 0", gen.render(other)[header])
            self.assertEqual(validate(other)["config"]["motors"], other["motors"])
            self.assertEqual(other["chassis"]["profile"], "default")
        bad = copy.deepcopy(DEFAULT_CHASSIS)
        bad["motors"][0]["id"] = 2
        self.assertFalse(validate(bad)["ok"])
        report = validate(CHASSIS)
        self.assertTrue(report["ok"], report["errors"])
        self.assertTrue({"uart5","uart7","serial","sbus","remote","chassis","pid","dji",
                         "hwt101ct"} <= set(report["enabled"]))
        self.assertEqual(report["config"], CHASSIS)
        self.assertNotIn("uart7", validate(direct_drive())["enabled"])
        cfg = dict(MINIMAL, modules=["remote"])
        self.assertEqual(validate(cfg)["config"]["remote"], CHASSIS["remote"])
        self.assertNotIn("chassis", validate(cfg)["enabled"])
        for item in invalid_deployments():
            with self.subTest(item=item):
                self.assertFalse(validate(item)["ok"])
                with self.assertRaises(gen.ConfigError):
                    gen.render(item)

    def test_fixed_heading_defaults_and_legacy_remote(self):
        preset = dict(CHASSIS, chassis={"wheels": CHASSIS["chassis"]["wheels"]})
        report = validate(preset)
        self.assertTrue(report["config"]["chassis"]["heading"])
        self.assertIn("hwt101ct", report["enabled"])
        self.assertEqual(report["config"], CHASSIS)
        self.assertEqual(validate(LEGACY_REMOTE)["config"], CHASSIS)
        self.assertEqual(gen.render(LEGACY_REMOTE), gen.render(CHASSIS))
        code = gen.render(preset)[gen.GENERATED / "app_generated.c"]
        self.assertIn(b"REMOTE_FIXED_Y", code)
        for field in (b"right_x_mid", b"right_x_dir", b"swb_dir"):
            self.assertNotIn(field, code)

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
                     dict(MINIMAL, modules=["fake"]),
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

    def test_legacy_base(self):
        target = self.create(MINIMAL)
        (target / "User_File/app_options.h").write_text("/* v1 */", encoding="utf-8")
        before = hashes(target)
        with self.assertRaisesRegex(gen.ConfigError, "旧版"):
            gen.generate(MINIMAL, target, update=True, revision=gen.load_project(target)["revision"])
        self.assertEqual(before, hashes(target))

    def test_pure_migration(self):
        target = self.create(PURE)
        self.assertFalse(gen.load_project(target)["legacy_bsp"])
        options = target / "User_File/app_options.h"
        options.write_text("#define DM02_CONFIG_VERSION 2\n", encoding="utf-8")
        (target / "User_File/dm02_pure.h").rename(target / "held.h")
        old = gen.load_project(target)
        self.assertTrue(old["legacy_bsp"])
        before = hashes(target)
        with self.assertRaisesRegex(gen.ConfigError, "旧版底座缺少 Pure C"):
            gen.generate(PURE, target, update=True, revision=old["revision"])
        self.assertEqual(before, hashes(target))

    def test_legacy_remote_base(self):
        target = self.create(CHASSIS)
        (target / "User_File/2_Device/Remote/dvc_remote.h").write_text("/* SWB */", encoding="utf-8")
        before = hashes(target)
        with self.assertRaisesRegex(gen.ConfigError, "右 Y 定角"):
            gen.generate(CHASSIS, target, update=True, revision=gen.load_project(target)["revision"])
        self.assertEqual(before, hashes(target))

    def test_legacy_chassis_base(self):
        target = self.create(CHASSIS)
        (target / "User_File/3_Module/Chassis/chassis.h").write_text("/* legacy */", encoding="utf-8")
        before = hashes(target)
        with self.assertRaisesRegex(gen.ConfigError, "多布局底盘"):
            gen.generate(DEFAULT_CHASSIS, target, update=True, revision=gen.load_project(target)["revision"])
        self.assertEqual(before, hashes(target))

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

    @unittest.skipUnless(BUILD, "加 --build 验证 Pure C 的入口、DSP 和混合底盘")
    def test_arm_pure(self):
        target = self.create(PURE)

        def symbols(preset):
            result = gen.build_project(target, preset)
            self.assertTrue(result["ok"], result["log"][-3200:])
            self.assertNotIn("warning:", result["log"].lower(), result["log"][-3200:])
            elf = target / "build" / preset / "Pure.elf"
            names = subprocess.check_output(["arm-none-eabi-nm", "--defined-only", str(elf)], text=True)
            return {line.split()[-1] for line in names.splitlines() if line.split()}

        names = symbols("Release")
        self.assertTrue({"Task_Init", "Task_Loop", "HAL_TIM_PeriodElapsedCallback", "timestamp_on_overflow"} <= names)
        self.assertTrue(names.isdisjoint({"Task_BackgroundInit", "motor_tick", "chassis_tick", "board_init",
                                        "bmi088_init", "w25q64_init", "can_init", "serial_init",
                                        "TIM_1ms_CAN_PeriodElapsedCallback", "CAN1_0x1fe_Tx_Data"}))
        user = target / "User_File"
        (user / "4_Task/extra_driver.c").write_text(
            '#include "dm02_pure.h"\n'
            'volatile float check;\n'
            'void Task_UserInit(void) {\n'
            '    alg_matrix_t a = ALG_MATRIX(2, 2, 1,2,3,4), b = ALG_MATRIX(2, 1, 1,2);\n'
            '    if (alg_mat_mul(&b, &a, &b)) check = b.data[1];\n'
            '}\n', encoding="utf-8")
        self.assertIn("arm_mat_mult_f32", symbols("Debug"))
        before = hashes(target / gen.TASK)
        config = dict(pure_mixed_drive(), project_name="Pure")
        gen.generate(config, target, update=True, revision=gen.load_project(target)["revision"])
        names = symbols("Release")
        self.assertTrue({"Task_BackgroundInit", "motor_tick", "chassis_tick", "bmi088_fusion_update",
                         "arm_mat_mult_f32", "ht_encode", "dm_group_step", "dji_decode", "dm_decode",
                         "hwt101ct_feed", "sbus_feed", "w25q64_init", "check"} <= names)
        self.assertTrue(names.isdisjoint({"TIM_1ms_CAN_PeriodElapsedCallback", "CAN1_0x1fe_Tx_Data"}))
        self.assertEqual(before, hashes(target / gen.TASK))

    @unittest.skipUnless(BUILD, "加 --build 验证没有生成文件时的纯 C 工程")
    def test_arm_pure_fallback(self):
        target = self.create(MULTI)
        (target / gen.GENERATED).rename(target / "saved_generated")
        # 不经生成器，模拟只用 CMake 手写任务，不能意外启用原三轴实例。
        for args in (["--preset", "Release"], ["--build", "--preset", "Release", "--parallel", "8"]):
            run = subprocess.run(["cmake", *args], cwd=target, stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, timeout=300)
            log = gen._decode(run.stdout)
            self.assertEqual(run.returncode, 0, log[-3200:])
            self.assertNotIn("warning:", log.lower(), log[-3200:])
        elf = target / "build" / "Release" / (MULTI["project_name"] + ".elf")
        names = subprocess.check_output(["arm-none-eabi-nm", "--defined-only", str(elf)], text=True)
        symbols = {line.split()[-1] for line in names.splitlines() if line.split()}
        self.assertTrue({"Task_Init", "Task_Loop", "timestamp_on_overflow"} <= symbols)
        self.assertTrue(symbols.isdisjoint({"Task_BackgroundInit", "motor_tick", "can_init", "serial_init"}))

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

    @unittest.skipUnless(BUILD, "加 --build 构建底盘固件")
    def test_arm_chassis(self):
        target = self.create(CHASSIS)
        before = hashes(target / gen.TASK)
        remote = dict(MINIMAL, project_name="RC_Chassis", modules=["remote"])
        for cfg, preset in [(DEFAULT_CHASSIS, "Debug"), (with_vofa(DEFAULT_CHASSIS), "Debug"),
                            (with_vofa(layout_drive("omni3"), VOFA_THREE), "Debug"),
                            (layout_drive("mecanum4"), "Debug"), (layout_drive("omni4"), "Release"),
                            (layout_drive("custom3"), "Release"), (layout_drive("custom4"), "Release"),
                            (with_vofa(CHASSIS, ["vx","vy","wheel_2","yaw"], 10), "Release"),
                            (CHASSIS, "Release"), (with_vofa(direct_drive(), ["speed","wheel_1"]), "Debug"),
                            (direct_drive(), "Debug"), (with_vofa(remote, ["swa"]), "Debug"),
                            (dict(MINIMAL, project_name="RC_Chassis", modules=["remote"]), "Debug")]:
            loaded = gen.load_project(target)
            result = gen.generate(cfg, target, update=True, revision=loaded["revision"])
            self.assertEqual(hashes(target / gen.TASK), before)
            self.assertEqual(len(result["managed"]), 4)
            build = gen.build_project(target, preset)
            self.assertTrue(build["ok"], build["log"][-3000:])
            self.assertNotIn("warning:", build["log"].lower())
            commands = (target / "build" / preset / "compile_commands.json").read_text(encoding="utf-8")
            self.assertIn("dvc_remote.c", commands)
            self.assertEqual("tsk_usb_vofa.c" in commands, "usb_vofa" in cfg)
            self.assertEqual("tsk_chassis_action.c" in commands, "chassis" in cfg)
            self.assertEqual("dvc_hwt101ct.c" in commands, cfg.get("chassis", {}).get("heading", False))

    def host_exe(self, project, test, sources, *, hal=False, defines=()):
        user = project / "User_File"
        exe = project / (test + ".exe")
        flags = ["-std=gnu11" if hal else "-std=c11", "-DDM02_GENERATED", "-Wall", "-Wextra",
                 "-Werror", "-O2", "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections"]
        flags.extend("-D" + key for key in defines)
        if SANITIZE:
            flags += ["-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                      "-fno-omit-frame-pointer", "-no-pie"]
        if hal:
            if sys.platform == "win32":
                # 让 MinGW 在生成 COFF 目标文件前解析驱动的弱回调。
                flags.append("-flto")
            flags += ["-DSTM32H723xx", "-DUSE_HAL_DRIVER", "-DUSE_PWR_LDO_SUPPLY", "-include",
                      str(Path(__file__).with_name("pure_hal_host.h"))]
            for folder in ("Core/Inc", "USB_DEVICE/App", "USB_DEVICE/Target",
                           "Drivers/STM32H7xx_HAL_Driver/Inc", "Drivers/STM32H7xx_HAL_Driver/Inc/Legacy",
                           "Middlewares/ST/STM32_USB_Device_Library/Core/Inc",
                           "Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc",
                           "Drivers/CMSIS/Device/ST/STM32H7xx/Include", "Drivers/CMSIS/Include"):
                flags += ["-isystem", str(project / folder)]
        includes = ["-I" + str(p) for p in sorted({p.parent for p in user.rglob("*.h")})]
        subprocess.run(["gcc", *flags, *includes, str(Path(__file__).with_name(test + ".c")),
                        *map(str, sources), "-o", str(exe), "-lm"], check=True)
        subprocess.run([str(exe)], check=True, cwd=project)

    @unittest.skipUnless(HOST, "加 --host 验证多底盘几何、角度和等比限幅")
    def test_host_layouts(self):
        for key in LAYOUTS:
            project = self.create(dict(layout_drive(key), project_name=key))
            self.host_exe(project, "chassis_layout_test",
                          [project / gen.GENERATED / "app_generated.c",
                           project / "User_File/3_Module/Chassis/chassis.c"],
                          defines=("TEST_" + key.upper(),))

    @unittest.skipUnless(HOST, "加 --host 验证 Pure 算法、姿态解算和设备协议")
    def test_host_pure_algorithms(self):
        project = self.create(PURE)
        user = project / "User_File"
        algo = list((user / "1_Middleware/Algorithm").rglob("*.c"))
        self.host_exe(project, "pure_algorithms_test", algo)
        imu = user / "2_Device/BSP/BMI088"
        self.host_exe(project, "pure_imu_test",
                      [*algo, imu / "Accel/bsp_bmi088_accel.c", imu / "Gyro/bsp_bmi088_gyro.c",
                       imu / "bsp_bmi088_fusion.c"])
        devices = [src for folder in ("Motor", "Plotter", "Powermeter")
                   for src in (user / "2_Device" / folder).rglob("*.c")]
        self.host_exe(project, "pure_devices_test", [*algo, *devices])

    def run_pure_hal(self, config):
        project = self.create(config)
        user = project / "User_File"
        enabled = gen._compiled_modules(validate(config)["enabled"])
        sources = [user / src for key in sorted(enabled)
                   for src in gen.MODULES[key]["files"] if src.endswith(".c")]
        sources.extend([project / gen.GENERATED / "app_generated.c",
                        user / "4_Task/tsk_config_and_callback.c", user / "4_Task/tsk_background.c",
                        user / "4_Task/tsk_motor.c", project / "USB_DEVICE/App/usbd_cdc_if.c",
                        *[Path(__file__).with_name("pure_" + name + "_test.c")
                          for name in ("board", "bus", "flash")]])
        self.host_exe(project, "pure_hal_test", sources, hal=True)

    @unittest.skipUnless(HOST, "加 --host 验证实际 STM32 HAL 声明与纯净、扩展两种回调路径")
    def test_host_pure_callbacks(self):
        for config in (PURE, PURE_HAL):
            self.run_pure_hal(config)

    @unittest.skipUnless(HOST, "加 --host 从 DMA 接收中断到 CAN 合帧验证 Pure 集成")
    def test_host_pure_drive(self):
        # 默认底盘使用同一组输入验证 USB 关闭、VOFA 原车 22 路和额外诊断两路。
        for cfg in (dict(CHASSIS, modules=[*CHASSIS["modules"], "usb"]),
                    with_vofa(dict(layout_drive("omni3"), project_name="ThreeWheels"), VOFA_THREE),
                    dict(layout_drive("mecanum4"), project_name="Mecanum", modules=[*CHASSIS["modules"], "usb"]),
                    dict(DEFAULT_CHASSIS, project_name="Baseline"),
                    with_vofa(dict(DEFAULT_CHASSIS, project_name="DefaultChassis")),
                    with_vofa(dict(DEFAULT_CHASSIS, project_name="Diagnostics"),
                              VOFA_KEYS + ["drive_state","missed_ticks"])):
            self.run_pure_hal(dict(cfg, modules=[*cfg["modules"], "pure", "bmi088", "w25q64"]))

    @unittest.skipUnless(HOST, "加 --host 模拟底盘主循环")
    def test_host_chassis(self):
        for cfg in (CHASSIS, dict(DEFAULT_CHASSIS, project_name="DefaultChassis"), dict(direct_drive(), project_name="Translation"),
                    dict(direct_drive(), project_name="Monitor", modules=["can1", "chassis", "hwt101ct"]),
                    mixed_drive()):
            mixed = cfg["project_name"] == "Mixed"
            project = self.create(cfg)
            user = project / "User_File"
            (project / "iwdg.h").write_text(
                "#define hiwdg1 0\n#define HAL_IWDG_Refresh(p) (0)\n", encoding="utf-8")
            sources = [user / gen.GENERATED.name / "app_generated.c",
                       user / "4_Task/tsk_motor.c"]
            if not mixed:
                sources.append(user / "4_Task/tsk_background.c")
                sources.append(user / "1_Middleware/Driver/WDG/drv_wdg.c")
            for key in validate(cfg)["enabled"]:
                if key not in ("board", "timestamp", "can", "serial"):
                    sources.extend(user / p for p in gen.MODULES[key]["files"] if p.endswith(".c"))
            test = "chassis_mixed_test.c" if mixed else "chassis_test.c"
            exe = project / "test-chassis.exe"
            subprocess.run(["gcc", "-std=c11", "-DDM02_GENERATED", "-Wall", "-Wextra", "-Werror",
                            "-I" + str(project),
                            *["-I" + str(p) for p in sorted({p.parent for p in user.rglob("*.h")})],
                            str(Path(__file__).with_name(test)), *map(str, sources),
                            "-o", str(exe), "-lm"], check=True)
            subprocess.run([str(exe)], check=True, cwd=project)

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
