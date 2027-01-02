"""网页和导出共用同一个校验入口。ID 按本仓库驱动的实际组帧规则计算。"""

import json
import math
import re
from pathlib import Path

if __package__:
    from .geometry import wheel_rows
else:
    from geometry import wheel_rows

HERE = Path(__file__).resolve().parent
MANIFEST = json.loads((HERE / "manifest.json").read_text(encoding="utf-8"))
MODULES = MANIFEST["modules"]
DRIVERS = MANIFEST["drivers"]
FIELDS = MANIFEST["fields"]
RULES = MANIFEST["rules"]


def _number(value, field, key):
    # 只有 ID 接受十六进制输入，避免把空字符串或布尔值当作有效数字。
    if key in ("id", "master_id", "tx_id", "rx_id") and isinstance(value, str):
        if re.fullmatch(r"0[xX][0-9a-fA-F]{1,8}", value):
            value = int(value, 16)
        elif re.fullmatch(r"[0-9]{1,10}", value):
            value = int(value)
    if (type(value) not in (int, float)
            or (field["type"] == "integer" and type(value) is not int)
            or not field["min"] <= value <= field["max"]):
        raise ValueError(f'{field["label"]} 应为 {field["min"]} 至 {field["max"]} 的'
                         + ("整数" if field["type"] == "integer" else "数值"))
    return value


def _motor(raw, legacy):
    if not isinstance(raw, dict):
        raise ValueError("实例必须是对象")
    name = raw.get("name")
    if (not isinstance(name, str) or not re.fullmatch(FIELDS["name"]["pattern"], name)
            or name.upper() == "COUNT"):
        raise ValueError("名称需以英文字母开头，限 32 位字母、数字和下划线，不能使用 COUNT")
    if raw.get("bus") not in MANIFEST["buses"]:
        raise ValueError("需选择 CAN1、CAN2 或 CAN3")
    kind = raw.get("driver")
    if not isinstance(kind, str) or kind not in DRIVERS:
        raise ValueError("未选择有效的电机驱动")
    spec = DRIVERS[kind]
    mode = raw.get("mode")
    if not isinstance(mode, str) or mode not in spec["modes"]:
        raise ValueError("请设置该驱动支持的控制模式")

    keys = spec["fields"] + spec["modes_extra"].get(mode, [])
    if kind == "dji" and legacy:
        if "gear_ratio" in raw:
            raise ValueError("旧版配置没有大疆减速比，使用输出轴 rad/s 请设 schema_version 为 2")
        if mode == "speed":
            raw = {"limit": 500, "kp": 1, **raw}
    unknown = set(raw) - set(keys) - {"driver", "bus", "name", "tx_id", "rx_id"}
    if unknown:
        raise ValueError("当前模式不接受参数 " + ", ".join(sorted(unknown)))
    m = {"name": name, "bus": raw["bus"], "driver": kind}
    for key in keys:
        field = FIELDS[key]
        if field["type"] == "enum":
            if not isinstance(raw.get(key), str) or raw[key] not in spec[field["source"]]:
                raise ValueError("请检查" + field["label"])
            m[key] = raw[key]
        else:
            if key in ("id", "master_id") and key not in raw:
                raise ValueError("请填写" + field["label"])
            default = spec.get("defaults", {}).get(key, field["default"])
            if key == "gear_ratio" and kind == "dji":
                default = spec["ratios"][m["model"]]
            if key == "limit":
                default = spec["limits"][mode][0]
            if key == "period_ms":
                default = spec["period_ms"]
            m[key] = _number(raw.get(key, default), field, key)

    max_id = 7 if m.get("model", "").startswith("DJI_GM") else spec["id_max"]
    if m["id"] > max_id:
        raise ValueError(f"电机编号超出 1 至 {max_id} 的范围")
    if mode != "HT_BRAKE" and m["limit"] <= 0:
        raise ValueError("目标限幅必须大于 0")
    if kind == "dji":
        if legacy and mode == "speed":
            # v1 的输入为转子 rpm，PID 输出仍为电调刻度。误差与增益反向换算。
            factor = math.tau / (60 * m["gear_ratio"])
            m["limit"] = _number(m["limit"] * factor, FIELDS["limit"], "limit")
            for key in ("kp", "ki", "kd"):
                m[key] = _number(m[key] / factor, FIELDS[key], key)
        scale = {"DJI_M2006": 10000, "DJI_GM6020_VOLTAGE": 25000}.get(m["model"], 16384)
        if m["limit" if mode == "raw" else "output_limit"] > scale:
            raise ValueError(f"原始控制量或 PID 输出限幅不能大于 {scale}")
    elif kind == "dm":
        maximum = m[{"DM_MODE_MIT": "t_max", "DM_MODE_VELOCITY": "v_max"}.get(mode, "p_max")]
        if (m["limit"] > maximum or m.get("speed_limit", 0) > m["v_max"]
                or m.get("current_limit", 0) > m["i_max"]
                or (mode == "DM_MODE_EMIT" and m["speed_limit"] > 655.35)):
            raise ValueError("目标、速度或电流上限超过达妙驱动的配置量程")
    elif kind == "dm_group":
        full = m["full_current_a"] * m["gear_ratio"] * m["torque_per_amp"]
        if m.get("output_limit", m["limit"]) > full:
            raise ValueError(f"力矩上限超出配置满量程 {full:.4g} N·m")
    else:
        rpm, torque = (40, 2) if m["model"] == "HT_4530" else (50, 6)
        speed = rpm * math.tau / 60
        maximum = {"HT_BRAKE": 0, "HT_VELOCITY": speed, "HT_TORQUE": torque}.get(
            mode, 32760 * math.tau / 10000)
        if (m["limit"] > maximum or m.get("speed_limit", 0) > speed
                or m.get("torque_limit", 0) > torque):
            raise ValueError("目标、速度或力矩上限超过高擎型号的量程")
    return m


def _address(m):
    """一台电机可能使用多个报文。SDK 小站号按 ht_decode 同时占用两种反馈帧。"""
    kind, n = m["driver"], m["id"]
    rule = RULES[kind]
    tx_ext = False
    formats = [False]
    family, slot, query = None, None, None
    if kind == "dji":
        gimbal = m["model"].startswith("DJI_GM")
        family = ("gimbal_current" if m["model"].endswith("CURRENT") else
                  "gimbal_voltage") if gimbal else "c6"
        tx, rx = rule[family][(n - 1) // 4], rule["feedback"][int(gimbal)] + n
        slot = (n - 1) % 4
    elif kind == "dm_group":
        tx, rx = rule["tx"][(n - 1) // 4], rule["rx_base"] + n
        family, slot = "dm_group", (n - 1) % 4
    elif kind == "dm":
        tx, rx = n + rule["offset"][m["mode"]], m["master_id"]
        query = rule["query"]
    else:
        tx_ext = m["protocol"] == "HT_S2"
        tx = (rule["s2_tx"] if tx_ext else 0) | n
        rx = (rule["s2_rx"] if tx_ext else 0) | (n << rule["rx_shift"])
        formats = [True] if rx > 0x7FF else [False, True]
        if not tx_ext:
            query = rule["sdk_query"] | n
    return dict(bus=m["bus"], tx_id=tx, rx_id=rx, tx_extended=tx_ext,
                rx_extended=formats, query_id=query, family=family, slot=slot)


def _reserve(used, m, addr):
    """在 (总线、帧格式、ID) 下判定占用，独立记录发送组的每个槽位。"""
    def claim(identifier, ext, role, family=None, slot=None):
        key = m["bus"], ext, identifier
        entries = used.setdefault(key, [])
        for owner, old_role, old_family, old_slot in entries:
            if family and family == old_family and slot != old_slot and old_role == role:
                continue
            reason = "共享帧槽位重复" if family and family == old_family else (
                "共享帧协议不兼容" if family and old_family else f"{old_role}/{role} 冲突")
            fmt = "扩展帧" if ext else "标准帧"
            raise ValueError(f'{m["bus"]} {fmt} 0x{identifier:03X} {reason}，与 {owner} 重叠')
        entries.append((m["name"], role, family, slot))

    claim(addr["tx_id"], addr["tx_extended"], "TX", addr["family"], addr["slot"])
    for ext in addr["rx_extended"]:
        claim(addr["rx_id"], ext, "RX")
    if addr["query_id"] is not None:
        # 达妙共用标准帧 0x7FF，载荷中的站号也必须唯一。
        claim(addr["query_id"], m["driver"] == "ht", "查询", "query", m["id"])


def _deployment(key, raw, motors):
    spec = MANIFEST["deployment"][key]
    # 旧版右 X 和 SWB 的校准项可导入，校验后不再写入新配置。
    legacy = MANIFEST["deployment"]["legacy_remote"] if key == "remote" else {}
    fields = spec | legacy
    if not isinstance(raw, dict):
        raise ValueError("请检查配置字段")
    values = {}
    extra = set()
    if key == "chassis":
        layout = raw.get("layout", "omni4")
        layouts = MANIFEST["deployment"]["layouts"]
        if not isinstance(layout, str) or layout not in layouts:
            raise ValueError("未知底盘布局")
        extra = {"wheels", "profile", "layout"}
        if "layout" in raw:
            values["layout"] = layout
            fields = fields | layouts[layout]["fields"]
    if set(raw) - set(fields) - extra:
        raise ValueError("请检查配置字段")
    # 缺省时保留已有自定义工程的控制逻辑，不按数值猜测电机模式。
    if key == "chassis" and "profile" in raw:
        if raw["profile"] not in ("default", "custom"):
            raise ValueError("底盘模式须为 default 或 custom")
        values["profile"] = raw["profile"]
    for name, field in fields.items():
        if name in legacy and name not in raw:
            continue
        value = raw[name] if name in raw else field["default"]
        kind = field["type"]
        if kind == "channel":
            if type(value) is not int or not 1 <= value <= 16:
                raise ValueError(field["label"] + " 通道须为 1 至 16")
        elif kind == "direction":
            if type(value) is not int or value not in (-1, 1):
                raise ValueError(field["label"] + " 须为 +1 或 -1")
        elif kind == "boolean":
            if type(value) is not bool:
                raise ValueError(field["label"] + " 须为布尔值")
        else:
            value = _number(value, field, name)
        if name not in legacy:
            values[name] = value

    if key == "remote":
        channels = [values[k] for k, f in spec.items() if f["type"] == "channel"]
        if len(set(channels)) != len(channels):
            raise ValueError("遥控通道重复，请为各功能分配独立通道")
        if values["dead_zone"] >= values["stick_range"]:
            raise ValueError("死区必须小于摇杆单侧量程")
        return values

    wheels = raw.get("wheels")
    count = layouts[layout].get("count")
    if not isinstance(wheels, list) or len(wheels) not in (3, 4) or (count and len(wheels) != count):
        raise ValueError(f"当前布局需要绑定 {count or '3 或 4'} 台速度模式电机")
    if values.get("profile") == "default" and (
            layout != "omni4" or values.get("mount_angle_rad", math.pi/4) != math.pi/4):
        raise ValueError("原车控制仅支持 π/4 四轮全向，其他布局请使用 profile=custom")
    geometry = MANIFEST["deployment"]["wheel_geometry"] if layout == "custom" else {}
    by_name = {m["name"]: m for m in motors}
    values["wheels"] = []
    seen = set()
    for i, wheel in enumerate(wheels, 1):
        if not isinstance(wheel, dict) or set(wheel) - {"axis", "direction"} - set(geometry):
            raise ValueError(f"轮 {i} 配置无效")
        axis, direction = wheel.get("axis"), wheel.get("direction", 1)
        if not isinstance(axis, str) or axis not in by_name:
            raise ValueError(f"轮 {i} 未绑定有效电机")
        if axis in seen:
            raise ValueError(f"轮 {i} 重复绑定 {axis}")
        if by_name[axis]["mode"] not in MANIFEST["deployment"]["velocity_modes"]:
            raise ValueError(f"轮 {i} 的 {axis} 需要速度模式")
        if type(direction) is not int or direction not in (-1, 1):
            raise ValueError(f"轮 {i} 方向须为 +1 或 -1")
        seen.add(axis)
        binding = dict(axis=axis, direction=direction)
        for name, field in geometry.items():
            if name == "radius_mm" and name not in wheel:
                continue
            try:
                binding[name] = _number(wheel.get(name, field.get("default")), field, name)
            except ValueError as exc:
                raise ValueError(f"轮 {i} {exc}") from exc
        values["wheels"].append(binding)
    wheel_rows(values)
    return values


def _supports_original_control(setup, motors):
    """仅判断固件专用控制能否执行本次配置，不限制几何、方向、限速和 PI 调参。"""
    # dvc_remote.c 的原车分支固定使用 4.3139 刻度/度。
    if setup["remote"]["angle_scale"] != MANIFEST["deployment"]["remote"]["angle_scale"]["default"]:
        return False
    # tsk_motor.c 对 CAN1 0x200 整帧计算，chassis_wheel_current 只支持正 Ki 的 PI。
    by_name = {m["name"]: m for m in motors}
    for wheel in setup["chassis"]["wheels"]:
        motor = by_name[wheel["axis"]]
        if (motor["driver"] != "dji" or motor["model"] != "DJI_M3508" or motor["mode"] != "speed"
                or motor["bus"] != "CAN_BUS_1" or motor["id"] > 4
                or motor["gear_ratio"] != DRIVERS["dji"]["ratios"]["DJI_M3508"]
                or motor["ki"] <= 0 or motor["kd"] != 0):
            return False
    return True


def _usb_vofa(raw, setup):
    """按原车信号表固定顺序，勾选顺序不影响 VOFA 的通道号。"""
    spec = MANIFEST["usb_vofa"]
    if not isinstance(raw, dict) or set(raw) - {"channels", "period_ms"}:
        raise ValueError("请检查 USB VOFA 配置字段")
    period = raw.get("period_ms", spec["default_period_ms"])
    if type(period) is not int or period not in spec["periods_ms"]:
        raise ValueError("请选择有效的 VOFA 发送周期")
    selected = raw.get("channels")
    if not isinstance(selected, list) or not selected or not all(isinstance(k, str) for k in selected):
        raise ValueError("请至少选择一个 VOFA 信号")
    allowed = []
    for group in spec["groups"]:
        src = group["source"]
        if src in setup or (src == "heading" and setup.get("chassis", {}).get("heading")):
            allowed.extend(k for k in group["signals"]
                           if k != "wheel_4" or len(setup["chassis"]["wheels"]) == 4)
    channels = [k for k in allowed if k in selected]
    if len(channels) != len(selected):
        raise ValueError("VOFA 信号重复、未知或缺少对应的遥控器、底盘或航向反馈")
    return {"period_ms": period, "channels": channels}


def validate(config):
    errors, frames, groups, used, seen = [], [], {}, {}, set()
    result = {"ok": False, "errors": errors, "frames": frames, "enabled": [], "added": []}
    if not isinstance(config, dict):
        errors.append("配置必须是 JSON 对象")
        return result
    version = config.get("schema_version")
    legacy = version == 1
    if type(version) is not int or version not in (1, MANIFEST["schema_version"]):
        errors.append("工程配置版本不匹配")
    if set(config) - {"schema_version", "project_name", "modules", "motors", "remote", "chassis", "usb_vofa"}:
        errors.append("配置含不支持的字段，请检查版本")
    name = config.get("project_name")
    if (not isinstance(name, str) or not re.fullmatch(MANIFEST["project"]["pattern"], name)
            or re.fullmatch(r"(?i:con|prn|aux|nul|com[1-9]|lpt[1-9]|all|clean|help|install|test|"
                            r"package|edit_cache|rebuild_cache|stm32cubemx|STM32_Drivers|USB_Device_Library)", name)):
        errors.append("工程名需为非保留名称，字母开头，限 48 位英文、数字、下划线或短横线")
    requested = config.get("modules")
    if not isinstance(requested, list) or not all(isinstance(k, str) and k in MODULES for k in requested):
        errors.append("modules 应为已知模块名称的数组")
        return result
    enabled = set(requested)
    enabled.update(k for k, spec in MODULES.items() if spec.get("required"))
    instances = config.get("motors")
    if not isinstance(instances, list) or len(instances) > MANIFEST["project"]["max_motors"]:
        errors.append(f'motors 应为数组，最多 {MANIFEST["project"]["max_motors"]} 个实例')
        return result
    motors = []
    for index, raw in enumerate(instances):
        frames.append(None)
        try:
            m = _motor(raw, legacy)
            motors.append(m)
            kind, bus = m["driver"], m["bus"]
            enabled.add(kind)
            enabled.update(DRIVERS[kind].get("dependencies", {}).get(m["mode"], []))
            # 添加实例时界面自动勾选总线。明确关闭后不静默开启，留给用户重新分配。
            if "can" + bus[-1] not in enabled:
                errors.append(f'{m["name"]} 挂载的 CAN{bus[-1]} 未开启')
            key = m["name"].upper()
            if key in seen:
                raise ValueError("实例名重复，生成 C 枚举时不区分大小写")
            seen.add(key)
            addr = frames[-1] = _address(m)
            for field in ("tx_id", "rx_id"):
                if field in raw and _number(raw[field], FIELDS[field], field) != addr[field]:
                    raise ValueError(f'{field} 与驱动规定的 0x{addr[field]:X} 不一致')
            _reserve(used, m, addr)
            if addr["family"]:
                group = groups.setdefault((bus, addr["tx_id"]), {
                    "bus": bus, "driver": kind, "number": (m["id"] - 1) // 4 + 1,
                    "axes": [None] * 4})
                group["axes"][addr["slot"]] = key
        except ValueError as exc:
            label = raw.get("name") if isinstance(raw, dict) else ""
            errors.append(f"电机 {index + 1} {label or ''} · {exc}")

    deployment = {}
    if legacy and enabled.intersection({"chassis", "remote", "hwt101ct"}):
        errors.append("底盘与遥控模块需要 schema_version 2")
    for key in ("chassis", "remote"):
        if key in enabled or (key == "remote" and "chassis" in enabled):
            try:
                deployment[key] = _deployment(key, config.get(key, {}), motors)
                if deployment[key].get("heading"):
                    enabled.add("hwt101ct")
            except ValueError as exc:
                errors.append(f'{MODULES[key]["label"]} · {exc}')
        elif key in config:
            errors.append(f'请启用 {MODULES[key]["label"]} 或移除对应配置')

    if not errors and deployment.get("chassis", {}).get("profile") == "default":
        if not _supports_original_control(deployment, motors):
            deployment["chassis"]["profile"] = "custom"

    if "usb_vofa" in enabled:
        try:
            deployment["usb_vofa"] = _usb_vofa(config.get("usb_vofa", {}), deployment)
        except ValueError as exc:
            errors.append(str(exc))
    elif "usb_vofa" in config:
        errors.append("请启用 USB VOFA 或移除对应配置")

    pending = list(enabled)
    while pending:
        spec = MODULES[pending.pop()]
        if not spec.get("available", True):
            errors.append(f'{spec["label"]} 未启用，{spec["reason"]}')
        for dep in spec["depends"]:
            if dep not in enabled:
                enabled.add(dep)
                pending.append(dep)

    result["enabled"] = [k for k in MODULES if k in enabled]
    result["added"] = [k for k in result["enabled"] if k not in requested and not MODULES[k].get("required")]
    if not errors:
        result.update(ok=True, migrated=legacy, groups=list(groups.values()), config={
            "schema_version": MANIFEST["schema_version"], "project_name": name,
            "modules": [k for k in MODULES if k in requested], "motors": motors, **deployment})
    return result
