"""底盘逆解的几何部分。所有角度为 rad，轮心坐标和力臂为 mm。"""

from itertools import combinations
import math


def _round(value, scale):
    # 与浏览器共用舍入规则，消除 sin(π) 等三角函数的尾差。
    return math.floor(value * scale + 0.5) / scale


def wheel_rows(chassis):
    """生成每轮的 (kx, ky, arm_mm)，校验三个独立运动分量均可实现。"""
    layout = chassis.get("layout", "omni4")
    wheels = chassis["wheels"]
    if layout == "mecanum4":
        # +X 向右，+Y 向前。左前、右前、右后、左后，轮子正转均向前。
        half_x, half_y = chassis["track_mm"] / 2, chassis["wheelbase_mm"] / 2
        corners = [(-half_x, half_y, -1), (half_x, half_y, 1),
                   (half_x, -half_y, -1), (-half_x, -half_y, 1)]
    elif layout == "omni4":
        a = chassis.get("mount_angle_rad", math.pi / 4)
        angles = [a, math.pi - a, math.pi + a, -a]
    elif layout == "omni3":
        angles = [chassis["mount_angle_rad"] + i * math.tau / 3 for i in range(3)]

    rows, centers = [], []
    span = 0
    for i, wheel in enumerate(wheels):
        if layout == "custom":
            x, y = wheel["x_mm"], wheel["y_mm"]
            angle, slope = wheel["angle_rad"], math.tan(wheel["roller_rad"])
        elif layout == "mecanum4":
            x, y, slope = corners[i]
            angle = math.pi / 2
        else:
            angle, slope = angles[i], 0
            x = chassis["wheel_distance_mm"] * math.sin(angle)
            y = -chassis["wheel_distance_mm"] * math.cos(angle)
        # 自由滚动方向的法线除以其在主动方向上的投影。麦轮不能按单位向量归一化。
        c, s = math.cos(angle), math.sin(angle)
        kx = _round(c - slope * s, 1e9)
        ky = _round(s + slope * c, 1e9)
        arm = (_round(x * ky - y * kx, 1e6) if layout in ("custom", "mecanum4")
               else chassis["wheel_distance_mm"])
        if any(math.hypot(x - px, y - py) < 0.001 for px, py in centers):
            raise ValueError("轮心不能重合，请核对坐标和安装角")
        centers.append((x, y))
        span = max(span, abs(x), abs(y))
        rows.append((kx, ky, arm))

    # 旋转列用底盘尺寸无量纲化。任一三行子式非零才有三个独立自由度。
    def independent(a, b, c):
        det = (a[0] * (b[1]*c[2] - b[2]*c[1]) - a[1] * (b[0]*c[2] - b[2]*c[0])
               + a[2] * (b[0]*c[1] - b[1]*c[0]))
        return abs(det) > 1e-5 * span * math.prod(math.hypot(row[0], row[1]) for row in (a, b, c))

    if not any(independent(*triple) for triple in combinations(rows, 3)):
        raise ValueError("轮位或角度退化，无法独立实现 X、Y 平移和旋转")
    return rows
