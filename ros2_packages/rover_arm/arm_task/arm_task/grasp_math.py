"""
纯计算函数：不依赖 ROS，可以直接用已知输入做单元测试（见 test/test_grasp_math.py）。
单位遵守 REP-103：长度用米，角度用弧度（除非函数名里写明 _deg）。
"""
import math

ARM_LATERAL_OFFSET = 0.065   # myCobot 280 手臂平面相对底座中心的侧向偏移（米，URDF 数据）
J1_LIMIT_DEG = 168.0         # J1 限位（度）


def target_to_polar(x, y):
    """g_base 坐标系里的地面点 (x, y) → (离底座中心的距离 m, 方向 rad)。x 前、y 左。"""
    return math.hypot(x, y), math.atan2(y, x)


def check_reachable(distance, angle, min_distance=ARM_LATERAL_OFFSET + 0.02,
                    max_distance=0.24, j1_limit_deg=J1_LIMIT_DEG):
    """
    粗略判断地面目标能不能抓（不含碰撞检查，碰撞由 MoveIt 判断）。
    返回 (ok: bool, message: str)。
    """
    if distance <= min_distance:
        return False, f"目标太近：{distance:.3f} m（需要 > {min_distance:.3f} m）"
    if distance > max_distance:
        return False, f"目标太远：{distance:.3f} m（需要 ≤ {max_distance:.3f} m）"
    j1 = math.degrees(angle + math.asin(ARM_LATERAL_OFFSET / distance))
    j1 = (j1 + 180.0) % 360.0 - 180.0
    if abs(j1) > j1_limit_deg:
        return False, f"方向 {math.degrees(angle):.0f}° 需要 J1 转 {j1:.1f}°，超出 ±{j1_limit_deg:.0f}° 限位"
    return True, "ok"


def gripper_hold_target(open_value, contact_value, squeeze):
    """
    不堵转的夹紧目标：比"刚碰到物体"的位置再紧 squeeze。
    根据张开值和接触值自动判断闭合方向（闭合时数值变小还是变大）。
    open_value 未知（None）时，默认按"闭合 = 数值变小"处理。结果限制在 0~100。
    """
    direction = 1 if (open_value is not None and open_value < contact_value) else -1
    return int(max(0, min(100, contact_value + direction * squeeze)))


def require_range(name, value, lo, hi):
    """参数范围校验：超出范围直接报错，避免带着错误参数去动真机。"""
    if not lo <= value <= hi:
        raise ValueError(f"参数 {name}={value} 超出允许范围 [{lo}, {hi}]")
    return value
