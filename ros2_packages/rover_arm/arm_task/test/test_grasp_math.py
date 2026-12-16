import math

import pytest

from arm_task.grasp_math import (
    target_to_polar, check_reachable, gripper_hold_target, require_range)


def test_target_to_polar_front():
    d, a = target_to_polar(0.20, 0.0)
    assert d == pytest.approx(0.20)
    assert a == pytest.approx(0.0)


def test_target_to_polar_left():
    d, a = target_to_polar(0.0, 0.20)
    assert d == pytest.approx(0.20)
    assert a == pytest.approx(math.pi / 2)


def test_reachable_front_20cm():
    ok, _ = check_reachable(0.20, 0.0)
    assert ok


def test_too_close_and_too_far():
    assert not check_reachable(0.05, 0.0)[0]
    assert not check_reachable(0.40, 0.0)[0]


def test_rear_left_exceeds_j1_limit():
    # 左后方 160° 需要 J1 ≈ 179°，超出 ±168°
    ok, msg = check_reachable(0.20, math.radians(160))
    assert not ok and "J1" in msg


def test_hold_target_closing_decreases():
    # 张开 100，碰到物体 40 → 再紧 5 → 35
    assert gripper_hold_target(100, 40, 5) == 35


def test_hold_target_closing_increases():
    # 如果夹爪闭合时数值变大
    assert gripper_hold_target(0, 60, 5) == 65


def test_hold_target_clamped():
    assert gripper_hold_target(100, 2, 5) == 0


def test_require_range():
    assert require_range("x", 5, 0, 10) == 5
    with pytest.raises(ValueError):
        require_range("x", 11, 0, 10)
