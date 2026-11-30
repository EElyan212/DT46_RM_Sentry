"""过洞 Action 的纯逻辑测试。

只测试与 ROS 无关的判断函数：
  - 进入方向判断（只按 y 轴）
  - 位置分类（入口侧 / 洞内 / 出口侧）
  - 正常出洞与异常出洞的判定
  - 是否允许导航接手
"""

from rm_application.hole_behavior import (
    DIR_NEG_Y,
    DIR_POS_Y,
    DIR_UNKNOWN,
    POS_ENTRY_SAFE,
    POS_EXIT_SAFE,
    POS_INSIDE,
    POS_UNKNOWN,
    can_handover_for,
    classify_position,
    determine_entry_direction,
    is_normal_exit,
    is_on_entry_side,
)


Y_MIN = 1.41
Y_MAX = 2.5


def test_entry_from_positive_y_side_goes_negative_y():
    """机器人在 +y 侧，应沿 -y 穿洞。"""
    direction, reason = determine_entry_direction(
        3.0, Y_MIN, Y_MAX, False
    )
    assert direction == DIR_NEG_Y
    assert reason == ""


def test_entry_from_negative_y_side_goes_positive_y():
    """机器人在 -y 侧，应沿 +y 穿洞。"""
    direction, reason = determine_entry_direction(
        0.5, Y_MIN, Y_MAX, False
    )
    assert direction == DIR_POS_Y
    assert reason == ""


def test_entry_rejected_when_already_inside():
    direction, reason = determine_entry_direction(
        2.0, Y_MIN, Y_MAX, True
    )
    assert direction == DIR_UNKNOWN
    assert reason == "ALREADY_INSIDE"


def test_entry_rejected_when_on_hole_side():
    """y 在洞范围内但不在洞内：洞口侧面，兜底拒绝。"""
    direction, reason = determine_entry_direction(
        2.0, Y_MIN, Y_MAX, False
    )
    assert direction == DIR_UNKNOWN
    assert reason == "INVALID_START_POSE"


def test_position_inside_always_wins():
    assert classify_position(
        (0.0, 2.0), True, DIR_POS_Y, Y_MIN, Y_MAX
    ) == POS_INSIDE
    assert classify_position(
        (0.0, 2.0), True, DIR_NEG_Y, Y_MIN, Y_MAX
    ) == POS_INSIDE


def test_position_unknown_without_pose():
    assert classify_position(
        None, False, DIR_POS_Y, Y_MIN, Y_MAX
    ) == POS_UNKNOWN


def test_position_entry_and_exit_for_positive_y_entry():
    """从 -y 侧进入：入口侧是 y<min，出口侧是 y>max。"""
    assert classify_position(
        (0.0, 0.5), False, DIR_POS_Y, Y_MIN, Y_MAX
    ) == POS_ENTRY_SAFE
    assert classify_position(
        (0.0, 3.0), False, DIR_POS_Y, Y_MIN, Y_MAX
    ) == POS_EXIT_SAFE


def test_position_entry_and_exit_for_negative_y_entry():
    """从 +y 侧进入：入口侧是 y>max，出口侧是 y<min。"""
    assert classify_position(
        (0.0, 3.0), False, DIR_NEG_Y, Y_MIN, Y_MAX
    ) == POS_ENTRY_SAFE
    assert classify_position(
        (0.0, 0.5), False, DIR_NEG_Y, Y_MIN, Y_MAX
    ) == POS_EXIT_SAFE


def test_position_unknown_between_sides():
    assert classify_position(
        (0.0, 2.0), False, DIR_POS_Y, Y_MIN, Y_MAX
    ) == POS_UNKNOWN
    assert classify_position(
        (0.0, 2.0), False, DIR_UNKNOWN, Y_MIN, Y_MAX
    ) == POS_UNKNOWN


def test_normal_exit_only_on_opposite_side():
    # 沿 +y 穿洞，出口在 +y 侧
    assert is_normal_exit(3.0, DIR_POS_Y, Y_MIN, Y_MAX)
    assert not is_normal_exit(0.5, DIR_POS_Y, Y_MIN, Y_MAX)

    # 沿 -y 穿洞，出口在 -y 侧
    assert is_normal_exit(0.5, DIR_NEG_Y, Y_MIN, Y_MAX)
    assert not is_normal_exit(3.0, DIR_NEG_Y, Y_MIN, Y_MAX)

    assert not is_normal_exit(0.5, DIR_UNKNOWN, Y_MIN, Y_MAX)


def test_retreat_entry_side_check():
    assert is_on_entry_side(0.5, DIR_POS_Y, Y_MIN, Y_MAX)
    assert not is_on_entry_side(3.0, DIR_POS_Y, Y_MIN, Y_MAX)

    assert is_on_entry_side(3.0, DIR_NEG_Y, Y_MIN, Y_MAX)
    assert not is_on_entry_side(0.5, DIR_NEG_Y, Y_MIN, Y_MAX)

    assert not is_on_entry_side(0.5, DIR_UNKNOWN, Y_MIN, Y_MAX)


def test_handover_only_allowed_on_safe_sides():
    assert can_handover_for(POS_ENTRY_SAFE)
    assert can_handover_for(POS_EXIT_SAFE)
    assert not can_handover_for(POS_INSIDE)
    assert not can_handover_for(POS_UNKNOWN)
