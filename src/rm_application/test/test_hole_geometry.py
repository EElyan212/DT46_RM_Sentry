import math

import pytest

from rm_application.hole_geometry import (
    cumulative_lengths,
    find_tunnel_entry_side,
    first_entry_arc_length,
    point_in_rect,
    project_robot_on_path,
    segment_rect_entry,
    segment_rect_interval,
)


RECT = (1.0, 2.0, 1.0, 2.0)


def test_point_in_rect():
    assert point_in_rect(1.5, 1.5, *RECT)
    assert point_in_rect(1.0, 1.0, *RECT)
    assert not point_in_rect(0.9, 1.5, *RECT)
    assert not point_in_rect(2.1, 1.5, *RECT)


def test_segment_enters_from_left():
    t = segment_rect_entry((0.0, 1.5), (3.0, 1.5), RECT)
    assert t is not None
    assert math.isclose(t, 1.0 / 3.0)


def test_segment_enters_from_right():
    t = segment_rect_entry((3.0, 1.5), (0.0, 1.5), RECT)
    assert t is not None
    assert math.isclose(t, 1.0 / 3.0)


def test_segment_enters_from_bottom():
    t = segment_rect_entry((1.5, 0.0), (1.5, 3.0), RECT)
    assert t is not None
    assert math.isclose(t, 1.0 / 3.0)


def test_segment_enters_from_top():
    t = segment_rect_entry((1.5, 3.0), (1.5, 0.0), RECT)
    assert t is not None
    assert math.isclose(t, 1.0 / 3.0)


def test_segment_starts_inside():
    interval = segment_rect_interval((1.5, 1.5), (3.0, 1.5), RECT)
    assert interval is not None
    assert math.isclose(interval[0], 0.0)


def test_segment_misses_rect():
    assert segment_rect_entry((0.0, 0.0), (0.5, 0.5), RECT) is None


def test_segment_tangent_to_corner():
    assert segment_rect_entry((0.0, 2.0), (2.0, 0.0), RECT) is not None


def test_cumulative_lengths():
    lengths = cumulative_lengths([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)])
    assert lengths == [0.0, 1.0, 2.0]


def test_project_robot_on_path():
    points = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]
    cumulative = cumulative_lengths(points)
    progress, index, t = project_robot_on_path(
        points, cumulative, (0.5, 0.2)
    )
    assert index == 0
    assert math.isclose(t, 0.25)
    assert math.isclose(progress, 0.5)


def test_project_robot_on_path_with_hint():
    points = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]
    cumulative = cumulative_lengths(points)
    progress, index, _ = project_robot_on_path(
        points, cumulative, (2.0, 1.0), hint_index=1
    )
    assert index == 1
    assert math.isclose(progress, 3.0)


def test_first_entry_from_left():
    points = [(0.0, 1.5), (3.0, 1.5)]
    cumulative = cumulative_lengths(points)
    entry = first_entry_arc_length(points, cumulative, RECT)
    assert entry is not None
    assert math.isclose(entry, 1.0)


def test_first_entry_from_right():
    points = [(3.0, 1.5), (0.0, 1.5)]
    cumulative = cumulative_lengths(points)
    entry = first_entry_arc_length(points, cumulative, RECT)
    assert entry is not None
    assert math.isclose(entry, 1.0)


def test_first_entry_when_path_starts_inside():
    points = [(1.5, 1.5), (3.0, 1.5)]
    cumulative = cumulative_lengths(points)
    entry = first_entry_arc_length(points, cumulative, RECT)
    assert entry is not None
    assert math.isclose(entry, 0.0)


def test_first_entry_returns_none_when_missing_rect():
    points = [(0.0, 0.0), (0.5, 0.5)]
    cumulative = cumulative_lengths(points)
    assert first_entry_arc_length(points, cumulative, RECT) is None


@pytest.mark.parametrize("points, expected", [
    ([(1.5, 0.0), (1.5, 1.5), (1.5, 3.0)], "A"),
    ([(1.5, 3.0), (1.5, 1.5), (1.5, 0.0)], "B"),
    # 稀疏路径中没有洞内采样点，也能通过线段识别完整穿越
    ([(1.5, 0.0), (1.5, 3.0)], "A"),
    ([(1.5, 3.0), (1.5, 0.0)], "B"),
    # 路径点落在洞口边界，或出现重复点，不改变入口方向
    ([(1.5, 0.0), (1.5, 1.0), (1.5, 2.0), (1.5, 3.0)], "A"),
    ([(1.5, 0.0), (1.5, 1.5), (1.5, 1.5), (1.5, 3.0)], "A"),
    # 非竖直路径也按实际交点判定，不能只看线段 y 的变化方向
    ([(1.2, 0.0), (1.8, 3.0)], "A"),
    ([(1.8, 3.0), (1.2, 0.0)], "B"),
    # 同侧进出、侧边穿越、绕行都不能作为完整过洞路径
    ([(1.5, 0.0), (1.5, 1.5), (1.5, 0.0)], None),
    ([(0.0, 1.5), (3.0, 1.5)], None),
    ([(0.0, 1.5), (1.5, 1.5), (1.5, 3.0)], None),
    ([(0.0, 0.0), (0.0, 3.0)], None),
    # 沿边界和只碰角点不算进入洞内部
    ([(1.0, 0.0), (1.0, 3.0)], None),
    ([(0.0, 2.0), (2.0, 0.0)], None),
    # 从角点穿入存在洞口歧义，不接受为正常入口
    ([(0.0, 0.0), (1.0, 1.0), (1.5, 1.5), (1.5, 3.0)], None),
    # 起终点必须在洞外，出洞后重新进入也不作为一次正常穿越
    ([(1.5, 1.5), (1.5, 3.0)], None),
    ([(1.5, 0.0), (1.5, 1.5)], None),
    ([(1.5, 1.0), (1.5, 3.0)], None),
    ([(1.5, 0.0), (1.5, 3.0), (1.5, 0.0)], None),
])
def test_tunnel_entry_side(points, expected):
    assert find_tunnel_entry_side(points, RECT) == expected


@pytest.mark.parametrize("points, rect, tolerance", [
    ([], RECT, 1e-6),
    ([(1.5, 0.0)], RECT, 1e-6),
    ([(math.nan, 0.0), (1.5, 3.0)], RECT, 1e-6),
    ([(1.5, 0.0), (1.5, math.inf)], RECT, 1e-6),
    ([(1.5,), (1.5, 3.0)], RECT, 1e-6),
    ([(1.5, 0.0), (1.5, 3.0)], (2.0, 1.0, 1.0, 2.0), 1e-6),
    ([(1.5, 0.0), (1.5, 3.0)], (1.0, 2.0, 2.0, 1.0), 1e-6),
    ([(1.5, 0.0), (1.5, 3.0)], (1.0, 2.0, 1.0, math.nan), 1e-6),
    ([(1.5, 0.0), (1.5, 3.0)], (1.0, 2.0, 1.0), 1e-6),
    ([(1.5, 0.0), (1.5, 3.0)], RECT, 0.0),
    ([(1.5, 0.0), (1.5, 3.0)], RECT, math.inf),
])
def test_tunnel_entry_rejects_invalid_input(points, rect, tolerance):
    assert find_tunnel_entry_side(points, rect, tolerance) is None


def test_tunnel_entry_with_current_hole_coordinates():
    rect = (-0.5, 0.5, 1.41, 2.5)
    points = [(-0.08, 0.7), (-0.08, 1.8), (-0.08, 3.2)]
    assert find_tunnel_entry_side(points, rect) == "A"
    assert find_tunnel_entry_side(points[::-1], rect) == "B"
