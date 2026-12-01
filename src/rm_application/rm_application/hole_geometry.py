"""
纯几何计算工具：点/线段与洞矩形的相交判断。

hole_detector 只使用 point_in_rect 判断机器人是否在洞内，
路线规划接口使用 find_tunnel_entry_side 检查完整穿洞并确定入口侧。
"""

import math


_EPS = 1e-12
_PROJECTION_WINDOW = 10
_PROJECTION_FALLBACK_DISTANCE = 1.0

# 判断机器人是否在规定的矩形内
def point_in_rect(x, y, x_min, x_max, y_min, y_max):
    return x_min <= x <= x_max and y_min <= y <= y_max

# 计算线段位于矩形内的参数范围
def segment_rect_interval(p0, p1, rect):
    x_min, x_max, y_min, y_max = rect
    x0, y0 = p0
    x1, y1 = p1
    dx = x1 - x0
    dy = y1 - y0

    # 参数只表示当前线段的位置，0 为线段起点，1 为线段终点
    t0 = 0.0
    t1 = 1.0

    for p, q in (
        #以下是矩形的四条线
        (-dx, x0 - x_min),
        (dx, x_max - x0),
        (-dy, y0 - y_min),
        (dy, y_max - y0),
    ):
        if abs(p) <= _EPS:
            if q < 0.0:
                return None
            continue

        r = q / p
        if p < 0.0:
            if r > t1:
                return None
            if r > t0:
                t0 = r
        else:
            if r < t0:
                return None
            if r < t1:
                t1 = r

    if t0 > t1:
        return None

    return t0, t1


def segment_rect_entry(p0, p1, rect):
    interval = segment_rect_interval(p0, p1, rect)
    if interval is None:
        return None
    return interval[0]


# 根据完整穿洞路径确定本次入口侧
def find_tunnel_entry_side(points, rect, tolerance=1e-6):
    # 路径至少包含两个点，矩形边界和坐标必须有效
    if len(points) < 2 or len(rect) != 4:
        return None

    if not math.isfinite(tolerance) or tolerance <= 0.0:
        return None

    if not all(math.isfinite(value) for value in rect):
        return None

    if not all(
        len(point) == 2 and all(math.isfinite(value) for value in point)
        for point in points
    ):
        return None

    x_min, x_max, y_min, y_max = rect
    if x_min >= x_max or y_min >= y_max:
        return None

    # 本次要求从洞外完整穿到另一侧，起点和终点不能在洞内或边界上
    if point_in_rect(*points[0], *rect) or point_in_rect(*points[-1], *rect):
        return None

    def mouth_side(point):
        # 当前洞沿 y 轴穿越，矩形左右边和角点不作为洞口
        x, y = point

        if not x_min + tolerance < x < x_max - tolerance:
            return None

        if abs(y - y_min) <= tolerance:
            return "A"

        if abs(y - y_max) <= tolerance:
            return "B"

        return None

    # 保存路径进入和离开洞矩形的位置
    entry_point = None
    exit_point = None

    # 用沿路径的距离判断洞内路段是否连续
    path_distance = 0.0
    last_inside_end = None

    for p0, p1 in zip(points, points[1:]):
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        length = math.hypot(dx, dy)
        segment_start = path_distance
        path_distance += length

        # 重复路径点不参与穿越判断
        if length <= _EPS:
            continue

        # 复用已有函数，计算当前线段与洞矩形的相交范围
        interval = segment_rect_interval(p0, p1, rect)
        if interval is None:
            continue

        t_enter, t_exit = interval
        if t_exit <= t_enter:
            continue

        # 相交部分必须经过矩形内部，排除沿边界行驶或只碰角点
        t_middle = (t_enter + t_exit) / 2.0
        middle_x = p0[0] + t_middle * dx
        middle_y = p0[1] + t_middle * dy

        if not (x_min < middle_x < x_max and y_min < middle_y < y_max):
            continue

        inside_start = segment_start + t_enter * length
        if last_inside_end is not None:
            # 两段洞内路径之间夹着洞外路程，说明离洞后又重新进入
            if inside_start - last_inside_end > tolerance:
                return None

        # 第一段洞内路径的起点，就是本次进入位置
        if entry_point is None:
            entry_point = (
                p0[0] + t_enter * dx,
                p0[1] + t_enter * dy,
            )

        # 持续更新，最终保留最后一段洞内路径的离开位置
        exit_point = (
            p0[0] + t_exit * dx,
            p0[1] + t_exit * dy,
        )
        last_inside_end = segment_start + t_exit * length

    if entry_point is None:
        return None

    # 只有 A 进 B 出或 B 进 A 出，才返回本次入口侧
    entry_side = mouth_side(entry_point)
    exit_side = mouth_side(exit_point)

    if (entry_side, exit_side) in (("A", "B"), ("B", "A")):
        return entry_side

    return None


def cumulative_lengths(points):
    if not points:
        return []

    lengths = [0.0]
    for i in range(1, len(points)):
        x0, y0 = points[i - 1]
        x1, y1 = points[i]
        lengths.append(lengths[-1] + math.hypot(x1 - x0, y1 - y0))
    return lengths


def _search_projection(points, cumulative, robot_xy, start_index, end_index):
    robot_x, robot_y = robot_xy
    best_distance_sq = math.inf
    best_index = start_index
    best_t = 0.0

    for i in range(start_index, end_index + 1):
        x0, y0 = points[i]
        x1, y1 = points[i + 1]
        dx = x1 - x0
        dy = y1 - y0
        segment_sq = dx * dx + dy * dy

        if segment_sq <= _EPS:
            t = 0.0
        else:
            t = ((robot_x - x0) * dx + (robot_y - y0) * dy) / segment_sq
            t = max(0.0, min(1.0, t))

        closest_x = x0 + t * dx
        closest_y = y0 + t * dy
        distance_sq = (
            (robot_x - closest_x) * (robot_x - closest_x)
            + (robot_y - closest_y) * (robot_y - closest_y)
        )

        if distance_sq < best_distance_sq:
            best_distance_sq = distance_sq
            best_index = i
            best_t = t

    segment_length = cumulative[best_index + 1] - cumulative[best_index]
    progress = cumulative[best_index] + best_t * segment_length
    return best_distance_sq, progress, best_index, best_t


def project_robot_on_path(
    points,
    cumulative,
    robot_xy,
    hint_index=None,
    local_window=_PROJECTION_WINDOW,
):
    if not points or not cumulative:
        return None

    if len(points) == 1:
        return 0.0, 0, 0.0

    last_index = len(points) - 2

    if hint_index is None:
        start_index = 0
        end_index = last_index
        local_search = False
    else:
        start_index = max(0, hint_index - local_window)
        end_index = min(last_index, hint_index + local_window)
        local_search = True

    best = _search_projection(
        points,
        cumulative,
        robot_xy,
        start_index,
        end_index,
    )

    if local_search and best[0] > _PROJECTION_FALLBACK_DISTANCE ** 2:
        full = _search_projection(
            points,
            cumulative,
            robot_xy,
            0,
            last_index,
        )
        if full[0] < best[0]:
            best = full

    return best[1], best[2], best[3]


def first_entry_arc_length(points, cumulative, rect):
    if not points or not cumulative:
        return None

    x_min, x_max, y_min, y_max = rect

    if len(points) == 1:
        x, y = points[0]
        if point_in_rect(x, y, x_min, x_max, y_min, y_max):
            return 0.0
        return None

    for i in range(len(points) - 1):
        interval = segment_rect_interval(points[i], points[i + 1], rect)
        if interval is None:
            continue

        t_enter = interval[0]
        segment_length = cumulative[i + 1] - cumulative[i]
        return cumulative[i] + t_enter * segment_length

    return None
