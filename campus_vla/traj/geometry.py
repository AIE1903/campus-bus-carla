"""平面几何工具：折线弧长、投影、重采样与航向。

为什么单独一层
--------------
轨迹生成器和跟随器都要做同样的三件事：把点序列换成「沿路线的进度」、
把自车投影到路线上、按固定间距重采样。这三件事写错一个，误差就会以
「车总是偏半米」或「到站停不下」的形式出现，而且很难从日志里看出来。
所以抽成无状态函数，单独测。

坐标约定
--------
- 平面坐标单位米，``carla_world`` 世界系；
- 航向 = CARLA 的 yaw，角度制，``yaw=0`` 指向 +x，``yaw=90`` 指向 +y
  （即 +y 在 +x 的右侧）；
- 「横向偏移为正」= 该点在行进方向的**右侧**。用右向量
  ``(-sinθ, cosθ)`` 与位移点乘得到，等价于把点旋转到车体系后取 y。

本模块只用 ``math``，不 import CARLA、numpy 或任何感知模块。
"""

from __future__ import annotations

import math
from typing import Iterable, List, Sequence, Tuple

Point2D = Tuple[float, float]

#: 判定两点重复的默认距离（米）。低于它视为同一个点，避免零长度段除零。
DUPLICATE_EPS_M = 1e-9


def _finite(name: str, value: object) -> float:
    number = float(value)  # type: ignore[arg-type]
    if not math.isfinite(number):
        raise ValueError("%s 必须为有限数，得到 %r" % (name, value))
    return number


def as_points(points: Iterable[object]) -> List[Point2D]:
    """把 ``(x, y)`` 序列或带 ``x``/``y`` 属性的对象统一成 tuple 列表。

    接受 ``EgoState``、CARLA ``Location``、``(x, y)`` 与 ``{"x":.., "y":..}``，
    因为路线来源可能是 D 的 OpenDRIVE 解析结果、站点表或测试里的裸 tuple。
    """
    result: List[Point2D] = []
    for index, item in enumerate(points):
        if isinstance(item, dict):
            x, y = item["x"], item["y"]
        elif hasattr(item, "x") and hasattr(item, "y"):
            x, y = item.x, item.y
        else:
            try:
                x, y = item  # type: ignore[misc]
            except (TypeError, ValueError):
                raise TypeError(
                    "第 %d 个点既不是 (x, y)，也没有 x/y 属性：%r" % (index, item)
                )
        result.append((_finite("x", x), _finite("y", y)))
    return result


def dedupe(points: Sequence[Point2D], eps: float = DUPLICATE_EPS_M) -> List[Point2D]:
    """去掉相邻重复点。保留首尾，允许闭合回环（首尾相同也保留）。"""
    cleaned: List[Point2D] = []
    for x, y in points:
        if not cleaned or math.hypot(x - cleaned[-1][0], y - cleaned[-1][1]) > eps:
            cleaned.append((x, y))
    return cleaned


def segment_lengths(points: Sequence[Point2D]) -> List[float]:
    """各段长度，长度 = ``len(points) - 1``。"""
    return [
        math.hypot(points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1])
        for i in range(len(points) - 1)
    ]


def cumulative_s(points: Sequence[Point2D]) -> List[float]:
    """累计弧长，长度与 ``points`` 相同，首元素为 0。"""
    result = [0.0]
    for length in segment_lengths(points):
        result.append(result[-1] + length)
    return result


def total_length(points: Sequence[Point2D]) -> float:
    return cumulative_s(points)[-1] if points else 0.0


def wrap_deg(deg: float) -> float:
    """把角度折到 ``(-180, 180]``。"""
    value = math.fmod(float(deg), 360.0)
    if value <= -180.0:
        value += 360.0
    elif value > 180.0:
        value -= 360.0
    return value


def heading_deg(from_point: Point2D, to_point: Point2D) -> float:
    """从 ``from_point`` 指向 ``to_point`` 的航向（角度制，CARLA 约定）。"""
    dx = to_point[0] - from_point[0]
    dy = to_point[1] - from_point[1]
    if abs(dx) < DUPLICATE_EPS_M and abs(dy) < DUPLICATE_EPS_M:
        raise ValueError("两点重合，无法确定航向")
    return wrap_deg(math.degrees(math.atan2(dy, dx)))


def interpolate_yaw_deg(a_deg: float, b_deg: float, t: float) -> float:
    """沿最短弧插值航向，避免 ±180° 处插出反向。"""
    delta = wrap_deg(b_deg - a_deg)
    return wrap_deg(a_deg + delta * t)


def project(
    points: Sequence[Point2D],
    x: float,
    y: float,
    cumulative: Sequence[float] | None = None,
) -> Tuple[float, float, int]:
    """把点投影到折线上。

    返回 ``(s_m, lateral_m, segment_index)``：

    - ``s_m``：投影点沿折线的弧长进度；
    - ``lateral_m``：有符号横向偏移，**正 = 在行进方向右侧**；
    - ``segment_index``：命中段的索引，便于调用方继续向后取样。

    落在折线两端之外时，投影到最近的端点（不延伸到延长线上），
    这是路线跟随想要的语义：``s_m`` 不会为负，也不会超过总长。
    """
    if len(points) < 2:
        raise ValueError("投影至少需要两个点，得到 %d 个" % len(points))
    s_values = list(cumulative) if cumulative is not None else cumulative_s(points)
    px, py = _finite("x", x), _finite("y", y)

    best_distance = math.inf
    best: Tuple[float, float, int] | None = None
    for index in range(len(points) - 1):
        ax, ay = points[index]
        bx, by = points[index + 1]
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= DUPLICATE_EPS_M ** 2:
            continue
        t = ((px - ax) * dx + (py - ay) * dy) / length_sq
        t = max(0.0, min(1.0, t))
        qx, qy = ax + t * dx, ay + t * dy
        distance = math.hypot(px - qx, py - qy)
        if distance < best_distance:
            length = math.sqrt(length_sq)
            # 右向量 (-sinθ, cosθ) 与 (dx, dy)/len 的内积 = (dx*(py-ay) - dy*(px-ax))/len
            lateral = (dx * (py - qy) - dy * (px - qx)) / length
            best_distance = distance
            best = (s_values[index] + t * length, lateral, index)

    if best is None:
        raise ValueError("折线没有任何有效线段（全部为重复点）")
    return best


def sample_at(
    points: Sequence[Point2D],
    s_m: float,
    cumulative: Sequence[float] | None = None,
) -> Tuple[Point2D, float, float]:
    """按弧长取点。

    返回 ``((x, y), yaw_deg, tangent_segment_index)``；超出总长时截断到两端。
    航向取所落段的切线方向，不插值跨段，避免采样点落在拐角上出现半角。
    """
    if len(points) < 2:
        raise ValueError("采样至少需要两个点，得到 %d 个" % len(points))
    s_values = list(cumulative) if cumulative is not None else cumulative_s(points)
    total = s_values[-1]
    clamped = max(0.0, min(float(s_m), total))

    # 二分定位区间，避免长路线上的线性扫描。
    low, high = 0, len(s_values) - 1
    while low + 1 < high:
        mid = (low + high) // 2
        if s_values[mid] <= clamped:
            low = mid
        else:
            high = mid
    index = low
    span = s_values[index + 1] - s_values[index]
    t = 0.0 if span <= DUPLICATE_EPS_M else (clamped - s_values[index]) / span
    ax, ay = points[index]
    bx, by = points[index + 1]
    position = (ax + (bx - ax) * t, ay + (by - ay) * t)
    yaw = heading_deg((ax, ay), (bx, by))
    return position, yaw, index


def resample_from(
    points: Sequence[Point2D],
    start_s: float,
    spacing_m: float,
    cumulative: Sequence[float] | None = None,
) -> List[Tuple[float, Point2D, float]]:
    """从 ``start_s`` 起按固定间距重采样，直到终点。

    返回 ``[(s_m, (x, y), yaw_deg), ...]``。终点一定会被包含（最后一段可能
    短于 ``spacing_m``），这样轨迹末端不会比路线短一截。
    """
    if spacing_m <= 0.0:
        raise ValueError("spacing_m 必须为正数，得到 %r" % spacing_m)
    s_values = list(cumulative) if cumulative is not None else cumulative_s(points)
    total = s_values[-1]
    start = max(0.0, min(float(start_s), total))

    out: List[Tuple[float, Point2D, float]] = []
    s = start
    while s < total - DUPLICATE_EPS_M:
        position, yaw, _ = sample_at(points, s, s_values)
        out.append((s, position, yaw))
        s += spacing_m
    position, yaw, _ = sample_at(points, total, s_values)
    out.append((total, position, yaw))
    return out
