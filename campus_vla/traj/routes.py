"""路线库：带版本号的世界坐标折线，供 ``follow_route``／``stop_at_station`` 使用。

为什么要「库」而不是直接传一个 list
----------------------------------
路线会被记录、被重放、被别的成员引用（站点、评估、录屏）。如果每次都是裸
``[(x, y)]``，日志里就没有「这是哪条路线、哪一版」的信息，两个月后没人能复现。
所以这里把路线做成带 ``route_id`` ＋ ``version`` ＋ ``source`` 的不可变对象，
校验放在构造期。

它不做什么
----------
- 不做地图解析：OpenDRIVE／Unity 场景坐标到世界坐标的转换由上游负责，
  这里只声明 ``coordinate_frame``，**不假装知道**两套坐标怎么换；
- 不做车道匹配、不做全局规划器；``RouteLibrary`` 只是一份可复现的路线清单。

坐标与角度约定同 ``campus_vla.traj``：米、``carla_world``、航向为角度。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Mapping, Sequence, Tuple

from . import geometry

Point2D = Tuple[float, float]

#: 默认库版本。路线内容有任何改动都要同时改 route 的 version。
DEFAULT_LIBRARY_VERSION = "routes-v1"

#: 相邻点最小间距（米）。低于它视为重复点，会让投影除零。
_MIN_POINT_GAP_M = 1e-6


def _require_text(name: str, value: Any) -> str:
    text = str(value) if value is not None else ""
    if not text.strip():
        raise ValueError("%s 不能为空" % name)
    return text


def _require_finite(name: str, value: Any) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("%s 必须为有限数，得到 %r" % (name, value))
    return number


@dataclass(frozen=True)
class Route:
    """一条带版本号的世界坐标路线。

    Attributes:
        route_id: 稳定标识，例如 ``undergarden_lower_loop``。
        version: 内容版本，例如 ``2026-12-03`` 或 ``v1``；内容变了必须换。
        points: ``(x, y)`` 序列，至少两个点，相邻点不能重合。
        coordinate_frame: 坐标系名；默认 ``carla_world``。
        source: 出处说明（哪份 OpenDRIVE、哪台机器导出的），便于追责与复现。
        notes: 自由备注，不参与逻辑。
    """

    route_id: str
    points: Tuple[Point2D, ...]
    version: str = "v1"
    coordinate_frame: str = "carla_world"
    source: str = ""
    notes: str = ""
    _cumulative: Tuple[float, ...] = field(default=(), init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        object.__setattr__(self, "route_id", _require_text("Route.route_id", self.route_id))
        object.__setattr__(self, "version", _require_text("Route.version", self.version))
        object.__setattr__(
            self,
            "coordinate_frame",
            _require_text("Route.coordinate_frame", self.coordinate_frame),
        )
        normalized: List[Point2D] = []
        for index, item in enumerate(self.points):
            if isinstance(item, (list, tuple)) and len(item) == 2:
                x, y = item
            elif hasattr(item, "x") and hasattr(item, "y"):
                x, y = item.x, item.y
            else:
                raise TypeError("Route.points[%d] 必须是 (x, y)，得到 %r" % (index, item))
            point = (_require_finite("x", x), _require_finite("y", y))
            if normalized and math.hypot(
                point[0] - normalized[-1][0], point[1] - normalized[-1][1]
            ) <= _MIN_POINT_GAP_M:
                continue
            normalized.append(point)
        if len(normalized) < 2:
            raise ValueError(
                "Route %r 至少需要 2 个不同点，去重后得到 %d 个"
                % (self.route_id, len(normalized))
            )
        object.__setattr__(self, "points", tuple(normalized))
        object.__setattr__(
            self, "_cumulative", tuple(geometry.cumulative_s(list(normalized)))
        )

    # ---- 只读派生量 -------------------------------------------------
    @property
    def cumulative(self) -> Tuple[float, ...]:
        return self._cumulative

    @property
    def length_m(self) -> float:
        return float(self._cumulative[-1])

    def project(self, x: float, y: float) -> Tuple[float, float]:
        """返回 ``(s_m, lateral_m)``；``s_m`` 一定落在 ``[0, length_m]``。"""
        s_m, lateral, _ = geometry.project(list(self.points), x, y, self.cumulative)
        return s_m, lateral

    def at(self, s_m: float) -> Tuple[float, float, float]:
        """按弧长取 ``(x, y, yaw_deg)``，超出两端截断。"""
        position, yaw, _ = geometry.sample_at(list(self.points), s_m, self.cumulative)
        return position[0], position[1], yaw

    def sample_between(
        self, start_s: float, end_s: float, spacing_m: float = 1.0
    ) -> List[Point2D]:
        """取 ``[start_s, end_s]`` 之间的折线，两端都包含。

        用于把「从自车到站点」这一截路线交给轨迹生成器：生成器只认折线，
        不做截断，所以截断放在这里、并且两端点精确落在给定弧长上。
        """
        if spacing_m <= 0.0:
            raise ValueError("spacing_m 必须为正数，得到 %r" % (spacing_m,))
        start = max(0.0, min(float(start_s), self.length_m))
        end = max(0.0, min(float(end_s), self.length_m))
        if end - start <= _MIN_POINT_GAP_M:
            raise ValueError(
                "取样区间长度必须为正：start=%.3f end=%.3f" % (start, end)
            )
        points = [self.at(start)[:2]]
        cursor = start + spacing_m
        while cursor < end - _MIN_POINT_GAP_M:
            points.append(self.at(cursor)[:2])
            cursor += spacing_m
        points.append(self.at(end)[:2])
        # 去掉可能因截断产生的重复末点。
        deduped: List[Point2D] = [points[0]]
        for point in points[1:]:
            if math.hypot(point[0] - deduped[-1][0], point[1] - deduped[-1][1]) > _MIN_POINT_GAP_M:
                deduped.append(point)
        return deduped

    # ---- 记录 -------------------------------------------------------
    def describe(self) -> Dict[str, Any]:
        return {
            "route_id": self.route_id,
            "version": self.version,
            "coordinate_frame": self.coordinate_frame,
            "length_m": self.length_m,
            "points": len(self.points),
            "source": self.source,
        }

    def to_dict(self) -> Dict[str, Any]:
        return {
            "route_id": self.route_id,
            "version": self.version,
            "coordinate_frame": self.coordinate_frame,
            "source": self.source,
            "notes": self.notes,
            "points": [[float(x), float(y)] for x, y in self.points],
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "Route":
        if not isinstance(data, Mapping):
            raise TypeError("Route.from_dict 需要映射，得到 %r" % type(data))
        for key in ("route_id", "points"):
            if key not in data:
                raise ValueError("Route 缺字段：%s" % key)
        raw_points = data["points"]
        if not isinstance(raw_points, (list, tuple)):
            raise ValueError("Route.points 必须是列表")
        points = []
        for index, item in enumerate(raw_points):
            if not isinstance(item, (list, tuple)) or len(item) != 2:
                raise ValueError(
                    "Route.points[%d] 必须是 [x, y]，得到 %r" % (index, item)
                )
            points.append((float(item[0]), float(item[1])))
        return cls(
            route_id=str(data["route_id"]),
            points=tuple(points),
            version=str(data.get("version", "v1")),
            coordinate_frame=str(data.get("coordinate_frame", "carla_world")),
            source=str(data.get("source", "")),
            notes=str(data.get("notes", "")),
        )


class RouteLibrary:
    """一组路线，按 ``route_id`` 取用；可序列化成 JSON 放记录里。"""

    def __init__(
        self,
        routes: Iterable[Route],
        library_version: str = DEFAULT_LIBRARY_VERSION,
    ) -> None:
        self.library_version = _require_text("library_version", library_version)
        table: Dict[str, Route] = {}
        for route in routes:
            if not isinstance(route, Route):
                raise TypeError("RouteLibrary 只接受 Route，得到 %r" % type(route))
            if route.route_id in table:
                raise ValueError("RouteLibrary 里 route_id 重复：%r" % route.route_id)
            table[route.route_id] = route
        if not table:
            raise ValueError("RouteLibrary 不能为空")
        self._routes = table

    # ---- 取用 -------------------------------------------------------
    def get(self, route_id: str) -> Route:
        try:
            return self._routes[str(route_id)]
        except KeyError:
            available = ", ".join(sorted(self._routes)) or "（空）"
            raise KeyError("未知路线 %r；可用：%s" % (route_id, available))

    def ids(self) -> Tuple[str, ...]:
        return tuple(sorted(self._routes))

    def describe(self) -> Dict[str, Any]:
        """库与各 route 的版本清单，够写进 ``meta.json``。"""
        return {
            "library_version": self.library_version,
            "routes": {route_id: route.describe() for route_id, route in sorted(self._routes.items())},
        }

    # ---- 序列化 -----------------------------------------------------
    def to_dict(self) -> Dict[str, Any]:
        return {
            "library_version": self.library_version,
            "routes": [route.to_dict() for _, route in sorted(self._routes.items())],
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "RouteLibrary":
        if not isinstance(data, Mapping):
            raise TypeError("RouteLibrary.from_dict 需要映射，得到 %r" % type(data))
        raw_routes = data.get("routes")
        if not isinstance(raw_routes, (list, tuple)) or not raw_routes:
            raise ValueError("RouteLibrary.routes 必须是非空列表")
        return cls(
            (Route.from_dict(item) for item in raw_routes),
            library_version=str(data.get("library_version", DEFAULT_LIBRARY_VERSION)),
        )
