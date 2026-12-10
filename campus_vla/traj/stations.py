"""车站：按「路线 + 弧长」定位的停车点，供 ``stop_at_station`` 使用。

为什么不直接存世界坐标
----------------------
``docs/station_schema.md``（#14 提案）里的 12 个站点是 **Unity 场景局部坐标、
Y 朝上、`verified: false`** 的摆放点，文档自己写明「不是已验证的校巴路线」，
且到 CARLA 世界系的转换还要和仿真负责人约定。如果本模块直接吃世界坐标，
就会把「坐标系还没定」这件事藏进代码里。

所以站点的**权威定位是「哪条路线 + 沿路线多少米」**（``s_m``），这是唯一不会
随坐标系变更而失效的量；世界坐标 ``(x, y)`` 作为可选输入，加载时投影到路线上
换算成 ``s_m``，并在 ``describe()`` 里保留出处。

``verified`` 与 ``require_verified``
------------------------------------
站点默认 ``verified=False``。库可以设 ``require_verified=True``，这时未验证的
站点会在取用时直接报错——需要真实跑一次的流程（校园四站）应该打开它，
避免把「Unity 摆放点」当成已确认站点写进演示结论。

默认值与提案一致：``dwell_s=10``、``stop_radius_m=5.0``。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Mapping, Optional, Tuple

from .routes import Route, RouteLibrary

#: 站点弧长与路线长度比较的容差（米）。
#:
#: 路线库导出的 ``length_m`` 是逐段累加后的浮点值（如 691.8118974824937），
#: 而站点库把 ``s_m`` 按毫米精度落盘（如 691.812）。终点站因此会比路线长度
#: 大不到 1 mm，用 1e-6 判等会把「正好停在终点」误判成越界。容差取 1 mm，
#: 正好等于导出精度；超出这个量级仍然是真越界，必须继续报错。
ROUTE_S_M_TOLERANCE_M = 1e-3

#: 站点吸附到路线上的最大容忍距离（米）。超出说明 (x, y) 与路线不是同一条。
DEFAULT_MAX_SNAP_M = 25.0


def _require_text(name: str, value: Any) -> str:
    text = str(value) if value is not None else ""
    if not text.strip():
        raise ValueError("%s 不能为空" % name)
    return text


@dataclass(frozen=True)
class Station:
    """一个停车点。

    Attributes:
        station_id: 稳定标识，记录与指令里用它引用。
        route_id: 所属路线；不允许跨路线停车。
        s_m: 沿路线的弧长（权威定位）。与 ``x``/``y`` 二选一。
        x, y: 可选的世界坐标；加载时投影到路线上换算成 ``s_m``。
        stop_radius_m: 到站判定半径，进入后视为「到了」。
        dwell_s: 停稳停留时间；0 表示到站即走。
        label: 显示名。
        verified: 是否已用真实路线／实车核对过；默认 ``False``。
        coordinate_frame: ``x``/``y`` 所在坐标系，便于追溯换算。
    """

    station_id: str
    route_id: str
    s_m: Optional[float] = None
    x: Optional[float] = None
    y: Optional[float] = None
    stop_radius_m: float = 5.0
    dwell_s: float = 10.0
    label: str = ""
    verified: bool = False
    coordinate_frame: str = "carla_world"

    def __post_init__(self) -> None:
        object.__setattr__(self, "station_id", _require_text("Station.station_id", self.station_id))
        object.__setattr__(self, "route_id", _require_text("Station.route_id", self.route_id))
        has_s = self.s_m is not None
        has_xy = (self.x is not None) or (self.y is not None)
        if has_s and has_xy:
            raise ValueError(
                "Station %r 不能同时给 s_m 与 x/y：s_m 是权威定位，坐标应由加载时投影得到"
                % self.station_id
            )
        if not has_s and not has_xy:
            raise ValueError(
                "Station %r 必须给 s_m，或同时给 x 与 y" % self.station_id
            )
        if has_xy and (self.x is None or self.y is None):
            raise ValueError("Station %r 的 x/y 必须成对给出" % self.station_id)
        if has_s:
            value = float(self.s_m)
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(
                    "Station.s_m 必须是非负有限数，得到 %r" % (self.s_m,)
                )
            object.__setattr__(self, "s_m", value)
        if has_xy:
            for name in ("x", "y"):
                value = float(getattr(self, name))
                if not math.isfinite(value):
                    raise ValueError("Station.%s 必须为有限数，得到 %r" % (name, value))
                object.__setattr__(self, name, value)
        radius = float(self.stop_radius_m)
        if not math.isfinite(radius) or radius <= 0.0:
            raise ValueError("Station.stop_radius_m 必须为正数，得到 %r" % (self.stop_radius_m,))
        dwell = float(self.dwell_s)
        if not math.isfinite(dwell) or dwell < 0.0:
            raise ValueError("Station.dwell_s 不能为负，得到 %r" % (self.dwell_s,))
        object.__setattr__(self, "stop_radius_m", radius)
        object.__setattr__(self, "dwell_s", dwell)

    # ---- 定位 -------------------------------------------------------
    def resolved_s_m(
        self,
        route: Route,
        *,
        max_snap_m: float = DEFAULT_MAX_SNAP_M,
    ) -> float:
        """把站点换算成路线弧长；坐标模式会校验吸附距离。"""
        if self.route_id != route.route_id:
            raise ValueError(
                "站点 %r 属于路线 %r，不能用在 %r 上"
                % (self.station_id, self.route_id, route.route_id)
            )
        if self.s_m is not None:
            if self.s_m > route.length_m + ROUTE_S_M_TOLERANCE_M:
                raise ValueError(
                    "站点 %r 的 s_m=%.3f 超过路线 %r 的长度 %.3f"
                    % (self.station_id, self.s_m, route.route_id, route.length_m)
                )
            # 终点站可能因毫米级导出精度略超路线长度，夹到终点而不是报错。
            return min(float(self.s_m), float(route.length_m))
        assert self.x is not None and self.y is not None
        s_m, lateral = route.project(self.x, self.y)
        if abs(lateral) > max_snap_m:
            raise ValueError(
                "站点 %r 的坐标离路线 %r 横向 %.1f m，超过上限 %.1f m："
                "坐标系可能没换对，不要静默吸附"
                % (self.station_id, route.route_id, abs(lateral), max_snap_m)
            )
        return s_m

    # ---- 记录 -------------------------------------------------------
    def describe(self) -> Dict[str, Any]:
        return {
            "station_id": self.station_id,
            "route_id": self.route_id,
            "s_m": self.s_m,
            "has_world_xy": self.x is not None,
            "stop_radius_m": self.stop_radius_m,
            "dwell_s": self.dwell_s,
            "label": self.label,
            "verified": self.verified,
            "coordinate_frame": self.coordinate_frame,
        }

    def to_dict(self) -> Dict[str, Any]:
        payload: Dict[str, Any] = {
            "station_id": self.station_id,
            "route_id": self.route_id,
            "stop_radius_m": self.stop_radius_m,
            "dwell_s": self.dwell_s,
            "label": self.label,
            "verified": self.verified,
            "coordinate_frame": self.coordinate_frame,
        }
        if self.s_m is not None:
            payload["s_m"] = float(self.s_m)
        else:
            payload["x"] = float(self.x)  # type: ignore[arg-type]
            payload["y"] = float(self.y)  # type: ignore[arg-type]
        return payload

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "Station":
        if not isinstance(data, Mapping):
            raise TypeError("Station.from_dict 需要映射，得到 %r" % type(data))
        for key in ("station_id", "route_id"):
            if key not in data:
                raise ValueError("Station 缺字段：%s" % key)
        for key in ("s_m", "x", "y"):
            if key in data and data[key] is not None and not isinstance(data[key], (int, float)):
                raise ValueError("Station.%s 必须是数字，得到 %r" % (key, data[key]))
        return cls(
            station_id=str(data["station_id"]),
            route_id=str(data["route_id"]),
            s_m=float(data["s_m"]) if data.get("s_m") is not None else None,
            x=float(data["x"]) if data.get("x") is not None else None,
            y=float(data["y"]) if data.get("y") is not None else None,
            stop_radius_m=float(data.get("stop_radius_m", 5.0)),
            dwell_s=float(data.get("dwell_s", 10.0)),
            label=str(data.get("label", "")),
            verified=bool(data.get("verified", False)),
            coordinate_frame=str(data.get("coordinate_frame", "carla_world")),
        )


class StationLibrary:
    """站点集合，绑定路线库做交叉校验。"""

    def __init__(
        self,
        stations: Iterable[Station],
        routes: RouteLibrary,
        require_verified: bool = False,
    ) -> None:
        if not isinstance(routes, RouteLibrary):
            raise TypeError("StationLibrary 需要 RouteLibrary，得到 %r" % type(routes))
        self.routes = routes
        self.require_verified = bool(require_verified)
        table: Dict[str, Station] = {}
        for station in stations:
            if not isinstance(station, Station):
                raise TypeError("StationLibrary 只接受 Station，得到 %r" % type(station))
            if station.station_id in table:
                raise ValueError("站点 id 重复：%r" % station.station_id)
            if station.route_id not in routes.ids():
                raise ValueError(
                    "站点 %r 引用了不存在的路线 %r" % (station.station_id, station.route_id)
                )
            table[station.station_id] = station
        if not table:
            raise ValueError("StationLibrary 不能为空")
        self._stations = table

    # ---- 取用 -------------------------------------------------------
    def get(self, station_id: str) -> Station:
        try:
            station = self._stations[str(station_id)]
        except KeyError:
            available = ", ".join(sorted(self._stations)) or "（空）"
            raise KeyError("未知站点 %r；可用：%s" % (station_id, available))
        if self.require_verified and not station.verified:
            raise ValueError(
                "站点 %r 标记为未验证（verified=false），当前库要求已验证站点；"
                "先按真实路线核对，再把它翻成 true" % station.station_id
            )
        return station

    def ids(self) -> Tuple[str, ...]:
        return tuple(sorted(self._stations))

    def for_route(self, route_id: str) -> List[Station]:
        """按弧长升序列出某条路线上的站点。"""
        route = self.routes.get(route_id)
        selected = [
            (station.resolved_s_m(route), station)
            for station in self._stations.values()
            if station.route_id == route_id
        ]
        return [station for _, station in sorted(selected, key=lambda item: item[0])]

    def describe(self) -> Dict[str, Any]:
        return {
            "require_verified": self.require_verified,
            "routes_library_version": self.routes.library_version,
            "stations": {
                station_id: station.describe()
                for station_id, station in sorted(self._stations.items())
            },
        }

    def to_dict(self) -> Dict[str, Any]:
        return {
            "require_verified": self.require_verified,
            "routes_library_version": self.routes.library_version,
            "stations": [
                station.to_dict() for _, station in sorted(self._stations.items())
            ],
        }

    @classmethod
    def from_dict(
        cls,
        data: Mapping[str, Any],
        routes: RouteLibrary,
    ) -> "StationLibrary":
        if not isinstance(data, Mapping):
            raise TypeError("StationLibrary.from_dict 需要映射，得到 %r" % type(data))
        raw = data.get("stations")
        if not isinstance(raw, (list, tuple)) or not raw:
            raise ValueError("StationLibrary.stations 必须是非空列表")
        return cls(
            (Station.from_dict(item) for item in raw),
            routes,
            require_verified=bool(data.get("require_verified", False)),
        )
