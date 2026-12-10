"""路线与车站技能：``follow_route``／``stop_at_station`` 的离线实现。

它是什么
--------
把「沿哪条路线开」「到哪个站停」变成**可复现的计划对象**：路线库取路线、
把自车投影到路线得到起点弧长、生成期望轨迹、按减速度给出到站停车曲线，
并给出「到没到站、该不该停」的判定。

它不是什么
----------
- 不是 Agent 的 JSON schema，也不是状态机：那部分在任务层（``PR #16``），
  本模块只提供可被它包一层的纯逻辑；
- 不做坐标系换算：站点要么用「路线 + 弧长」定位，要么用已换算好的世界坐标，
  换算不对时按 ``max_snap_m`` 报错，不静默吸附；
- 不承诺到站精度：``stop_radius_m`` 是判定半径，不是实测停车误差。

进度口径（与 C4 一致）
----------------------
进度 = **沿路线弧长投影**，不是「直道前向投影」，也不是车辆累计里程。
``progress_m`` 单调（车辆倒退时也按投影给出更小的值，由调用方决定是否判失败）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Mapping, Optional

from .generator import RouteTrajectoryGenerator
from .routes import Route
from .stations import DEFAULT_MAX_SNAP_M, ROUTE_S_M_TOLERANCE_M, Station
from .types import EgoTrajectory, TrajectoryPoint

#: 判定「已停稳」的速度阈值（米/秒）。
DEFAULT_STOP_SPEED_EPS_MPS = 0.3


@dataclass(frozen=True)
class RouteProgress:
    """自车在某条路线上的弧长进度。"""

    route_id: str
    route_version: str
    s_m: float
    route_length_m: float
    lateral_m: float
    remaining_m: float
    ratio: float

    def to_dict(self) -> Dict[str, Any]:
        return {
            "route_id": self.route_id,
            "route_version": self.route_version,
            "s_m": self.s_m,
            "lateral_m": self.lateral_m,
            "route_length_m": self.route_length_m,
            "remaining_m": self.remaining_m,
            "ratio": self.ratio,
        }


@dataclass(frozen=True)
class RoutePlan:
    """一次技能执行的产物：轨迹 + 出处。

    轨迹本身只描述几何（``source="route_trajectory"``），路线与站点身份放在
    这里，避免把「哪条路线哪一版」塞进轨迹的 ``source`` 字符串里。
    """

    command: str
    trajectory: EgoTrajectory
    route_id: str
    route_version: str
    station: Optional[Station] = None
    station_s_m: Optional[float] = None

    def to_dict(self) -> Dict[str, Any]:
        return {
            "command": self.command,
            "route_id": self.route_id,
            "route_version": self.route_version,
            "station": self.station.describe() if self.station is not None else None,
            "station_s_m": self.station_s_m,
            "trajectory": self.trajectory.to_dict(),
        }


@dataclass(frozen=True)
class StopDecision:
    """到站判定结果。"""

    should_stop: bool
    reason: str
    distance_m: float
    speed_mps: float


def route_progress(
    route: Route,
    x: float,
    y: float,
    *,
    station_s_m: Optional[float] = None,
) -> RouteProgress:
    """把自车位置投影到路线上，给出弧长进度。

    ``station_s_m`` 给出时，``remaining_m`` 是「到站点还有多远」；否则到路线终点。
    """
    s_m, lateral = route.project(x, y)
    target = route.length_m if station_s_m is None else float(station_s_m)
    if target > route.length_m + ROUTE_S_M_TOLERANCE_M:
        raise ValueError(
            "目标弧长 %.3f 超过路线 %r 的长度 %.3f"
            % (target, route.route_id, route.length_m)
        )
    # 与 Station.resolved_s_m 同口径：毫米级导出误差夹到终点。
    target = min(target, route.length_m)
    remaining = max(0.0, target - s_m)
    ratio = 0.0 if route.length_m <= 0.0 else max(0.0, min(1.0, s_m / route.length_m))
    return RouteProgress(
        route_id=route.route_id,
        route_version=route.version,
        s_m=s_m,
        route_length_m=route.length_m,
        lateral_m=lateral,
        remaining_m=remaining,
        ratio=ratio,
    )


def follow_route(
    route: Route,
    ego: Any,
    *,
    generator: Optional[RouteTrajectoryGenerator] = None,
    start_s: Optional[float] = None,
    stop_at_end: bool = False,
) -> RoutePlan:
    """沿整条路线生成期望轨迹；``stop_at_end=True`` 时末点速度为零。"""
    active = generator or RouteTrajectoryGenerator()
    trajectory = active.generate_from_s(route.points, ego, start_s=start_s)
    if stop_at_end:
        trajectory = _apply_stop_profile(
            trajectory, decel_mps2=active.max_decel_mps2
        )
    return RoutePlan(
        command="follow_route",
        trajectory=trajectory,
        route_id=route.route_id,
        route_version=route.version,
    )


def stop_at_station(
    route: Route,
    station: Station,
    ego: Any,
    *,
    generator: Optional[RouteTrajectoryGenerator] = None,
    decel_mps2: Optional[float] = None,
    max_snap_m: float = DEFAULT_MAX_SNAP_M,
) -> RoutePlan:
    """生成「开到站点并停稳」的轨迹：截断到站点，末端按减速度收敛到 0。

    与 ``follow_route`` 的区别：
    1. 轨迹终点是站点，不是路线终点；
    2. 末端速度按 ``v = sqrt(2·a·剩余距离)`` 收紧，保证停得下来而不是冲过去；
    3. 站点在自车后方、或剩余距离不足一个采样间距时直接报错，不生成假轨迹。
    """
    active = generator or RouteTrajectoryGenerator()
    station_s = station.resolved_s_m(route, max_snap_m=max_snap_m)
    ego_s, _ = route.project(*_ego_xy(ego))
    if station_s - ego_s <= active.spacing_m:
        raise ValueError(
            "自车到站点只剩 %.3f m，不足一个采样间距 %.3f m"
            % (station_s - ego_s, active.spacing_m)
        )

    section = route.sample_between(ego_s, station_s, active.spacing_m)
    trajectory = active.generate(section, ego)
    trimmed = _apply_stop_profile(
        trajectory,
        decel_mps2=decel_mps2 if decel_mps2 is not None else active.max_decel_mps2,
    )
    return RoutePlan(
        command="stop_at_station",
        trajectory=trimmed,
        route_id=route.route_id,
        route_version=route.version,
        station=station,
        station_s_m=station_s,
    )


def should_stop(
    station: Station,
    progress: RouteProgress,
    speed_mps: float,
    *,
    speed_eps_mps: float = DEFAULT_STOP_SPEED_EPS_MPS,
) -> StopDecision:
    """到站判定：进入判定半径且已停稳才算「到了」。

    半径内但还在动，返回 ``approach_too_fast``——这不是失败，而是提示跟随器
    还要继续减速；由调用方决定是否升级为保护介入。
    """
    speed = float(speed_mps)
    if not math.isfinite(speed):
        raise ValueError("speed_mps 必须为有限数，得到 %r" % (speed_mps,))
    distance = float(progress.remaining_m)
    if distance > station.stop_radius_m:
        return StopDecision(False, "en_route", distance, speed)
    if speed > speed_eps_mps:
        return StopDecision(False, "approach_too_fast", distance, speed)
    return StopDecision(True, "at_station", distance, speed)


# ---- 内部 ---------------------------------------------------------
def _ego_xy(ego: Any) -> tuple:
    if isinstance(ego, Mapping):
        return float(ego["x"]), float(ego["y"])
    if hasattr(ego, "x") and hasattr(ego, "y"):
        return float(ego.x), float(ego.y)
    try:
        x, y = ego[0], ego[1]
    except (TypeError, IndexError):
        raise TypeError("ego 应为 (x, y) 或带 x/y 的对象，得到 %r" % (ego,))
    return float(x), float(y)


def _apply_stop_profile(
    trajectory: EgoTrajectory,
    decel_mps2: float,
) -> EgoTrajectory:
    """按 ``v = sqrt(2·a·(s_end - s))`` 收紧末端速度，末点速度置 0。"""
    if not math.isfinite(float(decel_mps2)) or float(decel_mps2) <= 0.0:
        raise ValueError("decel_mps2 必须为正数，得到 %r" % (decel_mps2,))
    end_s = trajectory.length_m
    points = []
    for point in trajectory.points:
        remaining = max(0.0, end_s - point.s_m)
        allowed = math.sqrt(2.0 * float(decel_mps2) * remaining)
        points.append(
            TrajectoryPoint(
                s_m=point.s_m,
                x=point.x,
                y=point.y,
                yaw_deg=point.yaw_deg,
                v_mps=min(point.v_mps, allowed),
            )
        )
    # 浮点误差可能让末点剩余距离不是精确 0，这里显式置 0，避免「最后一点还在动」。
    last = points[-1]
    points[-1] = TrajectoryPoint(
        s_m=last.s_m, x=last.x, y=last.y, yaw_deg=last.yaw_deg, v_mps=0.0
    )
    return EgoTrajectory(
        points=tuple(points),
        frame=trajectory.frame,
        source=trajectory.source,
        config_version=trajectory.config_version,
        max_gap_m=trajectory.max_gap_m,
    )
