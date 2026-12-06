"""自车轨迹：类型、路线／车站库、生成器与跟随器（纯 Python，不依赖 CARLA）。

分工：C 主责第一版轨迹生成与跟随（11-27 会议、11-29 决定），不等待 BEV；
Agent／VLA 后续复用同一 ``EgoTrajectory`` 接口。几何生成的轨迹
（``source="route_trajectory"``）**不得冒充学习模型预测**。

模块划分：

- ``geometry``：平面几何（弧长、投影、重采样、航向），无状态、可单测；
- ``types``：``EgoTrajectory`` / ``TrajectoryPoint``，构造期校验 + 记录序列化；
- ``generator``：``RouteTrajectoryGenerator``，路线 + 位姿 → 轨迹（含曲率限速）；
- ``follower``：``PurePursuitFollower``，轨迹 + 位姿 → ``Action``；
- ``routes``：``Route`` / ``RouteLibrary``，带版本号的世界坐标路线；
- ``stations``：``Station`` / ``StationLibrary``，按「路线 + 弧长」定位的停车点；
- ``skills``：``follow_route`` / ``stop_at_station``，以及弧长进度与到站判定。
"""

from .follower import DEFAULT_MAX_STEER_RAD, DEFAULT_WHEELBASE_M, PurePursuitFollower
from .generator import DEFAULT_CRUISE_MPS, DEFAULT_SPACING_M, RouteTrajectoryGenerator
from .routes import DEFAULT_LIBRARY_VERSION, Route, RouteLibrary
from .skills import (
    DEFAULT_STOP_SPEED_EPS_MPS,
    RoutePlan,
    RouteProgress,
    StopDecision,
    follow_route,
    route_progress,
    should_stop,
    stop_at_station,
)
from .stations import DEFAULT_MAX_SNAP_M, Station, StationLibrary
from .types import (
    TRAJECTORY_SCHEMA_VERSION,
    EgoTrajectory,
    TrajectoryPoint,
    trajectory_from_xy,
)

__all__ = [
    "DEFAULT_CRUISE_MPS",
    "DEFAULT_LIBRARY_VERSION",
    "DEFAULT_MAX_SNAP_M",
    "DEFAULT_MAX_STEER_RAD",
    "DEFAULT_SPACING_M",
    "DEFAULT_STOP_SPEED_EPS_MPS",
    "DEFAULT_WHEELBASE_M",
    "EgoTrajectory",
    "PurePursuitFollower",
    "Route",
    "RouteLibrary",
    "RoutePlan",
    "RouteProgress",
    "RouteTrajectoryGenerator",
    "Station",
    "StationLibrary",
    "StopDecision",
    "TRAJECTORY_SCHEMA_VERSION",
    "TrajectoryPoint",
    "follow_route",
    "route_progress",
    "should_stop",
    "stop_at_station",
    "trajectory_from_xy",
]
