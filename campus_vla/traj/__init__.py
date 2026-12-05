"""自车轨迹：类型、路线生成器与纯追踪跟随器（纯 Python，不依赖 CARLA）。

分工：C 主责第一版轨迹生成与跟随（11-27 会议、11-29 决定），不等待 BEV；
Agent／VLA 后续复用同一 ``EgoTrajectory`` 接口。几何生成的轨迹
（``source="route_trajectory"``）**不得冒充学习模型预测**。

模块划分：

- ``geometry``：平面几何（弧长、投影、重采样、航向），无状态、可单测；
- ``types``：``EgoTrajectory`` / ``TrajectoryPoint``，构造期校验 + 记录序列化；
- ``generator``：``RouteTrajectoryGenerator``，路线 + 位姿 → 轨迹（含曲率限速）；
- ``follower``：``PurePursuitFollower``，轨迹 + 位姿 → ``Action``。
"""

from .follower import DEFAULT_MAX_STEER_RAD, DEFAULT_WHEELBASE_M, PurePursuitFollower
from .generator import DEFAULT_CRUISE_MPS, DEFAULT_SPACING_M, RouteTrajectoryGenerator
from .types import (
    TRAJECTORY_SCHEMA_VERSION,
    EgoTrajectory,
    TrajectoryPoint,
    trajectory_from_xy,
)

__all__ = [
    "DEFAULT_CRUISE_MPS",
    "DEFAULT_MAX_STEER_RAD",
    "DEFAULT_SPACING_M",
    "DEFAULT_WHEELBASE_M",
    "EgoTrajectory",
    "PurePursuitFollower",
    "RouteTrajectoryGenerator",
    "TRAJECTORY_SCHEMA_VERSION",
    "TrajectoryPoint",
    "trajectory_from_xy",
]
