"""自车位姿／速度／加速度与 100 m 技能任务的进度状态。

分工（12-01 阶段报告「仿真／A」项）：

- 仿真侧负责提供**真实**的自车位姿、速度和车辆转向参数；
- 本模块把 CARLA actor 的读数整理成稳定 schema，并把「100 m 任务完成／停稳」
  需要的累计里程与进度做成可单测的纯状态机。

``carla`` 不在顶层 import：本模块只依赖 actor 的鸭子类型接口
（``get_transform()``／``get_velocity()``／``get_acceleration()``），
纯 Python 单测可以直接喂假 actor，不需要 CARLA 或 GPU。

坐标约定与 ``bev.contracts.EgoPose`` 一致：``carla_world`` 世界坐标，
角度为 CARLA 约定（度；pitch 负 = 低头）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Optional


def _require_finite(name: str, value: Any) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("%s 必须为有限数，得到 %r" % (name, value))
    return number


def speed_from_velocity(velocity: Any) -> float:
    """速度向量（CARLA ``Vector3D``）的模，单位 m/s。"""
    if velocity is None:
        return 0.0
    vx = _require_finite("velocity.x", velocity.x)
    vy = _require_finite("velocity.y", velocity.y)
    vz = _require_finite("velocity.z", velocity.z)
    return math.sqrt(vx * vx + vy * vy + vz * vz)


def longitudinal_accel(acceleration: Any, yaw_deg: float) -> float:
    """把世界系加速度投影到车头方向，得到纵向加速度（m/s²）。

    CARLA 的 ``get_acceleration()`` 是世界系向量（含重力），这里只取
    水平面内沿车头方向的分量：正值 = 加速，负值 = 减速。
    """
    if acceleration is None:
        return 0.0
    ax = _require_finite("acceleration.x", acceleration.x)
    ay = _require_finite("acceleration.y", acceleration.y)
    _require_finite("acceleration.z", acceleration.z)
    yaw = math.radians(_require_finite("yaw_deg", yaw_deg))
    return ax * math.cos(yaw) + ay * math.sin(yaw)


@dataclass(frozen=True)
class EgoState:
    """一帧自车状态：位姿 + 速度/加速度 + 任务反馈。

    ``mission_distance_m`` 是任务累计里程（米），``mission_progress`` 是
    ``[0, 1]`` 的完成比例；没有任务时两者都是 0。
    """

    timestamp: float
    frame: int
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float
    speed_mps: float
    accel_mps2: float
    mission_distance_m: float = 0.0
    mission_progress: float = 0.0
    coordinate_frame: str = "carla_world"

    def __post_init__(self) -> None:
        if int(self.frame) < 0:
            raise ValueError("frame 不能为负数，得到 %s" % self.frame)
        for name in (
            "timestamp",
            "x",
            "y",
            "z",
            "roll",
            "pitch",
            "yaw",
            "speed_mps",
            "accel_mps2",
            "mission_distance_m",
            "mission_progress",
        ):
            _require_finite(name, getattr(self, name))
        if self.speed_mps < 0.0:
            raise ValueError("speed_mps 不能为负数，得到 %s" % self.speed_mps)
        if self.mission_distance_m < 0.0:
            raise ValueError(
                "mission_distance_m 不能为负数，得到 %s" % self.mission_distance_m
            )
        if not 0.0 <= self.mission_progress <= 1.0:
            raise ValueError(
                "mission_progress 必须在 [0, 1] 内，得到 %s" % self.mission_progress
            )
        if not self.coordinate_frame:
            raise ValueError("coordinate_frame 不能为空")

    def as_dict(self) -> dict:
        """可 JSON 序列化的记录视图。"""
        return {
            "timestamp": self.timestamp,
            "frame": self.frame,
            "position_m": [self.x, self.y, self.z],
            "rotation_deg": [self.roll, self.pitch, self.yaw],
            "speed_mps": self.speed_mps,
            "accel_mps2": self.accel_mps2,
            "mission_distance_m": self.mission_distance_m,
            "mission_progress": self.mission_progress,
            "coordinate_frame": self.coordinate_frame,
        }


@dataclass
class MissionProgress:
    """100 m 技能任务的累计里程与完成判定。

    语义：``update(distance_m)`` 接收的是**累计里程**（不是增量），例如
    ``CarlaEnv.progress_m``。里程只增不减：

    - 重复传入同一个值：无变化；
    - 传入更小的值（传感器抖动／回退）：忽略，不撤回已完成进度；
    - 超调（超过 ``target_m``）：如实记录 ``travelled_m``，``progress`` 钳到 1.0，
      ``remaining_m`` 为 0，``completed`` 为 True；超出部分用 ``overshoot_m`` 查看；
    - 负数或非有限值：直接报错——静默吞掉会让「走了多少」失真。
    """

    target_m: float
    travelled_m: float = 0.0

    def __post_init__(self) -> None:
        self.target_m = _require_finite("target_m", self.target_m)
        self.travelled_m = _require_finite("travelled_m", self.travelled_m)
        if self.target_m <= 0.0:
            raise ValueError("target_m 必须为正数，得到 %s" % self.target_m)
        if self.travelled_m < 0.0:
            raise ValueError("travelled_m 不能为负数，得到 %s" % self.travelled_m)

    @property
    def remaining_m(self) -> float:
        """距目标还剩多少米；到达后为 0。"""
        return max(self.target_m - self.travelled_m, 0.0)

    @property
    def completed(self) -> bool:
        """累计里程是否已达到或超过目标。"""
        return self.travelled_m >= self.target_m

    @property
    def progress(self) -> float:
        """完成比例，钳在 ``[0, 1]``。"""
        return min(self.travelled_m / self.target_m, 1.0)

    @property
    def overshoot_m(self) -> float:
        """超出目标的里程（米）；未到达为 0。"""
        return max(self.travelled_m - self.target_m, 0.0)

    def update(self, distance_m: float) -> float:
        """用最新累计里程推进状态，返回更新后的 ``travelled_m``。"""
        value = _require_finite("distance_m", distance_m)
        if value < 0.0:
            raise ValueError("累计里程不能为负数，得到 %s" % value)
        if value > self.travelled_m:
            self.travelled_m = value
        return self.travelled_m

    def reset(self) -> None:
        """回到任务起点（里程清零，目标不变）。"""
        self.travelled_m = 0.0

    def as_dict(self) -> dict:
        return {
            "target_m": self.target_m,
            "travelled_m": self.travelled_m,
            "remaining_m": self.remaining_m,
            "progress": self.progress,
            "completed": self.completed,
            "overshoot_m": self.overshoot_m,
        }


def _snapshot_frame_timestamp(vehicle: Any) -> tuple[int, float]:
    """从 actor 所在世界取当前帧号与仿真时刻（秒）。"""
    snapshot = vehicle.get_world().get_snapshot()
    timestamp = snapshot.timestamp
    elapsed = getattr(timestamp, "elapsed_seconds", timestamp)
    return int(snapshot.frame), float(elapsed)


def ego_state_from_actor(
    vehicle: Any,
    mission: Optional[MissionProgress] = None,
    *,
    frame: Optional[int] = None,
    timestamp: Optional[float] = None,
    coordinate_frame: str = "carla_world",
) -> EgoState:
    """把 CARLA 车辆 actor 的读数整理成 :class:`EgoState`。

    Args:
        vehicle: CARLA actor（或测试用的鸭子类型假 actor），需要
            ``get_transform()``、``get_velocity()``；有 ``get_acceleration()``
            时计算纵向加速度，没有就记 0。
        mission: 任务进度；只读取 ``travelled_m``／``progress``，**不会**在这里
            推进它——推进必须显式调用 ``mission.update(distance_m)``，
            否则同一帧被读两次就会重复计程。
        frame: 帧号；不传则从 ``vehicle.get_world().get_snapshot()`` 取。
            取不到（纯 Python 假 actor）时记为 0。
        timestamp: 仿真时刻（秒）；不传同上，取不到时为 0.0。
        coordinate_frame: 位姿坐标系标签，默认 ``carla_world``。
    """
    transform = vehicle.get_transform()
    location = transform.location
    rotation = transform.rotation

    velocity = None
    get_velocity = getattr(vehicle, "get_velocity", None)
    if callable(get_velocity):
        velocity = get_velocity()
    speed = speed_from_velocity(velocity)

    acceleration = None
    get_acceleration = getattr(vehicle, "get_acceleration", None)
    if callable(get_acceleration):
        acceleration = get_acceleration()
    accel = longitudinal_accel(acceleration, float(rotation.yaw))

    if frame is None or timestamp is None:
        try:
            snapshot_frame, snapshot_timestamp = _snapshot_frame_timestamp(vehicle)
        except (AttributeError, RuntimeError):
            # 纯 Python 假 actor 可能没有 get_world()；不要让单测为了一个帧号
            # 去造整个世界。真实 CARLA actor 永远有快照，不会走到这里。
            snapshot_frame, snapshot_timestamp = 0, 0.0
        if frame is None:
            frame = snapshot_frame
        if timestamp is None:
            timestamp = snapshot_timestamp

    mission_distance = 0.0
    mission_progress = 0.0
    if mission is not None:
        mission_distance = float(getattr(mission, "travelled_m", 0.0))
        mission_progress = float(getattr(mission, "progress", 0.0))

    return EgoState(
        timestamp=float(timestamp),
        frame=int(frame),
        x=float(location.x),
        y=float(location.y),
        z=float(location.z),
        roll=float(rotation.roll),
        pitch=float(rotation.pitch),
        yaw=float(rotation.yaw),
        speed_mps=speed,
        accel_mps2=accel,
        mission_distance_m=mission_distance,
        mission_progress=mission_progress,
        coordinate_frame=coordinate_frame,
    )


__all__ = [
    "EgoState",
    "MissionProgress",
    "ego_state_from_actor",
    "longitudinal_accel",
    "speed_from_velocity",
]
