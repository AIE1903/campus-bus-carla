"""自车轨迹的类型与校验（``EgoTrajectory``）。

分工与边界（11-27 会议 + 11-29 决定）
------------------------------------
「预测未来要走的轨迹，再跟着开」拆成三件不同的事：

1. **路线数据**：D 的全局路线／OpenDRIVE Road-Lane-s（数据，不是轨迹）；
2. **期望轨迹**（本模块）：由几何规则按路线生成的``EgoTrajectory``，确定性；
3. **学习模型预测**：以后可能有的预测器，必须带自己的 ``source``。

三者不能混成一个 ``[(x, y)]`` 列表，否则记录里分不清「哪来的轨迹」，
重放时也无法判断是否同配置。所以每帧轨迹自带 ``source`` 与
``config_version``，**几何生成的轨迹不得冒充学习模型预测**。

为什么把校验放在构造期
----------------------
轨迹错了（重复点、非单调弧长、NaN、速度倒挂）在控制侧的表现是「车突然
打满舵」或「到站停不下」，事后极难定位。这里让错误在建轨迹时立刻抛，
并且报出具体字段与索引。

坐标与角度
----------
与 ``sim.ego_state.EgoState`` 一致：``carla_world`` 世界坐标，米；航向用
角度（CARLA 约定，``yaw=0`` 指向 +x，``yaw=90`` 指向 +y）。
"""

from __future__ import annotations

import bisect
import math
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, Mapping, Sequence, Tuple

from . import geometry

#: 当前类型的记录版本。任何字段语义变化都要换版本号。
TRAJECTORY_SCHEMA_VERSION = 1

#: 相邻点弧长增量的下限（米）。低于它视为重复点。
MIN_S_STEP_M = 1e-6


@dataclass(frozen=True)
class TrajectoryPoint:
    """轨迹上的一个采样点。

    Attributes:
        s_m: 沿轨迹的弧长（米），从轨迹起点算起，严格单调递增。
        x, y: 世界坐标（米）。
        yaw_deg: 该点的航向（CARLA 约定，角度制）。
        v_mps: 该点的目标速度（米/秒），非负。
    """

    s_m: float
    x: float
    y: float
    yaw_deg: float
    v_mps: float

    def __post_init__(self) -> None:
        for name in ("s_m", "x", "y", "yaw_deg", "v_mps"):
            value = float(getattr(self, name))
            if not math.isfinite(value):
                raise ValueError("TrajectoryPoint.%s 必须为有限数，得到 %r" % (name, value))
        if self.s_m < 0.0:
            raise ValueError("TrajectoryPoint.s_m 不能为负，得到 %r" % self.s_m)
        if self.v_mps < 0.0:
            raise ValueError("TrajectoryPoint.v_mps 不能为负，得到 %r" % self.v_mps)

    def as_dict(self) -> Dict[str, float]:
        return {
            "s_m": float(self.s_m),
            "x": float(self.x),
            "y": float(self.y),
            "yaw_deg": float(self.yaw_deg),
            "v_mps": float(self.v_mps),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "TrajectoryPoint":
        missing = [key for key in ("s_m", "x", "y", "yaw_deg", "v_mps") if key not in data]
        if missing:
            raise ValueError("TrajectoryPoint 缺字段：%s" % ", ".join(missing))
        values = {}
        for key in ("s_m", "x", "y", "yaw_deg", "v_mps"):
            raw = data[key]
            if isinstance(raw, bool) or not isinstance(raw, (int, float)):
                raise ValueError("TrajectoryPoint.%s 必须是数字，得到 %r" % (key, raw))
            values[key] = float(raw)
        return cls(**values)


@dataclass(frozen=True)
class EgoTrajectory:
    """一帧期望轨迹，按弧长参数化。

    Attributes:
        points: 至少两个 ``TrajectoryPoint``，``s_m`` 严格递增。
        frame: 坐标系标识，默认 ``carla_world``；换坐标系必须换名字。
        source: 轨迹来源，例如 ``route_trajectory``（几何生成）、
            ``route_trajectory_trimmed``。**学习模型预测必须用自己的 source**。
        config_version: 生成器配置版本，用于区分「同代码不同参数」的轨迹。
        max_gap_m: 允许的最大相邻点间距；超过说明重采样漏了段。
    """

    points: Tuple[TrajectoryPoint, ...]
    frame: str = "carla_world"
    source: str = "route_trajectory"
    config_version: str = "route-traj-v1"
    max_gap_m: float = 5.0

    def __post_init__(self) -> None:
        object.__setattr__(self, "points", tuple(self.points))
        if len(self.points) < 2:
            raise ValueError("EgoTrajectory 至少需要 2 个点，得到 %d 个" % len(self.points))
        if not self.frame:
            raise ValueError("EgoTrajectory.frame 不能为空")
        if not self.source:
            raise ValueError("EgoTrajectory.source 不能为空")
        if not self.config_version:
            raise ValueError("EgoTrajectory.config_version 不能为空")
        if float(self.max_gap_m) <= 0.0:
            raise ValueError("EgoTrajectory.max_gap_m 必须为正数，得到 %r" % (self.max_gap_m,))

        previous = self.points[0]
        if previous.s_m > MIN_S_STEP_M:
            raise ValueError(
                "EgoTrajectory 必须从 s_m=0 开始，得到 %r" % (previous.s_m,)
            )
        for index in range(1, len(self.points)):
            current = self.points[index]
            step = current.s_m - previous.s_m
            if step <= MIN_S_STEP_M:
                raise ValueError(
                    "EgoTrajectory.points[%d].s_m 必须严格递增，得到 %.6f -> %.6f"
                    % (index, previous.s_m, current.s_m)
                )
            if step > float(self.max_gap_m) + MIN_S_STEP_M:
                raise ValueError(
                    "EgoTrajectory.points[%d] 与前一点间距 %.3f m 超过上限 %.3f m"
                    % (index, step, float(self.max_gap_m))
                )
            previous = current

    # ---- 只读派生量 -------------------------------------------------
    @property
    def length_m(self) -> float:
        return float(self.points[-1].s_m)

    @property
    def start(self) -> TrajectoryPoint:
        return self.points[0]

    @property
    def end(self) -> TrajectoryPoint:
        return self.points[-1]

    @property
    def s_values(self) -> Tuple[float, ...]:
        return tuple(float(point.s_m) for point in self.points)

    def duration_s(self) -> float | None:
        """按各点目标速度积分得到的预计耗时（秒）；有零速点时返回 ``None``。

        只用于给调度／评估一个量级参考，不参与控制。
        """
        total = 0.0
        for index in range(1, len(self.points)):
            ds = self.points[index].s_m - self.points[index - 1].s_m
            v = 0.5 * (self.points[index].v_mps + self.points[index - 1].v_mps)
            if v <= MIN_S_STEP_M:
                return None
            total += ds / v
        return total

    # ---- 按弧长取点 -------------------------------------------------
    def at(self, s_m: float) -> TrajectoryPoint:
        """按弧长取点；超出两端时截断到端点。

        速度线性插值、航向沿最短弧插值，避免 ±180° 附近插出反向。
        """
        clamped = max(0.0, min(float(s_m), self.length_m))
        s_values = self.s_values
        if clamped <= 0.0:
            return self.points[0]
        if clamped >= self.length_m:
            return self.points[-1]
        upper = bisect.bisect_left(s_values, clamped)
        lower = max(0, upper - 1)
        a, b = self.points[lower], self.points[upper]
        span = b.s_m - a.s_m
        t = 0.0 if span <= MIN_S_STEP_M else (clamped - a.s_m) / span
        return TrajectoryPoint(
            s_m=clamped,
            x=a.x + (b.x - a.x) * t,
            y=a.y + (b.y - a.y) * t,
            yaw_deg=geometry.interpolate_yaw_deg(a.yaw_deg, b.yaw_deg, t),
            v_mps=a.v_mps + (b.v_mps - a.v_mps) * t,
        )

    def xy(self) -> Tuple[Tuple[float, float], ...]:
        return tuple((point.x, point.y) for point in self.points)

    def project(self, x: float, y: float) -> Tuple[float, float]:
        """把外部点投影到轨迹上，返回 ``(s_m, lateral_m)``。"""
        s_m, lateral, _ = geometry.project(self.xy(), x, y, self.s_values)
        return s_m, lateral

    # ---- 记录 ---------------------------------------------------------
    def to_dict(self) -> Dict[str, Any]:
        return {
            "schema_version": TRAJECTORY_SCHEMA_VERSION,
            "frame": self.frame,
            "source": self.source,
            "config_version": self.config_version,
            "length_m": self.length_m,
            "points": [point.as_dict() for point in self.points],
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "EgoTrajectory":
        if not isinstance(data, Mapping):
            raise TypeError("EgoTrajectory.from_dict 需要映射，得到 %r" % type(data))
        version = data.get("schema_version", TRAJECTORY_SCHEMA_VERSION)
        if int(version) != TRAJECTORY_SCHEMA_VERSION:
            raise ValueError(
                "不支持的轨迹 schema_version=%r（当前 %d）"
                % (version, TRAJECTORY_SCHEMA_VERSION)
            )
        raw_points = data.get("points")
        if not isinstance(raw_points, (list, tuple)):
            raise ValueError("EgoTrajectory.points 必须是列表")
        points = tuple(
            TrajectoryPoint.from_dict(item) for item in raw_points
        )
        return cls(
            points=points,
            frame=str(data.get("frame", "carla_world")),
            source=str(data.get("source", "route_trajectory")),
            config_version=str(data.get("config_version", "route-traj-v1")),
        )


def trajectory_from_xy(
    samples: Iterable[Tuple[float, float, float, float]],
    *,
    frame: str = "carla_world",
    source: str = "route_trajectory",
    config_version: str = "route-traj-v1",
    max_gap_m: float = 5.0,
) -> EgoTrajectory:
    """由 ``(s_m, x, y, yaw_deg)``（速度另给）之外的便捷构造。

    ``samples`` 的元素是 ``(s_m, x, y, yaw_deg, v_mps)`` 五元组，供测试和
    外部生成器直接给出完整点序列。
    """
    points: list[TrajectoryPoint] = []
    for index, item in enumerate(samples):
        try:
            s_m, x, y, yaw_deg, v_mps = item
        except (TypeError, ValueError):
            raise TypeError(
                "第 %d 个轨迹点应为 (s_m, x, y, yaw_deg, v_mps)，得到 %r" % (index, item)
            )
        points.append(
            TrajectoryPoint(s_m=float(s_m), x=float(x), y=float(y),
                            yaw_deg=float(yaw_deg), v_mps=float(v_mps))
        )
    return EgoTrajectory(
        points=tuple(points),
        frame=frame,
        source=source,
        config_version=config_version,
        max_gap_m=max_gap_m,
    )
