"""``RouteTrajectoryGenerator``：按路线几何生成**确定性**自车轨迹。

它做什么
--------
输入一条世界坐标折线（D 的全局路线／Road-Lane-s 采样）与自车位姿，输出
``EgoTrajectory``：从自车在路线上的投影点起，按固定间距重采样，给每个点
配目标速度。

它不做什么
----------
- 不做感知、不读障碍物真值、不改变 ``yolo_rule`` 行为；
- 不预测其他交通参与者；
- 不冒充学习模型：``source`` 固定写 ``route_trajectory``，学习预测器必须
  用别的 ``source``，否则记录会被误读成「模型预测」；
- 不负责转向执行，跟随在 ``follower.PurePursuitFollower``。

速度怎么给
----------
默认按曲率限速：``v = min(cruise, sqrt(a_lat_max / |k|))``，再用
``max_decel_mps2`` 做一次反向可达性裁剪，保证进入弯道前就已经减速。
这是几何规则，不是学习结果，也不声称最优。

裁剪到自车位置
--------------
轨迹从自车在路线上的投影点开始，**不含已经走过的部分**；这样跟随器的
进度 ``s`` 与「离终点还有多远」一致，到站判定不需要再做减法。
"""

from __future__ import annotations

import math
from typing import Any, List, Sequence, Tuple

from . import geometry
from .types import EgoTrajectory, TrajectoryPoint

#: 默认重采样间距（米）。1 m 对 12 m 校巴足够细，也不至于让记录膨胀。
DEFAULT_SPACING_M = 1.0

#: 默认巡航速度（米/秒）。约 29 km/h，校园限速量级。
DEFAULT_CRUISE_MPS = 8.0

#: 曲率计算的三点最小位移（米）。低于它视为共线，曲率记 0。
_MIN_TURN_DISPLACEMENT_M = 1e-6


def _pose_of(ego: Any) -> Tuple[float, float, float]:
    """从 ``EgoState``／``(x, y, yaw)``／映射里取位姿。

    只取平面位姿：轨迹生成不使用 roll/pitch，也不使用速度（速度来自轨迹本身）。
    """
    if isinstance(ego, dict):
        x, y = ego["x"], ego["y"]
        yaw = ego.get("yaw_deg", ego.get("yaw", 0.0))
    elif hasattr(ego, "x") and hasattr(ego, "y"):
        x, y = ego.x, ego.y
        yaw = getattr(ego, "yaw", getattr(ego, "yaw_deg", 0.0))
    else:
        try:
            x, y, yaw = ego
        except (TypeError, ValueError):
            raise TypeError("ego 应为 (x, y, yaw) 或带 x/y/yaw 的对象，得到 %r" % (ego,))
    for name, value in (("x", x), ("y", y), ("yaw", yaw)):
        if not math.isfinite(float(value)):
            raise ValueError("ego.%s 必须为有限数，得到 %r" % (name, value))
    return float(x), float(y), float(yaw)


def curvature_at(
    previous: Tuple[float, float],
    current: Tuple[float, float],
    following: Tuple[float, float],
) -> float:
    """三点离散曲率（1/米），逆时针为正、顺时针为负。

    用三角形外接圆：``k = 2 * 叉积 / (|a| |b| |c|)``，退化（共线或重合）时为 0。
    """
    ax, ay = previous
    bx, by = current
    cx, cy = following
    ab = math.hypot(bx - ax, by - ay)
    bc = math.hypot(cx - bx, cy - by)
    ca = math.hypot(ax - cx, ay - cy)
    if min(ab, bc, ca) < _MIN_TURN_DISPLACEMENT_M:
        return 0.0
    cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    denominator = ab * bc * ca
    if denominator <= 0.0:
        return 0.0
    return 2.0 * cross / denominator


class RouteTrajectoryGenerator:
    """把世界坐标路线变成可跟随的 ``EgoTrajectory``。

    Args:
        spacing_m: 重采样间距（米）。
        cruise_speed_mps: 直线目标速度（米/秒）。
        min_speed_mps: 弯道限速的下限，避免曲率尖锐处算出让车停下的速度。
        max_lat_accel_mps2: 允许的横向加速度，曲率限速用它反推速度。
        max_decel_mps2: 反向可达性裁剪用的减速度，保证弯前提前减速。
        curvature_speed_cap: 关掉就退化成恒定巡航速度（便于对照与消融）。
        max_gap_m: 允许的最大点间距，写进轨迹供校验。
        config_version: 配置版本，任何参数变化都应换它。
    """

    def __init__(
        self,
        spacing_m: float = DEFAULT_SPACING_M,
        cruise_speed_mps: float = DEFAULT_CRUISE_MPS,
        min_speed_mps: float = 1.0,
        max_lat_accel_mps2: float = 2.5,
        max_decel_mps2: float = 2.0,
        curvature_speed_cap: bool = True,
        max_gap_m: float = 5.0,
        config_version: str = "route-traj-v1",
    ) -> None:
        if spacing_m <= 0.0:
            raise ValueError("spacing_m 必须为正数，得到 %r" % (spacing_m,))
        if cruise_speed_mps <= 0.0:
            raise ValueError("cruise_speed_mps 必须为正数，得到 %r" % (cruise_speed_mps,))
        if not 0.0 <= min_speed_mps <= cruise_speed_mps:
            raise ValueError(
                "min_speed_mps 必须在 [0, cruise_speed_mps] 内，得到 %r" % (min_speed_mps,)
            )
        if max_lat_accel_mps2 <= 0.0:
            raise ValueError("max_lat_accel_mps2 必须为正数，得到 %r" % (max_lat_accel_mps2,))
        if max_decel_mps2 <= 0.0:
            raise ValueError("max_decel_mps2 必须为正数，得到 %r" % (max_decel_mps2,))
        if max_gap_m < spacing_m:
            raise ValueError(
                "max_gap_m 不能小于 spacing_m（%r < %r）" % (max_gap_m, spacing_m)
            )
        self.spacing_m = float(spacing_m)
        self.cruise_speed_mps = float(cruise_speed_mps)
        self.min_speed_mps = float(min_speed_mps)
        self.max_lat_accel_mps2 = float(max_lat_accel_mps2)
        self.max_decel_mps2 = float(max_decel_mps2)
        self.curvature_speed_cap = bool(curvature_speed_cap)
        self.max_gap_m = float(max_gap_m)
        self.config_version = str(config_version)

    # ---- 可追溯性 ---------------------------------------------------
    def describe(self) -> dict:
        """会改变轨迹的构造参数，供记录与重放比对（同 ``VLAAdapter.describe`` 习惯）。"""
        return {
            "class": type(self).__name__,
            "spacing_m": self.spacing_m,
            "cruise_speed_mps": self.cruise_speed_mps,
            "min_speed_mps": self.min_speed_mps,
            "max_lat_accel_mps2": self.max_lat_accel_mps2,
            "max_decel_mps2": self.max_decel_mps2,
            "curvature_speed_cap": self.curvature_speed_cap,
            "config_version": self.config_version,
        }

    # ---- 主入口 -----------------------------------------------------
    def generate(self, route: Sequence[Any], ego: Any) -> EgoTrajectory:
        """生成从自车投影点起、沿路线到终点的轨迹。"""
        return self.generate_from_s(route, ego, start_s=None)

    def generate_from_s(
        self,
        route: Sequence[Any],
        ego: Any,
        start_s: float | None = None,
    ) -> EgoTrajectory:
        """同 ``generate``，但可显式指定起点弧长（路线拼接、任务续跑时用）。"""
        points = geometry.dedupe(geometry.as_points(route))
        if len(points) < 2:
            raise ValueError(
                "路线至少需要 2 个不同点，去重后得到 %d 个" % len(points)
            )
        cumulative = geometry.cumulative_s(points)
        total = cumulative[-1]

        if start_s is None:
            x, y, _ = _pose_of(ego)
            s0, _, _ = geometry.project(points, x, y, cumulative)
        else:
            s0 = max(0.0, min(float(start_s), total))

        if total - s0 <= self.spacing_m:
            raise ValueError(
                "路线剩余长度 %.3f m 不足以生成轨迹（起点 s=%.3f，总长 %.3f）"
                % (total - s0, s0, total)
            )

        samples = geometry.resample_from(points, s0, self.spacing_m, cumulative)
        if len(samples) < 2:
            raise ValueError("重采样后不足 2 个点，检查路线与间距")

        speeds = self._target_speeds([item[1] for item in samples])
        trajectory_points = [
            TrajectoryPoint(
                s_m=sample_s - samples[0][0],
                x=position[0],
                y=position[1],
                yaw_deg=yaw,
                v_mps=speed,
            )
            for (sample_s, position, yaw), speed in zip(samples, speeds)
        ]
        return EgoTrajectory(
            points=tuple(trajectory_points),
            source="route_trajectory",
            config_version=self.config_version,
            max_gap_m=max(self.max_gap_m, self.spacing_m * 1.5),
        )

    # ---- 速度剖面 ---------------------------------------------------
    def _target_speeds(self, positions: Sequence[Tuple[float, float]]) -> List[float]:
        count = len(positions)
        if not self.curvature_speed_cap or count < 3:
            return [self.cruise_speed_mps] * count

        curvatures: List[float] = []
        for index in range(count):
            # 端点也要限速：用最近的三点算曲率，否则「整段弯道」会在首尾冒出巡航速度。
            if index == 0:
                triple = (0, 1, 2)
            elif index == count - 1:
                triple = (count - 3, count - 2, count - 1)
            else:
                triple = (index - 1, index, index + 1)
            curvatures.append(
                abs(curvature_at(positions[triple[0]], positions[triple[1]],
                                 positions[triple[2]]))
            )

        # 取 ±2 点窗口内的最大曲率：重采样最后一段常被截短（只剩零点几米），
        # 三点几乎共线会把弯道末尾误判成直道、冒出巡航速度。窗口取 2 是因为
        # 截断段会同时污染最后两个索引的三点组合，只取 ±1 仍不够。
        windowed = [
            max(curvatures[max(0, index - 2): index + 3]) for index in range(count)
        ]

        speeds: List[float] = []
        for kappa in windowed:
            if kappa <= _MIN_TURN_DISPLACEMENT_M:
                speeds.append(self.cruise_speed_mps)
            else:
                limited = math.sqrt(self.max_lat_accel_mps2 / kappa)
                speeds.append(max(self.min_speed_mps, min(self.cruise_speed_mps, limited)))

        # 反向可达性裁剪：从后往前，保证 v[i]^2 <= v[i+1]^2 + 2*a*ds。
        for index in range(count - 2, -1, -1):
            ds = math.hypot(
                positions[index + 1][0] - positions[index][0],
                positions[index + 1][1] - positions[index][1],
            )
            reachable = math.sqrt(speeds[index + 1] ** 2 + 2.0 * self.max_decel_mps2 * ds)
            speeds[index] = min(speeds[index], reachable)

        return [max(0.0, speed) for speed in speeds]
