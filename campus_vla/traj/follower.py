"""``PurePursuitFollower``：把 ``EgoTrajectory`` 变成 ``Action``。

为什么是纯追踪
--------------
校园路线是低速、曲率连续的车道跟随，第一版要的是**确定性、可解释、能被
纯 Python 测**的跟随器，而不是最优控制。纯追踪只用一个参数（前视距离），
转向解有闭式表达，失败时能从 ``Action.meta`` 里直接读出错在哪。

它不做的事
----------
- 不做障碍物避让、不读真值、不改变 ``yolo_rule`` 的安全层；
- 不做速度规划优化，只按轨迹给的 ``v_mps`` 做比例跟踪；
- 不把 ``steer`` 解释成方向盘角度：``Action.steer`` 是 ``[-1, 1]`` 的归一化
  指令，**正 = 右**，与 ``vla.base.Action`` 的约定一致。

放置
----
本模块产出的是「几何跟随」，不含任何模型成分；接 Agent／VLA 时由上层决定
是采用轨迹跟随还是模型动作，两者不得互相冒充。
"""

from __future__ import annotations

import math
from typing import Any, Dict, Tuple

from campus_vla.vla.base import Action

from .generator import _pose_of
from .types import EgoTrajectory

#: ``CampusBus_AIE1903`` 轴距（米），用于纯追踪的曲率解。
DEFAULT_WHEELBASE_M = 5.273

#: 归一化转向指令对应的最大前轮转角（弧度）。CARLA 的 ``steer`` 到真实轮角
#: 的映射由车辆蓝图决定，这里只做一个保守的换算，不当作标定值。
DEFAULT_MAX_STEER_RAD = 0.6


class PurePursuitFollower:
    """沿轨迹跟随，输出归一化 ``Action``。

    Args:
        lookahead_m: 基础前视距离（米）。
        speed_lookahead_s: 速度带来的额外前视（秒），``ld = lookahead + v * 该值``。
        min_lookahead_m / max_lookahead_m: 前视距离上下限。
        wheelbase_m: 轴距，影响转向解。
        max_steer_rad: 归一化 ``steer=1`` 对应的前轮转角。
        speed_gain: 速度误差到油门的比例系数。
        brake_gain: 速度误差（超速）到刹车的比例系数。
        stop_speed_mps: 目标速度低于它即按停车处理。
        speed_preview_m: 取目标速度用的近端预览距离。转向仍用前视距离，
            但速度必须看更近的点，否则终点附近会因为"前视到 v=0"提前停车。
        terminal_stop_radius_m: 只有自车距终点不超过该半径时，预览到的终点零速
            才直接表示停车；更早时回退到当前轨迹点速度，避免提前停死。
    """

    name = "pure_pursuit"

    def __init__(
        self,
        lookahead_m: float = 8.0,
        speed_lookahead_s: float = 0.6,
        min_lookahead_m: float = 4.0,
        max_lookahead_m: float = 24.0,
        wheelbase_m: float = DEFAULT_WHEELBASE_M,
        max_steer_rad: float = DEFAULT_MAX_STEER_RAD,
        speed_gain: float = 0.8,
        brake_gain: float = 1.2,
        stop_speed_mps: float = 0.2,
        speed_preview_m: float = 2.0,
        terminal_stop_radius_m: float = 0.5,
        config_version: str = "pure-pursuit-v2",
    ) -> None:
        for name, value in (
            ("lookahead_m", lookahead_m),
            ("wheelbase_m", wheelbase_m),
            ("max_steer_rad", max_steer_rad),
            ("speed_preview_m", speed_preview_m),
        ):
            if not math.isfinite(float(value)) or float(value) <= 0.0:
                raise ValueError("%s 必须为正数，得到 %r" % (name, value))
        if not math.isfinite(float(terminal_stop_radius_m)) or terminal_stop_radius_m <= 0.0:
            raise ValueError("terminal_stop_radius_m 必须为正数")
        if not 0.0 < min_lookahead_m <= max_lookahead_m:
            raise ValueError(
                "前视距离上下限不合法：min=%r max=%r" % (min_lookahead_m, max_lookahead_m)
            )
        self.lookahead_m = float(lookahead_m)
        self.speed_lookahead_s = float(speed_lookahead_s)
        self.min_lookahead_m = float(min_lookahead_m)
        self.max_lookahead_m = float(max_lookahead_m)
        self.wheelbase_m = float(wheelbase_m)
        self.max_steer_rad = float(max_steer_rad)
        self.speed_gain = float(speed_gain)
        self.brake_gain = float(brake_gain)
        self.stop_speed_mps = float(stop_speed_mps)
        self.speed_preview_m = float(speed_preview_m)
        self.terminal_stop_radius_m = float(terminal_stop_radius_m)
        self.config_version = str(config_version)

    def describe(self) -> Dict[str, Any]:
        return {
            "class": type(self).__name__,
            "lookahead_m": self.lookahead_m,
            "speed_lookahead_s": self.speed_lookahead_s,
            "min_lookahead_m": self.min_lookahead_m,
            "max_lookahead_m": self.max_lookahead_m,
            "wheelbase_m": self.wheelbase_m,
            "max_steer_rad": self.max_steer_rad,
            "speed_gain": self.speed_gain,
            "brake_gain": self.brake_gain,
            "stop_speed_mps": self.stop_speed_mps,
            "speed_preview_m": self.speed_preview_m,
            "terminal_stop_radius_m": self.terminal_stop_radius_m,
            "config_version": self.config_version,
        }

    # ---- 前视距离 ---------------------------------------------------
    def effective_lookahead(self, speed_mps: float) -> float:
        """速度越快看得越远：``ld = base + v * gain``，再夹到上下限。"""
        speed = max(0.0, float(speed_mps))
        raw = self.lookahead_m + speed * self.speed_lookahead_s
        return max(self.min_lookahead_m, min(self.max_lookahead_m, raw))

    # ---- 主入口 -----------------------------------------------------
    def compute(
        self,
        trajectory: EgoTrajectory,
        ego: Any,
        current_speed_mps: float | None = None,
    ) -> Action:
        """按轨迹与自车位姿给出控制动作。

        ``current_speed_mps`` 缺省时取 ``ego.speed_mps``，再缺省为 0。
        """
        x, y, yaw_deg = _pose_of(ego)
        speed = self._speed_of(ego, current_speed_mps)

        s_ego, lateral = trajectory.project(x, y)
        lookahead = self.effective_lookahead(speed)
        s_target = min(s_ego + lookahead, trajectory.length_m)
        target = trajectory.at(s_target)
        # 转向用前视点，**速度目标用更近的预览点**：直接取前视点的速度会在
        # 终点附近提前看到 v=0（前视 8 m 就停 8 m），表现为"离站还有一段就停死"。
        s_speed_target = min(s_ego + self.speed_preview_m, trajectory.length_m)
        speed_target_point = trajectory.at(s_speed_target)
        distance_to_end = max(0.0, trajectory.length_m - s_ego)
        if (
            speed_target_point.v_mps <= self.stop_speed_mps
            and distance_to_end > self.terminal_stop_radius_m
        ):
            speed_target_point = trajectory.at(s_ego)
            s_speed_target = s_ego

        theta = math.radians(yaw_deg)
        cos_theta, sin_theta = math.cos(theta), math.sin(theta)
        dx, dy = target.x - x, target.y - y
        # 车体系：x 向前、y 向右（CARLA 的 +y 在 +x 右侧）。
        forward = dx * cos_theta + dy * sin_theta
        right = -dx * sin_theta + dy * cos_theta
        distance = math.hypot(forward, right)

        if distance <= 1e-9:
            alpha = 0.0
        else:
            alpha = math.atan2(right, forward)
        steer_rad = math.atan2(2.0 * self.wheelbase_m * math.sin(alpha), max(distance, 1e-9))
        steer = max(-1.0, min(1.0, steer_rad / self.max_steer_rad))

        target_speed = float(speed_target_point.v_mps)
        throttle, brake, intent = self._longitudinal(speed, target_speed)

        return Action(
            throttle=throttle,
            brake=brake,
            steer=steer,
            intent=intent,
            meta={
                "trajectory_source": trajectory.source,
                "trajectory_config_version": trajectory.config_version,
                "follower_config_version": self.config_version,
                "s_m": s_ego,
                "lateral_m": lateral,
                "lookahead_m": lookahead,
                "target_s_m": target.s_m,
                "speed_target_s_m": speed_target_point.s_m,
                "target_speed_mps": target_speed,
                "current_speed_mps": speed,
                "heading_error_deg": math.degrees(alpha),
                "steer_rad": steer_rad,
                "distance_to_end_m": distance_to_end,
            },
        ).clamped()

    # ---- 内部 -------------------------------------------------------
    def _longitudinal(self, speed: float, target_speed: float) -> Tuple[float, float, str]:
        if target_speed <= self.stop_speed_mps:
            return 0.0, 1.0, "STOP"
        error = target_speed - speed
        if error >= 0.0:
            return min(1.0, error * self.speed_gain), 0.0, "CRUISE"
        return 0.0, min(1.0, -error * self.brake_gain), "BRAKE"

    @staticmethod
    def _speed_of(ego: Any, current_speed_mps: float | None) -> float:
        if current_speed_mps is not None:
            value = float(current_speed_mps)
        else:
            value = float(getattr(ego, "speed_mps", 0.0) or 0.0)
        if not math.isfinite(value):
            raise ValueError("当前速度必须为有限数，得到 %r" % (value,))
        return max(0.0, value)
