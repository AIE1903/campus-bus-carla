"""任务速度约束：把剩余任务距离转换成确定性动作。

任务层只关心「按计划在目标点前减速并停稳」，不负责障碍物感知。它和
``YoloRuleVLA`` 输出的障碍动作由 ``composer`` 取更保守者，因此任务规则失败
不会直接覆盖安全层。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..config import (
    MISSION_CREEP_SPEED_MPS,
    MISSION_CRUISE_SPEED_MPS,
    MISSION_DECEL_MPS2,
    MISSION_MAX_BRAKE,
    MISSION_MAX_THROTTLE,
    MISSION_RULE_GAIN,
)
from ..vla.base import Action


@dataclass(frozen=True)
class MissionRule:
    """剩余距离 → 目标速度 → 油门/刹车。首版直道、steer=0。"""

    cruise_speed_mps: float = MISSION_CRUISE_SPEED_MPS
    creep_speed_mps: float = MISSION_CREEP_SPEED_MPS
    decel_mps2: float = MISSION_DECEL_MPS2
    gain: float = MISSION_RULE_GAIN
    max_throttle: float = MISSION_MAX_THROTTLE
    max_brake: float = MISSION_MAX_BRAKE

    def __post_init__(self) -> None:
        for name in (
            "cruise_speed_mps",
            "creep_speed_mps",
            "decel_mps2",
            "gain",
            "max_throttle",
            "max_brake",
        ):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} 必须是非负有限数")
        if self.cruise_speed_mps <= 0.0 or self.creep_speed_mps <= 0.0:
            raise ValueError("巡航/爬行速度必须为正")
        if self.decel_mps2 <= 0.0 or self.gain <= 0.0:
            raise ValueError("减速度和增益必须为正")

    def action(self, remaining_m: float, speed_mps: float) -> Action:
        """``remaining_m <= 0`` 时强制 STOP；否则按剩余距离限制目标速度。"""
        remaining = max(0.0, float(remaining_m))
        speed = max(0.0, float(speed_mps))
        if remaining <= 0.0:
            return Action(brake=1.0, steer=0.0, intent="STOP")

        # 目标速度随剩余距离下降，但保留爬行下限；到点后再由执行器强制 STOP。
        desired = min(
            self.cruise_speed_mps,
            max(self.creep_speed_mps, math.sqrt(2.0 * self.decel_mps2 * remaining)),
        )
        error = desired - speed
        throttle = min(max(error * self.gain, 0.0), self.max_throttle)
        brake = min(max(-error * self.gain, 0.0), self.max_brake)
        intent = "BRAKE" if brake > 0.0 else "CRUISE"
        return Action(throttle=throttle, brake=brake, steer=0.0, intent=intent)
