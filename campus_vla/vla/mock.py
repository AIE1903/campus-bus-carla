"""零模型适配器：让闭环在没有模型的情况下先跑通。

它同时是**适配器的参考实现**——照这个文件的结构写你自己的模型即可。

关键点：它读的是 ``obs.extra["nearest_distance_m"]``，那是 CARLA 的**真值**。
换句话说这是开卷考试，只适合验证链路，不能当成感知算法的成绩。
真正靠图像工作的版本是 ``rule_yolo``——两者的区别**只有距离从哪来**，
决策规则是同一个 ``FixedRuleController``。
"""

from __future__ import annotations

from ..config import (
    BRAKE_DISTANCE_M,
    CRUISE_SPEED_MPS,
    SLOW_SPEED_MPS,
    STOP_DISTANCE_M,
)
from .base import Action, Observation
from .registry import register
from .rules import FixedRuleController


@register("mock")
class MockVLA:
    """吃真值距离的规则版「假 VLA」。"""

    name = "mock"

    def __init__(
        self,
        brake_distance_m: float = BRAKE_DISTANCE_M,
        stop_distance_m: float = STOP_DISTANCE_M,
        cruise_speed_mps: float = CRUISE_SPEED_MPS,
        slow_speed_mps: float = SLOW_SPEED_MPS,
        hold_speed_mps: float = 0.3,
    ) -> None:
        self.controller = FixedRuleController(
            cruise_speed_mps=cruise_speed_mps,
            slow_speed_mps=slow_speed_mps,
            brake_distance_m=brake_distance_m,
            stop_distance_m=stop_distance_m,
            hold_speed_mps=hold_speed_mps,
        )
        self._instruction = ""

    def describe(self) -> dict:
        return {
            "brake_distance_m": self.controller.brake_distance_m,
            "stop_distance_m": self.controller.stop_distance_m,
            "cruise_speed_mps": self.controller.cruise_speed_mps,
            "slow_speed_mps": self.controller.slow_speed_mps,
            "hold_speed_mps": self.controller.hold_speed_mps,
        }

    @property
    def latency_hint_s(self) -> float:
        return 0.0

    def reset(self, instruction: str) -> None:
        self._instruction = instruction

    def act(self, obs: Observation) -> Action:
        distance = obs.extra.get("truth_distance_m")
        if distance is None:
            distance = obs.extra.get("nearest_distance_m")  # 旧字段兜底
        action = self.controller.decide(distance, obs.speed_mps)
        return Action(
            throttle=action.throttle,
            brake=action.brake,
            steer=action.steer,
            intent=action.intent,
            # 注意：这里**不上报** perception_distance_m。
            # 它拿的是真值，不是感知结果；如果上报了，评估会把 mock 当成
            # 「测距误差为 0 的完美感知」，污染 perception_error 指标。
            meta={"perception": "ground_truth"},
        )
