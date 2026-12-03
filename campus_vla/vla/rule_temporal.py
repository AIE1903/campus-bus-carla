"""YOLO＋多目标短窗 Track＋固定规则的独立实验适配器。"""

from __future__ import annotations

import time
from typing import Optional

from ..config import (
    ASSOCIATION_SPEED_CAP_MPS,
    NEAR_LOSS_RECHECK_S,
    NEAR_RECHECK_SPEED_MPS,
)
from ..perception.measurement import measure_detections
from ..temporal.history import ObservationHistory, TemporalInputBatch
from ..temporal.rule import TemporalRule
from ..temporal.tracking import MultiObjectTracker
from .base import Action, Observation
from .registry import register
from .rule_yolo import YoloRuleVLA


@register("yolo_temporal_rule")
class YoloTemporalRuleVLA(YoloRuleVLA):
    """与 yolo_rule 并列；不把时序分支静默替换成默认基线。"""

    def __init__(
        self,
        *args,
        tracker: Optional[MultiObjectTracker] = None,
        filter_window: int = 3,
        max_gate_m: float = 3.0,
        far_missing_s: float = 0.75,
        near_missing_s: float = 10.0,
        max_step_m: float = 4.0,
        association_speed_cap_mps: float = ASSOCIATION_SPEED_CAP_MPS,
        min_consecutive_hits: int = 2,
        require_confirmed_for_stop: bool = True,
        near_recheck_s: float = NEAR_LOSS_RECHECK_S,
        near_recheck_speed_mps: float = NEAR_RECHECK_SPEED_MPS,
        history_observations: int = 4,
        **kwargs,
    ) -> None:
        super().__init__(*args, **kwargs)
        self.temporal_rule = TemporalRule(
            corridor_half_width_m=self.corridor_half_width_m,
            obstacle_classes=self.obstacle_classes,
            controller=self.controller,
            tracker=tracker,
            filter_window=filter_window,
            max_gate_m=max_gate_m,
            far_missing_s=far_missing_s,
            near_missing_s=near_missing_s,
            max_step_m=max_step_m,
            association_speed_cap_mps=association_speed_cap_mps,
            min_consecutive_hits=min_consecutive_hits,
            require_confirmed_for_stop=require_confirmed_for_stop,
            near_recheck_s=near_recheck_s,
            near_recheck_speed_mps=near_recheck_speed_mps,
        )
        #: 工作包 B 的通用历史。这里只负责维护与记录，决策仍然是单帧的：
        #: 具体 VLM／VLA 是否吃多图，要在模型适配器里显式读取 ``last_batch``。
        self.observation_history = ObservationHistory(
            max_observations=history_observations
        )
        self.describe_params["temporal"] = self.temporal_rule.describe()
        self.describe_params["temporal"]["max_missing_s"] = (
            self.temporal_rule.tracker.max_missing_s
        )
        self.describe_params["temporal"]["history_observations"] = (
            self.observation_history.max_observations
        )

    @property
    def last_batch(self) -> Optional[TemporalInputBatch]:
        """最近一次输入历史（oldest→newest）；空历史返回 None。"""
        if len(self.observation_history) == 0:
            return None
        return self.observation_history.batch()

    def reset(self, instruction: str) -> None:
        self.temporal_rule.reset()
        self.observation_history.reset()
        super().reset(instruction)

    def _record_history(self, obs: Observation) -> TemporalInputBatch:
        """把当前观测加入有界历史；时间回退等价于新 run，重置后重新开始。"""
        observation_id = obs.extra.get("observation_id")
        for attempt in (1, 2):
            try:
                return self.observation_history.append(
                    obs, observation_id=observation_id
                )
            except ValueError:
                if attempt == 2:
                    raise
                # 观测时间回退／重复：与 Track 采用同一策略，重置后继续。
                self.observation_history.reset()
        raise AssertionError("unreachable")

    def act(self, obs: Observation) -> Action:
        self._sync_camera(obs)
        started = time.perf_counter()
        detections = self.detector.detect(obs.frame)
        inference_ms = (time.perf_counter() - started) * 1000.0
        measurements = measure_detections(
            detections, self.camera, self.corridor_half_width_m
        )
        action = self.temporal_rule.decide(obs.timestamp, measurements, obs.speed_mps)
        batch = self._record_history(obs)
        history_meta = batch.metadata()
        action.meta["perception"] = f"{self.weights}+temporal"
        action.meta["inference_ms"] = round(inference_ms, 1)
        action.meta["history_length"] = history_meta["history_length"]
        action.meta["history_observation_ids"] = history_meta["history_observation_ids"]
        action.meta["history_relative_times_s"] = history_meta["history_relative_times_s"]
        return action
