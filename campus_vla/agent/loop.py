"""闭环主循环：tick → 观测 → 异步推理 → 校验 → 控制。

控制保持 20 Hz，推理独立完成。输入过期、推理超时、异常或非法动作时，
安全动作优先；已经超时的推理即使稍后返回，也只能记录，不能恢复旧动作。
"""

from __future__ import annotations

import time
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from typing import Any, Callable, Optional

from ..vla.base import Action, Observation
from .inference import InferenceResult, action_to_dict, infer_action


@dataclass
class _InferenceHandle:
    inference_id: str
    observation_id: str
    observation: Observation
    submitted_at_wall: float
    submitted_monotonic: float
    timed_out: bool = False


class AgentLoop:
    """把 CarlaEnv 和 VLAAdapter 接成带失效保护的闭环。"""

    def __init__(
        self,
        env: Any,
        adapter: Any,
        instruction: str = "沿车道行驶，遇到障碍物减速并停车",
        recorder: Any = None,
        max_inference_s: float = 5.0,
        max_observation_age_s: float = 1.0,
        on_tick: Optional[Callable[[float], None]] = None,
    ) -> None:
        if max_inference_s <= 0.0 or max_observation_age_s <= 0.0:
            raise ValueError("推理超时和观测有效期必须为正数")
        self.env = env
        self.adapter = adapter
        self.instruction = instruction
        self.recorder = recorder
        self.max_inference_s = float(max_inference_s)
        self.max_observation_age_s = float(max_observation_age_s)
        self.on_tick = on_tick
        self._inference_seq = 0

    def _safe_act(self, obs: Observation) -> InferenceResult:
        return infer_action(self.adapter, obs)

    @staticmethod
    def _stop() -> Action:
        return Action(brake=1.0, intent="STOP")

    def _observation(self, result: Any, observation_id: str) -> Observation:
        return Observation(
            timestamp=result.timestamp,
            frame=result.frame,
            speed_mps=result.speed_mps,
            instruction=self.instruction,
            extra={
                "observation_id": observation_id,
                "truth_distance_m": result.truth_distance_m,
                "truth_in_corridor": result.truth_in_corridor,
                "camera_height_m": self.env.camera_height_m,
                "camera_pitch_deg": self.env.camera_pitch_deg,
            },
        )

    def _record_event(self, event_type: str, **fields: Any) -> None:
        method = getattr(self.recorder, "record_event", None)
        if method is not None:
            method(event_type, **fields)

    def _timeout_action(self, handle: _InferenceHandle) -> tuple[Action, dict]:
        if not handle.timed_out:
            handle.timed_out = True
            self._record_event(
                "inference_timeout",
                timestamp=self.env.world_time,
                inference_id=handle.inference_id,
                observation_id=handle.observation_id,
                timeout_s=self.max_inference_s,
            )
        return self._stop(), {
            "inference_id": handle.inference_id,
            "observation_id": handle.observation_id,
            "observation_timestamp": handle.observation.timestamp,
            "action_source": "watchdog",
            "watchdog_reason": "inference_timeout",
        }

    def _submit(self, pool: ThreadPoolExecutor, result: Any) -> tuple[Future, _InferenceHandle]:
        self._inference_seq += 1
        inference_id = f"inf-{self._inference_seq:06d}"
        observation_id = f"obs-{self._inference_seq:06d}"
        # observation_id 进 extra：适配器的内部历史（如 ObservationHistory）用它
        # 对齐 frames.jsonl 与 inferences.jsonl，不新增公共契约字段。
        obs = self._observation(result, observation_id)
        handle = _InferenceHandle(
            inference_id=inference_id,
            observation_id=observation_id,
            observation=obs,
            submitted_at_wall=time.time(),
            submitted_monotonic=time.monotonic(),
        )
        method = getattr(self.recorder, "record_inference_input", None)
        if method is not None:
            method(
                handle.inference_id,
                handle.observation_id,
                obs,
                adapter_name=getattr(self.adapter, "name", type(self.adapter).__name__),
                submitted_at_wall=handle.submitted_at_wall,
            )
        return pool.submit(self._safe_act, obs), handle

    def _record_inference_result(
        self,
        handle: _InferenceHandle,
        outcome: InferenceResult,
        status: str,
        observation_age_s: float,
        action_will_apply: bool,
    ) -> None:
        method = getattr(self.recorder, "write_inference", None)
        if method is not None:
            method({
                "event": status,
                "inference_id": handle.inference_id,
                "observation_id": handle.observation_id,
                "observation_timestamp": handle.observation.timestamp,
                "submitted_at_wall": handle.submitted_at_wall,
                "started_at_wall": outcome.started_at_wall,
                "ended_at_wall": outcome.ended_at_wall,
                "roundtrip_ms": (time.monotonic() - handle.submitted_monotonic) * 1000.0,
                "inference_duration_ms": outcome.duration_ms,
                "observation_age_s": observation_age_s,
                "action_will_apply": action_will_apply,
                "raw_action": outcome.raw_action,
                "validated_action": action_to_dict(outcome.action),
                "error": outcome.error,
            })

    def run(self, duration_s: float = 60.0, stop_when=None) -> dict:
        """运行指定仿真时长并返回控制、推理和失效保护统计。"""
        self.adapter.reset(self.instruction)
        self._inference_seq = 0

        start = self.env.world_time
        action = Action()
        action_context = {
            "inference_id": None,
            "observation_id": None,
            "observation_timestamp": None,
            "action_source": "initial",
            "watchdog_reason": None,
        }
        speeds: list[float] = []
        frames = collisions = vla_calls = held = 0
        submitted = completed = timeouts = stale = late = errors = watchdog_frames = 0
        stale_action_expiries = 0

        pool = ThreadPoolExecutor(max_workers=1)
        future: Optional[Future] = None
        handle: Optional[_InferenceHandle] = None
        try:
            while self.env.world_time - start < duration_s:
                if future is not None and handle is not None:
                    checked_at = time.monotonic()
                    if future.done():
                        checked_at = future.result().ended_monotonic
                    if (handle.timed_out
                            or checked_at - handle.submitted_monotonic > self.max_inference_s):
                        timeouts += int(not handle.timed_out)
                        action, action_context = self._timeout_action(handle)

                observation_timestamp = action_context.get("observation_timestamp")
                if (action_context.get("action_source") == "inference"
                        and observation_timestamp is not None):
                    observation_age_s = max(
                        0.0, self.env.world_time - observation_timestamp
                    )
                    if observation_age_s > self.max_observation_age_s:
                        stale_action_expiries += 1
                        action = self._stop()
                        action_context = {
                            **action_context,
                            "action_source": "stale_observation",
                            "watchdog_reason": "stale_observation",
                        }
                        self._record_event(
                            "stale_action_expired",
                            timestamp=self.env.world_time,
                            inference_id=action_context["inference_id"],
                            observation_id=action_context["observation_id"],
                            observation_age_s=observation_age_s,
                            max_observation_age_s=self.max_observation_age_s,
                        )

                applied = action
                applied_context = dict(action_context)
                if applied_context.get("observation_timestamp") is not None:
                    applied_context["observation_age_s"] = max(
                        0.0,
                        self.env.world_time - applied_context["observation_timestamp"],
                    )
                if applied_context["action_source"] == "watchdog":
                    watchdog_frames += 1

                result = self.env.tick(applied)
                frames += 1
                speeds.append(result.speed_mps)
                collisions += int(result.collision)
                if self.on_tick is not None:
                    self.on_tick(result.timestamp)
                if self.recorder is not None:
                    self.recorder.write(result, applied, decision=applied_context)

                if future is not None and handle is not None and future.done():
                    outcome: InferenceResult = future.result()
                    completed += 1
                    observation_age_s = max(
                        0.0, result.timestamp - handle.observation.timestamp
                    )
                    # 推理可能在本次 tick 中跨过时限并返回，按实际完成时刻裁决。
                    if (handle.timed_out
                            or outcome.ended_monotonic - handle.submitted_monotonic > self.max_inference_s):
                        timeouts += int(not handle.timed_out)
                        action, action_context = self._timeout_action(handle)
                        late += 1
                        self._record_inference_result(
                            handle, outcome, "discarded_late", observation_age_s, False
                        )
                        self._record_event(
                            "late_inference_discarded",
                            timestamp=result.timestamp,
                            inference_id=handle.inference_id,
                        )
                    elif outcome.error is not None:
                        errors += 1
                        action = outcome.action
                        action_context = {
                            "inference_id": handle.inference_id,
                            "observation_id": handle.observation_id,
                            "observation_timestamp": handle.observation.timestamp,
                            "action_source": "adapter_error",
                            "watchdog_reason": "adapter_error",
                        }
                        self._record_inference_result(
                            handle, outcome, "error", observation_age_s, True
                        )
                    elif observation_age_s > self.max_observation_age_s:
                        stale += 1
                        action = self._stop()
                        action_context = {
                            "inference_id": handle.inference_id,
                            "observation_id": handle.observation_id,
                            "observation_timestamp": handle.observation.timestamp,
                            "action_source": "stale_observation",
                            "watchdog_reason": "stale_observation",
                        }
                        self._record_inference_result(
                            handle, outcome, "discarded_stale", observation_age_s, False
                        )
                    else:
                        action = outcome.action
                        vla_calls += 1
                        action_context = {
                            "inference_id": handle.inference_id,
                            "observation_id": handle.observation_id,
                            "observation_timestamp": handle.observation.timestamp,
                            "action_source": "inference",
                            "watchdog_reason": None,
                        }
                        self._record_inference_result(
                            handle, outcome, "completed", observation_age_s, True
                        )
                    future = None
                    handle = None
                elif future is not None:
                    held += 1

                if future is None:
                    next_future, next_handle = self._submit(pool, result)
                    future, handle = next_future, next_handle
                    submitted += 1

                if stop_when is not None and stop_when():
                    break
        finally:
            if future is not None and handle is not None and not future.done():
                self._record_event(
                    "run_finished_with_inference",
                    timestamp=self.env.world_time,
                    inference_id=handle.inference_id,
                    timed_out=handle.timed_out,
                )
            pool.shutdown(wait=False, cancel_futures=True)

        duration = self.env.world_time - start
        return {
            "frames": frames,
            "duration_s": round(duration, 2),
            "mean_speed_mps": round(sum(speeds) / len(speeds), 3) if speeds else 0.0,
            "max_speed_mps": round(max(speeds), 3) if speeds else 0.0,
            "collisions": collisions,
            "vla_calls": vla_calls,
            "held_frames": held,
            "inference_submitted": submitted,
            "inference_completed": completed,
            "inference_timeouts": timeouts,
            "stale_results": stale,
            "stale_action_expiries": stale_action_expiries,
            "late_results_discarded": late,
            "adapter_errors": errors,
            "watchdog_frames": watchdog_frames,
            "progress_m": round(self.env.progress_m, 1),
        }
