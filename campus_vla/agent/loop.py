"""闭环主循环：tick → 观测 → 异步推理 → 校验 → 控制。

控制保持 20 Hz，推理独立完成。输入过期、推理超时、异常或非法动作时，
安全动作优先；已经超时的推理即使稍后返回，也只能记录，不能恢复旧动作。
"""

from __future__ import annotations

import time
from concurrent.futures import Future, ThreadPoolExecutor
# Py3.9/3.10 里 concurrent.futures.TimeoutError 与内建 TimeoutError 不是同一个类，
# 用内建那个 except 接不住 future.result(timeout=...) 抛的异常。
from concurrent.futures import TimeoutError as FutureTimeoutError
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
    overridden: bool = False
    override_source: str = "control_override"
    override_reason: Optional[str] = None


@dataclass(frozen=True)
class ControlOverride:
    """控制环外部注入的强制动作。

    任务层用它保证暂停/中止期间不会沿用旧巡航；AgentLoop 只认识这个通用
    类型，不反向依赖 ``campus_vla.mission``。
    """

    action: Action
    action_source: str = "control_override"
    reason: Optional[str] = None
    #: 是否让在飞推理失效。READY/BLOCKED/STOPPING 仍需推理结果推进任务状态；
    #: PAUSED/ABORTED/FAILED 等才丢弃旧结果。
    discard_inference: bool = True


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
        initial_action: Optional[Action] = None,
        control_override: Optional[Callable[[], Optional[ControlOverride]]] = None,
        blocking: bool = False,
        blocking_timeout_s: float = 600.0,
    ) -> None:
        if max_inference_s <= 0.0 or max_observation_age_s <= 0.0:
            raise ValueError("推理超时和观测有效期必须为正数")
        if blocking_timeout_s <= 0.0:
            raise ValueError("同步等待上限必须为正数")
        self.env = env
        self.adapter = adapter
        self.instruction = instruction
        self.recorder = recorder
        self.max_inference_s = float(max_inference_s)
        self.max_observation_age_s = float(max_observation_age_s)
        self.on_tick = on_tick
        #: 第一次 tick 前显式施加的动作。任务层用它保证「合法计划出来前停车」；
        #: 默认 None 保持旧行为（空 Action），不改变现有场景。
        self.initial_action = initial_action
        #: 每个控制帧和采用异步结果前调用；返回非空时强制覆盖旧动作。
        self.control_override = control_override
        #: 同步模式：每次 tick 前阻塞等推理完成，让「世界暂停」直到结果出来。
        #: CARLA 同步模式下物理只在 ``env.tick()`` 前进，所以等推理的代价是**真实时间**，
        #: 不是仿真时间 —— 行为等价于零延迟，只是整趟跑得慢。
        self.blocking = bool(blocking)
        #: 单次阻塞等待的上限。超时按推理失败处理（抛 TimeoutError），不静默降级。
        self.blocking_timeout_s = float(blocking_timeout_s)
        self._inference_seq = 0

    def _safe_act(self, obs: Observation) -> InferenceResult:
        return infer_action(self.adapter, obs)

    @staticmethod
    def _stop() -> Action:
        return Action(brake=1.0, intent="STOP")

    def _check_override(self) -> Optional[ControlOverride]:
        """调用外部 override；异常/返回类型错误时安全降级为 STOP。"""
        if self.control_override is None:
            return None
        try:
            override = self.control_override()
        except Exception as exc:  # noqa: BLE001 - 安全层不能因回调异常失效
            self._record_event(
                "control_override_error",
                timestamp=self.env.world_time,
                error=f"{type(exc).__name__}: {exc}",
            )
            return ControlOverride(
                self._stop(),
                action_source="control_override",
                reason="control_override_error",
            )
        if override is None:
            return None
        if not isinstance(override, ControlOverride) or not isinstance(override.action, Action):
            self._record_event(
                "control_override_error",
                timestamp=self.env.world_time,
                error="override 必须返回 ControlOverride 或 None",
            )
            return ControlOverride(
                self._stop(),
                action_source="control_override",
                reason="control_override_invalid",
            )
        return override

    @staticmethod
    def _override_context(
        handle: Optional[_InferenceHandle],
        override: ControlOverride,
    ) -> dict:
        return {
            "inference_id": handle.inference_id if handle is not None else None,
            "observation_id": handle.observation_id if handle is not None else None,
            "observation_timestamp": (
                handle.observation.timestamp if handle is not None else None
            ),
            "action_source": override.action_source or "control_override",
            "watchdog_reason": override.reason,
        }

    def _observation(self, result: Any, observation_id: str) -> Observation:
        extra = {
            "observation_id": observation_id,
            "truth_distance_m": result.truth_distance_m,
            "truth_in_corridor": result.truth_in_corridor,
            # 任务层的仿真定位反馈；直道前向投影，不是障碍物真值。
            "route_progress_m": result.progress_m,
            "camera_height_m": self.env.camera_height_m,
            "camera_pitch_deg": self.env.camera_pitch_deg,
        }
        ego_state = getattr(result, "ego_state", None)
        if ego_state is not None:
            extra["ego_state"] = ego_state
        # UniDriveVLA 这类六路模型要的是 extra['multi_camera']，不是单帧 frame。
        # 未启用 bev_rig 的环境（mock / yolo_rule）没有六路，直接跳过；
        # 相机是 5 Hz，前几个 tick 可能还没凑齐六路，凑不齐就不塞，
        # 让适配器按「没有六路图像」停车，比塞半套图让它静默跑偏安全。
        if getattr(self.env, "_bev_cameras", None):
            try:
                multi = self.env.multi_camera_frame()
            except Exception:
                multi = None
            if multi is not None and getattr(multi, "complete", True):
                extra["multi_camera"] = multi
        return Observation(
            timestamp=result.timestamp,
            frame=result.frame,
            speed_mps=result.speed_mps,
            instruction=self.instruction,
            extra=extra,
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
        action = self.initial_action if self.initial_action is not None else Action()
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
        supervisor_frames = supervisor_discards = 0
        blocked_waits = 0
        blocked_seconds = 0.0

        pool = ThreadPoolExecutor(max_workers=1)
        future: Optional[Future] = None
        handle: Optional[_InferenceHandle] = None
        try:
            while self.env.world_time - start < duration_s:
                override = self._check_override()
                if (override is not None and future is not None and handle is not None
                        and not handle.overridden and override.discard_inference):
                    handle.overridden = True
                    handle.override_source = override.action_source
                    handle.override_reason = override.reason
                    self._record_event(
                        "inference_overridden",
                        timestamp=self.env.world_time,
                        inference_id=handle.inference_id,
                        observation_id=handle.observation_id,
                        action_source=override.action_source,
                        reason=override.reason,
                    )
                # 时限按「实际完成时刻」裁决：tick 之间刚好返回的结果也算迟到（#2 的 85284c9）。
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

                if override is not None:
                    # 暂停/中止/无合法计划时，旧动作和旧推理都不能继续授权行驶。
                    action = override.action
                    action_context = self._override_context(handle, override)

                applied = action
                applied_context = dict(action_context)
                if applied_context.get("observation_timestamp") is not None:
                    applied_context["observation_age_s"] = max(
                        0.0,
                        self.env.world_time - applied_context["observation_timestamp"],
                    )
                if applied_context["action_source"] == "watchdog":
                    watchdog_frames += 1
                if applied_context["action_source"] == "mission_supervisor":
                    supervisor_frames += 1

                # 同步等结果：世界暂停，等这一次推理算完再推进物理。
                # 注意语义边界：结果采纳发生在 tick **之后**，所以每步仍然用
                # 上一次推理的动作 —— 固定慢一个控制周期（20 Hz 下 50 ms），
                # 不是零延迟。相对异步模式（可能落后数帧）是量级改善，
                # 报告里要按「固定一拍」写，不能写成无延迟。
                if (self.blocking and future is not None and handle is not None
                        and not future.done()
                        and not handle.timed_out and not handle.overridden):
                    _wait_start = time.monotonic()
                    try:
                        future.result(timeout=self.blocking_timeout_s)
                    except FutureTimeoutError:
                        self._record_event(
                            "blocking_wait_timeout",
                            timestamp=self.env.world_time,
                            inference_id=handle.inference_id,
                            observation_id=handle.observation_id,
                            timeout_s=self.blocking_timeout_s,
                        )
                        raise RuntimeError(
                            "同步等待超过 %.1f s，推理仍未返回（inference=%s）。"
                            "这是 blocking 模式下的硬失败——检查 GPU 与模型是否卡住，"
                            "或把 --blocking-timeout-s 放大。" % (
                                self.blocking_timeout_s, handle.inference_id)
                        ) from None
                    blocked_waits += 1
                    blocked_seconds += time.monotonic() - _wait_start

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
                    current_override = self._check_override()
                    if handle.overridden or (
                        current_override is not None
                        and current_override.discard_inference
                    ):
                        # 采用异步结果前再检查一次：暂停/中止后旧结果只记录、不执行。
                        supervisor_discards += 1
                        if current_override is not None:
                            reason_source = current_override.action_source
                            reason = current_override.reason
                            action = current_override.action
                            action_context = self._override_context(handle, current_override)
                        else:
                            reason_source = handle.override_source or "mission_supervisor"
                            reason = "supervisor_result_discarded"
                            action = self._stop()
                            action_context = {
                                "inference_id": handle.inference_id,
                                "observation_id": handle.observation_id,
                                "observation_timestamp": handle.observation.timestamp,
                                "action_source": reason_source,
                                "watchdog_reason": reason,
                            }
                        self._record_inference_result(
                            handle,
                            outcome,
                            "discarded_supervisor",
                            observation_age_s,
                            False,
                        )
                        self._record_event(
                            "supervisor_inference_discarded",
                            timestamp=result.timestamp,
                            inference_id=handle.inference_id,
                            observation_id=handle.observation_id,
                            action_source=reason_source,
                            reason=reason,
                        )
                    elif (handle.timed_out
                            or outcome.ended_monotonic - handle.submitted_monotonic
                            > self.max_inference_s):
                        # 推理可能在本次 tick 中跨过时限并返回，按实际完成时刻裁决。
                        # 与 supervisor 判别重叠时以 supervisor 为先（都丢弃，安全等价），
                        # 因此这类结果记 discarded_supervisor、不计入 late_results_discarded。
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
                            handle, outcome, "error", observation_age_s,
                            current_override is None,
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
                        if current_override is None:
                            vla_calls += 1
                        action_context = {
                            "inference_id": handle.inference_id,
                            "observation_id": handle.observation_id,
                            "observation_timestamp": handle.observation.timestamp,
                            "action_source": "inference",
                            "watchdog_reason": None,
                        }
                        self._record_inference_result(
                            handle, outcome, "completed", observation_age_s,
                            current_override is None,
                        )
                    if current_override is not None:
                        action = current_override.action
                        action_context = self._override_context(handle, current_override)
                    future = None
                    handle = None
                elif future is not None:
                    held += 1

                if future is None:
                    submit_override = override
                    if submit_override is None:
                        submit_override = self._check_override()
                    if submit_override is None or not submit_override.discard_inference:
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
            "supervisor_frames": supervisor_frames,
            "supervisor_discards": supervisor_discards,
            "blocking": self.blocking,
            "blocking_waits": blocked_waits,
            "blocking_seconds": round(blocked_seconds, 2),
            "progress_m": round(self.env.progress_m, 1),
        }
