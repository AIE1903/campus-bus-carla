"""Low-frequency model decisions over execution feedback, while motion is held."""

from __future__ import annotations

import json
import math
import time
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from queue import Empty, SimpleQueue
from typing import Any, Callable, Optional

from ..bev.contracts import EGO_COORDINATE_FRAME
from ..vla.base import Action
from .executor import MissionExecutor
from .planner import PlannerWorkerError
from .schema import TERMINAL_STATES, MissionState


REVIEW_PROMPT_VERSION = "mission-review-v4"
WAIT_INTERVAL_S = 2.0
#: 单次事件的等待预算按**仿真时间**计；到期不再判任务失败，改由安全层仲裁。
WAIT_BUDGET_S = 60.0
#: 连续相同上下文的 wait 次数达到该值即提前仲裁，避免反复占用 GPU。
ARBITRATION_MAX_WAITS = 4
#: 仲裁要求的近场空窗（车体系，纵向/横向）。
ARBITRATION_RANGE_X_M = 12.0
ARBITRATION_RANGE_Y_M = 3.0
#: 上下文没变时的最小重问间隔（仿真秒）。
REASK_HEARTBEAT_S = 10.0
#: 硬上限，防止靠仿真时间也停不下来（异常保护，不是正常路径）。
MAX_REVIEW_ATTEMPTS = 20


@dataclass(frozen=True)
class MissionReviewRequest:
    instruction: str
    review_id: str
    frame: Any
    observation_timestamp: float
    allowed_decisions: tuple[str, ...]
    context: dict[str, Any]


def _strip_outer_fence(text: str) -> str:
    """只剥掉整段最外层代码围栏；围栏外的散文一律保留，交由解析拒绝。"""
    body = text.strip().lstrip("\ufeff")
    if not body.startswith("```"):
        return body
    first_newline = body.find("\n")
    if first_newline < 0:
        return body
    inner = body[first_newline + 1:]
    stripped = inner.rstrip()
    if not stripped.endswith("```"):
        return body
    return stripped[:-3].strip()


def parse_review_decision(text: str, allowed: tuple[str, ...]) -> str:
    """One JSON object and one authorized task-level decision."""
    def reject_duplicate_keys(pairs):
        values = dict(pairs)
        if len(values) != len(pairs):
            raise ValueError("duplicate review field")
        return values

    payload = json.loads(_strip_outer_fence(text), object_pairs_hook=reject_duplicate_keys)
    if not isinstance(payload, dict) or set(payload) != {"decision"}:
        raise ValueError("review must contain exactly one decision field")
    decision = payload["decision"]
    if not isinstance(decision, str) or decision not in allowed:
        raise ValueError("decision is outside the allowed set")
    return decision


#: 自车包络（12.00 m × 3.15 m 校巴，含安全余量）。六路融合会把自车车体
#: 本身检成目标：2026-12-07 实跑在停站复查里出现 1.3 m 处的 truck，
#: 让模型一直回答 wait。包络内的检测一律不作为复查观测。
EGO_HALF_LENGTH_M = 6.5
EGO_HALF_WIDTH_M = 1.9
#: 复查只看近场。真实 YOLO 在六路远景上会输出「airplane 51 m、侧向 46 m」
#: 这类幻觉目标（2026-12-07 22:01 实跑），模型据此持续选择等待。
REVIEW_MAX_RANGE_M = 30.0


def bev_review_context(context: dict, max_age_s: float) -> dict:
    """Pass only current, synchronized target detections, without simulator truth."""
    age = context.get("observation_age_s")
    if not isinstance(age, (int, float)) or not math.isfinite(age):
        age = None
    sample = {
        "status": context.get("status", "unknown"),
        "sensor_frame": context.get("sensor_frame"),
        "observation_age_s": age,
    }
    if (sample["status"] != "complete" or context.get("errors")
            or age is None or not 0.0 <= age <= max_age_s):
        sample["status"] = "unavailable"
        return sample
    keys = ("class_name", "bev_x_m", "bev_y_m", "source_camera_ids", "max_confidence")
    objects = context.get("objects", [])
    outside = [
        item for item in objects
        if abs(float(item["bev_x_m"])) > EGO_HALF_LENGTH_M
        or abs(float(item["bev_y_m"])) > EGO_HALF_WIDTH_M
    ]
    near = [
        item for item in outside
        if math.hypot(float(item["bev_x_m"]), float(item["bev_y_m"])) <= REVIEW_MAX_RANGE_M
    ]
    sample["detected_count"] = len(near)
    sample["ego_footprint_filtered"] = len(objects) - len(outside)
    sample["range_filtered"] = len(outside) - len(near)
    sample["objects"] = [
        {key: item[key] for key in keys}
        for item in sorted(near, key=lambda item: math.hypot(item["bev_x_m"], item["bev_y_m"]))[:12]
    ]
    sample["coordinate_frame"] = EGO_COORDINATE_FRAME
    return sample


def _front_safety_note(status: str, target: dict, in_corridor: int) -> str:
    """把规则对具体目标的结论写成一句话，供模型复核时引用。"""
    if status == "unknown":
        return "当前没有可靠的前视判定，按未确认处理"
    described = ""
    if target.get("class_name"):
        parts = [str(target["class_name"])]
        if target.get("distance_m") is not None:
            parts.append("距离 %.1f m" % float(target["distance_m"]))
        if target.get("lateral_m") is not None:
            parts.append("横向 %.1f m" % float(target["lateral_m"]))
        described = "、".join(parts) + "；"
    if status == "blocked":
        return described + "规则要求停车，阻挡未解除"
    if status == "caution":
        return described + "规则要求减速，起步会与目标冲突"
    if in_corridor <= 0:
        return described + "规则没有把任何目标判在本车道内，且不要求制动"
    return described + "有目标在本车道内，但距离和速度允许，规则不要求制动"


def _front_safety_from_action(action: Action) -> dict:
    meta = action.meta or {}
    intent, brake = meta.get("obstacle_action_intent"), meta.get("obstacle_action_brake")
    if not isinstance(brake, (int, float)) or intent not in ("CRUISE", "BRAKE", "STOP"):
        return {"status": "unknown", "reason": "missing_obstacle_decision"}
    if meta.get("unsupported_steer"):
        return {"status": "blocked", "reason": "unsupported_obstacle_steer"}
    if intent == "STOP" or brake >= 1.0:
        status, reason = "blocked", "obstacle_stop"
    elif intent == "BRAKE" or brake > 0.0:
        status, reason = "caution", "obstacle_brake"
    else:
        status, reason = "clear", "front_rule_requests_no_brake"
    measurements = meta.get("measurements") or []
    in_corridor = sum(
        1 for item in measurements
        if isinstance(item, dict) and item.get("in_corridor") and item.get("is_obstacle")
    )
    target = {
        "class_name": meta.get("class_name"),
        "distance_m": meta.get("perception_distance_m"),
        "lateral_m": meta.get("perception_lateral_m"),
    }
    return {
        "status": status,
        "reason": reason,
        "object_class": target["class_name"],
        "object_distance_m": target["distance_m"],
        "object_lateral_m": target["lateral_m"],
        "object_in_corridor": bool(in_corridor),
        "in_corridor_targets": in_corridor,
        "detections": meta.get("detections"),
        "hazards": meta.get("hazards"),
        "off_lane_distance_m": meta.get("off_lane_distance_m"),
        "note": _front_safety_note(status, target, in_corridor),
    }


class MissionFeedbackLoop:
    """Serialize event reviews and require the low-level safety loop for departure."""

    def __init__(
        self,
        executor: MissionExecutor,
        review: Callable[[MissionReviewRequest], str],
        record: Callable[..., None],
        save_image: Callable[[Any, str], Optional[str]],
        instruction: str,
        *,
        timeout_s: float,
        max_observation_age_s: float,
        read_bev: Optional[Callable[[Any], dict]] = None,
        serialize_inference: bool = False,
        wait_budget_s: float = WAIT_BUDGET_S,
        arbitration_max_waits: int = ARBITRATION_MAX_WAITS,
        arbitration_range_x_m: float = ARBITRATION_RANGE_X_M,
        arbitration_range_y_m: float = ARBITRATION_RANGE_Y_M,
        reask_heartbeat_s: float = REASK_HEARTBEAT_S,
    ) -> None:
        if not math.isfinite(wait_budget_s) or wait_budget_s <= 0.0:
            raise ValueError("复查等待预算必须是正有限数")
        if int(arbitration_max_waits) < 1:
            raise ValueError("仲裁前的最大等待次数必须是正整数")
        for name, value in (
            ("近场纵向范围", arbitration_range_x_m),
            ("近场横向范围", arbitration_range_y_m),
            ("重问心跳", reask_heartbeat_s),
        ):
            if not math.isfinite(float(value)) or float(value) <= 0.0:
                raise ValueError(f"{name}必须是正有限数")
        self.executor = executor
        self.review = review
        self.record = record
        self.save_image = save_image
        self.instruction = instruction
        self.timeout_s = timeout_s
        self.max_observation_age_s = max_observation_age_s
        self.read_bev = read_bev
        self.serialize_inference = serialize_inference
        self.wait_budget_s = float(wait_budget_s)
        self.arbitration_max_waits = int(arbitration_max_waits)
        self.arbitration_range_x_m = float(arbitration_range_x_m)
        self.arbitration_range_y_m = float(arbitration_range_y_m)
        self.reask_heartbeat_s = float(reask_heartbeat_s)
        self._event_started_at: Optional[float] = None
        self._incoming: SimpleQueue[dict] = SimpleQueue()
        self._events: list[dict] = []
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="mission-review")
        self._future: Optional[Future] = None
        self._request: Optional[MissionReviewRequest] = None
        self._deadline = 0.0
        self._drain_deadline: Optional[float] = None
        self._retry_at = 0.0
        self._attempts = 0
        self._count = 0
        self._approved_at: Optional[float] = None
        self._last_valid_inference = -math.inf
        self._last_protection: Optional[str] = None
        self._front_safety = {"status": "unknown", "reason": "no_valid_inference"}
        self._collision = False
        self._closed = False
        self._has_work = False
        self._terminal_acknowledged = False
        self._failure: Optional[str] = None
        self._pending_at_end = False
        self._hold_interference = 0
        self._waits = 0
        self._last_ask_signature: Optional[str] = None
        self._last_ask_at: Optional[float] = None
        self._last_arbitration_at: Optional[float] = None
        self._arbitrations = 0
        self._arbitration_downgrades = 0
        self._safety_blocks = 0

    def holding(self) -> bool:
        return not self._closed and (self._has_work or not self._incoming.empty())

    def allow_inference_submission(self) -> bool:
        # The vehicle is already braked. Give GPU access to one inference stage at a time.
        return (
            self._closed or not self.serialize_inference
            or (self._future is None and self._drain_deadline is None)
        )

    def note_event(self, event: str, **fields: Any) -> None:
        # Executor events can arrive from the inference worker. Do not call
        # back into the executor or run the model on that thread.
        #: 复查只在阶段任务完成（到站/到终点）与任务终态时跟进。
        #: 安全层介入解除后执行器会继续原计划，暂停/恢复同理，都不需要模型重新确认；
        #: 这样既减少 GPU 争用，也避免模型在有界等待里反复否决。
        if event == "route_leg_finished":
            self._incoming.put({"event": event, **fields})
        elif event == "state_transition":
            reason = str(fields.get("reason", ""))
            if fields.get("to_state") in TERMINAL_STATES and not reason.startswith("feedback_"):
                self._incoming.put({"event": event, **fields})

    def on_inference_health(
        self, timestamp: float, failure: Optional[str], action: Optional[Action] = None,
    ) -> None:
        if self._closed:
            return
        if failure is None:
            self._last_valid_inference = timestamp
            if action is not None:
                self._front_safety = _front_safety_from_action(action)
        else:
            self._last_valid_inference = -math.inf
            self._front_safety = {"status": "unknown", "reason": failure}
            if self._future is not None and failure != self._last_protection:
                # 复查与低层推理共用 GPU：复查期间的迟到只留痕，不再作为复查事件。
                self._hold_interference += 1
                self._record(
                    "review_hold_interference", reason=failure, timestamp=timestamp,
                )
        self._last_protection = failure

    def _front_safety_context(self, now_s: float) -> dict:
        timestamp = self._last_valid_inference
        if not math.isfinite(timestamp):
            return self._front_safety.copy()
        age_s = now_s - timestamp
        if not 0.0 <= age_s <= self.max_observation_age_s:
            return {"status": "unknown", "reason": "expired_front_observation"}
        return {
            **self._front_safety, "observation_timestamp": timestamp, "observation_age_s": age_s,
        }

    def _cheap_signature(self, result: Any) -> str:
        """只用车体状态与安全层结论算签名，不采样 BEV（避免每 2 s 占一次 GPU）。"""
        snapshot = self.executor.snapshot()
        safety = self._front_safety_context(result.timestamp)
        return "|".join((
            str(snapshot.route_state),
            str(len(self.executor.route_history)),
            str(snapshot.state),
            str(safety.get("status")),
            str(safety.get("reason")),
            str(len(self._events)),
        ))

    def _heartbeat_due(self, now_s: float) -> bool:
        return (
            self._last_ask_at is None
            or now_s - self._last_ask_at >= self.reask_heartbeat_s
        )

    def _try_arbitrate(
        self, result: Any, *, waited_s: Optional[float], trigger: str,
    ) -> None:
        """等待到期后由安全层裁决：低层 clear 且近场无目标才放行。"""
        self._last_arbitration_at = result.timestamp
        safety = self._front_safety_context(result.timestamp)
        fresh = (
            math.isfinite(self._last_valid_inference)
            and 0.0 <= result.timestamp - self._last_valid_inference <= self.max_observation_age_s
        )
        bev = self.read_bev(result) if self.read_bev is not None else None
        near: list[dict] = []
        downgraded = False
        bev_status = None
        if isinstance(bev, dict):
            bev_status = bev.get("status")
            if bev_status == "complete":
                near = [
                    item for item in (bev.get("objects") or [])
                    if abs(float(item["bev_x_m"])) <= self.arbitration_range_x_m
                    and abs(float(item["bev_y_m"])) <= self.arbitration_range_y_m
                ]
            else:
                downgraded = True
        else:
            downgraded = True
        payload = {
            "trigger": trigger,
            "waited_s": None if waited_s is None else round(float(waited_s), 2),
            "waits": self._waits,
            "front_safety_status": safety.get("status"),
            "front_safety_reason": safety.get("reason"),
            "front_safety_note": safety.get("note"),
            "safety_observation_timestamp": (
                self._last_valid_inference if math.isfinite(self._last_valid_inference) else None
            ),
            "bev_status": bev_status,
            "near_field_objects": near[:4],
            "bev_downgraded": downgraded,
            "route_legs_completed": len(self.executor.route_history),
        }
        if safety.get("status") == "clear" and fresh and not near:
            self._arbitrations += 1
            if downgraded:
                self._arbitration_downgrades += 1
            self._record(
                "review_released", timestamp=result.timestamp,
                release_reason="safety_arbitration", **payload,
            )
            self._clear()
            return
        self._safety_blocks += 1
        self._record("review_safety_blocked", timestamp=result.timestamp, **payload)
        self._retry_at = result.timestamp + WAIT_INTERVAL_S

    def _record(self, event: str, **data: Any) -> None:
        self.record(
            event,
            mission_id=self.executor.mission_id,
            review_id=self._request.review_id if self._request is not None else None,
            **data,
        )

    def _call(self, request: MissionReviewRequest) -> tuple[str, float]:
        text = self.review(request)
        return text, time.monotonic()

    def _start(self, result: Any) -> None:
        state = self.executor.state
        front_safety = self._front_safety_context(result.timestamp)
        if state in TERMINAL_STATES or state == MissionState.PAUSED:
            allowed = ("acknowledge",) if state in TERMINAL_STATES else ("acknowledge", "abort")
        elif state == MissionState.BLOCKED or front_safety["status"] == "blocked":
            allowed = ("wait", "abort")
        else:
            allowed = ("continue", "wait", "abort")
        plan = self.executor.plan
        snapshot = self.executor.snapshot()
        self._count += 1
        self._attempts += 1
        review_id = f"{self.executor.mission_id}-review-{self._count:03d}"
        route_done = len(self.executor.route_history)
        remaining_skills = plan.payload.canonical()["skills"][route_done:] if plan else []
        context = {
            "events": list(self._events),
            "state": snapshot.as_dict(),
            "route_legs_completed": route_done,
            "remaining_skills": remaining_skills,
            "observed_speed_mps": result.speed_mps,
            "front_safety": front_safety,
            "bev": self.read_bev(result) if self.read_bev is not None else None,
        }
        self._request = MissionReviewRequest(
            self.instruction, review_id, result.frame.copy(), result.timestamp, allowed, context
        )
        image_file = self.save_image(self._request.frame, f"{review_id}_front")
        self._record(
            "review_submitted", prompt_version=REVIEW_PROMPT_VERSION,
            observation_timestamp=result.timestamp, image_file=image_file,
            allowed_decisions=list(allowed), context=context,
        )
        self._deadline = time.monotonic() + self.timeout_s
        self._last_ask_at = result.timestamp
        self._last_ask_signature = self._cheap_signature(result)
        self._future = self._pool.submit(self._call, self._request)

    def _clear(self) -> None:
        self._events.clear()
        self._attempts = 0
        self._approved_at = None
        self._drain_deadline = None
        self._has_work = False
        self._event_started_at = None
        self._waits = 0
        self._last_ask_signature = None
        self._last_ask_at = None
        self._last_arbitration_at = None

    def _fail(self, code: str, now_s: float, **details: Any) -> None:
        self._failure = code
        self._record("review_failed", error=code, timestamp=now_s, **details)
        self.executor.fail(f"feedback_{code}", now_s=now_s)
        self.close()

    def on_applied(self, result: Any, action: Action, inference_pending: bool = False) -> None:
        if self._closed:
            return
        if result.collision and not self._collision:
            self._collision = True
            self._incoming.put({"event": "collision", "timestamp": result.timestamp})
            self.executor.fail("collision", now_s=result.timestamp)
        new_event = False
        while True:
            try:
                self._events.append(self._incoming.get_nowait())
            except Empty:
                break
            new_event = True
        if new_event:
            self._has_work = True
            self._approved_at = None
            self._attempts = 0
            self._retry_at = 0.0
            self._event_started_at = result.timestamp
            self._waits = 0
            self._last_ask_signature = None
            self._last_ask_at = None
            self._last_arbitration_at = None
        if not self._has_work:
            return
        now = time.monotonic()
        if self._future is not None:
            if not self._future.done():
                if now >= self._deadline:
                    self._fail("timeout", result.timestamp)
                return
            future, self._future = self._future, None
            request = self._request
            assert request is not None
            try:
                text, ended_at = future.result()
                self._record("review_raw", raw_text=text)
                if ended_at > self._deadline:
                    self._fail("timeout", result.timestamp)
                    return
                if request.context["events"] != self._events:
                    self._record("review_superseded", timestamp=result.timestamp)
                    return
                choice = parse_review_decision(text, request.allowed_decisions)
            except PlannerWorkerError as exc:
                self._fail("worker_exit", result.timestamp, exit_code=exc.exit_code, detail=str(exc))
                return
            except Exception as exc:  # noqa: BLE001 - invalid or failed model output keeps STOP
                self._fail("invalid_result", result.timestamp, detail=f"{type(exc).__name__}: {exc}")
                return
            self._record("review_decision", decision=choice, timestamp=result.timestamp)
            if choice == "abort":
                self.executor.command("abort", source="mission_model_review", now_s=result.timestamp)
            elif choice == "acknowledge":
                self._terminal_acknowledged = self.executor.is_terminal
                self._clear()
            elif choice == "wait":
                self._waits += 1
                self._retry_at = result.timestamp + WAIT_INTERVAL_S
            else:
                self._approved_at = result.timestamp
                self._deadline = now + self.timeout_s
            return
        if self._approved_at is not None:
            age = result.timestamp - self._last_valid_inference
            if (self.executor.state == MissionState.EXECUTING
                    and self._last_valid_inference >= self._approved_at
                    and 0.0 <= age <= self.max_observation_age_s):
                self._record("review_released", timestamp=result.timestamp,
                             release_reason="continue",
                             safety_observation_timestamp=self._last_valid_inference)
                self._clear()
            elif now >= self._deadline:
                self._fail("safety_feedback_timeout", result.timestamp)
            return
        if (action.brake < 1.0 or action.throttle > 0.0
                or result.speed_mps > self.executor.standstill_mps
                or result.timestamp < self._retry_at
                or self.executor.state == MissionState.STOPPING):
            return
        waited_s = (
            None if self._event_started_at is None
            else result.timestamp - self._event_started_at
        )
        same_context = self._cheap_signature(result) == self._last_ask_signature
        over_budget = waited_s is not None and waited_s > self.wait_budget_s
        if self._attempts >= MAX_REVIEW_ATTEMPTS:
            # 安全网：正常路径会先走仲裁，这里只拦异常循环。
            self._fail("attempt_budget", result.timestamp, attempts=self._attempts)
        elif over_budget or (self._waits >= self.arbitration_max_waits and same_context):
            if (same_context and self._last_arbitration_at is not None
                    and result.timestamp - self._last_arbitration_at < self.reask_heartbeat_s):
                return
            self._try_arbitrate(
                result, waited_s=waited_s,
                trigger="wait_budget" if over_budget else "max_waits",
            )
        elif same_context and not self._heartbeat_due(result.timestamp):
            # 上下文没变：先不问，省一次六路采样与一次生成。
            return
        elif self.serialize_inference and inference_pending:
            if self._drain_deadline is None:
                self._drain_deadline = now + self.timeout_s
            elif now >= self._drain_deadline:
                self._fail("safety_drain_timeout", result.timestamp)
        else:
            self._drain_deadline = None
            try:
                self._start(result)
            except Exception as exc:  # noqa: BLE001 - missing evidence cannot release a hold
                self._fail("input_error", result.timestamp, detail=f"{type(exc).__name__}: {exc}")

    def close(self) -> None:
        if self._closed:
            return
        self._pending_at_end = self.holding()
        self._closed = True
        if self._future is not None:
            self._record("review_incomplete", worker_running=not self._future.done())
        self._pool.shutdown(wait=False, cancel_futures=True)

    def summary(self) -> dict:
        return {
            "prompt_version": REVIEW_PROMPT_VERSION,
            "requests": self._count,
            "terminal_acknowledged": self._terminal_acknowledged,
            "failure": self._failure,
            "pending_at_end": self._pending_at_end,
            "hold_interference": self._hold_interference,
            "serialized_inference": self.serialize_inference,
            "wait_budget_s": self.wait_budget_s,
            "arbitrations": self._arbitrations,
            "arbitration_downgrades": self._arbitration_downgrades,
            "safety_blocks": self._safety_blocks,
            "waits": self._waits,
        }
