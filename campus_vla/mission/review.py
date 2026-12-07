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
from .schema import TERMINAL_STATES, MissionState


REVIEW_PROMPT_VERSION = "mission-review-v1"
REVIEW_STATES = TERMINAL_STATES | {MissionState.BLOCKED, MissionState.PAUSED}
WAIT_INTERVAL_S = 2.0
MAX_REVIEW_ATTEMPTS = 4


@dataclass(frozen=True)
class MissionReviewRequest:
    instruction: str
    review_id: str
    frame: Any
    observation_timestamp: float
    allowed_decisions: tuple[str, ...]
    context: dict[str, Any]


def parse_review_decision(text: str, allowed: tuple[str, ...]) -> str:
    """One JSON object and one authorized task-level decision."""
    def reject_duplicate_keys(pairs):
        values = dict(pairs)
        if len(values) != len(pairs):
            raise ValueError("duplicate review field")
        return values

    payload = json.loads(text, object_pairs_hook=reject_duplicate_keys)
    if not isinstance(payload, dict) or set(payload) != {"decision"}:
        raise ValueError("review must contain exactly one decision field")
    decision = payload["decision"]
    if not isinstance(decision, str) or decision not in allowed:
        raise ValueError("decision is outside the allowed set")
    return decision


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
    sample["detected_count"] = len(objects)
    sample["objects"] = [
        {key: item[key] for key in keys}
        for item in sorted(objects, key=lambda item: math.hypot(item["bev_x_m"], item["bev_y_m"]))[:12]
    ]
    sample["coordinate_frame"] = EGO_COORDINATE_FRAME
    return sample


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
    ) -> None:
        self.executor = executor
        self.review = review
        self.record = record
        self.save_image = save_image
        self.instruction = instruction
        self.timeout_s = timeout_s
        self.max_observation_age_s = max_observation_age_s
        self.read_bev = read_bev
        self._incoming: SimpleQueue[dict] = SimpleQueue()
        self._events: list[dict] = []
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="mission-review")
        self._future: Optional[Future] = None
        self._request: Optional[MissionReviewRequest] = None
        self._deadline = 0.0
        self._retry_at = 0.0
        self._attempts = 0
        self._count = 0
        self._approved_at: Optional[float] = None
        self._last_valid_inference = -math.inf
        self._last_protection: Optional[str] = None
        self._collision = False
        self._closed = False
        self._has_work = False
        self._terminal_acknowledged = False
        self._failure: Optional[str] = None
        self._pending_at_end = False

    def holding(self) -> bool:
        return not self._closed and (self._has_work or not self._incoming.empty())

    def note_event(self, event: str, **fields: Any) -> None:
        # Executor events can arrive from the inference worker. Do not call
        # back into the executor or run the model on that thread.
        reason = fields.get("reason", "")
        if event == "route_leg_finished" or (
            event == "state_transition" and not reason.startswith("feedback_")
            and (fields.get("to_state") in REVIEW_STATES or reason == "resume")
        ):
            self._incoming.put({"event": event, **fields})

    def on_inference_health(self, timestamp: float, failure: Optional[str]) -> None:
        if self._closed:
            return
        if failure is None:
            self._last_valid_inference = timestamp
        else:
            self._last_valid_inference = -math.inf
            if failure != self._last_protection:
                self._incoming.put({
                    "event": "safety_intervention", "timestamp": timestamp, "reason": failure,
                })
        self._last_protection = failure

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
        if state in TERMINAL_STATES or state == MissionState.PAUSED:
            allowed = ("acknowledge",) if state in TERMINAL_STATES else ("acknowledge", "abort")
        elif state == MissionState.BLOCKED:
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
        self._future = self._pool.submit(self._call, self._request)

    def _clear(self) -> None:
        self._events.clear()
        self._attempts = 0
        self._approved_at = None
        self._has_work = False

    def _fail(self, code: str, now_s: float, **details: Any) -> None:
        self._failure = code
        self._record("review_failed", error=code, timestamp=now_s, **details)
        self.executor.fail(f"feedback_{code}", now_s=now_s)
        self.close()

    def on_applied(self, result: Any, action: Action) -> None:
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
        if self._attempts >= MAX_REVIEW_ATTEMPTS:
            self._fail("wait_budget", result.timestamp)
        else:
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
        }
