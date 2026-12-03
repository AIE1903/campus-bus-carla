"""适配器调用的统一校验与可序列化结果。"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Dict, Optional

from ..vla.base import Action, Observation


@dataclass(frozen=True)
class InferenceResult:
    action: Action
    raw_action: Dict[str, Any]
    error: Optional[str]
    started_at_wall: float
    ended_at_wall: float
    ended_monotonic: float
    duration_ms: float


def action_to_dict(action: Action, include_meta: bool = True) -> Dict[str, Any]:
    payload = {
        "throttle": action.throttle,
        "brake": action.brake,
        "steer": action.steer,
        "intent": action.intent,
    }
    if include_meta:
        payload["meta"] = action.meta
    return payload


def infer_action(adapter: Any, obs: Observation) -> InferenceResult:
    """执行一次适配器调用；异常和非法动作统一转为安全 STOP。"""
    started_wall = time.time()
    started = time.perf_counter()
    raw_action: Dict[str, Any] = {}
    error: Optional[str] = None
    action = Action(brake=1.0, intent="STOP")
    try:
        raw = adapter.act(obs)
        if isinstance(raw, Action):
            raw_action = action_to_dict(raw, include_meta=False)
        else:
            raw_action = {"returned_type": type(raw).__name__, "repr": repr(raw)}
        if not isinstance(raw, Action):
            raise TypeError(f"adapter.act 必须返回 Action，得到 {type(raw).__name__}")
        values = (raw.throttle, raw.brake, raw.steer)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError("动作包含 NaN 或无穷值")
        action = raw.clamped()
    except Exception as exc:  # noqa: BLE001 - 模型异常必须转成安全动作
        error = f"{type(exc).__name__}: {exc}"
        action = Action(brake=1.0, intent="STOP", meta={"runtime_error": error})
    ended_monotonic = time.monotonic()
    ended_wall = time.time()
    return InferenceResult(
        action=action,
        raw_action=raw_action,
        error=error,
        started_at_wall=started_wall,
        ended_at_wall=ended_wall,
        ended_monotonic=ended_monotonic,
        duration_ms=(time.perf_counter() - started) * 1000.0,
    )
