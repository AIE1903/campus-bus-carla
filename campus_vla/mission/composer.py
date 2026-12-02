"""任务动作与底层障碍动作的保守合成。

规则（第一版）：

1. 任务状态不允许继续，或任一输入是 STOP → 输出 STOP。
2. 否则 ``brake = max(mission.brake, obstacle.brake)``；有制动就不给油门。
3. 无制动时 ``throttle = min(mission.throttle, obstacle.throttle)``。
4. 首版两个控制器都应 steer=0；出现非零转向不静默丢弃，而是 STOP 并记录
   ``unsupported_steer``，等未来任务控制器明确支持转向后再放开。
"""

from __future__ import annotations

from typing import Any, Dict, Tuple

from ..vla.base import Action
from .schema import MissionState

#: 这些状态下任务层没有“可以前进”的授权，必须保持停车。
_NO_FORWARD_STATES = frozenset({
    MissionState.WAITING_FOR_PLAN,
    MissionState.REJECTED,
    MissionState.ABORTED,
    MissionState.FAILED,
})


def _is_stop(action: Action) -> bool:
    return action.intent == "STOP" or action.brake >= 1.0


def compose_actions(
    mission_action: Action,
    obstacle_action: Action,
    state: MissionState,
) -> Tuple[Action, Dict[str, Any]]:
    """返回 (合成动作, 诊断字段)。诊断字段会并入 ``Action.meta``。"""
    reasons = []

    if state in _NO_FORWARD_STATES:
        reasons.append(f"mission_state={state.value}")
    if mission_action.intent == "STOP":
        reasons.append("mission_stop")
    if obstacle_action.intent == "STOP":
        reasons.append("obstacle_stop")

    if reasons:
        composed = Action(throttle=0.0, brake=1.0, steer=0.0, intent="STOP")
    else:
        brake = max(float(mission_action.brake), float(obstacle_action.brake))
        if brake > 0.0:
            throttle = 0.0
            reasons.append("brake")
        else:
            throttle = min(float(mission_action.throttle), float(obstacle_action.throttle))
            reasons.append("cruise")
        intent = "BRAKE" if brake > 0.0 else "CRUISE"
        composed = Action(
            throttle=throttle,
            brake=brake,
            steer=0.0,
            intent=intent,
        )

    unsupported_steer = bool(
        abs(float(mission_action.steer)) > 0.0 or abs(float(obstacle_action.steer)) > 0.0
    )
    if unsupported_steer:
        reasons.append("unsupported_steer")
        composed = Action(throttle=0.0, brake=1.0, steer=0.0, intent="STOP")

    diagnostics = {
        "mission_action_intent": mission_action.intent,
        "obstacle_action_intent": obstacle_action.intent,
        "composition": ";".join(reasons),
        "composed_throttle": round(float(composed.throttle), 4),
        "composed_brake": round(float(composed.brake), 4),
        "unsupported_steer": unsupported_steer,
    }
    return composed, diagnostics
