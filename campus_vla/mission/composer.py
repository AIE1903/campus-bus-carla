"""任务动作与底层障碍动作的保守合成。

规则（第一版）：

1. 任务状态不允许继续，或任一输入是 STOP → 输出 STOP。
2. 否则 ``brake = max(mission.brake, obstacle.brake)``；有制动就不给油门。
3. 无制动时 ``throttle = min(mission.throttle, obstacle.throttle)``。
4. 非路线任务仍要求 steer=0；路线任务只允许跟随器一个转向权威，制动时保留
   其方向。障碍侧再出现非零转向时记 ``unsupported_steer`` 并停车。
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
    *,
    allow_mission_steer: bool = False,
) -> Tuple[Action, Dict[str, Any]]:
    """返回 (合成动作, 诊断字段)。诊断字段会并入 ``Action.meta``。"""
    reasons = []
    mission_steer = float(mission_action.steer) if allow_mission_steer else 0.0

    if state in _NO_FORWARD_STATES:
        reasons.append(f"mission_state={state.value}")
    if mission_action.intent == "STOP":
        reasons.append("mission_stop")
    if obstacle_action.intent == "STOP":
        reasons.append("obstacle_stop")

    if reasons:
        composed = Action(throttle=0.0, brake=1.0, steer=mission_steer, intent="STOP")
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
            steer=mission_steer,
            intent=intent,
        )

    unsupported_steer = bool(
        abs(float(obstacle_action.steer)) > 0.0
        or (not allow_mission_steer and abs(float(mission_action.steer)) > 0.0)
    )
    if unsupported_steer:
        reasons.append("unsupported_steer")
        composed = Action(throttle=0.0, brake=1.0, steer=0.0, intent="STOP")

    diagnostics = {
        "mission_action_intent": mission_action.intent,
        "obstacle_action_intent": obstacle_action.intent,
        "obstacle_action_brake": float(obstacle_action.brake),
        "composition": ";".join(reasons),
        "composed_throttle": round(float(composed.throttle), 4),
        "composed_brake": round(float(composed.brake), 4),
        "unsupported_steer": unsupported_steer,
        "steer_authority": "route_follower" if allow_mission_steer else "none",
    }
    return composed, diagnostics
