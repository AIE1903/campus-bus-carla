"""任务执行器状态机：目标锁存、阻断恢复、停稳与外部命令。"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission.executor import (  # noqa: E402
    MissionExecutor,
    MissionFeedback,
    MissionStateError,
)
from campus_vla.mission.schema import (  # noqa: E402
    MissionPlanParser,
    MissionRequest,
    MissionState,
    MissionValidator,
    PlannerOutput,
)
from campus_vla.vla.base import Action  # noqa: E402


def _plan(distance: float = 100.0, mission_id: str = "m1"):
    payload = (
        {"version": 1, "skills": [{"name": "stop"}]}
        if distance is None
        else {
            "version": 1,
            "skills": [{"name": "go_forward", "distance_m": distance}],
        }
    )
    text = json.dumps(payload)
    parsed = MissionPlanParser().parse(text)
    request = MissionRequest(
        mission_id=mission_id,
        instruction="test",
        observation_id="obs-1",
        observation_timestamp=0.0,
        frame=None,
        route_progress_m=0.0,
        speed_mps=0.0,
    )
    return MissionValidator().validate(
        parsed,
        request,
        PlannerOutput(text=text, planner_type="json"),
        mission_id=mission_id,
        plan_id=f"{mission_id}-p1",
        accepted_at_s=0.0,
    )


def _feedback(
    progress: float,
    speed: float,
    *,
    timestamp: float = 0.0,
    obstacle: Action | None = None,
) -> MissionFeedback:
    return MissionFeedback(
        timestamp=timestamp,
        route_progress_m=progress,
        speed_mps=speed,
        observation_id=f"obs-{timestamp}",
        observation_timestamp=timestamp,
        obstacle_action=obstacle or Action(throttle=0.3, intent="CRUISE"),
    )


def _collect(events):
    def callback(event_type: str, **fields) -> None:
        events.append({"event": event_type, **fields})
    return callback


def test_ready_executing_goal_and_standstill() -> None:
    events = []
    executor = MissionExecutor("m1", standstill_hold_s=0.2, on_event=_collect(events))
    executor.submit(_plan(), start_progress_m=0.0, now_s=0.0)
    assert executor.state == MissionState.READY

    action = executor.update(_feedback(0.0, 0.0, timestamp=0.1))
    assert executor.state == MissionState.EXECUTING
    assert action.throttle > 0.0

    executor.update(_feedback(40.0, 5.0, timestamp=0.5))
    assert executor.state == MissionState.EXECUTING

    action = executor.update(_feedback(100.0, 2.0, timestamp=1.0))
    assert executor.state == MissionState.STOPPING
    assert action.intent == "STOP"
    assert executor.snapshot().goal_reached_at == 1.0

    executor.update(_feedback(101.0, 0.0, timestamp=1.1))
    assert executor.state == MissionState.STOPPING
    executor.update(_feedback(101.0, 0.0, timestamp=1.4))
    snapshot = executor.snapshot()
    assert executor.state == MissionState.SUCCEEDED
    assert snapshot.overshoot_m == pytest.approx(1.0)
    assert snapshot.stop_reason == "goal_reached"
    assert any(event["event"] == "standstill_detected" for event in events)


def test_blocked_keeps_original_target_and_recovers() -> None:
    executor = MissionExecutor("m1")
    executor.submit(_plan(), start_progress_m=0.0, now_s=0.0)
    executor.update(_feedback(0.0, 0.0, timestamp=0.1))
    executor.update(_feedback(30.0, 4.0, timestamp=1.0))

    action = executor.update(
        _feedback(30.0, 0.0, timestamp=1.1,
                  obstacle=Action(brake=1.0, intent="STOP"))
    )
    assert executor.state == MissionState.BLOCKED
    assert action.intent == "STOP"
    assert executor.snapshot().target_progress_m == 100.0
    assert executor.snapshot().remaining_m == 70.0

    # 单帧丢失不再解除 BLOCKED：默认要求障碍持续 0.5 s 不挡路。
    executor.update(_feedback(30.0, 0.0, timestamp=1.2))
    assert executor.state == MissionState.BLOCKED
    executor.update(_feedback(30.0, 0.0, timestamp=1.8))
    assert executor.state == MissionState.EXECUTING
    assert executor.snapshot().remaining_m == 70.0


def test_single_clear_frame_does_not_unblock() -> None:
    executor = MissionExecutor("m1")
    executor.submit(_plan(), start_progress_m=0.0, now_s=0.0)
    executor.update(_feedback(0.0, 0.0, timestamp=0.1))
    executor.update(_feedback(30.0, 4.0, timestamp=1.0))
    action = executor.update(
        _feedback(30.0, 0.0, timestamp=1.1,
                  obstacle=Action(brake=1.0, intent="STOP"))
    )
    assert executor.state == MissionState.BLOCKED

    action = executor.update(_feedback(30.0, 0.0, timestamp=1.15))
    assert executor.state == MissionState.BLOCKED
    assert action.intent == "STOP"
    assert executor.snapshot().stop_reason == "obstacle_stop"


def test_obstacle_clear_timer_restarts_when_obstacle_returns() -> None:
    executor = MissionExecutor("m1")
    executor.submit(_plan(), start_progress_m=0.0, now_s=0.0)
    executor.update(_feedback(0.0, 0.0, timestamp=0.1))
    executor.update(_feedback(30.0, 4.0, timestamp=1.0))
    executor.update(
        _feedback(30.0, 0.0, timestamp=1.1,
                  obstacle=Action(brake=1.0, intent="STOP"))
    )
    assert executor.state == MissionState.BLOCKED

    executor.update(_feedback(30.0, 0.0, timestamp=1.2))
    assert executor.state == MissionState.BLOCKED
    executor.update(
        _feedback(30.0, 0.0, timestamp=1.4,
                  obstacle=Action(brake=1.0, intent="STOP"))
    )
    assert executor.state == MissionState.BLOCKED
    executor.update(_feedback(30.0, 0.0, timestamp=1.6))
    assert executor.state == MissionState.BLOCKED
    executor.update(_feedback(30.0, 0.0, timestamp=2.1))
    assert executor.state == MissionState.EXECUTING


def test_pause_and_resume_do_not_reset_target() -> None:
    executor = MissionExecutor("m1")
    executor.submit(_plan(), start_progress_m=0.0, now_s=0.0)
    executor.update(_feedback(0.0, 0.0, timestamp=0.1))
    executor.update(_feedback(30.0, 4.0, timestamp=1.0))

    assert executor.command("resume", source="supervisor_cli", now_s=1.0) is False
    assert executor.command("pause", source="supervisor_cli", now_s=1.05) is True
    assert executor.state == MissionState.PAUSED
    action = executor.update(_feedback(30.0, 0.0, timestamp=1.1))
    assert action.intent == "STOP"
    assert executor.snapshot().target_progress_m == 100.0

    assert executor.command("resume", source="supervisor_cli", now_s=1.2) is True
    assert executor.state == MissionState.EXECUTING
    assert executor.snapshot().remaining_m == 70.0


def test_pause_blocked_resume_stays_blocked_until_clear() -> None:
    executor = MissionExecutor("m1")
    executor.submit(_plan(), start_progress_m=0.0, now_s=0.0)
    executor.update(_feedback(0.0, 0.0, timestamp=0.1))
    executor.update(
        _feedback(30.0, 0.0, timestamp=1.0,
                  obstacle=Action(brake=1.0, intent="STOP"))
    )
    assert executor.state == MissionState.BLOCKED
    assert executor.command("pause", source="supervisor_cli", now_s=1.1) is True
    assert executor.command("resume", source="supervisor_cli", now_s=1.2) is True
    assert executor.state == MissionState.BLOCKED
    executor.update(_feedback(30.0, 0.0, timestamp=1.3))
    assert executor.state == MissionState.BLOCKED
    executor.update(_feedback(30.0, 0.0, timestamp=1.9))
    assert executor.state == MissionState.EXECUTING


def test_abort_is_terminal_and_blocks_new_plan() -> None:
    executor = MissionExecutor("m1")
    executor.submit(_plan(), start_progress_m=0.0, now_s=0.0)
    assert executor.command("abort", source="supervisor_cli", now_s=0.1) is True
    assert executor.state == MissionState.ABORTED
    assert executor.snapshot().stop_reason == "external_abort"
    assert executor.command("abort", source="supervisor_cli", now_s=0.2) is False
    with pytest.raises(MissionStateError):
        executor.submit(_plan(), start_progress_m=0.0, now_s=0.3)


def test_wrong_mission_plan_is_rejected() -> None:
    executor = MissionExecutor("m1")
    with pytest.raises(MissionStateError):
        executor.submit(_plan(mission_id="other"), start_progress_m=0.0, now_s=0.0)


def test_reject_and_fail_are_terminal() -> None:
    rejected = MissionExecutor("m1")
    assert rejected.reject("invalid_json", now_s=0.0) is True
    assert rejected.state == MissionState.REJECTED
    assert rejected.is_terminal
    assert rejected.reject("again", now_s=0.1) is False

    failed = MissionExecutor("m2")
    assert failed.fail("plan_timeout", now_s=0.0) is True
    assert failed.state == MissionState.FAILED
    assert failed.snapshot().failure_reason == "plan_timeout"


def test_stop_skill_succeeds_without_target() -> None:
    executor = MissionExecutor("m1", standstill_hold_s=0.2)
    executor.submit(_plan(distance=None), start_progress_m=0.0, now_s=0.0)
    assert executor.state == MissionState.STOPPING
    assert executor.snapshot().target_progress_m is None
    executor.update(_feedback(0.0, 0.0, timestamp=0.1))
    executor.update(_feedback(0.0, 0.0, timestamp=0.4))
    snapshot = executor.snapshot()
    assert executor.state == MissionState.SUCCEEDED
    assert snapshot.target_progress_m is None
    assert snapshot.overshoot_m is None
    assert snapshot.stop_reason == "task_requested_stop"


def test_progress_rewind_holds_stop_without_regressing_state() -> None:
    events = []
    executor = MissionExecutor("m1", on_event=_collect(events))
    executor.submit(_plan(), start_progress_m=0.0, now_s=0.0)
    executor.update(_feedback(50.0, 4.0, timestamp=2.0))
    action = executor.update(_feedback(40.0, 4.0, timestamp=1.0))
    assert action.intent == "STOP"
    assert executor.state == MissionState.EXECUTING
    assert executor.snapshot().current_progress_m == 50.0
    assert any(event["event"] == "progress_rewound" for event in events)
