"""MissionAdapter：保守合成、meta 保留与 reset 语义。"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission.adapter import MissionAdapter
from campus_vla.mission.composer import compose_actions
from campus_vla.mission.executor import MissionExecutor
from campus_vla.mission.schema import (
    MissionPlanParser,
    MissionRequest,
    MissionState,
    MissionValidator,
    PlannerOutput,
)
from campus_vla.vla.base import Action, Observation, VLAAdapter


class StubObstacle:
    name = "stub"

    def __init__(self, action: Action) -> None:
        self.action = action
        self.reset_calls = 0

    @property
    def latency_hint_s(self) -> float:
        return 0.01

    def reset(self, instruction: str) -> None:
        self.reset_calls += 1

    def act(self, obs: Observation) -> Action:
        return self.action

    def describe(self) -> dict:
        return {"name": self.name}


def _plan(distance: float = 100.0):
    text = json.dumps({
        "version": 1,
        "skills": [{"name": "go_forward", "distance_m": distance}],
    })
    parsed = MissionPlanParser().parse(text)
    request = MissionRequest(
        mission_id="m1",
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
        mission_id="m1",
        plan_id="m1-p1",
    )


def _executor() -> MissionExecutor:
    executor = MissionExecutor("m1")
    executor.submit(_plan(), start_progress_m=0.0, now_s=0.0)
    return executor


def _obs(progress: float, speed: float = 3.0) -> Observation:
    import numpy as np

    return Observation(
        timestamp=1.0,
        frame=np.zeros((8, 8, 3), dtype=np.uint8),
        speed_mps=speed,
        instruction="test",
        extra={"route_progress_m": progress, "observation_id": "obs-x"},
    )


def test_adapter_satisfies_vla_protocol() -> None:
    adapter = MissionAdapter(_executor(), StubObstacle(Action(intent="CRUISE")))
    assert isinstance(adapter, VLAAdapter)


def test_obstacle_stop_wins() -> None:
    adapter = MissionAdapter(
        _executor(),
        StubObstacle(Action(brake=1.0, intent="STOP", meta={"perception_distance_m": 2.0})),
    )
    action = adapter.act(_obs(0.0))
    assert action.intent == "STOP"
    assert action.brake == 1.0
    assert action.meta["obstacle_action_intent"] == "STOP"
    assert action.meta["perception_distance_m"] == 2.0


def test_brake_is_max_and_throttle_zero_when_braking() -> None:
    executor = _executor()
    adapter = MissionAdapter(executor, StubObstacle(Action(intent="CRUISE")))
    adapter.act(_obs(0.0))
    adapter.act(_obs(40.0, speed=4.0))
    adapter.obstacle = StubObstacle(Action(brake=0.4, intent="BRAKE"))
    action = adapter.act(_obs(40.0, speed=4.0))
    assert action.brake >= 0.4
    assert action.throttle == 0.0
    assert action.intent == "BRAKE"


def test_cruise_throttle_takes_minimum() -> None:
    adapter = MissionAdapter(
        _executor(),
        StubObstacle(Action(throttle=0.2, intent="CRUISE")),
    )
    action = adapter.act(_obs(0.0, speed=0.0))
    assert action.intent == "CRUISE"
    assert action.throttle <= 0.2


def test_nonzero_steer_degrades_to_stop() -> None:
    adapter = MissionAdapter(
        _executor(),
        StubObstacle(Action(throttle=0.3, steer=0.2, intent="CRUISE")),
    )
    action = adapter.act(_obs(0.0, speed=0.0))
    assert action.intent == "STOP"
    assert action.brake == 1.0
    assert action.meta["unsupported_steer"] is True


def test_reset_does_not_drop_mission() -> None:
    executor = _executor()
    obstacle = StubObstacle(Action(intent="CRUISE"))
    adapter = MissionAdapter(executor, obstacle)
    adapter.reset("test")
    assert obstacle.reset_calls == 1
    assert executor.state.value == "READY"
    assert executor.snapshot().target_progress_m == 100.0


def test_missing_progress_raises_contract_error() -> None:
    import numpy as np

    adapter = MissionAdapter(_executor(), StubObstacle(Action(intent="CRUISE")))
    obs = Observation(
        timestamp=1.0,
        frame=np.zeros((8, 8, 3), dtype=np.uint8),
        speed_mps=0.0,
        instruction="test",
        extra={"observation_id": "obs-x"},
    )
    try:
        adapter.act(obs)
    except ValueError as exc:
        assert "route_progress_m" in str(exc)
    else:
        raise AssertionError("缺少 route_progress_m 时必须显式失败")


def test_route_steering_survives_obstacle_stop_without_second_authority() -> None:
    action, diagnostics = compose_actions(
        Action(throttle=0.2, steer=0.4, intent="CRUISE"),
        Action(brake=1.0, intent="STOP"),
        MissionState.EXECUTING,
        allow_mission_steer=True,
    )
    assert action.intent == "STOP"
    assert action.brake == 1.0
    assert action.steer == 0.4
    assert diagnostics["unsupported_steer"] is False
    assert diagnostics["steer_authority"] == "route_follower"

    action, diagnostics = compose_actions(
        Action(throttle=0.2, steer=0.4, intent="CRUISE"),
        Action(steer=-0.2, intent="CRUISE"),
        MissionState.EXECUTING,
        allow_mission_steer=True,
    )
    assert action.intent == "STOP"
    assert action.steer == 0.0
    assert diagnostics["unsupported_steer"] is True
