"""公共反馈增量：route_progress_m 与 initial_action。"""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.agent.loop import AgentLoop  # noqa: E402
from campus_vla.vla.base import Action  # noqa: E402


class FakeEnv:
    camera_height_m = 3.56
    camera_pitch_deg = -19.0

    def __init__(self) -> None:
        self.world_time = 0.0
        self.progress_m = 0.0
        self.applied = []

    def tick(self, action: Action):
        self.applied.append(action)
        self.world_time += 0.05
        self.progress_m += max(0.0, action.throttle) * 0.1
        return SimpleNamespace(
            timestamp=self.world_time,
            frame=np.zeros((8, 8, 3), dtype=np.uint8),
            speed_mps=0.0,
            truth_distance_m=None,
            truth_target=None,
            truth_in_corridor=False,
            collision=False,
            progress_m=self.progress_m,
        )


class ListRecorder:
    def __init__(self) -> None:
        self.frames = []
        self.inputs = []
        self.inferences = []
        self.events = []

    def write(self, result, action, decision=None) -> None:
        self.frames.append((result, action, decision or {}))

    def record_inference_input(self, inference_id, observation_id, observation, **fields) -> None:
        self.inputs.append(observation)

    def write_inference(self, record) -> None:
        self.inferences.append(record)

    def record_event(self, event_type, **fields) -> None:
        self.events.append((event_type, fields))


class ImmediateAdapter:
    name = "immediate"

    def reset(self, instruction: str) -> None:
        pass

    def act(self, obs) -> Action:
        return Action(throttle=0.4, intent="CRUISE")


def test_route_progress_is_added_to_observation_extra() -> None:
    env = FakeEnv()
    recorder = ListRecorder()
    AgentLoop(env, ImmediateAdapter(), recorder=recorder).run(0.2)
    assert recorder.inputs
    assert all("route_progress_m" in obs.extra for obs in recorder.inputs)
    assert all(isinstance(obs.extra["route_progress_m"], float) for obs in recorder.inputs)


def test_initial_action_is_applied_before_first_inference() -> None:
    env = FakeEnv()
    AgentLoop(
        env,
        ImmediateAdapter(),
        initial_action=Action(brake=1.0, intent="STOP"),
    ).run(0.11)
    assert env.applied
    assert env.applied[0].brake == 1.0
    assert env.applied[0].intent == "STOP"


def test_default_initial_action_keeps_legacy_behavior() -> None:
    env = FakeEnv()
    AgentLoop(env, ImmediateAdapter()).run(0.06)
    assert env.applied
    assert env.applied[0].throttle == 0.0
    assert env.applied[0].brake == 0.0
