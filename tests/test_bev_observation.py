"""BEV 只读观测桥与 Agent 输入记录接线。"""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.agent.loop import AgentLoop
from campus_vla.bev.observation import ReadonlyBevBridge


class FakeRecorder:
    def __init__(self):
        self.bev = []
        self.events = []

    def write_bev(self, result, batch, **kwargs):
        self.bev.append((result, batch, kwargs))

    def record_event(self, event, **fields):
        self.events.append((event, fields))


class FakeRuntime:
    def __init__(self, result):
        self.result = result

    def process(self, batch):
        return self.result

    def describe(self):
        return {"class": "fake"}


def _result():
    sync = SimpleNamespace(as_dict=lambda: {"status": "complete"})
    obj = SimpleNamespace(as_dict=lambda: {"frame_local_object_id": "object:1"})
    return SimpleNamespace(
        complete=True,
        status="complete",
        sensor_frame=40,
        sim_timestamp=4.0,
        objects=(obj,),
        errors={},
        sync=sync,
    )


def test_readonly_bev_reaches_agent_observation_and_recorder_without_control_input():
    env = SimpleNamespace(multi_camera_frame=lambda frame_delay: {"delay": frame_delay})
    recorder = FakeRecorder()
    bridge = ReadonlyBevBridge(env, FakeRuntime(_result()), recorder, frame_delay=3)
    bridge.update()
    assert recorder.bev[0][0].sensor_frame == 40
    assert bridge.summary()["complete_samples"] == 1

    loop = AgentLoop(
        SimpleNamespace(camera_height_m=3.0, camera_pitch_deg=-10.0),
        object(),
        observation_context=bridge.context,
    )
    current = SimpleNamespace(
        timestamp=4.15,
        frame=np.zeros((2, 2, 3), dtype=np.uint8),
        speed_mps=0.0,
        truth_distance_m=None,
        truth_in_corridor=False,
        progress_m=0.0,
        ego_state=None,
    )
    observation = loop._observation(current, "obs-1")
    bev = observation.extra["bev"]
    assert bev["read_only"] is True
    assert bev["control_role"] == "observation_only"
    assert bev["sensor_frame"] == 40
    assert bev["observation_age_s"] == pytest.approx(0.15)
    assert observation.extra["truth_distance_m"] is None


def test_readonly_context_failure_is_recorded_and_does_not_break_observation():
    events = []
    loop = AgentLoop(
        SimpleNamespace(camera_height_m=3.0, camera_pitch_deg=-10.0),
        object(),
        recorder=SimpleNamespace(record_event=lambda event, **fields: events.append(event)),
        observation_context=lambda result: (_ for _ in ()).throw(RuntimeError("bev failed")),
    )
    current = SimpleNamespace(
        timestamp=1.0,
        frame=np.zeros((2, 2, 3), dtype=np.uint8),
        speed_mps=0.0,
        truth_distance_m=None,
        truth_in_corridor=False,
        progress_m=0.0,
        ego_state=None,
    )
    observation = loop._observation(current, "obs-1")
    assert "bev failed" in observation.extra["observation_context_error"]
    assert events == ["observation_context_error"]
