"""AgentLoop 的通用 control override：暂停/中止时拦截旧动作。"""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.agent.loop import AgentLoop, ControlOverride  # noqa: E402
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
        self.inputs.append((inference_id, observation_id, observation))

    def write_inference(self, record) -> None:
        self.inferences.append(record)

    def record_event(self, event_type, **fields) -> None:
        self.events.append((event_type, fields))


class SlowCruiseAdapter:
    name = "slow_cruise"

    def __init__(self, delay_s: float = 0.2) -> None:
        self.delay_s = delay_s

    def reset(self, instruction: str) -> None:
        pass

    def act(self, obs) -> Action:
        time.sleep(self.delay_s)
        return Action(throttle=0.5, intent="CRUISE")


def _stop_override(reason: str = "paused") -> ControlOverride:
    return ControlOverride(
        action=Action(throttle=0.0, brake=1.0, intent="STOP"),
        action_source="mission_supervisor",
        reason=reason,
        discard_inference=True,
    )


def test_override_forces_stop_and_discards_inflight_result() -> None:
    env = FakeEnv()
    recorder = ListRecorder()
    active = {"on": False, "waited": False}
    pause_index = {"value": None}

    def on_tick(sim_time: float) -> None:
        if sim_time >= 0.1 and not active["on"]:
            active["on"] = True
            pause_index["value"] = len(env.applied)
            # 让在飞工作线程在暂停期间完成，下一控制帧必须丢弃它。
            time.sleep(0.08)

    def override():
        return _stop_override("mission_paused") if active["on"] else None

    stats = AgentLoop(
        env,
        SlowCruiseAdapter(delay_s=0.03),
        recorder=recorder,
        control_override=override,
        on_tick=on_tick,
    ).run(0.6)

    supervisor_indices = [
        index for index, (_, _, decision) in enumerate(recorder.frames)
        if decision.get("action_source") == "mission_supervisor"
    ]
    assert supervisor_indices
    first = min(supervisor_indices)
    assert all(
        action.throttle == 0.0 and action.brake == 1.0
        for _, action, _ in recorder.frames[first:]
    )
    assert stats["supervisor_frames"] > 0
    assert stats["supervisor_discards"] >= 1
    assert pause_index["value"] is not None
    assert all(
        action.throttle == 0.0 and action.brake == 1.0
        for action in env.applied[pause_index["value"]:]
    )
    assert any(
        record.get("event") == "discarded_supervisor"
        for record in recorder.inferences
    )
    assert any(event == "supervisor_inference_discarded" for event, _ in recorder.events)


def test_completed_pre_pause_result_cannot_authorize_resume() -> None:
    env = FakeEnv()
    recorder = ListRecorder()
    release = threading.Event()
    started = threading.Event()
    state = {"paused": False, "ever_paused": False, "resumed": False}

    class GatedCruiseAdapter:
        name = "gated_cruise"

        def reset(self, instruction: str) -> None:
            pass

        def act(self, obs) -> Action:
            started.set()
            release.wait()
            return Action(throttle=0.5, intent="CRUISE")

    def override():
        return _stop_override("mission_paused") if state["paused"] else None

    def on_tick(sim_time: float) -> None:
        if sim_time >= 0.1 and not state["ever_paused"]:
            state["paused"] = True
            state["ever_paused"] = True
        elif state["paused"]:
            state["paused"] = False
            state["resumed"] = True

    def finish_between_frames() -> bool:
        if state["paused"] and not state["resumed"]:
            assert started.is_set()
            release.set()
            time.sleep(0.05)
        return False

    stats = AgentLoop(
        env,
        GatedCruiseAdapter(),
        recorder=recorder,
        control_override=override,
        on_tick=on_tick,
    ).run(0.25, stop_when=finish_between_frames)

    assert state["resumed"] is True
    assert stats["supervisor_discards"] >= 1
    assert recorder.inferences[0]["event"] == "discarded_supervisor"
    assert all(
        not (
            decision.get("action_source") == "inference"
            and decision.get("inference_id") == "inf-000001"
        )
        for _, _, decision in recorder.frames
    )
    assert len(recorder.inputs) >= 2


def test_override_without_discard_lets_state_feedback_through() -> None:
    """READY/BLOCKED/STOPPING 需要推理结果推进状态，不能被当成暂停丢弃。"""
    env = FakeEnv()
    recorder = ListRecorder()

    def override():
        return ControlOverride(
            action=Action(brake=1.0, intent="STOP"),
            action_source="mission_supervisor",
            reason="mission_ready",
            discard_inference=False,
        )

    stats = AgentLoop(
        env,
        SlowCruiseAdapter(delay_s=0.01),
        recorder=recorder,
        control_override=override,
        on_tick=lambda _: time.sleep(0.02),
    ).run(0.25)
    assert stats["supervisor_frames"] > 0
    assert stats["supervisor_discards"] == 0
    assert stats["vla_calls"] == 0
    assert all(action.brake == 1.0 for action in env.applied)
    assert recorder.inferences
    assert all(
        record["event"] == "completed" and record["action_will_apply"] is False
        for record in recorder.inferences
    )


def test_override_callback_error_fails_safe() -> None:
    env = FakeEnv()

    def override():
        raise RuntimeError("override exploded")

    recorder = ListRecorder()
    stats = AgentLoop(
        env,
        SlowCruiseAdapter(delay_s=0.01),
        recorder=recorder,
        control_override=override,
    ).run(0.2)
    assert env.applied
    assert all(action.brake == 1.0 for action in env.applied)
    assert any(event == "control_override_error" for event, _ in recorder.events)
    assert stats["vla_calls"] == 0


def test_late_result_overlapped_with_override_counts_as_supervisor_discard() -> None:
    """既迟到又被 supervisor 丢弃：记 discarded_supervisor，不计 late_results_discarded。

    这是合并 main 的 watchdog 迟到裁决（85284c9）时定下的口径：两条不变量都成立
    （结果一定不执行），只看计数归给谁。超时仍按实际完成时刻裁决，所以
    `inference_timeouts` 会记一次，而 `late_results_discarded` 不记。
    """
    env = FakeEnv()
    recorder = ListRecorder()
    state = {"paused": False}

    class SlowAdapter:
        name = "slow_for_overlap"

        def reset(self, instruction: str) -> None:
            pass

        def act(self, obs) -> Action:
            # 远大于 max_inference_s，保证这次推理一定迟到。
            time.sleep(0.10)
            return Action(throttle=0.5, intent="CRUISE")

    def override():
        if not state["paused"]:
            return None
        return ControlOverride(
            action=Action(brake=1.0, intent="STOP"),
            action_source="mission_supervisor",
            reason="mission_paused",
            discard_inference=True,
        )

    def on_tick(sim_time: float) -> None:
        # 第一帧提交之后再进入暂停，既让推理在飞，又让结果只能被丢弃。
        if sim_time >= 0.10:
            state["paused"] = True
        time.sleep(0.02)

    stats = AgentLoop(
        env,
        SlowAdapter(),
        recorder=recorder,
        max_inference_s=0.01,
        control_override=override,
        on_tick=on_tick,
    ).run(0.8)

    assert len(recorder.inputs) == 1, "暂停后不应再提交新推理"
    assert stats["inference_completed"] == 1
    assert stats["supervisor_discards"] == 1
    assert stats["inference_timeouts"] == 1
    assert stats["late_results_discarded"] == 0

    events = [event for event, _ in recorder.events]
    assert "inference_timeout" in events
    assert "supervisor_inference_discarded" in events
    assert "late_inference_discarded" not in events
    assert recorder.inferences[0]["event"] == "discarded_supervisor"

    # 未采用的迟到结果不能授权行驶。
    assert all(
        not (
            decision.get("action_source") == "inference"
            and decision.get("inference_id") == "inf-000001"
        )
        for _, _, decision in recorder.frames
    )
    assert env.applied[-1].brake == 1.0
