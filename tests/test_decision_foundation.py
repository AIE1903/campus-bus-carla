"""公共决策底座：watchdog 与动作来源记录故障注入。"""

from __future__ import annotations

import math
import sys
import threading
import time
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.agent.faults import BlockOnceAdapter
from campus_vla.agent.loop import AgentLoop
from campus_vla.vla.base import Action


class FakeEnv:
    camera_height_m = 3.56
    camera_pitch_deg = -19.0

    def __init__(self, tick_wall_s: float = 0.0) -> None:
        self.world_time = 0.0
        self.progress_m = 0.0
        self.tick_wall_s = tick_wall_s
        self.applied = []

    def tick(self, action: Action):
        self.applied.append(action)
        if self.tick_wall_s:
            time.sleep(self.tick_wall_s)
        self.world_time += 0.05
        self.progress_m += action.throttle * 0.1
        return SimpleNamespace(
            timestamp=self.world_time,
            frame=np.full((8, 8, 3), len(self.applied) % 255, dtype=np.uint8),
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


class ImmediateAdapter:
    name = "immediate"

    def __init__(self, throttle: float = 0.25) -> None:
        self.throttle = throttle

    def reset(self, instruction: str) -> None:
        pass

    def act(self, obs) -> Action:
        return Action(throttle=self.throttle, intent="CRUISE")


class BlockingFirstAdapter:
    name = "blocking_first"

    def __init__(self) -> None:
        self.calls = 0

    def reset(self, instruction: str) -> None:
        self.calls = 0

    def act(self, obs) -> Action:
        self.calls += 1
        if self.calls == 1:
            time.sleep(0.12)
            return Action(throttle=0.95, intent="CRUISE")
        return Action(throttle=0.25, intent="CRUISE")


class SlowAdapter(ImmediateAdapter):
    name = "slow"

    def act(self, obs) -> Action:
        time.sleep(0.06)
        return Action(throttle=0.8, intent="CRUISE")


class BlockingSecondAdapter(ImmediateAdapter):
    name = "blocking_second"

    def __init__(self) -> None:
        super().__init__(throttle=0.4)
        self.calls = 0
        self.release = threading.Event()
        self.finished = threading.Event()

    def reset(self, instruction: str) -> None:
        self.calls = 0
        self.release.clear()
        self.finished.clear()

    def act(self, obs) -> Action:
        self.calls += 1
        if self.calls == 2:
            try:
                self.release.wait(timeout=2.0)
            finally:
                self.finished.set()
        return Action(throttle=self.throttle, intent="CRUISE")


class NanAdapter:
    name = "nan"

    def reset(self, instruction: str) -> None:
        pass

    def act(self, obs) -> Action:
        return Action(throttle=float("nan"), intent="CRUISE")


def test_normal_action_is_linked_to_source_inference() -> None:
    env = FakeEnv()
    recorder = ListRecorder()
    stats = AgentLoop(env, ImmediateAdapter(), recorder=recorder).run(0.2)
    linked = [frame for frame in recorder.frames if frame[2].get("inference_id")]
    assert linked
    assert stats["vla_calls"] >= 1
    assert all(frame[2]["action_source"] == "inference" for frame in linked)
    assert all(frame[2]["observation_timestamp"] is not None for frame in linked)


def test_timeout_brakes_and_never_applies_late_action() -> None:
    env = FakeEnv(tick_wall_s=0.02)
    recorder = ListRecorder()
    stats = AgentLoop(
        env,
        BlockingFirstAdapter(),
        recorder=recorder,
        max_inference_s=0.03,
        max_observation_age_s=1.0,
    ).run(0.45)
    assert stats["inference_timeouts"] >= 1
    assert stats["late_results_discarded"] >= 1
    assert stats["watchdog_frames"] >= 1
    assert stats["vla_calls"] >= 1
    assert all(math.isfinite(action.throttle) for action in env.applied)
    assert all(action.throttle != 0.95 for action in env.applied)
    assert any(action.throttle == 0.25 for action in env.applied)
    assert any(
        action.brake == 1.0 and decision.get("action_source") == "watchdog"
        for _, action, decision in recorder.frames
    )
    assert any(record["event"] == "discarded_late" for record in recorder.inferences)


@pytest.mark.parametrize("completed_at", [0.05, 0.10, 0.20])
def test_inference_deadline_when_result_finishes_during_tick(monkeypatch, completed_at):
    clock = 0.0
    pending = []

    class ManualExecutor:
        def __init__(self, max_workers):
            pass

        def submit(self, fn, observation):
            future = Future()
            pending.append((future, fn, observation))
            return future

        def shutdown(self, *, wait, cancel_futures):
            pass

    class DeadlineEnv(FakeEnv):
        def tick(self, action):
            nonlocal clock
            result = super().tick(action)
            if len(self.applied) == 2:
                future, infer, observation = pending[0]
                clock = completed_at
                future.set_result(infer(observation))
                clock = 0.25
            return result

    monkeypatch.setattr("campus_vla.agent.loop.ThreadPoolExecutor", ManualExecutor)
    monkeypatch.setattr("campus_vla.agent.loop.time.monotonic", lambda: clock)
    env = DeadlineEnv()
    recorder = ListRecorder()
    stats = AgentLoop(
        env, ImmediateAdapter(throttle=0.95), recorder=recorder, max_inference_s=0.10,
    ).run(0.15)

    late = completed_at > 0.10
    first_inference = recorder.inferences[0]
    assert first_inference["event"] == ("discarded_late" if late else "completed")
    assert first_inference["action_will_apply"] is not late
    assert stats["inference_timeouts"] == int(late)
    assert stats["late_results_discarded"] == int(late)
    assert env.applied[-1].throttle == (0.0 if late else 0.95)
    assert env.applied[-1].brake == (1.0 if late else 0.0)
    timeouts = [event for event, _ in recorder.events if event == "inference_timeout"]
    assert len(timeouts) == int(late)


def test_stale_observation_is_rejected() -> None:
    env = FakeEnv(tick_wall_s=0.02)
    recorder = ListRecorder()
    # 时长必须让 0.06 s 墙钟推理在循环内完成：0.18 s 只跑 3~4 帧，
    # 推理恰在循环结束后才返回时 stale_results 为 0，测试会随机假阴性。
    stats = AgentLoop(
        env,
        SlowAdapter(),
        recorder=recorder,
        max_inference_s=0.5,
        max_observation_age_s=0.01,
    ).run(0.4)
    assert stats["stale_results"] >= 1
    assert all(action.throttle != 0.8 for action in env.applied)
    assert any(record["event"] == "discarded_stale" for record in recorder.inferences)


def test_hold_last_action_expires_before_each_control_tick() -> None:
    env = FakeEnv(tick_wall_s=0.01)
    recorder = ListRecorder()
    adapter = BlockingSecondAdapter()
    try:
        stats = AgentLoop(
            env,
            adapter,
            recorder=recorder,
            max_inference_s=2.0,
            max_observation_age_s=0.06,
        ).run(0.3)
    finally:
        adapter.release.set()
    assert adapter.finished.wait(timeout=1.0)

    expired = [
        (action, decision)
        for _, action, decision in recorder.frames
        if decision.get("action_source") == "stale_observation"
    ]
    assert stats["stale_action_expiries"] >= 1
    assert stats["stale_results"] == 0
    assert expired
    assert all(action.brake == 1.0 and action.throttle == 0.0 for action, _ in expired)
    assert all(
        decision["observation_age_s"] > 0.06
        for _, decision in expired
    )
    assert any(
        event == "stale_action_expired"
        for event, _ in recorder.events
    )


def test_nan_action_becomes_safe_stop() -> None:
    env = FakeEnv()
    recorder = ListRecorder()
    stats = AgentLoop(env, NanAdapter(), recorder=recorder).run(0.15)
    assert stats["adapter_errors"] >= 1
    assert all(math.isfinite(action.throttle) for action in env.applied)
    assert any(action.brake == 1.0 for action in env.applied)
    assert any(record["event"] == "error" for record in recorder.inferences)


def test_block_once_fault_is_explicit_bounded_and_resettable(monkeypatch) -> None:
    sleeps = []
    monkeypatch.setattr("campus_vla.agent.faults.time.sleep", sleeps.append)
    base = ImmediateAdapter(throttle=0.4)
    adapter = BlockOnceAdapter(base, block_s=0.2, after_calls=2, block_calls=1)

    adapter.reset("test")
    for _ in range(4):
        adapter.act(None)
    assert sleeps == [0.2]
    assert adapter.describe()["fault_injection"] == "block_once"
    assert adapter.describe()["base"]["class"] == "ImmediateAdapter"

    adapter.reset("next run")
    adapter.act(None)
    adapter.act(None)
    adapter.act(None)
    assert sleeps == [0.2, 0.2]


from scripts import run_validation_matrix
from scripts.run_validation_matrix import build_cases, temporal_pairs, validate_summary


def test_validation_matrix_checkpoints_before_first_case(tmp_path, monkeypatch):
    import json

    monkeypatch.setattr(run_validation_matrix, "RUNS_DIR", tmp_path)
    monkeypatch.setattr(run_validation_matrix, "git_state", lambda: {})
    monkeypatch.setattr(sys, "argv", ["matrix", "--suite", "agent", "--batch-id", "interrupted"])
    manifest_path = tmp_path / "batches" / "interrupted" / "manifest.json"

    def interrupt(*args, **kwargs):
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        assert manifest["status"] == "running"
        assert manifest["active_case"] == "m01_json_100"
        assert len(manifest["planned_cases"]) == 2
        raise KeyboardInterrupt

    monkeypatch.setattr(run_validation_matrix.subprocess, "run", interrupt)
    assert run_validation_matrix.main() == 130
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert manifest["status"] == "interrupted"
    assert manifest["cases"] == []
    assert manifest["all_ok"] is None


def test_validation_matrix_builds_paired_runs_and_checks_watchdog_evidence():
    args = SimpleNamespace(
        suite="agent",
        duration=120.0,
        town=None,
        seed=None,
        seeds="11,22,33",
        record_inference_images=False,
        fault_block_s=0.3,
        model="fake",
        model_revision=None,
        scenario="mission_undergarden",
        mission_file=None,
        routes=None,
        stations=None,
        require_verified_stations=False,
    )
    assert len(build_cases(args, "batch")) == 2

    args.suite = "temporal"
    temporal = build_cases(args, "batch")
    assert len(temporal) == 18
    signatures = {
        (case["args"][case["args"].index("--scenario") + 1],
         case["args"][case["args"].index("--adapter") + 1],
         case["args"][case["args"].index("--seed") + 1])
        for case in temporal
    }
    assert len(signatures) == 18

    args.suite = "watchdog"
    case = build_cases(args, "batch")[0]
    assert validate_summary(case, {
        "mission": {"mission_succeeded": True},
        "inference_timeouts": 1,
        "late_results_discarded": 1,
        "watchdog_frames": 5,
    }) == []
    assert validate_summary(case, {"mission": {"mission_succeeded": True}})



def test_validation_matrix_covers_all_mission_cases_and_rejects_false_success():
    args = SimpleNamespace(
        suite="agent-full",
        duration=120.0,
        town="Town10HD_Opt",
        seed=None,
        seeds="11,22,33",
        record_inference_images=True,
        fault_block_s=0.3,
        model="fake-qwen",
        model_revision=None,
        max_plan_s=240.0,
        scenario="mission_undergarden",
        mission_file=None,
        routes=None,
        stations=None,
        require_verified_stations=False,
    )
    cases = build_cases(args, "batch")
    by_id = {case["id"]: case for case in cases}
    assert list(by_id) == [
        "m01_json_100",
        "m02_qwen_100",
        "m03_blocked_40",
        "m04_qwen_clear",
        "m04_qwen_blocked",
        "m05_qwen_plan_timeout",
        "m06_pause_resume",
        "m07_obstacle_off_lane",
        "m08_pedestrian_crossing",
    ]
    assert by_id["m04_qwen_clear"]["pair_id"] == by_id["m04_qwen_blocked"]["pair_id"]
    for case_id in ("m02_qwen_100", "m04_qwen_clear", "m04_qwen_blocked"):
        command = by_id[case_id]["args"]
        assert command.count("--max-plan-s") == 1
        assert command[command.index("--max-plan-s") + 1] == "240.0"
    command = by_id["m05_qwen_plan_timeout"]["args"]
    assert command.count("--max-plan-s") == 1
    assert command[command.index("--max-plan-s") + 1] == "0.001"
    assert "mission_succeeded" not in by_id["m08_pedestrian_crossing"]["expect"]

    clear = by_id["m04_qwen_clear"]
    go_plan = clear["expect"]["plan"]
    valid_clear = {
        "mission": {
            "mission_succeeded": True,
            "validated_plan": {"plan": go_plan},
            "stop_reason": "goal_reached",
            "collision": False,
        }
    }
    assert validate_summary(clear, valid_clear) == []
    wrong_stop = {
        "mission": {
            "mission_succeeded": True,
            "validated_plan": {"plan": {"version": 1, "skills": [{"name": "stop"}]}},
            "stop_reason": "task_requested_stop",
            "collision": False,
        }
    }
    failures = validate_summary(clear, wrong_stop)
    assert any(item.startswith("validated_plan=") for item in failures)
    assert any(item.startswith("stop_reason=") for item in failures)

    blocked = by_id["m03_blocked_40"]
    assert validate_summary(blocked, {
        "mission": {
            "mission_succeeded": False,
            "final_state": "BLOCKED",
            "validated_plan": {"plan": go_plan},
            "collision": False,
        }
    }) == []

    timeout = by_id["m05_qwen_plan_timeout"]
    valid_timeout = {
        "mission": {
            "mission_succeeded": False,
            "final_state": "FAILED",
            "plan_error": "plan_timeout",
            "final_progress_m": 0.0,
            "collision": False,
        }
    }
    assert validate_summary(timeout, valid_timeout) == []
    valid_timeout["mission"]["final_progress_m"] = 0.01
    assert any(
        item.startswith("final_progress_m=")
        for item in validate_summary(timeout, valid_timeout)
    )
