"""任务会话端到端（FakeEnv，不依赖 CARLA/GPU）。"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission.planner import JsonMissionPlanner  # noqa: E402
from campus_vla.mission.runner import run_mission_session  # noqa: E402
from campus_vla.recorder import Recorder  # noqa: E402
from campus_vla.vla.base import Action  # noqa: E402


class FakeMissionEnv:
    """极简纵向动力学：油门加速、刹车减速、无阻力。"""

    camera_height_m = 3.56
    camera_pitch_deg = -19.0

    def __init__(self) -> None:
        self.world_time = 0.0
        self.progress_m = 0.0
        self.speed_mps = 0.0
        self.applied = []

    def tick(self, action: Action):
        dt = 0.05
        accel = float(action.throttle) * 3.0 - float(action.brake) * 8.0
        self.speed_mps = max(0.0, self.speed_mps + accel * dt)
        self.progress_m += self.speed_mps * dt
        self.world_time += dt
        self.applied.append(action)
        return SimpleNamespace(
            timestamp=self.world_time,
            frame=np.zeros((8, 8, 3), dtype=np.uint8),
            speed_mps=self.speed_mps,
            truth_distance_m=None,
            truth_target=None,
            truth_in_corridor=False,
            collision=False,
            progress_m=self.progress_m,
        )

    def close(self) -> None:
        pass


class FakeRuntime:
    route_length_m = 140.0

    def __init__(self) -> None:
        self.updated = 0

    def update(self, sim_time: float) -> None:
        self.updated += 1

    def close(self) -> None:
        pass


class StubObstacle:
    name = "stub_obstacle"

    @property
    def latency_hint_s(self) -> float:
        return 0.01

    def reset(self, instruction: str) -> None:
        pass

    def act(self, obs) -> Action:
        return Action(throttle=1.0, intent="CRUISE")

    def describe(self) -> dict:
        return {"name": self.name}


class RaisingPlanner:
    name = "raising"
    planner_type = "qwen"
    requires_image = False
    prompt_version = "test"

    def ensure_available(self) -> None:
        pass

    def describe(self) -> dict:
        return {"planner_type": "qwen", "model_id": "fake"}

    def plan(self, request):
        raise RuntimeError("model exploded")


class SleepingPlanner:
    name = "sleeping"
    planner_type = "qwen"
    requires_image = False
    prompt_version = "test"

    def __init__(self, delay_s: float = 0.2) -> None:
        self.delay_s = delay_s

    def ensure_available(self) -> None:
        pass

    def describe(self) -> dict:
        return {"planner_type": "qwen", "model_id": "fake"}

    def plan(self, request):
        time.sleep(self.delay_s)
        return _json_output('{"version": 1, "skills": [{"name": "stop"}]}')


class FakeQwenPlanner:
    name = "fake_qwen"
    planner_type = "qwen"
    requires_image = True
    prompt_version = "test"

    def ensure_available(self) -> None:
        pass

    def describe(self) -> dict:
        return {
            "planner_type": "qwen",
            "model_id": "fake/qwen",
            "prompt_version": "test",
            "realtime_vlm": True,
        }

    def plan(self, request):
        return _json_output(
            '{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}'
        )


class StopPlanner:
    name = "stop_planner"
    planner_type = "json"
    requires_image = False
    prompt_version = None

    def ensure_available(self) -> None:
        pass

    def describe(self) -> dict:
        return {"planner_type": "json"}

    def plan(self, request):
        from campus_vla.mission.schema import PlannerOutput

        return PlannerOutput(
            text='{"version": 1, "skills": [{"name": "stop"}]}',
            planner_type="json",
        )


def _json_output(text: str):
    from campus_vla.mission.schema import PlannerOutput

    return PlannerOutput(text=text, planner_type="qwen", model_id="fake")


def _mission_file(tmp_path: Path) -> Path:
    path = tmp_path / "plan.json"
    path.write_text(
        '{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}',
        encoding="utf-8",
    )
    return path


def _run(tmp_path: Path, planner, **overrides):
    env = FakeMissionEnv()
    recorder = Recorder(
        run_id="mission_test",
        out_root=tmp_path,
        scenario="mission_free_100",
        image_every_n=10_000,
        meta={"planner_type": getattr(planner, "planner_type", "unknown")},
    )
    try:
        result = run_mission_session(
            env=env,
            runtime=FakeRuntime(),
            planner=planner,
            obstacle_adapter=StubObstacle(),
            recorder=recorder,
            instruction="沿当前直道前进100米，最后停稳",
            mission_id="m-test",
            max_plan_s=overrides.pop("max_plan_s", 5.0),
            max_duration_s=overrides.pop("max_duration_s", 80.0),
            post_failure_hold_s=overrides.pop("post_failure_hold_s", 0.3),
            max_inference_s=overrides.pop("max_inference_s", 10.0),
            max_observation_age_s=overrides.pop("max_observation_age_s", 10.0),
            **overrides,
        )
    finally:
        recorder.close()
    return env, recorder, result


def test_json_mission_reaches_succeeded_with_mission_record(tmp_path: Path) -> None:
    env, recorder, result = _run(tmp_path, JsonMissionPlanner(_mission_file(tmp_path)))
    mission = result["mission"]
    assert mission["outcome"] == "succeeded"
    assert mission["mission_succeeded"] is True
    assert mission["target_progress_m"] == 100.0
    assert mission["final_progress_m"] >= 100.0
    assert mission["overshoot_m"] is not None and mission["overshoot_m"] >= 0.0
    assert mission["plan_error"] is None
    assert mission["mission_config"]["standstill_hold_s"] == 1.0
    assert mission["mission_config"]["max_plan_observation_age_s"] > 0.0
    assert mission["mission_config"]["min_distance_m"] == 1.0
    assert result["loop"]["frames"] > 100

    lines = [
        json.loads(line)
        for line in (recorder.dir / "missions.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    events = [line["event"] for line in lines]
    assert "plan_submitted" in events
    assert "plan_parsed" in events
    assert "plan_accepted" in events
    assert "summary" in events
    assert any(
        line["event"] == "state_transition" and line.get("to_state") == "SUCCEEDED"
        for line in lines
    )

    frames = [
        json.loads(line)
        for line in (recorder.dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert any(frame["mission_state"] == "EXECUTING" for frame in frames)
    assert all(frame["mission_id"] == "m-test" for frame in frames)


def test_planner_exception_keeps_vehicle_stopped(tmp_path: Path) -> None:
    env, recorder, result = _run(tmp_path, RaisingPlanner())
    mission = result["mission"]
    assert mission["final_state"] == "FAILED"
    assert mission["outcome"].startswith("failed:")
    assert env.progress_m == 0.0
    assert env.applied
    assert all(action.brake == 1.0 for action in env.applied)
    events = [
        json.loads(line)["event"]
        for line in (recorder.dir / "missions.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert "planning_failed" in events


def test_planner_timeout_keeps_vehicle_stopped(tmp_path: Path) -> None:
    env, _, result = _run(
        tmp_path, SleepingPlanner(), max_plan_s=0.01, plan_late_grace_s=0.0
    )
    mission = result["mission"]
    assert mission["final_state"] == "FAILED"
    assert mission["outcome"] == "failed:plan_timeout"
    assert env.progress_m == 0.0
    assert all(action.brake == 1.0 for action in env.applied)


def test_late_plan_after_timeout_is_recorded_without_execution(tmp_path: Path) -> None:
    env = FakeMissionEnv()
    recorder = Recorder(
        run_id="late_plan",
        out_root=tmp_path,
        scenario="mission_free_100",
        image_every_n=10_000,
    )
    try:
        result = run_mission_session(
            env=env,
            runtime=FakeRuntime(),
            planner=SleepingPlanner(delay_s=0.05),
            obstacle_adapter=StubObstacle(),
            recorder=recorder,
            instruction="沿当前直道前进100米，最后停稳",
            mission_id="m-late",
            max_plan_s=0.01,
            plan_late_grace_s=0.2,
            max_duration_s=20.0,
            post_failure_hold_s=0.05,
        )
    finally:
        recorder.close()

    mission = result["mission"]
    assert mission["final_state"] == "FAILED"
    assert mission["plan_worker"]["timed_out"] is True
    assert mission["plan_worker"]["done"] is True
    assert mission["plan_worker"]["late_recorded"] is True
    assert mission["plan_worker"]["left_running"] is False
    assert env.progress_m == 0.0
    assert all(action.brake == 1.0 for action in env.applied)
    lines = [
        json.loads(line)
        for line in (recorder.dir / "missions.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    events = [line["event"] for line in lines]
    assert "plan_timeout" in events
    assert "plan_late_discarded" in events
    late = [line for line in lines if line["event"] == "plan_late_discarded"]
    assert len(late) == 1
    assert late[0]["status"] == "ok"


def test_permanent_worker_is_reported_as_left_running(tmp_path: Path) -> None:
    env = FakeMissionEnv()
    recorder = Recorder(
        run_id="hung_plan",
        out_root=tmp_path,
        scenario="mission_free_100",
        image_every_n=10_000,
    )
    try:
        result = run_mission_session(
            env=env,
            runtime=FakeRuntime(),
            planner=SleepingPlanner(delay_s=0.3),
            obstacle_adapter=StubObstacle(),
            recorder=recorder,
            instruction="沿当前直道前进100米，最后停稳",
            mission_id="m-hung",
            max_plan_s=0.01,
            plan_late_grace_s=0.01,
            max_duration_s=20.0,
            post_failure_hold_s=0.01,
        )
    finally:
        recorder.close()
    mission = result["mission"]
    assert mission["final_state"] == "FAILED"
    assert mission["plan_worker"]["timed_out"] is True
    assert mission["plan_worker"]["left_running"] is True
    lines = [
        json.loads(line)
        for line in (recorder.dir / "missions.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert any(line["event"] == "plan_worker_left_running" for line in lines)
    # 让非 daemon 工作线程结束，避免测试进程退出被拖住。
    time.sleep(0.35)


def test_invalid_plan_is_rejected_without_movement(tmp_path: Path) -> None:
    invalid = tmp_path / "bad.json"
    invalid.write_text("这不是 JSON", encoding="utf-8")
    env, recorder, result = _run(tmp_path, JsonMissionPlanner(invalid))
    mission = result["mission"]
    assert mission["final_state"] == "REJECTED"
    assert mission["outcome"] == "plan_rejected"
    assert env.progress_m == 0.0
    assert all(action.brake == 1.0 for action in env.applied)
    lines = [
        json.loads(line)
        for line in (recorder.dir / "missions.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert any(line["event"] == "plan_rejected" for line in lines)


def test_qwen_like_planner_records_source_image_and_model_identity(tmp_path: Path) -> None:
    env, recorder, result = _run(tmp_path, FakeQwenPlanner())
    mission = result["mission"]
    assert mission["outcome"] == "succeeded"
    assert mission["planner_type"] == "qwen"
    assert mission["realtime_vlm"] is True
    assert mission["raw_text"]
    assert mission["validated_plan"]["model_id"] == "fake"
    assert mission["image_file"]
    assert (recorder.dir / mission["image_file"]).is_file()
    assert env.progress_m >= 100.0


def test_stop_skill_succeeds_without_moving(tmp_path: Path) -> None:
    env, _, result = _run(tmp_path, StopPlanner())
    mission = result["mission"]
    assert mission["outcome"] == "succeeded"
    assert mission["target_progress_m"] is None
    assert mission["stop_reason"] == "task_requested_stop"
    assert mission["overshoot_m"] is None
    assert env.progress_m == 0.0
    assert all(action.brake == 1.0 for action in env.applied)


def test_pause_at_distance_then_resume_keeps_original_target(tmp_path: Path) -> None:
    env, recorder, result = _run(
        tmp_path,
        JsonMissionPlanner(_mission_file(tmp_path)),
        pause_at_m=30.0,
        resume_after_s=0.3,
        max_duration_s=80.0,
    )
    mission = result["mission"]
    assert mission["outcome"] == "succeeded"
    assert mission["target_progress_m"] == 100.0
    assert mission["supervisor_frames"] > 0
    assert result["loop"]["supervisor_frames"] > 0
    lines = [
        json.loads(line)
        for line in (recorder.dir / "missions.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    transitions = [
        line for line in lines
        if line["event"] == "state_transition" and line.get("command_source") == "supervisor_cli"
    ]
    pause = next(row for row in transitions if row["to_state"] == "PAUSED")
    resume = next(row for row in transitions if row["from_state"] == "PAUSED")

    frames = [
        json.loads(line)
        for line in (recorder.dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    paused_interval = [
        frame for frame in frames
        if pause["timestamp"] < frame["frame_timestamp"] < resume["timestamp"]
    ]
    assert paused_interval
    assert all(
        frame["throttle"] == 0.0 and frame["brake"] == 1.0
        and frame["action_source"] == "mission_supervisor"
        for frame in paused_interval
    )
    post_resume_inference = [
        frame for frame in frames
        if frame["frame_timestamp"] > resume["timestamp"]
        and frame["action_source"] == "inference"
    ]
    assert post_resume_inference
    assert all(
        frame["observation_timestamp"] >= resume["timestamp"]
        for frame in post_resume_inference
    )
