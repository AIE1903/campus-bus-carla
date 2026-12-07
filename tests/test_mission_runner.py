"""任务会话端到端（FakeEnv，不依赖 CARLA/GPU）。"""

from __future__ import annotations

import json
import math
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission.planner import JsonMissionPlanner  # noqa: E402
from campus_vla.mission.runner import run_mission_session  # noqa: E402
from campus_vla.recorder import Recorder  # noqa: E402
from campus_vla.traj import (  # noqa: E402
    PurePursuitFollower,
    Route,
    RouteLibrary,
    RouteTrajectoryGenerator,
    Station,
    StationLibrary,
)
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
        time.sleep(0.001)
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


class PlanarMissionEnv:
    camera_height_m = 3.56
    camera_pitch_deg = -19.0

    def __init__(self) -> None:
        self.world_time = 0.0
        self.progress_m = 0.0
        self.speed_mps = 0.0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.applied = []

    def _ego_state(self):
        return SimpleNamespace(
            x=self.x,
            y=self.y,
            yaw=self.yaw,
            speed_mps=self.speed_mps,
        )

    def tick(self, action: Action):
        dt = 0.05
        accel = float(action.throttle) * 3.0 - float(action.brake) * 6.0
        self.speed_mps = max(0.0, self.speed_mps + accel * dt)
        yaw_rate = self.speed_mps / 2.5 * math.tan(float(action.steer) * 0.8)
        self.yaw = (self.yaw + math.degrees(yaw_rate * dt) + 180.0) % 360.0 - 180.0
        distance = self.speed_mps * dt
        self.x += distance * math.cos(math.radians(self.yaw))
        self.y += distance * math.sin(math.radians(self.yaw))
        self.progress_m += distance
        self.world_time += dt
        self.applied.append(action)
        time.sleep(0.001)
        return SimpleNamespace(
            timestamp=self.world_time,
            frame=np.zeros((8, 8, 3), dtype=np.uint8),
            speed_mps=self.speed_mps,
            truth_distance_m=None,
            truth_target=None,
            truth_in_corridor=False,
            collision=False,
            progress_m=self.progress_m,
            ego_state=self._ego_state(),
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


class RedundantStopPlanner:
    name = "redundant_stop"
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
            text=(
                '{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100.0}, '
                '{"name": "stop"}]}'
            ),
            planner_type="json",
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


def test_parser_v2_executes_normalized_plan_and_preserves_raw_output(tmp_path: Path) -> None:
    from campus_vla.mission.schema import MISSION_PARSER_VERSION, REDUNDANT_TERMINAL_STOP_REMOVED

    _, recorder, result = _run(tmp_path, RedundantStopPlanner())
    mission = result["mission"]
    assert mission["outcome"] == "succeeded"
    assert mission["parser_version"] == MISSION_PARSER_VERSION
    assert mission["normalization"] == REDUNDANT_TERMINAL_STOP_REMOVED
    assert mission["mission_config"]["mission_contract_version"] == 2
    assert mission["mission_config"]["mission_parser_version"] == MISSION_PARSER_VERSION
    assert mission["executed_plan"]["normalization"] == REDUNDANT_TERMINAL_STOP_REMOVED
    assert mission["executed_plan"]["plan"]["skills"] == [
        {"name": "go_forward", "distance_m": 100.0}
    ]

    lines = [
        json.loads(line)
        for line in (recorder.dir / "missions.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    raw = next(line for line in lines if line["event"] == "plan_raw")
    parsed = next(line for line in lines if line["event"] == "plan_parsed")
    assert raw["raw_text"].find('"stop"') >= 0
    assert parsed["normalization"] == REDUNDANT_TERMINAL_STOP_REMOVED
    assert parsed["plan"]["skills"] == [{"name": "go_forward", "distance_m": 100.0}]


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


def test_qwen_online_history_has_distinct_observations_and_saved_inputs(tmp_path: Path) -> None:
    class HistoryPlanner(FakeQwenPlanner):
        def plan(self, request):
            self.request = request
            return _json_output('{"version": 1, "skills": [{"name": "stop"}]}')

    planner = HistoryPlanner()
    env, recorder, result = _run(tmp_path, planner, plan_history_frames=3)
    history = planner.request.history
    assert history is not None and len(history.entries) == 3
    ids = [entry.observation_id for entry in history.entries]
    timestamps = [entry.observation.timestamp for entry in history.entries]
    assert len(set(ids)) == 3
    assert all(left < right for left, right in zip(timestamps, timestamps[1:]))
    assert history.entries[-1].observation_id == planner.request.observation_id
    mission = result["mission"]
    assert mission["plan_history"]["history_length"] == 3
    assert len(mission["history_image_files"]) == 3
    assert all((recorder.dir / path).is_file() for path in mission["history_image_files"])
    assert all(action.brake == 1.0 for action in env.applied[:3])
    assert mission["mission_config"]["plan_history_frames"] == 3


def test_json_planner_rejects_fake_multi_image_mode(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="规划历史帧"):
        _run(tmp_path, StopPlanner(), plan_history_frames=2)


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


def _route_mission_files(tmp_path: Path):
    routes = RouteLibrary(
        [Route(
            route_id="synthetic_curve",
            version="v1",
            points=((0.0, 0.0), (20.0, 0.0), (40.0, 5.0), (60.0, 5.0), (80.0, 5.0)),
            source="synthetic_test",
        )]
    )
    stations = StationLibrary(
        [
            Station(station_id="stop_20", route_id="synthetic_curve", s_m=20.0, dwell_s=0.2),
            Station(station_id="stop_60", route_id="synthetic_curve", s_m=60.0, dwell_s=0.2),
        ],
        routes,
    )
    plan = tmp_path / "route_plan.json"
    plan.write_text(json.dumps({
        "version": 1,
        "skills": [
            {"name": "stop_at_station", "station_id": "stop_20", "dwell_s": 0.2},
            {"name": "stop_at_station", "station_id": "stop_60", "dwell_s": 0.2},
            {"name": "follow_route", "route_id": "synthetic_curve"},
        ],
    }), encoding="utf-8")
    return routes, stations, plan


class FeedbackPlanner(FakeQwenPlanner):
    def __init__(self, text, choose):
        self.text = text
        self.choose = choose
        self.requests = []

    def plan(self, request):
        return _json_output(self.text)

    def review(self, request):
        self.requests.append(request)
        return self.choose(request)


def _feedback_choice(request):
    allowed = request.allowed_decisions
    return json.dumps({"decision": next(
        choice for choice in ("acknowledge", "continue", "wait") if choice in allowed
    )})


@pytest.fixture
def feedback_recorder(tmp_path: Path):
    with Recorder(run_id="feedback", out_root=tmp_path, scenario="fake", image_every_n=10_000) as recorder:
        yield recorder


def test_feedback_reviews_every_leg_and_bev_can_delay_departure(tmp_path: Path, feedback_recorder) -> None:
    routes, stations, plan = _route_mission_files(tmp_path)
    env = PlanarMissionEnv()

    class SideObjectBridge:
        samples = 0

        def update(self):
            self.samples += 1

        def context(self, result):
            return {"bev": {
                "status": "complete",
                "sensor_frame": self.samples,
                "observation_age_s": 0.05,
                "objects": [{
                    "class_name": "person", "bev_x_m": 4.0, "bev_y_m": 2.0,
                    "source_camera_ids": ["right_front"], "max_confidence": 0.9,
                }] if self.samples == 1 else [],
            }}

        def summary(self):
            return {"samples": self.samples}

    def choose(request):
        if request.context["bev"]["objects"]:
            return '{"decision":"wait"}'
        return _feedback_choice(request)

    planner = FeedbackPlanner(plan.read_text(encoding="utf-8"), choose)
    result = run_mission_session(
        env=env, planner=planner, obstacle_adapter=StubObstacle(), recorder=feedback_recorder,
        instruction="依次停靠两站，然后沿路线到终点",
        max_duration_s=150.0, routes=routes, stations=stations,
        route_generator=RouteTrajectoryGenerator(cruise_speed_mps=4.0),
        route_follower=PurePursuitFollower(
            lookahead_m=4.0, min_lookahead_m=2.0, max_lookahead_m=10.0,
            wheelbase_m=2.5, max_steer_rad=0.8,
        ),
        mission_feedback=True, feedback_bev_bridge=SideObjectBridge(),
    )["mission"]

    assert result["outcome"] == "succeeded"
    assert result["feedback"]["terminal_acknowledged"]
    assert [request.context["route_legs_completed"] for request in planner.requests] == [1, 1, 2, 3]
    assert all(request.context["observed_speed_mps"] <= 0.1 for request in planner.requests)
    assert planner.requests[0].context["bev"]["objects"][0]["source_camera_ids"] == ["right_front"]
    assert planner.requests[1].context["remaining_skills"] == planner.requests[0].context["remaining_skills"]
    decisions = [item["decision"] for item in result["events"] if item["event"] == "review_decision"]
    assert decisions == ["wait", "continue", "continue", "acknowledge"]
    releases = [item for item in result["events"] if item["event"] == "review_released"]
    assert len(releases) == 2
    start = math.ceil(planner.requests[0].observation_timestamp / 0.05)
    end = math.floor(releases[0]["timestamp"] / 0.05)
    assert all(action.throttle == 0.0 and action.brake == 1.0 for action in env.applied[start:end])


def test_feedback_observes_obstacle_watchdog_and_external_pause(feedback_recorder) -> None:
    class InterruptedObstacle(StubObstacle):
        delayed = False

        def act(self, obs):
            if not self.delayed and obs.timestamp > 1.0:
                self.delayed = True
                time.sleep(0.06)
            if 5 <= obs.timestamp < 11:
                return Action(throttle=0.0, brake=1.0, intent="STOP")
            return super().act(obs)

    planner = FeedbackPlanner(
        '{"version":1,"skills":[{"name":"go_forward","distance_m":24}]}', _feedback_choice,
    )
    mission = run_mission_session(
        env=FakeMissionEnv(), planner=planner, obstacle_adapter=InterruptedObstacle(),
        recorder=feedback_recorder, instruction="前进24米", mission_feedback=True,
        pause_at_m=14.0, resume_after_s=2.0, max_inference_s=0.04, max_duration_s=45.0,
    )["mission"]

    assert mission["outcome"] == "succeeded", mission["feedback"]
    reasons = {event.get("reason") for request in planner.requests for event in request.context["events"]}
    assert {"inference_timeout", "obstacle_stop", "pause", "resume", "standstill_confirmed"} <= reasons
    assert any(request.allowed_decisions == ("wait", "abort") for request in planner.requests)
    assert any(request.allowed_decisions == ("acknowledge", "abort") for request in planner.requests)
    assert mission["feedback"]["terminal_acknowledged"]


def test_feedback_reports_collision_without_releasing_motion(feedback_recorder) -> None:
    class CollisionEnv(FakeMissionEnv):
        def tick(self, action):
            result = super().tick(action)
            result.collision = 1.5 < result.timestamp < 1.56
            return result

    env = CollisionEnv()
    planner = FeedbackPlanner(
        '{"version":1,"skills":[{"name":"go_forward","distance_m":24}]}', _feedback_choice,
    )
    mission = run_mission_session(
        env=env, planner=planner, obstacle_adapter=StubObstacle(), recorder=feedback_recorder,
        instruction="前进24米", mission_feedback=True,
    )["mission"]
    assert mission["outcome"] == "failed:collision"
    assert planner.requests[0].allowed_decisions == ("acknowledge",)
    assert any(item["event"] == "collision" for item in planner.requests[0].context["events"])
    assert mission["feedback"]["terminal_acknowledged"]
    assert all(action.throttle == 0.0 and action.brake == 1.0 for action in env.applied[31:])


def test_feedback_discards_old_continue_when_collision_happens_during_review(feedback_recorder) -> None:
    review_started = threading.Event()
    collision_seen = threading.Event()

    class CollisionDuringReview(FakeMissionEnv):
        def tick(self, action):
            result = super().tick(action)
            if review_started.is_set() and not collision_seen.is_set():
                result.collision = True
                collision_seen.set()
            return result

    class FaultOnce(StubObstacle):
        def __init__(self):
            self.failed = False

        def act(self, obs):
            if obs.timestamp > 1.0 and not self.failed:
                self.failed = True
                raise RuntimeError("injected adapter error")
            return super().act(obs)

    def choose(request):
        if "continue" in request.allowed_decisions:
            review_started.set()
            assert collision_seen.wait(1.0)
            return '{"decision":"continue"}'
        return _feedback_choice(request)

    planner = FeedbackPlanner(
        '{"version":1,"skills":[{"name":"go_forward","distance_m":24}]}', choose,
    )
    mission = run_mission_session(
        env=CollisionDuringReview(), planner=planner, obstacle_adapter=FaultOnce(),
        recorder=feedback_recorder, instruction="前进24米", mission_feedback=True,
    )["mission"]

    assert mission["outcome"] == "failed:collision"
    assert [request.allowed_decisions for request in planner.requests] == [
        ("continue", "wait", "abort"), ("acknowledge",),
    ]
    assert any(item["event"] == "review_superseded" for item in mission["events"])
    assert not any(item["event"] == "review_released" for item in mission["events"])


@pytest.mark.parametrize(("response", "failure"), [
    ('{"decision":"continue","decision":"wait"}', "invalid_result"),
    ('{"decision":"continue","throttle":1}', "invalid_result"),
    (None, "timeout"),
])
def test_feedback_invalid_or_late_response_preserves_stop(response, failure, feedback_recorder) -> None:
    def choose(request):
        if response is None:
            time.sleep(0.08)
            return '{"decision":"continue"}'
        return response

    env = FakeMissionEnv()
    planner = FeedbackPlanner(
        '{"version":1,"skills":[{"name":"go_forward","distance_m":24}]}', choose,
    )
    mission = run_mission_session(
        env=env, planner=planner, obstacle_adapter=StubObstacle(), recorder=feedback_recorder,
        instruction="前进24米", mission_feedback=True, feedback_timeout_s=0.03,
        pause_at_m=3.0, resume_after_s=0.5,
    )["mission"]
    assert mission["outcome"] == f"failed:feedback_{failure}"
    assert mission["feedback"]["failure"] == failure
    assert not any(item["event"] == "review_released" for item in mission["events"])
    start = math.ceil(planner.requests[0].observation_timestamp / 0.05)
    assert all(action.throttle == 0.0 and action.brake == 1.0 for action in env.applied[start:])


def test_route_plan_runs_through_executor_adapter_and_multiple_stops(tmp_path: Path) -> None:
    routes, stations, plan = _route_mission_files(tmp_path)
    env = PlanarMissionEnv()
    recorder = Recorder(
        run_id="route_mission",
        out_root=tmp_path,
        scenario="synthetic_curve",
        image_every_n=10_000,
    )
    try:
        result = run_mission_session(
            env=env,
            runtime=FakeRuntime(),
            planner=JsonMissionPlanner(plan),
            obstacle_adapter=StubObstacle(),
            recorder=recorder,
            instruction="依次停靠两站，然后沿路线到终点",
            mission_id="m-route",
            max_plan_s=5.0,
            max_duration_s=150.0,
            post_failure_hold_s=0.3,
            max_inference_s=10.0,
            max_observation_age_s=10.0,
            routes=routes,
            stations=stations,
            route_generator=RouteTrajectoryGenerator(cruise_speed_mps=4.0),
            route_follower=PurePursuitFollower(
                lookahead_m=4.0,
                min_lookahead_m=2.0,
                max_lookahead_m=10.0,
                wheelbase_m=2.5,
                max_steer_rad=0.8,
            ),
        )
    finally:
        recorder.close()

    mission = result["mission"]
    assert mission["outcome"] == "succeeded", mission
    assert len(mission["route_history"]) == 3
    assert [item["target"] for item in mission["route_history"]] == [
        "station:stop_20", "station:stop_60", "route:synthetic_curve"
    ]
    assert [item["leg_index"] for item in mission["route_history"]] == [0, 1, 2]
    assert mission["mission_config"]["route_control_latency_s"] == pytest.approx(10.0)
    assert any(abs(action.steer) > 0.01 for action in env.applied)

    frames = [
        json.loads(line)
        for line in (recorder.dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert any(frame["route_state"] == "dwelling" for frame in frames)
    assert any(frame["steer_authority"] == "route_follower" for frame in frames)
    assert any(abs(frame["lateral_m"] or 0.0) > 0.0 for frame in frames)
    final_leg = [frame for frame in frames if frame["route_leg_index"] == 2]
    assert final_leg
    assert all(frame["route_control_latency_s"] == pytest.approx(10.0) for frame in final_leg)
    events = [
        json.loads(line)
        for line in (recorder.dir / "missions.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert len([row for row in events if row["event"] == "route_leg_finished"]) == 3
    assert any(
        row["event"] == "state_transition" and row.get("to_state") == "SUCCEEDED"
        for row in events
    )


def test_route_plan_without_ego_state_fails_stopped(tmp_path: Path) -> None:
    routes, stations, plan = _route_mission_files(tmp_path)
    env = FakeMissionEnv()
    recorder = Recorder(
        run_id="route_no_pose",
        out_root=tmp_path,
        scenario="synthetic_curve",
        image_every_n=10_000,
    )
    try:
        result = run_mission_session(
            env=env,
            planner=JsonMissionPlanner(plan),
            obstacle_adapter=StubObstacle(),
            recorder=recorder,
            instruction="route",
            mission_id="m-no-pose",
            max_duration_s=1.0,
            post_failure_hold_s=0.1,
            routes=routes,
            stations=stations,
        )
    finally:
        recorder.close()
    assert result["mission"]["final_state"] == "FAILED"
    assert "mission_state_error" in result["mission"]["plan_error"]
    assert all(action.brake == 1.0 for action in env.applied)
