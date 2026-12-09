"""进站只读诊断：纯采样器 ＋ 路线技能／执行器接线。

这些用例只验证「记录得对、挂得到处」以及**诊断不影响动作**，
不验证控制性能（那是实机验收的事）。
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission.approach import ApproachRecorder  # noqa: E402
from campus_vla.mission.executor import (  # noqa: E402
    MissionExecutor,
    MissionFeedback,
)
from campus_vla.mission.route_skills import (  # noqa: E402
    RouteSkillController,
    RouteSkillSequence,
    resolve_spec,
)
from campus_vla.mission.schema import (  # noqa: E402
    MissionPlanParser,
    MissionRequest,
    MissionValidator,
    PlannerOutput,
)
from campus_vla.traj import Route, RouteLibrary, Station, StationLibrary  # noqa: E402


class _Ego:
    def __init__(self, x: float, y: float = 0.0, yaw: float = 0.0) -> None:
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)


class _Skill:
    def __init__(self, name: str, **fields) -> None:
        self.name = name
        for key, value in fields.items():
            setattr(self, key, value)


def _route(length_m: float = 120.0) -> Route:
    return Route(
        route_id="straight",
        version="2026-12-04",
        points=tuple((float(x), 0.0) for x in range(int(length_m) + 1)),
        source="synthetic",
    )


def _libs(stations=()):
    route = _route()
    routes = RouteLibrary([route])
    if not stations:
        return routes, None
    return routes, StationLibrary(list(stations), routes)


def _drive(controller, ego, *, dt: float = 0.05, max_steps: int = 6000):
    speed, now, status = 0.0, 0.0, None
    for _ in range(max_steps):
        action, status = controller.step(ego, speed_mps=speed, now_s=now)
        accel = action.throttle * 3.0 - action.brake * 6.0
        speed = max(0.0, speed + accel * dt)
        ego.x += speed * dt
        now += dt
        if status.state == "done":
            return status, now, speed
    raise AssertionError("技能没有在 %d 步内结束，最后状态 %s" % (max_steps, status))


# ---------------------------------------------------------------- 采样器


def test_recorder_keeps_first_crossing_speed_per_mark() -> None:
    recorder = ApproachRecorder(marks_m=(40.0, 30.0, 20.0, 10.0, 5.0))
    recorder.reset(target="station:gate", stop_radius_m=5.0, control_latency_s=1.0)
    feed = [
        (0.0, 5.0, 60.0),
        (1.0, 5.0, 45.0),
        (2.0, 4.8, 40.5),   # 还没进 40 m
        (3.0, 4.9, 39.0),   # 第一次进 40 m，记 4.9
        (4.0, 3.0, 20.0),   # 20 m：30 与 20 同时跨过
        (5.0, 1.0, 10.0),   # 10 m
        (6.0, 0.2, 6.0),    # 5 m
        (7.0, 0.0, 5.4),    # 停住，仍在 5 m 外
    ]
    for now_s, speed, distance in feed:
        recorder.sample(
            now_s=now_s,
            speed_mps=speed,
            remaining_m=max(0.0, distance - 5.0),
            goal_distance_m=distance,
            brake=1.0 if distance <= 12.0 else 0.0,
        )
    recorder.finish(now_s=7.0, speed_mps=0.0)
    summary = recorder.summary()

    assert summary is not None
    assert summary["target"] == "station:gate"
    assert summary["finished"] is True
    assert summary["speed_at_mark_mps"]["40"] == pytest.approx(4.9)
    assert summary["speed_at_mark_mps"]["30"] == pytest.approx(3.0)
    assert summary["speed_at_mark_mps"]["20"] == pytest.approx(3.0)
    assert summary["min_goal_distance_m"] == pytest.approx(5.4)
    # 20 m 处 3 m/s 要停进 5 m，需要 9 / (2 * 15) = 0.3 m/s²
    assert summary["required_decel_at_mark_mps2"]["20"] == pytest.approx(0.3)
    assert summary["stop_goal_distance_m"] == pytest.approx(5.4)
    assert summary["stop_short_m"] == pytest.approx(0.4)


def test_recorder_estimates_decel_and_brake_latency() -> None:
    recorder = ApproachRecorder(marks_m=(30.0, 10.0), slowdown_eps_mps=0.3)
    recorder.reset(stop_radius_m=5.0)
    # 1.0 s 内掉 1.0 m/s → 1.0 m/s²；刹车指令在 t=2 才出现。
    feed = [
        (0.0, 5.0, 30.0, 0.0),
        (1.0, 4.0, 24.0, 0.0),
        (2.0, 3.0, 18.0, 1.0),
        (2.5, 2.4, 14.0, 1.0),
        (3.0, 1.8, 10.0, 1.0),
    ]
    for now_s, speed, distance, brake in feed:
        recorder.sample(
            now_s=now_s,
            speed_mps=speed,
            remaining_m=max(0.0, distance - 5.0),
            goal_distance_m=distance,
            brake=brake,
        )
    summary = recorder.summary()

    assert summary is not None
    assert summary["max_decel_mps2"] == pytest.approx(1.2, abs=0.05)
    assert summary["brake_onset_speed_mps"] == pytest.approx(3.0)
    # 刹车指令在 3.0 m/s 落下，0.5 s 后掉到 2.4 m/s（差 0.6 > 0.3）
    assert summary["brake_latency_s"] == pytest.approx(0.5)


def test_recorder_ignores_non_finite_and_resets_between_legs() -> None:
    recorder = ApproachRecorder(marks_m=(10.0,))
    recorder.reset(stop_radius_m=5.0)
    recorder.sample(now_s=0.0, speed_mps=4.0, remaining_m=6.0, goal_distance_m=11.0)
    recorder.sample(now_s=1.0, speed_mps=float("nan"), remaining_m=5.0, goal_distance_m=10.0)
    assert recorder.summary()["samples"] == 1
    assert recorder.summary()["speed_at_mark_mps"] == {}

    recorder.reset(target="station:next", stop_radius_m=3.0)
    assert recorder.summary() is None


def test_recorder_requires_positive_inputs() -> None:
    with pytest.raises(ValueError):
        ApproachRecorder(marks_m=())
    with pytest.raises(ValueError):
        ApproachRecorder(max_samples=0)
    with pytest.raises(ValueError):
        ApproachRecorder(slowdown_eps_mps=0.0)


# ---------------------------------------------------------------- 控制器


def test_controller_records_station_approach_without_changing_action() -> None:
    routes, stations = _libs(
        [Station(station_id="gate", route_id="straight", s_m=60.0, dwell_s=0.0)]
    )
    spec = resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, stations)
    controller = RouteSkillController(spec, control_latency_s=1.0)
    ego = _Ego(0.0)
    controller.start(ego)

    status, _, speed = _drive(controller, ego)
    summary = controller.approach_summary()

    assert status.state == "done"
    assert summary is not None
    assert summary["target"] == "station:gate"
    assert summary["samples"] > 10
    assert summary["stop_radius_m"] == pytest.approx(spec.stop_radius_m)
    assert summary["control_latency_s"] == pytest.approx(1.0)
    assert summary["speed_at_mark_mps"], "至少要记录一个距离标记"
    assert summary["stop_goal_distance_m"] <= spec.stop_radius_m + 1e-6
    assert speed == pytest.approx(0.0, abs=1e-9)


def test_sequence_attaches_approach_to_each_leg() -> None:
    routes, stations = _libs(
        [
            Station(station_id="gate", route_id="straight", s_m=40.0, dwell_s=0.0),
            Station(station_id="end", route_id="straight", s_m=90.0, dwell_s=0.0),
        ]
    )
    specs = [
        resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, stations),
        resolve_spec(_Skill("stop_at_station", station_id="end"), routes, stations),
    ]
    sequence = RouteSkillSequence(specs)
    ego = _Ego(0.0)
    sequence.start(ego)

    speed, now = 0.0, 0.0
    for _ in range(8000):
        action, status = sequence.step(ego, speed_mps=speed, now_s=now)
        accel = action.throttle * 3.0 - action.brake * 6.0
        speed = max(0.0, speed + accel * 0.05)
        ego.x += speed * 0.05
        now += 0.05
        if sequence.finished:
            break

    diagnostics = sequence.approach_diagnostics()
    history = sequence.history()
    assert sequence.finished
    assert len(diagnostics["legs"]) == 2
    assert diagnostics["active"] is None
    for leg, record in zip(diagnostics["legs"], history):
        assert leg["target"] == record["target"]
        assert "approach" in record
        assert record["approach"]["samples"] > 5


def test_sequence_exposes_active_leg_before_it_ends() -> None:
    routes, stations = _libs(
        [Station(station_id="gate", route_id="straight", s_m=60.0, dwell_s=0.0)]
    )
    sequence = RouteSkillSequence(
        [resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, stations)]
    )
    ego = _Ego(0.0)
    sequence.start(ego)
    sequence.step(ego, speed_mps=0.0, now_s=0.0)
    diagnostics = sequence.approach_diagnostics()
    assert diagnostics["legs"] == []
    assert diagnostics["active"] is not None
    assert diagnostics["active"]["samples"] == 1


# ---------------------------------------------------------------- 执行器接线


def _route_plan(station_id: str, mission_id: str = "m-route"):
    text = json.dumps(
        {"version": 1, "skills": [{"name": "stop_at_station", "station_id": station_id, "dwell_s": 0.0}]}
    )
    parsed = MissionPlanParser().parse(text)
    request = MissionRequest(
        mission_id=mission_id,
        instruction="test",
        observation_id="obs-1",
        observation_timestamp=0.0,
        frame=None,
        route_progress_m=0.0,
        speed_mps=0.0,
        allowed_skills=("stop_at_station",),
        route_ids=("straight",),
        station_ids=("gate",),
    )
    return MissionValidator().validate(
        parsed,
        request,
        PlannerOutput(text=text, planner_type="json"),
        mission_id=mission_id,
        plan_id=f"{mission_id}-p1",
        accepted_at_s=0.0,
    )


def _feedback(ego, speed: float, timestamp: float) -> MissionFeedback:
    from campus_vla.vla.base import Action

    return MissionFeedback(
        timestamp=timestamp,
        route_progress_m=ego.x,
        speed_mps=speed,
        observation_id=f"obs-{timestamp}",
        observation_timestamp=timestamp,
        obstacle_action=Action(throttle=0.3, intent="CRUISE"),
        ego_state=ego,
    )


def test_executor_exposes_approach_diagnostics_for_route_mission() -> None:
    routes, stations = _libs(
        [Station(station_id="gate", route_id="straight", s_m=30.0, dwell_s=0.0)]
    )
    executor = MissionExecutor(
        "m-route",
        routes=routes,
        stations=stations,
        standstill_hold_s=0.2,
        route_control_latency_s=1.0,
    )
    assert executor.route_approach is None

    ego = _Ego(0.0)
    executor.submit(_route_plan("gate"), start_progress_m=0.0, now_s=0.0, ego_state=ego)
    ego = _Ego(0.0)
    executor.update(_feedback(ego, 0.0, 0.1))
    for step in range(1, 600):
        action = executor.update(_feedback(ego, executor.snapshot().speed_mps, 0.1 + 0.1 * step))
        accel = action.throttle * 3.0 - action.brake * 6.0
        speed = max(0.0, executor.snapshot().speed_mps + accel * 0.1)
        ego.x += speed * 0.1
        if executor.is_terminal:
            break

    approach = executor.route_approach
    assert approach is not None
    recorded = approach["legs"] + ([approach["active"]] if approach["active"] else [])
    assert recorded, "路线任务应至少留下一段进站诊断"
    assert recorded[0]["samples"] > 0
