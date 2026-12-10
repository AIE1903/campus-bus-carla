"""任务层路线/车站技能：计划解析与运行时状态机的纯 Python 测试。"""

from __future__ import annotations

import json
import math

import pytest

from campus_vla.mission.route_skills import (
    RouteSkillController,
    RouteSkillError,
    RouteSkillSequence,
    resolve_spec,
)
from campus_vla.mission.schema import (
    DEFAULT_STATION_DWELL_S,
    DEFAULT_STATION_STOP_RADIUS_M,
    MissionPlanParser,
    PlanParseError,
    ROUTE_SKILLS,
)
from campus_vla.traj import Route, RouteLibrary, Station, StationLibrary


class _Ego:
    def __init__(self, x: float, y: float = 0.0, yaw: float = 0.0) -> None:
        self.x = x
        self.y = y
        self.yaw = yaw


class _Skill:
    """最小技能替身：只需要 name 与几个可选字段。"""

    def __init__(self, name: str, **fields) -> None:
        self.name = name
        for key, value in fields.items():
            setattr(self, key, value)


def _route(length_m: float = 100.0, route_id: str = "straight") -> Route:
    return Route(
        route_id=route_id,
        version="2026-12-04",
        points=tuple((float(x), 0.0) for x in range(int(length_m) + 1)),
        source="synthetic",
    )


def _libs(stations=()) -> tuple:
    route = _route()
    routes = RouteLibrary([route])
    if not stations:
        # StationLibrary 不允许空库；只要有路线就能跑 follow_route。
        return routes, None, route
    return routes, StationLibrary(list(stations), routes), route


def _plan(name: str, **fields) -> str:
    payload = {"version": 1, "skills": [{"name": name, **fields}]}
    import json

    return json.dumps(payload)


def _drive(controller, ego, *, dt: float = 0.05, max_steps: int = 4000):
    """简单运动学闭环：按动作积分速度与前向位移，直到技能结束。"""
    speed = 0.0
    now = 0.0
    status = None
    for _ in range(max_steps):
        action, status = controller.step(ego, speed_mps=speed, now_s=now)
        accel = action.throttle * 3.0 - action.brake * 6.0
        speed = max(0.0, speed + accel * dt)
        ego.x += speed * dt
        now += dt
        if status.state == "done":
            return status, now, speed
    raise AssertionError("技能在 %d 步内没有结束，最后状态 %s" % (max_steps, status))


# ---------------------------------------------------------------- 计划解析


def test_parser_accepts_route_skills() -> None:
    parser = MissionPlanParser()

    follow = parser.parse(_plan("follow_route", route_id="loop_a")).skills[0]
    assert follow.name == "follow_route"
    assert follow.route_id == "loop_a"
    assert follow.distance_m is None

    station = parser.parse(_plan("stop_at_station", station_id="gate")).skills[0]
    assert station.name == "stop_at_station"
    assert station.station_id == "gate"
    assert station.dwell_s == pytest.approx(DEFAULT_STATION_DWELL_S)
    assert station.stop_radius_m == pytest.approx(DEFAULT_STATION_STOP_RADIUS_M)
    assert station.as_dict()["station_id"] == "gate"


def test_parser_station_overrides_and_as_dict() -> None:
    parser = MissionPlanParser()
    skill = parser.parse(
        _plan("stop_at_station", station_id="gate", dwell_s=0, stop_radius_m=3.5)
    ).skills[0]
    assert skill.dwell_s == pytest.approx(0.0)
    assert skill.stop_radius_m == pytest.approx(3.5)
    payload = skill.as_dict()
    assert payload == {
        "name": "stop_at_station",
        "station_id": "gate",
        "dwell_s": 0.0,
        "stop_radius_m": 3.5,
    }


@pytest.mark.parametrize(
    "payload, code",
    [
        (_plan("follow_route"), "bad_route"),
        (_plan("follow_route", route_id="   "), "bad_route"),
        (_plan("stop_at_station"), "bad_station"),
        (_plan("stop_at_station", station_id=""), "bad_station"),
        (_plan("stop_at_station", station_id="g", dwell_s=-1), "bad_dwell"),
        (_plan("stop_at_station", station_id="g", stop_radius_m=0), "bad_stop_radius"),
        (_plan("follow_route", route_id="r", distance_m=10), "unknown_field"),
    ],
)
def test_parser_rejects_bad_route_skills(payload: str, code: str) -> None:
    with pytest.raises(PlanParseError) as excinfo:
        MissionPlanParser().parse(payload)
    assert excinfo.value.code == code


def test_parser_keeps_old_skills_unchanged() -> None:
    parser = MissionPlanParser()
    assert parser.parse(_plan("go_forward", distance_m=50)).skills[0].distance_m == 50.0
    stop = parser.parse(_plan("stop")).skills[0]
    assert stop.name == "stop" and stop.as_dict() == {"name": "stop"}
    assert ROUTE_SKILLS == ("follow_route", "stop_at_station")


# ---------------------------------------------------------------- 解析到具体路线


def test_resolve_spec_finds_route_and_station() -> None:
    routes, stations, _ = _libs(
        [Station(station_id="gate", route_id="straight", s_m=80.0, dwell_s=7.0)]
    )
    spec = resolve_spec(_Skill("follow_route", route_id="straight"), routes, stations)
    assert spec.kind == "follow_route" and spec.route.route_id == "straight"

    station_spec = resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, stations)
    assert station_spec.kind == "stop_at_station"
    assert station_spec.station_s_m == pytest.approx(80.0)
    assert station_spec.dwell_s == pytest.approx(7.0)


def test_resolve_spec_reports_missing_ids_with_available_ones() -> None:
    routes, stations, _ = _libs([Station(station_id="gate", route_id="straight", s_m=10.0)])

    with pytest.raises(RouteSkillError) as excinfo:
        resolve_spec(_Skill("follow_route", route_id="nope"), routes, stations)
    assert "nope" in str(excinfo.value) and "straight" in str(excinfo.value)

    with pytest.raises(RouteSkillError):
        resolve_spec(_Skill("stop_at_station", station_id="missing"), routes, stations)
    with pytest.raises(RouteSkillError):
        # 没有注入站点库时不允许「随便找一个站」
        resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, None)
    with pytest.raises(RouteSkillError):
        resolve_spec(_Skill("go_forward", distance_m=10.0), routes, stations)


# ---------------------------------------------------------------- 状态机


def test_controller_drives_arrives_dwells_and_finishes() -> None:
    routes, stations, _ = _libs(
        [Station(station_id="gate", route_id="straight", s_m=60.0, dwell_s=2.0)]
    )
    spec = resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, stations)
    controller = RouteSkillController(spec)
    ego = _Ego(0.0)
    controller.start(ego)

    status, elapsed, speed = _drive(controller, ego)
    assert status.state == "done"
    # 到站 + 停留 2 s：总时长应明显大于纯行驶时间，且末速为 0。
    assert elapsed > 2.0
    assert speed == 0.0
    assert ego.x == pytest.approx(60.0, abs=spec.stop_radius_m)


def test_controller_enters_dwelling_then_done_after_dwell() -> None:
    routes, stations, _ = _libs(
        [Station(station_id="gate", route_id="straight", s_m=30.0, dwell_s=1.5)]
    )
    spec = resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, stations)
    controller = RouteSkillController(spec)
    ego = _Ego(0.0)
    controller.start(ego)

    dt, speed, now = 0.05, 0.0, 0.0
    saw_dwelling = False
    saw_done = False
    for _ in range(4000):
        action, status = controller.step(ego, speed_mps=speed, now_s=now)
        if status.state == "dwelling":
            saw_dwelling = True
            assert action.brake == pytest.approx(1.0)
            assert status.dwell_left_s > 0.0
        if status.state == "done":
            saw_done = True
            break
        accel = action.throttle * 3.0 - action.brake * 6.0
        speed = max(0.0, speed + accel * dt)
        ego.x += speed * dt
        now += dt

    assert saw_dwelling and saw_done
    # 停稳位置在判定半径内，不要求正好落在站点弧长上。
    assert status.distance_to_goal_m <= 5.0


def test_controller_follow_route_ends_at_route_end_without_dwell() -> None:
    routes, stations, _ = _libs()
    spec = resolve_spec(_Skill("follow_route", route_id="straight"), routes, stations)
    controller = RouteSkillController(spec)
    ego = _Ego(10.0)
    controller.start(ego)

    status, _, _ = _drive(controller, ego)
    assert status.state == "done"
    assert status.target == "route:straight"
    assert ego.x == pytest.approx(100.0, abs=1.0)


def test_controller_rejects_station_behind_ego() -> None:
    routes, stations, _ = _libs(
        [Station(station_id="gate", route_id="straight", s_m=10.0)]
    )
    spec = resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, stations)
    controller = RouteSkillController(spec)
    with pytest.raises(RouteSkillError):
        controller.start(_Ego(60.0))


def test_step_before_start_is_an_error() -> None:
    routes, stations, _ = _libs()
    spec = resolve_spec(_Skill("follow_route", route_id="straight"), routes, stations)
    controller = RouteSkillController(spec)
    with pytest.raises(RouteSkillError):
        controller.step(_Ego(0.0), speed_mps=0.0, now_s=0.0)


def test_status_dict_is_recordable() -> None:
    routes, stations, _ = _libs(
        [Station(station_id="gate", route_id="straight", s_m=20.0)]
    )
    spec = resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, stations)
    controller = RouteSkillController(spec)
    ego = _Ego(0.0)
    controller.start(ego)
    _, status = controller.step(ego, speed_mps=0.0, now_s=0.0)
    payload = status.to_dict()
    assert set(payload) == {
        "state",
        "target",
        "progress_m",
        "distance_to_goal_m",
        "dwell_left_s",
        "leg_index",
    }
    assert payload["target"] == "station:gate"


# ---------------------------------------------------------------- 串联：dwell 后起步


def test_sequence_resumes_after_dwell() -> None:
    routes, stations, _ = _libs(
        [Station(station_id="gate", route_id="straight", s_m=40.0, dwell_s=1.0)]
    )
    specs = [
        resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, stations),
        resolve_spec(_Skill("follow_route", route_id="straight"), routes, stations),
    ]
    sequence = RouteSkillSequence(specs)
    ego = _Ego(0.0)

    dt, speed, now = 0.05, 0.0, 0.0
    saw_second_leg_driving = False
    for _ in range(6000):
        action, status = sequence.step(ego, speed_mps=speed, now_s=now)
        if sequence.current_index == 1 and status.state in ("driving", "arriving"):
            saw_second_leg_driving = True
        if sequence.finished:
            break
        accel = action.throttle * 3.0 - action.brake * 6.0
        speed = max(0.0, speed + accel * dt)
        ego.x += speed * dt
        now += dt

    assert sequence.finished
    assert saw_second_leg_driving, "停留结束后应重新起步进入第二段"
    assert ego.x == pytest.approx(100.0, abs=1.5)
    history = sequence.history()
    assert len(history) == 2
    assert history[0]["target"] == "station:gate"
    assert history[1]["target"] == "route:straight"
def test_actions_carry_record_fields() -> None:
    """动作要带上记录层需要的进度字段，recorder 才能直接写 frames.jsonl。"""
    routes, stations, _ = _libs(
        [Station(station_id="gate", route_id="straight", s_m=20.0)]
    )
    spec = resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, stations)
    controller = RouteSkillController(spec)
    ego = _Ego(0.0)
    controller.start(ego)
    action, status = controller.step(ego, speed_mps=0.0, now_s=0.0)

    assert action.meta["route_progress_m"] == pytest.approx(0.0, abs=1e-6)
    assert action.meta["station_remaining_m"] == pytest.approx(20.0, abs=1e-6)
    assert action.meta["skill_state"] == status.state
    assert action.meta["skill_target"] == "station:gate"

    follow_routes, _, _ = _libs()
    follow_spec = resolve_spec(
        _Skill("follow_route", route_id="straight"), follow_routes, None
    )
    follow_controller = RouteSkillController(follow_spec)
    follow_controller.start(_Ego(10.0))
    action, _ = follow_controller.step(_Ego(10.0), speed_mps=0.0, now_s=0.0)
    # 跟路线时没有站点，字段存在但为 None，便于下游按列读取。
    assert action.meta["station_remaining_m"] is None
    assert action.meta["skill_target"] == "route:straight"


def test_parser_accepts_ordered_route_sequence_but_not_mixed_sequence() -> None:
    payload = json.dumps({
        "version": 1,
        "skills": [
            {"name": "stop_at_station", "station_id": "gate"},
            {"name": "follow_route", "route_id": "straight"},
        ],
    })
    parsed = MissionPlanParser().parse(payload)
    assert [skill.name for skill in parsed.skills] == ["stop_at_station", "follow_route"]

    mixed = json.dumps({
        "version": 1,
        "skills": [
            {"name": "go_forward", "distance_m": 10.0},
            {"name": "follow_route", "route_id": "straight"},
        ],
    })
    with pytest.raises(PlanParseError) as excinfo:
        MissionPlanParser().parse(mixed)
    assert excinfo.value.code == "multiple_skills"


def test_terminal_braking_accounts_for_control_latency() -> None:
    routes, stations, _ = _libs()
    spec = resolve_spec(_Skill("follow_route", route_id="straight"), routes, stations)
    actions = []
    for latency_s in (0.0, 1.0):
        controller = RouteSkillController(spec, control_latency_s=latency_s)
        controller.start(_Ego(0.0))
        action, _ = controller.step(_Ego(95.0), speed_mps=3.0, now_s=1.0)
        actions.append(action)

    baseline, guarded = actions
    assert baseline.intent == "CRUISE" and baseline.throttle > 0.0
    assert guarded.intent == "BRAKE" and guarded.throttle == 0.0
    assert guarded.brake > 0.0
    assert guarded.meta["route_control_latency_s"] == pytest.approx(1.0)


def test_latency_guard_still_creeps_from_standstill_outside_terminal_radius() -> None:
    routes, stations, _ = _libs()
    spec = resolve_spec(_Skill("follow_route", route_id="straight"), routes, stations)
    controller = RouteSkillController(spec, control_latency_s=1.0)
    controller.start(_Ego(0.0))

    action, status = controller.step(_Ego(99.4), speed_mps=0.0, now_s=1.0)
    assert status.state == "driving"
    assert status.distance_to_goal_m == pytest.approx(0.6)
    assert action.intent == "CRUISE" and action.throttle > 0.0
    assert action.brake == 0.0

    with pytest.raises(ValueError, match="control_latency_s"):
        RouteSkillController(spec, control_latency_s=-0.1)


def test_projection_at_endpoint_does_not_count_overshoot_as_arrival() -> None:
    routes, stations, _ = _libs(
        [Station(station_id="gate", route_id="straight", s_m=20.0)]
    )
    spec = resolve_spec(_Skill("stop_at_station", station_id="gate"), routes, stations)
    controller = RouteSkillController(spec)
    controller.start(_Ego(0.0))

    with pytest.raises(RouteSkillError, match="冲过目标"):
        controller.step(_Ego(30.0), speed_mps=0.0, now_s=1.0)


def test_controller_rejects_far_route_start_instead_of_snapping() -> None:
    routes, _, _ = _libs()
    spec = resolve_spec(_Skill("follow_route", route_id="straight"), routes, None)
    controller = RouteSkillController(spec, max_snap_m=5.0)
    with pytest.raises(RouteSkillError, match="超过最大吸附距离"):
        controller.start(_Ego(0.0, 20.0))
