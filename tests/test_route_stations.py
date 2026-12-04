"""路线库与车站技能的纯 Python 测试：不需要 CARLA。"""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from campus_vla.traj.routes import Route, RouteLibrary
from campus_vla.traj.skills import (
    follow_route,
    route_progress,
    should_stop,
    stop_at_station,
)
from campus_vla.traj.stations import Station, StationLibrary
from scripts.run_undergarden_shuttle_bus import ROUTE_ID, _registry_payloads


class _Ego:
    def __init__(self, x: float, y: float, yaw: float = 0.0, speed: float = 0.0) -> None:
        self.x = x
        self.y = y
        self.yaw = yaw
        self.speed_mps = speed


def _straight_route(length_m: float = 100.0, route_id: str = "straight") -> Route:
    return Route(
        route_id=route_id,
        version="2026-12-03",
        points=tuple((float(x), 0.0) for x in range(int(length_m) + 1)),
        source="synthetic",
    )


# ---------------------------------------------------------------- 路线


def test_route_length_projection_and_sampling_roundtrip() -> None:
    route = _straight_route(100.0)
    assert route.length_m == pytest.approx(100.0)

    s_m, lateral = route.project(40.0, 2.0)
    assert s_m == pytest.approx(40.0)
    assert lateral == pytest.approx(2.0)

    x, y, yaw = route.at(40.0)
    assert (x, y) == (pytest.approx(40.0), pytest.approx(0.0))
    assert yaw == pytest.approx(0.0)
    # 把 at() 的结果再投影回去，应回到同一弧长。
    assert route.project(x, y)[0] == pytest.approx(40.0)


def test_route_sample_between_keeps_both_ends() -> None:
    route = _straight_route(100.0)
    section = route.sample_between(10.0, 25.0, spacing_m=5.0)
    assert section[0] == (pytest.approx(10.0), 0.0)
    assert section[-1] == (pytest.approx(25.0), 0.0)
    assert len(section) >= 4
    with pytest.raises(ValueError):
        route.sample_between(30.0, 30.0)


def test_route_validation_and_duplicate_collapse() -> None:
    with pytest.raises(ValueError):
        Route(route_id="a", points=((0.0, 0.0),))
    with pytest.raises(ValueError):
        Route(route_id="", points=((0.0, 0.0), (1.0, 0.0)))
    with pytest.raises(ValueError):
        Route(route_id="a", version="", points=((0.0, 0.0), (1.0, 0.0)))
    with pytest.raises(ValueError):
        Route(route_id="a", points=((0.0, 0.0), (0.0, 0.0)))
    with pytest.raises(ValueError):
        Route(route_id="a", points=((0.0, 0.0), (float("nan"), 0.0)))

    collapsed = Route(route_id="a", points=((0.0, 0.0), (0.0, 0.0), (5.0, 0.0), (5.0, 0.0)))
    assert collapsed.points == ((0.0, 0.0), (5.0, 0.0))
    assert collapsed.length_m == pytest.approx(5.0)


def test_route_serialization_roundtrip() -> None:
    route = _straight_route(30.0, route_id="roundtrip")
    restored = Route.from_dict(route.to_dict())
    assert restored.points == route.points
    assert restored.version == route.version
    assert restored.describe()["length_m"] == pytest.approx(30.0)
    with pytest.raises(ValueError):
        Route.from_dict({"points": [[0.0, 0.0], [1.0, 0.0]]})
    with pytest.raises(ValueError):
        Route.from_dict({"route_id": "x", "points": [[0.0], [1.0, 0.0]]})


def test_route_library_lookup_and_versions() -> None:
    library = RouteLibrary([_straight_route(50.0, "r1"), _straight_route(20.0, "r2")])
    assert library.ids() == ("r1", "r2")
    assert library.get("r1").length_m == pytest.approx(50.0)
    with pytest.raises(KeyError):
        library.get("nope")

    described = library.describe()
    assert described["library_version"]
    assert described["routes"]["r1"]["version"] == "2026-12-03"

    restored = RouteLibrary.from_dict(library.to_dict())
    assert restored.get("r2").length_m == pytest.approx(20.0)


def test_route_library_rejects_duplicates_and_empty() -> None:
    route = _straight_route(10.0, "dup")
    with pytest.raises(ValueError):
        RouteLibrary([route, route])
    with pytest.raises(ValueError):
        RouteLibrary([])


# ---------------------------------------------------------------- 车站


def test_station_locates_by_arc_length_or_projected_xy() -> None:
    route = _straight_route(100.0)
    by_s = Station(station_id="gate", route_id="straight", s_m=40.0)
    assert by_s.resolved_s_m(route) == pytest.approx(40.0)

    by_xy = Station(station_id="gate", route_id="straight", x=40.0, y=1.0)
    assert by_xy.resolved_s_m(route) == pytest.approx(40.0)


def test_station_validation_and_mismatches() -> None:
    route = _straight_route(100.0)
    with pytest.raises(ValueError):
        Station(station_id="both", route_id="straight", s_m=10.0, x=10.0, y=0.0)
    with pytest.raises(ValueError):
        Station(station_id="none", route_id="straight")
    with pytest.raises(ValueError):
        Station(station_id="half", route_id="straight", x=10.0)
    with pytest.raises(ValueError):
        Station(station_id="r", route_id="straight", s_m=10.0, stop_radius_m=0.0)
    with pytest.raises(ValueError):
        Station(station_id="d", route_id="straight", s_m=10.0, dwell_s=-1.0)

    wrong_route = Station(station_id="w", route_id="other", s_m=10.0)
    with pytest.raises(ValueError):
        wrong_route.resolved_s_m(route)

    beyond = Station(station_id="b", route_id="straight", s_m=150.0)
    with pytest.raises(ValueError):
        beyond.resolved_s_m(route)

    far_away = Station(station_id="f", route_id="straight", x=40.0, y=400.0)
    with pytest.raises(ValueError):
        far_away.resolved_s_m(route)


def test_station_library_binds_routes_and_sorts_by_arc_length() -> None:
    route = _straight_route(100.0)
    routes = RouteLibrary([route])
    library = StationLibrary(
        [
            Station(station_id="c", route_id="straight", s_m=70.0),
            Station(station_id="a", route_id="straight", s_m=10.0),
            Station(station_id="b", route_id="straight", s_m=40.0),
        ],
        routes,
    )
    assert library.ids() == ("a", "b", "c")
    assert [station.station_id for station in library.for_route("straight")] == ["a", "b", "c"]
    assert library.get("b").s_m == pytest.approx(40.0)
    with pytest.raises(KeyError):
        library.get("missing")


def test_station_library_checks_route_and_verification_policy() -> None:
    routes = RouteLibrary([_straight_route(100.0)])
    with pytest.raises(ValueError):
        StationLibrary([Station(station_id="x", route_id="nope", s_m=1.0)], routes)

    unverified = Station(station_id="u", route_id="straight", s_m=5.0, verified=False)
    lenient = StationLibrary([unverified], routes)
    assert lenient.get("u").station_id == "u"

    strict = StationLibrary([unverified], routes, require_verified=True)
    with pytest.raises(ValueError):
        strict.get("u")
    # 严格模式也必须能通过 JSON 往返保留。
    restored = StationLibrary.from_dict(strict.to_dict(), routes)
    assert restored.require_verified is True


# ---------------------------------------------------------------- 进度


def test_progress_is_arc_length_and_relative_to_target() -> None:
    route = _straight_route(100.0)
    progress = route_progress(route, 25.0, 1.0)
    assert progress.s_m == pytest.approx(25.0)
    assert progress.lateral_m == pytest.approx(1.0)
    assert progress.remaining_m == pytest.approx(75.0)
    assert progress.ratio == pytest.approx(0.25)
    assert progress.to_dict()["route_id"] == "straight"

    to_station = route_progress(route, 25.0, 0.0, station_s_m=40.0)
    assert to_station.remaining_m == pytest.approx(15.0)
    # 车辆倒着走时进度也按投影给出更小的值，不在这里做单调性判断。
    back = route_progress(route, 10.0, 0.0)
    assert back.s_m < progress.s_m
    with pytest.raises(ValueError):
        route_progress(route, 0.0, 0.0, station_s_m=500.0)


# ---------------------------------------------------------------- 技能


def test_follow_route_starts_at_ego_and_keeps_route_identity() -> None:
    route = _straight_route(100.0, "loop")
    plan = follow_route(route, _Ego(20.0, 0.0))
    assert plan.command == "follow_route"
    assert plan.route_id == "loop"
    assert plan.route_version == "2026-12-03"
    assert plan.trajectory.length_m == pytest.approx(80.0)
    assert plan.trajectory.start.x == pytest.approx(20.0)
    payload = plan.to_dict()
    assert payload["trajectory"]["schema_version"] == 1
    assert payload["station"] is None


def test_stop_at_station_trims_to_station_and_ends_at_zero_speed() -> None:
    route = _straight_route(100.0)
    station = Station(station_id="gate", route_id="straight", s_m=80.0, dwell_s=10.0)
    plan = stop_at_station(route, station, _Ego(0.0, 0.0))

    assert plan.command == "stop_at_station"
    assert plan.station_s_m == pytest.approx(80.0)
    assert plan.trajectory.length_m == pytest.approx(80.0)
    assert plan.trajectory.end.v_mps == 0.0

    # 到站曲线不得突破 v = sqrt(2 a (s_end - s))。
    decel = 2.0
    for point in plan.trajectory.points:
        allowed = math.sqrt(2.0 * decel * max(0.0, 80.0 - point.s_m))
        assert point.v_mps <= allowed + 1e-9


def test_stop_at_station_decelerates_before_arrival() -> None:
    route = _straight_route(100.0)
    station = Station(station_id="gate", route_id="straight", s_m=80.0)
    plan = stop_at_station(route, station, _Ego(0.0, 0.0))

    at_40 = plan.trajectory.at(40.0).v_mps
    at_70 = plan.trajectory.at(70.0).v_mps
    at_79 = plan.trajectory.at(79.0).v_mps
    assert at_40 > at_70 > at_79
    # 距终点 1 m 时，按 2 m/s² 的到站曲线应为 sqrt(2·2·1)=2 m/s。
    assert at_79 == pytest.approx(2.0, abs=1e-6)


def test_stop_at_station_rejects_station_behind_or_too_close() -> None:
    route = _straight_route(100.0)
    with pytest.raises(ValueError):
        stop_at_station(
            route,
            Station(station_id="behind", route_id="straight", s_m=10.0),
            _Ego(50.0, 0.0),
        )
    with pytest.raises(ValueError):
        stop_at_station(
            route,
            Station(station_id="close", route_id="straight", s_m=10.2),
            _Ego(10.0, 0.0),
        )


def test_should_stop_needs_radius_and_standstill() -> None:
    route = _straight_route(100.0)
    station = Station(station_id="gate", route_id="straight", s_m=80.0, stop_radius_m=5.0)

    far = route_progress(route, 60.0, 0.0, station_s_m=80.0)
    decision = should_stop(station, far, speed_mps=3.0)
    assert decision.should_stop is False and decision.reason == "en_route"

    inside_but_moving = route_progress(route, 78.0, 0.0, station_s_m=80.0)
    decision = should_stop(station, inside_but_moving, speed_mps=2.0)
    assert decision.should_stop is False and decision.reason == "approach_too_fast"

    inside_and_still = should_stop(station, inside_but_moving, speed_mps=0.05)
    assert inside_and_still.should_stop is True
    assert inside_and_still.reason == "at_station"
    assert inside_and_still.distance_m == pytest.approx(2.0)


def test_undergarden_registry_export_uses_one_route_geometry_and_arc_lengths():
    def waypoint(x):
        return SimpleNamespace(
            transform=SimpleNamespace(location=SimpleNamespace(x=float(x), y=0.0))
        )

    start = waypoint(0)
    first = waypoint(10)
    second = waypoint(20)
    legs = [
        ("first", first, [(start, None), (waypoint(5), None), (first, None)]),
        ("second", second, [(first, None), (waypoint(15), None), (second, None)]),
    ]
    route_data, station_data, mission = _registry_payloads(start, legs)
    routes = RouteLibrary.from_dict(route_data)
    stations = StationLibrary.from_dict(station_data, routes)

    assert routes.get(ROUTE_ID).length_m == pytest.approx(20.0)
    assert stations.get("first").resolved_s_m(routes.get(ROUTE_ID)) == pytest.approx(10.0)
    assert stations.get("second").resolved_s_m(routes.get(ROUTE_ID)) == pytest.approx(20.0)
    assert station_data["require_verified"] is False
    assert [skill["station_id"] for skill in mission["skills"]] == ["first", "second"]

    _, verified_stations, _ = _registry_payloads(start, legs, verified=True)
    verified = StationLibrary.from_dict(verified_stations, routes)
    assert verified.require_verified is True
    assert verified.get("first").verified is True
