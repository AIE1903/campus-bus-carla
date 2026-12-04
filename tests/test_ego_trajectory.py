"""自车轨迹的纯 Python 测试：几何、类型校验、路线生成与纯追踪跟随。

不需要 CARLA、GPU 或模型；全部输入都是合成几何，结论可复算。
"""

from __future__ import annotations

import math

import pytest

from campus_vla.traj import (
    EgoTrajectory,
    PurePursuitFollower,
    RouteTrajectoryGenerator,
    TrajectoryPoint,
)
from campus_vla.traj import geometry


class _Ego:
    """最小的位姿对象：只带 trajectory 模块需要的字段。"""

    def __init__(self, x: float, y: float, yaw: float = 0.0, speed: float = 0.0) -> None:
        self.x = x
        self.y = y
        self.yaw = yaw
        self.speed_mps = speed


def _straight_route(length_m: float, step_m: float = 1.0, y: float = 0.0):
    count = int(round(length_m / step_m))
    return [(index * step_m, y) for index in range(count + 1)]


def _arc_route(
    start: tuple[float, float],
    yaw_deg: float,
    radius_m: float,
    turn_deg: float,
    step_deg: float = 2.0,
):
    """从 ``start`` 以 ``yaw_deg`` 出发、半径 ``radius_m`` 的圆弧折线。

    ``turn_deg > 0`` 为右转（CARLA 里 yaw 增大），``< 0`` 为左转。
    这样调用方可以直接用「起点位姿 + 转弯角」构造，不必再记圆心与角度偏移。
    """
    x0, y0 = start
    theta0 = math.radians(yaw_deg)
    right_turn = turn_deg >= 0
    if right_turn:
        center = (
            x0 + radius_m * math.cos(theta0 + math.pi / 2),
            y0 + radius_m * math.sin(theta0 + math.pi / 2),
        )
        alpha0 = theta0 - math.pi / 2
    else:
        center = (
            x0 + radius_m * math.cos(theta0 - math.pi / 2),
            y0 + radius_m * math.sin(theta0 - math.pi / 2),
        )
        alpha0 = theta0 + math.pi / 2

    steps = max(1, int(round(abs(turn_deg) / step_deg)))
    total = math.radians(abs(turn_deg))
    points = []
    for index in range(steps + 1):
        phi = total * index / steps
        alpha = alpha0 + phi if right_turn else alpha0 - phi
        points.append(
            (center[0] + radius_m * math.cos(alpha), center[1] + radius_m * math.sin(alpha))
        )
    return points


# ---------------------------------------------------------------- 几何


def test_cumulative_s_and_projection_lateral_sign() -> None:
    points = [(0.0, 0.0), (10.0, 0.0), (30.0, 0.0)]
    cumulative = geometry.cumulative_s(points)
    assert cumulative == [0.0, 10.0, 30.0]

    s_m, lateral_m, index = geometry.project(points, 5.0, 2.0, cumulative)
    assert s_m == pytest.approx(5.0)
    # 沿 +x 行进时 +y 在右侧，所以横向偏移为正。
    assert lateral_m == pytest.approx(2.0)
    assert index == 0

    s_m, lateral_m, _ = geometry.project(points, 25.0, -1.5, cumulative)
    assert s_m == pytest.approx(25.0)
    assert lateral_m == pytest.approx(-1.5)


def test_projection_clamps_beyond_ends() -> None:
    points = [(0.0, 0.0), (10.0, 0.0)]
    cumulative = geometry.cumulative_s(points)
    s_behind, lateral_behind, _ = geometry.project(points, -5.0, 3.0, cumulative)
    assert s_behind == pytest.approx(0.0)
    assert lateral_behind == pytest.approx(3.0)

    s_ahead, _, _ = geometry.project(points, 99.0, 0.0, cumulative)
    assert s_ahead == pytest.approx(10.0)


def test_resample_hits_spacing_and_includes_endpoint() -> None:
    points = [(0.0, 0.0), (10.0, 0.0)]
    samples = geometry.resample_from(points, 0.0, 3.0)
    assert [round(item[0], 6) for item in samples] == [0.0, 3.0, 6.0, 9.0, 10.0]
    assert samples[-1][1][0] == pytest.approx(10.0)
    assert all(item[2] == pytest.approx(0.0) for item in samples)


def test_heading_and_yaw_interpolation_wrap_at_180() -> None:
    assert geometry.heading_deg((0.0, 0.0), (1.0, 0.0)) == pytest.approx(0.0)
    assert geometry.heading_deg((0.0, 0.0), (0.0, 1.0)) == pytest.approx(90.0)
    assert abs(geometry.wrap_deg(190.0)) == pytest.approx(170.0)
    # 170° → -170° 的中点应落在 ±180°，不能穿过 0°。
    midpoint = geometry.interpolate_yaw_deg(170.0, -170.0, 0.5)
    assert abs(abs(midpoint) - 180.0) < 1e-9


# ---------------------------------------------------------------- 类型


def test_trajectory_rejects_invalid_points() -> None:
    good = [TrajectoryPoint(0.0, 0.0, 0.0, 0.0, 5.0), TrajectoryPoint(1.0, 1.0, 0.0, 0.0, 5.0)]
    with pytest.raises(ValueError):
        EgoTrajectory(points=(good[0],))
    with pytest.raises(ValueError):
        EgoTrajectory(points=(good[0], TrajectoryPoint(0.0, 2.0, 0.0, 0.0, 5.0)))
    with pytest.raises(ValueError):
        EgoTrajectory(points=(good[0], TrajectoryPoint(9.0, 2.0, 0.0, 0.0, 5.0)))
    with pytest.raises(ValueError):
        TrajectoryPoint(0.0, float("nan"), 0.0, 0.0, 1.0)
    with pytest.raises(ValueError):
        TrajectoryPoint(-1.0, 0.0, 0.0, 0.0, 1.0)
    with pytest.raises(ValueError):
        TrajectoryPoint(0.0, 0.0, 0.0, 0.0, -1.0)
    with pytest.raises(ValueError):
        EgoTrajectory(points=(good[0], good[1]), source="")


def test_trajectory_interpolates_speed_and_yaw() -> None:
    trajectory = EgoTrajectory(
        points=(
            TrajectoryPoint(0.0, 0.0, 0.0, 170.0, 2.0),
            TrajectoryPoint(10.0, 10.0, 0.0, -170.0, 6.0),
        ),
        max_gap_m=12.0,
    )
    middle = trajectory.at(5.0)
    assert middle.v_mps == pytest.approx(4.0)
    assert abs(abs(middle.yaw_deg) - 180.0) < 1e-9
    assert trajectory.at(-3.0).s_m == pytest.approx(0.0)
    assert trajectory.at(999.0).s_m == pytest.approx(10.0)
    assert trajectory.duration_s() == pytest.approx(10.0 / 4.0)


def test_trajectory_round_trip_and_schema_guard() -> None:
    trajectory = RouteTrajectoryGenerator().generate(_straight_route(10.0, 1.0), _Ego(0.0, 0.0))
    restored = EgoTrajectory.from_dict(trajectory.to_dict())
    assert restored.points == trajectory.points
    assert restored.source == trajectory.source
    assert restored.config_version == trajectory.config_version

    payload = trajectory.to_dict()
    payload["schema_version"] = 999
    with pytest.raises(ValueError):
        EgoTrajectory.from_dict(payload)


def test_trajectory_from_dict_rejects_bad_field_types() -> None:
    payload = {
        "points": [
            {"s_m": 0.0, "x": 0.0, "y": 0.0, "yaw_deg": 0.0, "v_mps": 1.0},
            {"s_m": 1.0, "x": 1.0, "y": 0.0, "yaw_deg": 0.0, "v_mps": 1.0},
        ]
    }
    assert len(EgoTrajectory.from_dict(payload).points) == 2

    broken = {
        "points": [
            {"s_m": "0", "x": 0.0, "y": 0.0, "yaw_deg": 0.0, "v_mps": 1.0},
            {"s_m": 1.0, "x": 1.0, "y": 0.0, "yaw_deg": 0.0, "v_mps": 1.0},
        ]
    }
    with pytest.raises(ValueError):
        EgoTrajectory.from_dict(broken)

    missing = {"points": [{"s_m": 0.0, "x": 0.0, "y": 0.0, "yaw_deg": 0.0}]}
    with pytest.raises(ValueError):
        EgoTrajectory.from_dict(missing)


# ---------------------------------------------------------------- 生成器


def test_generator_trims_behind_ego_and_keeps_spacing() -> None:
    generator = RouteTrajectoryGenerator(spacing_m=1.0, cruise_speed_mps=8.0)
    trajectory = generator.generate(_straight_route(100.0), _Ego(10.0, 0.0))

    assert trajectory.start.x == pytest.approx(10.0)
    assert trajectory.length_m == pytest.approx(90.0)
    assert trajectory.source == "route_trajectory"
    assert trajectory.end.x == pytest.approx(100.0)
    steps = [
        trajectory.points[i + 1].s_m - trajectory.points[i].s_m
        for i in range(len(trajectory.points) - 1)
    ]
    assert max(steps) <= 5.0
    # 直线段不触发曲率限速。
    assert all(point.v_mps == pytest.approx(8.0) for point in trajectory.points)


def test_generator_caps_speed_by_curvature() -> None:
    # R=20 的圆：k=0.05，a_lat=2.5 → v = sqrt(50) ≈ 7.071
    route = _arc_route((0.0, 0.0), 0.0, 20.0, 90.0)
    trajectory = RouteTrajectoryGenerator(
        cruise_speed_mps=8.0, max_lat_accel_mps2=2.5, min_speed_mps=1.0
    ).generate(route, _Ego(route[0][0], route[0][1], yaw=0.0))

    speeds = [point.v_mps for point in trajectory.points]
    assert max(speeds) == pytest.approx(math.sqrt(50.0), abs=0.2)
    assert max(speeds) < 8.0


def test_generator_decelerates_before_curve() -> None:
    straight = _straight_route(40.0, 0.5)
    arc = _arc_route((40.0, 0.0), 0.0, 8.0, 90.0)
    trajectory = RouteTrajectoryGenerator(
        cruise_speed_mps=8.0, max_lat_accel_mps2=2.5, max_decel_mps2=2.0
    ).generate(straight + arc, _Ego(0.0, 0.0))

    at_start = trajectory.at(4.0).v_mps
    at_curve = trajectory.at(44.0).v_mps
    assert at_curve < at_start
    assert at_curve < 5.0
    # 弯前必须已经降速，不能到弯里才刹。
    assert trajectory.at(36.0).v_mps < at_start


def test_generator_is_deterministic() -> None:
    generator = RouteTrajectoryGenerator()
    route = _straight_route(20.0) + _arc_route((20.0, 0.0), 0.0, 10.0, 60.0)
    first = generator.generate(route, _Ego(5.0, 0.0))
    second = generator.generate(route, _Ego(5.0, 0.0))
    assert first.points == second.points
    assert first.config_version == second.config_version


def test_generator_rejects_short_or_degenerate_routes() -> None:
    generator = RouteTrajectoryGenerator(spacing_m=1.0)
    with pytest.raises(ValueError):
        generator.generate([(0.0, 0.0), (0.0, 0.0)], _Ego(0.0, 0.0))
    with pytest.raises(ValueError):
        generator.generate([(0.0, 0.0), (0.5, 0.0)], _Ego(0.0, 0.0))
    with pytest.raises(ValueError):
        RouteTrajectoryGenerator(spacing_m=0.0)


def test_generator_accepts_dict_and_object_poses() -> None:
    route = _straight_route(20.0)
    from_dict = RouteTrajectoryGenerator().generate(route, {"x": 2.0, "y": 0.0, "yaw": 0.0})
    from_object = RouteTrajectoryGenerator().generate(route, _Ego(2.0, 0.0))
    assert from_dict.points == from_object.points
    assert from_dict.start.x == pytest.approx(2.0)


# ---------------------------------------------------------------- 跟随器


def test_follower_drives_straight_when_on_path() -> None:
    trajectory = RouteTrajectoryGenerator().generate(_straight_route(60.0), _Ego(0.0, 0.0))
    follower = PurePursuitFollower()
    action = follower.compute(trajectory, _Ego(5.0, 0.0, speed=2.0))

    assert action.steer == pytest.approx(0.0, abs=1e-6)
    assert action.throttle > 0.0
    assert action.brake == 0.0
    assert action.intent == "CRUISE"
    assert action.meta["s_m"] == pytest.approx(5.0)
    assert action.meta["lateral_m"] == pytest.approx(0.0, abs=1e-6)


def test_follower_steers_left_to_rejoin_when_right_of_path() -> None:
    trajectory = RouteTrajectoryGenerator().generate(_straight_route(60.0), _Ego(0.0, 0.0))
    action = PurePursuitFollower().compute(trajectory, _Ego(5.0, 1.0, speed=3.0))
    # 车在路线右侧，要往左打；Action.steer 正 = 右，所以这里必须为负。
    assert action.steer < 0.0
    assert action.meta["lateral_m"] == pytest.approx(1.0, abs=1e-6)


def test_follower_steers_right_on_right_turn() -> None:
    # 从原点沿 +x 出发、半径 20 的右转圆弧。
    route = _arc_route((0.0, 0.0), 0.0, 20.0, 60.0)
    trajectory = RouteTrajectoryGenerator().generate(route, _Ego(0.0, 0.0, yaw=0.0))
    action = PurePursuitFollower().compute(trajectory, _Ego(0.0, 0.0, yaw=0.0, speed=3.0))
    assert action.steer > 0.0


def test_follower_steers_harder_on_tighter_radius() -> None:
    def steer_for(radius_m: float) -> float:
        route = _arc_route((0.0, 0.0), 0.0, radius_m, -60.0)
        trajectory = RouteTrajectoryGenerator().generate(
            route, _Ego(route[0][0], route[0][1], yaw=0.0)
        )
        action = PurePursuitFollower().compute(
            trajectory, _Ego(route[0][0], route[0][1], yaw=0.0, speed=3.0)
        )
        return action.steer

    wide, tight = steer_for(30.0), steer_for(12.0)
    assert wide < 0.0 and tight < 0.0
    assert abs(tight) > abs(wide)


def test_follower_stops_when_trajectory_speed_is_zero() -> None:
    trajectory = EgoTrajectory(
        points=(
            TrajectoryPoint(0.0, 0.0, 0.0, 0.0, 0.0),
            TrajectoryPoint(10.0, 10.0, 0.0, 0.0, 0.0),
        ),
        max_gap_m=12.0,
    )
    action = PurePursuitFollower().compute(trajectory, _Ego(0.0, 0.0, speed=1.0))
    assert action.throttle == 0.0
    assert action.brake == 1.0
    assert action.intent == "STOP"


def test_follower_brakes_when_overspeeding() -> None:
    trajectory = RouteTrajectoryGenerator(cruise_speed_mps=4.0).generate(
        _straight_route(60.0), _Ego(0.0, 0.0)
    )
    action = PurePursuitFollower().compute(trajectory, _Ego(5.0, 0.0), current_speed_mps=9.0)
    assert action.throttle == 0.0
    assert action.brake > 0.0
    assert action.intent == "BRAKE"


def test_follower_lookahead_grows_with_speed_and_is_bounded() -> None:
    follower = PurePursuitFollower(
        lookahead_m=8.0, speed_lookahead_s=0.6, min_lookahead_m=4.0, max_lookahead_m=20.0
    )
    assert follower.effective_lookahead(0.0) == pytest.approx(8.0)
    assert follower.effective_lookahead(10.0) == pytest.approx(14.0)
    assert follower.effective_lookahead(100.0) == pytest.approx(20.0)


def test_follower_rejects_bad_parameters() -> None:
    with pytest.raises(ValueError):
        PurePursuitFollower(lookahead_m=0.0)
    with pytest.raises(ValueError):
        PurePursuitFollower(min_lookahead_m=10.0, max_lookahead_m=5.0)


def test_follower_metadata_is_traceable() -> None:
    generator = RouteTrajectoryGenerator(config_version="route-traj-test")
    trajectory = generator.generate(_straight_route(40.0), _Ego(0.0, 0.0))
    follower = PurePursuitFollower(config_version="follow-test")
    action = follower.compute(trajectory, _Ego(1.0, 0.0, speed=1.0))

    assert action.meta["trajectory_config_version"] == "route-traj-test"
    assert action.meta["follower_config_version"] == "follow-test"
    assert action.meta["trajectory_source"] == "route_trajectory"
    assert action.meta["target_s_m"] >= action.meta["s_m"]
    assert action.meta["distance_to_end_m"] == pytest.approx(39.0)
    assert generator.describe()["config_version"] == "route-traj-test"
    assert follower.describe()["config_version"] == "follow-test"

def test_follower_does_not_stop_a_lookahead_early_at_the_end() -> None:
    """终点附近：速度目标必须看近端预览点，不能因为前视到 v=0 就提前停死。"""
    # 40 m 的停车剖面：v = min(8, sqrt(2*2*(40-s)))。
    points = []
    for s_m in range(0, 41):
        v = min(8.0, math.sqrt(2.0 * 2.0 * max(0.0, 40.0 - s_m)))
        points.append(TrajectoryPoint(float(s_m), float(s_m), 0.0, 0.0, v))
    trajectory = EgoTrajectory(points=tuple(points))

    follower = PurePursuitFollower(lookahead_m=8.0, speed_preview_m=2.0)
    # 距终点 7 m、速度为 0：旧实现会看 8 m 外（终点，v=0）→ 满刹；现在应继续给油。
    action = follower.compute(trajectory, _Ego(33.0, 0.0, speed=0.0))
    assert action.brake == 0.0
    assert action.throttle > 0.0
    assert action.meta["speed_target_s_m"] == pytest.approx(35.0)
    assert action.meta["target_s_m"] == pytest.approx(40.0)

    near_end = follower.compute(trajectory, _Ego(38.0, 0.0, speed=0.0))
    assert near_end.brake == 0.0
    assert near_end.throttle > 0.0
    assert near_end.meta["speed_target_s_m"] == pytest.approx(38.0)
