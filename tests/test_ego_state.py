"""自车状态与全向任务进度的纯 Python 测试：不需要 CARLA。"""

from __future__ import annotations

import math

import pytest

from campus_vla.sim.world import CarlaEnv
from campus_vla.sim.ego_state import (
    EgoState,
    MissionProgress,
    ego_state_from_actor,
    lateral_accel,
    longitudinal_accel,
    speed_from_velocity,
    yaw_rate_from_angular_velocity,
)


class _Vector:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z


class _Location(_Vector):
    pass


class _Rotation:
    def __init__(self, roll=0.0, pitch=0.0, yaw=0.0):
        self.roll = roll
        self.pitch = pitch
        self.yaw = yaw


class _Transform:
    def __init__(self, location=None, rotation=None):
        self.location = location or _Location()
        self.rotation = rotation or _Rotation()


class _Timestamp:
    def __init__(self, elapsed_seconds):
        self.elapsed_seconds = elapsed_seconds


class _Snapshot:
    def __init__(self, frame, elapsed_seconds):
        self.frame = frame
        self.timestamp = _Timestamp(elapsed_seconds)


class _World:
    def __init__(self, snapshot):
        self._snapshot = snapshot

    def get_snapshot(self):
        return self._snapshot


class _Actor:
    def __init__(
        self,
        transform=None,
        velocity=None,
        acceleration=None,
        snapshot=None,
        provide_acceleration=True,
        angular_velocity=None,
    ):
        self._transform = transform or _Transform()
        self._velocity = velocity or _Vector()
        self._acceleration = acceleration
        self._snapshot = snapshot
        self._provide_acceleration = provide_acceleration
        self._angular_velocity = angular_velocity

    def get_transform(self):
        return self._transform

    def get_velocity(self):
        return self._velocity

    def get_acceleration(self):
        if not self._provide_acceleration:
            raise AttributeError("no acceleration")
        return self._acceleration

    def get_angular_velocity(self):
        # 没有角速度时返回 None 而不是抛：``ego_state_from_actor`` 用
        # ``getattr`` 判断「有没有这个方法」，鸭子类型 actor 常常是有的。
        return self._angular_velocity

    def get_world(self):
        if self._snapshot is None:
            raise AttributeError("no world")
        return _World(self._snapshot)


def _actor(**kwargs):
    transform = _Transform(
        location=_Location(10.0, 20.0, 0.5),
        rotation=_Rotation(roll=0.5, pitch=-1.0, yaw=90.0),
    )
    kwargs.setdefault("snapshot", _Snapshot(frame=40, elapsed_seconds=2.0))
    return _Actor(
        transform=transform,
        velocity=_Vector(0.0, 3.0, 4.0),
        acceleration=_Vector(0.0, 2.0, 9.8),
        **kwargs,
    )


def test_speed_from_velocity_handles_none_and_3d():
    assert speed_from_velocity(None) == 0.0
    assert speed_from_velocity(_Vector(3.0, 4.0, 0.0)) == pytest.approx(5.0)
    assert speed_from_velocity(_Vector(1.0, 2.0, 2.0)) == pytest.approx(3.0)
    assert speed_from_velocity(_Vector(0.0, 0.0, 0.0)) == 0.0


def test_speed_from_velocity_rejects_non_finite():
    with pytest.raises(ValueError, match="velocity.x"):
        speed_from_velocity(_Vector(float("nan"), 0.0, 0.0))
    with pytest.raises(ValueError, match="velocity.z"):
        speed_from_velocity(_Vector(0.0, 0.0, float("inf")))


def test_longitudinal_accel_projects_onto_heading():
    assert longitudinal_accel(_Vector(2.0, 0.0, 9.8), 0.0) == pytest.approx(2.0)
    assert longitudinal_accel(_Vector(0.0, 3.0, 0.0), 90.0) == pytest.approx(3.0)
    # 90° 时的横向加速度在车头方向上没有分量
    assert longitudinal_accel(_Vector(3.0, 0.0, 0.0), 90.0) == pytest.approx(0.0, abs=1e-12)
    assert longitudinal_accel(None, 45.0) == 0.0


def test_longitudinal_accel_rejects_non_finite():
    with pytest.raises(ValueError):
        longitudinal_accel(_Vector(float("nan"), 0.0, 0.0), 0.0)


def test_ego_state_from_actor_reads_transform_velocity_acceleration():
    state = ego_state_from_actor(_actor(), frame=40, timestamp=2.0)
    assert isinstance(state, EgoState)
    assert state.frame == 40
    assert state.timestamp == pytest.approx(2.0)
    assert (state.x, state.y, state.z) == pytest.approx((10.0, 20.0, 0.5))
    assert (state.roll, state.pitch, state.yaw) == pytest.approx((0.5, -1.0, 90.0))
    assert state.speed_mps == pytest.approx(5.0)
    # yaw=90 时世界系加速度 (0, 2) 正好落在车头方向
    assert state.accel_mps2 == pytest.approx(2.0)
    assert state.mission_distance_m == 0.0
    assert state.mission_progress == 0.0


def test_ego_state_from_actor_uses_world_snapshot_when_not_passed():
    state = ego_state_from_actor(_actor())
    assert state.frame == 40
    assert state.timestamp == pytest.approx(2.0)


def test_ego_state_from_actor_without_acceleration_reports_zero():
    class _BareActor:
        def get_transform(self):
            return _Transform(
                location=_Location(1.0, 2.0, 0.0),
                rotation=_Rotation(yaw=0.0),
            )

        def get_velocity(self):
            return _Vector(1.0, 0.0, 0.0)

    state = ego_state_from_actor(_BareActor(), frame=1, timestamp=0.0)
    assert state.accel_mps2 == 0.0
    assert state.speed_mps == pytest.approx(1.0)


def test_ego_state_from_actor_tolerates_missing_world_snapshot():
    """纯 Python 假 actor 没有世界快照时，帧号／时刻退回 0。"""
    actor = _actor(snapshot=None)
    state = ego_state_from_actor(actor)
    assert state.frame == 0
    assert state.timestamp == 0.0


def test_ego_state_from_actor_reads_mission_without_advancing_it():
    mission = MissionProgress(target_m=100.0)
    mission.update(25.0)
    actor = _actor()
    first = ego_state_from_actor(actor, mission, frame=1, timestamp=0.0)
    second = ego_state_from_actor(actor, mission, frame=2, timestamp=0.05)
    assert first.mission_distance_m == pytest.approx(25.0)
    assert first.mission_progress == pytest.approx(0.25)
    assert second.mission_distance_m == pytest.approx(25.0)
    # 读取不能推进进度，否则同一帧读两次就会重复计程
    assert mission.travelled_m == pytest.approx(25.0)


def test_ego_state_as_dict_is_json_ready():
    state = ego_state_from_actor(_actor(), frame=40, timestamp=2.0)
    payload = state.as_dict()
    assert payload["position_m"] == [10.0, 20.0, 0.5]
    assert payload["rotation_deg"] == [0.5, -1.0, 90.0]
    assert payload["speed_mps"] == pytest.approx(5.0)
    assert payload["mission_progress"] == 0.0
    assert payload["coordinate_frame"] == "carla_world"


@pytest.mark.parametrize(
    "overrides, message",
    [
        ({"frame": -1}, "frame"),
        ({"timestamp": float("nan")}, "timestamp"),
        ({"x": float("inf")}, "x"),
        ({"speed_mps": -1.0}, "speed_mps"),
        ({"mission_distance_m": -0.1}, "mission_distance_m"),
        ({"mission_progress": 1.5}, "mission_progress"),
        ({"mission_progress": -0.1}, "mission_progress"),
        ({"coordinate_frame": ""}, "coordinate_frame"),
    ],
)
def test_ego_state_rejects_invalid_values(overrides, message):
    values = dict(
        timestamp=1.0,
        frame=1,
        x=0.0,
        y=0.0,
        z=0.0,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        speed_mps=0.0,
        accel_mps2=0.0,
    )
    values.update(overrides)
    with pytest.raises(ValueError, match=message):
        EgoState(**values)


def test_ego_state_accepts_zero_mission_values_boundary():
    state = EgoState(
        timestamp=0.0,
        frame=0,
        x=0.0,
        y=0.0,
        z=0.0,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        speed_mps=0.0,
        accel_mps2=0.0,
        mission_distance_m=0.0,
        mission_progress=0.0,
    )
    assert math.isclose(state.mission_progress, 0.0)
    assert state.as_dict()["mission_distance_m"] == 0.0


def test_spawn_xodr_resolution_is_explicit_and_preserves_default():
    class _Carla:
        Location = _Location
        Transform = _Transform

    class _Map:
        def get_waypoint_xodr(self, road_id, lane_id, s_m):
            if (road_id, lane_id, s_m) == (16, 1, 317.0):
                return type("Waypoint", (), {
                    "transform": _Transform(_Location(10.0, 20.0, 0.5), _Rotation(yaw=90.0))
                })()
            return None

    default = _Transform(_Location(1.0, 2.0, 3.0))
    assert CarlaEnv._resolve_spawn_point(_Carla, _Map(), [default], None) is default

    point = CarlaEnv._resolve_spawn_point(
        _Carla,
        _Map(),
        [],
        {"road_id": 16, "lane_id": 1, "s": 317.0, "height_m": 1.15},
    )
    assert point.location.x == 10.0
    assert point.location.y == 20.0
    assert point.location.z == pytest.approx(1.65)
    assert point.rotation.yaw == 90.0

    with pytest.raises(ValueError, match="找不到 spawn_xodr"):
        CarlaEnv._resolve_spawn_point(
            _Carla, _Map(), [], {"road_id": 1, "lane_id": 1, "s": 0.0}
        )
    with pytest.raises(ValueError, match="非负有限数"):
        CarlaEnv._resolve_spawn_point(
            _Carla, _Map(), [], {"road_id": 16, "lane_id": 1, "s": -1.0}
        )


# ------------------------------------------------ 横向加速度 / 角速度 / 转向
#
# 这三项是 UniDriveVLA 的 ``ego_status`` 需要的额外通道。它们的符号约定
# 比数值更容易错，所以逐条钉住。


def test_lateral_accel_is_zero_along_heading():
    """加速度正好沿车头方向时，横向分量为 0。"""
    # yaw=90° → 车头指 +y；加速度也在 +y。
    assert lateral_accel(_Vector(0.0, 2.0, 9.8), 90.0) == pytest.approx(0.0, abs=1e-9)


def test_lateral_accel_positive_towards_vehicle_right():
    """yaw=0 时右方是 +y；向右加速为正、向左为负。"""
    assert lateral_accel(_Vector(0.0, 3.0, 0.0), 0.0) == pytest.approx(3.0)
    assert lateral_accel(_Vector(0.0, -3.0, 0.0), 0.0) == pytest.approx(-3.0)


def test_lateral_accel_ignores_vertical_component():
    """重力在 z 上，不该漏进横向分量。"""
    assert lateral_accel(_Vector(0.0, 0.0, 9.8), 0.0) == pytest.approx(0.0)


def test_lateral_accel_handles_none():
    assert lateral_accel(None, 37.0) == 0.0


def test_yaw_rate_converts_degrees_per_second_to_radians():
    """CARLA 的角速度是度/秒（UE 惯例），模型口径是弧度。"""
    assert yaw_rate_from_angular_velocity(_Vector(0.0, 0.0, 90.0)) == pytest.approx(
        math.pi / 2
    )
    assert yaw_rate_from_angular_velocity(_Vector(0.0, 0.0, -180.0)) == pytest.approx(
        -math.pi
    )


def test_yaw_rate_missing_or_none_is_zero():
    assert yaw_rate_from_angular_velocity(None) == 0.0


def test_ego_state_from_actor_fills_extended_channels():
    """真实 CARLA actor 的读数一路填到 EgoState 的扩展字段上。"""
    actor = _actor(angular_velocity=_Vector(0.0, 0.0, 45.0))
    state = ego_state_from_actor(actor, steer=0.35)
    # 假 actor 的 yaw=90°，加速度 (0, 2, 9.8) → 纵向就是 2.0，横向为 0。
    assert state.accel_mps2 == pytest.approx(2.0)
    assert state.lateral_accel_mps2 == pytest.approx(0.0, abs=1e-9)
    assert state.yaw_rate_radps == pytest.approx(math.pi / 4)
    assert state.steer == pytest.approx(0.35)


def test_ego_state_from_actor_without_angular_velocity_defaults_to_zero():
    """没有 ``get_angular_velocity`` 的鸭子类型 actor 不该炸。"""
    state = ego_state_from_actor(_actor(), steer=0.0)
    assert state.yaw_rate_radps == 0.0


def test_ego_state_defaults_keep_old_callers_working():
    """不传新增字段时行为和以前一致 —— 这是向后兼容的底线。"""
    state = EgoState(timestamp=0.0, frame=0, x=0.0, y=0.0, z=0.0,
                     roll=0.0, pitch=0.0, yaw=0.0, speed_mps=0.0, accel_mps2=0.0)
    assert state.lateral_accel_mps2 == 0.0
    assert state.yaw_rate_radps == 0.0
    assert state.steer == 0.0


def test_ego_state_as_dict_exposes_extended_channels():
    actor = _actor(angular_velocity=_Vector(0.0, 0.0, 45.0))
    payload = ego_state_from_actor(actor, steer=0.35).as_dict()
    assert payload["steer"] == pytest.approx(0.35)
    assert payload["yaw_rate_radps"] == pytest.approx(math.pi / 4)
    assert "lateral_accel_mps2" in payload


def test_ego_state_rejects_non_finite_steer():
    with pytest.raises(ValueError, match="steer"):
        EgoState(timestamp=0.0, frame=0, x=0.0, y=0.0, z=0.0,
                 roll=0.0, pitch=0.0, yaw=0.0, speed_mps=0.0, accel_mps2=0.0,
                 steer=float("nan"))
