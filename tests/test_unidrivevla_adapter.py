"""UniDriveVLA 适配器的离线用例：全部纯 CPU，不需要 GPU、权重或 CARLA。

覆盖三件最容易错的事：
1. 六路相机的**位置对位**（不是名字对位）；
2. 自车系 ``(x 侧向, y 前向)`` → ``EgoTrajectory`` 的坐标与速度口径；
3. 模型输出不可用时必须**刹停**而不是把 NaN 送进控制。
"""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.bev.contracts import CAMERA_LAYOUT
from campus_vla.sim.ego_state import EgoState
from campus_vla.traj import EgoTrajectory
from campus_vla.vla import Action, Observation, VLAAdapter, available, build
from campus_vla.vla.unidrivevla import (
    DEFAULT_CAMERA_ORDER,
    EXPECTED_FACING,
    TRAJECTORY_SOURCE,
    UNIDRIVEVLA_CAMERA_MAP,
    UniDriveVLAAdapter,
    collect_cameras,
    ego_points_to_trajectory,
    ego_status_from_state,
    map_cameras,
    select_history,
)

FRAME_SHAPE = (8, 8, 3)


class FakePlanner:
    """返回固定轨迹的假 planner；记录调用参数以便断言。"""

    def __init__(self, points):
        self.points = np.asarray(points, dtype=float)
        self.calls = []

    def plan(self, cameras, *, instruction, ego_status=None):
        self.calls.append(
            {
                "cameras": list(cameras),
                "instruction": instruction,
                "ego_status": ego_status,
            }
        )
        return self.points


class FakeCameraFrame:
    def __init__(self, camera_id, image):
        self.camera_id = camera_id
        self.image = image


class FakeMultiCameraFrame:
    def __init__(self, frames):
        self.frames = tuple(frames)


def _images(fill=0):
    return {cid: np.full(FRAME_SHAPE, fill, dtype=np.uint8) for cid in UNIDRIVEVLA_CAMERA_MAP.values()}


def _obs(cameras=None, *, pose=(0.0, 0.0, 0.0), timestamp=0.0, speed=0.0):
    extra = {"cameras": cameras if cameras is not None else _images()}
    if pose is not None:
        extra["ego_pose"] = pose
    return Observation(
        timestamp=timestamp,
        frame=np.zeros(FRAME_SHAPE, dtype=np.uint8),
        speed_mps=speed,
        instruction="沿车道行驶",
        extra=extra,
    )


def _straight(n=3, step=2.0):
    """沿 y（前向）直行的自车系轨迹。"""
    return np.array([[0.0, step * (i + 1)] for i in range(n)])


# ------------------------------------------------------- 六路相机的对位

def test_camera_map_covers_default_order():
    assert set(UNIDRIVEVLA_CAMERA_MAP) == set(DEFAULT_CAMERA_ORDER)


def test_camera_map_ids_exist_in_rig():
    rig_ids = {item[0] for item in CAMERA_LAYOUT}
    assert set(UNIDRIVEVLA_CAMERA_MAP.values()) <= rig_ids


def test_camera_map_follows_facing_not_name():
    """按**朝向**对齐，不能按名字对齐：``front_left`` 是装在车头朝后看的那台。

    这条会在有人改 rig 布局、却没改映射表时炸掉——那是最容易静默接反的地方。
    """
    facing_of = {item[0]: item[2] for item in CAMERA_LAYOUT}
    for position_name, camera_id in UNIDRIVEVLA_CAMERA_MAP.items():
        assert facing_of[camera_id] == EXPECTED_FACING[position_name], (
            "%s 对到了 %s，但朝向期望 %s、实际 %s"
            % (position_name, camera_id, EXPECTED_FACING[position_name], facing_of[camera_id])
        )


def test_map_cameras_renames_to_positions():
    mapped = map_cameras(_images(fill=7))
    assert set(mapped) == set(DEFAULT_CAMERA_ORDER)
    assert all(int(image[0, 0, 0]) == 7 for image in mapped.values())


def test_map_cameras_rejects_unknown_id():
    images = _images()
    images["some_new_camera"] = np.zeros(FRAME_SHAPE, dtype=np.uint8)
    with pytest.raises(ValueError, match="未登记的相机"):
        map_cameras(images)


def test_map_cameras_reports_missing_by_position_name():
    images = _images()
    del images["rear"]
    with pytest.raises(ValueError, match="back"):
        map_cameras(images)


def test_map_cameras_rejects_wrong_shape():
    images = _images()
    images["front"] = np.zeros((8, 8), dtype=np.uint8)
    with pytest.raises(ValueError, match="H, W, 3"):
        map_cameras(images)


def test_collect_cameras_from_multi_camera():
    frames = [FakeCameraFrame(cid, np.zeros(FRAME_SHAPE, dtype=np.uint8))
              for cid in UNIDRIVEVLA_CAMERA_MAP.values()]
    obs = Observation(
        timestamp=0.0,
        frame=np.zeros(FRAME_SHAPE, dtype=np.uint8),
        speed_mps=0.0,
        instruction="x",
        extra={"multi_camera": FakeMultiCameraFrame(frames)},
    )
    assert set(collect_cameras(obs)) == set(DEFAULT_CAMERA_ORDER)


def test_collect_cameras_explains_the_contract_gap():
    """没有六路时必须给出可操作的话，而不是一句 KeyError。"""
    obs = Observation(
        timestamp=0.0,
        frame=np.zeros(FRAME_SHAPE, dtype=np.uint8),
        speed_mps=0.0,
        instruction="x",
        extra={},
    )
    with pytest.raises(ValueError, match="multi_camera"):
        collect_cameras(obs)


# ------------------------------------------------------------ 历史帧挑选

def test_select_history_returns_old_to_new():
    samples = [(float(i) * 0.5, {"f": np.array([i])}) for i in range(5)]  # 0,0.5,1,1.5,2
    chosen = select_history(samples, 2.0, interval_s=0.5, count=3)
    assert [int(item["f"][0]) for item in chosen] == [2, 3, 4]


def test_select_history_pads_with_oldest_when_short():
    samples = [(1.0, {"f": np.array([9])})]
    chosen = select_history(samples, 1.0, interval_s=0.5, count=3)
    assert len(chosen) == 3
    assert all(int(item["f"][0]) == 9 for item in chosen)


def test_select_history_picks_nearest_under_jitter():
    """CARLA 的仿真步长不会正好是 0.5 s，取最近的一帧而不是精确匹配。"""
    samples = [(0.0, {"f": np.array([0])}), (0.53, {"f": np.array([1])}), (1.02, {"f": np.array([2])})]
    chosen = select_history(samples, 1.02, interval_s=0.5, count=2)
    assert [int(item["f"][0]) for item in chosen] == [1, 2]


def test_select_history_validates_arguments():
    with pytest.raises(ValueError):
        select_history([(0.0, {})], 0.0, interval_s=0.0, count=1)
    with pytest.raises(ValueError):
        select_history([(0.0, {})], 0.0, interval_s=0.5, count=0)
    with pytest.raises(ValueError):
        select_history([], 0.0, interval_s=0.5, count=1)


# -------------------------------------------------------------- 轨迹转换

def test_trajectory_starts_at_ego_and_is_monotonic():
    traj = ego_points_to_trajectory(_straight(), pose=(0.0, 0.0, 0.0), speed_mps=3.0)
    assert isinstance(traj, EgoTrajectory)
    assert traj.source == TRAJECTORY_SOURCE
    assert traj.frame == "carla_world"
    assert traj.points[0].s_m == 0.0
    assert traj.points[0].v_mps == pytest.approx(3.0)
    s_values = [point.s_m for point in traj.points]
    assert s_values == sorted(s_values) and len(set(s_values)) == len(s_values)
    assert traj.length_m == pytest.approx(6.0)


def test_trajectory_speed_uses_interval():
    """2 m 一步、0.5 s 一间隔 → 4 m/s。间隔口径错了速度就是错的。"""
    traj = ego_points_to_trajectory(_straight(n=3, step=2.0), pose=(0.0, 0.0, 0.0),
                                    interval_s=0.5)
    assert traj.points[1].v_mps == pytest.approx(4.0)
    assert traj.points[2].v_mps == pytest.approx(4.0)


def test_trajectory_speed_respects_5hz():
    """换 5 Hz（0.2 s）后同样 2 m 一步应变成 10 m/s。"""
    traj = ego_points_to_trajectory(_straight(n=2, step=2.0), pose=(0.0, 0.0, 0.0),
                                    interval_s=0.2)
    assert traj.points[1].v_mps == pytest.approx(10.0)


def test_trajectory_world_frame_uses_yaw():
    """yaw=90° 时车头朝 +y，前向 2 m 应落在世界 (10, 22)。"""
    traj = ego_points_to_trajectory(np.array([[0.0, 2.0]]), pose=(10.0, 20.0, 90.0))
    assert traj.points[1].x == pytest.approx(10.0)
    assert traj.points[1].y == pytest.approx(22.0)


def test_trajectory_ego_local_when_pose_missing():
    """没有位姿就退化成自车系，并且**必须换 frame 名字**，不能冒充世界坐标。"""
    traj = ego_points_to_trajectory(_straight(), pose=None)
    assert traj.frame == "ego_local"
    assert (traj.points[0].x, traj.points[0].y) == (0.0, 0.0)


def test_trajectory_lateral_sign_right_is_positive():
    """``x`` 正 = 行车方向右侧：yaw=0 时前向落在 +x，右侧落在 +y。"""
    traj = ego_points_to_trajectory(np.array([[1.0, 2.0]]), pose=(0.0, 0.0, 0.0),
                                    lateral_sign=1.0)
    # 前向 2 m → 世界 +x 2 m；侧向 1 m（右）→ 世界 +y 1 m
    assert traj.points[1].x == pytest.approx(2.0)
    assert traj.points[1].y == pytest.approx(1.0)


def test_trajectory_lateral_sign_can_be_flipped():
    """符号没校准前必须能一行翻转——这是唯一从代码里看不出对错的量。"""
    traj = ego_points_to_trajectory(np.array([[1.0, 2.0]]), pose=(0.0, 0.0, 0.0),
                                    lateral_sign=-1.0)
    assert traj.points[1].x == pytest.approx(2.0)
    assert traj.points[1].y == pytest.approx(-1.0)


def test_trajectory_drops_duplicate_points():
    """车几乎停着时模型会重复输出同一位置；保留它会让 s_m 不递增而直接报错。"""
    points = np.array([[0.0, 0.0], [0.0, 0.0], [0.0, 2.0]])
    traj = ego_points_to_trajectory(points, pose=(0.0, 0.0, 0.0), interval_s=0.5)
    assert len(traj.points) == 2
    # 第 2 个点原属第 2 步，跨了 3 个 interval（1.5 s）→ 2 / 1.5
    assert traj.points[1].v_mps == pytest.approx(2.0 / 1.5)


def test_trajectory_returns_none_when_model_says_stand_still():
    traj = ego_points_to_trajectory(np.zeros((6, 2)), pose=(0.0, 0.0, 0.0))
    assert traj is None


def test_trajectory_allows_fast_step():
    """0.5 s 走 7.5 m（15 m/s）是合法工况，不能被 max_gap_m 误判成漏段。"""
    traj = ego_points_to_trajectory(np.array([[0.0, 7.5], [0.0, 15.0]]),
                                    pose=(0.0, 0.0, 0.0))
    assert traj.max_gap_m >= 7.5


def test_trajectory_rejects_implausible_step():
    with pytest.raises(ValueError, match="超过上限"):
        ego_points_to_trajectory(np.array([[0.0, 40.0]]), pose=(0.0, 0.0, 0.0))


def test_trajectory_rejects_non_finite_and_bad_shape():
    with pytest.raises(ValueError, match="非有限数"):
        ego_points_to_trajectory(np.array([[0.0, math.nan]]), pose=(0.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="N, 2"):
        ego_points_to_trajectory(np.zeros((6, 3)), pose=(0.0, 0.0, 0.0))


# ----------------------------------------------------------------- 适配器

def test_adapter_is_registered():
    assert "unidrivevla" in available()


def test_adapter_satisfies_contract_protocol():
    adapter = build("unidrivevla", planner=FakePlanner(_straight()))
    assert isinstance(adapter, VLAAdapter)
    assert isinstance(adapter.latency_hint_s, float)
    assert adapter.latency_hint_s > 0.0
    assert isinstance(adapter.act(_obs()), Action)


def test_adapter_does_not_load_model_in_constructor():
    """契约要求懒加载：构造不能失败，第一次 act 才说清楚缺什么。"""
    adapter = build("unidrivevla")
    adapter.reset("x")
    with pytest.raises(RuntimeError, match="planner"):
        adapter.act(_obs())


def test_adapter_returns_action_with_trajectory_source():
    adapter = build("unidrivevla", planner=FakePlanner(_straight()))
    adapter.reset("沿车道行驶")
    action = adapter.act(_obs())
    assert action.meta["trajectory_source"] == TRAJECTORY_SOURCE
    assert action.meta["adapter"] == "unidrivevla"
    assert action.meta["trajectory_frame"] == "carla_world"
    assert -1.0 <= action.steer <= 1.0


def test_adapter_passes_instruction_to_planner():
    planner = FakePlanner(_straight())
    adapter = build("unidrivevla", planner=planner)
    adapter.reset("在 3 号站停车")
    adapter.act(_obs())
    assert planner.calls[-1]["instruction"] == "在 3 号站停车"


def test_adapter_steers_positive_when_trajectory_curves_right():
    """轨迹往右弯 → steer 为正（``Action`` 约定正 = 右）。"""
    right_curve = np.array([[0.0, 2.0], [0.6, 4.0], [1.8, 6.0]])
    adapter = build("unidrivevla", planner=FakePlanner(right_curve))
    action = adapter.act(_obs())
    assert action.steer > 0.0


def test_adapter_steers_negative_when_trajectory_curves_left():
    left_curve = np.array([[0.0, 2.0], [-0.6, 4.0], [-1.8, 6.0]])
    adapter = build("unidrivevla", planner=FakePlanner(left_curve))
    action = adapter.act(_obs())
    assert action.steer < 0.0


def test_adapter_stops_when_model_output_is_garbage():
    for bad in (np.full((6, 2), np.nan), np.zeros((6, 2)), np.array([[0.0, 99.0]])):
        adapter = build("unidrivevla", planner=FakePlanner(bad))
        action = adapter.act(_obs())
        assert action.intent == "STOP"
        assert action.brake == 1.0
        assert action.meta["fail_safe"] is True
        assert action.meta["reason"]


def test_adapter_accumulates_history_across_ticks():
    planner = FakePlanner(_straight())
    adapter = build("unidrivevla", planner=planner, history_len=3)
    for tick in range(3):
        adapter.act(_obs(timestamp=0.5 * tick))
    assert len(planner.calls[-1]["cameras"]) == 3
    assert adapter.act(_obs(timestamp=1.5)).meta["history_complete"] is True


def test_adapter_first_tick_reports_incomplete_history():
    adapter = build("unidrivevla", planner=FakePlanner(_straight()), history_len=4)
    assert adapter.act(_obs()).meta["history_complete"] is False


def test_adapter_reset_clears_history():
    planner = FakePlanner(_straight())
    adapter = build("unidrivevla", planner=planner, history_len=3)
    adapter.act(_obs(timestamp=0.0))
    adapter.act(_obs(timestamp=0.5))
    adapter.reset("重来")
    action = adapter.act(_obs(timestamp=1.0))
    assert action.meta["history_complete"] is False
    assert len(planner.calls[-1]["cameras"]) == 3  # 不足的用最旧帧顶替


def test_adapter_without_cameras_raises_loudly():
    """接线错误要炸：静默返回停车会让整条链看起来「模型不会开车」。"""
    adapter = build("unidrivevla", planner=FakePlanner(_straight()))
    obs = Observation(
        timestamp=0.0,
        frame=np.zeros(FRAME_SHAPE, dtype=np.uint8),
        speed_mps=0.0,
        instruction="x",
        extra={},
    )
    with pytest.raises(ValueError):
        adapter.act(obs)


def test_adapter_describe_exposes_open_items():
    info = UniDriveVLAAdapter(planner=FakePlanner(_straight())).describe()
    assert info["trajectory_source"] == TRAJECTORY_SOURCE
    assert info["camera_order"] == list(DEFAULT_CAMERA_ORDER)
    assert info["lateral_sign"] == 1.0


def test_adapter_rejects_invalid_lateral_sign():
    with pytest.raises(ValueError, match="lateral_sign"):
        UniDriveVLAAdapter(planner=FakePlanner(_straight()), lateral_sign=0.5)


# ------------------------------------------------------- ego_status 接线
#
# 模型的 ``ego_status[0:3]`` 会以文本形式进 prompt（"Ego speed: {speed:.2f}
# m/s, acceleration: ({ax:.2f}, {ay:.2f}) m/s^2"）。所以「车在动却报 0」不是
# 中性默认值，而是与图像矛盾的显式条件。这一组测试盯三件事：
# 组装顺序对不对、符号对不对、以及拿不到状态时有没有留下痕迹。


def _ego_state(*, speed=5.0, accel_long=1.2, accel_lat=-0.4, steer=0.15):
    return EgoState(
        timestamp=0.0,
        frame=0,
        x=0.0,
        y=0.0,
        z=0.0,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        speed_mps=speed,
        accel_mps2=accel_long,
        lateral_accel_mps2=accel_lat,
        steer=steer,
    )


def test_ego_status_vector_matches_bench2drive_order():
    """顺序必须是 [speed, ax, ay, angvel_x, angvel_y, steer]。"""
    vector = ego_status_from_state(_ego_state())
    assert vector.dtype == np.float32
    assert list(vector) == pytest.approx([5.0, 1.2, 0.4, 0.0, 0.0, 0.15])


def test_ego_status_flips_lateral_sign_to_training_convention():
    """训练口径是 ``ego_accel = [acc_x, -acc_y]``（CARLA 左手 → 右手）。"""
    vector = ego_status_from_state(_ego_state(accel_lat=2.5))
    assert vector[2] == pytest.approx(-2.5)


def test_ego_status_is_none_without_state():
    assert ego_status_from_state(None) is None


def test_ego_status_rejects_non_finite_state():
    state = _ego_state()
    object.__setattr__(state, "speed_mps", float("nan"))
    assert ego_status_from_state(state) is None


def test_adapter_forwards_ego_status_to_planner():
    planner = FakePlanner(_straight())
    adapter = UniDriveVLAAdapter(planner=planner)
    obs = _obs(timestamp=0.0)
    obs.extra["ego_state"] = _ego_state(speed=7.5)
    adapter.act(obs)
    sent = planner.calls[-1]["ego_status"]
    assert sent is not None
    assert sent[0] == pytest.approx(7.5)


def test_adapter_counts_missing_ego_state_and_reports_zeros():
    planner = FakePlanner(_straight())
    adapter = UniDriveVLAAdapter(planner=planner)
    action = adapter.act(_obs(timestamp=0.0))
    assert planner.calls[-1]["ego_status"] is None
    assert adapter.ego_status_missing == 1
    assert action.meta["ego_status_source"] == "zeros"


def test_adapter_meta_marks_real_ego_state_source():
    planner = FakePlanner(_straight())
    adapter = UniDriveVLAAdapter(planner=planner)
    obs = _obs(timestamp=0.0)
    obs.extra["ego_state"] = _ego_state()
    action = adapter.act(obs)
    assert adapter.ego_status_missing == 0
    assert action.meta["ego_status_source"] == "ego_state"


def test_adapter_marks_reused_steps_as_skipped():
    """沿用上一条轨迹时压根没调模型，不能把它记成「模型看到 0 速度」。"""
    planner = FakePlanner(_straight())
    adapter = UniDriveVLAAdapter(planner=planner, plan_every_n=3)
    first = adapter.act(_obs(timestamp=0.0))
    second = adapter.act(_obs(timestamp=0.5))
    assert first.meta["ego_status_source"] == "zeros"
    assert second.meta["trajectory_reused"] is True
    assert second.meta["ego_status_source"] == "skipped"
