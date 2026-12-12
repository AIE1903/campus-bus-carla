"""相机投影矩阵的几何自检。

这些断言的目的不是"跑通"，是把**最容易搞反的三件事**钉死：

1. CARLA ``pitch`` 正值抬头，所以外参里必须用 ``Ry(-pitch)``；
2. CARLA 相机系（x 前 / y 右 / z 上）到图像系（x 右 / y 下 / z 前）要换轴；
3. 六路的位置名（``front`` / ``back_left`` …）与传感器名（``front`` /
   ``left_rear`` …）之间的对位不能按直觉写 —— ``front_left`` 是**朝后**的。

第 3 条直接对着 ``EXPECTED_FACING`` 验，绕错了会在这里炸，而不是在实机跑完
八条之后才从成绩里猜出来。
"""

import math

import numpy as np
import pytest

from campus_vla.sim.camera_specs import bus_camera_specs
from campus_vla.vla.camera_projection import (
    AXIS_SWAP,
    extrinsics,
    intrinsics,
    projection_matrices,
    projection_matrix,
    rotation_matrix,
)
from campus_vla.vla.unidrivevla import (
    DEFAULT_CAMERA_ORDER,
    EXPECTED_FACING,
    UNIDRIVEVLA_CAMERA_MAP,
)


def _axis(spec):
    """相机光轴在 ego 系下的方向。"""
    return rotation_matrix(spec.roll_deg, spec.pitch_deg, spec.yaw_deg) @ np.array(
        [1.0, 0.0, 0.0]
    )


def _project(spec, point, *, width=960, height=544):
    matrix = projection_matrix(spec, output_width=width, output_height=height)
    pixel = matrix @ np.array([point[0], point[1], point[2], 1.0], dtype=np.float64)
    return pixel[:2] / pixel[2]


# --------------------------------------------------------------- 旋转与外参


def test_identity_rotation_points_forward():
    assert np.allclose(rotation_matrix(0.0, 0.0, 0.0), np.eye(3))


def test_yaw_turns_axis_clockwise_in_carla():
    """CARLA 是左手系，yaw 顺时针为正：90° 时车头朝 +y（右侧）。"""
    assert np.allclose(rotation_matrix(0.0, 0.0, 90.0) @ np.array([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0])


def test_negative_pitch_looks_down():
    """CARLA 的 pitch 正值抬头，-90° 必须指向正下方（-z）。"""
    assert np.allclose(rotation_matrix(0.0, -90.0, 0.0) @ np.array([1.0, 0.0, 0.0]), [0.0, 0.0, -1.0])


def test_axis_swap_maps_carla_camera_to_image_frame():
    """前 = CARLA x，右 = CARLA y，下 = −CARLA z。"""
    assert np.allclose(AXIS_SWAP @ np.array([1.0, 0.0, 0.0]), [0.0, 0.0, 1.0])  # 前
    assert np.allclose(AXIS_SWAP @ np.array([0.0, 1.0, 0.0]), [1.0, 0.0, 0.0])  # 右
    assert np.allclose(AXIS_SWAP @ np.array([0.0, 0.0, 1.0]), [0.0, -1.0, 0.0])  # 上 → −y


def test_extrinsics_is_rigid_transform():
    """外参必须是刚体变换：旋转块正交、齐次末行 ``[0,0,0,1]``。

    ``det`` 是 **−1 而不是 +1**，这是对的：CARLA 相机系（x 前 / y 右 / z 上）
    与图像系（x 右 / y 下 / z 前）手性相反，两个坐标系之间的变换必然含一次
    反射。把它"修正"成 +1 会让画面左右镜像——所以这里显式钉住 −1，
    横向的正确性另有端到端断言（``test_point_right_of_ego_projects_to_right_half``）。
    """
    spec = bus_camera_specs()[0]
    matrix = extrinsics(spec)
    rotation = matrix[:3, :3]
    assert np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-9)
    assert np.linalg.det(rotation) == pytest.approx(-1.0)
    assert np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0])


# ------------------------------------------------------------------- 内参


def test_intrinsics_from_horizontal_fov():
    k = intrinsics(110.0, 960, 544)
    expected_focal = (960 / 2.0) / math.tan(math.radians(110.0) / 2.0)
    assert k[0, 0] == pytest.approx(expected_focal)
    assert k[1, 1] == pytest.approx(expected_focal)
    assert (k[0, 2], k[1, 2]) == pytest.approx((480.0, 272.0))
    assert k[2].tolist() == [0.0, 0.0, 1.0]


@pytest.mark.parametrize("fov", [0.0, 180.0, -5.0, 200.0])
def test_intrinsics_rejects_impossible_fov(fov):
    with pytest.raises(ValueError):
        intrinsics(fov, 960, 544)


def test_intrinsics_rejects_bad_size():
    with pytest.raises(ValueError):
        intrinsics(110.0, 0, 544)


# --------------------------------------------------------------- 端到端投影


def test_front_camera_projects_straight_ahead_near_image_centre():
    """自车正前方 10 m、高 1.5 m 的点，落在前视相机图像的水平中心、中心偏下。"""
    spec = {s.camera_id: s for s in bus_camera_specs()}["front"]
    u, v = _project(spec, (10.0, 0.0, 1.5))
    assert u == pytest.approx(480.0, abs=0.5)
    # 相机低头 19°，点比相机低 2.45 m / 前 5 m ≈ 26°，所以在光轴下方约 7°。
    assert 280.0 < v < 360.0


def test_far_point_appears_higher_than_near_point():
    """同一高度上，越远的点越靠近图像上方（v 越小）。"""
    spec = {s.camera_id: s for s in bus_camera_specs()}["front"]
    _, near_v = _project(spec, (15.0, 0.0, 1.5))
    _, far_v = _project(spec, (40.0, 0.0, 1.5))
    assert far_v < near_v < 544.0


def test_point_right_of_ego_projects_to_right_half():
    spec = {s.camera_id: s for s in bus_camera_specs()}["front"]
    u, _ = _project(spec, (20.0, 3.0, 1.5))
    assert u > 480.0


def test_rear_camera_sees_behind():
    spec = {s.camera_id: s for s in bus_camera_specs()}["rear"]
    u, v = _project(spec, (-10.0, 0.0, 1.5))
    assert u == pytest.approx(480.0, abs=1.0)
    assert 0.0 < v < 544.0


def test_output_size_moves_principal_point():
    """换模型输入分辨率时主点要跟着换，否则投出来的像素会整体偏。"""
    spec = {s.camera_id: s for s in bus_camera_specs()}["front"]
    u_small, v_small = _project(spec, (10.0, 0.0, 1.5), width=480, height=272)
    u_big, v_big = _project(spec, (10.0, 0.0, 1.5), width=960, height=544)
    assert u_small == pytest.approx(240.0, abs=0.5)
    assert u_big == pytest.approx(480.0, abs=0.5)
    assert v_big == pytest.approx(v_small * 2.0, abs=1.5)


# ------------------------------------------------------- 六路对位（关键）


def test_all_six_cameras_present_and_ordered():
    matrices = projection_matrices(
        bus_camera_specs(),
        camera_order=DEFAULT_CAMERA_ORDER,
        camera_id_map=UNIDRIVEVLA_CAMERA_MAP,
        output_width=960,
        output_height=544,
    )
    assert matrices.shape == (1, len(DEFAULT_CAMERA_ORDER), 4, 4)
    assert np.all(np.isfinite(matrices))


def test_camera_axes_match_expected_facing():
    """每路相机光轴的**前后方向**必须与 ``EXPECTED_FACING`` 一致。

    这是把「位置名 ↔ 传感器名」接反的唯一自动检查：``front_left`` 对应的是
    车顶**左前角朝后**的相机，按直觉给它一个朝前的 yaw 会让六路整体错位，
    而实机上肉眼看六张图都"有画面"，很难发现。
    """
    specs = {s.camera_id: s for s in bus_camera_specs()}
    for position, facing in EXPECTED_FACING.items():
        spec = specs[UNIDRIVEVLA_CAMERA_MAP[position]]
        axis = _axis(spec)
        if facing == "forward":
            assert axis[0] > 0.0, "%s 应该朝前，实际光轴 %r" % (position, axis)
        else:
            assert axis[0] < 0.0, "%s 应该朝后，实际光轴 %r" % (position, axis)


def test_camera_ids_cover_model_positions():
    """模型要的六个位置名一个都不能缺，且映射到的传感器名互不重复。"""
    mapped = [UNIDRIVEVLA_CAMERA_MAP[name] for name in DEFAULT_CAMERA_ORDER]
    assert len(set(mapped)) == len(mapped)
    assert set(mapped) == {spec.camera_id for spec in bus_camera_specs()}


def test_projection_matrices_reports_missing_camera():
    specs = list(bus_camera_specs())[:-1]
    with pytest.raises(ValueError, match="缺相机"):
        projection_matrices(
            specs,
            camera_order=DEFAULT_CAMERA_ORDER,
            camera_id_map=UNIDRIVEVLA_CAMERA_MAP,
        )


def test_projection_matrices_rejects_empty():
    with pytest.raises(ValueError):
        projection_matrices(
            [], camera_order=DEFAULT_CAMERA_ORDER, camera_id_map=UNIDRIVEVLA_CAMERA_MAP
        )
