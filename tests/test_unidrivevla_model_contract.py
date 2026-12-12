"""``UniDriveVLAPlanner`` 的输入契约自检（不需要 GPU、不需要权重）。

这些测试刻意不加载模型：``__init__`` 是懒加载的，``_coerce_ego_status`` 和
``_projection_mat`` 都是纯函数级的组装逻辑，用 CPU 上的 torch 就能验形状与
数值。真正的前向还是要上实机，见 ``docs/vla-closed-loop-report.md``。

有一条是踩过的坑：降级分支（没给 ``camera_specs``）曾经写成
``np.eye(4).repeat(N, axis=0)``，产出 ``(1, 4N, 4)`` 而不是 ``(1, N, 4, 4)``，
模型侧 matmul 会直接报维度错。形状断言就是为了让它别再回来。
"""

import numpy as np
import pytest

from campus_vla.sim.camera_specs import bus_camera_specs
from campus_vla.vla.unidrivevla_model import (
    CAMERA_ORDER,
    UniDriveVLAPlanner,
    _coerce_ego_status,
)


def _planner(**kwargs):
    torch = pytest.importorskip("torch")
    planner = UniDriveVLAPlanner(
        repo=".", ckpt="unused.pt", device="cpu", width=960, height=544, **kwargs
    )
    planner._torch = torch
    return planner


# ------------------------------------------------------------ ego_status


def test_ego_status_defaults_to_zeros():
    assert _coerce_ego_status(None) == [0.0] * 6


def test_ego_status_passes_six_values_through():
    assert _coerce_ego_status([1, 2, 3, 4, 5, 6]) == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]


@pytest.mark.parametrize("bad", [[], [1, 2, 3], [0] * 7])
def test_ego_status_rejects_wrong_length(bad):
    """长度不对必须抛：静默补 0 会把「接错了」伪装成「车停着」。"""
    with pytest.raises(ValueError, match="6 维"):
        _coerce_ego_status(bad)


def test_ego_status_rejects_non_finite():
    with pytest.raises(ValueError, match="不是有限数"):
        _coerce_ego_status([0.0, 0.0, 0.0, 0.0, 0.0, float("inf")])


# -------------------------------------------------------- projection_mat


def test_projection_mat_shape_with_real_specs():
    planner = _planner(camera_specs=bus_camera_specs())
    matrices = planner._projection_mat()
    assert tuple(matrices.shape) == (1, len(CAMERA_ORDER), 4, 4)
    assert matrices.dtype is not None


def test_projection_mat_identity_fallback_keeps_4d_shape():
    """降级分支也必须是 (1, N, 4, 4)，不能塌成 (1, 4N, 4)。"""
    planner = _planner()
    matrices = planner._projection_mat()
    assert tuple(matrices.shape) == (1, len(CAMERA_ORDER), 4, 4)


def test_projection_mat_identity_fallback_is_actually_identity():
    planner = _planner()
    matrices = planner._projection_mat().numpy()
    expected = np.broadcast_to(np.eye(4), (len(CAMERA_ORDER), 4, 4))
    assert np.allclose(matrices[0], expected)


def test_projection_mat_with_specs_differs_from_identity():
    """接了真实外参就必须和单位阵不同，否则等于没接。"""
    with_specs = _planner(camera_specs=bus_camera_specs())._projection_mat().numpy()
    identity = _planner()._projection_mat().numpy()
    assert not np.allclose(with_specs, identity)


def test_projection_mat_is_cached_across_calls():
    planner = _planner(camera_specs=bus_camera_specs())
    first = planner._projection_mat()
    second = planner._projection_mat()
    assert first is second


def test_projection_mat_front_projects_straight_ahead_to_centre():
    """端到端：前视相机把自车正前方地平线附近的点投到图像水平中心。"""
    torch = pytest.importorskip("torch")
    planner = _planner(camera_specs=bus_camera_specs())
    matrices = planner._projection_mat()
    front = matrices[0, 0].double()
    point = torch.tensor([10.0, 0.0, 1.5, 1.0], dtype=torch.float64)
    pixel = front @ point
    u = float(pixel[0] / pixel[2])
    assert abs(u - 480.0) < 0.5
