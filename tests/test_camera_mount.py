"""六路相机挂载入口的纯 Python 测试：不需要 CARLA，也不需要 GPU。"""

from __future__ import annotations

import pytest

from campus_vla.sim.camera_specs import bus_camera_specs
from campus_vla.sim.mount import (
    CameraMount,
    detach_cameras,
    mounts_from_specs,
)


def test_mounts_from_default_specs_covers_six_cameras() -> None:
    mounts = mounts_from_specs()
    assert len(mounts) == 6
    assert [m.camera_id for m in mounts] == [
        "front",
        "rear",
        "left_front",
        "right_front",
        "left_rear",
        "right_rear",
    ]


def test_mounts_keep_spec_geometry() -> None:
    mounts = {m.camera_id: m for m in mounts_from_specs()}
    front = mounts["front"]
    assert front.z_m == pytest.approx(3.95)
    assert front.fov_deg == pytest.approx(110.0)
    assert front.pitch_deg == pytest.approx(-19.0)
    assert front.yaw_deg == pytest.approx(0.0)

    rear = mounts["rear"]
    assert rear.yaw_deg == pytest.approx(180.0)
    assert rear.x_m == pytest.approx(-5.0)


def test_side_cameras_stay_inside_body_width() -> None:
    mounts = mounts_from_specs()
    sides = [m for m in mounts if m.camera_id.startswith(("left_", "right_"))]
    assert len(sides) == 4
    for mount in sides:
        # 车身本体约 2.55 m 宽 → 半宽 1.275；支架在 1.50，仍在包围盒内
        assert abs(mount.y_m) == pytest.approx(1.50)


def test_image_size_override_applies_to_every_camera() -> None:
    mounts = mounts_from_specs(image_size=(1280, 720))
    assert all(m.width == 1280 and m.height == 720 for m in mounts)


def test_mounts_are_frozen_values() -> None:
    mount = mounts_from_specs()[0]
    assert isinstance(mount, CameraMount)
    with pytest.raises(Exception):
        mount.z_m = 1.0  # type: ignore[misc]


def test_detach_on_empty_mapping_is_noop() -> None:
    assert detach_cameras({}) == 0
