"""六路环视接线的纯 Python 测试：不需要 CARLA，也不需要 GPU。"""

from __future__ import annotations

import dataclasses

import pytest

from campus_vla.bev.contracts import DEFAULT_CAMERA_IDS, CameraFrame, EgoPose
from campus_vla.bev.rig import (
    PLACEHOLDER_VERSION,
    assemble_multi_camera_frame,
    missing_camera_ids,
    placeholder_specs,
    validate_rig,
)


def _frame(camera_id: str, frame: int = 40, ts: float = 4.0) -> CameraFrame:
    return CameraFrame(
        camera_id=camera_id,
        sensor_frame=frame,
        sim_timestamp=ts,
        config_version=PLACEHOLDER_VERSION,
        image=None,
    )


def test_placeholder_rig_covers_contract_order():
    specs = placeholder_specs()
    assert tuple(spec.camera_id for spec in specs) == DEFAULT_CAMERA_IDS
    assert len(specs) == 6
    # 占位外参必须能被一眼认出，不能冒充标定结果
    assert {spec.config_version for spec in specs} == {PLACEHOLDER_VERSION}
    # 共享测量只支持 roll=0
    assert all(spec.roll_deg == 0.0 for spec in specs)


def test_placeholder_rig_passes_validation():
    assert validate_rig(placeholder_specs()) == placeholder_specs()


def test_validate_rejects_missing_camera():
    specs = placeholder_specs()[:-1]
    with pytest.raises(ValueError, match="缺少相机"):
        validate_rig(specs)


def test_validate_rejects_duplicate_camera():
    specs = placeholder_specs()
    dup = specs + (specs[0],)
    with pytest.raises(ValueError, match="重复的 camera_id"):
        validate_rig(dup)


def test_validate_rejects_unknown_camera():
    specs = placeholder_specs()
    extra = dataclasses.replace(specs[0], camera_id="roof_top")
    with pytest.raises(ValueError, match="契约外的相机"):
        validate_rig(specs + (extra,))


def test_validate_rejects_yaw_contradicting_role():
    """front 是朝前角色，yaw 写 180 必须被拦——否则拍到的图方向全错。"""
    specs = list(placeholder_specs())
    front = dataclasses.replace(specs[0], yaw_deg=180.0)
    specs[0] = front
    with pytest.raises(ValueError, match="yaw"):
        validate_rig(specs)


def test_validate_rejects_empty():
    with pytest.raises(ValueError, match="相机配置为空"):
        validate_rig(())


def test_assemble_keeps_contract_order_and_skips_missing():
    captured = {
        "rear": _frame("rear"),
        "front": _frame("front"),
    }
    result = assemble_multi_camera_frame(40, 4.0, captured)
    # 只保留有的，但顺序必须回到契约顺序（front 在 rear 前）
    assert tuple(frame.camera_id for frame in result.frames) == ("front", "rear")
    assert result.target_frame == 40
    assert result.sim_timestamp == 4.0


def test_assemble_carries_ego_pose():
    pose = EgoPose(
        sensor_frame=40,
        sim_timestamp=4.0,
        x_m=1.0,
        y_m=2.0,
        z_m=0.0,
        roll_deg=0.0,
        pitch_deg=0.0,
        yaw_deg=90.0,
    )
    result = assemble_multi_camera_frame(40, 4.0, {}, ego_pose=pose)
    assert result.ego_pose is pose
    assert result.frames == ()


def test_assemble_rejects_key_mismatch():
    """键和帧里的 camera_id 不一致，说明回调绑错了相机，必须报错。"""
    with pytest.raises(ValueError, match="camera_id 与键不一致"):
        assemble_multi_camera_frame(40, 4.0, {"front": _frame("rear")})


def test_missing_camera_ids_reports_gap():
    captured = {"front": _frame("front"), "left_rear": _frame("left_rear")}
    missing = missing_camera_ids(captured)
    assert set(missing) == set(DEFAULT_CAMERA_IDS) - {"front", "left_rear"}
    assert missing_camera_ids({cid: _frame(cid) for cid in DEFAULT_CAMERA_IDS}) == ()
