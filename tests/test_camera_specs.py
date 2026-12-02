"""六路校巴相机提案的纯 Python 测试：不需要 CARLA，也不需要 GPU。"""

from __future__ import annotations

import dataclasses
import importlib.util
import json
import sys
import types

import pytest

try:  # 有 BEV 契约时复用契约类；独立分支（尚未合入 BEV）时用字段兼容兜底
    from campus_vla.bev.contracts import CAMERA_LAYOUT, DEFAULT_CAMERA_IDS, CameraSpec
except ImportError:  # pragma: no cover - 随基线不同而走
    from campus_vla.sim.camera_specs import (
        CAMERA_LAYOUT,
        DEFAULT_CAMERA_IDS,
        FallbackCameraSpec as CameraSpec,
    )

from campus_vla.config import (
    CAMERA_FOV,
    CAMERA_HEIGHT,
    CAMERA_PITCH_DEG,
    CAMERA_WIDTH,
)
from campus_vla.sim import camera_specs as camera_specs_module
from campus_vla.sim.camera_specs import (
    BEV_CONTRACT_AVAILABLE,
    BUS_HEIGHT_M,
    BUS_LENGTH_M,
    BUS_WIDTH_M,
    PROPOSED_VERSION,
    ROOF_MOUNT_Z_M,
    FallbackCameraSpec,
    bus_camera_specs,
    specs_as_dicts,
    validate_specs,
)


def _specs():
    return validate_specs(bus_camera_specs())


def _fake_spec(source, **overrides):
    """绕过 CameraSpec 的构造校验，专测 validate_specs 自己的检查。"""
    values = {
        "camera_id": source.camera_id,
        "mount_role": source.mount_role,
        "width": source.width,
        "height": source.height,
        "fov_deg": source.fov_deg,
        "x_m": source.x_m,
        "y_m": source.y_m,
        "z_m": source.z_m,
        "roll_deg": source.roll_deg,
        "pitch_deg": source.pitch_deg,
        "yaw_deg": source.yaw_deg,
        "config_version": source.config_version,
        "as_dict": source.as_dict,
    }
    values.update(overrides)
    return types.SimpleNamespace(**values)


def test_bus_proposal_covers_contract_order():
    specs = _specs()
    assert len(specs) == 6
    assert tuple(spec.camera_id for spec in specs) == DEFAULT_CAMERA_IDS
    assert tuple(spec.camera_id for spec in specs) == (
        "front",
        "rear",
        "left_front",
        "right_front",
        "left_rear",
        "right_rear",
    )


def test_bus_proposal_has_its_own_version_never_placeholder():
    specs = _specs()
    assert {spec.config_version for spec in specs} == {PROPOSED_VERSION}
    assert PROPOSED_VERSION == "bus-proposed-v2"
    # 提案值必须能和 C 侧占位值区分开，不能冒充标定结果
    assert PROPOSED_VERSION != "placeholder-v1"


@pytest.mark.skipif(not BEV_CONTRACT_AVAILABLE, reason="BEV contract not present on this base")
def test_bus_proposal_reuses_bev_contract_camera_spec():
    """有 BEV 契约时必须复用契约类，不能再造一套字段定义。"""
    assert BEV_CONTRACT_AVAILABLE is True
    assert camera_specs_module.CameraSpec is CameraSpec
    specs = _specs()
    assert all(isinstance(spec, CameraSpec) for spec in specs)


def test_bus_proposal_geometry_fits_the_12m_bus():
    specs = _specs()
    half_length = BUS_LENGTH_M / 2.0
    half_width = BUS_WIDTH_M / 2.0
    for spec in specs:
        assert abs(spec.x_m) < half_length, spec.camera_id
        assert abs(spec.y_m) < half_width, spec.camera_id
        assert spec.z_m == pytest.approx(ROOF_MOUNT_Z_M)
        assert spec.z_m > BUS_HEIGHT_M
        assert spec.roll_deg == 0.0
        assert 0.0 < spec.fov_deg < 180.0
        assert spec.width == CAMERA_WIDTH
        assert spec.height == CAMERA_HEIGHT


def test_bus_proposal_front_matches_existing_single_camera_config():
    """前视是既有单目链路的主相机，提案值必须与 config 对齐。"""
    front = _specs()[0]
    assert front.fov_deg == pytest.approx(CAMERA_FOV)
    assert front.pitch_deg == pytest.approx(CAMERA_PITCH_DEG)
    assert front.yaw_deg == 0.0
    assert front.x_m > 0.0
    assert front.y_m == 0.0


def test_bus_proposal_yaw_matches_contract_facing():
    specs = {spec.camera_id: spec for spec in _specs()}
    for camera_id, mount_role, facing in CAMERA_LAYOUT:
        spec = specs[camera_id]
        assert spec.mount_role == mount_role
        if facing == "forward":
            assert spec.yaw_deg % 360.0 == pytest.approx(0.0)
        else:
            assert spec.yaw_deg % 360.0 == pytest.approx(180.0)


def test_validate_specs_returns_contract_order_regardless_of_input_order():
    specs = bus_camera_specs()
    shuffled = (specs[3], specs[0], specs[5], specs[2], specs[1], specs[4])
    ordered = validate_specs(shuffled)
    assert tuple(spec.camera_id for spec in ordered) == DEFAULT_CAMERA_IDS


def test_validate_specs_rejects_empty():
    with pytest.raises(ValueError, match="相机配置为空"):
        validate_specs(())


def test_validate_specs_rejects_missing_camera():
    with pytest.raises(ValueError, match="缺少相机"):
        validate_specs(bus_camera_specs()[:-1])


def test_validate_specs_rejects_duplicate_camera():
    specs = bus_camera_specs()
    with pytest.raises(ValueError, match="重复的 camera_id"):
        validate_specs(specs + (specs[0],))


def test_validate_specs_rejects_unknown_camera():
    specs = bus_camera_specs()
    extra = dataclasses.replace(specs[0], camera_id="roof_top")
    with pytest.raises(ValueError, match="契约外的相机"):
        validate_specs(specs + (extra,))


def test_validate_specs_rejects_unknown_mount_role():
    specs = list(bus_camera_specs())
    specs[0] = dataclasses.replace(specs[0], mount_role="roof_special")
    with pytest.raises(ValueError, match="未知的 mount_role"):
        validate_specs(specs)


@pytest.mark.parametrize(
    "camera_id, yaw_deg",
    [("front", 180.0), ("rear", 0.0), ("left_front", 0.0), ("left_rear", 180.0)],
)
def test_validate_specs_rejects_yaw_contradicting_role(camera_id, yaw_deg):
    specs = list(bus_camera_specs())
    for index, spec in enumerate(specs):
        if spec.camera_id == camera_id:
            specs[index] = dataclasses.replace(spec, yaw_deg=yaw_deg)
    with pytest.raises(ValueError, match="yaw"):
        validate_specs(specs)


def test_validate_specs_rejects_nonzero_roll():
    specs = list(bus_camera_specs())
    specs[0] = dataclasses.replace(specs[0], roll_deg=2.5)
    with pytest.raises(ValueError, match="roll"):
        validate_specs(specs)


def test_validate_specs_rejects_nonpositive_z_even_for_fake_specs():
    specs = _specs()
    fake = _fake_spec(specs[0], z_m=0.0)
    with pytest.raises(ValueError, match="z_m"):
        validate_specs((fake,) + tuple(specs[1:]))


def test_validate_specs_yaw_tolerance_boundary():
    specs = list(bus_camera_specs())
    # left_front 是 backward 角色：偏离 180° 恰好 60° 仍应接受
    specs[2] = dataclasses.replace(specs[2], yaw_deg=120.0)
    validate_specs(specs)
    specs[2] = dataclasses.replace(specs[2], yaw_deg=119.0)
    with pytest.raises(ValueError, match="yaw"):
        validate_specs(specs)


def test_fallback_spec_is_field_compatible_with_contract():
    contract_fields = [field.name for field in dataclasses.fields(CameraSpec)]
    fallback_fields = [field.name for field in dataclasses.fields(FallbackCameraSpec)]
    assert fallback_fields == contract_fields

    contract = CameraSpec(
        camera_id="front",
        mount_role="front_roof",
        width=640,
        height=360,
        fov_deg=110.0,
        x_m=1.0,
        y_m=0.0,
        z_m=3.3,
        pitch_deg=-19.0,
        config_version="test-v1",
    )
    fallback = FallbackCameraSpec(**{field: getattr(contract, field) for field in contract_fields})
    assert fallback.as_dict() == contract.as_dict()


def test_fallback_specs_build_and_validate():
    specs = bus_camera_specs(spec_cls=FallbackCameraSpec)
    assert all(isinstance(spec, FallbackCameraSpec) for spec in specs)
    assert validate_specs(specs) == specs
    assert {spec.config_version for spec in specs} == {PROPOSED_VERSION}


def test_fallback_spec_is_serializable():
    payload = specs_as_dicts(bus_camera_specs(spec_cls=FallbackCameraSpec))
    assert len(payload) == 6
    encoded = json.loads(json.dumps(payload))
    assert encoded[0]["camera_id"] == "front"
    assert encoded[0]["coordinate_frame"] == "ego_x_forward_y_right_z_up"


def test_module_survives_standalone_load_with_fallbacks():
    """把文件单独加载（没有 campus_vla 包）时必须走后备实现而不是崩掉。"""
    path = camera_specs_module.__file__
    module_name = "camera_specs_standalone_under_test"
    spec = importlib.util.spec_from_file_location(module_name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    try:
        spec.loader.exec_module(module)
    finally:
        sys.modules.pop(module_name, None)

    assert module.BEV_CONTRACT_AVAILABLE is False
    specs = module.bus_camera_specs()
    assert len(specs) == 6
    assert all(isinstance(item, module.FallbackCameraSpec) for item in specs)
    assert module.validate_specs(specs) == specs
    assert {item.config_version for item in specs} == {module.PROPOSED_VERSION}


def test_bus_camera_specs_can_override_resolution_and_version():
    specs = bus_camera_specs(width=320, height=180, config_version="unit-test-v2")
    assert all(spec.width == 320 and spec.height == 180 for spec in specs)
    assert {spec.config_version for spec in specs} == {"unit-test-v2"}
    assert validate_specs(specs) == specs
