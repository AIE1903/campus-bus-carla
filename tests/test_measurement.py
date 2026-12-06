"""共享测量与 YOLO 基线跨 run 状态测试。"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.perception.camera import PinholeCamera
from campus_vla.perception.measurement import measure_detection
from campus_vla.perception.yolo import Detection
from campus_vla.vla.rule_yolo import YoloRuleVLA

CAM = PinholeCamera(width=640, height=360, fov_deg=90.0, height_m=1.6)


def _det(bottom: float, center_x: float = 320.0, height: float = 100.0) -> Detection:
    return Detection(
        class_id=2,
        class_name="car",
        confidence=0.9,
        x1=center_x - 20.0,
        y1=bottom - height,
        x2=center_x + 20.0,
        y2=bottom,
    )


def test_clipped_measurement_keeps_raw_and_control_values() -> None:
    measurement = measure_detection(_det(360.0), CAM, corridor_half_width_m=1.75)
    assert measurement.clipped
    assert measurement.raw_distance_m == pytest.approx(512.0 / 180.0)
    assert measurement.distance_m == pytest.approx(1.2)
    assert measurement.raw_distance_m > measurement.distance_m
    assert measurement.as_dict()["raw_distance_m"] == measurement.raw_distance_m


def test_bottom_edge_within_margin_counts_as_clipped() -> None:
    """实测 Town10：贴住障碍物时框底边 357/360，原来差 1 像素没触发裁切。"""
    measurement = measure_detection(_det(357.0), CAM, corridor_half_width_m=1.75)
    assert measurement.clipped
    assert measurement.distance_m == pytest.approx(1.2)
    assert measurement.raw_distance_m > measurement.distance_m


def test_box_away_from_bottom_edge_is_not_clipped() -> None:
    measurement = measure_detection(_det(330.0), CAM, corridor_half_width_m=1.75)
    assert not measurement.clipped
    assert measurement.distance_m == pytest.approx(measurement.raw_distance_m)


def test_invalid_measurement_has_reason_instead_of_zero() -> None:
    measurement = measure_detection(_det(CAM.horizon_v), CAM, corridor_half_width_m=1.75)
    assert measurement.distance_m is None
    assert measurement.lateral_m is None
    assert measurement.invalid_reason == "bottom_edge_geometry"


def test_yolo_reset_clears_cross_run_hazard_state() -> None:
    adapter = YoloRuleVLA.__new__(YoloRuleVLA)
    adapter._instruction = ""
    adapter._last_hazard_distance = 2.0
    adapter._lost_frames = 20
    adapter._warmed = True
    adapter.reset("new run")
    assert adapter._instruction == "new run"
    assert adapter._last_hazard_distance is None
    assert adapter._lost_frames == 0
