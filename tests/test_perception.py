"""感知层的几何与过滤逻辑单测。

不需要 CARLA、不需要 GPU、不需要模型权重——只测数学和纯函数。
"""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.perception.camera import PinholeCamera
from campus_vla.perception.yolo import Detection, YoloDetector

#: 与 config.py 里的相机参数一致
CAM = PinholeCamera(width=640, height=360, fov_deg=90.0, height_m=1.6)


def _det(class_name, x1, y1, x2, y2, conf=0.9, class_id=2):
    return Detection(class_id=class_id, class_name=class_name,
                     confidence=conf, x1=x1, y1=y1, x2=x2, y2=y2)


# ---------------------------------------------------------------- 相机模型

def test_focal_length_for_90_degree_fov():
    """水平 90° 视场、宽 640 → 焦距正好 320 px。"""
    assert CAM.focal_px == pytest.approx(320.0, rel=1e-6)


def test_horizon_is_image_center_without_pitch():
    assert CAM.horizon_v == pytest.approx(180.0)


def test_distance_roundtrip():
    """distance → 底边 → distance 要闭合。"""
    for d in (5.0, 10.0, 25.0):
        bottom = CAM.bottom_for_distance(d)
        assert CAM.distance_from_bottom(bottom) == pytest.approx(d, rel=1e-6)


def test_closer_objects_have_lower_bottom_edge():
    """越近的东西，底边在画面里越靠下。"""
    near = CAM.bottom_for_distance(5.0)
    far = CAM.bottom_for_distance(25.0)
    assert near > far > CAM.horizon_v


def test_returns_none_too_close_to_horizon():
    """底边贴着地平线 → 距离不可信，返回 None 而不是一个天文数字。"""
    assert CAM.distance_from_bottom(CAM.horizon_v + 0.5) is None
    assert CAM.distance_from_bottom(CAM.horizon_v - 10) is None


def test_returns_none_beyond_max_distance():
    """距离超过上限也返回 None，避免把远处噪点当成 200 m 外的障碍。"""
    assert CAM.distance_from_bottom(CAM.bottom_for_distance(500.0), max_distance_m=200.0) is None


def test_invalid_camera_arguments():
    with pytest.raises(ValueError):
        PinholeCamera(width=640, height=360, fov_deg=0.0, height_m=1.6)
    with pytest.raises(ValueError):
        PinholeCamera(width=640, height=360, fov_deg=90.0, height_m=0.0)


def test_known_distance_sanity():
    """手算校验：10 m 处底边应离地平线 f*H/d = 320*1.6/10 = 51.2 px。"""
    assert CAM.bottom_for_distance(10.0) - CAM.horizon_v == pytest.approx(51.2, rel=1e-6)


# ---------------------------------------------------------------- 类别过滤

def test_filter_keeps_only_obstacle_classes():
    dets = [
        _det("car", 10, 10, 50, 50),
        _det("refrigerator", 60, 60, 90, 90),
        _det("person", 100, 100, 120, 160),
    ]
    kept = YoloDetector.filter_classes(dets)
    assert [d.class_name for d in kept] == ["car", "person"]


def test_filter_with_empty_input():
    assert YoloDetector.filter_classes([]) == []


# ---------------------------------------------------------------- 框的几何

def test_detection_properties():
    d = _det("car", 100.0, 50.0, 200.0, 150.0)
    assert d.width == 100.0
    assert d.height == 100.0
    assert d.center_x == 150.0
    assert d.bottom == 150.0
