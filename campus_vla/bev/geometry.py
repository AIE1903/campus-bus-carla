"""共享测量的相机地面坐标与统一自车地面坐标变换。"""

from __future__ import annotations

import math
from typing import Tuple

from .contracts import CameraSpec


def camera_ground_to_vehicle(
    spec: CameraSpec,
    forward_m: float,
    lateral_m: float,
) -> Tuple[float, float]:
    """相机前向／右向地面点转到 x 向前、y 向右的自车系。"""
    if not all(math.isfinite(float(value)) for value in (forward_m, lateral_m)):
        raise ValueError("地面坐标必须为有限数")
    yaw = math.radians(spec.yaw_deg)
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return (
        spec.x_m + cosine * forward_m - sine * lateral_m,
        spec.y_m + sine * forward_m + cosine * lateral_m,
    )


def vehicle_to_camera_ground(
    spec: CameraSpec,
    x_m: float,
    y_m: float,
) -> Tuple[float, float]:
    """自车地面点转回相机前向／右向坐标。"""
    if not all(math.isfinite(float(value)) for value in (x_m, y_m)):
        raise ValueError("地面坐标必须为有限数")
    dx = x_m - spec.x_m
    dy = y_m - spec.y_m
    yaw = math.radians(spec.yaw_deg)
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return (
        cosine * dx + sine * dy,
        -sine * dx + cosine * dy,
    )


def project_vehicle_ground_point(
    spec: CameraSpec,
    x_m: float,
    y_m: float,
) -> Tuple[float, float]:
    """为合成测试生成接地点像素，不代表目标一定在图像范围内。"""
    forward, lateral = vehicle_to_camera_ground(spec, x_m, y_m)
    if forward <= 0.0:
        raise ValueError("目标不在相机前方，无法用当前接地点模型投影")
    camera = spec.pinhole()
    return (
        camera.width / 2.0 + lateral * camera.focal_px / forward,
        camera.bottom_for_distance(forward),
    )
