"""六相机 BEV 的加法契约，不改变既有单相机 Observation。"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from ..perception.camera import PinholeCamera

EGO_COORDINATE_FRAME = "ego_x_forward_y_right_z_up"
CAMERA_LAYOUT = (
    ("front", "front_roof", "forward"),
    ("rear", "rear_roof", "backward"),
    ("left_front", "left_front_roof", "backward"),
    ("right_front", "right_front_roof", "backward"),
    ("left_rear", "left_rear_roof", "forward"),
    ("right_rear", "right_rear_roof", "forward"),
)
DEFAULT_CAMERA_IDS = tuple(item[0] for item in CAMERA_LAYOUT)


def frame_image_to_rgb(image: Any) -> Any:
    """把 ``CameraFrame.image`` 统一成 RGB ndarray（消费端调用）。

    传感器回调里只存原始 CARLA Image —— 0.9.16 在 sensor 回调线程里做
    ``np.frombuffer(image.raw_data)`` 会原生崩溃（0xC0000409/段错误），
    所以转换延迟到主线程的消费端。已是 ndarray（重放/单测）则原样返回；
    没有 ``raw_data``（如重放引用）也原样返回，由调用方决定怎么处理。
    """
    import numpy as np

    if image is None or isinstance(image, np.ndarray):
        return image
    raw_data = getattr(image, "raw_data", None)
    if raw_data is None:
        return image
    raw = np.frombuffer(raw_data, dtype=np.uint8)
    bgra = raw.reshape((image.height, image.width, 4))
    return bgra[:, :, :3][:, :, ::-1].copy()


@dataclass(frozen=True)
class CameraSpec:
    """实际相机安装参数；平移单位为米，角度单位为度。"""

    camera_id: str
    mount_role: str
    width: int
    height: int
    fov_deg: float
    x_m: float
    y_m: float
    z_m: float
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    config_version: str = "v1"

    def __post_init__(self) -> None:
        if not self.camera_id or not self.mount_role or not self.config_version:
            raise ValueError("camera_id、mount_role 和 config_version 不能为空")
        if self.width <= 0 or self.height <= 0:
            raise ValueError("图像宽高必须为正数")
        values = (
            self.fov_deg,
            self.x_m,
            self.y_m,
            self.z_m,
            self.roll_deg,
            self.pitch_deg,
            self.yaw_deg,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError("相机内外参必须为有限数")
        if not 0.0 < self.fov_deg < 180.0:
            raise ValueError("fov_deg 必须在 (0, 180) 内")
        if self.z_m <= 0.0:
            raise ValueError("相机高度 z_m 必须为正数")

    def pinhole(self) -> PinholeCamera:
        if abs(self.roll_deg) > 1e-9:
            raise ValueError("当前共享测量只支持 roll=0，非零 roll 需先扩展测量模型")
        return PinholeCamera(
            width=self.width,
            height=self.height,
            fov_deg=self.fov_deg,
            height_m=self.z_m,
            pitch_deg=self.pitch_deg,
        )

    def as_dict(self) -> dict:
        return {
            "camera_id": self.camera_id,
            "mount_role": self.mount_role,
            "width": self.width,
            "height": self.height,
            "fov_deg": self.fov_deg,
            "translation_m": [self.x_m, self.y_m, self.z_m],
            "rotation_deg": [self.roll_deg, self.pitch_deg, self.yaw_deg],
            "config_version": self.config_version,
            "coordinate_frame": EGO_COORDINATE_FRAME,
            "angle_convention": "CARLA degrees; negative pitch looks down",
        }


@dataclass(frozen=True)
class CameraFrame:
    """传感器回调必须保留的身份；image 可为真实 RGB 或重放引用。"""

    camera_id: str
    sensor_frame: int
    sim_timestamp: float
    config_version: str
    image: Optional[Any] = None
    image_id: Optional[str] = None
    valid: bool = True
    invalid_reason: Optional[str] = None

    def __post_init__(self) -> None:
        if not self.camera_id or not self.config_version:
            raise ValueError("CameraFrame 的 camera_id 和 config_version 不能为空")
        if self.sensor_frame < 0:
            raise ValueError("sensor_frame 不能为负数")
        if not math.isfinite(float(self.sim_timestamp)):
            raise ValueError("CameraFrame 仿真时刻必须为有限数")
        if not self.valid and not self.invalid_reason:
            raise ValueError("无效 CameraFrame 必须给出 invalid_reason")

    def identity_dict(self) -> dict:
        return {
            "camera_id": self.camera_id,
            "sensor_frame": self.sensor_frame,
            "sim_timestamp": self.sim_timestamp,
            "config_version": self.config_version,
            "image_id": self.image_id,
            "valid": self.valid,
            "invalid_reason": self.invalid_reason,
        }


@dataclass(frozen=True)
class EgoPose:
    """自车定位状态，与障碍物真值分离。"""

    sensor_frame: int
    sim_timestamp: float
    x_m: float
    y_m: float
    z_m: float
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    coordinate_frame: str = "carla_world"
    config_version: str = "v1"

    def __post_init__(self) -> None:
        if self.sensor_frame < 0 or not math.isfinite(float(self.sim_timestamp)):
            raise ValueError("EgoPose 帧号或仿真时刻非法")
        values = (
            self.x_m,
            self.y_m,
            self.z_m,
            self.roll_deg,
            self.pitch_deg,
            self.yaw_deg,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError("EgoPose 位姿必须为有限数")
        if not self.coordinate_frame or not self.config_version:
            raise ValueError("EgoPose 坐标系和配置版本不能为空")

    def as_dict(self) -> dict:
        return {
            "sensor_frame": self.sensor_frame,
            "sim_timestamp": self.sim_timestamp,
            "position_m": [self.x_m, self.y_m, self.z_m],
            "rotation_deg": [self.roll_deg, self.pitch_deg, self.yaw_deg],
            "coordinate_frame": self.coordinate_frame,
            "config_version": self.config_version,
        }


@dataclass(frozen=True)
class MultiCameraFrame:
    """一个世界 snapshot 对应的候选相机帧集合，允许包含迟到或过期帧。"""

    target_frame: int
    sim_timestamp: float
    frames: Tuple[CameraFrame, ...]
    ego_pose: Optional[EgoPose] = None

    def __post_init__(self) -> None:
        if self.target_frame < 0 or not math.isfinite(float(self.sim_timestamp)):
            raise ValueError("MultiCameraFrame 目标帧号或仿真时刻非法")


def camera_spec_map(specs: Tuple[CameraSpec, ...]) -> Dict[str, CameraSpec]:
    result: Dict[str, CameraSpec] = {}
    for spec in specs:
        if spec.camera_id in result:
            raise ValueError("重复的 camera_id: %s" % spec.camera_id)
        result[spec.camera_id] = spec
    if not result:
        raise ValueError("至少需要一个 CameraSpec")
    return result
