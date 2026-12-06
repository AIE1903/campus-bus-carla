"""六相机目标级几何 BEV；同帧融合不生成跨帧 Track。"""

from .contracts import (
    CAMERA_LAYOUT,
    DEFAULT_CAMERA_IDS,
    EGO_COORDINATE_FRAME,
    CameraFrame,
    CameraSpec,
    EgoPose,
    MultiCameraFrame,
)
from .fusion import BevFusionEngine, BevObject, BevResult
from .history import CameraHistory
from .geometry import (
    camera_ground_to_vehicle,
    project_vehicle_ground_point,
    vehicle_to_camera_ground,
)
from .sync import SyncResult, synchronize_frames

__all__ = [
    "BevFusionEngine",
    "BevObject",
    "BevResult",
    "CAMERA_LAYOUT",
    "CameraHistory",
    "CameraFrame",
    "CameraSpec",
    "DEFAULT_CAMERA_IDS",
    "EGO_COORDINATE_FRAME",
    "EgoPose",
    "MultiCameraFrame",
    "SyncResult",
    "camera_ground_to_vehicle",
    "project_vehicle_ground_point",
    "synchronize_frames",
    "vehicle_to_camera_ground",
]
