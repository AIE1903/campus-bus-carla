"""检测框到车体系距离的共享纯测量入口。"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Optional

from ..config import (
    CLIPPED_BOTTOM_MARGIN_PX,
    CLIPPED_MIN_BOX_HEIGHT_FRAC,
    CLIPPED_TARGET_DISTANCE_M,
)
from .camera import PinholeCamera
from .yolo import Detection

#: ``from_dict`` 必须拿到的字段；其余字段允许缺省（旧日志没有新增字段）。
_REQUIRED_MEASUREMENT_KEYS = (
    "class_id",
    "class_name",
    "confidence",
    "bbox",
)


def _optional_float(value: object, key: str) -> Optional[float]:
    """坐标字段允许 None；有值时必须是有限的数，不能把字符串带进规则层。"""
    if value is None:
        return None
    try:
        number = float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{key} 必须是数或 null，得到 {value!r}") from exc
    if not math.isfinite(number):
        raise ValueError(f"{key} 必须是有限数，得到 {value!r}")
    return number


@dataclass(frozen=True)
class DetectionMeasurement:
    """单个检测的原始几何估计与规则层控制采用值。"""

    detection: Detection
    raw_distance_m: Optional[float]
    raw_lateral_m: Optional[float]
    distance_m: Optional[float]
    lateral_m: Optional[float]
    in_corridor: bool
    clipped: bool = False
    invalid_reason: Optional[str] = None

    def as_dict(self) -> dict:
        det = self.detection
        return {
            "class_id": det.class_id,
            "class_name": det.class_name,
            "confidence": det.confidence,
            "bbox": [det.x1, det.y1, det.x2, det.y2],
            "ground_contact_px": [det.center_x, det.bottom],
            "raw_distance_m": self.raw_distance_m,
            "raw_lateral_m": self.raw_lateral_m,
            "distance_m": self.distance_m,
            "lateral_m": self.lateral_m,
            "in_corridor": self.in_corridor,
            "clipped": self.clipped,
            "invalid_reason": self.invalid_reason,
        }
    @classmethod
    def from_dict(cls, data: dict) -> "DetectionMeasurement":
        """从记录反序列化；缺字段或类型不对时抛 ValueError，不静默填默认值。

        重放链路依赖这条校验：旧日志缺 ``bbox`` 之类字段时，如果静默变成
        全 0 的检测框，重放会跑出一个「看起来成功但语义错」的动作序列，
        比直接拒绝更糟。
        """
        if not isinstance(data, dict):
            raise ValueError(f"测量记录必须是对象，得到 {type(data).__name__}")
        for key in _REQUIRED_MEASUREMENT_KEYS:
            if key not in data:
                raise ValueError(f"测量记录缺少必需字段: {key}")
        bbox = data["bbox"]
        if not isinstance(bbox, (list, tuple)) or len(bbox) < 4:
            raise ValueError(f"测量记录的 bbox 必须为 4 个数的序列，得到 {bbox!r}")
        try:
            detection = Detection(
                class_id=int(data["class_id"]),
                class_name=str(data["class_name"]),
                confidence=float(data["confidence"]),
                x1=float(bbox[0]),
                y1=float(bbox[1]),
                x2=float(bbox[2]),
                y2=float(bbox[3]),
            )
            return cls(
                detection=detection,
                raw_distance_m=_optional_float(data.get("raw_distance_m"), "raw_distance_m"),
                raw_lateral_m=_optional_float(data.get("raw_lateral_m"), "raw_lateral_m"),
                distance_m=_optional_float(data.get("distance_m"), "distance_m"),
                lateral_m=_optional_float(data.get("lateral_m"), "lateral_m"),
                in_corridor=bool(data.get("in_corridor", False)),
                clipped=bool(data.get("clipped", False)),
                invalid_reason=data.get("invalid_reason"),
            )
        except (TypeError, ValueError) as exc:
            raise ValueError(f"测量记录字段非法: {exc}") from exc


def measure_detection(
    detection: Detection,
    camera: PinholeCamera,
    corridor_half_width_m: float,
    clipped_min_box_height_frac: float = CLIPPED_MIN_BOX_HEIGHT_FRAC,
    clipped_target_distance_m: float = CLIPPED_TARGET_DISTANCE_M,
    clipped_bottom_margin_px: float = CLIPPED_BOTTOM_MARGIN_PX,
) -> DetectionMeasurement:
    raw_distance = camera.distance_from_bottom(detection.bottom)
    if raw_distance is None:
        return DetectionMeasurement(
            detection=detection,
            raw_distance_m=None,
            raw_lateral_m=None,
            distance_m=None,
            lateral_m=None,
            in_corridor=False,
            invalid_reason="bottom_edge_geometry",
        )

    raw_lateral = (
        (detection.center_x - camera.width / 2.0) * raw_distance / camera.focal_px
    )
    box_is_large = detection.height >= clipped_min_box_height_frac * camera.height
    bottom_near_edge = detection.bottom >= camera.height - clipped_bottom_margin_px
    clipped = bottom_near_edge and box_is_large
    control_distance = (
        min(raw_distance, clipped_target_distance_m) if clipped else raw_distance
    )
    control_lateral = (
        (detection.center_x - camera.width / 2.0) * control_distance / camera.focal_px
    )
    return DetectionMeasurement(
        detection=detection,
        raw_distance_m=raw_distance,
        raw_lateral_m=raw_lateral,
        distance_m=control_distance,
        lateral_m=control_lateral,
        in_corridor=abs(control_lateral) <= corridor_half_width_m,
        clipped=clipped,
    )


def measure_detections(
    detections: Iterable[Detection],
    camera: PinholeCamera,
    corridor_half_width_m: float,
) -> List[DetectionMeasurement]:
    return [measure_detection(det, camera, corridor_half_width_m) for det in detections]
