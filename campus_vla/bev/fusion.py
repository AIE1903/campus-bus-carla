"""每路共享测量、车体系定位与同帧目标级融合。"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Dict, List, Mapping, Optional, Sequence, Tuple

from ..perception.measurement import DetectionMeasurement, measure_detection
from ..perception.yolo import Detection
from .contracts import CameraSpec, MultiCameraFrame, camera_spec_map
from .geometry import camera_ground_to_vehicle
from .sync import SyncResult, synchronize_frames

FUSION_METHOD = "class_constrained_mean_centroid_v1"


@dataclass(frozen=True)
class MeasuredDetection:
    camera_id: str
    detection_index: int
    measurement: DetectionMeasurement
    bev_x_m: Optional[float]
    bev_y_m: Optional[float]
    invalid_reason: Optional[str] = None

    def as_dict(self) -> dict:
        return {
            "camera_id": self.camera_id,
            "detection_index": self.detection_index,
            "measurement": self.measurement.as_dict(),
            "bev_x_m": self.bev_x_m,
            "bev_y_m": self.bev_y_m,
            "invalid_reason": self.invalid_reason,
        }


@dataclass(frozen=True)
class CameraMeasurements:
    camera_id: str
    frame_identity: dict
    detections: Tuple[MeasuredDetection, ...]

    def as_dict(self) -> dict:
        return {
            "camera_id": self.camera_id,
            "frame": self.frame_identity,
            "detections": [item.as_dict() for item in self.detections],
        }


@dataclass(frozen=True)
class SourceDetection:
    camera_id: str
    detection_index: int

    def as_dict(self) -> dict:
        return {
            "camera_id": self.camera_id,
            "detection_index": self.detection_index,
        }


@dataclass(frozen=True)
class BevObject:
    """frame_local_object_id 只在当前帧内有效，不是跨帧 track_id。"""

    frame_local_object_id: str
    class_name: str
    bev_x_m: float
    bev_y_m: float
    source_camera_ids: Tuple[str, ...]
    sources: Tuple[SourceDetection, ...]
    max_confidence: float
    merge_distance_m: float
    fusion_method: str = FUSION_METHOD

    def as_dict(self) -> dict:
        return {
            "frame_local_object_id": self.frame_local_object_id,
            "class_name": self.class_name,
            "bev_x_m": self.bev_x_m,
            "bev_y_m": self.bev_y_m,
            "source_camera_ids": list(self.source_camera_ids),
            "sources": [source.as_dict() for source in self.sources],
            "max_confidence": self.max_confidence,
            "merge_distance_m": self.merge_distance_m,
            "fusion_method": self.fusion_method,
        }


@dataclass(frozen=True)
class BevResult:
    sample_id: str
    sensor_frame: int
    sim_timestamp: float
    status: str
    sync: SyncResult
    cameras: Tuple[CameraMeasurements, ...]
    objects: Tuple[BevObject, ...]
    errors: Dict[str, str]
    timing_ms: Dict[str, object]
    camera_specs: Tuple[dict, ...]
    ego_pose: Optional[dict] = None

    @property
    def complete(self) -> bool:
        return self.status == "complete"

    def as_dict(self) -> dict:
        return {
            "sample_id": self.sample_id,
            "sensor_frame": self.sensor_frame,
            "sim_timestamp": self.sim_timestamp,
            "status": self.status,
            "sync": self.sync.as_dict(),
            "ego_pose": self.ego_pose,
            "cameras": [camera.as_dict() for camera in self.cameras],
            "objects": [item.as_dict() for item in self.objects],
            "errors": dict(self.errors),
            "timing_ms": self.timing_ms,
            "camera_specs": list(self.camera_specs),
        }

    def summary_dict(self) -> dict:
        return {
            "sample_id": self.sample_id,
            "status": self.status,
            "measured_detections": sum(len(camera.detections) for camera in self.cameras),
            "valid_detections": sum(
                item.bev_x_m is not None
                for camera in self.cameras
                for item in camera.detections
            ),
            "fused_objects": len(self.objects),
            "duplicate_sources_merged": sum(
                len(item.sources) - 1 for item in self.objects
            ),
            "errors": dict(self.errors),
            "timing_ms": self.timing_ms,
        }


class BevFusionEngine:
    """无跨帧状态的六路处理器；实际图像检测与耗时由调用方提供。"""

    def __init__(
        self,
        specs: Sequence[CameraSpec],
        merge_distance_m: float = 1.0,
    ) -> None:
        self.specs = tuple(specs)
        self._spec_by_id = camera_spec_map(self.specs)
        if not math.isfinite(float(merge_distance_m)) or merge_distance_m <= 0.0:
            raise ValueError("merge_distance_m 必须为正的有限数")
        self.merge_distance_m = float(merge_distance_m)

    def process(
        self,
        batch: MultiCameraFrame,
        detections_by_camera: Mapping[str, Sequence[Detection]],
        detection_ms: Optional[Mapping[str, float]] = None,
        detection_errors: Optional[Mapping[str, str]] = None,
    ) -> BevResult:
        unknown = set(detections_by_camera) - set(self._spec_by_id)
        if unknown:
            raise ValueError("检测结果包含未声明相机: %s" % sorted(unknown))
        detection_errors = dict(detection_errors or {})
        unknown_errors = set(detection_errors) - set(self._spec_by_id)
        if unknown_errors:
            raise ValueError("检测异常包含未声明相机: %s" % sorted(unknown_errors))
        detection_times = self._detection_times(detection_ms or {})
        sync_started = time.perf_counter()
        sync = synchronize_frames(
            batch.frames,
            self.specs,
            batch.target_frame,
            batch.sim_timestamp,
        )
        sync_ms = (time.perf_counter() - sync_started) * 1000.0
        timing: Dict[str, object] = {
            "detection_by_camera": detection_times,
            "synchronization": sync_ms,
            "fusion": 0.0,
            "render": None,
        }
        if not sync.complete:
            return self._result(batch, sync, (), (), dict(sync.excluded), timing)

        fusion_started = time.perf_counter()
        camera_results = []
        errors: Dict[str, str] = {}
        for frame in sync.frames:
            if frame.camera_id in detection_errors:
                errors[frame.camera_id] = detection_errors[frame.camera_id]
                continue
            if frame.camera_id not in detections_by_camera:
                errors[frame.camera_id] = "detections_not_run"
                continue
            camera_results.append(self._measure_camera(
                frame.camera_id,
                frame.identity_dict(),
                detections_by_camera[frame.camera_id],
            ))
        objects: Tuple[BevObject, ...] = ()
        if not errors:
            objects = self._merge(camera_results, batch.target_frame)
        timing["fusion"] = (time.perf_counter() - fusion_started) * 1000.0
        return self._result(
            batch,
            sync,
            tuple(camera_results),
            objects,
            errors,
            timing,
        )

    def _detection_times(self, values: Mapping[str, float]) -> Dict[str, float]:
        unknown = set(values) - set(self._spec_by_id)
        if unknown:
            raise ValueError("检测耗时包含未声明相机: %s" % sorted(unknown))
        result = {}
        for camera_id, value in values.items():
            if not math.isfinite(float(value)) or value < 0.0:
                raise ValueError("检测耗时必须为非负有限数")
            result[camera_id] = float(value)
        return result

    def _measure_camera(
        self,
        camera_id: str,
        frame_identity: dict,
        detections: Sequence[Detection],
    ) -> CameraMeasurements:
        spec = self._spec_by_id[camera_id]
        camera = spec.pinhole()
        measured = []
        for index, detection in enumerate(detections):
            measurement = measure_detection(
                detection,
                camera,
                corridor_half_width_m=float("inf"),
            )
            x_m: Optional[float] = None
            y_m: Optional[float] = None
            invalid_reason = measurement.invalid_reason
            if measurement.raw_distance_m is not None and measurement.raw_lateral_m is not None:
                if all(math.isfinite(float(value)) for value in (
                    measurement.raw_distance_m,
                    measurement.raw_lateral_m,
                )):
                    x_m, y_m = camera_ground_to_vehicle(
                        spec,
                        measurement.raw_distance_m,
                        measurement.raw_lateral_m,
                    )
                else:
                    invalid_reason = "non_finite_measurement"
            measured.append(MeasuredDetection(
                camera_id=camera_id,
                detection_index=index,
                measurement=measurement,
                bev_x_m=x_m,
                bev_y_m=y_m,
                invalid_reason=invalid_reason,
            ))
        return CameraMeasurements(
            camera_id=camera_id,
            frame_identity=frame_identity,
            detections=tuple(measured),
        )

    def _merge(
        self,
        cameras: Sequence[CameraMeasurements],
        target_frame: int,
    ) -> Tuple[BevObject, ...]:
        valid = [
            item
            for camera in cameras
            for item in camera.detections
            if item.bev_x_m is not None and item.bev_y_m is not None
        ]
        clusters: List[List[MeasuredDetection]] = []
        for item in valid:
            candidates = []
            for index, cluster in enumerate(clusters):
                if cluster[0].measurement.detection.class_name != item.measurement.detection.class_name:
                    continue
                if any(source.camera_id == item.camera_id for source in cluster):
                    continue
                center_x, center_y = self._centroid(cluster)
                distance = math.hypot(
                    float(item.bev_x_m) - center_x,
                    float(item.bev_y_m) - center_y,
                )
                if distance <= self.merge_distance_m:
                    candidates.append((distance, index))
            if candidates:
                _, selected = min(candidates)
                clusters[selected].append(item)
            else:
                clusters.append([item])

        clusters.sort(key=self._cluster_sort_key)
        objects = []
        for index, cluster in enumerate(clusters):
            x_m, y_m = self._centroid(cluster)
            sources = tuple(sorted(
                (
                    SourceDetection(item.camera_id, item.detection_index)
                    for item in cluster
                ),
                key=lambda source: (source.camera_id, source.detection_index),
            ))
            objects.append(BevObject(
                frame_local_object_id="frame:%d:object:%d" % (target_frame, index),
                class_name=cluster[0].measurement.detection.class_name,
                bev_x_m=x_m,
                bev_y_m=y_m,
                source_camera_ids=tuple(source.camera_id for source in sources),
                sources=sources,
                max_confidence=max(
                    item.measurement.detection.confidence for item in cluster
                ),
                merge_distance_m=self.merge_distance_m,
            ))
        return tuple(objects)

    @staticmethod
    def _centroid(cluster: Sequence[MeasuredDetection]) -> Tuple[float, float]:
        return (
            sum(float(item.bev_x_m) for item in cluster) / len(cluster),
            sum(float(item.bev_y_m) for item in cluster) / len(cluster),
        )

    @staticmethod
    def _cluster_sort_key(cluster: Sequence[MeasuredDetection]) -> tuple:
        x_m, y_m = BevFusionEngine._centroid(cluster)
        sources = sorted((item.camera_id, item.detection_index) for item in cluster)
        return (x_m, y_m, cluster[0].measurement.detection.class_name, sources)

    def _result(
        self,
        batch: MultiCameraFrame,
        sync: SyncResult,
        cameras: Tuple[CameraMeasurements, ...],
        objects: Tuple[BevObject, ...],
        errors: Dict[str, str],
        timing: Dict[str, object],
    ) -> BevResult:
        return BevResult(
            sample_id="frame:%d" % batch.target_frame,
            sensor_frame=batch.target_frame,
            sim_timestamp=batch.sim_timestamp,
            status="complete" if sync.complete and not errors else "incomplete",
            sync=sync,
            cameras=cameras,
            objects=objects,
            errors=errors,
            timing_ms=timing,
            camera_specs=tuple(spec.as_dict() for spec in self.specs),
            ego_pose=batch.ego_pose.as_dict() if batch.ego_pose else None,
        )
