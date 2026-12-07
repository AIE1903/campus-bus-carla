"""真实多相机检测调度与仅用于评估的真值对照。"""

from __future__ import annotations

import math
import time
from dataclasses import replace
from typing import Any, Dict, Iterable, Mapping, Optional, Sequence

from .contracts import MultiCameraFrame
from .fusion import BevFusionEngine, BevResult
from .sync import synchronize_frames


def limit_object_range(objects: Iterable[Any], max_range_m: Optional[float]):
    """按车体坐标系直线距离过滤远端目标；``None`` 表示不过滤。

    真实 YOLO 在六路远景上会给出「airplane 51 m、侧向 46 m」这类幻觉目标，
    任务级复查与只读观测都不该被它们占住。
    """
    if max_range_m is None:
        return tuple(objects), 0
    items = tuple(objects)
    limit = float(max_range_m)
    if not math.isfinite(limit) or limit <= 0.0:
        raise ValueError("BEV 距离上限必须是正有限数")
    kept = tuple(
        item for item in items
        if math.hypot(float(item.bev_x_m), float(item.bev_y_m)) <= limit
    )
    return kept, len(items) - len(kept)


class BevRuntime:
    def __init__(
        self,
        specs: Sequence[Any],
        detector: Any,
        merge_distance_m: float = 1.0,
        max_range_m: Optional[float] = None,
    ):
        self.specs = tuple(specs)
        self.detector = detector
        self.engine = BevFusionEngine(self.specs, merge_distance_m=merge_distance_m)
        self.max_range_m = max_range_m
        if max_range_m is not None:
            limit_object_range((), max_range_m)  # 构造期校验，非法值直接报错

    def _apply_range_limit(self, result: BevResult) -> BevResult:
        if self.max_range_m is None:
            return result
        kept, dropped = limit_object_range(result.objects, self.max_range_m)
        timing = dict(result.timing_ms)
        timing["range_filter"] = {"limit_m": self.max_range_m, "dropped": dropped}
        return replace(result, objects=kept, timing_ms=timing)

    def process(self, batch: MultiCameraFrame) -> BevResult:
        sync = synchronize_frames(
            batch.frames,
            self.specs,
            batch.target_frame,
            batch.sim_timestamp,
        )
        if not sync.complete:
            return self._apply_range_limit(self.engine.process(batch, {}))

        detections = {}
        detection_ms = {}
        errors = {}
        for frame in sync.frames:
            started = time.perf_counter()
            if frame.image is None:
                errors[frame.camera_id] = "image_not_available"
                continue
            try:
                detections[frame.camera_id] = self.detector.detect(frame.image)
            except Exception as exc:  # noqa: BLE001 - 单路异常必须形成不完整样本
                errors[frame.camera_id] = "detection_error:%s: %s" % (
                    type(exc).__name__, exc,
                )
            finally:
                detection_ms[frame.camera_id] = (time.perf_counter() - started) * 1000.0
        return self._apply_range_limit(self.engine.process(
            batch,
            detections,
            detection_ms=detection_ms,
            detection_errors=errors,
        ))

    def describe(self) -> Dict[str, Any]:
        return {
            "detector": {
                "class": type(self.detector).__name__,
                "weights": getattr(self.detector, "weights", None),
                "conf": getattr(self.detector, "conf", None),
                "iou": getattr(self.detector, "iou", None),
                "device": getattr(self.detector, "device", None),
                "imgsz": getattr(self.detector, "imgsz", None),
            },
            "merge_distance_m": self.engine.merge_distance_m,
            "max_range_m": self.max_range_m,
            "camera_specs": [spec.as_dict() for spec in self.specs],
            "schedule": "exact_target_frame_then_sequential_camera_detection",
        }


def actor_class_name(actor: Any) -> str:
    type_id = str(getattr(actor, "type_id", ""))
    if type_id.startswith("walker."):
        return "person"
    if "bus" in type_id:
        return "bus"
    if "truck" in type_id or "hgv" in type_id:
        return "truck"
    return "car"


def truth_from_actors(actors: Iterable[Any], ego: Any):
    transform = ego.get_transform()
    yaw = math.radians(float(transform.rotation.yaw))
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    truth = []
    for actor in actors:
        location = actor.get_transform().location
        dx = float(location.x) - float(transform.location.x)
        dy = float(location.y) - float(transform.location.y)
        truth.append({
            "truth_id": int(getattr(actor, "id", len(truth))),
            "class_name": actor_class_name(actor),
            "bev_x_m": dx * cos_yaw + dy * sin_yaw,
            "bev_y_m": -dx * sin_yaw + dy * cos_yaw,
            "source": "carla_actor_ground_xy_evaluation_only",
        })
    return truth


def evaluate_bev_result(
    result: BevResult,
    truth: Sequence[Mapping[str, Any]],
    *,
    max_match_distance_m: float = 10.0,
) -> Dict[str, Any]:
    if max_match_distance_m <= 0.0:
        raise ValueError("max_match_distance_m 必须为正数")
    candidates = []
    for truth_index, expected in enumerate(truth):
        for object_index, observed in enumerate(result.objects):
            if str(expected.get("class_name")) != observed.class_name:
                continue
            distance = math.hypot(
                float(expected["bev_x_m"]) - observed.bev_x_m,
                float(expected["bev_y_m"]) - observed.bev_y_m,
            )
            if distance <= max_match_distance_m:
                candidates.append((distance, truth_index, object_index))
    matches = []
    used_truth = set()
    used_objects = set()
    for distance, truth_index, object_index in sorted(candidates):
        if truth_index in used_truth or object_index in used_objects:
            continue
        used_truth.add(truth_index)
        used_objects.add(object_index)
        matches.append({
            "truth_id": truth[truth_index].get("truth_id"),
            "object_id": result.objects[object_index].frame_local_object_id,
            "error_m": distance,
        })
    errors = [item["error_m"] for item in matches]
    return {
        "status": result.status,
        "truth_count": len(truth),
        "fused_object_count": len(result.objects),
        "matched_count": len(matches),
        "matches": matches,
        "error_mean_m": sum(errors) / len(errors) if errors else None,
        "error_max_m": max(errors) if errors else None,
        "unmatched_truth_ids": [
            item.get("truth_id") for index, item in enumerate(truth)
            if index not in used_truth
        ],
        "unmatched_object_ids": [
            item.frame_local_object_id for index, item in enumerate(result.objects)
            if index not in used_objects
        ],
        "max_match_distance_m": float(max_match_distance_m),
        "note": "evaluation only; truth was not an input to detection or fusion",
    }
