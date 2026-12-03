"""按目标 CARLA 帧号选择六路输入，禁止用“每路最新帧”冒充同步。"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, Optional, Tuple

from .contracts import CameraFrame, CameraSpec, camera_spec_map


@dataclass(frozen=True)
class SyncResult:
    target_frame: int
    target_timestamp: float
    status: str
    frames: Tuple[CameraFrame, ...]
    candidates: Tuple[CameraFrame, ...]
    expected_camera_ids: Tuple[str, ...]
    excluded: Dict[str, str]
    max_time_delta_s: Optional[float]

    @property
    def complete(self) -> bool:
        return self.status == "complete"

    def as_dict(self) -> dict:
        return {
            "target_frame": self.target_frame,
            "target_timestamp": self.target_timestamp,
            "status": self.status,
            "participating_camera_ids": [frame.camera_id for frame in self.frames],
            "expected_camera_ids": list(self.expected_camera_ids),
            "frames": [frame.identity_dict() for frame in self.frames],
            "candidates": [frame.identity_dict() for frame in self.candidates],
            "excluded": dict(self.excluded),
            "max_time_delta_s": self.max_time_delta_s,
        }


def synchronize_frames(
    frames: Iterable[CameraFrame],
    specs: Tuple[CameraSpec, ...],
    target_frame: int,
    target_timestamp: float,
) -> SyncResult:
    """从任意到达顺序的候选帧中精确取目标帧；不完整时不静默降级。"""
    spec_by_id = camera_spec_map(specs)
    expected = tuple(spec.camera_id for spec in specs)
    candidates = list(frames)
    for frame in candidates:
        if frame.camera_id not in spec_by_id:
            raise ValueError("收到未声明的 camera_id: %s" % frame.camera_id)

    selected = []
    excluded: Dict[str, str] = {}
    for camera_id in expected:
        spec = spec_by_id[camera_id]
        camera_frames = [frame for frame in candidates if frame.camera_id == camera_id]
        matching = [frame for frame in camera_frames if frame.sensor_frame == target_frame]
        if len(matching) > 1:
            excluded[camera_id] = "duplicate_target_frame"
            continue
        if not matching:
            if not camera_frames:
                excluded[camera_id] = "missing_target_frame"
            else:
                newest = max(frame.sensor_frame for frame in camera_frames)
                oldest = min(frame.sensor_frame for frame in camera_frames)
                if newest < target_frame:
                    excluded[camera_id] = "stale_frame:%d" % newest
                elif oldest > target_frame:
                    excluded[camera_id] = "target_frame_not_arrived"
                else:
                    excluded[camera_id] = "missing_target_frame"
            continue
        frame = matching[0]
        if not frame.valid:
            excluded[camera_id] = "invalid_frame:%s" % frame.invalid_reason
            continue
        if frame.config_version != spec.config_version:
            excluded[camera_id] = "config_version_mismatch"
            continue
        if frame.sim_timestamp != target_timestamp:
            excluded[camera_id] = "timestamp_mismatch"
            continue
        selected.append(frame)

    selected.sort(key=lambda frame: expected.index(frame.camera_id))
    target_timestamps = [
        frame.sim_timestamp for frame in candidates if frame.sensor_frame == target_frame
    ]
    max_delta = max(target_timestamps) - min(target_timestamps) if target_timestamps else None
    status = "complete" if len(selected) == len(expected) else "incomplete"
    return SyncResult(
        target_frame=target_frame,
        target_timestamp=target_timestamp,
        status=status,
        frames=tuple(selected),
        candidates=tuple(candidates),
        expected_camera_ids=expected,
        excluded=excluded,
        max_time_delta_s=max_delta,
    )
