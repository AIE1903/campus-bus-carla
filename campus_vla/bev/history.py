"""六路相机历史环：按 CARLA 帧号精确取同一帧，统一交给 bev.sync 判定。"""

from __future__ import annotations

from collections import deque
from typing import Deque, Dict, List, Optional, Sequence

from .contracts import CameraFrame, CameraSpec
from .sync import SyncResult, synchronize_frames


class CameraHistory:
    """每路保留最近 ``max_frames`` 帧，允许回看迟到相机。"""

    def __init__(self, specs: Sequence[CameraSpec], max_frames: int = 8) -> None:
        if max_frames < 2:
            raise ValueError("max_frames 至少为 2（要留回看余地）")
        self._specs = tuple(specs)
        if not self._specs:
            raise ValueError("specs 不能为空")
        self._max = int(max_frames)
        self._by_cam: Dict[str, Deque[CameraFrame]] = {
            spec.camera_id: deque(maxlen=self._max) for spec in self._specs
        }
        self._camera_ids = tuple(spec.camera_id for spec in self._specs)

    def push(self, frame: CameraFrame) -> None:
        if frame.camera_id not in self._by_cam:
            raise ValueError("收到未声明的 camera_id：%s" % frame.camera_id)
        self._by_cam[frame.camera_id].append(frame)

    def candidates(self) -> List[CameraFrame]:
        return [
            frame
            for camera_id in self._camera_ids
            for frame in self._by_cam[camera_id]
        ]

    def select(
        self,
        target_frame: int,
        target_timestamp: Optional[float] = None,
    ) -> SyncResult:
        timestamp = (
            self.timestamp_of(target_frame)
            if target_timestamp is None
            else float(target_timestamp)
        )
        if timestamp is None:
            raise ValueError("历史里没有帧 %d，无法推断其仿真时刻" % int(target_frame))
        return synchronize_frames(
            frames=self.candidates(),
            specs=self._specs,
            target_frame=int(target_frame),
            target_timestamp=timestamp,
        )

    def frame_ids(self) -> List[int]:
        return sorted({frame.sensor_frame for frame in self.candidates()})

    def latest_frame_id(self) -> Optional[int]:
        ids = self.frame_ids()
        return ids[-1] if ids else None

    def timestamp_of(self, frame_id: int) -> Optional[float]:
        for camera_id in self._camera_ids:
            for frame in self._by_cam[camera_id]:
                if frame.sensor_frame == frame_id:
                    return float(frame.sim_timestamp)
        return None

    def complete_frame_ids(self) -> List[int]:
        complete = []
        for frame_id in self.frame_ids():
            timestamp = self.timestamp_of(frame_id)
            if timestamp is not None and self.select(frame_id, timestamp).complete:
                complete.append(frame_id)
        return complete

    def __len__(self) -> int:
        return sum(len(frames) for frames in self._by_cam.values())

    def describe(self) -> Dict[str, object]:
        return {
            "camera_ids": list(self._camera_ids),
            "max_frames": self._max,
            "buffered": len(self),
            "frame_ids": self.frame_ids(),
        }
