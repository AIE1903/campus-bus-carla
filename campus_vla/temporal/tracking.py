"""按观测仿真时间维护多目标 Track，不使用障碍物真值。"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from ..config import ASSOCIATION_SPEED_CAP_MPS
from ..perception.measurement import DetectionMeasurement


@dataclass(frozen=True)
class TrackPoint:
    timestamp_s: float
    raw_distance_m: float
    raw_lateral_m: float

    def as_dict(self) -> dict:
        return {
            "timestamp_s": self.timestamp_s,
            "raw_distance_m": self.raw_distance_m,
            "raw_lateral_m": self.raw_lateral_m,
        }


@dataclass(frozen=True)
class TrackSnapshot:
    track_id: int
    class_name: str
    hits: int
    consecutive_hits: int
    misses: int
    first_seen_s: float
    last_seen_s: float
    #: 距**最近一次被观测到**的仿真时长（旧名 ``age_s`` 其实是这个量）。
    time_since_last_seen_s: float
    #: Track 的真实寿命：``now - first_seen_s``，含丢失时段。
    lifetime_s: float
    observed_now: bool
    #: 当前**连续**命中是否达到 ``min_consecutive_hits``；丢一帧就归零，是瞬时量。
    confirmed: bool
    #: 累计命中是否达到过 ``min_consecutive_hits``；丢失后仍成立，用于授权保持。
    established: bool
    last_measurement: DetectionMeasurement
    filtered_distance_m: float
    filtered_lateral_m: float
    history: Tuple[TrackPoint, ...]

    @property
    def age_s(self) -> float:
        """兼容旧名，等于 ``time_since_last_seen_s``；新代码请用新字段。"""
        return self.time_since_last_seen_s

    def as_dict(self) -> dict:
        return {
            "track_id": self.track_id,
            "class_name": self.class_name,
            "hits": self.hits,
            "consecutive_hits": self.consecutive_hits,
            "misses": self.misses,
            "first_seen_s": self.first_seen_s,
            "last_seen_s": self.last_seen_s,
            "time_since_last_seen_s": self.time_since_last_seen_s,
            "lifetime_s": self.lifetime_s,
            "age_s": self.time_since_last_seen_s,   # 旧字段，语义同上
            "observed_now": self.observed_now,
            "confirmed": self.confirmed,
            "established": self.established,
            "last_measurement": self.last_measurement.as_dict(),
            "filtered_distance_m": self.filtered_distance_m,
            "filtered_lateral_m": self.filtered_lateral_m,
            "history": [point.as_dict() for point in self.history],
        }


@dataclass
class _Track:
    track_id: int
    class_name: str
    first_seen_s: float
    last_seen_s: float
    last_measurement: DetectionMeasurement
    hits: int = 1
    consecutive_hits: int = 1
    misses: int = 0
    observed_now: bool = True
    history: Optional[List[TrackPoint]] = None


class MultiObjectTracker:
    """类别＋框 IoU＋地面位置门控的一对一确定性关联。

    关联门限是**双重**的：

    1. 位置差在 ``max_gate_m`` 以内，或 IoU 达到 ``min_iou``（近似门控）；
    2. 位置差无论如何不能超过 ``max_gate_m + association_speed_cap_mps * Δt``。
       这一条是硬上限：只在门限 1 上用 IoU 兜底时，一个和旧框几乎重合的大框
       即使跑到十几米外也会被并进同一个 Track（实测 18 m、gate=1.0 仍合并），
       于是短窗中位数把两个目标混在一起。上限随两次观测的时间间隔放大，
       因为间隔越长目标本来就能走得越远。
    """

    def __init__(
        self,
        filter_window: int = 3,
        max_missing_s: float = 10.0,
        max_gate_m: float = 3.0,
        min_iou: float = 0.1,
        min_consecutive_hits: int = 2,
        association_speed_cap_mps: float = ASSOCIATION_SPEED_CAP_MPS,
    ) -> None:
        if filter_window < 1 or max_missing_s <= 0.0 or max_gate_m <= 0.0:
            raise ValueError("滤波窗口、丢失保留时间和关联门限必须为正数")
        if not 0.0 <= min_iou <= 1.0 or min_consecutive_hits < 1:
            raise ValueError("IoU 或连续命中配置非法")
        if association_speed_cap_mps <= 0.0:
            raise ValueError("关联位移上限速度必须为正数")
        self.filter_window = int(filter_window)
        self.max_missing_s = float(max_missing_s)
        self.max_gate_m = float(max_gate_m)
        self.min_iou = float(min_iou)
        self.min_consecutive_hits = int(min_consecutive_hits)
        self.association_speed_cap_mps = float(association_speed_cap_mps)
        self.reset()

    def reset(self) -> None:
        self._tracks: Dict[int, _Track] = {}
        self._next_id = 1
        self._last_timestamp: Optional[float] = None

    def needs_reset(self, timestamp_s: float) -> bool:
        """观测时间未严格递增说明已跨 run；调用方应先 reset 再重放该观测。

        这里只做判定不抛错，避免环境重载后每帧都失败、只表现为持续 STOP。
        """
        if self._last_timestamp is None:
            return False
        return float(timestamp_s) <= self._last_timestamp

    @staticmethod
    def _iou(left: DetectionMeasurement, right: DetectionMeasurement) -> float:
        a = left.detection
        b = right.detection
        x1 = max(a.x1, b.x1)
        y1 = max(a.y1, b.y1)
        x2 = min(a.x2, b.x2)
        y2 = min(a.y2, b.y2)
        intersection = max(0.0, x2 - x1) * max(0.0, y2 - y1)
        union = a.width * a.height + b.width * b.height - intersection
        return intersection / union if union > 0.0 else 0.0

    @staticmethod
    def _position_distance(left: DetectionMeasurement, right: DetectionMeasurement) -> float:
        return math.hypot(
            float(left.raw_distance_m) - float(right.raw_distance_m),
            float(left.raw_lateral_m) - float(right.raw_lateral_m),
        )

    def _candidates(
        self,
        measurements: Sequence[DetectionMeasurement],
        timestamp_s: float,
    ) -> List[Tuple[float, int, int]]:
        candidates: List[Tuple[float, int, int]] = []
        for track_id, track in self._tracks.items():
            elapsed_s = max(0.0, float(timestamp_s) - track.last_seen_s)
            position_limit = (
                self.max_gate_m + self.association_speed_cap_mps * elapsed_s
            )
            for index, measurement in enumerate(measurements):
                if track.class_name != measurement.detection.class_name:
                    continue
                position = self._position_distance(track.last_measurement, measurement)
                # 硬上限优先于 IoU：高 IoU 只说明两个框重合，不说明是同一个目标。
                if position > position_limit:
                    continue
                iou = self._iou(track.last_measurement, measurement)
                if position > self.max_gate_m and iou < self.min_iou:
                    continue
                cost = position / self.max_gate_m + (1.0 - iou)
                candidates.append((cost, track_id, index))
        return sorted(candidates)

    def _new_track(self, timestamp_s: float, measurement: DetectionMeasurement) -> _Track:
        point = TrackPoint(
            timestamp_s=timestamp_s,
            raw_distance_m=float(measurement.raw_distance_m),
            raw_lateral_m=float(measurement.raw_lateral_m),
        )
        track = _Track(
            track_id=self._next_id,
            class_name=measurement.detection.class_name,
            first_seen_s=timestamp_s,
            last_seen_s=timestamp_s,
            last_measurement=measurement,
            history=[point],
        )
        self._next_id += 1
        self._tracks[track.track_id] = track
        return track

    def _match(self, track: _Track, timestamp_s: float, measurement: DetectionMeasurement) -> None:
        track.last_seen_s = timestamp_s
        track.last_measurement = measurement
        track.hits += 1
        track.consecutive_hits += 1
        track.misses = 0
        track.observed_now = True
        assert track.history is not None
        track.history.append(TrackPoint(
            timestamp_s=timestamp_s,
            raw_distance_m=float(measurement.raw_distance_m),
            raw_lateral_m=float(measurement.raw_lateral_m),
        ))
        del track.history[:-self.filter_window]

    def update(
        self,
        timestamp_s: float,
        measurements: Sequence[DetectionMeasurement],
    ) -> List[TrackSnapshot]:
        timestamp_s = float(timestamp_s)
        if not math.isfinite(timestamp_s):
            raise ValueError("Track 时间戳必须为有限数")
        if self._last_timestamp is not None and timestamp_s <= self._last_timestamp:
            raise ValueError("Track 观测时间必须严格递增；reset 后才能开始新 run")

        expired = [
            track_id for track_id, track in self._tracks.items()
            if timestamp_s - track.last_seen_s > self.max_missing_s
        ]
        for track_id in expired:
            del self._tracks[track_id]
        valid = [
            measurement for measurement in measurements
            if measurement.raw_distance_m is not None
            and measurement.raw_lateral_m is not None
            and measurement.distance_m is not None
            and measurement.lateral_m is not None
        ]
        for track in self._tracks.values():
            track.observed_now = False

        matched_tracks = set()
        matched_measurements = set()
        for _, track_id, index in self._candidates(valid, timestamp_s):
            if track_id in matched_tracks or index in matched_measurements:
                continue
            self._match(self._tracks[track_id], timestamp_s, valid[index])
            matched_tracks.add(track_id)
            matched_measurements.add(index)

        for index, measurement in enumerate(valid):
            if index not in matched_measurements:
                track = self._new_track(timestamp_s, measurement)
                matched_tracks.add(track.track_id)
        for track_id, track in self._tracks.items():
            if track_id not in matched_tracks:
                track.misses += 1
                track.consecutive_hits = 0
        self._last_timestamp = timestamp_s
        return self.snapshots()

    def _snapshot(self, track: _Track) -> TrackSnapshot:
        assert track.history is not None
        now = self._last_timestamp if self._last_timestamp is not None else track.last_seen_s
        return TrackSnapshot(
            track_id=track.track_id,
            class_name=track.class_name,
            hits=track.hits,
            consecutive_hits=track.consecutive_hits,
            misses=track.misses,
            first_seen_s=track.first_seen_s,
            last_seen_s=track.last_seen_s,
            time_since_last_seen_s=max(0.0, now - track.last_seen_s),
            lifetime_s=max(0.0, now - track.first_seen_s),
            observed_now=track.observed_now,
            confirmed=track.consecutive_hits >= self.min_consecutive_hits,
            established=track.hits >= self.min_consecutive_hits,
            last_measurement=track.last_measurement,
            filtered_distance_m=statistics.median(
                point.raw_distance_m for point in track.history
            ),
            filtered_lateral_m=statistics.median(
                point.raw_lateral_m for point in track.history
            ),
            history=tuple(track.history),
        )

    def snapshots(self) -> List[TrackSnapshot]:
        return [self._snapshot(self._tracks[track_id]) for track_id in sorted(self._tracks)]
