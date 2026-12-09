"""Track 历史的确定性短时预测；坐标仍是自车相对测量系。"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

from .tracking import TrackSnapshot

PREDICTION_SOURCE = "constant_velocity_ego_relative_v1"


@dataclass(frozen=True)
class PredictedTrackPoint:
    timestamp_s: float
    distance_m: float
    lateral_m: float

    def as_dict(self) -> dict:
        return {
            "timestamp_s": self.timestamp_s,
            "distance_m": self.distance_m,
            "lateral_m": self.lateral_m,
        }


@dataclass(frozen=True)
class TrackPrediction:
    track_id: int
    class_name: str
    status: str
    observed_now: bool
    source_timestamp_s: float
    sample_count: int
    velocity_distance_mps: float | None
    velocity_lateral_mps: float | None
    points: Tuple[PredictedTrackPoint, ...]
    source: str = PREDICTION_SOURCE
    coordinate_frame: str = "ego_relative_distance_lateral"
    control_role: str = "read_only"

    def as_dict(self) -> dict:
        return {
            "track_id": self.track_id,
            "class_name": self.class_name,
            "status": self.status,
            "observed_now": self.observed_now,
            "source_timestamp_s": self.source_timestamp_s,
            "sample_count": self.sample_count,
            "velocity_distance_mps": self.velocity_distance_mps,
            "velocity_lateral_mps": self.velocity_lateral_mps,
            "points": [point.as_dict() for point in self.points],
            "source": self.source,
            "coordinate_frame": self.coordinate_frame,
            "control_role": self.control_role,
        }


class ConstantVelocityPredictor:
    """对 Track 原始相对测量做最小二乘匀速外推，不读取障碍物真值。"""

    def __init__(self, horizons_s: Sequence[float] = (0.5, 1.0, 1.5, 2.0)) -> None:
        horizons = tuple(float(value) for value in horizons_s)
        if not horizons or any(not math.isfinite(value) or value <= 0.0 for value in horizons):
            raise ValueError("预测时域必须是非空的正有限数序列")
        if tuple(sorted(set(horizons))) != horizons:
            raise ValueError("预测时域必须严格递增且不能重复")
        self.horizons_s = horizons

    def describe(self) -> dict:
        return {
            "source": PREDICTION_SOURCE,
            "coordinate_frame": "ego_relative_distance_lateral",
            "horizons_s": list(self.horizons_s),
            "control_role": "read_only",
            "note": "相对测量包含自车运动，不得解释为世界坐标障碍物速度",
        }

    def predict_many(self, tracks: Sequence[TrackSnapshot]) -> Tuple[TrackPrediction, ...]:
        return tuple(self.predict(track) for track in tracks)

    def predict(self, track: TrackSnapshot) -> TrackPrediction:
        history = tuple(track.history)
        base = {
            "track_id": track.track_id,
            "class_name": track.class_name,
            "observed_now": track.observed_now,
            "source_timestamp_s": track.last_seen_s,
            "sample_count": len(history),
        }
        if len(history) < 2:
            return TrackPrediction(
                **base,
                status="insufficient_history",
                velocity_distance_mps=None,
                velocity_lateral_mps=None,
                points=(),
            )
        times = [float(point.timestamp_s) for point in history]
        distances = [float(point.raw_distance_m) for point in history]
        laterals = [float(point.raw_lateral_m) for point in history]
        values = times + distances + laterals
        if not all(math.isfinite(value) for value in values):
            return TrackPrediction(
                **base,
                status="invalid_history",
                velocity_distance_mps=None,
                velocity_lateral_mps=None,
                points=(),
            )
        mean_t = sum(times) / len(times)
        centered_t = [value - mean_t for value in times]
        denominator = sum(value * value for value in centered_t)
        if denominator <= 1e-9:
            return TrackPrediction(
                **base,
                status="insufficient_time_span",
                velocity_distance_mps=None,
                velocity_lateral_mps=None,
                points=(),
            )
        mean_distance = sum(distances) / len(distances)
        mean_lateral = sum(laterals) / len(laterals)
        velocity_distance = sum(
            dt * (value - mean_distance) for dt, value in zip(centered_t, distances)
        ) / denominator
        velocity_lateral = sum(
            dt * (value - mean_lateral) for dt, value in zip(centered_t, laterals)
        ) / denominator
        last = history[-1]
        points = tuple(
            PredictedTrackPoint(
                timestamp_s=float(last.timestamp_s) + horizon,
                distance_m=float(last.raw_distance_m) + velocity_distance * horizon,
                lateral_m=float(last.raw_lateral_m) + velocity_lateral * horizon,
            )
            for horizon in self.horizons_s
        )
        return TrackPrediction(
            **base,
            status="ok",
            velocity_distance_mps=velocity_distance,
            velocity_lateral_mps=velocity_lateral,
            points=points,
        )
