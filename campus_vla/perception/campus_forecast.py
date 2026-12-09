"""Offline one-second lateral pedestrian prediction from timestamped campus YOLO detections.

Coordinates use CARLA's camera-to-world matrix (forward, right, up) and a local
flat road at ego z. Each instance owns the history of one camera on one trip.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np

from .yolo import Detection

# Equal weight per contributing trip, ridge penalty 5. Refit using scripts/train_campus_forecast.py.
# Release coefficients use all 26 archived trips. Validation uses separate out-of-fold coefficients.
RELEASE_DISPLACEMENT = (1.5588964968576904, -0.8629533953219292, 0.19856470313975239)
HALF_LANE_M = 1.75
TRACK_WINDOW_S = 1.35
HOLD_S = 0.35
VEHICLE_CLASSES = {"car", "bus", "truck"}


@dataclass
class _Observation:
    time: float
    point: np.ndarray
    detection: Detection
    clear: bool


@dataclass
class _VehicleView:
    time: float
    camera: np.ndarray
    boxes: list[Detection]


def _speed(history, right, window):
    """Median pairwise slope of measured ground points along the current lateral axis."""
    last_t = history[-1].time
    samples = [sample for sample in history if last_t - sample.time <= window + 1e-7]
    slopes = [
        float((end.point - start.point) @ right) / (end.time - start.time)
        for i, start in enumerate(samples)
        for end in samples[i + 1 :]
        if end.time - start.time >= 0.08
    ]
    return float(np.clip(np.median(slopes), -4.0, 4.0)) if slopes else None


def _inside_vehicle_window(person, vehicles):
    # A weak, compact box well inside the top of a larger vehicle is ambiguous.
    # Keep real silhouettes crossing the side or extending down toward road level.
    if person.confidence > 0.50 or person.width < 0.75 * person.height:
        return False
    for car in vehicles:
        if (
            person.height <= car.height / 3.0
            and person.x1 >= car.x1 + 0.10 * car.width
            and person.x2 <= car.x2 - 0.10 * car.width
            and person.y1 >= car.y1
            and person.bottom <= car.y1 + 0.50 * car.height
        ):
            return True
    return False


def _xyxy(detection):
    return [float(v) for v in (detection.x1, detection.y1, detection.x2, detection.y2)]


class CampusForecaster:
    """Estimate next-second pedestrian motion and report intersection with the forward lane.

    The first accepted observation can report present occupancy. Motion needs two
    observations separated by at least 80 ms. Detection coordinates are in native
    image pixels. Call reset() before starting a new stream or replaying a trip.
    """

    def __init__(
        self,
        displacement_weights=None,
        width=1920,
        height=1080,
        horizontal_fov_deg=110.0,
    ):
        if not (
            width > 0 and height > 0 and math.isfinite(width) and math.isfinite(height)
        ):
            raise ValueError("image dimensions must be positive and finite")
        if not 0.0 < horizontal_fov_deg < 180.0:
            raise ValueError(
                "horizontal field of view must be between 0 and 180 degrees"
            )
        values = (
            RELEASE_DISPLACEMENT
            if displacement_weights is None
            else displacement_weights
        )
        self._weights = np.array(values, dtype=float, copy=True)
        if self._weights.shape != (3,) or not np.isfinite(self._weights).all():
            raise ValueError("expected three finite displacement coefficients")
        self._cx, self._cy = width / 2, height / 2
        self._focal = self._cx / math.tan(math.radians(horizontal_fov_deg) / 2)
        self.reset()

    def reset(self):
        self._tracks: dict[int, list[_Observation]] = {}
        self._next_id = 1
        self._last_time: float | None = None
        self._vehicle_view: _VehicleView | None = None

    def _ground(self, box, camera, road_z):
        direction = camera[:3, :3] @ [
            1.0,
            (box.center_x - self._cx) / self._focal,
            -(box.bottom - self._cy) / self._focal,
        ]
        if direction[2] >= -0.01:
            return None
        scale = (road_z - camera[2, 3]) / direction[2]
        if 0.2 < scale < 100.0:
            return camera[:2, 3] + scale * direction[:2]
        return None

    def _vehicle_boxes(self, time, camera, detections):
        current = [d for d in detections if d.class_name in VEHICLE_CLASSES]
        if current:
            self._vehicle_view = _VehicleView(time, camera.copy(), current)
            return current
        view = self._vehicle_view
        # A previous screen-space box is informative only through a brief detection gap
        # with a similar viewpoint. Never keep extrapolating an absent vehicle.
        if view is not None and time - view.time <= 1.0 + 1e-7:
            # trace(R_old.T @ R_new) = 1 + 2*cos(angle), including camera pitch and roll.
            turn_cos = (np.trace(view.camera[:3, :3].T @ camera[:3, :3]) - 1.0) / 2.0
            if (
                turn_cos >= math.cos(math.radians(2.0))
                and np.linalg.norm(camera[:3, 3] - view.camera[:3, 3]) <= 3.0
            ):
                return view.boxes
        self._vehicle_view = None
        return []

    def _associate(self, candidates, time, origin, right, forward):
        possible = []
        for tid, history in self._tracks.items():
            last = history[-1]
            dt = time - last.time
            for i, (point, _, ambiguous) in enumerate(candidates):
                if ambiguous and not any(
                    s.clear and time - s.time <= TRACK_WINDOW_S for s in history
                ):
                    continue
                residual = point - last.point
                span = max(0.0, float((point - origin) @ forward))
                side_error = abs(float(residual @ right))
                depth_error = abs(float(residual @ forward))
                side_gate, depth_gate = 0.6 + 4.0 * dt, 0.8 + 0.075 * span + 3.0 * dt
                if side_error <= side_gate and depth_error <= depth_gate:
                    possible.append(
                        (side_error / side_gate + depth_error / depth_gate, tid, i)
                    )
        assigned = {}
        used_tracks = set()
        for _, tid, i in sorted(possible):
            if i not in assigned and tid not in used_tracks:
                assigned[i] = tid
                used_tracks.add(tid)
        return assigned

    def update(
        self,
        timestamp_s: float,
        detections: Sequence[Detection],
        camera_to_world,
        ego_pose: Mapping[str, float],
    ) -> dict:
        """Process exactly one exposure; emits predictions only and never mutates the input."""
        t = float(timestamp_s)
        if not math.isfinite(t) or (
            self._last_time is not None and t <= self._last_time
        ):
            raise ValueError(
                "expected a finite, strictly increasing exposure timestamp; reset for a new trip"
            )
        camera = np.asarray(camera_to_world, dtype=float)
        if camera.shape != (4, 4) or not np.isfinite(camera).all():
            raise ValueError("camera_to_world must be a finite CARLA 4x4 transform")
        rotation = camera[:3, :3]
        if (
            not np.allclose(camera[3], [0, 0, 0, 1], atol=1e-4)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4)
            or np.linalg.det(rotation) <= 0
        ):
            raise ValueError("camera_to_world must be a rigid right-handed transform")
        x, y, road_z, yaw = (float(ego_pose[k]) for k in ("x", "y", "z", "yaw"))
        if not all(math.isfinite(v) for v in (x, y, road_z, yaw)):
            raise ValueError("ego pose must be finite")
        for d in detections:
            if (
                not all(math.isfinite(v) for v in (*_xyxy(d), d.confidence))
                or min(d.width, d.height) <= 0
            ):
                raise ValueError(
                    "expected finite confidence and a positive-size detection box"
                )
        origin = np.array([x, y])
        angle = math.radians(yaw)
        forward = np.array([math.cos(angle), math.sin(angle)])
        right = np.array([-forward[1], forward[0]])
        vehicles = self._vehicle_boxes(t, camera, detections)
        self._tracks = {
            tid: hist
            for tid, hist in self._tracks.items()
            if t - hist[-1].time <= TRACK_WINDOW_S + 1e-7
        }
        candidates = []
        for d in detections:
            if d.class_name == "person":
                point = self._ground(d, camera, road_z)
                if point is not None:
                    candidates.append((point, d, _inside_vehicle_window(d, vehicles)))
        matches = self._associate(candidates, t, origin, right, forward)
        deferred = []
        for i, (point, d, ambiguous) in enumerate(candidates):
            tid = matches.get(i)
            if tid is None:
                if ambiguous:
                    deferred.append(_xyxy(d))
                    continue
                tid = self._next_id
                self._next_id += 1
                self._tracks[tid] = []
            history = self._tracks[tid]
            history.append(_Observation(t, point, d, not ambiguous))
            self._tracks[tid] = [
                s for s in history if t - s.time <= TRACK_WINDOW_S + 1e-7
            ]
        self._last_time = t
        tracks = [
            self._predict(tid, hist, t, origin, right, forward)
            for tid, hist in self._tracks.items()
            if t - hist[-1].time <= HOLD_S + 1e-7
        ]
        return {
            "warning": any(tr["warning"] for tr in tracks),
            "tracks": tracks,
            "deferred_person_boxes": deferred,
        }

    def _predict(self, tid, history, t, origin, right, forward):
        last = history[-1]
        age = t - last.time
        long = _speed(history, right, TRACK_WINDOW_S)
        short = _speed(history, right, 0.65)
        if short is None:
            short = long
        point = last.point + right * (0.0 if short is None else short * age)
        lateral = float((point - origin) @ right)
        distance = float((point - origin) @ forward)
        motion_features = None
        dy = None
        direction = None
        if long is not None:
            motion_features = [short, long, long if -lateral * long > 0 else 0.0]
            dy = float(self._weights @ motion_features)
            direction = "left" if dy < -0.30 else "right" if dy > 0.30 else "still"
        end = lateral if dy is None else lateral + dy
        warning = (
            distance > 0
            and min(lateral, end) <= HALF_LANE_M
            and max(lateral, end) >= -HALF_LANE_M
        )
        return {
            "track_id": tid,
            "box": _xyxy(last.detection),
            "observed": age == 0.0,
            "age": round(age, 6),
            "source_t": last.time,
            "lateral_m": lateral,
            "forward_m": distance,
            "dy1": dy,
            "direction": direction,
            "motion_features": motion_features,
            "warning": bool(warning),
            "in_lane": distance > 0 and abs(lateral) <= HALF_LANE_M,
        }
