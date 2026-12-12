"""Adapt the team's released detector and forecaster to the school's simulated campus bus."""

from dataclasses import replace
from hashlib import sha256
from inspect import getfile
from math import isclose, isfinite
from numbers import Integral
from pathlib import Path
from time import perf_counter

import numpy as np

from campus_vla.perception.camera import PinholeCamera
from campus_vla.vla.registry import register
from campus_vla.vla.rule_yolo import YoloRuleVLA

from ..perception.campus_detector import _CROP, WEIGHTS_SHA256, CampusDetector
from ..perception.campus_forecast import CampusForecaster
from ..sim.bus_brakes import configure_bus_brakes
from .pedestrian_yield import APPROACH_SPEED_MPS, PedestrianYield

SOURCE_INFO = {
    "school_base_commit": "fc761259081135bd57e7d9a478f6314f5b9544c2",
    "sources_sha256": {
        path.name: sha256(path.read_bytes()).hexdigest()
        for path in (
            Path(getfile(obj))
            for obj in (
                CampusForecaster,
                CampusDetector,
                configure_bus_brakes,
                PedestrianYield,
            )
        )
    },
}
NATIVE_WIDTH, NATIVE_HEIGHT = 1920, 1080
RULE_WIDTH, RULE_HEIGHT = 640, 360
FOV = 110.0


def _exposure(obs):
    image = obs.frame
    if (
        not isinstance(image, np.ndarray)
        or image.dtype != np.uint8
        or image.shape != (NATIVE_HEIGHT, NATIVE_WIDTH, 3)
    ):
        raise ValueError("Campus release requires native 1920x1080 uint8 RGB")
    data = obs.extra["campus_exposure"]
    ids = [data[k] for k in ("frame", "camera_frame", "ego_frame")]
    if (
        not all(
            isinstance(i, Integral) and not isinstance(i, bool) and i >= 0 for i in ids
        )
        or len(set(ids)) != 1
    ):
        raise ValueError("Image/exposure/ego snapshot frame IDs differ or are invalid")
    t = float(data["timestamp_s"])
    if not isfinite(t) or not isfinite(obs.timestamp):
        raise ValueError("Non-finite observation or exposure clock")
    if "world_frame_at_receipt" in data:
        receipt = data["world_frame_at_receipt"]
        if (
            not isinstance(receipt, Integral)
            or isinstance(receipt, bool)
            or receipt < ids[0]
        ):
            raise ValueError("Camera frame is later than the current control frame")
        if receipt > ids[0] and obs.timestamp <= t:
            raise ValueError("Earlier exposure must precede the current control clock")
        if not isfinite(float(data["speed_mps"])) or float(data["speed_mps"]) < 0:
            raise ValueError("Invalid exposure speed")
    else:
        # The three release fixtures carry no later CARLA snapshot.
        receipt = ids[0]
    if receipt == ids[0] and not isclose(t, obs.timestamp, rel_tol=0.0, abs_tol=0.001):
        raise ValueError("Same-frame observation clock does not match image exposure")
    if not isclose(float(data["horizontal_fov_deg"]), FOV, rel_tol=0.0, abs_tol=0.001):
        raise ValueError("Unexpected native camera FOV")
    if not obs.extra.get("observation_id"):
        raise ValueError("Campus observation lacks a traceable observation ID")
    # The release verifies the rigid camera matrix and finite ego coordinates on update.
    return data, int(ids[0]), t


class _ControlDetector(CampusDetector):
    """Run the frozen full + crop batch once, then scale its boxes for the old 640px rules."""

    def __init__(self, existing):
        # The parent adapter has already loaded the hash-checked YOLO11n on this device.
        # CampusDetector.detect_objects only needs these three initialized fields.
        self.device = existing.device
        self.model = existing._model
        self.imgsz = NATIVE_WIDTH
        self.native = []

    def detect(self, rgb):
        self.native = self.detect_objects(rgb)
        return [
            replace(
                d,
                x1=d.x1 * RULE_WIDTH / NATIVE_WIDTH,
                x2=d.x2 * RULE_WIDTH / NATIVE_WIDTH,
                y1=d.y1 * RULE_HEIGHT / NATIVE_HEIGHT,
                y2=d.y2 * RULE_HEIGHT / NATIVE_HEIGHT,
            )
            for d in self.native
        ]


def _controls(action):
    return [float(action.throttle), float(action.brake), float(action.steer)]


@register("campus_corrected_rule")
class CampusCorrectedRule(YoloRuleVLA):
    """Use the release's warning to request the existing stopping action in the simulation."""

    name = "campus_corrected_rule"

    def __init__(self, weights="yolo11n.pt", device="cuda:0"):
        path = Path(weights).expanduser()
        if (
            not path.is_file()
            or sha256(path.read_bytes()).hexdigest() != WEIGHTS_SHA256
        ):
            raise ValueError("Expected the frozen original YOLO11n checkpoint")
        super().__init__(weights=str(path), device=device)
        # The original distance latch remains responsible for vehicles and bikes.
        # Pedestrians have their own, identity-aware stop and clearance evidence.
        self.obstacle_classes = tuple(c for c in self.obstacle_classes if c != "person")
        self.yield_policy = PedestrianYield()
        self.detector = _ControlDetector(self.detector)
        self.forecaster = CampusForecaster(
            width=NATIVE_WIDTH, height=NATIVE_HEIGHT, horizontal_fov_deg=FOV
        )
        self.last_exposure_frame = -1
        self.describe_params.update(
            {
                "obstacle_classes": list(self.obstacle_classes),
                "pedestrian_policy": "PedestrianYield",
                **SOURCE_INFO,
                "weights_sha256": WEIGHTS_SHA256,
                "detector": "CampusDetector.detect_objects",
                "forecaster": "CampusForecaster",
                "native_size": [NATIVE_WIDTH, NATIVE_HEIGHT],
                "rule_reference_size": [RULE_WIDTH, RULE_HEIGHT],
                "warning_action": "throttle=0, brake=1, preserve steer",
                "camera_fov_deg": FOV,
            }
        )

    def _warmup(self):
        if not self._warmed:
            self.detector.detect(
                np.full((NATIVE_HEIGHT, NATIVE_WIDTH, 3), 128, dtype=np.uint8)
            )
            self._warmed = True

    def reset(self, instruction):
        self.yield_policy = PedestrianYield()
        self.forecaster.reset()
        self.last_exposure_frame = -1
        super().reset(instruction)

    def _sync_camera(self, obs):
        # The original rule has pixel margins calibrated at 640x360. Its camera and
        # the rescaled boxes must stay in that same coordinate system.
        height = float(obs.extra["camera_height_m"])
        pitch = float(obs.extra["camera_pitch_deg"])
        if not isfinite(height) or height <= 0 or not isfinite(pitch):
            raise ValueError("Invalid control camera mounting geometry")
        if (
            (self.camera.width, self.camera.height) != (RULE_WIDTH, RULE_HEIGHT)
            or not isclose(self.camera.fov_deg, FOV)
            or abs(self.camera.height_m - height) >= 0.001
            or abs(self.camera.pitch_deg - pitch) >= 0.001
        ):
            self.camera = PinholeCamera(
                width=RULE_WIDTH,
                height=RULE_HEIGHT,
                fov_deg=FOV,
                height_m=height,
                pitch_deg=pitch,
            )

    def act(self, obs):
        started = perf_counter()
        exposure, frame_id, t = _exposure(obs)
        if frame_id <= self.last_exposure_frame:
            raise ValueError(
                "Duplicate or out-of-order source frame; reset between trips"
            )
        baseline = super().act(obs)
        detections = self.detector.native
        forecast = self.forecaster.update(
            t, detections, exposure["camera_to_world"], exposure["ego_pose"]
        )
        self.last_exposure_frame = frame_id
        resolved_boxes = {
            tuple(track["box"])
            for track in forecast["tracks"]
            if track["observed"] and track["position_source"] != "clipped_feet"
        }
        # Deferred boxes are weak silhouettes inside a vehicle window. The
        # underlying vehicle still participates in the ordinary distance rule.
        resolved_boxes.update(map(tuple, forecast["deferred_person_boxes"]))
        provisional_ids = set()
        by_box = {
            (d.x1, d.y1, d.x2, d.y2): d for d in detections if d.class_name == "person"
        }
        for track in forecast["tracks"]:
            if not track["observed"]:
                continue
            person = by_box[tuple(track["box"])]
            if person.confidence < 0.65 and person.width >= 0.70 * person.height:
                provisional_ids.add(track["track_id"])
        # Keep the original near-field fallback for people without a reliable
        # ground point. A calibrated head estimate can correct clipped feet.
        unresolved = any(
            m["in_corridor"]
            and det.class_name == "person"
            and (det.x1, det.y1, det.x2, det.y2) not in resolved_boxes
            for m, det in zip(baseline.meta["measurements"], detections)
        )
        decision = self.yield_policy.update(
            t, forecast, unresolved, provisional_ids, speed_mps=obs.speed_mps
        )
        action = baseline
        if decision["mode"] == "yield":
            action = replace(baseline, throttle=0.0, brake=1.0, intent="STOP")
        elif decision["mode"] == "approach":
            action = self.controller.decide(
                baseline.meta["perception_distance_m"],
                obs.speed_mps,
                steer=baseline.steer,
                target_cap_mps=APPROACH_SPEED_MPS,
            )
        elif (
            decision["mode"] == "restart"
            and baseline.meta["perception_distance_m"] is None
            and baseline.intent == "CRUISE"
            and baseline.brake == 0.0
            and 0.0 <= obs.speed_mps < 1.2
        ):
            # The 12-tonne simulation bus takes several seconds to move off.
            # Only assist the first metres after a visually confirmed clearance.
            action = replace(baseline, throttle=0.90)
        diagnostics = {
            **forecast,
            "yield_control": decision,
            **SOURCE_INFO,
            "exposure_frame": frame_id,
            "exposure_timestamp_s": t,
            "world_frame_at_receipt": exposure.get("world_frame_at_receipt"),
            "control_timestamp_s": obs.timestamp,
            "control_speed_mps": obs.speed_mps,
            "exposure_speed_mps": exposure.get("speed_mps"),
            "exposure_age_s": obs.timestamp - t,
            "observation_id": obs.extra["observation_id"],
            "source_width": NATIVE_WIDTH,
            "source_height": NATIVE_HEIGHT,
            "detector_passes": ["full", "road_roi"],
            "detector_batch_shapes": [list(obs.frame.shape), list(obs.frame.shape)],
            "road_roi_xyxy": [int(p * NATIVE_WIDTH / 1280) for p in _CROP],
            "detections": [
                {
                    "label": d.class_name,
                    "score": d.confidence,
                    "box": [d.x1, d.y1, d.x2, d.y2],
                }
                for d in detections
            ],
            "base_action": _controls(baseline),
            "requested_action": _controls(action),
            "increased_brake": action.brake > baseline.brake,
            "processing_ms": (perf_counter() - started) * 1000,
        }
        return replace(action, meta={**baseline.meta, "campus_forecast": diagnostics})
