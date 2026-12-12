"""Regression checks for the calibrated school adapter and pedestrian clearance."""

from hashlib import sha256
from types import SimpleNamespace

import numpy as np
import pytest

from campus_vla.perception.yolo import Detection
from campus_vla.vla import campus_corrected, rule_yolo
from campus_vla.vla.base import Observation
from campus_vla.vla.pedestrian_yield import PedestrianYield


def person(side, tid=1, *, observed=True, warning=None, source="feet", depth=13.0):
    occupied = abs(side) <= 1.75
    return {
        "track_id": tid,
        "lateral_m": side,
        "forward_m": depth,
        "dy1": None,
        "observed": observed,
        "in_lane": occupied,
        "warning": occupied if warning is None else warning,
        "position_source": source,
    }


def update(rule, t, *people, **kwargs):
    fc = {"tracks": people, "warning": any(p["warning"] for p in people)}
    return rule.update(t, fc, **kwargs)


@pytest.mark.parametrize("sign", [-1, 1])
def test_standing_beside_lane_and_crossing_then_leaving(sign):
    policy = PedestrianYield()
    assert update(policy, 0.0, person(sign * 3))["mode"] == "approach"
    assert update(policy, 0.2, person(sign * 2.5, warning=True))["mode"] == "yield"
    assert update(policy, 0.4, person(0))["mode"] == "yield"
    assert update(policy, 1.0, person(-sign * 1.8))["mode"] == "yield"
    assert update(policy, 1.2, person(-sign * 2.3))["mode"] == "yield"
    result = update(policy, 1.4, person(-sign * 2.6))
    assert result["released_ids"] == [1] and result["mode"] != "yield"


def test_lost_occluded_or_reentering_pedestrian_cannot_clear_the_bus():
    policy = PedestrianYield()
    update(policy, 0.0, person(0))
    for i in range(1, 20):
        assert update(policy, i * 0.2, person(0))["mode"] == "yield"
    assert update(policy, 4.0, person(2.4, observed=False))["mode"] == "yield"
    assert update(policy, 4.2, person(2.6, source="clipped_feet"))["mode"] == "yield"
    assert update(policy, 4.4, person(2.6))["mode"] == "yield"
    assert update(policy, 4.6, person(1.3))["mode"] == "yield"
    assert update(policy, 4.8, person(2.6))["mode"] == "yield"
    assert update(policy, 6.0, person(2.6))["mode"] == "yield"
    assert update(policy, 8.0)["mode"] == "yield"
    assert update(policy, 8.2, person(3.5, tid=2))["mode"] == "yield"


def test_second_pedestrian_has_to_clear_independently():
    policy = PedestrianYield()
    update(policy, 0, person(0), person(1, tid=2))
    update(policy, 0.2, person(2.2), person(0, tid=2))
    result = update(policy, 0.4, person(2.6), person(0, tid=2))
    assert result["pending_ids"] == [2] and result["mode"] == "yield"
    update(policy, 0.6, person(-2.4, tid=2))
    assert update(policy, 0.8, person(-2.7, tid=2))["released_ids"] == [2]


def test_two_people_seen_together_cannot_be_reconciled_as_one_after_occlusion():
    policy = PedestrianYield()
    a, b = person(1.4), person(2.05, tid=2)
    a["dy1"] = b["dy1"] = -1.4
    update(policy, 0, a, b)
    for i in range(1, 18):
        other = person(2.05 - 0.28 * i, tid=2)
        other["dy1"] = -1.4
        result = update(policy, 0.2 * i, other)
        assert result["mode"] == "yield" and 1 in result["pending_ids"]
    assert result["pending_ids"] == [1]


def test_prediction_only_and_distant_weak_window_do_not_lock_an_absent_id():
    policy = PedestrianYield()
    update(policy, 0, person(2.7, warning=True))
    assert update(policy, 0.2, person(3.0))["mode"] == "approach"
    assert update(policy, 0.4, person(0), provisional_ids={1})["mode"] == "yield"
    assert update(policy, 1.0)["mode"] == "clear"
    assert update(policy, 1.2, uncertain_in_path=True)["mode"] == "yield"
    assert update(policy, 1.4)["mode"] == "yield"


@pytest.fixture
def driver(monkeypatch, tmp_path):
    weights = tmp_path / "fixture.pt"
    weights.write_bytes(b"fixture")
    monkeypatch.setattr(
        campus_corrected, "WEIGHTS_SHA256", sha256(b"fixture").hexdigest()
    )
    monkeypatch.setattr(
        rule_yolo,
        "YoloDetector",
        lambda **kwargs: SimpleNamespace(device="cpu", _model=None),
    )
    adapter = campus_corrected.CampusCorrectedRule(weights, device="cpu")
    adapter.detector.detect_objects = lambda rgb: []
    adapter.reset("drive")
    return adapter


def act(driver, frame, detections):
    matrix = np.eye(4)
    matrix[:3, 3] = (6.0, 0.0, 2.0)
    driver.detector.detect_objects = lambda rgb: detections
    return driver.act(
        Observation(
            frame=np.zeros((1080, 1920, 3), dtype=np.uint8),
            speed_mps=0.0,
            timestamp=frame / 5,
            instruction="drive",
            extra={
                "camera_height_m": 2.0,
                "camera_pitch_deg": 0.0,
                "observation_id": str(frame),
                "campus_exposure": {
                    "frame": frame,
                    "camera_frame": frame,
                    "ego_frame": frame,
                    "horizontal_fov_deg": 110.0,
                    "timestamp_s": frame / 5,
                    "camera_to_world": matrix,
                    "ego_pose": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0},
                },
            },
        )
    )


def test_vehicle_remains_blocking_and_reset_clears_pedestrian_state(driver):
    crossing = Detection(0, "person", 0.9, 935, 550, 985, 740)
    car = Detection(2, "car", 0.91, 500, 460, 1420, 1079)
    assert act(driver, 1, [crossing]).brake == 1
    assert act(driver, 6, []).brake == 1
    driver.reset("new trip")
    assert act(driver, 1, []).throttle > 0
    assert act(driver, 2, [car]).brake == 1
    assert act(driver, 3, []).brake == 1


def test_deferred_vehicle_window_does_not_become_a_second_stop_rule(driver):
    car = Detection(2, "car", 0.9, 850, 490, 1070, 710)
    window = Detection(0, "person", 0.3, 940, 520, 980, 562)
    action = act(driver, 1, [car, window])
    fc = action.meta["campus_forecast"]
    assert fc["deferred_person_boxes"]
    assert fc["yield_control"]["mode"] == "clear"
    assert action.throttle > 0


def test_departure_launch_never_overrides_another_road_user(driver):
    # At this camera position the pedestrian is ten metres from the camera.
    def walker(side):
        center = 960 + 67.22 * side
        return Detection(0, "person", 0.9, center - 14, 550, center + 14, 674.44)

    positions = [0.0, 0.7, 1.4, 2.2, 2.8]
    actions = [act(driver, i, [walker(y)]) for i, y in enumerate(positions)]
    assert all(a.brake == 1 and a.throttle == 0 for a in actions[:-1])
    assert actions[-1].meta["campus_forecast"]["yield_control"]["mode"] == "restart"
    assert actions[-1].throttle > driver.controller.max_throttle
    car = Detection(2, "car", 0.9, 550, 460, 1420, 1079)
    blocked = act(driver, 5, [walker(3.4), car])
    assert blocked.brake == 1 and blocked.throttle == 0
    assert act(driver, 6, [walker(4.0)]).throttle == 0


def test_outgoing_pedestrian_turns_back():
    policy = PedestrianYield()
    update(policy, 0.0, person(0.2))
    update(policy, 0.2, person(2.3))
    assert update(policy, 0.4, person(2.8))["mode"] == "restart"
    inward = person(2.4, warning=True)
    inward["dy1"] = -1.1
    assert update(policy, 0.6, inward)["mode"] == "yield"
    assert update(policy, 0.8, person(1.2))["mode"] == "yield"


@pytest.mark.parametrize("sign", [-1, 1])
def test_corner_shrinking_outward_does_not_manufacture_a_turn(sign):
    policy = PedestrianYield()

    def edge(side, inner, outer, warning):
        p = person(side * sign, source="head", depth=7.7, warning=warning)
        x1, x2 = (inner, outer) if sign > 0 else (1920 - outer, 1920 - inner)
        return dict(p, box=[x1, 880, x2, 1079], dy1=-2.07 * sign if warning else 0)

    update(policy, 0.0, edge(3.60, 1673, 1903, False))
    corner = edge(3.14, 1809, 1920, True)
    assert update(policy, 0.2, corner)["mode"] == "approach"
    assert update(policy, 0.4, dict(corner, observed=False))["mode"] == "approach"
    # Widening back toward the image centre removes the exception immediately.
    assert update(policy, 0.5, edge(2.6, 1680, 1920, True))["mode"] == "yield"


def test_clipped_corner_cannot_release_a_stop_or_mask_another_person():
    policy = PedestrianYield()
    update(policy, 0, person(0.2))
    outside = dict(person(2.4, source="head"), box=[1640, 760, 1830, 1079])
    update(policy, 0.2, outside)
    cropped = dict(outside, box=[1790, 880, 1920, 1079])
    assert update(policy, 0.4, cropped)["pending_ids"] == [1]
    assert update(policy, 0.6, cropped, person(1, 2))["pending_ids"] == [1, 2]


@pytest.mark.parametrize("interval", [0.6, 1.0000000149011612])
def test_slow_but_continuous_camera_can_confirm_departure(interval):
    policy = PedestrianYield()
    update(policy, 0.0, person(-0.4))
    assert update(policy, interval, person(-2.2))["mode"] == "yield"
    assert update(policy, 2 * interval, person(-2.8))["mode"] == "restart"


def test_approach_cap_survives_a_short_jump_of_a_roadside_box():
    policy = PedestrianYield()
    assert (
        update(policy, 0.0, person(4.45, depth=19.7), speed_mps=3.6)["mode"]
        == "approach"
    )
    assert update(policy, 0.2, person(5.03, depth=18.4))["mode"] == "approach"
    assert update(policy, 0.8)["mode"] == "approach"
    assert update(policy, 1.2)["mode"] == "clear"
    assert update(policy, 1.4, person(1.3))["mode"] == "yield"


def test_compact_window_false_positive_does_not_create_permanent_stop(driver):
    window = Detection(0, "person", 0.53, 935, 640, 985, 700)
    assert act(driver, 1, [window]).brake == 1
    assert act(driver, 5, []).throttle > 0


@pytest.mark.parametrize(
    "new_dy,depth,expected", [(-1.2, 13.2, []), (1.2, 13.2, [1]), (-1.2, 9.0, [1])]
)
def test_reacquired_track_needs_consistent_in_lane_motion(new_dy, depth, expected):
    policy = PedestrianYield()
    old = person(1.4)
    old["dy1"] = -1.3
    update(policy, 0.0, old)
    assert update(policy, 1.4)["mode"] == "yield"
    assert update(policy, 1.6, person(-0.9, 2, depth=depth))["mode"] == "yield"
    new = person(-1.2, 2, depth=depth)
    new["dy1"] = new_dy
    assert update(policy, 1.8, new)["mode"] == "yield"
    update(policy, 2.2, person(-2.3, 2))
    result = update(policy, 2.4, person(-2.6, 2))
    assert result["pending_ids"] == expected
    assert result["mode"] == ("yield" if expected else "restart")
