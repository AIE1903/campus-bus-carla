"""Regression checks for single-camera perception without CARLA, torch, or weights."""

import json
from pathlib import Path

import numpy as np
import pytest

from campus_vla.perception.campus_forecast import RELEASE_DISPLACEMENT, CampusForecaster
from campus_vla.perception.yolo import Detection
from scripts.train_campus_forecast import DEFAULT_STATS, fit

CAMERA = np.eye(4)
CAMERA[2, 3] = 2.0
EGO = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}
CAR = Detection(2, "car", 0.8, 850, 660, 1070, 880)
WINDOW = Detection(0, "person", 0.4, 943, 695, 978, 729)


def walker(side):
    # At depth 10 m in this 90-degree test camera, foot v=732 and 1 m = 96 px.
    cx = 960 + side * 96
    return Detection(0, "person", 0.9, cx - 14, 650, cx + 14, 732)


def step(forecaster, t, *objects):
    return forecaster.update(t, objects, CAMERA, EGO)


@pytest.mark.parametrize("sign,direction", [(1, "left"), (-1, "right")])
def test_motion_before_entry_and_reset(sign, direction):
    f = CampusForecaster(horizontal_fov_deg=90)
    first = step(f, 0.0, walker(3.0 * sign))
    assert first["tracks"][0]["dy1"] is None
    assert not first["warning"]
    tr = step(f, 0.25, walker(2.4 * sign))["tracks"][0]
    assert tr["warning"] and not tr["in_lane"] and tr["direction"] == direction
    assert tr["track_id"] == first["tracks"][0]["track_id"]
    assert step(f, 0.5)["tracks"][0]["observed"] is False
    assert step(f, 0.7)["tracks"] == []
    f.reset()
    assert step(f, 0.0, walker(3.0 * sign)) == first


def test_window_hint_requires_a_vehicle_and_expires():
    f = CampusForecaster()
    assert step(f, 0.0, CAR, WINDOW)["deferred_person_boxes"] == [
        [943.0, 695.0, 978.0, 729.0]
    ]
    assert not step(f, 0.5, WINDOW)["tracks"]
    # A body visible below the window edge immediately creates its own pedestrian track.
    visible = Detection(0, "person", 0.4, 945, 715, 978, 805)
    tr = step(f, 0.55, CAR, visible)["tracks"]
    assert len(tr) == 1 and tr[0]["observed"]
    f.reset()
    step(f, 0.0, CAR)
    assert len(step(f, 1.1, WINDOW)["tracks"]) == 1


def test_prior_independent_person_is_preserved_when_overlapping_a_vehicle():
    f = CampusForecaster()
    tr = step(f, 0.0, WINDOW)["tracks"][0]
    result = step(f, 0.2, CAR, WINDOW)
    assert result["deferred_person_boxes"] == []
    assert result["tracks"][0]["track_id"] == tr["track_id"]
    assert result["tracks"][0]["observed"]


def test_bad_frame_and_repeated_timestamp_do_not_corrupt_history():
    f = CampusForecaster()
    step(f, 0.2, walker(2.5))
    with pytest.raises(ValueError, match="increasing"):
        step(f, 0.2, CAR)
    bad = CAMERA.copy()
    bad[2, 1] = 5.0
    with pytest.raises(ValueError, match="rigid"):
        f.update(0.4, [CAR], bad, EGO)
    assert step(f, 0.4, walker(2.3))["tracks"][0]["track_id"] == 1


def test_release_coefficients_are_reproducible_without_private_frames():
    stats = json.loads(Path(DEFAULT_STATS).read_text(encoding="utf8"))
    model = fit(stats, [])
    assert model["supervised_motion"] == 459
    assert len(stats) == 26
    assert model["displacement"] == pytest.approx(RELEASE_DISPLACEMENT, abs=1e-11)
    assert fit(stats, ["adult_v1"])["supervised_motion"] < model["supervised_motion"]


@pytest.mark.parametrize("sign,expected", [(1, "left"), (-1, "right")])
def test_visible_head_keeps_crossing_direction_when_the_feet_leave_the_image(
    sign, expected
):
    predictor = CampusForecaster(horizontal_fov_deg=90)
    for i, depth in enumerate([6.0, 5.0, 4.0, 3.2, 2.6]):
        side = sign * (2.7 - 0.14 * i)
        camera = CAMERA.copy()
        camera[0, 3] = 6.0 - depth
        ego = dict(EGO, x=camera[0, 3])
        cx = 960 + 960 * side / depth
        top = 540 + 960 * (2.0 - 1.6) / depth
        feet = min(1078, 540 + 960 * 2.0 / depth)
        box = Detection(0, "person", 0.9, cx - 10, top, cx + 10, feet)
        result = predictor.update(i * 0.2, [box], camera, ego)
        assert len(result["tracks"]) == 1
        tr = result["tracks"][0]
        assert tr["track_id"] == 1
        assert tr["lateral_m"] == pytest.approx(side)
    assert tr["position_source"] == "head"
    assert tr["direction"] == expected
    assert tr["warning"]
    assert tr["box"][3] == 1078


def test_first_bottom_clipped_box_cannot_assume_an_unknown_persons_height():
    predictor = CampusForecaster(horizontal_fov_deg=90)
    cropped = Detection(0, "person", 0.9, 940, 750, 980, 1078)
    for t in [0.0, 0.1]:
        tracks = step(predictor, t, cropped)["tracks"]
        assert len(tracks) == 1 and tracks[0]["track_id"] == 1
        assert tracks[0]["position_source"] == "clipped_feet"
    predictor.reset()
    assert step(predictor, 0.0, cropped)["tracks"][0]["dy1"] is None


def test_height_survives_continuous_crop_but_is_discarded_when_identity_expires():
    predictor = CampusForecaster(horizontal_fov_deg=90)
    depths = [4.4, 4.0, 3.6, 3.25, 2.8, 2.55] + [2.4] * 15
    for i, depth in enumerate(depths):
        camera = CAMERA.copy()
        camera[0, 3] = depths[0] - depth
        ego = dict(EGO, x=camera[0, 3])
        cx = 960 + 960 * 1.50 / depth
        top = 540 + 960 * 0.4 / depth
        bottom = min(1080, 540 + 960 * 2 / depth)
        box = Detection(0, "person", 0.92, cx - 12, top, cx + 12, bottom)
        result = predictor.update(0.2 * i, [box], camera, ego)
        (track,) = result["tracks"]
        assert track["track_id"] == 1 and track["lateral_m"] == pytest.approx(1.5)
        assert track["in_lane"] and track["warning"]
    assert track["position_source"] == "head"
    t = 0.2 * (len(depths) - 1)
    assert predictor.update(t + 1.5, [], camera, ego)["tracks"] == []
    (new,) = predictor.update(t + 1.7, [box], camera, ego)["tracks"]
    assert new["track_id"] != track["track_id"]
    assert new["position_source"] == "clipped_feet" and new["dy1"] is None
