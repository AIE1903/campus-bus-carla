"""障碍物相对轨迹的确定性短时预测与主链接线。"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.temporal.prediction import ConstantVelocityPredictor
from campus_vla.temporal.rule import TemporalRule
from campus_vla.temporal.tracking import MultiObjectTracker
from test_temporal import _measurement


def _track(history):
    tracker = MultiObjectTracker(filter_window=4)
    tracks = []
    for timestamp, distance, lateral in history:
        tracks = tracker.update(timestamp, [_measurement(distance, lateral)])
    return tracks[0]


def test_constant_velocity_prediction_uses_all_track_points():
    track = _track([(1.0, 12.0, -0.5), (1.5, 11.0, 0.0), (2.0, 10.0, 0.5)])
    prediction = ConstantVelocityPredictor(horizons_s=(0.5, 1.0)).predict(track)
    assert prediction.status == "ok"
    assert prediction.velocity_distance_mps == pytest.approx(-2.0)
    assert prediction.velocity_lateral_mps == pytest.approx(1.0)
    assert [(point.distance_m, point.lateral_m) for point in prediction.points] == [
        (9.0, 1.0), (8.0, 1.5),
    ]
    assert prediction.points[-1].timestamp_s == pytest.approx(3.0)
    payload = prediction.as_dict()
    assert payload["coordinate_frame"] == "ego_relative_distance_lateral"
    assert payload["control_role"] == "read_only"


def test_prediction_explicitly_reports_insufficient_history():
    track = _track([(1.0, 12.0, 0.0)])
    prediction = ConstantVelocityPredictor().predict(track)
    assert prediction.status == "insufficient_history"
    assert prediction.points == ()
    assert prediction.velocity_distance_mps is None


def test_prediction_rejects_invalid_horizons():
    with pytest.raises(ValueError):
        ConstantVelocityPredictor(horizons_s=(1.0, 1.0))
    with pytest.raises(ValueError):
        ConstantVelocityPredictor(horizons_s=(0.0,))


def test_temporal_rule_records_prediction_without_changing_control_contract():
    rule = TemporalRule(filter_window=3)
    rule.decide(1.0, [_measurement(30.0)], speed_mps=2.0)
    action = rule.decide(1.5, [_measurement(28.0)], speed_mps=2.0)
    assert action.intent == "CRUISE"
    assert action.meta["prediction_control_role"] == "read_only"
    prediction = action.meta["predictions"][0]
    assert prediction["track_id"] == action.meta["selected_track_id"]
    assert prediction["status"] == "ok"
    assert prediction["points"][0]["distance_m"] == pytest.approx(26.0)
    assert rule.describe()["prediction"]["source"] == "constant_velocity_ego_relative_v1"
