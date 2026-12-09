"""六路历史环的严格同帧、回看、时间推断与容量语义。"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.bev import CameraFrame, CameraHistory
from campus_vla.sim.camera_specs import bus_camera_specs


def _specs():
    return bus_camera_specs()


def _frame(cam_id, frame_id, ts=None, valid=True, reason=None, version=None):
    spec = next(spec for spec in _specs() if spec.camera_id == cam_id)
    return CameraFrame(
        camera_id=cam_id,
        sensor_frame=frame_id,
        sim_timestamp=float(frame_id) * 0.1 if ts is None else float(ts),
        config_version=version or spec.config_version,
        image="fake",
        valid=valid,
        invalid_reason=reason,
    )


def _push_all(history, frame_id, cams=None, **kwargs):
    for camera_id in cams or [spec.camera_id for spec in _specs()]:
        history.push(_frame(camera_id, frame_id, **kwargs))


def test_complete_when_all_six_share_frame():
    history = CameraHistory(_specs())
    _push_all(history, 100)
    result = history.select(100, 10.0)
    assert result.complete
    assert len(result.frames) == 6
    assert {frame.camera_id for frame in result.frames} == {
        spec.camera_id for spec in _specs()
    }


def test_select_infers_historical_timestamp():
    history = CameraHistory(_specs())
    _push_all(history, 100)
    result = history.select(100)
    assert result.complete
    assert result.target_timestamp == pytest.approx(10.0)


def test_incomplete_reports_reason_when_one_camera_missing():
    history = CameraHistory(_specs())
    _push_all(
        history,
        100,
        cams=["front", "rear", "left_front", "right_front", "left_rear"],
    )
    result = history.select(100, 10.0)
    assert not result.complete
    assert "right_rear" in result.excluded
    assert result.excluded["right_rear"].startswith("missing_target_frame")


def test_can_look_back_one_frame_to_complete():
    history = CameraHistory(_specs())
    others = ["front", "left_front", "right_front", "left_rear", "right_rear"]
    _push_all(history, 100, cams=others)
    _push_all(history, 101, cams=others)
    history.push(_frame("rear", 100, ts=10.0))

    result = history.select(100, 10.0)
    assert result.complete
    assert all(frame.sensor_frame == 100 for frame in result.frames)
    assert history.complete_frame_ids() == [100]
    assert not history.select(101, 10.1).complete
    assert "rear" in history.select(101).excluded


def test_ring_evicts_old_frames():
    history = CameraHistory(_specs(), max_frames=3)
    for frame_id in (1, 2, 3, 4, 5):
        _push_all(history, frame_id)
    assert history.frame_ids() == [3, 4, 5]
    assert not history.select(1, 0.1).complete
    with pytest.raises(ValueError, match="无法推断"):
        history.select(1)


def test_invalid_frame_is_excluded():
    history = CameraHistory(_specs())
    _push_all(
        history,
        201,
        cams=[spec.camera_id for spec in _specs() if spec.camera_id != "front"],
    )
    history.push(_frame("front", 201, valid=False, reason="black_frame"))
    result = history.select(201, 20.1)
    assert not result.complete
    assert result.excluded["front"].startswith("invalid_frame")


def test_duplicate_target_frame_is_reported():
    history = CameraHistory(_specs())
    _push_all(history, 200)
    history.push(_frame("front", 200))
    result = history.select(200)
    assert not result.complete
    assert result.excluded["front"] == "duplicate_target_frame"


def test_config_version_mismatch_is_excluded():
    history = CameraHistory(_specs())
    _push_all(
        history,
        300,
        cams=[spec.camera_id for spec in _specs() if spec.camera_id != "front"],
    )
    history.push(_frame("front", 300, version="something-else"))
    result = history.select(300)
    assert not result.complete
    assert result.excluded["front"] == "config_version_mismatch"


def test_timestamp_mismatch_does_not_assemble():
    history = CameraHistory(_specs())
    _push_all(history, 300)
    result = history.select(300, 999.0)
    assert not result.complete
    assert set(result.excluded.values()) == {"timestamp_mismatch"}


def test_unknown_camera_id_raises():
    history = CameraHistory(_specs())
    with pytest.raises(ValueError, match="未声明的 camera_id"):
        history.push(CameraFrame(
            camera_id="lidar_top",
            sensor_frame=1,
            sim_timestamp=0.0,
            config_version="x",
            image=None,
        ))


def test_complete_frame_ids_lists_only_assemblable_frames():
    history = CameraHistory(_specs())
    _push_all(history, 10)
    _push_all(history, 11, cams=["front", "rear", "left_front"])
    _push_all(history, 12)
    assert history.complete_frame_ids() == [10, 12]


def test_describe_is_serialisable():
    history = CameraHistory(_specs())
    _push_all(history, 7)
    description = history.describe()
    assert description["buffered"] == 6
    assert 7 in description["frame_ids"]


def test_empty_history_semantics_depend_on_timestamp_explicitness():
    history = CameraHistory(_specs())
    assert history.latest_frame_id() is None
    assert not history.select(1, 0.0).complete
    with pytest.raises(ValueError, match="无法推断"):
        history.select(1)
