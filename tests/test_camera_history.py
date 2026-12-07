"""六路历史环的严格同帧、回看与容量语义。"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.bev import CameraFrame, CameraHistory
from campus_vla.sim.camera_specs import bus_camera_specs


def _frame(cam_id, frame_id, ts=None, valid=True, reason=None, version=None):
    spec = next(spec for spec in bus_camera_specs() if spec.camera_id == cam_id)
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
    for camera_id in cams or [spec.camera_id for spec in bus_camera_specs()]:
        history.push(_frame(camera_id, frame_id, **kwargs))


def test_complete_only_when_all_six_share_frame_and_timestamp():
    history = CameraHistory(bus_camera_specs())
    _push_all(history, 100)
    result = history.select(100)
    assert result.complete and len(result.frames) == 6
    assert result.target_timestamp == pytest.approx(10.0)
    _push_all(history, 101, cams=["front", "rear"])
    assert not history.select(101).complete
    assert "left_front" in history.select(101).excluded


def test_can_look_back_one_frame_to_complete():
    history = CameraHistory(bus_camera_specs())
    others = ["front", "left_front", "right_front", "left_rear", "right_rear"]
    _push_all(history, 100, cams=others)
    _push_all(history, 101, cams=others)
    history.push(_frame("rear", 100))
    assert history.select(100).complete
    assert history.complete_frame_ids() == [100]
    assert not history.select(101).complete


def test_ring_evicts_old_frames():
    history = CameraHistory(bus_camera_specs(), max_frames=3)
    for frame_id in (1, 2, 3, 4, 5):
        _push_all(history, frame_id)
    assert history.frame_ids() == [3, 4, 5]
    with pytest.raises(ValueError, match="无法推断"):
        history.select(1)


def test_duplicate_invalid_and_mismatched_frames_are_excluded():
    history = CameraHistory(bus_camera_specs())
    _push_all(history, 200)
    history.push(_frame("front", 200))
    assert history.select(200).excluded["front"] == "duplicate_target_frame"

    other = CameraHistory(bus_camera_specs())
    _push_all(other, 201, cams=[spec.camera_id for spec in bus_camera_specs() if spec.camera_id != "front"])
    other.push(_frame("front", 201, version="other"))
    assert other.select(201).excluded["front"] == "config_version_mismatch"

    invalid = CameraHistory(bus_camera_specs())
    _push_all(invalid, 202)
    invalid.push(_frame("front", 202, ts=99.0))
    assert invalid.select(202).excluded["front"] == "duplicate_target_frame"


def test_timestamp_mismatch_does_not_assemble():
    history = CameraHistory(bus_camera_specs())
    _push_all(history, 300)
    result = history.select(300, 999.0)
    assert not result.complete
    assert set(result.excluded.values()) == {"timestamp_mismatch"}


def test_unknown_camera_and_empty_history_fail_explicitly():
    history = CameraHistory(bus_camera_specs())
    with pytest.raises(ValueError, match="未声明"):
        history.push(CameraFrame(
            camera_id="lidar_top", sensor_frame=1, sim_timestamp=0.0,
            config_version="x", image=None,
        ))
    assert history.latest_frame_id() is None
    with pytest.raises(ValueError, match="无法推断"):
        history.select(1)
