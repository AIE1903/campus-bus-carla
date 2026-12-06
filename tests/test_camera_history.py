"""六路相机历史环的用例：全部纯 Python，不需要 CARLA。

覆盖录制端最依赖的三件事：
1. **严格同帧**：只有六路凑齐同一帧才算完整，缺一路就不完整并给出原因；
2. **回看能力**：各路到达延迟不同时，能回头取到前一帧凑齐（这正是 `_bev_latest` 做不到的）；
3. **环容量**：超过 `max_frames` 的旧帧被淘汰，且不会把淘汰后的帧误判为"可用"。
"""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.bev import CameraFrame, CameraHistory, synchronize_frames
from campus_vla.sim.camera_specs import bus_camera_specs


def _specs():
    return bus_camera_specs()


def _frame(cam_id, frame_id, ts=None, valid=True, reason=None, version=None):
    spec = next(s for s in _specs() if s.camera_id == cam_id)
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
    for cam in (cams or [s.camera_id for s in _specs()]):
        history.push(_frame(cam, frame_id, **kwargs))


def test_complete_when_all_six_share_frame():
    h = CameraHistory(_specs())
    _push_all(h, 100)
    res = h.select(100, 10.0)
    assert res.complete
    assert len(res.frames) == 6
    assert {f.camera_id for f in res.frames} == {s.camera_id for s in _specs()}


def test_incomplete_reports_reason_when_one_camera_missing():
    h = CameraHistory(_specs())
    _push_all(h, 100, cams=["front", "rear", "left_front", "right_front", "left_rear"])
    res = h.select(100, 10.0)
    assert not res.complete
    assert "right_rear" in res.excluded
    assert res.excluded["right_rear"].startswith("missing_target_frame")


def test_can_look_back_one_frame_to_complete():
    """核心用例：rear 迟到一帧，但历史上还能凑齐 —— 这正是录制需要的回看。"""
    h = CameraHistory(_specs())
    # 第 100 帧：rear 没来
    _push_all(h, 100, cams=["front", "left_front", "right_front", "left_rear", "right_rear"])
    # 第 101 帧：rear 到的是 100 帧的数据（传感器延迟）
    h.push(_frame("rear", 100, ts=10.0))
    # 101 帧其余相机也到了
    _push_all(h, 101, cams=["front", "left_front", "right_front", "left_rear", "right_rear"])

    res100 = h.select(100, 10.0)
    assert res100.complete, "历史上应能凑齐第 100 帧"
    assert all(f.sensor_frame == 100 for f in res100.frames)

    res101 = h.select(101, 10.1)
    assert not res101.complete
    assert "rear" in res101.excluded


def test_ring_evicts_old_frames():
    h = CameraHistory(_specs(), max_frames=3)
    for fid in (1, 2, 3, 4, 5):
        _push_all(h, fid)
    assert h.frame_ids() == [3, 4, 5]
    assert not h.select(1, 0.1).complete, "淘汰掉的帧不能还认为可用"


def test_invalid_frame_is_excluded():
    """无效帧要被排除。

    注意：同一帧号收到两份同样会被判 `duplicate_target_frame`（sync 里那条判断在前），
    所以这里让"无效的 front"成为该帧唯一的 front 帧，才能测到 invalid 分支。
    """
    h = CameraHistory(_specs())
    _push_all(h, 201, cams=[c for c in [s.camera_id for s in _specs()] if c != "front"])
    h.push(_frame("front", 201, valid=False, reason="black_frame"))
    res = h.select(201, 20.1)
    assert not res.complete
    assert res.excluded["front"].startswith("invalid_frame")


def test_duplicate_target_frame_is_reported():
    """同一帧号收到两份同路帧时，sync 判 duplicate —— 录了两次就说明写入端有问题。"""
    h = CameraHistory(_specs())
    _push_all(h, 200)
    h.push(_frame("front", 200))
    res = h.select(200, 20.0)
    assert not res.complete
    assert res.excluded["front"] == "duplicate_target_frame"


def test_config_version_mismatch_is_excluded():
    h = CameraHistory(_specs())
    _push_all(h, 300)
    h.push(_frame("front", 300, version="something-else"))
    res = h.select(300, 30.0)
    assert not res.complete
    assert "front" in res.excluded


def test_unknown_camera_id_raises():
    h = CameraHistory(_specs())
    with pytest.raises(ValueError, match="未声明的 camera_id"):
        h.push(_frame("front", 1).__class__(
            camera_id="lidar_top", sensor_frame=1, sim_timestamp=0.0,
            config_version="x", image=None))


def test_complete_frame_ids_lists_only_assemblable_frames():
    h = CameraHistory(_specs())
    _push_all(h, 10)
    _push_all(h, 11, cams=["front", "rear", "left_front"])   # 只有三路
    _push_all(h, 12)
    assert h.complete_frame_ids() == [10, 12]


def test_describe_is_serialisable():
    h = CameraHistory(_specs())
    _push_all(h, 7)
    d = h.describe()
    assert d["buffered"] == 6
    assert 7 in d["frame_ids"]


def test_empty_history_reports_incomplete():
    h = CameraHistory(_specs())
    res = h.select(1, 0.0)
    assert not res.complete
    assert h.latest_frame_id() is None


# ------------------------------------------------- 容差组装（±k 帧）
def test_tolerance_completes_when_phases_differ_by_one():
    """六路相位差 1 帧是最常见的情形：严格同帧失败，容差 1 能齐。"""
    h = CameraHistory(_specs())
    for spec in _specs():
        if spec.camera_id != "rear":
            h.push(_frame(spec.camera_id, 100))
    # rear 只到 101（晚一帧）——这才是真实的相位差
    h.push(_frame("rear", 101))
    assert not h.select(100, 10.0).complete      # 严格同帧：不齐
    r = h.select_with_tolerance(100, 10.0, tolerance=1)
    assert r.complete
    assert r.max_span_frames == 1
    assert r.chosen["rear"].sensor_frame == 101


def test_tolerance_picks_nearest_per_camera():
    h = CameraHistory(_specs())
    for cam in [s.camera_id for s in _specs()]:
        h.push(_frame(cam, 100))
        h.push(_frame(cam, 101))
    r = h.select_with_tolerance(100, 10.0, tolerance=1)
    assert r.complete
    assert all(f.sensor_frame == 100 for f in r.frames), "应优先取最近的那一帧"


def test_tolerance_reports_missing_beyond_window():
    h = CameraHistory(_specs())
    for spec in _specs():
        if spec.camera_id != "rear":
            h.push(_frame(spec.camera_id, 100))
    h.push(_frame("rear", 105))
    r = h.select_with_tolerance(100, 10.0, tolerance=1)
    assert not r.complete
    assert r.excluded["rear"].startswith("outside_tolerance")


def test_tolerance_zero_equals_strict():
    h = CameraHistory(_specs())
    for spec in _specs():
        if spec.camera_id != "rear":
            h.push(_frame(spec.camera_id, 100))
    h.push(_frame("rear", 101))
    r = h.select_with_tolerance(100, 10.0, tolerance=0)
    assert not r.complete
