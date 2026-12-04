"""记录层：路线/车站字段与 meta 版本号的落盘测试。"""

from __future__ import annotations

import json
from types import SimpleNamespace

import numpy as np

from campus_vla.recorder import Recorder
from campus_vla.vla.base import Action


def _result(timestamp: float = 1.0):
    return SimpleNamespace(
        timestamp=timestamp,
        frame=np.zeros((8, 8, 3), dtype=np.uint8),
        truth_distance_m=None,
        truth_target=None,
        truth_in_corridor=None,
        speed_mps=0.0,
        collision=False,
        progress_m=0.0,
    )


def _frame_record(run_dir):
    lines = (run_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()
    return [json.loads(line) for line in lines]


def test_recorder_writes_route_fields_from_action_meta(tmp_path) -> None:
    recorder = Recorder(out_root=tmp_path, scenario="route_skill_test")
    action = Action(throttle=0.0, brake=1.0, steer=0.0, intent="STOP")
    action.meta.update(
        {
            "route_progress_m": 41.5,
            "station_remaining_m": 3.25,
            "skill_state": "dwelling",
            "skill_target": "station:gate",
        }
    )
    recorder.write(_result(), action)
    recorder.close()

    record = _frame_record(recorder.dir)[0]
    assert record["route_progress_m"] == 41.5
    assert record["station_remaining_m"] == 3.25
    assert record["skill_state"] == "dwelling"
    assert record["skill_target"] == "station:gate"


def test_recorder_writes_null_when_fields_absent(tmp_path) -> None:
    recorder = Recorder(out_root=tmp_path, scenario="route_skill_test")
    recorder.write(_result(), Action(throttle=0.5, brake=0.0, steer=0.0))
    recorder.close()

    record = _frame_record(recorder.dir)[0]
    # 字段始终存在（便于下游统一读列），没有值时是 null。
    assert "route_progress_m" in record and record["route_progress_m"] is None
    assert "station_remaining_m" in record and record["station_remaining_m"] is None


def test_update_meta_merges_library_versions(tmp_path) -> None:
    recorder = Recorder(out_root=tmp_path, scenario="route_skill_test")
    recorder.update_meta(
        {
            "route_library": {
                "library_version": "routes-v1",
                "routes": {"loop": {"version": "2026-12-04", "length_m": 120.0}},
            },
            "station_library": {"require_verified": True, "stations": {"gate": {"s_m": 80.0}}},
        }
    )
    recorder.close()

    meta = json.loads((recorder.dir / "meta.json").read_text(encoding="utf-8"))
    assert meta["route_library"]["library_version"] == "routes-v1"
    assert meta["route_library"]["routes"]["loop"]["version"] == "2026-12-04"
    assert meta["station_library"]["require_verified"] is True
    # 原有 meta 字段不能被 update_meta 冲掉。
    assert meta["scenario"] == "route_skill_test"
    assert "meta_updated_at" in meta
