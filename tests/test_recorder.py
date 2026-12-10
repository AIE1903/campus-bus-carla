"""记录器：异步写图、唯一 run 目录、逐帧 Track 时间线与刷盘。"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.recorder import Recorder, unique_run_dir
from campus_vla.vla.base import Action


def _result(timestamp: float = 1.0) -> SimpleNamespace:
    return SimpleNamespace(
        timestamp=timestamp,
        frame=np.full((16, 16, 3), 7, dtype=np.uint8),
        speed_mps=1.0,
        truth_distance_m=9.0,
        truth_target="vehicle",
        truth_in_corridor=True,
        collision=False,
        progress_m=1.0,
    )


def test_unique_run_dir_never_reuses_an_existing_run(tmp_path: Path) -> None:
    first = unique_run_dir(tmp_path, "20261129_120000")
    first.mkdir()
    second = unique_run_dir(tmp_path, "20261129_120000")
    assert second.name == "20261129_120000_2"
    second.mkdir()
    assert unique_run_dir(tmp_path, "20261129_120000").name == "20261129_120000_3"


def test_recorder_does_not_append_into_an_existing_run(tmp_path: Path) -> None:
    """同秒两次启动各自拿到目录：旧目录的 frames.jsonl 不能被追加写。"""
    with Recorder(run_id="dup", out_root=tmp_path, image_every_n=1000) as first:
        first.write(_result(), Action(throttle=0.5))
        first_dir = first.dir
    with Recorder(run_id="dup", out_root=tmp_path, image_every_n=1000) as second:
        second.write(_result(), Action(throttle=0.5))
        assert second.dir != first_dir
        assert second.run_id == "dup_2"
    assert len((first_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()) == 1
    meta = json.loads((second.dir / "meta.json").read_text(encoding="utf-8"))
    assert meta["run_id"] == "dup_2" and meta["run_id_renamed"] is True


def test_frames_jsonl_carries_track_timeline(tmp_path: Path) -> None:
    action = Action(
        throttle=0.0,
        brake=0.6,
        intent="BRAKE",
        meta={
            "perception_distance_m": 8.5,
            "selected_track_id": 1,
            "selection_source": "observed_track",
            "near_jump_rejected": False,
            "selected_track_established": True,
            "tracks": [
                {
                    "track_id": 1,
                    "class_name": "car",
                    "observed_now": True,
                    "confirmed": True,
                    "established": True,
                    "filtered_distance_m": 8.5,
                    "filtered_lateral_m": 0.2,
                    "time_since_last_seen_s": 0.0,
                    "hits": 4,
                    "misses": 0,
                    "history": [{"timestamp_s": 1.0, "raw_distance_m": 8.5}],
                }
            ],
        },
    )
    with Recorder(run_id="tracks", out_root=tmp_path, image_every_n=1000) as recorder:
        recorder.write(_result(), action, decision={"action_source": "inference"})
    row = json.loads(
        (recorder.dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()[0]
    )
    assert row["selected_track_id"] == 1
    assert row["selection_source"] == "observed_track"
    assert row["tracks"][0]["track_id"] == 1
    assert row["tracks"][0]["established"] is True
    # 完整历史不复制进 frames.jsonl，逐帧时间线只留摘要
    assert "history" not in row["tracks"][0]


def test_frames_jsonl_without_tracks_keeps_null_field(tmp_path: Path) -> None:
    with Recorder(run_id="plain", out_root=tmp_path, image_every_n=1000) as recorder:
        recorder.write(_result(), Action(throttle=0.5))
    row = json.loads(
        (recorder.dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()[0]
    )
    assert row["tracks"] is None


def test_images_are_written_before_close_returns(tmp_path: Path) -> None:
    with Recorder(
        run_id="images", out_root=tmp_path, image_every_n=1, record_inference_images=True
    ) as recorder:
        for index in range(5):
            recorder.write(_result(1.0 + index * 0.05), Action(throttle=0.5))
        image_dir = recorder.dir / "images"
    assert len(list(image_dir.glob("*.jpg"))) == 5
    assert recorder.image_stats["dropped"] == 0


def test_missions_jsonl_and_frame_mission_fields(tmp_path: Path) -> None:
    action = Action(
        brake=1.0,
        intent="STOP",
        meta={
            "mission_id": "m1",
            "plan_id": "m1-p1",
            "mission_state": "STOPPING",
            "mission_remaining_m": 0.0,
            "mission_stop_reason": "goal_reached",
        },
    )
    with Recorder(run_id="mission", out_root=tmp_path, image_every_n=1000) as recorder:
        recorder.write(_result(), action, decision={"action_source": "inference"})
        recorder.write_mission({"event": "summary", "mission_id": "m1"})
        image_file = recorder.save_mission_image(
            np.zeros((8, 8, 3), dtype=np.uint8), "m1_preplan"
        )
        recorder_dir = recorder.dir

    frame = json.loads((recorder_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()[0])
    assert frame["mission_id"] == "m1"
    assert frame["plan_id"] == "m1-p1"
    assert frame["mission_state"] == "STOPPING"
    assert frame["mission_stop_reason"] == "goal_reached"
    mission = json.loads((recorder_dir / "missions.jsonl").read_text(encoding="utf-8").splitlines()[0])
    assert mission["event"] == "summary"
    assert (recorder_dir / image_file).is_file()


def test_slow_disk_applies_backpressure_without_dropping_images(tmp_path: Path) -> None:
    """队列满时等待写线程，提交过的验收图像必须全部落盘。"""

    def slow_write(path, image, params):  # noqa: ANN001 - 模拟慢盘
        time.sleep(0.05)
        path.write_bytes(b"x")

    with patch("campus_vla.recorder._imwrite_unicode", side_effect=slow_write):
        with Recorder(
            run_id="slow", out_root=tmp_path, image_every_n=1, max_pending_images=1
        ) as recorder:
            started = time.monotonic()
            for index in range(20):
                recorder.write(_result(1.0 + index * 0.05), Action(throttle=0.5))
            elapsed = time.monotonic() - started
        stats = recorder.image_stats
    assert stats["submitted"] == stats["written"] == 20
    assert stats["dropped"] == 0 and stats["errors"] == []
    assert stats["backpressure_waits"] > 0
    assert stats["backpressure_wait_s"] > 0.0
    assert elapsed >= 0.5
    assert len(list((recorder.dir / "images").glob("*.jpg"))) == 20


def test_bev_images_wait_for_slow_disk_without_dropping_a_frame(
    tmp_path: Path, monkeypatch
) -> None:
    def slow_write(path, image, params):  # noqa: ANN001 - 模拟慢盘
        time.sleep(0.001)
        path.write_bytes(b"x")

    monkeypatch.setattr("campus_vla.recorder._imwrite_unicode", slow_write)
    with Recorder(
        run_id="bev_slow",
        out_root=tmp_path,
        image_every_n=1000,
        max_pending_images=1,
    ) as recorder:
        for sample_index in range(30):
            batch = SimpleNamespace(frames=tuple(
                SimpleNamespace(
                    image=np.zeros((2, 2, 3), dtype=np.uint8),
                    sensor_frame=100 + sample_index,
                    camera_id="camera_%d" % camera_index,
                )
                for camera_index in range(6)
            ))
            result = SimpleNamespace(as_dict=lambda: {"status": "complete"})
            recorder.write_bev(
                result,
                batch,
                record_images=True,
                image_write_timeout_s=1.0,
            )
        recorder_dir = recorder.dir

    stats = recorder.image_stats
    assert stats["submitted"] == stats["written"] == 180
    assert stats["dropped"] == 0 and stats["errors"] == []
    images = list((recorder_dir / "bev" / "images").glob("*.png"))
    assert len(images) == 180
    rows = [
        json.loads(line)
        for line in (recorder_dir / "bev" / "samples.jsonl").read_text(
            encoding="utf-8"
        ).splitlines()
    ]
    assert len(rows) == 30
    for row in rows:
        assert len(row["images"]) == 6
        assert all(image["queued"] for image in row["images"])
        assert all((recorder_dir / image["image_file"]).is_file() for image in row["images"])
