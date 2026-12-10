"""VLA 输入包：历史帧时间/位姿对齐与图像完整性。"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.bev.contracts import CameraFrame, EgoPose
from campus_vla.bev.history import CameraHistory
from campus_vla.sim.camera_specs import bus_camera_specs
from scripts.record_vla_log import VlaLogWriter
from tools.vla.replay_openloop import predict_constant_velocity


class FakeEnv:
    def __init__(self):
        self.specs = bus_camera_specs()
        self.history = CameraHistory(self.specs, max_frames=3)
        timestamps = {39: 3.9, 40: 4.0, 41: 4.05}

        def push(spec, frame_id):
            self.history.push(CameraFrame(
                camera_id=spec.camera_id,
                sensor_frame=frame_id,
                sim_timestamp=timestamps[frame_id],
                config_version=spec.config_version,
                image=np.full((2, 2, 3), 7, dtype=np.uint8),
            ))

        for spec in self.specs:
            if spec.camera_id != "rear":
                push(spec, 39)
            push(spec, 40)
        push(self.specs[0], 41)
        self.poses = {
            frame_id: EgoPose(
                sensor_frame=frame_id, sim_timestamp=timestamps[frame_id],
                x_m=float(frame_id), y_m=20.0, z_m=0.0,
                roll_deg=0.0, pitch_deg=0.0, yaw_deg=90.0,
                speed_mps=8.0,
            )
            for frame_id in (39, 40, 41)
        }

    def available_frames(self):
        return self.history.frame_ids()

    def assemblable_frames(self):
        return self.history.complete_frame_ids()

    def multi_camera_frame_at(self, frame_id, timestamp=None):
        return self.history.select(frame_id, timestamp)

    def ego_pose_at(self, frame_id):
        return self.poses[frame_id]


def test_vla_log_uses_historical_frame_timestamp_and_pose_without_drops(
    tmp_path: Path, monkeypatch
):
    def slow_write(path, image, params):
        time.sleep(0.002)
        path.write_bytes(b"image")

    monkeypatch.setattr("campus_vla.recorder._imwrite_unicode", slow_write)
    writer = VlaLogWriter(tmp_path, "aligned", bus_camera_specs(), queue_size=1)
    env = FakeEnv()
    assert writer.record(env) == 1
    assert writer.record(env) == 0
    stats = writer.close({"map": "fake"})
    run_dir = writer.dir

    assert stats["written_frames"] == 1
    assert stats["incomplete_ticks"] == 1
    assert stats["scheduled_frames"] == 2
    assert stats["complete_frame_ratio"] == 0.5
    assert stats["skipped_out_of_schedule"] == 1
    assert stats["submitted_images"] == stats["written_images"] == 6
    assert stats["dropped_images"] == 0 and stats["image_errors"] == []
    rows = [
        json.loads(line)
        for line in (run_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert len(rows) == 2
    assert rows[0]["frame_id"] == 39 and rows[0]["images"] is None
    assert rows[0]["sync"]["status"] == "incomplete"
    row = rows[1]
    assert row["frame_id"] == 40 and row["sim_ts"] == 4.0
    assert row["ego"]["sensor_frame"] == 40
    assert row["ego"]["position_m"] == [40.0, 20.0, 0.0]
    assert row["ego"]["x"] == 40.0 and row["ego"]["y"] == 20.0
    assert row["ego"]["yaw"] == 90.0
    assert row["ego"]["speed_mps"] == 8.0
    assert predict_constant_velocity(row, 3.0, 0.5)[-1] == (0.0, 24.0)
    assert row["sync"]["status"] == "complete"
    assert len(row["images"]) == 6
    assert all((run_dir / path).is_file() for path in row["images"].values())
    manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["image_write_policy"] == "bounded_queue_backpressure"
    camera = manifest["cameras"][0]
    assert camera["translation_m"] == [camera["x_m"], camera["y_m"], camera["z_m"]]
    assert camera["rotation_deg"] == [
        camera["roll_deg"], camera["pitch_deg"], camera["yaw_deg"]
    ]
    assert manifest["map"] == "fake"


def test_assemble_delay_holds_back_newest_frames(tmp_path: Path):
    """留 2 拍余量时只组装更老的帧，给迟到相机补帧的时间。"""
    writer = VlaLogWriter(
        tmp_path, "delayed", bus_camera_specs(), assemble_delay=2
    )
    env = FakeEnv()
    assert writer.record(env) == 0  # 只剩 39 可组装，且缺 rear
    stats = writer.close({"map": "fake"})
    assert stats["incomplete_ticks"] == 1
    assert stats["written_frames"] == 0
    rows = [
        json.loads(line)
        for line in (writer.dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert [row["frame_id"] for row in rows] == [39]