"""Exercise the replay CLI and its file semantics without loading a YOLO checkpoint."""
import json

import cv2
import numpy as np
import pytest

from campus_vla.perception.yolo import Detection
from scripts import replay_campus_yolo as replay


class _FixedDetector:
    def __init__(self, *args, **kwargs):
        pass

    def detect_objects(self, rgb):
        assert rgb.dtype == np.uint8 and rgb.shape == (720, 1280, 3)
        return [Detection(0, "person", 0.95, 630, 400, 650, 500)]


def _write_manifest(directory, exposures):
    image = np.zeros((720, 1280, 3), dtype=np.uint8)
    ok, encoded = cv2.imencode(".png", image)
    assert ok
    (directory / "帧.png").write_bytes(encoded.tobytes())
    camera = np.eye(4)
    camera[2, 3] = 2.0
    records = [
        {
            "run": run, "t": t, "image": "帧.png", "camera_matrix": camera.tolist(),
            "ego_pose": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0},
        }
        for run, t in exposures
    ]
    path = directory / "frames.jsonl"
    path.write_text("".join(json.dumps(record) + "\n" for record in records), encoding="utf8")
    return path


def _run(monkeypatch, manifest, output):
    monkeypatch.setattr(replay, "CampusDetector", _FixedDetector)
    replay.main(["--manifest", str(manifest), "--output", str(output), "--weights", "unused.pt"])


def test_interleaved_runs_keep_separate_motion_histories(tmp_path, monkeypatch):
    manifest = _write_manifest(tmp_path, [("a", 1.0), ("b", 0.2), ("a", 1.5), ("b", 0.6)])
    output = tmp_path / "results.jsonl"
    _run(monkeypatch, manifest, output)
    rows = [json.loads(line) for line in output.read_text(encoding="utf8").splitlines()]
    assert [r["run"] for r in rows] == ["a", "b", "a", "b"]
    assert [r["prediction"]["tracks"][0]["direction"] for r in rows] == [None, None, "still", "still"]
    assert all(r["prediction"]["tracks"][0]["track_id"] == 1 for r in rows)
    assert all(r["detections"][0]["label"] == "person" for r in rows)


def test_invalid_late_frame_preserves_previous_output(tmp_path, monkeypatch):
    manifest = _write_manifest(tmp_path, [("a", 0.3), ("a", 0.3)])
    output = tmp_path / "results.jsonl"
    previous = b'{"previous":true}\n'
    output.write_bytes(previous)
    before = set(tmp_path.iterdir())
    with pytest.raises(ValueError, match=r"frames\.jsonl line 2: .*strictly increasing"):
        _run(monkeypatch, manifest, output)
    assert output.read_bytes() == previous
    assert set(tmp_path.iterdir()) == before
