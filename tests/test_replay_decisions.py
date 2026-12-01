"""原始输入决策重放的配置校验与 Recorder→CLI 端到端测试。"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.agent.loop import AgentLoop
from campus_vla.recorder import Recorder
from campus_vla.vla.base import Action
from campus_vla.vla.registry import build


class FakeEnv:
    camera_height_m = 3.56
    camera_pitch_deg = -19.0

    def __init__(self) -> None:
        self.world_time = 0.0
        self.progress_m = 0.0

    def tick(self, action: Action):
        self.world_time += 0.05
        self.progress_m += action.throttle * 0.1
        return SimpleNamespace(
            timestamp=self.world_time,
            frame=np.full((8, 8, 3), 127, dtype=np.uint8),
            speed_mps=0.0,
            truth_distance_m=None,
            truth_target=None,
            truth_in_corridor=False,
            collision=False,
            progress_m=self.progress_m,
        )


def test_decision_replay_config_verification_has_three_states() -> None:
    from scripts.replay_decisions import _config_matches

    assert _config_matches({"conf": 0.25}, {"conf": 0.25}) is True
    assert _config_matches({"conf": 0.25}, {"conf": 0.5}) is False
    assert _config_matches(None, {"conf": 0.25}) is None


def test_recorder_to_cli_decision_replay_roundtrip(tmp_path: Path) -> None:
    env = FakeEnv()
    adapter = build("mock")
    with Recorder(
        run_id="source",
        out_root=tmp_path,
        scenario="free_drive",
        meta={
            "adapter": "mock",
            "adapter_config": adapter.describe(),
            "code_commit": "test-commit",
        },
        record_inference_images=True,
        image_every_n=1000,
    ) as recorder:
        stats = AgentLoop(env, adapter, recorder=recorder).run(0.2)
        run_dir = recorder.dir

    output = tmp_path / "replayed"
    completed = subprocess.run(
        [
            sys.executable,
            str(ROOT / "scripts" / "replay_decisions.py"),
            str(run_dir),
            "--output",
            str(output),
        ],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
        timeout=30,
    )
    summary = json.loads((output / "summary.json").read_text(encoding="utf-8"))
    rows = [
        json.loads(line)
        for line in (output / "actions.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert summary["replayed_inputs"] == stats["inference_submitted"]
    assert summary["compared_original_actions"] > 0
    assert summary["matched_original_actions"] == summary["compared_original_actions"]
    assert summary["physical_simulation"] is False
    assert summary["source_config_verified"] is True
    assert len(rows) == stats["inference_submitted"]
    assert list((run_dir / "inference_images").glob("*.png"))
    assert "重放产物" in completed.stdout

    meta_path = run_dir / "meta.json"
    changed_meta = json.loads(meta_path.read_text(encoding="utf-8"))
    changed_meta["adapter_config"]["cruise_speed_mps"] += 1.0
    meta_path.write_text(json.dumps(changed_meta), encoding="utf-8")
    mismatch = subprocess.run(
        [
            sys.executable,
            str(ROOT / "scripts" / "replay_decisions.py"),
            str(run_dir),
            "--output",
            str(tmp_path / "replayed-config-mismatch"),
        ],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
        timeout=30,
    )
    mismatch_summary = json.loads(
        (tmp_path / "replayed-config-mismatch" / "summary.json").read_text(
            encoding="utf-8"
        )
    )
    assert mismatch_summary["source_config_verified"] is False
    assert "不能解释为同配置复现" in mismatch.stdout
