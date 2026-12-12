"""验收按 run-id 找产物目录的纯 Python 测试（撞名改名后仍能找到 summary）。

``Recorder.unique_run_dir()`` 发现 ``runs/<run_id>`` 已存在时会把新目录改名成
``<run_id>_2``、``_3`` …，真实目录名只写在那个目录的 ``meta.json`` 里。验收脚本
原先硬编码 ``ROOT / "runs" / run_id``，撞名后明明跑成功、summary 就在
``<run_id>_7``，却被判成 ``no_summary_rc0`` —— 一次成功的运行静默变成 invalid。
这里钉住 ``resolve_run_dir`` 的三种布局，以及「只认本次跑出来的 summary」。
"""
import importlib.util
import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
SCRIPT = ROOT / "scripts" / "run_acceptance.py"


def load_acceptance():
    spec = importlib.util.spec_from_file_location("run_acceptance_run_dir", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def acceptance():
    return load_acceptance()


def _run_dir(path: Path, summary: bool = True) -> Path:
    path.mkdir(parents=True)
    if summary:
        (path / "summary.json").write_text('{"frames": 350}', encoding="utf-8")
    return path


def test_resolve_run_dir_uses_the_exact_name_when_it_has_summary(acceptance, tmp_path):
    runs = tmp_path / "runs"
    _run_dir(runs / "acc_cross_v3_d20_vla")
    # 有旧的后缀目录也不该被选中：原名命中就用原名。
    _run_dir(runs / "acc_cross_v3_d20_vla_7")

    found = acceptance.resolve_run_dir(runs, "acc_cross_v3_d20_vla")
    assert found == runs / "acc_cross_v3_d20_vla"


def test_resolve_run_dir_finds_the_renamed_suffix(acceptance, tmp_path):
    runs = tmp_path / "runs"
    # 撞名：原名目录被占，但没有 summary（本次实际写在改名后的目录里）。
    _run_dir(runs / "acc_cross_v3_d20_vla", summary=False)
    _run_dir(runs / "acc_cross_v3_d20_vla_2")
    # 中间还有一次撞名残留，同样带 summary，但不是最新的一次。
    _run_dir(runs / "acc_cross_v3_d20_vla_3")
    target = _run_dir(runs / "acc_cross_v3_d20_vla_7")
    # 序号更大但没 summary：正在写或崩了，不能拿来当本次结果。
    _run_dir(runs / "acc_cross_v3_d20_vla_9", summary=False)

    assert acceptance.resolve_run_dir(runs, "acc_cross_v3_d20_vla") == target


def test_resolve_run_dir_returns_none_when_no_summary_exists(acceptance, tmp_path):
    runs = tmp_path / "runs"
    _run_dir(runs / "acc_lead_medium_rule", summary=False)
    _run_dir(runs / "acc_lead_medium_rule_3", summary=False)

    assert acceptance.resolve_run_dir(runs, "acc_lead_medium_rule") is None
    # 目录都还没有（子进程在 spawn 之前就失败了）同样返回 None。
    assert acceptance.resolve_run_dir(runs, "acc_never_started") is None
    assert acceptance.resolve_run_dir(tmp_path / "missing_runs", "acc_x") is None


def test_resolve_run_dir_ignores_a_summary_from_a_previous_round(acceptance, tmp_path):
    """since 之后写的 summary 才算本次；否则会把上一轮的旧结果认成本次成功。"""
    runs = tmp_path / "runs"
    old = _run_dir(runs / "acc_lead_light_rule_7")
    stamp = 1_000_000.0
    os.utime(old / "summary.json", (stamp, stamp))

    assert acceptance.resolve_run_dir(runs, "acc_lead_light_rule") == old
    assert acceptance.resolve_run_dir(
        runs, "acc_lead_light_rule", since=stamp + 10.0) is None

    fresh = _run_dir(runs / "acc_lead_light_rule_8")
    found = acceptance.resolve_run_dir(
        runs, "acc_lead_light_rule", since=stamp + 10.0)
    assert found == fresh


def test_run_case_records_success_when_recorder_renamed_the_dir(
        acceptance, tmp_path, monkeypatch):
    """事故复现：summary 在 ``<run_id>_7``，rc=0、350 帧，必须判 valid 而不是 invalid。"""
    runs = tmp_path / "runs"
    (runs / "acc_cross_v3_d20_rule").mkdir(parents=True)  # 原名目录残留，没有 summary
    real = runs / "acc_cross_v3_d20_rule_7"
    real.mkdir(parents=True)
    frames = [{"frame_timestamp": i * 0.2, "ego_state": {"speed_mps": 3.0},
               "brake": 0.0, "truth_distance_m": 10.0} for i in range(5)]
    (real / "frames.jsonl").write_text(
        "\n".join(json.dumps(row) for row in frames) + "\n", encoding="utf-8")
    summary = real / "summary.json"
    summary.write_text(json.dumps({
        "frames": 350, "collisions": 83, "duration_s": 3.5,
        "interaction": {"stopped_for_interaction": False},
        "scenario_metrics": {"walkers": []},
    }), encoding="utf-8")
    os.utime(summary, (1_000_000.0, 1_000_000.0))  # 伪装成上一轮残留

    def fake_run(*args, **kwargs):
        # 真实流程里 summary 是子进程跑完才写的：mtime 必须晚于 started_at。
        os.utime(summary, None)
        return SimpleNamespace(returncode=0, stdout="ok", stderr="")

    monkeypatch.setattr(acceptance, "ROOT", tmp_path)
    monkeypatch.setattr(acceptance, "subprocess", SimpleNamespace(run=fake_run))
    case = {"id": "cross_v3_d20", "group": "full_line", "scenario": "pedestrian_crossing",
            "duration": 35, "schemes": ["rule"]}
    cfg = {"schemes": {"rule": {"adapter": "yolo_rule", "mode": "carla_closed_loop"}}}

    row = acceptance.run_case(case, "rule", cfg, 2000, tmp_path / "out", 60.0)

    assert (row["status"], row["reason"]) == ("valid", "")
    assert row["collision"] == 83 and row["frames"] == 350
    assert "acc_cross_v3_d20_rule_7" in row["notes"]


def test_run_acceptance_locates_summary_through_resolve_run_dir():
    """回归：不许再退回硬编码 ``ROOT / "runs" / run_id``。"""
    source = SCRIPT.read_text(encoding="utf-8")
    assert 'resolve_run_dir(ROOT / "runs", run_id' in source
    assert 'run_dir = ROOT / "runs" / run_id' not in source
