"""规划器：JSON 文件入口与 Qwen 的 prompt/依赖边界。"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission.planner import JsonMissionPlanner, PlannerUnavailable  # noqa: E402
from campus_vla.mission.qwen_planner import (  # noqa: E402
    PROMPT_VERSION,
    QwenMissionPlanner,
    _system_prompt,
)
from campus_vla.mission.schema import MissionRequest  # noqa: E402


def _request(**overrides) -> MissionRequest:
    payload = {
        "mission_id": "m1",
        "instruction": "如果前方道路可通行，就前进 100 米并最终停稳；否则保持停车",
        "observation_id": "obs-1",
        "observation_timestamp": 1.0,
        "frame": None,
        "route_progress_m": 0.0,
        "speed_mps": 0.0,
    }
    payload.update(overrides)
    return MissionRequest(**payload)


def test_json_planner_reads_file_and_reports_provenance(tmp_path: Path) -> None:
    path = tmp_path / "plan.json"
    text = '{"version": 1, "skills": [{"name": "stop"}]}'
    path.write_text(text, encoding="utf-8")
    planner = JsonMissionPlanner(path)
    planner.ensure_available()
    output = planner.plan(_request())
    assert output.text == text
    assert output.planner_type == "json"
    assert output.started_at_wall is not None
    assert output.ended_at_wall is not None
    assert planner.describe()["realtime_vlm"] is False


def test_json_planner_missing_file_fails_explicitly(tmp_path: Path) -> None:
    planner = JsonMissionPlanner(tmp_path / "missing.json")
    with pytest.raises(PlannerUnavailable):
        planner.ensure_available()


def test_qwen_prompt_contains_schema_but_not_truth_or_tools() -> None:
    prompt = _system_prompt(1.0, 200.0)
    assert "go_forward" in prompt
    assert "stop" in prompt
    assert "JSON" in prompt
    assert "truth" not in prompt.lower()
    assert "yolo" not in prompt.lower()


def test_qwen_plan_uses_fake_generation_and_records_identity() -> None:
    class FakeQwen(QwenMissionPlanner):
        def ensure_available(self) -> None:
            pass

        def _load(self) -> None:
            pass

        def _generate(self, request: MissionRequest) -> str:
            assert request.instruction
            return '{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}'

    planner = FakeQwen(model_id="fake/qwen", model_revision="rev-1")
    output = planner.plan(_request())
    assert output.model_id == "fake/qwen"
    assert output.model_revision == "rev-1"
    assert output.prompt_version == PROMPT_VERSION
    assert output.planner_type == "qwen"
    assert output.decode_config == {"do_sample": False, "max_new_tokens": 128}


def test_qwen_plan_records_actual_commit_and_runtime_versions() -> None:
    class FakeQwen(QwenMissionPlanner):
        def ensure_available(self) -> None:
            pass

        def _load(self) -> None:
            pass

        def _generate(self, request: MissionRequest) -> str:
            return '{"version": 1, "skills": [{"name": "stop"}]}'

    planner = FakeQwen()
    planner._model_commit_hash = "deadbeef"
    planner._runtime_versions = {"torch": "2.15.0+cu132", "transformers": "5.24.1"}
    output = planner.plan(_request())
    assert output.model_commit_hash == "deadbeef"
    assert output.runtime_versions["torch"] == "2.15.0+cu132"


def test_qwen_missing_dependency_is_explicit(monkeypatch) -> None:
    import campus_vla.mission.qwen_planner as module

    monkeypatch.setattr(module, "_REQUIRED_MODULES", ("__definitely_missing__",))
    planner = QwenMissionPlanner()
    with pytest.raises(PlannerUnavailable) as exc:
        planner.ensure_available()
    assert "requirements-qwen.txt" in str(exc.value)


def test_qwen_prompt_only_offers_injected_route_and_station_ids() -> None:
    prompt = _system_prompt(
        1.0,
        200.0,
        ("go_forward", "stop", "follow_route", "stop_at_station"),
        ("campus_loop",),
        ("gate", "library"),
    )
    assert "follow_route" in prompt
    assert "stop_at_station" in prompt
    assert "campus_loop" in prompt
    assert "gate, library" in prompt
    assert "不输出坐标" in prompt
