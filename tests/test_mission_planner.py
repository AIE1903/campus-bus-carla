"""规划器：JSON 文件入口与 Qwen 的 prompt/依赖边界。"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission.planner import JsonMissionPlanner, PlannerUnavailable  # noqa: E402
from campus_vla.mission.qwen_planner import (  # noqa: E402
    PROMPT_VERSION,
    QwenMissionPlanner,
    _system_prompt,
)
from campus_vla.mission.review import MissionReviewRequest, bev_review_context  # noqa: E402
from campus_vla.mission.schema import MissionRequest  # noqa: E402
from campus_vla.temporal.history import ObservationHistory  # noqa: E402
from campus_vla.vla.base import Observation  # noqa: E402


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


def test_qwen_review_consumes_bev_and_execution_result():
    class FakeQwen(QwenMissionPlanner):
        def _load(self):
            pass

        def _generate_messages(self, messages, max_new_tokens):
            self.messages = messages
            return '{"decision":"wait"}'

    sample = {
        "status": "complete",
        "sensor_frame": 156,
        "observation_age_s": 0.15,
        "objects": [{
            "class_name": "person", "bev_x_m": 4.0, "bev_y_m": -2.0,
            "source_camera_ids": ["left_front"], "max_confidence": 0.8,
            "truth_id": "unavailable_to_planner",
        }],
    }
    bev = bev_review_context(sample, 0.5)
    request = MissionReviewRequest(
        "完成接驳", "review-1", np.zeros((8, 8, 3), dtype=np.uint8),
        8.0, ("continue", "wait", "abort"), {
            "events": [{"event": "route_leg_finished", "leg_index": 0}],
            "state": {"state": "EXECUTING"},
            "front_safety": {"status": "clear", "reason": "front_rule_requests_no_brake"},
            "bev": bev,
        },
    )
    planner = FakeQwen()
    assert planner.review(request) == '{"decision":"wait"}'
    message = planner.messages[1]["content"]
    assert message[0]["type"] == "image"
    context = json.loads(message[1]["text"])
    assert context["events"] == [{"event": "route_leg_finished", "leg_index": 0}]
    assert context["front_safety"]["status"] == "clear"
    assert "选 continue 进入下一站" in planner.messages[0]["content"][0]["text"]
    assert context["bev"]["objects"][0]["source_camera_ids"] == ["left_front"]
    assert "truth_id" not in context["bev"]["objects"][0]
    assert bev_review_context(sample, 0.1) == {
        "status": "unavailable", "sensor_frame": 156, "observation_age_s": 0.15,
    }
    assert "objects" not in bev_review_context({**sample, "errors": {"rear": "dropped"}}, 0.5)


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
    assert "skills 必须恰好只有 1 项" in prompt
    assert "不要在 go_forward 后追加 stop" in prompt
    assert "skills 数组到这一项就结束" in prompt
    assert "向前行驶50米，然后减速停下" in prompt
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
    assert output.decode_config == {"do_sample": False, "max_new_tokens": 512}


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
    assert "不要额外添加 follow_route" in prompt


def _history_request():
    history = ObservationHistory(max_observations=2)
    history.append(Observation(
        timestamp=1.0,
        frame=np.zeros((4, 4, 3), dtype=np.uint8),
        speed_mps=0.0,
        instruction="test",
    ), observation_id="old")
    batch = history.append(Observation(
        timestamp=2.0,
        frame=np.ones((4, 4, 3), dtype=np.uint8),
        speed_mps=0.0,
        instruction="test",
    ), observation_id="current")
    return _request(
        observation_id="current",
        observation_timestamp=2.0,
        frame=np.ones((4, 4, 3), dtype=np.uint8),
        history=batch,
    )


def test_qwen_builds_ordered_timestamped_multi_image_messages():
    request = _history_request()
    planner = QwenMissionPlanner()
    messages = planner.build_messages(request)
    content = messages[1]["content"]
    assert sum(item["type"] == "image" for item in content) == 2
    assert "oldest→newest" in content[0]["text"]
    assert "old | t=-1.000s" in content[1]["text"]
    assert "current | t=+0.000s" in content[3]["text"]

    mismatched = _request(
        observation_id="other",
        observation_timestamp=2.0,
        frame=request.frame,
        history=request.history,
    )
    with pytest.raises(ValueError, match="observation_id"):
        planner.build_messages(mismatched)

    mismatched_image = _request(
        observation_id="current",
        observation_timestamp=2.0,
        frame=np.full((4, 4, 3), 2, dtype=np.uint8),
        history=request.history,
    )
    with pytest.raises(ValueError, match="图像"):
        planner.build_messages(mismatched_image)


def test_qwen_output_records_actual_multi_image_input_metadata():
    class FakeQwen(QwenMissionPlanner):
        def _load(self):
            pass

        def _generate(self, request):
            return '{"version": 1, "skills": [{"name": "stop"}]}'

    output = FakeQwen().plan(_history_request())
    assert output.input_metadata["image_count"] == 2
    assert output.input_metadata["history"]["history_observation_ids"] == ["old", "current"]
    assert output.input_metadata["history"]["history_order"] == "oldest_to_newest"
