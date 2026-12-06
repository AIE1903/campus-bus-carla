"""离线计划用例跑器：解析、规范化比较与反事实配对。"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission.eval import PlanCase, evaluate_cases  # noqa: E402
from campus_vla.mission.schema import (  # noqa: E402
    MISSION_PARSER_VERSION,
    REDUNDANT_TERMINAL_STOP_REMOVED,
    PlannerOutput,
)
from scripts import eval_mission_plans as eval_cli  # noqa: E402


class FakePlanner:
    planner_type = "qwen"

    def __init__(self, text: str) -> None:
        self.text = text

    def plan(self, request):
        return PlannerOutput(
            text=self.text,
            planner_type="qwen",
            model_id="fake",
            prompt_version="test",
            started_at_wall=1.0,
            ended_at_wall=1.1,
        )


def _expect(distance: float | None) -> dict:
    if distance is None:
        return {"version": 1, "skills": [{"name": "stop"}]}
    return {
        "version": 1,
        "skills": [{"name": "go_forward", "distance_m": distance}],
    }


def test_static_plan_matching_normalizes_numbers() -> None:
    result = evaluate_cases([
        PlanCase(
            case_id="V01",
            instruction="前进100米",
            expect=_expect(100),
            plan_text='{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100.0}]}',
        ),
    ])
    assert result["summary"]["parse_ok"] == 1
    assert result["summary"]["plan_ok"] == 1
    assert result["cases"][0]["plan_ok"] is True


def test_parser_v2_preserves_normalization_provenance() -> None:
    result = evaluate_cases([
        PlanCase(
            case_id="redundant-stop",
            instruction="前进100米后停车",
            expect=_expect(100),
            plan_text=(
                '{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100.0}, '
                '{"name": "stop"}]}'
            ),
        ),
    ])
    assert result["summary"]["plan_ok"] == 1
    assert result["cases"][0]["parser_version"] == MISSION_PARSER_VERSION
    assert result["cases"][0]["normalization"] == REDUNDANT_TERMINAL_STOP_REMOVED
    assert result["cases"][0]["plan"] == _expect(100)


def test_parse_error_and_mismatch_are_counted() -> None:
    result = evaluate_cases([
        PlanCase(
            case_id="bad",
            instruction="x",
            expect=_expect(None),
            plan_text="not json",
        ),
        PlanCase(
            case_id="L01",
            instruction="30米",
            expect=_expect(30),
            plan_text='{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}',
        ),
    ])
    assert result["summary"]["parse_ok"] == 1
    assert result["summary"]["plan_ok"] == 0
    assert "parse_error" in result["cases"][0]["error"]


def test_counterfactual_pair_requires_both_cases() -> None:
    result = evaluate_cases([
        PlanCase(
            case_id="V01",
            pair_id="V01-V02",
            instruction="可通行则前进，否则停车",
            expect=_expect(100),
            plan_text='{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}',
        ),
        PlanCase(
            case_id="V02",
            pair_id="V01-V02",
            instruction="可通行则前进，否则停车",
            expect=_expect(None),
            plan_text='{"version": 1, "skills": [{"name": "stop"}]}',
        ),
    ])
    assert result["summary"]["pairs"] == 1
    assert result["summary"]["pairs_ok"] == 1
    assert result["summary"]["visual_pairs_ok"] == 0
    assert result["pairs"][0]["case_ids"] == ["V01", "V02"]
    assert result["pairs"][0]["kind"] == "structural"

    broken = evaluate_cases([
        PlanCase(
            case_id="V01",
            pair_id="p",
            instruction="x",
            expect=_expect(100),
            plan_text='{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}',
        ),
        PlanCase(
            case_id="V02",
            pair_id="p",
            instruction="x",
            expect=_expect(None),
            plan_text='{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}',
        ),
    ])
    assert broken["summary"]["pairs_ok"] == 0


def _visual_pair(frame_a, frame_b, *, case_ids=("V01", "V02"), pair_id="p"):
    return [
        PlanCase(
            case_id=case_ids[0],
            pair_id=pair_id,
            instruction="可通行则前进，否则停车",
            expect=_expect(100),
            plan_text='{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}',
            frame=frame_a,
        ),
        PlanCase(
            case_id=case_ids[1],
            pair_id=pair_id,
            instruction="可通行则前进，否则停车",
            expect=_expect(None),
            plan_text='{"version": 1, "skills": [{"name": "stop"}]}',
            frame=frame_b,
        ),
    ]


def test_incomplete_pairs_do_not_pass() -> None:
    single = evaluate_cases([
        PlanCase(
            case_id="V01",
            pair_id="p",
            instruction="x",
            expect=_expect(100),
            plan_text='{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}',
        ),
    ])
    assert single["pairs"][0]["ok"] is False
    assert single["summary"]["pairs_ok"] == 0

    three = evaluate_cases([
        *_visual_pair(np.zeros((4, 4, 3), dtype=np.uint8),
                      np.ones((4, 4, 3), dtype=np.uint8)),
        PlanCase(
            case_id="V03",
            pair_id="p",
            instruction="可通行则前进，否则停车",
            expect=_expect(None),
            plan_text='{"version": 1, "skills": [{"name": "stop"}]}',
            frame=np.full((4, 4, 3), 2, dtype=np.uint8),
        ),
    ])
    assert three["pairs"][0]["ok"] is False

    duplicate = evaluate_cases(_visual_pair(
        np.zeros((4, 4, 3), dtype=np.uint8),
        np.ones((4, 4, 3), dtype=np.uint8),
        case_ids=("V01", "V01"),
    ))
    assert duplicate["pairs"][0]["ok"] is False


def test_visual_pair_requires_distinct_real_images() -> None:
    same_image = np.zeros((4, 4, 3), dtype=np.uint8)
    same = evaluate_cases(_visual_pair(same_image, same_image.copy()))
    assert same["pairs"][0]["ok"] is True
    assert same["pairs"][0]["kind"] == "visual"
    assert same["pairs"][0]["visual_ok"] is False
    assert same["summary"]["visual_pairs_ok"] == 0

    different = evaluate_cases(_visual_pair(
        np.zeros((4, 4, 3), dtype=np.uint8),
        np.ones((4, 4, 3), dtype=np.uint8),
    ))
    assert different["pairs"][0]["ok"] is True
    assert different["pairs"][0]["visual_input_ok"] is True
    assert different["pairs"][0]["visual_ok"] is False
    assert different["summary"]["visual_input_pairs_ok"] == 1
    assert different["summary"]["visual_pairs_ok"] == 0
    assert different["evidence_mode"] == "static_saved"
    assert all(case["planner_type"] == "static" for case in different["cases"])

    missing = evaluate_cases([
        PlanCase(
            case_id="V01",
            pair_id="p",
            instruction="x",
            expect=_expect(100),
            plan_text='{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}',
        ),
        PlanCase(
            case_id="V02",
            pair_id="p",
            instruction="x",
            expect=_expect(None),
            plan_text='{"version": 1, "skills": [{"name": "stop"}]}',
            frame=np.zeros((4, 4, 3), dtype=np.uint8),
        ),
    ])
    assert missing["pairs"][0]["kind"] == "visual_incomplete"
    assert missing["pairs"][0]["visual_ok"] is False


def test_qwen_visual_pair_includes_model_provenance() -> None:
    class FakeVisualPlanner:
        planner_type = "qwen"

        def plan(self, request):
            text = (
                '{"version": 1, "skills": [{"name": "stop"}]}'
                if request.mission_id == "V02"
                else '{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}'
            )
            return PlannerOutput(
                text=text,
                planner_type="qwen",
                model_id="fake/qwen",
                model_commit_hash="deadbeef",
                prompt_version="test",
            )

    result = evaluate_cases(
        _visual_pair(
            np.zeros((4, 4, 3), dtype=np.uint8),
            np.ones((4, 4, 3), dtype=np.uint8),
        ),
        FakeVisualPlanner(),
    )
    assert result["evidence_mode"] == "qwen_live"
    assert result["pairs"][0]["visual_input_ok"] is True
    assert result["pairs"][0]["model_provenance_ok"] is True
    assert result["pairs"][0]["visual_ok"] is True
    assert result["summary"]["visual_pairs_ok"] == 1
    assert all(case["model_commit_hash"] == "deadbeef" for case in result["cases"])


def test_cli_strict_and_visual_gates(tmp_path: Path) -> None:
    import cv2

    image_a = tmp_path / "a.png"
    image_b = tmp_path / "b.png"
    cv2.imwrite(str(image_a), np.zeros((4, 4, 3), dtype=np.uint8))
    cv2.imwrite(str(image_b), np.ones((4, 4, 3), dtype=np.uint8))
    cases_path = tmp_path / "cases.jsonl"

    def write_cases(second_image: Path, second_instruction: str = "可通行则前进，否则停车") -> None:
        cases = _visual_pair(
            np.zeros((4, 4, 3), dtype=np.uint8),
            np.ones((4, 4, 3), dtype=np.uint8),
        )
        cases[0].image_path = str(image_a)
        cases[1].image_path = str(second_image)
        cases[1].instruction = second_instruction
        for case in cases:
            case.frame = None
        cases_path.write_text(
            "".join(
                json.dumps({
                    "case_id": case.case_id,
                    "pair_id": case.pair_id,
                    "image": case.image_path,
                    "instruction": case.instruction,
                    "expect": case.expect,
                    "plan_text": case.plan_text,
                }) + "\n"
                for case in cases
            ),
            encoding="utf-8",
        )

    write_cases(image_b)
    assert eval_cli.main(["--cases", str(cases_path), "--strict"]) == 0
    assert eval_cli.main(["--cases", str(cases_path), "--require-visual"]) == 2

    write_cases(image_a)
    assert eval_cli.main(["--cases", str(cases_path), "--strict"]) == 2

    write_cases(image_b, "不同的指令")
    assert eval_cli.main(["--cases", str(cases_path), "--strict"]) == 2


def test_planner_output_is_compared_after_parse() -> None:
    result = evaluate_cases(
        [PlanCase(case_id="V01", instruction="前进100米", expect=_expect(100))],
        FakePlanner('```json\n{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100}]}\n```'),
    )
    assert result["cases"][0]["parse_ok"] is True
    assert result["cases"][0]["plan_ok"] is True
    assert result["cases"][0]["latency_ms"] is not None


def _input_comparison_cases(duplicate=False):
    frames = [
        np.zeros((4, 4, 3), dtype=np.uint8),
        np.ones((4, 4, 3), dtype=np.uint8),
        np.full((4, 4, 3), 2, dtype=np.uint8),
    ]
    if duplicate:
        frames[1] = frames[0].copy()
    history = [
        {"frame": frame, "observation_id": f"obs-{index}", "timestamp": float(index)}
        for index, frame in enumerate(frames)
    ]
    return [
        PlanCase(
            case_id="single",
            comparison_id="motion-1",
            motion_label="approaching",
            input_mode="single",
            instruction="判断目标运动并规划",
            expect=_expect(100),
            history=history,
        ),
        PlanCase(
            case_id="history",
            comparison_id="motion-1",
            motion_label="approaching",
            input_mode="history",
            instruction="判断目标运动并规划",
            expect=_expect(100),
            history=history,
        ),
    ]


class FakeTemporalPlanner:
    planner_type = "qwen"

    def __init__(self, with_metadata=True):
        self.with_metadata = with_metadata

    def plan(self, request):
        multi = request.history is not None
        metadata = None
        if self.with_metadata:
            metadata = {
                "image_count": len(request.history.entries) if multi else 1,
                "history": request.history.metadata() if multi else None,
            }
        return PlannerOutput(
            text=json.dumps(_expect(100) if multi else _expect(None)),
            planner_type="qwen",
            model_id="fake/qwen",
            model_revision="v1",
            model_commit_hash="deadbeef",
            prompt_version="test",
            started_at_wall=1.0,
            ended_at_wall=1.2 if multi else 1.1,
            cuda_max_memory_mb=2048.0 if multi else 1024.0,
            input_metadata=metadata,
        )


def test_same_model_single_multi_comparison_reports_history_win_and_cost():
    result = evaluate_cases(_input_comparison_cases(), FakeTemporalPlanner())
    summary = result["summary"]
    assert summary["input_comparisons"] == 1
    assert summary["input_comparisons_structural_ok"] == 1
    assert summary["input_comparisons_ok"] == 1
    assert summary["dynamic_input_comparisons_ok"] == 1
    assert summary["history_plan_wins"] == 1
    comparison = result["input_comparisons"][0]
    assert comparison["single"]["latency_ms"] == pytest.approx(100.0)
    assert comparison["history"]["latency_ms"] == pytest.approx(200.0)
    assert comparison["history"]["history_length"] == 3
    assert comparison["history"]["cuda_max_memory_mb"] == 2048.0


def test_multi_image_comparison_requires_actual_model_input_and_distinct_frames():
    missing_metadata = evaluate_cases(
        _input_comparison_cases(), FakeTemporalPlanner(with_metadata=False)
    )
    assert missing_metadata["summary"]["input_comparisons_structural_ok"] == 1
    assert missing_metadata["summary"]["input_comparisons_ok"] == 0
    assert missing_metadata["summary"]["dynamic_input_comparisons_ok"] == 0

    duplicate = evaluate_cases(_input_comparison_cases(duplicate=True), FakeTemporalPlanner())
    assert duplicate["summary"]["input_comparisons_structural_ok"] == 0
    assert duplicate["summary"]["input_comparisons_ok"] == 0


def test_static_saved_text_can_validate_structure_but_not_dynamic_model_evidence():
    cases = _input_comparison_cases()
    for case in cases:
        case.plan_text = json.dumps(case.expect)
    result = evaluate_cases(cases)
    assert result["evidence_mode"] == "static_saved"
    assert result["summary"]["input_comparisons_structural_ok"] == 1
    assert result["summary"]["input_comparisons_ok"] == 0
    assert result["summary"]["dynamic_input_comparisons_ok"] == 0
