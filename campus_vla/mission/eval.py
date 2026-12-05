"""离线计划用例：反事实配对与同模型单图／多图输入对照。"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

from ..temporal.history import ObservationHistory
from ..vla.base import Observation
from .schema import (
    MISSION_PARSER_VERSION,
    MissionPlanParser,
    MissionRequest,
    ParsedMissionPlan,
    PlannerOutput,
    PlanParseError,
)


@dataclass
class PlanCase:
    case_id: str
    instruction: str
    expect: Dict[str, Any]
    pair_id: Optional[str] = None
    image_path: Optional[str] = None
    plan_text: Optional[str] = None
    frame: Any = None
    history: List[Dict[str, Any]] = field(default_factory=list)
    input_mode: str = "single"
    comparison_id: Optional[str] = None
    motion_label: Optional[str] = None


@dataclass
class PlanCaseResult:
    case_id: str
    pair_id: Optional[str]
    instruction: str
    image_path: Optional[str]
    raw_text: Optional[str]
    parse_ok: bool
    plan_ok: bool
    plan: Optional[Dict[str, Any]] = None
    expected: Optional[Dict[str, Any]] = None
    error: Optional[str] = None
    latency_ms: Optional[float] = None
    image_sha256: Optional[str] = None
    evidence_mode: str = "static_saved"
    planner_type: str = "static"
    model_id: Optional[str] = None
    model_revision: Optional[str] = None
    model_commit_hash: Optional[str] = None
    prompt_version: Optional[str] = None
    parser_version: Optional[str] = None
    normalization: Optional[str] = None
    extra: Dict[str, Any] = field(default_factory=dict)

    def as_dict(self) -> Dict[str, Any]:
        return {
            "case_id": self.case_id,
            "pair_id": self.pair_id,
            "evidence_mode": self.evidence_mode,
            "planner_type": self.planner_type,
            "model_id": self.model_id,
            "model_revision": self.model_revision,
            "model_commit_hash": self.model_commit_hash,
            "prompt_version": self.prompt_version,
            "parser_version": self.parser_version,
            "normalization": self.normalization,
            "instruction": self.instruction,
            "image_path": self.image_path,
            "image_sha256": self.image_sha256,
            "raw_text": self.raw_text,
            "parse_ok": self.parse_ok,
            "plan_ok": self.plan_ok,
            "plan": self.plan,
            "expected": self.expected,
            "error": self.error,
            "latency_ms": self.latency_ms,
            **self.extra,
        }


def _load_frame(case: PlanCase) -> Any:
    if case.frame is not None:
        return case.frame
    if not case.image_path:
        return None
    from ..recorder import imread_unicode

    image = imread_unicode(Path(case.image_path))
    if image is None:
        raise FileNotFoundError(f"图像读取失败: {case.image_path}")
    return image[:, :, ::-1].copy()


def _frame_sha256(frame: Any) -> Optional[str]:
    if frame is None:
        return None
    array = np.ascontiguousarray(frame)
    digest = hashlib.sha256()
    digest.update(repr((array.shape, array.dtype.str)).encode("utf-8"))
    digest.update(array.tobytes())
    return digest.hexdigest()


def _image_sha256(case: PlanCase) -> Optional[str]:
    return _frame_sha256(_load_frame(case))


def _history_item_case(case: PlanCase, item: Dict[str, Any]) -> PlanCase:
    return PlanCase(
        case_id=case.case_id,
        instruction=case.instruction,
        expect=case.expect,
        image_path=item.get("image_path") or item.get("image"),
        frame=item.get("frame"),
    )


def _current_case(case: PlanCase) -> PlanCase:
    if case.history:
        return _history_item_case(case, case.history[-1])
    return case


def _load_history(case: PlanCase):
    if not case.history:
        return None, []
    if not 1 <= len(case.history) <= 4:
        raise ValueError("history 必须包含 1–4 帧")
    history = ObservationHistory(max_observations=len(case.history))
    hashes = []
    batch = None
    for index, item in enumerate(case.history):
        if "timestamp" not in item:
            raise ValueError("history 每帧必须显式提供 timestamp")
        frame = _load_frame(_history_item_case(case, item))
        if frame is None:
            raise ValueError("history 每帧必须有图像")
        observation_id = str(item.get("observation_id") or f"obs-{case.case_id}-{index}")
        observation = Observation(
            timestamp=float(item["timestamp"]),
            frame=frame,
            speed_mps=0.0,
            instruction=case.instruction,
        )
        batch = history.append(observation, observation_id=observation_id)
        hashes.append(_frame_sha256(frame))
    return batch, hashes


def _model_identity(result: PlanCaseResult):
    return (
        result.model_id,
        result.model_revision,
        result.model_commit_hash,
        result.prompt_version,
    )


def evaluate_cases(
    cases: List[PlanCase],
    planner: Any = None,
    *,
    parser: Optional[MissionPlanParser] = None,
) -> Dict[str, Any]:
    parser = parser or MissionPlanParser()
    planner_type = str(getattr(planner, "planner_type", "static")) if planner is not None else "static"
    evidence_mode = (
        "qwen_live" if planner is not None and planner_type == "qwen"
        else "static_saved"
    )
    results: List[PlanCaseResult] = []

    for case in cases:
        current = _current_case(case)
        result = PlanCaseResult(
            case_id=case.case_id,
            pair_id=case.pair_id,
            instruction=case.instruction,
            image_path=current.image_path,
            raw_text=None,
            parse_ok=False,
            plan_ok=False,
            evidence_mode=evidence_mode,
            planner_type=planner_type,
            extra={
                "input_mode": case.input_mode,
                "comparison_id": case.comparison_id,
                "motion_label": case.motion_label,
                "model_input_ok": None,
            },
        )
        try:
            expected: ParsedMissionPlan = parser.parse(json.dumps(case.expect))
            result.expected = expected.canonical()
        except (PlanParseError, TypeError, ValueError) as exc:
            result.error = f"bad_expect: {exc}"
            results.append(result)
            continue

        try:
            if case.input_mode not in ("single", "history"):
                raise ValueError("input_mode 必须为 single 或 history")
            history, history_hashes = _load_history(case)
            if case.input_mode == "history" and (
                history is None or not 2 <= len(history.entries) <= 4
            ):
                raise ValueError("history 输入模式需要 2–4 帧")
            result.image_sha256 = _image_sha256(current)
            result.extra.update({
                "history_available": len(case.history),
                "history_length": len(history.entries) if history is not None and case.input_mode == "history" else 1,
                "history_sha256": history_hashes,
                "history_distinct_images": len(set(history_hashes)) == len(history_hashes),
                "history_metadata": (
                    history.metadata() if history is not None and case.input_mode == "history" else None
                ),
            })
        except Exception as exc:  # noqa: BLE001
            result.error = f"image_error: {type(exc).__name__}: {exc}"
            results.append(result)
            continue

        try:
            if planner is not None:
                request = MissionRequest(
                    mission_id=case.case_id,
                    instruction=case.instruction,
                    observation_id=(
                        history.entries[-1].observation_id
                        if history is not None else f"obs-{case.case_id}"
                    ),
                    observation_timestamp=(
                        float(history.entries[-1].observation.timestamp)
                        if history is not None else 0.0
                    ),
                    frame=_load_frame(current),
                    route_progress_m=0.0,
                    speed_mps=0.0,
                    history=history if case.input_mode == "history" else None,
                )
                output = planner.plan(request)
                result.raw_text = output.text
                result.latency_ms = output.latency_ms
                metadata = output.input_metadata or {}
                result.extra["model_input_metadata"] = metadata
                result.extra["cuda_max_memory_mb"] = output.cuda_max_memory_mb
                result.extra["decode_config"] = output.decode_config
                expected_count = len(history.entries) if case.input_mode == "history" else 1
                result.extra["model_input_ok"] = bool(
                    metadata.get("image_count") == expected_count
                    and (
                        case.input_mode != "history"
                        or metadata.get("history") == history.metadata()
                    )
                )
            else:
                if case.plan_text is None:
                    raise ValueError("没有 planner，也没有 plan_text")
                output = PlannerOutput(text=case.plan_text, planner_type="static")
                result.raw_text = case.plan_text
        except Exception as exc:  # noqa: BLE001
            result.error = f"planner_error: {type(exc).__name__}: {exc}"
            results.append(result)
            continue

        result.planner_type = output.planner_type
        result.model_id = output.model_id
        result.model_revision = output.model_revision
        result.model_commit_hash = output.model_commit_hash
        result.prompt_version = output.prompt_version

        try:
            actual = parser.parse(output.text)
        except PlanParseError as exc:
            result.error = f"parse_error: {exc.code}: {exc}"
            results.append(result)
            continue

        result.parse_ok = True
        result.parser_version = MISSION_PARSER_VERSION
        result.normalization = actual.normalization
        result.plan = actual.canonical()
        result.plan_ok = actual.canonical() == expected.canonical()
        results.append(result)

    pairs: List[Dict[str, Any]] = []
    grouped: Dict[str, List[PlanCaseResult]] = {}
    for result in results:
        if result.pair_id:
            grouped.setdefault(result.pair_id, []).append(result)
    for pair_id, members in sorted(grouped.items()):
        case_ids = [member.case_id for member in members]
        distinct_ids = len(set(case_ids)) == 2
        same_instruction = len({member.instruction for member in members}) == 1
        all_plans_ok = all(member.plan_ok for member in members)
        ok = len(members) == 2 and distinct_ids and same_instruction and all_plans_ok
        hashes = [member.image_sha256 for member in members]
        has_images = all(value is not None for value in hashes)
        any_image = any(value is not None for value in hashes)
        distinct_images = has_images and len(set(hashes)) == 2
        visual_input_ok = ok and has_images and distinct_images
        model_provenance_ok = evidence_mode == "qwen_live" and all(
            member.planner_type == "qwen"
            and bool(member.model_id)
            and member.raw_text is not None
            for member in members
        )
        visual_ok = visual_input_ok and model_provenance_ok
        kind = "visual" if has_images else ("visual_incomplete" if any_image else "structural")
        pairs.append({
            "pair_id": pair_id,
            "case_ids": case_ids,
            "kind": kind,
            "ok": ok,
            "visual_input_ok": visual_input_ok,
            "model_provenance_ok": model_provenance_ok,
            "visual_ok": visual_ok,
            "distinct_ids": distinct_ids,
            "same_instruction": same_instruction,
            "has_images": has_images,
            "distinct_images": distinct_images,
            "results": [
                {
                    "case_id": member.case_id,
                    "plan_ok": member.plan_ok,
                    "image_sha256": member.image_sha256,
                }
                for member in members
            ],
        })

    comparison_groups: Dict[str, List[PlanCaseResult]] = {}
    for result in results:
        comparison_id = result.extra.get("comparison_id")
        if comparison_id:
            comparison_groups.setdefault(str(comparison_id), []).append(result)
    comparisons = []
    for comparison_id, members in sorted(comparison_groups.items()):
        single = next((item for item in members if item.extra.get("input_mode") == "single"), None)
        multi = next((item for item in members if item.extra.get("input_mode") == "history"), None)
        structural_ok = bool(
            len(members) == 2
            and single is not None
            and multi is not None
            and len({item.case_id for item in members}) == 2
            and single.instruction == multi.instruction
            and single.expected == multi.expected
            and single.image_sha256 is not None
            and single.image_sha256 == multi.image_sha256
            and multi.extra.get("history_distinct_images") is True
        )
        model_input_ok = bool(
            structural_ok
            and evidence_mode == "qwen_live"
            and all(item.parse_ok for item in members)
            and all(item.extra.get("model_input_ok") is True for item in members)
            and len({_model_identity(item) for item in members}) == 1
        )
        dynamic_label_ok = bool(
            single is not None
            and multi is not None
            and single.extra.get("motion_label")
            and single.extra.get("motion_label") == multi.extra.get("motion_label")
        )
        comparison = {
            "comparison_id": comparison_id,
            "case_ids": [item.case_id for item in members],
            "structural_ok": structural_ok,
            "model_input_ok": model_input_ok,
            "ok": model_input_ok,
            "dynamic_label_ok": dynamic_label_ok,
            "dynamic_ok": model_input_ok and dynamic_label_ok,
            "motion_label": single.extra.get("motion_label") if single is not None else None,
            "single": None,
            "history": None,
            "history_plan_win": False,
            "single_plan_win": False,
            "both_plan_ok": False,
        }
        if single is not None and multi is not None:
            comparison["single"] = single.as_dict()
            comparison["history"] = multi.as_dict()
            comparison["both_plan_ok"] = model_input_ok and single.plan_ok and multi.plan_ok
            comparison["history_plan_win"] = (
                model_input_ok and multi.plan_ok and not single.plan_ok
            )
            comparison["single_plan_win"] = (
                model_input_ok and single.plan_ok and not multi.plan_ok
            )
        comparisons.append(comparison)

    return {
        "evidence_mode": evidence_mode,
        "planner_type": planner_type,
        "cases": [result.as_dict() for result in results],
        "pairs": pairs,
        "input_comparisons": comparisons,
        "summary": {
            "cases": len(results),
            "parse_ok": sum(1 for result in results if result.parse_ok),
            "plan_ok": sum(1 for result in results if result.plan_ok),
            "pairs": len(pairs),
            "pairs_ok": sum(1 for pair in pairs if pair["ok"]),
            "visual_pairs": sum(1 for pair in pairs if pair["kind"] == "visual"),
            "visual_input_pairs_ok": sum(1 for pair in pairs if pair["visual_input_ok"]),
            "visual_pairs_ok": sum(1 for pair in pairs if pair["visual_ok"]),
            "history_cases": sum(item.extra.get("input_mode") == "history" for item in results),
            "model_history_inputs_ok": sum(
                item.extra.get("input_mode") == "history"
                and item.extra.get("model_input_ok") is True
                for item in results
            ),
            "input_comparisons": len(comparisons),
            "input_comparisons_structural_ok": sum(item["structural_ok"] for item in comparisons),
            "input_comparisons_ok": sum(item["ok"] for item in comparisons),
            "dynamic_input_comparisons": sum(item["dynamic_label_ok"] for item in comparisons),
            "dynamic_input_comparisons_ok": sum(item["dynamic_ok"] for item in comparisons),
            "history_plan_wins": sum(item["history_plan_win"] for item in comparisons),
            "single_plan_wins": sum(item["single_plan_win"] for item in comparisons),
            "both_plan_ok": sum(item["both_plan_ok"] for item in comparisons),
        },
    }
