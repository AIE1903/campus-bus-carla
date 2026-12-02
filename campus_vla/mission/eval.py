"""离线计划用例跑器：E0／E2 的纯逻辑部分。

真实 V01/V02 图像需要云端 CARLA 采集；本模块只负责把「同一用例的期望计划」
和「规划器实际输出」走同一套解析/规范化比较，并汇总反事实配对结果。
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

from .schema import (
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


def _image_sha256(case: PlanCase) -> Optional[str]:
    """按解码后的形状、类型和像素计算图像证据指纹。"""
    frame = _load_frame(case)
    if frame is None:
        return None
    array = np.ascontiguousarray(frame)
    digest = hashlib.sha256()
    digest.update(repr((array.shape, array.dtype.str)).encode("utf-8"))
    digest.update(array.tobytes())
    return digest.hexdigest()


def evaluate_cases(
    cases: List[PlanCase],
    planner: Any = None,
    *,
    parser: Optional[MissionPlanParser] = None,
) -> Dict[str, Any]:
    """逐例规划、严格解析、与期望计划规范化比较；返回 JSON 友好结果。"""
    parser = parser or MissionPlanParser()
    planner_type = str(getattr(planner, "planner_type", "static")) if planner is not None else "static"
    evidence_mode = (
        "qwen_live" if planner is not None and planner_type == "qwen"
        else "static_saved"
    )
    results: List[PlanCaseResult] = []

    for case in cases:
        result = PlanCaseResult(
            case_id=case.case_id,
            pair_id=case.pair_id,
            instruction=case.instruction,
            image_path=case.image_path,
            raw_text=None,
            parse_ok=False,
            plan_ok=False,
            evidence_mode=evidence_mode,
            planner_type=planner_type,
        )
        try:
            expected: ParsedMissionPlan = parser.parse(json.dumps(case.expect))
            result.expected = expected.canonical()
        except (PlanParseError, TypeError, ValueError) as exc:
            result.error = f"bad_expect: {exc}"
            results.append(result)
            continue

        try:
            result.image_sha256 = _image_sha256(case)
        except Exception as exc:  # noqa: BLE001 - 缺图必须留在单例结果里
            result.error = f"image_error: {type(exc).__name__}: {exc}"
            results.append(result)
            continue

        try:
            if planner is not None:
                frame = _load_frame(case)
                request = MissionRequest(
                    mission_id=case.case_id,
                    instruction=case.instruction,
                    observation_id=f"obs-{case.case_id}",
                    observation_timestamp=0.0,
                    frame=frame,
                    route_progress_m=0.0,
                    speed_mps=0.0,
                )
                output = planner.plan(request)
                result.raw_text = output.text
                result.latency_ms = output.latency_ms
            else:
                if case.plan_text is None:
                    raise ValueError("没有 planner，也没有 plan_text")
                output = PlannerOutput(text=case.plan_text, planner_type="static")
                result.raw_text = case.plan_text
        except Exception as exc:  # noqa: BLE001 - 单例失败要留在结果里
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
        ok = (
            len(members) == 2
            and distinct_ids
            and same_instruction
            and all_plans_ok
        )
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
        if has_images:
            kind = "visual"
        elif any_image:
            kind = "visual_incomplete"
        else:
            kind = "structural"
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

    return {
        "evidence_mode": evidence_mode,
        "planner_type": planner_type,
        "cases": [result.as_dict() for result in results],
        "pairs": pairs,
        "summary": {
            "cases": len(results),
            "parse_ok": sum(1 for result in results if result.parse_ok),
            "plan_ok": sum(1 for result in results if result.plan_ok),
            "pairs": len(pairs),
            "pairs_ok": sum(1 for pair in pairs if pair["ok"]),
            "visual_pairs": sum(1 for pair in pairs if pair["kind"] == "visual"),
            "visual_input_pairs_ok": sum(
                1 for pair in pairs if pair["visual_input_ok"]
            ),
            "visual_pairs_ok": sum(1 for pair in pairs if pair["visual_ok"]),
        },
    }
