"""离线跑任务计划用例：E0 解析/校验与 E2 语言/视觉反事实。

用例是 JSONL，每行：
{"case_id":"V01","pair_id":"V01-V02","image":"runs/.../x.png",
 "instruction":"...","expect":{"version":1,"skills":[...]},
 "plan_text":"（static 模式用）"}

static 模式不调用模型，只比较已保存的 plan_text；qwen 模式才真正加载模型。
另支持 input_mode/comparison_id/motion_label/history 的同模型单图／多图对照；
--require-dynamic 要求真实模型输入证据与动态标签，不要求多图必须胜出。
真实图像需要在云端 CARLA 采集后填入。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List, Optional

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.mission.eval import PlanCase, evaluate_cases  # noqa: E402
from campus_vla.mission.planner import PlannerUnavailable  # noqa: E402
from campus_vla.mission.qwen_planner import QwenMissionPlanner  # noqa: E402


def _load_cases(path: Path) -> list[PlanCase]:
    cases: list[PlanCase] = []
    for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        try:
            payload = json.loads(line)
        except json.JSONDecodeError as exc:
            raise SystemExit(f"{path}:{line_number}: JSON 解析失败: {exc}") from exc
        cases.append(PlanCase(
            case_id=str(payload["case_id"]),
            instruction=str(payload.get("instruction") or ""),
            expect=payload["expect"],
            pair_id=payload.get("pair_id"),
            image_path=payload.get("image"),
            plan_text=payload.get("plan_text"),
            history=list(payload.get("history") or []),
            input_mode=str(payload.get("input_mode") or "single"),
            comparison_id=payload.get("comparison_id"),
            motion_label=payload.get("motion_label"),
        ))
    if not cases:
        raise SystemExit(f"{path} 没有用例")
    return cases


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="离线任务计划用例跑器")
    parser.add_argument("--cases", required=True, help="JSONL 用例文件")
    parser.add_argument("--planner", choices=["static", "qwen"], default="static")
    parser.add_argument("--out", default=None, help="结果 JSON 路径")
    parser.add_argument("--model", default="Qwen/Qwen2.5-VL-7B-Instruct")
    parser.add_argument("--model-revision", default=None)
    parser.add_argument("--strict", action="store_true",
                        help="存在计划不匹配、解析失败、结构或图像配对失败时返回退出码 2")
    parser.add_argument("--require-visual", action="store_true",
                        help="要求全部配对具备不同真实图像及实时 Qwen 证据；隐含 --strict")
    parser.add_argument("--require-dynamic", action="store_true",
                        help="要求单图/多图对照均有真实 Qwen 输入证据和动态标签；不要求多图必须胜出")
    args = parser.parse_args(argv)

    cases = _load_cases(Path(args.cases))
    planner = None
    if args.planner == "qwen":
        planner = QwenMissionPlanner(
            model_id=args.model,
            model_revision=args.model_revision,
        )
        try:
            planner.ensure_available()
        except PlannerUnavailable as exc:
            print(f"规划器不可用: {exc}", file=sys.stderr)
            return 2

    result = evaluate_cases(cases, planner)
    payload = json.dumps(result, ensure_ascii=False, indent=2)
    if args.out:
        Path(args.out).write_text(payload + "\n", encoding="utf-8")
    else:
        print(payload)

    summary = result["summary"]
    print(
        f"\nmode={result['evidence_mode']} "
        f"cases={summary['cases']} plan_ok={summary['plan_ok']} "
        f"pairs_ok={summary['pairs_ok']}/{summary['pairs']} "
        f"visual_input_pairs_ok={summary['visual_input_pairs_ok']} "
        f"visual_pairs_ok={summary['visual_pairs_ok']}/{summary['visual_pairs']} "
        f"input_comparisons={summary['input_comparisons_ok']}/{summary['input_comparisons']} "
        f"history_wins={summary['history_plan_wins']} single_wins={summary['single_plan_wins']}"
    )
    strict_failed = (
        summary["plan_ok"] != summary["cases"]
        or summary["pairs_ok"] != summary["pairs"]
        or any(
            pair["kind"] != "structural" and not pair["visual_input_ok"]
            for pair in result["pairs"]
        )
        or summary["input_comparisons_structural_ok"] != summary["input_comparisons"]
    )
    visual_failed = (
        summary["pairs"] == 0
        or summary["visual_pairs"] != summary["pairs"]
        or summary["visual_pairs_ok"] != summary["pairs"]
    )
    if (args.strict or args.require_visual) and strict_failed:
        return 2
    if args.require_visual and visual_failed:
        return 2
    dynamic_failed = (
        result["evidence_mode"] != "qwen_live"
        or summary["input_comparisons"] == 0
        or summary["dynamic_input_comparisons"] != summary["input_comparisons"]
        or summary["dynamic_input_comparisons_ok"] != summary["input_comparisons"]
    )
    if args.require_dynamic and dynamic_failed:
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
