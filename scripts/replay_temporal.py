"""从历史检测／测量快照重跑多帧 Track 与规则，不需要图片或 CARLA。

用法：
    python scripts/replay_temporal.py runs/20261129_120000
    python scripts/replay_temporal.py runs/xxx --filter-window 3 --output runs/xxx/temporal_test
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.agent.inference import action_to_dict  # noqa: E402
from campus_vla.perception.measurement import DetectionMeasurement  # noqa: E402
from campus_vla.recorder import json_safe  # noqa: E402
from campus_vla.run_info import git_state  # noqa: E402
from campus_vla.temporal.rule import TemporalRule  # noqa: E402

_RESULT_EVENTS = {"completed", "error", "discarded_stale", "discarded_late"}


def _load_samples(run_dir: Path) -> Tuple[List[Tuple[dict, dict]], int]:
    path = run_dir / "inferences.jsonl"
    if not path.exists():
        raise FileNotFoundError(f"找不到推理记录: {path}")
    submissions: Dict[str, dict] = {}
    order: List[str] = []
    results: Dict[str, dict] = {}
    with path.open(encoding="utf-8") as fp:
        for line in fp:
            if not line.strip():
                continue
            record = json.loads(line)
            inference_id = str(record.get("inference_id"))
            if record.get("event") == "submitted":
                submissions[inference_id] = record
                order.append(inference_id)
            elif record.get("event") in _RESULT_EVENTS:
                results[inference_id] = record

    samples: List[Tuple[dict, dict]] = []
    skipped = 0
    for inference_id in order:
        submitted = submissions[inference_id]
        result = results.get(inference_id)
        meta = ((result or {}).get("validated_action") or {}).get("meta")
        if not isinstance(meta, dict) or "measurements" not in meta:
            skipped += 1
            continue
        samples.append((submitted, result))
    if not samples:
        raise ValueError(
            "没有含 measurements 的推理结果；旧日志不能结构化重放，请用当前 Recorder 重新采集"
        )
    return samples, skipped


def _same_action(left: dict, right: dict) -> bool:
    return all(
        left.get(key) == right.get(key)
        for key in ("throttle", "brake", "steer", "intent")
    )


_CONFIG_KEYS = (
    "corridor_half_width_m",
    "filter_window",
    "max_gate_m",
    "far_missing_s",
    "near_missing_s",
    "near_field_distance_m",
    "max_step_m",
    "association_speed_cap_mps",
    "min_consecutive_hits",
    "require_confirmed_for_stop",
    "near_recheck_s",
    "near_recheck_speed_mps",
)


def _config_matches(source: Optional[dict], current: dict) -> Optional[bool]:
    """判断重放参数是否与源 run 一致；源 run 未记录参数时返回 None，不做假阳性。"""
    if not isinstance(source, dict):
        return None
    return all(source.get(key) == current.get(key) for key in _CONFIG_KEYS)


def _default_output(run_dir: Path) -> Path:
    base = run_dir / "temporal_replays" / time.strftime("%Y%m%d_%H%M%S")
    output = base
    suffix = 1
    while output.exists():
        output = Path(f"{base}_{suffix}")
        suffix += 1
    return output


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="多帧 Track／规则结构化决策重放")
    parser.add_argument("run_dir", help="含 measurements 快照的 run 目录")
    parser.add_argument("--filter-window", type=int, default=3, help="原始测量中位数窗口")
    parser.add_argument("--max-gate-m", type=float, default=3.0, help="地面位置关联门限")
    parser.add_argument("--far-missing-s", type=float, default=0.75,
                        help="远场丢失 Track 参与控制的最长仿真时间")
    parser.add_argument("--near-missing-s", type=float, default=10.0,
                        help="近场丢失 Track 保守保持的最长仿真时间")
    parser.add_argument("--max-step-m", type=float, default=4.0,
                        help="单帧允许的距离跳变，超过则退回短窗滤波值")
    parser.add_argument("--association-speed-cap-mps", type=float, default=15.0,
                        help="关联位移硬上限的基准速度；上限 = 门限 + 该速度 × Δt")
    parser.add_argument("--min-consecutive-hits", type=int, default=2,
                        help="Track 判定 confirmed 需要的连续命中帧数（用于记录与统计）")
    parser.add_argument("--require-confirmed-for-stop", dest="require_confirmed_for_stop",
                        action="store_true", default=True,
                        help="未确认 Track 不允许授权满刹（默认开启）")
    parser.add_argument("--allow-unconfirmed-stop", dest="require_confirmed_for_stop",
                        action="store_false",
                        help="关闭确认门控：单帧闪现也可直接满刹（旧行为）")
    parser.add_argument("--near-recheck-s", type=float, default=4.0,
                        help="近场丢失保持多久后允许低速复查")
    parser.add_argument("--near-recheck-speed-mps", type=float, default=1.0,
                        help="低速复查阶段的目标速度上限")
    parser.add_argument("--output", default=None, help="默认写入源 run 的 temporal_replays/")
    args = parser.parse_args(argv)

    run_dir = Path(args.run_dir)
    samples, skipped = _load_samples(run_dir)
    rule = TemporalRule(
        filter_window=args.filter_window,
        max_gate_m=args.max_gate_m,
        far_missing_s=args.far_missing_s,
        near_missing_s=args.near_missing_s,
        max_step_m=args.max_step_m,
        association_speed_cap_mps=args.association_speed_cap_mps,
        min_consecutive_hits=args.min_consecutive_hits,
        require_confirmed_for_stop=args.require_confirmed_for_stop,
        near_recheck_s=args.near_recheck_s,
        near_recheck_speed_mps=args.near_recheck_speed_mps,
    )
    rule.reset()
    output = Path(args.output) if args.output else _default_output(run_dir)
    output.mkdir(parents=True, exist_ok=False)

    compared = matched = 0
    actions_path = output / "actions.jsonl"
    meta_path = run_dir / "meta.json"
    source_meta = (
        json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
    )
    summary = {
        "status": "completed",
        "source_run_id": run_dir.name,
        "source_code_commit": source_meta.get("code_commit"),
        "source_code_dirty": source_meta.get("code_dirty"),
        "replay_code": git_state(),
        "input_mode": "structured_measurements",
        "replayed_inputs": len(samples),
        "skipped_missing_measurements": skipped,
        "compared_original_actions": 0,
        "matched_original_actions": 0,
        "config": rule.describe(),
        "source_temporal_config": (
            (source_meta.get("adapter_config") or {}).get("temporal")
        ),
        "source_config_verified": (
            _config_matches((source_meta.get("adapter_config") or {}).get("temporal"), rule.describe())
        ),
        "physical_simulation": False,
        "note": "只重放检测／测量后的策略；不重新检测图片，也不重新模拟物理",
    }
    try:
        with actions_path.open("w", encoding="utf-8") as fp:
            for submitted, result in samples:
                observation = submitted["observation"]
                meta = result["validated_action"]["meta"]
                measurements = [
                    DetectionMeasurement.from_dict(item) for item in meta["measurements"]
                ]
                action = rule.decide(
                    float(observation["timestamp"]),
                    measurements,
                    float(observation["speed_mps"]),
                )
                action_dict = action_to_dict(action)
                original_action = result["validated_action"]
                same = _same_action(action_dict, original_action)
                compared += 1
                matched += int(same)
                row = {
                    "source_run_id": run_dir.name,
                    "source_inference_id": submitted["inference_id"],
                    "observation_id": submitted["observation_id"],
                    "observation_timestamp": observation["timestamp"],
                    "action": action_dict,
                    "original_action": original_action,
                    "matches_original": same,
                }
                fp.write(json.dumps(
                    json_safe(row), ensure_ascii=False, allow_nan=False
                ) + "\n")
    except BaseException as exc:
        # 中途异常也要留 summary：只剩半截 actions.jsonl 时，
        # 下游无法分辨「样本就这么少」还是「跑到一半崩了」。
        summary.update({
            "status": "failed",
            "error": f"{type(exc).__name__}: {exc}",
            "compared_original_actions": compared,
            "matched_original_actions": matched,
        })
        partial = output / "actions.partial.jsonl"
        if actions_path.exists():
            actions_path.replace(partial)
        (output / "summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        raise

    summary["compared_original_actions"] = compared
    summary["matched_original_actions"] = matched
    (output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"时序重放产物: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
