"""读取历史推理输入并重新执行策略，不重新模拟车辆物理。

用法：
    python scripts/replay_decisions.py runs/20261129_120000
    python scripts/replay_decisions.py runs/xxx --adapter yolo_rule --output runs/xxx/replays/test
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.agent.inference import action_to_dict, infer_action  # noqa: E402
from campus_vla.recorder import imread_unicode, json_safe  # noqa: E402
from campus_vla.run_info import git_state  # noqa: E402
from campus_vla.vla.base import Observation  # noqa: E402
from campus_vla.vla.registry import build  # noqa: E402

_RESULT_EVENTS = {"completed", "error", "discarded_stale", "discarded_late"}


def _load_inference_log(path: Path) -> tuple[List[dict], Dict[str, dict]]:
    if not path.exists():
        raise FileNotFoundError(f"找不到推理记录: {path}；旧日志不能直接做决策重放")
    submissions: List[dict] = []
    results: Dict[str, dict] = {}
    with path.open(encoding="utf-8") as fp:
        for line in fp:
            if not line.strip():
                continue
            record = json.loads(line)
            if record.get("event") == "submitted":
                submissions.append(record)
            elif record.get("event") in _RESULT_EVENTS:
                results[str(record.get("inference_id"))] = record
    if not submissions:
        raise ValueError(f"{path} 中没有 submitted 推理输入")
    return submissions, results


def _observation(run_dir: Path, record: dict) -> Observation:
    data = record["observation"]
    image_file = data.get("image_file")
    if not image_file:
        raise ValueError(
            "该 run 未保存每次推理输入图像；请用 run_demo.py --record-inference-images 重新采集"
        )
    image_path = run_dir / image_file
    image = imread_unicode(image_path)
    if image is None:
        raise ValueError(f"无法读取推理输入图像: {image_path}")
    return Observation(
        timestamp=float(data["timestamp"]),
        frame=image[:, :, ::-1].copy(),
        speed_mps=float(data["speed_mps"]),
        instruction=str(data["instruction"]),
        extra=dict(data.get("extra") or {}),
    )


def _same_action(left: dict, right: dict) -> bool:
    return all(left.get(key) == right.get(key) for key in ("throttle", "brake", "steer", "intent"))


def _adapter_config(adapter) -> object:
    describe = getattr(adapter, "describe", None)
    if callable(describe):
        return json_safe(describe())
    return json_safe(getattr(adapter, "config", None))


def _config_matches(source: object, current: object) -> Optional[bool]:
    """旧日志未记录配置时返回 None，不把默认参数当成已验证同配置。"""
    if not isinstance(source, dict):
        return None
    return source == current


def _default_output(run_dir: Path, adapter_name: str) -> Path:
    base = run_dir / "replays" / f"{time.strftime('%Y%m%d_%H%M%S')}_{adapter_name}"
    output = base
    suffix = 1
    while output.exists():
        output = Path(f"{base}_{suffix}")
        suffix += 1
    return output


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="离线决策重放（不重新模拟物理）")
    parser.add_argument("run_dir", help="含 inferences.jsonl 和无损推理图像的 run 目录")
    parser.add_argument("--adapter", default=None, help="默认使用 meta.json 中的原适配器")
    parser.add_argument("--output", default=None, help="重放输出目录，默认在源 run 的 replays/ 下")
    args = parser.parse_args(argv)

    run_dir = Path(args.run_dir)
    meta_path = run_dir / "meta.json"
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
    adapter_name = args.adapter or meta.get("adapter")
    if not adapter_name:
        raise ValueError("未指定适配器，且 meta.json 中没有 adapter")
    submissions, original_results = _load_inference_log(run_dir / "inferences.jsonl")
    for record in submissions:
        image_file = record["observation"].get("image_file")
        if not image_file or not (run_dir / image_file).is_file():
            raise FileNotFoundError(
                "推理输入图像不完整，不能重放；采集时需启用 --record-inference-images"
            )

    adapter = build(adapter_name)
    replay_config = _adapter_config(adapter)
    source_config = meta.get("adapter_config")
    source_config_verified = _config_matches(source_config, replay_config)
    first_instruction = str(submissions[0]["observation"]["instruction"])
    adapter.reset(first_instruction)
    output = Path(args.output) if args.output else _default_output(run_dir, adapter_name)
    output.mkdir(parents=True, exist_ok=False)

    compared = matched = errors = 0
    actions_path = output / "actions.jsonl"
    summary = {
        "status": "completed",
        "source_run_id": run_dir.name,
        "source_code_commit": meta.get("code_commit"),
        "source_code_dirty": meta.get("code_dirty"),
        "replay_code": git_state(),
        "adapter": adapter_name,
        "source_adapter": meta.get("adapter"),
        "source_adapter_config": source_config,
        "replay_adapter_config": replay_config,
        "source_config_verified": source_config_verified,
        "replayed_inputs": len(submissions),
        "compared_original_actions": 0,
        "matched_original_actions": 0,
        "adapter_errors": 0,
        "physical_simulation": False,
        "note": "仅比较旧输入下的策略输出；闭环碰撞、完成时间与停车间距必须重跑 CARLA",
    }
    try:
        with actions_path.open("w", encoding="utf-8") as fp:
            for record in submissions:
                inference_id = str(record["inference_id"])
                obs = _observation(run_dir, record)
                outcome = infer_action(adapter, obs)
                action = action_to_dict(outcome.action)
                original = original_results.get(inference_id)
                original_action = (original or {}).get("validated_action")
                same = None
                if isinstance(original_action, dict):
                    same = _same_action(action, original_action)
                    compared += 1
                    matched += int(same)
                errors += int(outcome.error is not None)
                row = {
                    "source_run_id": run_dir.name,
                    "source_inference_id": inference_id,
                    "observation_id": record["observation_id"],
                    "observation_timestamp": obs.timestamp,
                    "adapter": adapter_name,
                    "action": action,
                    "error": outcome.error,
                    "inference_duration_ms": outcome.duration_ms,
                    "original_action": original_action,
                    "matches_original": same,
                }
                fp.write(json.dumps(json_safe(row), ensure_ascii=False, allow_nan=False) + "\n")
    except BaseException as exc:
        # 半截产物必须自证是半截：写失败 summary，原始行改名保留。
        summary.update({
            "status": "failed",
            "error": f"{type(exc).__name__}: {exc}",
            "compared_original_actions": compared,
            "matched_original_actions": matched,
            "adapter_errors": errors,
        })
        partial = output / "actions.partial.jsonl"
        if actions_path.exists():
            actions_path.replace(partial)
        (output / "summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        raise

    summary.update({
        "compared_original_actions": compared,
        "matched_original_actions": matched,
        "adapter_errors": errors,
    })
    (output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"重放产物: {output}")
    if source_config_verified is False:
        print("警告: 源适配器配置与本次重放不同，动作一致率不能解释为同配置复现")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
