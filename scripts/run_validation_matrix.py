"""运行真实 CARLA 验收批次并保存全部命令、日志、失败与 summary。"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.config import RUNS_DIR  # noqa: E402
from campus_vla.metrics import compute_metrics  # noqa: E402
from campus_vla.run_info import git_state  # noqa: E402


def build_cases(args, batch_id: str):
    common = ["--duration", str(args.duration)]
    if args.town:
        common.extend(["--town", args.town])
    if args.seed is not None:
        common.extend(["--seed", str(args.seed)])
    record = ["--record-inference-images"] if args.record_inference_images else []

    def mission(case_id, scenario, mission_file, extra=(), expect=None):
        return {
            "id": case_id,
            "script": "run_mission.py",
            "args": [
                "--scenario", scenario,
                "--planner", "json",
                "--mission-file", mission_file,
                "--adapter", "yolo_rule",
                *common,
                *record,
                *extra,
            ],
            "expect": expect or {"mission_succeeded": True},
        }

    if args.suite == "agent":
        return [
            mission("m01_json_100", "mission_free_100", "missions/go_forward_100.json"),
            mission(
                "m06_pause_resume",
                "mission_free_100",
                "missions/go_forward_100.json",
                ["--pause-at-m", "30", "--resume-after-s", "1"],
            ),
        ]
    if args.suite == "watchdog":
        return [mission(
            "watchdog_block_recover",
            "mission_free_100",
            "missions/go_forward_100.json",
            [
                "--fault-block-s", str(args.fault_block_s),
                "--fault-after-calls", "5",
                "--fault-block-calls", "1",
                "--max-inference-s", "0.1",
            ],
            {
                "mission_succeeded": True,
                "min_summary": {
                    "inference_timeouts": 1,
                    "late_results_discarded": 1,
                    "watchdog_frames": 1,
                },
            },
        )]
    if args.suite == "qwen":
        case = mission(
            "m02_qwen_100",
            "mission_free_100",
            "missions/go_forward_100.json",
        )
        case["args"] = [
            "--scenario", "mission_free_100",
            "--planner", "qwen",
            "--instruction", "沿当前直道前进100米，最后停稳",
            "--model", args.model,
            "--adapter", "yolo_rule",
            *common,
            *record,
        ]
        if args.model_revision:
            case["args"].extend(["--model-revision", args.model_revision])
        return [case]
    if args.suite == "route":
        if not args.mission_file or not args.routes or not args.stations:
            raise ValueError("route 套件需要 --mission-file/--routes/--stations")
        case = mission(
            "route_stations",
            args.scenario,
            args.mission_file,
            ["--routes", args.routes, "--stations", args.stations],
        )
        if args.require_verified_stations:
            case["args"].append("--require-verified-stations")
        return [case]
    if args.suite == "temporal":
        if args.seed is not None:
            raise ValueError("temporal 套件使用 --seeds，不使用单值 --seed")
        seeds = [int(item) for item in args.seeds.split(",") if item.strip()]
        if not seeds:
            raise ValueError("--seeds 至少包含一个整数")
        cases = []
        for scenario in ("straight_static", "pedestrian_crossing", "obstacle_off_lane"):
            for adapter in ("yolo_rule", "yolo_temporal_rule"):
                for seed in seeds:
                    cases.append({
                        "id": f"{scenario}_{adapter}_seed{seed}",
                        "script": "run_demo.py",
                        "args": [
                            "--scenario", scenario,
                            "--adapter", adapter,
                            "--seed", str(seed),
                            *common,
                            *record,
                        ],
                        "expect": {},
                    })
        return cases
    raise ValueError(args.suite)


def validate_summary(case, summary):
    failures = []
    expect = case.get("expect") or {}
    if "mission_succeeded" in expect:
        actual = bool((summary.get("mission") or {}).get("mission_succeeded"))
        if actual != bool(expect["mission_succeeded"]):
            failures.append("mission_succeeded=%s" % actual)
    for key, minimum in (expect.get("min_summary") or {}).items():
        actual = int(summary.get(key) or 0)
        if actual < int(minimum):
            failures.append("%s=%s, expected >= %s" % (key, actual, minimum))
    return failures


def _load_metrics(run_dir: Path, route_length_m=None):
    path = run_dir / "frames.jsonl"
    if not path.exists():
        return None
    with path.open(encoding="utf-8") as fp:
        records = [json.loads(line) for line in fp if line.strip()]
    return compute_metrics(records, route_length_m=route_length_m)


def temporal_pairs(cases):
    groups = {}
    for case in cases:
        if case["script"] != "run_demo.py":
            continue
        args = case["args"]
        scenario = args[args.index("--scenario") + 1]
        adapter = args[args.index("--adapter") + 1]
        seed = int(args[args.index("--seed") + 1])
        groups.setdefault((scenario, seed), {})[adapter] = case
    pairs = []
    keys = (
        "completed", "collision", "false_stop_count", "progress_m",
        "completion_time_s", "protection_frame_count", "missed_hazard_frames",
    )
    for (scenario, seed), pair in sorted(groups.items()):
        baseline = pair.get("yolo_rule")
        temporal = pair.get("yolo_temporal_rule")
        if baseline is None or temporal is None:
            continue
        left = baseline.get("metrics") or {}
        right = temporal.get("metrics") or {}
        pairs.append({
            "scenario": scenario,
            "seed": seed,
            "yolo_rule": {key: left.get(key) for key in keys},
            "yolo_temporal_rule": {key: right.get(key) for key in keys},
            "delta_temporal_minus_single": {
                key: right[key] - left[key]
                for key in ("false_stop_count", "progress_m", "protection_frame_count")
                if isinstance(left.get(key), (int, float))
                and isinstance(right.get(key), (int, float))
            },
        })
    return pairs


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", required=True,
                        choices=("agent", "watchdog", "qwen", "temporal", "route"))
    parser.add_argument("--python", default=sys.executable)
    parser.add_argument("--town", default=None)
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--seeds", default="11,22,33")
    parser.add_argument("--duration", type=float, default=120.0)
    parser.add_argument("--batch-id", default=None)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--record-inference-images", action="store_true")
    parser.add_argument("--fault-block-s", type=float, default=0.3)
    parser.add_argument("--model", default="Qwen/Qwen2.5-VL-7B-Instruct")
    parser.add_argument("--model-revision", default=None)
    parser.add_argument("--scenario", default="mission_undergarden")
    parser.add_argument("--mission-file", default=None)
    parser.add_argument("--routes", default=None)
    parser.add_argument("--stations", default=None)
    parser.add_argument("--require-verified-stations", action="store_true")
    args = parser.parse_args()

    batch_id = args.batch_id or "%s_%s_%s" % (
        args.suite, time.strftime("%Y%m%d_%H%M%S"), uuid.uuid4().hex[:6]
    )
    try:
        cases = build_cases(args, batch_id)
    except ValueError as exc:
        parser.error(str(exc))
    commands = [
        {
            **case,
            "run_id": f"{batch_id}_{case['id']}",
            "command": [
                str(Path(args.python)),
                str(ROOT / "scripts" / case["script"]),
                *case["args"],
                "--run-id", f"{batch_id}_{case['id']}",
            ],
        }
        for case in cases
    ]
    if args.dry_run:
        print(json.dumps({"dry_run": True, "batch_id": batch_id, "cases": commands},
                         ensure_ascii=False, indent=2))
        return 0

    batch_dir = Path(RUNS_DIR) / "batches" / batch_id
    batch_dir.mkdir(parents=True, exist_ok=False)
    manifest_path = batch_dir / "manifest.json"
    manifest = {
        "batch_id": batch_id,
        "suite": args.suite,
        "created_at": time.time(),
        **git_state(),
        "cases": [],
    }
    all_ok = True
    for case in commands:
        run_dir = Path(RUNS_DIR) / case["run_id"]
        log_path = batch_dir / f"{case['id']}.log"
        with log_path.open("w", encoding="utf-8") as log:
            completed = subprocess.run(
                case["command"], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                check=False,
            )
        summary = {}
        summary_path = run_dir / "summary.json"
        if summary_path.exists():
            summary = json.loads(summary_path.read_text(encoding="utf-8"))
        failures = validate_summary(case, summary)
        if completed.returncode != 0:
            failures.insert(0, f"exit_code={completed.returncode}")
        run_metrics = None
        try:
            run_metrics = _load_metrics(run_dir, summary.get("route_length_m"))
        except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
            failures.append(f"metrics_error={type(exc).__name__}: {exc}")
        if run_metrics and run_metrics.get("route") and summary.get("mission"):
            run_metrics["route"]["route_mission_succeeded"] = bool(
                summary["mission"].get("mission_succeeded")
            )
        record = {
            **case,
            "run_dir": str(run_dir),
            "log": str(log_path),
            "returncode": completed.returncode,
            "ok": not failures,
            "failures": failures,
            "summary": summary,
            "metrics": run_metrics,
        }
        manifest["cases"].append(record)
        all_ok = all_ok and not failures
        manifest["all_ok"] = all_ok
        manifest_path.write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        print(f"[{'PASS' if not failures else 'FAIL'}] {case['id']} {failures}")
    if args.suite == "temporal":
        manifest["temporal_pairs"] = temporal_pairs(manifest["cases"])
        manifest_path.write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8"
        )
    print(f"MANIFEST {manifest_path}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
