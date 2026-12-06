"""对一个 run 目录算指标，并按场景 expect 校验。

用法：
    python scripts/run_eval.py                          # 评估最新一次
    python scripts/run_eval.py runs/20261117_120000
    python scripts/run_eval.py runs/xxx --scenario straight_static
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Dict, Iterator, Optional

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla import metrics, scenarios  # noqa: E402
from campus_vla.config import RUNS_DIR  # noqa: E402

#: proposal §4.2 的核心指标
REPORT_ROWS = (
    ("stopping_clearance_m", "停车间隔", "m"),
    ("brake_latency_ms", "制动响应", "ms"),
    ("brake_to_standstill_ms", "指令→停稳", "ms"),
    ("max_deceleration_mps2", "最大减速度", "m/s²"),
    ("false_stop_count", "误停次数", "次"),
    ("collision", "是否碰撞", ""),
)

#: 任务完成情况
COMPLETION_ROWS = (
    ("progress_m", "实际里程", "m"),
    ("completion_ratio", "完成比例", ""),
    ("completion_time_s", "完成用时", "s"),
    ("completion_reason", "结束原因", ""),
)

ROUTE_ROWS = (
    ("route_lateral_rms_m", "横向误差 RMS", "m"),
    ("route_lateral_p95_abs_m", "横向误差 P95", "m"),
    ("route_lateral_max_abs_m", "横向误差最大", "m"),
    ("route_station_arrival_count", "到站次数", "次"),
    ("route_station_error_max_m", "站点误差最大", "m"),
    ("route_final_goal_error_m", "终点误差", "m"),
    ("route_dwell_frames", "停留帧数", "帧"),
    ("route_mission_succeeded", "路线任务成功", ""),
)

#: 只有「看图」的适配器（yolo_rule）才有这些
PERCEPTION_ROWS = (
    ("first_detection_distance_m", "首次检测距离", "m"),
    ("perception_error_m_mean", "测距偏差均值", "m"),
    ("perception_error_m_max", "测距偏差最大", "m"),
    ("missed_hazard_frames", "漏检帧数", "帧"),
)

#: 保护层（watchdog／观测过期／适配器异常）介入，默认不计入上面的指标
PROTECTION_ROWS = (
    ("protection_stop_count", "保护介入停车", "次"),
    ("protection_frame_ratio", "保护帧占比", ""),
    ("observation_age_ms_max", "最大观测年龄", "ms"),
    ("unconfirmed_stop_frames", "单帧闪现满刹", "帧"),
)

#: 数据质量
QUALITY_ROWS = (
    ("frame_count", "帧数", "帧"),
    ("fps", "帧率", "Hz"),
    ("truth_sample_coverage", "真值采样覆盖", ""),
)


def load_records(run_dir: Path) -> Iterator[Dict[str, Any]]:
    path = run_dir / "frames.jsonl"
    if not path.exists():
        raise FileNotFoundError(f"找不到逐帧记录: {path}")
    with open(path, encoding="utf-8") as fp:
        for line in fp:
            line = line.strip()
            if line:
                yield json.loads(line)


def latest_run(root: Path = RUNS_DIR) -> Path:
    runs = sorted(p for p in root.iterdir() if (p / "frames.jsonl").exists()) if root.exists() else []
    if not runs:
        raise FileNotFoundError(f"{root} 下没有任何 run")
    return runs[-1]


def _print_rows(title: str, rows, result: Dict[str, Any]) -> None:
    present = [row for row in rows if result.get(row[0]) is not None]
    if not present:
        return
    print("-" * 44)
    if title:
        print(f"{title}:")
    for key, label, unit in present:
        value = result.get(key)
        if isinstance(value, bool):
            value = "是" if value else "否"
        print(f"{label:<12}{str(value):>10} {unit}")


def main() -> int:
    parser = argparse.ArgumentParser(description="CARLA 校巴运行评估")
    parser.add_argument("run_dir", nargs="?", default=None, help="不给则评估最新一次")
    parser.add_argument("--scenario", default=None, help="覆盖 meta.json 里的场景名")
    parser.add_argument("--out", default=None, help="把结果写成 json")
    parser.add_argument(
        "--protection-policy",
        choices=metrics.PROTECTION_POLICIES,
        default="exclude",
        help="保护帧口径：exclude 剔除并单列（默认），count 与旧口径一致",
    )
    args = parser.parse_args()

    run_dir = Path(args.run_dir) if args.run_dir else latest_run()

    meta_file = run_dir / "meta.json"
    meta = json.loads(meta_file.read_text(encoding="utf-8")) if meta_file.exists() else {}
    scenario_name = args.scenario or meta.get("scenario", "unknown")

    spec: Optional[Dict[str, Any]]
    try:
        spec = scenarios.load(scenario_name)
    except FileNotFoundError:
        spec = None
    route_length = (spec or {}).get("route_length_m") or None

    result = metrics.compute_metrics(
        load_records(run_dir),
        route_length_m=float(route_length) if route_length else None,
        protection_policy=args.protection_policy,
    )
    summary_file = run_dir / "summary.json"
    if (spec or {}).get("measure_recovery") and summary_file.is_file():
        summary = json.loads(summary_file.read_text(encoding="utf-8"))
        result.update(summary.get("interaction", {}))
    if result.get("route") and summary_file.exists():
        summary = json.loads(summary_file.read_text(encoding="utf-8"))
        mission = summary.get("mission") or {}
        if "mission_succeeded" in mission:
            result["route"]["route_mission_succeeded"] = bool(mission["mission_succeeded"])
    checks = metrics.check_expectations(result, (spec or {}).get("expect"))

    print(f"run       : {run_dir.name}")
    print(f"scenario  : {scenario_name}")
    print(f"map       : {meta.get('map', '-')}    adapter: {meta.get('adapter', '-')}")
    print(f"data_src  : {result['data_source']}  (collision: {result['collision_source']})")
    print(f"protection: {result['protection_policy']}")
    _print_rows("核心指标", REPORT_ROWS, result)
    _print_rows("任务完成", COMPLETION_ROWS, result)
    if result.get("route"):
        _print_rows("路线跟随", ROUTE_ROWS, result["route"])
    _print_rows("感知", PERCEPTION_ROWS, result)
    if result["protection_frame_count"]:
        _print_rows("保护介入（已单列）", PROTECTION_ROWS, result)
    _print_rows("数据质量", QUALITY_ROWS, result)

    if checks:
        print("-" * 44)
        print("场景期望:")
        for check in checks:
            mark = "PASS" if check["ok"] else "FAIL"
            print(f"  [{mark}] {check['name']}: 期望 {check['expect']}, 实际 {check['actual']}")
        print(f"\n全部通过: {metrics.all_checks_ok(checks)}")
    else:
        print("\n（该场景没有 expect 块，只算指标不做判定）")

    if args.out:
        payload = {
            "run_id": run_dir.name,
            "scenario": scenario_name,
            "metrics": result,
            "checks": checks,
            "all_checks_ok": metrics.all_checks_ok(checks),
        }
        Path(args.out).write_text(
            json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        print(f"\n结果已写入: {args.out}")

    return 0 if metrics.all_checks_ok(checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
