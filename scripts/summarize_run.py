"""把一个 run 的逐帧记录打印成时间线，用于看「车到底在什么时候做了什么」。

    python scripts/summarize_run.py                # 最新一次
    python scripts/summarize_run.py runs/xxxx --every 25
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.config import RUNS_DIR  # noqa: E402


def _fmt(value, nd=2, dash="-"):
    return dash if value is None else f"{value:.{nd}f}"


def main() -> int:
    parser = argparse.ArgumentParser(description="逐帧记录时间线")
    parser.add_argument("run_dir", nargs="?", default=None)
    parser.add_argument("--every", type=int, default=25, help="每 N 帧打一行")
    args = parser.parse_args()

    run_dir = Path(args.run_dir) if args.run_dir else sorted(
        p for p in RUNS_DIR.iterdir() if (p / "frames.jsonl").exists()
    )[-1]

    records = [
        json.loads(line)
        for line in (run_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    if not records:
        print("空记录")
        return 1

    print(f"run: {run_dir.name}  共 {len(records)} 帧  "
          f"时长 {records[-1]['frame_timestamp'] - records[0]['frame_timestamp']:.1f} s")

    print(f"\n{'帧':>4} {'t(s)':>7} {'速度':>6} {'真值':>7} {'感知':>7} {'目标':>18} {'走廊':>5} {'状态':>7} {'来源':>10} {'track':>5}")
    for i, rec in enumerate(records):
        if i % args.every:
            continue
        target = (rec.get("truth_target") or "-").replace("vehicle.", "").replace("walker.pedestrian.", "ped")
        source = (rec.get("action_source") or "-")
        print(
            f"{i:>4} {rec['frame_timestamp'] - records[0]['frame_timestamp']:>7.1f} "
            f"{_fmt(rec.get('truth_speed_mps', rec.get('speed_mps'))):>6} "
            f"{_fmt(rec.get('truth_distance_m', rec.get('nearest_distance_m'))):>7} "
            f"{_fmt(rec.get('perception_distance_m')):>7} "
            f"{target:>18} "
            f"{('Y' if rec.get('truth_in_corridor') else 'n'):>5} {rec.get('state', ''):>7} "
            f"{source:>10} {str(rec.get('selected_track_id') or '-'):>5}"
        )

    # ---- 汇总 ----
    perceived = [r for r in records if r.get("perception_distance_m") is not None]
    errors = [
        r["perception_distance_m"] - (r.get("truth_distance_m") if r.get("truth_distance_m") is not None
                                      else r.get("nearest_distance_m"))
        for r in perceived
        if (r.get("truth_distance_m") if r.get("truth_distance_m") is not None
            else r.get("nearest_distance_m")) is not None
    ]
    latencies = [r["inference_ms"] for r in records if r.get("inference_ms")]

    print("\n=== 汇总 ===")
    print(f"有感知的帧       : {len(perceived)} / {len(records)}")
    if errors:
        print(f"感知-真值 偏差   : 均值 {statistics.mean(errors):+.2f} m  "
              f"中位 {statistics.median(errors):+.2f} m  "
              f"范围 {min(errors):+.2f} ~ {max(errors):+.2f} m")
    if latencies:
        print(f"推理耗时         : 均值 {statistics.mean(latencies):.0f} ms  "
              f"最大 {max(latencies):.0f} ms")
    counts = {s: sum(1 for r in records if r.get("state") == s) for s in ("CRUISE", "BRAKE", "STOP")}
    print(f"状态帧数         : {counts}")
    # 保护帧单列：watchdog／过期／异常造成的制动不能和感知制动混在一起看。
    protection = [r for r in records if r.get("action_source") in
                  ("watchdog", "stale_observation", "adapter_error")]
    if protection:
        sources = {}
        for rec in protection:
            sources[rec["action_source"]] = sources.get(rec["action_source"], 0) + 1
        print(f"保护介入帧       : {len(protection)} / {len(records)}  明细 {sources}")
    if any(r.get("near_recheck") for r in records):
        print(f"低速复查帧       : {sum(1 for r in records if r.get('near_recheck'))}")

    last = records[-1]
    print(f"末帧             : 速度 {_fmt(last.get('speed_mps'))} m/s  "
          f"真值 {_fmt(last.get('nearest_distance_m'))} m  "
          f"感知 {_fmt(last.get('perception_distance_m'))} m  {last.get('state')}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
