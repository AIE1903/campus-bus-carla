"""Collect acceptance runs on disk into one CSV (no CARLA needed).

Reads the run directories produced by ``scripts/run_acceptance.py`` and writes
``docs/acceptance/<date>.csv``. A run with ``summary.json`` is scored normally;
a run with only ``frames.jsonl`` is kept as ``invalid`` with the reason and the
frame-level facts, so a crashed CARLA teardown never silently disappears.

Usage:
    python scripts/collect_acceptance.py --out docs/acceptance/2026-12-07.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path
from typing import Any, Dict, List

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from scripts.run_acceptance import FIELDS, metrics_from_run  # noqa: E402

# case_id -> (group, run_id, note)
MANIFEST = [
    ("cross_v3_d20", "crossing", "acc_cross_v3_d20_rule_4", "规则基线；已跑 605 帧但 summary 未落盘"),
    ("cross_v3_d12", "crossing", "acc_cross_v3_d12_rule", "规则基线；未产出 summary"),
    ("cross_v5_d20", "crossing", "acc_cross_v5_d20_rule", "规则基线；未产出 summary"),
    ("cross_v5_d12", "crossing", "acc_cross_v5_d12_rule", "规则基线；未产出 summary"),
    ("cross_smoke", "crossing", "acc_cross_smoke", "冒烟：近距离触发"),
    ("cross_default", "crossing", "acc_cross_default2", "场景默认参数对照"),
    ("lead_light", "lead", "acc_lead_light_rule", "轻刹 1.5 m/s²"),
    ("lead_medium", "lead", "acc_lead_probe", "中刹 3.0 m/s²"),
    ("lead_hard", "lead", "acc_lead_hard_rule", "重刹 6.0 m/s²"),
]


def frames_facts(run_dir: Path) -> Dict[str, Any]:
    path = run_dir / "frames.jsonl"
    if not path.is_file():
        return {}
    rows = [json.loads(line) for line in path.open(encoding="utf-8") if line.strip()]
    if not rows:
        return {}
    collisions = sum(1 for r in rows if r.get("truth_collision"))
    progress = max((r.get("truth_progress_m") or 0.0) for r in rows)
    return {"frames": len(rows), "collisions": collisions, "progress_m": round(progress, 2)}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "docs/acceptance/2026-12-07.csv")
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)

    rows: List[Dict[str, Any]] = []
    for case_id, group, run_id, note in MANIFEST:
        run_dir = ROOT / "runs" / run_id
        row = {key: "" for key in FIELDS}
        row.update({"case_id": case_id, "group": group, "scheme": "rule",
                    "mode": "carla_closed_loop", "run_id": run_id, "notes": note})
        facts = frames_facts(run_dir)
        if facts:
            row["frames"] = facts.get("frames", "")
        summary_path = run_dir / "summary.json"
        if not summary_path.is_file():
            row.update({"status": "invalid", "reason": "no_summary_carla_crash",
                        "collision": facts.get("collisions", "")})
            row["notes"] = (note + "；自车里程 %.2f m" % facts.get("progress_m", 0.0))
            rows.append(row)
            continue
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        metrics = metrics_from_run(run_dir)
        scenario = summary.get("scenario_metrics") or {}
        walkers = scenario.get("walkers") or []
        lead = scenario.get("lead") or {}
        interaction = summary.get("interaction") or {}
        row.update({
            "collision": summary.get("collisions", ""),
            "stopped_for_interaction": interaction.get("stopped_for_interaction", ""),
            "recovery_s": interaction.get("recovery_time_s", ""),
            "trigger_speed_mps": walkers[0].get("ego_speed_at_trigger_mps") if walkers else "",
            "lead_peak_decel_mps2": lead.get("lead_peak_decel_mps2", ""),
            "ego_peak_decel_mps2": metrics.get("ego_peak_decel_mps2", ""),
            "brake_distance_m": metrics.get("brake_distance_m", ""),
            "stop_gap_m": metrics.get("stop_gap_m", ""),
            "jerk_p95_mps3": metrics.get("jerk_p95_mps3", ""),
            "frames": summary.get("frames", ""),
            "sim_duration_s": summary.get("duration_s", ""),
        })
        if group == "crossing":
            if not walkers or walkers[0].get("triggered_at_s") is None:
                row.update({"status": "no_encounter", "reason": "walker_never_triggered"})
            elif (walkers[0].get("ego_speed_at_trigger_mps") or 0.0) < 0.5:
                row.update({"status": "no_encounter", "reason": "ego_barely_moving_at_trigger"})
            else:
                row["status"] = "valid"
            row["notes"] = note + "；自车里程 %.2f m" % (summary.get("progress_m") or 0.0)
        elif group == "lead":
            mean_speed = float(summary.get("mean_speed_mps") or 0.0)
            if (lead.get("lead_peak_decel_mps2") or 0.0) < 0.5:
                row.update({"status": "no_encounter", "reason": "lead_never_braked"})
            elif metrics.get("brake_onset_index") is None:
                row.update({"status": "no_encounter", "reason": "ego_never_braked"})
            elif mean_speed < 2.0:
                # 自车没跟起来时，ego 侧的制动指标没有意义，留空避免被误读
                row.update({"status": "invalid",
                            "reason": "ego_not_following_adapter_throughput",
                            "ego_peak_decel_mps2": "", "brake_distance_m": "",
                            "stop_gap_m": "", "jerk_p95_mps3": "",
                            "notes": note + "；均速 %.2f m/s，未形成跟车" % mean_speed})
            else:
                row["status"] = "valid"
        rows.append(row)

    with args.out.open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    print(args.out, "rows", len(rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
