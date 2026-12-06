"""Aggregate every run into a per-scenario table (metrics + scenario expectations).

Usage:
    python scripts/scenario_report.py [--out runs/scenario_report.csv]
"""
from __future__ import annotations

import argparse
import csv
import json
import statistics as st
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla import metrics, scenarios  # noqa: E402
from campus_vla.config import RUNS_DIR  # noqa: E402


def load_frames(run_dir: Path) -> Iterable[Dict[str, Any]]:
    path = run_dir / "frames.jsonl"
    if not path.exists():
        return []
    with open(path, encoding="utf-8") as fp:
        for line in fp:
            line = line.strip()
            if line:
                yield json.loads(line)


def run_info(run_dir: Path) -> Optional[Dict[str, Any]]:
    meta_path = run_dir / "meta.json"
    summary_path = run_dir / "summary.json"
    if not meta_path.exists():
        return None
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.exists() else {}
    scenario = meta.get("scenario") or summary.get("scenario")
    if not scenario:
        return None
    try:
        spec = scenarios.load(scenario)
    except FileNotFoundError:
        return None
    records = list(load_frames(run_dir))
    if not records:
        return None
    route_length = (spec or {}).get("route_length_m") or None
    result = metrics.compute_metrics(
        records,
        route_length_m=float(route_length) if route_length else None,
        protection_policy="exclude",
    )
    checks = metrics.check_expectations(result, (spec or {}).get("expect"))
    return {
        "run": run_dir.name,
        "scenario": scenario,
        "adapter": meta.get("adapter") or summary.get("adapter") or "?",
        "result": result,
        "checks": checks,
    }


def median(values: List[float]) -> Optional[float]:
    values = [v for v in values if v is not None]
    return round(st.median(values), 2) if values else None


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default=str(RUNS_DIR / "scenario_report.csv"))
    args = parser.parse_args()

    groups: Dict[tuple, List[Dict[str, Any]]] = defaultdict(list)
    for run_dir in sorted(RUNS_DIR.iterdir()):
        if not run_dir.is_dir():
            continue
        info = run_info(run_dir)
        if info:
            groups[(info["scenario"], info["adapter"])].append(info)

    rows: List[Dict[str, Any]] = []
    for (scenario, adapter), items in sorted(groups.items()):
        checks: Dict[str, List[bool]] = defaultdict(list)
        for item in items:
            for check in item["checks"]:
                checks[check["name"]].append(bool(check["ok"]))
        results = [i["result"] for i in items]
        row = {
            "scenario": scenario,
            "adapter": adapter,
            "runs": len(items),
            "collisions": sum(int(r.get("collision") or 0) for r in results),
            "all_checks_pass": sum(
                1 for i in items if i["checks"] and metrics.all_checks_ok(i["checks"])
            ),
            "false_stops": sum(int(r.get("false_stop_count") or 0) for r in results),
            "brake_onset_m": median([r.get("brake_onset_distance_m") for r in results]),
            "stop_clearance_m": median([r.get("stopping_clearance_m") for r in results]),
            "brake_ms": median([r.get("brake_latency_ms") for r in results]),
            "completion": median([r.get("completion_ratio") for r in results]),
            "frames": median([r.get("frames") for r in results]),
        }
        for name, values in checks.items():
            row[f"pass_{name}"] = f"{sum(values)}/{len(values)}"
        rows.append(row)

    fieldnames = sorted({k for row in rows for k in row}, key=lambda k: (not k.startswith("scenario"), k))
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", newline="", encoding="utf-8") as fp:
        writer = csv.DictWriter(fp, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    header = ["scenario", "adapter", "runs", "collisions", "all_checks_pass",
              "brake_onset_m", "stop_clearance_m", "false_stops", "completion"]
    print(" | ".join(header))
    for row in rows:
        print(" | ".join(str(row.get(k, "")) for k in header))
    print(f"\nwrote {out}  ({len(rows)} groups, {sum(r['runs'] for r in rows)} runs)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

