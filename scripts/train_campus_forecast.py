"""Refit the campus one-second displacement model from per-trip sufficient statistics.

python scripts/train_campus_forecast.py
python scripts/train_campus_forecast.py --exclude adult_v1
python scripts/train_campus_forecast.py --pairs pairs.jsonl --detections detections.jsonl \
    --labels labels.jsonl --save-statistics new_stats.json

The packaged sums contain no raw images or individual pedestrian locations.
The release fit uses all contributing trips. Exclude a test trip or an entire
scenario variant when computing coefficients for validation.
"""

from __future__ import annotations

import argparse
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from campus_vla.perception.campus_forecast import CampusForecaster
from campus_vla.perception.yolo import Detection

DEFAULT_STATS = Path(__file__).with_name("campus_forecast_fit.json")


def _read_index(path):
    index = {}
    with path.open(encoding="utf-8-sig") as stream:
        for line in stream:
            if line.strip():
                row = json.loads(line)
                key = row["sha256"]
                if key in index:
                    raise ValueError(f"duplicate exposure in {path}: {key}")
                index[key] = row
    return index


def _iou(a, b):
    intersection = max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(
        0, min(a[3], b[3]) - max(a[1], b[1])
    )
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - intersection
    return intersection / union if union else 0.0


def collect_statistics(pair_path, detection_path, label_path):
    pairs, detections, labels = map(
        _read_index, [pair_path, detection_path, label_path]
    )
    if pairs.keys() != detections.keys() or pairs.keys() != labels.keys():
        raise ValueError("all three archives must contain the same exposure keys")
    by_run = defaultdict(list)
    for key, pair in pairs.items():
        by_run[pair["run"]].append((key, pair))
    summary = {}
    for run, samples in sorted(by_run.items()):
        forecaster = CampusForecaster()
        gram, target, count = np.zeros((3, 3)), np.zeros(3), 0
        for key, pair in sorted(samples, key=lambda s: s[1]["observation_t"]):
            boxes = detections[key]["results"]["1080_1920"]["boxes"]
            objects = [Detection(-1, b["label"], b["score"], *b["box"]) for b in boxes]
            result = forecaster.update(
                pair["observation_t"], objects, pair["camera_matrix"], pair["ego_pose"]
            )
            label = labels[key]
            if not label["person"] or label["dy1"] is None:
                continue
            observed = [track for track in result["tracks"] if track["observed"]]
            best = max(
                observed, key=lambda tr: _iou(tr["box"], label["gt_box"]), default=None
            )
            if (
                best is None
                or best["motion_features"] is None
                or _iou(best["box"], label["gt_box"]) < 0.5
            ):
                continue
            vector = np.asarray(best["motion_features"])
            gram += np.outer(vector, vector)
            target += vector * label["dy1"]
            count += 1
        summary[run] = {"n": count, "gram": gram.tolist(), "target": target.tolist()}
    return summary


def fit(trip_stats, exclude):
    missing = set(exclude).difference(trip_stats)
    if missing:
        raise ValueError("unknown excluded trips: " + ", ".join(sorted(missing)))
    groups = [s for k, s in trip_stats.items() if k not in exclude and s["n"] > 0]
    total = sum(s["n"] for s in groups)
    if not total:
        raise ValueError("at least one trip with supervised motion samples is required")
    gram, target = np.eye(3) * 5.0, np.zeros(3)
    for s in groups:
        weight = total / (len(groups) * s["n"])
        gram += np.asarray(s["gram"]) * weight
        target += np.asarray(s["target"]) * weight
    return {
        "displacement": np.linalg.solve(gram, target).tolist(),
        "supervised_motion": total,
        "contributing_trips": len(groups),
        "excluded_trips": sorted(exclude),
    }


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--statistics", type=Path, default=DEFAULT_STATS)
    parser.add_argument("--exclude", nargs="*", default=[], metavar="TRIP")
    parser.add_argument("--pairs", type=Path)
    parser.add_argument("--detections", type=Path)
    parser.add_argument("--labels", type=Path)
    parser.add_argument("--save-statistics", type=Path)
    args = parser.parse_args()
    paths = (args.pairs, args.detections, args.labels)
    if any(paths) and not all(paths):
        parser.error("provide --pairs, --detections and --labels together")
    if all(paths):
        summary = collect_statistics(*paths)
    else:
        summary = json.loads(args.statistics.read_text(encoding="utf8"))
    if args.save_statistics:
        args.save_statistics.write_text(
            json.dumps(summary, separators=(",", ":"), allow_nan=False) + "\n",
            encoding="utf8",
        )
    print(json.dumps(fit(summary, args.exclude), indent=2))


if __name__ == "__main__":
    main()
