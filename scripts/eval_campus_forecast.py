"""Replay campus recognition boxes and one-second pedestrian forecasts on a CPU.

Run `python scripts/eval_campus_forecast.py` from a checkout with NumPy.
The bundled inputs preserve the native 1080p detector outputs. No CARLA server,
YOLO checkpoint, or GPU is required for this forecast regression check.
"""
from __future__ import annotations

import argparse
import gzip
import json
import sys
from pathlib import Path
from statistics import median

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from campus_vla.perception.campus_forecast import CampusForecaster
from campus_vla.perception.yolo import Detection
from scripts.train_campus_forecast import DEFAULT_STATS, fit

FIXTURE = ROOT / "tests" / "data" / "campus_yolo" / "replay.json.gz"
CLASS_IDS = {"person": 0, "bicycle": 1, "car": 2, "motorcycle": 3, "bus": 5, "truck": 7}


def box_iou(left, right):
    if right is None:
        return 0.0
    overlap = max(0.0, min(left[2], right[2]) - max(left[0], right[0])) * max(
        0.0, min(left[3], right[3]) - max(left[1], right[1])
    )
    areas = sum((box[2] - box[0]) * (box[3] - box[1]) for box in (left, right))
    return overlap / (areas - overlap) if overlap else 0.0


def recognition(trips):
    strict = small_hits = small_total = frames = 0
    for trip in trips:
        label = trip["label"]
        for frame in trip["frames"]:
            frames += 1
            boxes = frame["detections"]
            hit = any(d["label"] == label and box_iou(d["box"], frame["reference_box"]) >= 0.50 for d in boxes)
            counted = sum(d["label"] in ("person", "car", "bicycle")
                          and not (label == "bicycle" and d["label"] == "person") for d in boxes)
            strict += (hit and counted == 1) if label else (counted == 0)
            small_total += frame["small"]
            small_hits += frame["small"] and hit
    return {"frames": frames, "strict": strict, "small_total": small_total, "small_hits": small_hits}


def detections_for(frame, entry, mode):
    objects = []
    for box in frame["detections"]:
        label = box["label"]
        # Without vehicle context, the pre-release tracker received only person boxes.
        if mode == "previous" and label != "person":
            continue
        if mode == "cold" and entry is not None and frame["time_s"] < entry - 0.5 - 1e-7 and label == "person":
            continue
        objects.append(Detection(CLASS_IDS.get(label, -1), label, box["score"], *box["box"]))
    return objects


def score_trip(trip, weights, mode):
    engine = CampusForecaster(displacement_weights=weights)
    entry = trip["entry_s"]
    alert_segments = alert_frames = 0
    was_on_target = was_alerting = False
    onsets = []
    for frame in trip["frames"]:
        t = frame["time_s"]
        result = engine.update(t, detections_for(frame, entry, mode), frame["camera_to_world"], frame["ego"])
        warning = result["warning"]
        target = trip["label"] == "person" and any(
            tr["warning"] and box_iou(tr["box"], frame["reference_box"]) >= .30 for tr in result["tracks"]
        )
        if target and not was_on_target:
            onsets.append(t)
        alert_frames += warning
        alert_segments += warning and not was_alerting
        was_on_target, was_alerting = target, warning
    lead = None
    if entry is not None:
        eligible = [t for t in onsets if entry - 1.0 - 1e-7 <= t <= trip["end_inside_s"] + 1e-7]
        if eligible:
            lead = round(entry - min(eligible), 4)
    return {"kind": trip["kind"], "label": trip["label"], "entry": entry, "lead": lead,
            "n": len(trip["frames"]), "alert_frames": alert_frames, "alert_segments": alert_segments}


def summarize(rows):
    entries = [r for r in rows if r["entry"] is not None]
    lead = [r["lead"] for r in entries if r["lead"] is not None]
    standing = [r for r in rows if r["kind"] == "standing"]
    cars = [r for r in rows if r["label"] == "car"]
    return {
        "crossings": len(entries), "early": sum(t > 0 for t in lead),
        "median_lead_s": round(median(lead), 4) if lead else None, "unwarned": len(entries) - len(lead),
        "standing_trips": len(standing), "standing_frames": sum(r["n"] for r in standing),
        "standing_alerts": sum(r["alert_segments"] for r in standing),
        "lead_car_frames": sum(r["n"] for r in cars), "lead_car_alerts": sum(r["alert_segments"] for r in cars),
        "lead_car_alert_frames": sum(r["alert_frames"] for r in cars),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--grouped", action="store_true", help="hold out all trips with the same variant ID")
    args = parser.parse_args()
    with gzip.open(FIXTURE, "rt", encoding="utf-8") as file:
        corpus = json.load(file)
    if corpus["version"] != 1:
        raise ValueError("unsupported campus replay fixture version")
    trips = corpus["trips"]
    stats = json.loads(DEFAULT_STATS.read_text(encoding="utf-8"))
    names = [r["name"] for r in trips]
    scores = {mode: [] for mode in ("previous", "release", "cold")}
    for trip in trips:
        name = trip["name"]
        if args.grouped:
            excluded = [other for other in names if other.rsplit("_", 1)[-1] == name.rsplit("_", 1)[-1]]
        else:
            excluded = [name]
        weights = fit(stats, excluded)["displacement"]
        for mode, rows in scores.items():
            rows.append(score_trip(trip, weights, mode))
    summary = {"split": "variant" if args.grouped else "trip", "trips": len(trips),
               "recognition": recognition(trips), **{k: summarize(v) for k, v in scores.items()}}
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
