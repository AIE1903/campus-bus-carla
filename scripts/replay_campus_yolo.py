"""Replay calibrated front-camera images through the campus YOLO recognition & prediction pipeline."""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path
from tempfile import NamedTemporaryFile
from time import perf_counter

import cv2
import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.perception.campus_detector import CampusDetector
from campus_vla.perception.campus_forecast import CampusForecaster


def read_rgb(path):
    # fromfile supports non-ASCII filenames on Windows with older OpenCV builds.
    data = np.fromfile(path, dtype=np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
    if image is None:
        raise ValueError(f"cannot decode image: {path}")
    return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


def infer_frame(detector, rgb, forecaster=None, metadata=None):
    started = perf_counter()
    detections = detector.detect_objects(rgb)
    result = {
        "width": rgb.shape[1],
        "height": rgb.shape[0],
        "detections": [
            {"label": d.class_name, "score": d.confidence, "box": [d.x1, d.y1, d.x2, d.y2]}
            for d in detections
        ],
    }
    if forecaster is not None:
        result["prediction"] = forecaster.update(
            metadata["t"], detections, metadata["camera_matrix"], metadata["ego_pose"]
        )
    result["processing_ms"] = round((perf_counter() - started) * 1000, 3)
    return result


def replay_manifest(detector, manifest, fov, output_path):
    streams = {}
    with manifest.open(encoding="utf-8-sig") as source:
        for line_number, line in enumerate(source, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
                run = row["run"]
                if not isinstance(run, str) or not run.strip():
                    raise ValueError("run must be a nonempty stream name")
                image = row.get("image") or row["high"]
                path = manifest.parent / image
                if path.resolve() == output_path:
                    raise ValueError("output path is also an input image")
                t = float(row["t"] if "t" in row else row["observation_t"])
                if not math.isfinite(t):
                    raise ValueError("invalid exposure timestamp")
                rgb = read_rgb(path)
                h, w = rgb.shape[:2]
                if run not in streams:
                    streams[run] = ((w, h), CampusForecaster(width=w, height=h, horizontal_fov_deg=fov))
                geometry, forecaster = streams[run]
                if geometry != (w, h):
                    raise ValueError(f"image size changed within run {run!r}")
                meta = {"t": t, "camera_matrix": row["camera_matrix"], "ego_pose": row["ego_pose"]}
                result = infer_frame(detector, rgb, forecaster, meta)
                yield {"run": run, "t": t, "image": image, **result}
            except (KeyError, ValueError, TypeError, OSError) as exc:
                raise ValueError(f"{manifest.name} line {line_number}: {exc}") from exc


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--image", type=Path, help="one native image for detection only")
    source.add_argument("--manifest", type=Path, help="calibrated frame sequence in JSONL format")
    parser.add_argument("--weights", type=Path, required=True, help="official yolo11n.pt")
    parser.add_argument("--output", type=Path, required=True, help="write a JSONL results file")
    parser.add_argument("--device", help="e.g. cpu or cuda:0; default is automatic")
    parser.add_argument("--imgsz", type=int, choices=(1280, 1920), help="default is the native image width")
    parser.add_argument("--fov", type=float, default=110.0, help="horizontal field of view in degrees")
    args = parser.parse_args(argv)
    output = args.output.resolve()
    if output in (args.weights.resolve(), (args.image or args.manifest).resolve()):
        parser.error("output must be different from all inputs")
    detector = CampusDetector(str(args.weights), device=args.device, imgsz=args.imgsz)
    if args.manifest:
        records = replay_manifest(detector, args.manifest, args.fov, output)
    else:
        records = [{"image": args.image.name, **infer_frame(detector, read_rgb(args.image))}]

    output.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=output.parent, delete=False) as sink:
            temp = Path(sink.name)
            count = 0
            for record in records:
                sink.write(json.dumps(record, allow_nan=False, ensure_ascii=False) + "\n")
                count += 1
            if not count:
                raise ValueError("input manifest contains no frames")
        os.replace(temp, output)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
