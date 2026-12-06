"""Export a campus-bus six-camera recording to Bench2Drive frame layout.

Input: a recording produced by ``scripts/record_six_cam.py``::

    <recording>/frames/<carla_frame>/{front,left_front,right_front,rear,left_rear,right_rear}.jpg
    <recording>/frames/<carla_frame>/meta.json

Output: directories the UniDriveVLA offline runner already understands::

    <out>/bench2drive-frame-00000/{ego.json, rgb_front.jpg, ...}

Coordinate/units:
  * bus meta stores CARLA yaw in degrees; Bench2Drive ``theta`` is radians;
  * position is CARLA world metres, speed is m/s (both already match B2D);
  * the model expects 1600x900; if the recording is smaller it is upscaled
    (default) and the scale factor is recorded in ``manifest.json``.

Bench2Drive command codes (raw, before the model's ``-1``):
  1 TURN LEFT, 2 TURN RIGHT, 3 GO STRAIGHT, 4 LANE FOLLOW,
  5 CHANGE LANE LEFT, 6 CHANGE LANE RIGHT

Usage:
  python scripts/export_b2d_frames.py --recording runs/six_cam_001 \
      --out runs/b2d_export_001 --command LANE_FOLLOW
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

BUS_TO_B2D = {
    "front": "front",
    "left_front": "front_left",
    "right_front": "front_right",
    "rear": "back",
    "left_rear": "back_left",
    "right_rear": "back_right",
}

#: Bench2Drive raw command codes (the model subtracts 1 internally).
COMMAND_CODES = {
    "TURN_LEFT": 1,
    "TURN_RIGHT": 2,
    "GO_STRAIGHT": 3,
    "LANE_FOLLOW": 4,
    "CHANGE_LANE_LEFT": 5,
    "CHANGE_LANE_RIGHT": 6,
}


def _resolve_image(name: str, meta: dict, recording: Path, frame_dir: Path) -> Path:
    """Accept either a recorded camera file or its meta entry."""
    camera = (meta.get("cameras") or {}).get(name) or {}
    filename = camera.get("image") or ("%s.jpg" % name)
    return frame_dir / filename


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recording", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--command", default="LANE_FOLLOW", choices=sorted(COMMAND_CODES))
    parser.add_argument("--width", type=int, default=1600)
    parser.add_argument("--height", type=int, default=900)
    parser.add_argument("--no-resize", action="store_true", help="keep the recorded resolution")
    parser.add_argument("--limit", type=int, default=0)
    args = parser.parse_args()

    from PIL import Image

    frames_root = args.recording / "frames"
    frame_dirs = sorted(p for p in frames_root.iterdir() if (p / "meta.json").is_file())
    if args.limit:
        frame_dirs = frame_dirs[: args.limit]
    if not frame_dirs:
        parser.error("no frames found under %s" % frames_root)

    args.out.mkdir(parents=True, exist_ok=True)
    command_code = COMMAND_CODES[args.command]
    manifest = {"recording": str(args.recording), "command": args.command,
                "command_code": command_code, "frames": [], "warnings": []}

    for index, frame_dir in enumerate(frame_dirs):
        meta = json.loads((frame_dir / "meta.json").read_text(encoding="utf-8"))
        vehicle = meta["vehicle"]
        out_dir = args.out / ("bench2drive-frame-%05d" % index)
        out_dir.mkdir(parents=True, exist_ok=True)

        scale = None
        for bus_name, b2d_name in BUS_TO_B2D.items():
            source = _resolve_image(bus_name, meta, args.recording, frame_dir)
            if not source.is_file():
                raise FileNotFoundError("missing camera image: %s" % source)
            image = Image.open(source)
            if not args.no_resize and image.size != (args.width, args.height):
                scale = (args.width / image.size[0], args.height / image.size[1])
                image = image.resize((args.width, args.height), Image.LANCZOS)
            image.convert("RGB").save(out_dir / ("rgb_%s.jpg" % b2d_name), quality=95)

        ego = {
            # The offline runner reads the fields below; it does not use `sensors`.
            "sensors": {},
            "speed": float(vehicle["speed_mps"]),
            "steer": float(vehicle["control"]["steer"]),
            "theta": math.radians(float(vehicle["yaw_deg"])),
            "x": float(vehicle["x"]),
            "y": float(vehicle["y"]),
            # The recorder does not capture these two yet; zeros are explicit,
            # not silently invented physical values.
            "acceleration": [0.0, 0.0, 0.0],
            "angular_velocity": [0.0, 0.0, 0.0],
            "command_near": command_code,
            "command_far": command_code,
        }
        (out_dir / "ego.json").write_text(json.dumps(ego, indent=2), encoding="utf-8")
        manifest["frames"].append({
            "carla_frame": meta.get("frame"),
            "sim_time_s": meta.get("sim_time_s"),
            "out": out_dir.name,
            "scale": scale,
        })

    manifest["warnings"].append(
        "acceleration/angular_velocity are zeros: record_six_cam.py does not capture them yet")
    (args.out / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(json.dumps({"frames": len(manifest["frames"]), "out": str(args.out)}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
