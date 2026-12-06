"""Record synchronized six-camera frames from the campus bus in CARLA.

Optional capture path: it does not change the existing single-camera entry
(`campus_vla/sim/world.py`).

Guarantees:
  * a frame is written only if **all six** cameras delivered an image with the
    *same* CARLA frame id; missing cameras are recorded in `missing.json` and
    the frame is skipped (never back-filled with an older image);
  * only one client drives the simulation (synchronous mode);
  * buffers hold at most `--buffer-frames` recent camera frames; older ones are
    dropped, so a late image can never be paired with a newer vehicle state;
  * after writing, every JPEG is read back and its size checked;
  * a global `--total-timeout` always terminates the run and writes a log.

Usage:
  python scripts/record_six_cam.py --frames 5 --out runs/six_cam_check
  python scripts/record_six_cam.py --duration 10 --out runs/six_cam_drive --command LANE_FOLLOW
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Any, Dict

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.sim.camera_specs import bus_camera_specs, validate_specs  # noqa: E402

DEFAULT_BLUEPRINT = "vehicle.lincoln.mkz_2020"


def intrinsics(width: int, height: int, fov_deg: float) -> Dict[str, float]:
    fx = (width / 2.0) / math.tan(math.radians(fov_deg) / 2.0)
    return {"fx": fx, "fy": fx, "cx": width / 2.0, "cy": height / 2.0,
            "width": width, "height": height, "fov_deg": fov_deg}


def read_back_ok(path: Path, width: int, height: int) -> bool:
    try:
        import cv2
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        return image is not None and image.shape[:2] == (height, width)
    except Exception:
        return False


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--frames", type=int, default=30, help="frames to keep (0 = use --duration)")
    parser.add_argument("--duration", type=float, default=0.0, help="seconds to record (0 = use --frames)")
    parser.add_argument("--dt", type=float, default=0.05)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--blueprint", default=DEFAULT_BLUEPRINT)
    parser.add_argument("--spawn-index", type=int, default=0)
    parser.add_argument("--command", default="LANE_FOLLOW")
    parser.add_argument("--warmup", type=int, default=5, help="ticks to throw away before recording")
    parser.add_argument("--wait-timeout", type=float, default=5.0,
                        help="seconds to wait for all six cameras of one frame")
    parser.add_argument("--buffer-frames", type=int, default=8,
                        help="keep at most this many recent frames per camera")
    parser.add_argument("--total-timeout", type=float, default=300.0,
                        help="hard wall-clock limit for the whole run")
    args = parser.parse_args()

    import carla  # deferred: --help works without CARLA installed

    specs = validate_specs(bus_camera_specs())
    args.out.mkdir(parents=True, exist_ok=True)
    log_lines = []
    started = time.monotonic()

    def log(message: str) -> None:
        line = "[%7.1fs] %s" % (time.monotonic() - started, message)
        print(line, flush=True)
        log_lines.append(line)

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    previous = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = args.dt
    settings.no_rendering_mode = False
    world.apply_settings(settings)

    vehicle = None
    cameras = []
    buffers: Dict[str, Dict[int, Any]] = {spec.camera_id: {} for spec in specs}
    stats = {"frames_written": 0, "frames_skipped": 0, "read_back_failed": 0,
             "missing": [], "log": log_lines}

    def prune() -> None:
        for camera_id, buffer in buffers.items():
            if len(buffer) > args.buffer_frames:
                for frame in sorted(buffer)[: len(buffer) - args.buffer_frames]:
                    buffer.pop(frame, None)

    try:
        blueprints = world.get_blueprint_library()
        spawn_points = world.get_map().get_spawn_points()
        if not spawn_points:
            raise RuntimeError("map has no spawn points")
        bp = blueprints.filter(args.blueprint) or blueprints.filter("vehicle.*")
        vehicle = world.try_spawn_actor(bp[0], spawn_points[args.spawn_index % len(spawn_points)])
        if vehicle is None:
            raise RuntimeError("failed to spawn vehicle at spawn point %d" % args.spawn_index)
        log("vehicle spawned")

        for spec in specs:
            cam_bp = blueprints.find("sensor.camera.rgb")
            cam_bp.set_attribute("image_size_x", str(int(spec.width)))
            cam_bp.set_attribute("image_size_y", str(int(spec.height)))
            cam_bp.set_attribute("fov", str(float(spec.fov_deg)))
            cam_bp.set_attribute("sensor_tick", "0.0")
            transform = carla.Transform(
                carla.Location(x=float(spec.x_m), y=float(spec.y_m), z=float(spec.z_m)),
                carla.Rotation(pitch=float(spec.pitch_deg), yaw=float(spec.yaw_deg)),
            )
            camera = world.spawn_actor(cam_bp, transform, attach_to=vehicle)
            camera.listen(lambda image, cid=spec.camera_id: buffers[cid].__setitem__(int(image.frame), image))
            cameras.append(camera)
        log("six cameras spawned")

        for _ in range(max(args.warmup, 0)):
            world.tick()

        target = args.frames if args.frames > 0 else None
        deadline = time.monotonic() + args.duration if args.duration > 0 else None

        while True:
            if time.monotonic() - started > args.total_timeout:
                log("total timeout reached")
                break
            if target is not None and stats["frames_written"] >= target:
                break
            if deadline is not None and time.monotonic() >= deadline:
                break

            world.tick()
            frame = int(world.get_snapshot().frame)
            tick_timeout = time.monotonic() + args.wait_timeout
            while time.monotonic() < tick_timeout:
                if all(frame in buffers[s.camera_id] for s in specs):
                    break
                time.sleep(0.01)

            missing = [s.camera_id for s in specs if frame not in buffers[s.camera_id]]
            prune()
            if missing:
                stats["frames_skipped"] += 1
                stats["missing"].append({"frame": frame, "cameras": missing})
                for s in specs:
                    buffers[s.camera_id].pop(frame, None)
                log("frame %d skipped, missing %s" % (frame, ",".join(missing)))
                continue

            snapshot = world.get_snapshot()
            transform = vehicle.get_transform()
            velocity = vehicle.get_velocity()
            control = vehicle.get_control()
            speed = math.sqrt(velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2)

            frame_dir = args.out / "frames" / ("%05d" % frame)
            frame_dir.mkdir(parents=True, exist_ok=True)
            cameras_meta = {}
            for spec in specs:
                image = buffers[spec.camera_id].pop(frame)
                path = frame_dir / ("%s.jpg" % spec.camera_id)
                image.save_to_disk(str(path))  # direct, no convert() copy
                ok = read_back_ok(path, int(spec.width), int(spec.height))
                if not ok:
                    stats["read_back_failed"] += 1
                cameras_meta[spec.camera_id] = {
                    "image": path.name,
                    "read_back_ok": ok,
                    "width": spec.width, "height": spec.height, "fov_deg": spec.fov_deg,
                    "intrinsics": intrinsics(spec.width, spec.height, spec.fov_deg),
                    "extrinsics_vehicle": {
                        "x_m": spec.x_m, "y_m": spec.y_m, "z_m": spec.z_m,
                        "roll_deg": spec.roll_deg, "pitch_deg": spec.pitch_deg, "yaw_deg": spec.yaw_deg,
                    },
                }

            meta = {
                "frame": frame,
                "sim_time_s": float(snapshot.timestamp.elapsed_seconds),
                "vehicle": {
                    "x": transform.location.x, "y": transform.location.y, "z": transform.location.z,
                    "yaw_deg": transform.rotation.yaw,
                    "pitch_deg": transform.rotation.pitch,
                    "roll_deg": transform.rotation.roll,
                    "speed_mps": speed,
                    "control": {"throttle": control.throttle, "brake": control.brake, "steer": control.steer},
                },
                "command": args.command,
                "cameras": cameras_meta,
                "config_version": specs[0].config_version,
            }
            (frame_dir / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
            stats["frames_written"] += 1
            log("frame %d written (t=%.2fs)" % (frame, meta["sim_time_s"]))
        return 0
    except Exception as exc:  # keep the log even when CARLA stalls
        log("FATAL %r" % (exc,))
        return 1
    finally:
        try:
            for camera in cameras:
                camera.stop()
                camera.destroy()
            if vehicle is not None:
                vehicle.destroy()
            world.apply_settings(previous)
        except Exception as exc:
            log("cleanup error %r" % (exc,))
        stats["missing_path"] = "missing.json"
        (args.out / "missing.json").write_text(
            json.dumps({k: v for k, v in stats.items() if k != "log"}, indent=2), encoding="utf-8")
        (args.out / "run.log").write_text("\n".join(log_lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())
