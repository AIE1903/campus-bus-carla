"""Record six synchronized cameras in CARLA **async** mode (server-driven ticks).

Why this exists
---------------
`scripts/record_six_cam.py` drives the world itself (synchronous mode). On this
machine, synchronous ticking with camera sensors stalls after 1-3 frames, while
async streaming works (531 frames / 10 s with one camera, window foreground).

This recorder therefore lets CARLA tick continuously and only groups frames that
all six cameras delivered with the *same* CARLA frame id. No old frame is ever
substituted. Vehicle pose comes from the world snapshot for that frame, not from
"whatever the actor is now", so pose and images belong together.

Output matches `scripts/export_b2d_frames.py`:
    <out>/frames/<frame>/{front,rear,left_front,right_front,left_rear,right_rear}.jpg
    <out>/frames/<frame>/meta.json
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.sim.bus_brakes import configure_bus_brakes
from campus_vla.sim.camera_specs import bus_camera_specs, validate_specs


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--frames", type=int, default=10)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--blueprint", default="vehicle.lincoln.mkz_2020")
    ap.add_argument("--spawn-index", type=int, default=0)
    ap.add_argument("--command", default="LANE_FOLLOW")
    ap.add_argument("--sensor-tick", type=float, default=0.2, help="camera period in sim seconds; 0.0 hangs 6-camera streaming on this setup")
    ap.add_argument("--wait-timeout", type=float, default=15.0, help="seconds with no complete frame before giving up")
    ap.add_argument("--total-timeout", type=float, default=180.0)
    args = ap.parse_args()

    import carla
    from campus_vla.sim.mount import attach_six_cameras, detach_cameras

    specs = validate_specs(bus_camera_specs())
    args.out.mkdir(parents=True, exist_ok=True)

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    settings = world.get_settings()
    settings.synchronous_mode = False
    settings.fixed_delta_seconds = 0.05
    settings.no_rendering_mode = False
    world.apply_settings(settings)

    vehicle = None
    camera_map = {}
    buffers = {spec.camera_id: {} for spec in specs}
    written = 0
    skipped = 0
    started = time.monotonic()
    last_progress = started

    try:
        blueprints = world.get_blueprint_library()
        spawn_points = world.get_map().get_spawn_points()
        if not spawn_points:
            raise RuntimeError("map has no spawn points")
        bp = blueprints.filter(args.blueprint) or blueprints.filter("vehicle.*")
        vehicle = world.try_spawn_actor(bp[0], spawn_points[args.spawn_index % len(spawn_points)])
        if vehicle is None:
            raise RuntimeError("failed to spawn vehicle")
        print("vehicle spawned", flush=True)
        bus_brakes = configure_bus_brakes(vehicle)

        def _on_image(camera_id, image):
            buffers[camera_id][int(image.frame)] = image

        camera_map = attach_six_cameras(world, vehicle, specs=specs, carla=carla,
                                        blueprints=blueprints, on_image=_on_image,
                                        sensor_tick=args.sensor_tick)
        print("six cameras spawned", flush=True)

        while written < args.frames:
            if time.monotonic() - started > args.total_timeout:
                print("total timeout", flush=True)
                break
            if time.monotonic() - last_progress > args.wait_timeout:
                print("no complete frame within %.1fs, giving up" % args.wait_timeout, flush=True)
                break

            common = set(buffers[specs[0].camera_id])
            for spec in specs[1:]:
                common &= set(buffers[spec.camera_id])
            if not common:
                time.sleep(0.01)
                continue

            for frame in sorted(common):
                if written >= args.frames:
                    break
                images = {cid: buffers[cid].pop(frame) for cid in buffers}
                snapshot = world.get_snapshot()
                actor_snapshot = snapshot.find(vehicle.id)
                if actor_snapshot is not None:
                    transform = actor_snapshot.get_transform()
                    velocity = actor_snapshot.get_velocity()
                else:
                    transform = vehicle.get_transform()
                    velocity = vehicle.get_velocity()
                speed = math.sqrt(velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2)
                control = vehicle.get_control()

                frame_dir = args.out / "frames" / ("%05d" % frame)
                frame_dir.mkdir(parents=True, exist_ok=True)
                cameras_meta = {}
                for spec in specs:
                    path = frame_dir / ("%s.jpg" % spec.camera_id)
                    images[spec.camera_id].save_to_disk(str(path))
                    cameras_meta[spec.camera_id] = {"image": path.name,
                                                    "width": spec.width, "height": spec.height,
                                                    "fov_deg": spec.fov_deg}
                meta = {
                    "campus_bus_brakes": bus_brakes,
                    "frame": frame,
                    "sim_time_s": float(snapshot.timestamp.elapsed_seconds),
                    "vehicle": {
                        "x": transform.location.x, "y": transform.location.y, "z": transform.location.z,
                        "yaw_deg": transform.rotation.yaw,
                        "pitch_deg": transform.rotation.pitch, "roll_deg": transform.rotation.roll,
                        "speed_mps": speed,
                        "control": {"throttle": control.throttle, "brake": control.brake, "steer": control.steer},
                    },
                    "command": args.command,
                    "cameras": cameras_meta,
                    "config_version": specs[0].config_version,
                }
                (frame_dir / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False),
                                                     encoding="utf-8")
                written += 1
                last_progress = time.monotonic()
                print("frame %d written (t=%.2fs)" % (frame, meta["sim_time_s"]), flush=True)

            for camera_id, buffer in buffers.items():
                for old in [f for f in buffer if f < snapshot.frame - 50]:
                    buffer.pop(old, None)
    finally:
        try:
            detach_cameras(camera_map)
        except Exception as exc:
            print("cleanup error %r" % (exc,), flush=True)
        try:
            if vehicle is not None:
                vehicle.destroy()
        except Exception:
            pass
        summary = {"frames_written": written, "skipped_ticks": skipped}
        (args.out / "missing.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
