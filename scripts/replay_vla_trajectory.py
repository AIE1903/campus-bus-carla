"""Drive the CARLA bus by following a VLA trajectory with pure pursuit.

The trajectory comes from UniDriveVLA (ego frame: x right, y forward, metres).
This script turns it into world coordinates using the pose of the frame that
produced it, then runs a pure-pursuit controller at 20 Hz and records the front
camera at 5 Hz. It is deliberately self-contained: no model, no GPU, only CARLA.

Usage:
    python scripts/replay_vla_trajectory.py --trajectory traj.json --pose frame_meta.json \
        --out runs/vla_replay_01
    python scripts/replay_vla_trajectory.py --demo-straight 15 --out runs/vla_replay_demo
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import List, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def ego_to_world(points: List[Tuple[float, float]], pose: dict) -> List[Tuple[float, float]]:
    """Bus ego frame (x right, y forward) -> CARLA world."""
    theta = math.radians(float(pose["yaw_deg"]))
    px, py = float(pose["x"]), float(pose["y"])
    cos_t, sin_t = math.cos(theta), math.sin(theta)
    world = []
    for x, y in points:
        wx = px + x * sin_t + y * cos_t
        wy = py - x * cos_t + y * sin_t
        world.append((wx, wy))
    return world


def lookahead_target(path, pos, distance):
    """Return the first path point at least `distance` ahead of the vehicle."""
    for wx, wy in path:
        if math.hypot(wx - pos[0], wy - pos[1]) >= distance:
            return wx, wy
    return path[-1]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--trajectory", type=Path, help="JSON with trajectory_xy_m")
    ap.add_argument("--pose", type=Path, help="frame meta.json with vehicle pose")
    ap.add_argument("--demo-straight", type=float, default=0.0, help="ignore inputs, drive straight N metres")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--dt", type=float, default=0.05)
    ap.add_argument("--lookahead", type=float, default=5.0)
    ap.add_argument("--target-speed", type=float, default=3.0)
    ap.add_argument("--max-seconds", type=float, default=20.0)
    ap.add_argument("--blueprint", default="vehicle.lincoln.mkz_2020")
    ap.add_argument("--sensor-tick", type=float, default=0.2)
    args = ap.parse_args()

    import carla

    if args.demo_straight:
        points = [(0.0, args.demo_straight * i / 6.0) for i in range(1, 7)]
        pose = {"x": 0.0, "y": 0.0, "yaw_deg": 0.0}  # replaced after spawn
    else:
        data = json.loads(args.trajectory.read_text(encoding="utf-8"))
        points = [tuple(p) for p in data["trajectory_xy_m"]]
        meta = json.loads(args.pose.read_text(encoding="utf-8"))
        pose = meta["vehicle"]

    args.out.mkdir(parents=True, exist_ok=True)
    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = args.dt
    settings.no_rendering_mode = False
    world.apply_settings(settings)

    blueprints = world.get_blueprint_library()
    spawn_points = world.get_map().get_spawn_points()
    if args.demo_straight:
        transform = spawn_points[0]
    else:
        transform = carla.Transform(carla.Location(x=pose["x"], y=pose["y"], z=pose.get("z", 1.0)),
                                    carla.Rotation(yaw=pose["yaw_deg"]))
    vehicle = world.try_spawn_actor(blueprints.filter(args.blueprint)[0], transform)
    if vehicle is None:
        vehicle = world.try_spawn_actor(blueprints.filter(args.blueprint)[0], spawn_points[0])
    if vehicle is None:
        raise SystemExit("could not spawn the bus")
    world.tick()  # 出生后先推进一帧，否则 get_transform() 还是单位阵

    camera = None
    frames: List[int] = []
    if args.sensor_tick > 0:
        cam_bp = blueprints.find("sensor.camera.rgb")
        cam_bp.set_attribute("image_size_x", "640")
        cam_bp.set_attribute("image_size_y", "360")
        cam_bp.set_attribute("fov", "110")
        cam_bp.set_attribute("sensor_tick", str(args.sensor_tick))
        camera = world.spawn_actor(cam_bp, carla.Transform(carla.Location(x=5.0, z=3.95),
                                                           carla.Rotation(pitch=-19.0)),
                                   attach_to=vehicle)
        camera.listen(lambda img: (frames.append(int(img.frame)),
                                   img.save_to_disk(str(args.out / ("front_%06d.jpg" % int(img.frame))))))

    if args.demo_straight:
        start = vehicle.get_transform()
        pose = {"x": start.location.x, "y": start.location.y, "yaw_deg": start.rotation.yaw}

    path = ego_to_world(points, pose)
    travelled = 0.0
    start_pos = None
    collisions = 0
    t0 = time.monotonic()
    last = vehicle.get_transform()
    try:
        from campus_vla.sim.bus_brakes import configure_bus_brakes

        bus_brakes = configure_bus_brakes(vehicle)
        for _ in range(int(args.max_seconds / args.dt)):
            world.tick()
            current = vehicle.get_transform()
            pos = (current.location.x, current.location.y)
            if start_pos is None:
                start_pos = pos
            travelled += math.hypot(pos[0] - last.location.x, pos[1] - last.location.y)
            last = current
            path_len = sum(math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
                           for i in range(len(path) - 1))
            if (math.hypot(pos[0] - path[-1][0], pos[1] - path[-1][1]) < 2.5
                    or travelled > path_len + 5.0):
                break

            target = lookahead_target(path, pos, args.lookahead)
            # vehicle heading
            yaw = math.radians(current.rotation.yaw)
            dx, dy = target[0] - pos[0], target[1] - pos[1]
            alpha = math.atan2(dy, dx) - yaw
            while alpha > math.pi:
                alpha -= 2 * math.pi
            while alpha < -math.pi:
                alpha += 2 * math.pi
            ld = max(1.0, math.hypot(dx, dy))
            steer = max(-1.0, min(1.0, math.atan2(2.0 * 4.0 * math.sin(alpha), ld) / 1.2))

            velocity = vehicle.get_velocity()
            speed = math.sqrt(velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2)
            error = args.target_speed - speed
            throttle = max(0.0, min(0.6, 0.6 * error))
            brake = max(0.0, min(0.8, 0.4 * (-error - 0.5)))
            vehicle.apply_control(carla.VehicleControl(throttle=throttle, brake=brake, steer=steer))
    finally:
        try:
            vehicle.apply_control(carla.VehicleControl(brake=1.0))
        except Exception:
            pass
        time.sleep(0.5)
        if camera is not None:
            try:
                camera.stop(); camera.destroy()
            except Exception:
                pass
        try:
            vehicle.destroy()
        except Exception:
            pass

    summary = {
        "campus_bus_brakes": bus_brakes,
        "path_points": points,
        "path_world": path,
        "pose": pose,
        "travelled_m": round(travelled, 2),
        "target_speed": args.target_speed,
        "camera_frames": len(frames),
        "seconds": round(time.monotonic() - t0, 2),
        "final_distance_to_goal_m": round(math.hypot(last.location.x - path[-1][0],
                                                     last.location.y - path[-1][1]), 2),
    }
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False)[:600], flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
