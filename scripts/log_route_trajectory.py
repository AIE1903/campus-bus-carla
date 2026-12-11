"""Run the single-direction Undergarden shuttle with four intermediate stops."""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path


# RoadRunner road ID, signed lane ID, and distance along road reference line.
START = (16, 1, 317)
STOPS = (
    ("sports-field", 16, 1, 173),
    ("road-12-mid", 12, 1, 50),
    ("basketball-courts", 4, 1, 103),
    ("main-straight", 11, 1, 114),
)
STEP = 0.05
DWELL_SECONDS = 5
VEHICLE = "vehicle.aie1903.campusbus"


def follow_vehicle(carla, spectator, vehicle) -> None:
    pose = vehicle.get_transform()
    yaw = math.radians(pose.rotation.yaw)
    spectator.set_transform(carla.Transform(
        carla.Location(
            x=pose.location.x - 14 * math.cos(yaw),
            y=pose.location.y - 14 * math.sin(yaw),
            z=pose.location.z + 6.5,
        ),
        carla.Rotation(pitch=-16, yaw=pose.rotation.yaw),
    ))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--carla-root", type=Path, default=Path(r"D:\carla"))
    parser.add_argument("--port", type=int, default=2000)
    view = parser.add_mutually_exclusive_group()
    view.add_argument("--no-render", action="store_true", help="disable rendering for batch runs")
    view.add_argument("--follow", action="store_true", help="follow the shuttle in the CARLA window")
    args = parser.parse_args()

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    sys.path.insert(0, str(args.carla_root / "PythonAPI" / "carla"))
    import carla
    from campus_vla.sim.bus_brakes import configure_bus_brakes
    from agents.navigation.global_route_planner import GlobalRoutePlanner
    from agents.navigation.local_planner import LocalPlanner

    client = carla.Client("127.0.0.1", args.port)
    client.set_timeout(90)
    print(f"Connecting to CARLA on port {args.port}...", flush=True)
    world = None
    for attempt in range(6):
        try:
            world = client.get_world()
            break
        except RuntimeError:
            time.sleep(10)
    if world is None:
        raise SystemExit("无法连接 CARLA：等 60 秒仍未就绪")
    road_map = None
    for attempt in range(6):
        try:
            road_map = world.get_map()
            break
        except RuntimeError:
            time.sleep(10)
    if road_map is None:
        raise SystemExit("地图未就绪：OpenDRIVE 解析失败")
    if road_map.name.rsplit("/", 1)[-1] != "undergarden_real":
        raise SystemExit(f"Expected undergarden_real, got {road_map.name}")

    start = road_map.get_waypoint_xodr(*START)
    router = GlobalRoutePlanner(road_map, 2.0)
    legs = []
    origin = start
    for name, road, lane, station in STOPS:
        stop = road_map.get_waypoint_xodr(road, lane, station)
        if origin is None or stop is None:
            raise SystemExit(f"Missing route waypoint for {name}")
        plan = router.trace_route(origin.transform.location, stop.transform.location)
        if not plan or (plan[-1][0].road_id, plan[-1][0].lane_id) != (road, lane):
            raise SystemExit(f"No route to {name} in its configured lane")
        plan.append((stop, plan[-1][1]))
        legs.append((name, stop, plan))
        origin = stop

    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = STEP
    settings.no_rendering_mode = args.no_render
    vehicle = sensor = None
    collisions = []
    poses = []
    try:
        world.apply_settings(settings)
        library = world.get_blueprint_library()
        spawn = start.transform
        spawn.location.z += 1.15
        try:
            vehicle = world.spawn_actor(library.find(VEHICLE), spawn)
        except RuntimeError as error:
            print(f"SPAWN_RETRY | {error}", flush=True)
            high = carla.Transform(
                carla.Location(spawn.location.x, spawn.location.y, spawn.location.z + 200.0),
                spawn.rotation,
            )
            vehicle = world.spawn_actor(library.find(VEHICLE), high)
            vehicle.set_transform(spawn)
            vehicle.set_target_velocity(carla.Vector3D(0, 0, 0))
            vehicle.set_target_angular_velocity(carla.Vector3D(0, 0, 0))
        print("CAMPUS_BUS_BRAKES", configure_bus_brakes(vehicle), flush=True)
        sensor = world.spawn_actor(
            library.find("sensor.other.collision"), carla.Transform(), attach_to=vehicle
        )
        def on_collision(event):
            other = event.other_actor
            loc = event.transform.location
            collisions.append(
                "%s@(%0.1f,%0.1f,%0.1f) impulse=%0.0f" % (
                    other.type_id, loc.x, loc.y, loc.z,
                    event.normal_impulse.x + event.normal_impulse.y + event.normal_impulse.z))
        sensor.listen(on_collision)
        brake = carla.VehicleControl(brake=1.0)
        vehicle.apply_control(brake)
        for _ in range(25):
            world.tick()
        spectator = world.get_spectator() if args.follow else None
        if spectator is not None:
            follow_vehicle(carla, spectator, vehicle)

        def make_planner():
            return LocalPlanner(
                vehicle,
                {"dt": STEP, "base_min_distance": 4.0, "distance_ratio": 0.5},
                map_inst=road_map,
            )

        planner = make_planner()
        distance = 0.0
        previous = vehicle.get_location()
        print(f"START Road {START[0]} lane {START[1]:+d} s={START[2]} m", flush=True)
        next_report = 0.0
        for index, (name, stop, plan) in enumerate(legs):
            if index > 0:
                # 每段换一个新的 planner，避免上一段残留的转向把车带偏。
                vehicle.apply_control(carla.VehicleControl(steer=0.0, throttle=0.0, brake=1.0))
                for _ in range(10):
                    world.tick()
                planner = make_planner()
            planner.set_global_plan(plan)
            target = stop.transform.location
            closing = False
            elapsed = 0
            progress = distance
            progress_tick = 0
            while elapsed < 280 / STEP:
                position = vehicle.get_location()
                velocity = vehicle.get_velocity()
                speed = math.hypot(velocity.x, velocity.y)
                error = math.hypot(position.x - target.x, position.y - target.y)
                distance += math.hypot(position.x - previous.x, position.y - previous.y)
                previous = position
                if distance - progress >= 0.5:
                    progress = distance
                    progress_tick = elapsed
                wp = road_map.get_waypoint(position)
                in_stop_lane = (wp.road_id, wp.lane_id) == (stop.road_id, stop.lane_id)
                closing = closing or (in_stop_lane and error <= 8.0)
                if spectator is not None and elapsed % 2 == 0:
                    follow_vehicle(carla, spectator, vehicle)
                now = time.monotonic()
                if now >= next_report:
                    state = "BRAKING" if closing else "DRIVING"
                    print(
                        f"{state} | {speed * 3.6:4.1f} km/h | Road {wp.road_id} "
                        f"lane {wp.lane_id:+d} | {distance:.0f} m | next {index + 1}/{len(legs)} {name}",
                        flush=True,
                    )
                    next_report = now + 1.0
                if abs(position.z - wp.transform.location.z) > 1.8 or (
                    not closing and elapsed - progress_tick > 15 / STEP
                ):
                    break
                if closing or planner.done():
                    if error > 1.2:
                        planner.set_speed(max(0.6, error * 0.6))
                        control = planner.run_step()
                        control.brake = 0.0
                        vehicle.apply_control(control)
                    else:
                        vehicle.apply_control(brake)
                        if speed < 0.08:
                            break
                else:
                    cruise = 5 if wp.is_junction else 7
                    if wp.road_id == 11 and 90.0 <= wp.s <= 130.0:
                        cruise = 3
                    planner.set_speed(min(cruise, max(3, error * 1.4)))
                    vehicle.apply_control(planner.run_step())
                world.tick()
                elapsed += 1
                _t = vehicle.get_transform()
                poses.append([round(_t.location.x, 2), round(_t.location.y, 2), round(_t.location.z, 2), round(_t.rotation.yaw, 1)])
            position = vehicle.get_location()
            wp = road_map.get_waypoint(position)
            error = math.hypot(position.x - target.x, position.y - target.y)
            velocity = vehicle.get_velocity()
            speed = math.hypot(velocity.x, velocity.y)
            if (
                error > 3.0
                or speed >= 0.08
                or (wp.road_id, wp.lane_id) != (stop.road_id, stop.lane_id)
            ):
                print(
                    f"FAIL before {name} | road={wp.road_id} lane={wp.lane_id:+d} "
                    f"s={wp.s:.1f} z={position.z:.2f} target_error={error:.1f} m "
                    f"speed={speed * 3.6:.1f} km/h collisions={collisions}"
                )
                return 1
            print(f"STOP {name} | road={wp.road_id} lane={wp.lane_id:+d} "
                  f"s={wp.s:.1f} error={error:.1f} m distance={distance:.1f} m", flush=True)
            if index < len(legs) - 1:
                print(f"WAIT | {DWELL_SECONDS} s (simulation time)", flush=True)
                for _ in range(round(DWELL_SECONDS / STEP)):
                    world.tick()
        import json
        with open(r'C:\carla\traj.json', 'w', encoding='utf-8') as fh:
            json.dump(poses, fh)
        print(f"TRAJ_POINTS | {len(poses)}")
        print(f"PASS | {distance:.1f} m, {len(legs) - 1} intermediate stops, collisions={len(collisions)}")
        for item in collisions[:12]:
            print(f"  COLLISION {item}")
        return 0
    finally:
        try:
            if sensor is not None:
                sensor.stop()
                sensor.destroy()
        finally:
            try:
                if vehicle is not None:
                    vehicle.destroy()
            finally:
                world.apply_settings(original)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nCANCELLED | shuttle stopped")
        raise SystemExit(130) from None
