"""Run the single-direction Undergarden shuttle with four intermediate stops."""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path


# RoadRunner road ID, signed lane ID, and distance along road reference line.
START = (16, 1, 317)
STOPS = (
    ("sports-field", 16, 1, 173),
    ("basketball-courts", 4, 1, 103),
    ("main-straight", 11, 1, 114),
    ("road-10-stop", 10, -1, 46),
    ("road-10-terminal", 10, -1, 105),
)
STEP = 0.05
DWELL_SECONDS = 5
VEHICLE = "vehicle.carlamotors.european_hgv"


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
    parser.add_argument("--vehicle", help="exact CARLA vehicle blueprint ID")
    parser.add_argument("--traffic-profile", choices=("light", "standard"))
    parser.add_argument("--run-id", help="save the run summary under runs/")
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
    client.set_timeout(20)
    print(f"Connecting to CARLA on port {args.port}...", flush=True)
    try:
        world = client.get_world()
    except RuntimeError as error:
        raise SystemExit(f"无法连接 CARLA。请等下园窗口显示校园后再运行。\n{error}") from None
    road_map = world.get_map()
    if road_map.name.rsplit("/", 1)[-1] != "undergarden_real":
        raise SystemExit(f"Expected undergarden_real, got {road_map.name}")
    library = world.get_blueprint_library()
    buses = sorted(bp.id for bp in library.filter("vehicle.*campusbus*"))
    vehicle_id = args.vehicle or (buses[0] if buses else VEHICLE)
    if not library.filter(vehicle_id):
        raise SystemExit(f"Vehicle blueprint {vehicle_id} is missing from this CARLA package.")
    mixture = None
    if args.traffic_profile:
        from undergarden_mix import ShuttleMix

        mixture = ShuttleMix(world, road_map, carla, vehicle_id, args.traffic_profile, STEP)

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
    station_results = []
    distance = 0.0
    completed = False
    sim_steps = 0
    run_dir = None
    if args.run_id:
        if Path(args.run_id).name != args.run_id or args.run_id in {".", ".."}:
            parser.error("--run-id must be a directory name")
        run_dir = Path(__file__).resolve().parents[1] / "runs" / args.run_id
        run_dir.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    try:
        world.apply_settings(settings)
        spawn = start.transform
        spawn.location.z += 1.15
        vehicle = world.spawn_actor(library.find(vehicle_id), spawn)
        bus_brakes = configure_bus_brakes(vehicle)
        if bus_brakes is not None:
            print(f"CAMPUS_BUS_BRAKES {json.dumps(bus_brakes)}", flush=True)
        if run_dir is not None:
            (run_dir / "meta.json").write_text(json.dumps({
                "map": road_map.name,
                "carla_server_version": client.get_server_version(),
                "carla_client_version": client.get_client_version(),
                "vehicle": vehicle_id,
                "campus_bus_brakes": bus_brakes,
                "traffic_profile": args.traffic_profile,
                "rendering_enabled": not args.no_render,
                "fixed_delta_seconds": STEP,
            }, indent=2) + "\n", encoding="utf-8")
        sensor = world.spawn_actor(
            library.find("sensor.other.collision"), carla.Transform(), attach_to=vehicle
        )
        sensor.listen(lambda event: collisions.append(event.other_actor.type_id))
        brake = carla.VehicleControl(brake=1.0)
        vehicle.apply_control(brake)
        for _ in range(25):
            world.tick()
        spectator = world.get_spectator() if args.follow else None
        if spectator is not None:
            follow_vehicle(carla, spectator, vehicle)

        planner = LocalPlanner(
            vehicle,
            {"dt": STEP, "base_min_distance": 1.5, "distance_ratio": 0.25},
            map_inst=road_map,
        )
        previous = vehicle.get_location()
        print(f"START Road {START[0]} lane {START[1]:+d} s={START[2]} m | {vehicle_id}", flush=True)
        next_report = 0.0
        for index, (name, stop, plan) in enumerate(legs):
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
                waiting = mixture is not None and mixture.update(vehicle, wp, speed)
                if waiting:
                    progress_tick = elapsed
                in_stop_lane = (wp.road_id, wp.lane_id) == (stop.road_id, stop.lane_id)
                closing = closing or (in_stop_lane and error <= 2.4)
                if spectator is not None and elapsed % 2 == 0:
                    follow_vehicle(carla, spectator, vehicle)
                now = time.monotonic()
                if now >= next_report:
                    state = "YIELDING" if waiting else ("BRAKING" if closing else "DRIVING")
                    print(
                        f"{state} | {speed * 3.6:4.1f} km/h | Road {wp.road_id} "
                        f"lane {wp.lane_id:+d} | {distance:.0f} m | next {index + 1}/{len(legs)} {name}",
                        flush=True,
                    )
                    next_report = now + 1.0
                if collisions or abs(position.z - wp.transform.location.z) > 1.8 or (
                    not closing and elapsed - progress_tick > 15 / STEP
                ):
                    break
                if closing or planner.done():
                    vehicle.apply_control(brake)
                    if speed < 0.08:
                        break
                elif waiting:
                    vehicle.apply_control(brake)
                else:
                    cruise = 9 if wp.is_junction else 16
                    planner.set_speed(min(cruise, max(5, error * 1.4)))
                    vehicle.apply_control(planner.run_step())
                world.tick()
                sim_steps += 1
                elapsed += 1
            position = vehicle.get_location()
            wp = road_map.get_waypoint(position)
            error = math.hypot(position.x - target.x, position.y - target.y)
            velocity = vehicle.get_velocity()
            speed = math.hypot(velocity.x, velocity.y)
            if (
                error > 3.0
                or speed >= 0.08
                or collisions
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
            station_results.append({
                "name": name,
                "road_id": wp.road_id,
                "lane_id": wp.lane_id,
                "s": round(wp.s, 2),
                "target_error_m": round(error, 2),
                "dwell_s": DWELL_SECONDS if index < len(legs) - 1 else 0,
            })
            if index < len(legs) - 1:
                print(f"WAIT | {DWELL_SECONDS} s (simulation time)", flush=True)
                for _ in range(round(DWELL_SECONDS / STEP)):
                    if mixture is not None:
                        mixture.update(vehicle, wp, 0.0)
                    world.tick()
                    sim_steps += 1
        if collisions or (mixture is not None and not mixture.resumed_after_crossing):
            print(f"FAIL | traffic interaction incomplete or collision: {collisions}", flush=True)
            return 1
        completed = True
        print(f"PASS | {distance:.1f} m, {len(legs) - 1} intermediate stops, no collisions")
        return 0
    finally:
        try:
            if run_dir is not None:
                wall_s = time.monotonic() - started
                simulated_s = sim_steps * STEP
                (run_dir / "summary.json").write_text(json.dumps({
                    "completed": completed,
                    "distance_m": round(distance, 2),
                    "wall_s": round(wall_s, 2),
                    "simulated_s": round(simulated_s, 2),
                    "real_time_factor": round(simulated_s / wall_s, 2),
                    "collision_count": len(collisions),
                    "collision_actors": collisions,
                    "stops": station_results,
                    "traffic": mixture.summary() if mixture is not None else {},
                }, indent=2) + "\n", encoding="utf-8")
            if sensor is not None:
                sensor.stop()
                sensor.destroy()
        finally:
            try:
                try:
                    if mixture is not None:
                        mixture.close()
                finally:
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
