"""Verify the temporary, one-way Undergarden demo route in a dedicated CARLA session."""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--carla-root", type=Path, default=Path(r"D:\carla"))
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--no-render", action="store_true")
    args = parser.parse_args()

    sys.path.insert(0, str(args.carla_root / "PythonAPI" / "carla"))
    import carla
    from agents.navigation.global_route_planner import GlobalRoutePlanner
    from agents.navigation.local_planner import LocalPlanner

    client = carla.Client("127.0.0.1", args.port)
    client.set_timeout(45)
    world = client.get_world()
    road_map = world.get_map()
    if not road_map.name.endswith("/undergarden_real"):
        raise SystemExit(f"Expected undergarden_real, got {road_map.name}")

    start = road_map.get_waypoint_xodr(11, -1, 110)
    goal = road_map.get_waypoint_xodr(4, -1, 60)
    if start is None or goal is None:
        raise SystemExit("The demo start or stop waypoint is missing.")
    target = goal.transform.location
    plan = GlobalRoutePlanner(road_map, 2).trace_route(start.transform.location, target)
    if list(dict.fromkeys(wp.road_id for wp, _ in plan)) != [11, 4]:
        raise SystemExit("Expected the demo route to use Road 11 and Road 4.")
    plan.append((goal, plan[-1][1]))

    original_settings = world.get_settings()
    test_settings = world.get_settings()
    step_seconds = 0.05
    test_settings.synchronous_mode = True
    test_settings.fixed_delta_seconds = step_seconds
    test_settings.no_rendering_mode = args.no_render
    collision_sensor = vehicle = None
    collisions = []
    try:
        world.apply_settings(test_settings)
        blueprints = world.get_blueprint_library()
        spawn = start.transform
        spawn.location.z += 0.5
        vehicle = world.spawn_actor(blueprints.find("vehicle.carlamotors.european_hgv"), spawn)
        collision_sensor = world.spawn_actor(
            blueprints.find("sensor.other.collision"), carla.Transform(), attach_to=vehicle
        )
        collision_sensor.listen(lambda event: collisions.append(event.other_actor.type_id))

        brake = carla.VehicleControl(brake=1.0)
        vehicle.apply_control(brake)
        for _ in range(20):
            world.tick()
        planner = LocalPlanner(vehicle, {"target_speed": 16, "dt": step_seconds}, map_inst=road_map)
        planner.set_global_plan(plan)

        distance = 0.0
        previous = vehicle.get_location()
        reached = False
        for tick in range(1600):
            location = vehicle.get_location()
            velocity = vehicle.get_velocity()
            speed = math.hypot(velocity.x, velocity.y)
            distance += math.hypot(location.x - previous.x, location.y - previous.y)
            previous = location
            error = math.hypot(location.x - target.x, location.y - target.y)
            reached = reached or error <= 4.0
            if reached or collisions or planner.done():
                vehicle.apply_control(brake)
                if speed <= 0.08:
                    break
            else:
                planner.set_speed(min(16, max(5, error * 1.1)))
                vehicle.apply_control(planner.run_step())
            world.tick()

        waypoint = road_map.get_waypoint(location)
        passed = (
            reached
            and error <= 5.0
            and speed <= 0.08
            and not collisions
            and (waypoint.road_id, waypoint.lane_id) == (goal.road_id, goal.lane_id)
        )
        print(
            f"{'PASS' if passed else 'FAIL'} | {distance:.1f} m in {tick * step_seconds:.1f} s "
            f"| stop {error:.2f} m from target at {speed * 3.6:.2f} km/h "
            f"| road={waypoint.road_id} lane={waypoint.lane_id} s={waypoint.s:.2f} "
            f"| collisions={len(collisions)}"
        )
        return 0 if passed else 1
    finally:
        try:
            if collision_sensor is not None:
                collision_sensor.stop()
                collision_sensor.destroy()
        finally:
            try:
                if vehicle is not None:
                    vehicle.destroy()
            finally:
                world.apply_settings(original_settings)


if __name__ == "__main__":
    raise SystemExit(main())
