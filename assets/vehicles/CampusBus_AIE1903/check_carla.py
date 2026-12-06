"""Smoke-test the bus in an already running Undergarden CARLA instance."""

import argparse
import json
import math

import carla


BLUEPRINT = "vehicle.aie1903.campusbus"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    client = carla.Client("127.0.0.1", args.port)
    client.set_timeout(20)
    world = client.get_world()
    road = world.get_map()
    if road.name.rsplit("/", 1)[-1] != "undergarden_real":
        raise RuntimeError(f"Expected Undergarden, got {road.name}")

    blueprint = world.get_blueprint_library().find(BLUEPRINT)
    waypoint = road.get_waypoint_xodr(11, -1, 95)
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    settings.no_rendering_mode = True
    vehicle = sensor = None
    collisions = []
    try:
        world.apply_settings(settings)
        for clearance in (1.15, 2.5):
            spawn = waypoint.transform
            spawn.location.z += clearance
            vehicle = world.try_spawn_actor(blueprint, spawn)
            if vehicle is not None:
                break
        if vehicle is None:
            raise RuntimeError("Could not spawn the bus at Road 11, lane -1, s=95")
        sensor = world.spawn_actor(
            world.get_blueprint_library().find("sensor.other.collision"),
            carla.Transform(), attach_to=vehicle,
        )
        sensor.listen(lambda event: collisions.append(event.other_actor.type_id))

        def drive(control, steps):
            vehicle.apply_control(control)
            for _ in range(steps):
                world.tick()

        drive(carla.VehicleControl(brake=1.0), 40)
        start = vehicle.get_location()
        extent = vehicle.bounding_box.extent
        physics = vehicle.get_physics_control()
        wheels = physics.wheels
        drive(carla.VehicleControl(throttle=0.5), 65)
        forward = spawn.get_forward_vector()
        displacement = vehicle.get_location() - start
        straight_m = displacement.x * forward.x + displacement.y * forward.y
        before = vehicle.get_transform().rotation.yaw
        drive(carla.VehicleControl(throttle=0.22, steer=0.32), 18)
        yaw_change = (vehicle.get_transform().rotation.yaw - before + 180) % 360 - 180
        drive(carla.VehicleControl(brake=1.0), 55)
        final_speed = vehicle.get_velocity().length()
        result = {
            "server": client.get_server_version(),
            "map": road.name,
            "vehicle": vehicle.type_id,
            "bounds_m": [round(2 * axis, 2) for axis in (extent.x, extent.y, extent.z)],
            "mass_kg": physics.mass,
            "wheel_radius_cm": [round(wheel.radius, 2) for wheel in wheels],
            "wheel_steer_deg": [round(wheel.max_steer_angle, 2) for wheel in wheels],
            "straight_distance_m": round(straight_m, 2),
            "steer_yaw_change_deg": round(yaw_change, 2),
            "height_change_m": round(vehicle.get_location().z - start.z, 3),
            "braked_speed_mps": round(final_speed, 3),
            "collisions": collisions,
        }
        result["passed"] = (
            10 < extent.x * 2 < 13 and len(wheels) == 4
            and all(math.isclose(wheel.radius, 54.4, abs_tol=0.5) for wheel in wheels)
            and all(wheel.max_steer_angle > 20 for wheel in wheels[:2])
            and all(wheel.max_steer_angle < 1 for wheel in wheels[2:])
            and straight_m > 2 and abs(yaw_change) > 2 and final_speed < 0.15
            and abs(result["height_change_m"]) < 0.35 and not collisions
        )
        print(json.dumps(result, indent=2))
        return 0 if result["passed"] else 1
    finally:
        try:
            if sensor is not None:
                sensor.stop()
                sensor.destroy()
            if vehicle is not None:
                vehicle.destroy()
        finally:
            world.apply_settings(original)


if __name__ == "__main__":
    raise SystemExit(main())
