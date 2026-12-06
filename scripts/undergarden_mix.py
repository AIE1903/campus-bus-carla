"""Deterministic background actors for the Road 11 part of the shuttle route."""

from dataclasses import dataclass


@dataclass
class TrafficVehicle:
    actor: object
    lane: int
    station: float
    speed: float
    height_offset: float


class ShuttleMix:
    def __init__(self, world, road_map, carla, bus_id, profile, step):
        self.world, self.road_map, self.carla = world, road_map, carla
        self.bus_id, self.profile, self.step = bus_id, profile, step
        self.vehicles = []
        self.walkers = []
        self.spawned = False
        self.crossing_started = False
        self.waited_for_crossing = False
        self.resumed_after_crossing = False
        self.peak_actors = 0
        self.walker_count = 0
        self.vehicle_counts = {"outbound_buses": 0, "inbound_buses": 0, "cars": 0}

    def _spawn(self):
        library = self.world.get_blueprint_library()
        rows = [(1, 140, 6, self.bus_id), (-1, 72, 5, self.bus_id),
                (1, 103, 7, "vehicle.audi.tt"), (-1, 36, 5, "vehicle.audi.tt")]
        if self.profile == "standard":
            rows += [(1, 122, 6, self.bus_id), (-1, 89, 5, self.bus_id),
                     (1, 82, 7, "vehicle.audi.tt"), (-1, 18, 5, "vehicle.audi.tt")]
        for lane, station, speed, blueprint in rows:
            wp = self.road_map.get_waypoint_xodr(11, lane, station)
            transform = wp.transform
            transform.location.z += 0.10
            actor = self.world.spawn_actor(library.find(blueprint), transform)
            self.vehicles.append(TrafficVehicle(actor, lane, station, speed, 0.10))
            actor.set_simulate_physics(False)
            key = ("outbound_buses" if lane > 0 else "inbound_buses") if blueprint == self.bus_id else "cars"
            self.vehicle_counts[key] += 1
        walker_bp = library.filter("walker.pedestrian.*")[0]
        crossings = (131,) if self.profile == "light" else (131, 137)
        for station in crossings:
            wp = self.road_map.get_waypoint_xodr(11, 1, station)
            pose = wp.transform
            direction = pose.get_right_vector()
            pose.location += direction * 2.8
            pose.location.z = wp.transform.location.z + 0.1
            pose.rotation.yaw -= 90
            walker = self.world.try_spawn_actor(walker_bp, pose)
            if walker is None:
                raise RuntimeError(f"Crossing walker could not spawn on Road 11 at s={station} m")
            opposite = self.road_map.get_waypoint_xodr(11, -1, station).transform.location
            self.walkers.append((walker, direction, opposite))
            self.walker_count += 1
        self.peak_actors = len(self.vehicles) + len(self.walkers)

    def update(self, ego, waypoint, speed):
        if not self.spawned:
            if (waypoint.road_id, waypoint.lane_id) != (11, 1) or waypoint.s > 187:
                return False
            self._spawn()
            self.spawned = True

        for moving in self.vehicles[:]:
            moving.station -= moving.lane * moving.speed * self.step
            target = self.road_map.get_waypoint_xodr(11, moving.lane, moving.station)
            if target is None or not 4 < moving.station < 230:
                moving.actor.destroy()
                self.vehicles.remove(moving)
                continue
            transform = target.transform
            transform.location.z += moving.height_offset
            moving.actor.set_transform(transform)

        on_straight = (waypoint.road_id, waypoint.lane_id) == (11, 1)
        if on_straight and 132 < waypoint.s <= 146:
            self.crossing_started = True
        # Yield to the scripted crossing in this route/traffic integration test.
        # The YOLO scenarios test perception and recovery separately.
        blocked = self.crossing_started and bool(self.walkers) and on_straight and waypoint.s <= 146
        ego_pose = ego.get_transform()
        ahead = ego_pose.get_forward_vector()
        right = ego_pose.get_right_vector()
        for moving in self.vehicles:
            relative = moving.actor.get_location() - ego_pose.location
            forward_m = relative.x * ahead.x + relative.y * ahead.y
            lateral_m = relative.x * right.x + relative.y * right.y
            if 0 < forward_m < 12 and abs(lateral_m) < 2.4:
                blocked = True
                break
        if self.crossing_started:
            for crossing in self.walkers[:]:
                walker, direction, opposite = crossing
                pose = walker.get_transform()
                pose.location -= direction * (1.25 * self.step)
                # The walker clears both lanes once it is left of lane -1.
                offset = pose.location - opposite
                if offset.x * direction.x + offset.y * direction.y <= -2.3:
                    walker.destroy()
                    self.walkers.remove(crossing)
                else:
                    walker.set_transform(pose)
            if blocked and self.walkers and speed <= 0.2:
                self.waited_for_crossing = True
            if self.waited_for_crossing and not self.walkers and speed >= 1.0:
                self.resumed_after_crossing = True
        return blocked

    def summary(self):
        return {
            **self.vehicle_counts,
            "pedestrians": self.walker_count,
            "peak_background_actors": self.peak_actors,
            "crossing_started": self.crossing_started,
            "waited_for_crossing": self.waited_for_crossing,
            "resumed_after_crossing": self.resumed_after_crossing,
        }

    def close(self):
        for actor in [*(moving.actor for moving in self.vehicles), *(walker for walker, _, _ in self.walkers)]:
            if actor.is_alive:
                actor.destroy()
