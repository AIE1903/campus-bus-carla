# Station / route-stop schema (simulation-side proposal)

Source data: `cuhk-sz-campus-3d-models` v1.1 `stations/bus_stops.csv`
(12 in-game bus-stop prefab placements: 3 upper / 1 middle / 8 lower).

## Important caveats

- Coordinates are **Unity scene-local** (left-handed, Y-up, metres). Each garden
  has its own origin; do not mix `upper`, `middle` and `lower` without a common
  transform.
- These are **game placements**, not a verified campus shuttle route. Keep
  `verified: false` until checked against the real route.
- `y` is height; `x`/`z` are the ground plane.
- CARLA uses a left-handed Z-up world; a concrete conversion must be agreed with
  the simulation owner before using these numbers in `stop_at_station`.

## Suggested Agent contract

`stop_at_station(station_id, dwell_s=10, stop_radius_m=5.0)`:
1. resolve `station_id` from `docs/stations.json`;
2. convert the scene-local pose to the CARLA world frame (agreed transform);
3. drive to within `stop_radius_m`, confirm standstill, dwell, then resume;
4. record `station_id`, target pose, arrival pose, overshoot and dwell.

`follow_route(route_id)` should consume an ordered list of station IDs plus
optional intermediate waypoints; the route itself is owned by the route/lane
work, not by this file.

## Why this shape

The 12-01 stage report asks for a global route / station ID / coordinates /
progress / completion schema. This file supplies the station half only; it does
not claim a route. The lane/route owner can attach a route document that
references these IDs.
