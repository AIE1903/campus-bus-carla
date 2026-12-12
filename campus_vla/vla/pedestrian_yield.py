"""Pedestrian-specific yielding for the calibrated 12 m campus bus in CARLA."""

from __future__ import annotations

from dataclasses import dataclass

# A person must be observed beyond the 1.75 m warning strip on the same side
# in consecutive fresh images. An extrapolated point cannot release a stop.
EXIT_LATERAL_M = 2.10
EXIT_CONFIRM_S = 0.18
MAX_SAMPLE_GAP_S = 1.0
APPROACH_SPEED_MPS = 2.0
APPROACH_FORWARD_M = 19.0
APPROACH_LATERAL_M = 4.6
APPROACH_LOOKAHEAD_S = 0.55
APPROACH_HOLD_S = 1.0
BUS_FRONT_M = 6.0
NEAR_BLIND_ZONE_M = 6.0
UNCERTAIN_HOLD_S = 0.60
RESTART_WINDOW_S = 3.5


def _corner(track):
    """At a bottom corner the top of the visible fragment can be a shoulder."""
    box = track.get("box")
    return (
        track["position_source"] == "head"
        and box is not None
        and box[3] >= 0.99 * 1080
        and (box[0] <= 5 or box[2] >= 1920 - 5)
    )


@dataclass
class _Crossing:
    first_seen: float
    last_seen: float
    last_track: dict
    outside_since: float | None = None
    side: int = 0


class PedestrianYield:
    """Keep a stop for each pedestrian independently of the vehicle distance memory."""

    def __init__(self):
        self._crossings: dict[int, _Crossing] = {}
        self._first_seen: dict[int, float] = {}
        self._last_time: float | None = None
        self._uncertain_until = -float("inf")
        self._restart_until = -float("inf")
        self._approach_until = -float("inf")
        self._departed: set[int] = set()
        self._recent: dict[int, tuple[float, dict, bool]] = {}

    def _leaving_image(self, timestamp, track):
        """Reject a spurious return caused by a shrinking, double-clipped box."""
        previous = self._recent.get(track["track_id"])
        if not previous or not _corner(track) or track["in_lane"]:
            return False
        then, old, outward = previous
        if timestamp - then > 0.35 + 1e-7 or abs(track["lateral_m"]) < EXIT_LATERAL_M:
            return False
        if not track["observed"]:
            return outward
        if not old.get("box") or (old["warning"] and not outward):
            return False
        side = 1 if track["lateral_m"] > 0 else -1
        if side * old["lateral_m"] < EXIT_LATERAL_M:
            return False
        left, _, right, _ = track["box"]
        before = old["box"]
        if right - left >= before[2] - before[0]:
            return False
        if side > 0:
            return right >= 1920 - 5 and left > before[0]
        return left <= 5 and right < before[2]

    def _reconcile_identity(self, timestamp, observed):
        """Join a brief ID break only after observing continued motion in the lane."""
        if len(self._crossings) != 2 or len(observed) != 1:
            return
        tid, track = next(iter(observed.items()))
        if tid not in self._crossings or not track["in_lane"]:
            return
        new = self._crossings[tid]
        previous_id = next(key for key in self._crossings if key != tid)
        old = self._crossings[previous_id]
        dt = timestamp - old.last_seen
        if new.first_seen - old.last_seen < 1.35 - 1e-7 or dt > 2.35:
            return
        before = old.last_track
        if not before["in_lane"] or track["position_source"] != "feet":
            return
        # Two distinct people present together must never clear one another.
        # Require consistent motion and depth across the tracker's 1.35 s expiry.
        dy = before["dy1"] or 0.0
        current_dy = track["dy1"] or 0.0
        expected = before["lateral_m"] + dy * dt
        if (
            abs(dy) >= 0.5
            and abs(current_dy) >= 0.5
            and dy * current_dy > 0
            and abs(track["lateral_m"] - expected) <= 0.75
            and abs(track["forward_m"] - before["forward_m"]) <= 2.0
        ):
            del self._crossings[previous_id]

    def update(
        self,
        timestamp,
        forecast,
        uncertain_in_path=False,
        provisional_ids=(),
        speed_mps=0.0,
    ):
        if uncertain_in_path:
            self._uncertain_until = timestamp + UNCERTAIN_HOLD_S
        observed = {t["track_id"]: t for t in forecast["tracks"] if t["observed"]}
        gap = (
            self._last_time is not None
            and timestamp - self._last_time > MAX_SAMPLE_GAP_S + 1e-7
        )
        self._last_time = timestamp
        # Never infer clearance from a clipped corner. Only discount a false
        # motion forecast when the same outside box visibly shrinks outwards.
        outward = {
            tr["track_id"]
            for tr in forecast["tracks"]
            if self._leaving_image(timestamp, tr)
        }
        warning = any(
            tr["warning"] and tr["track_id"] not in outward for tr in forecast["tracks"]
        )
        self._recent = {
            tid: sample
            for tid, sample in self._recent.items()
            if timestamp - sample[0] <= 0.35 + 1e-7
        }
        nearby = set()
        approach_limit = APPROACH_FORWARD_M + APPROACH_LOOKAHEAD_S * speed_mps
        for tid, track in observed.items():
            self._recent[tid] = (timestamp, track, tid in outward)
            # Keep the first sighting even across gaps. IDs increase within a trip.
            first_seen = self._first_seen.setdefault(tid, timestamp)
            x = track["forward_m"]
            y = abs(track["lateral_m"])
            # Slowing on approach leaves enough space to keep a crossing visible
            # at the front of the long bus. A roadside person alone need not stop it.
            if BUS_FRONT_M < x <= approach_limit and y <= APPROACH_LATERAL_M:
                nearby.add(tid)
            if tid in outward:
                continue
            if track["warning"] or (track["lateral_m"] * (track["dy1"] or 0.0) < -0.5):
                self._departed.discard(tid)
            # The forecaster itself carries short dropouts. Do not bind a bus
            # permanently to an ID just because a future crossing was predicted.
            # A weak, squat detection can also be a vehicle window. Its current
            # warning still stops the bus, but only near-field ones latch.
            near = x <= BUS_FRONT_M + NEAR_BLIND_ZONE_M
            confirmed = track["in_lane"] and tid not in provisional_ids
            if track["warning"] and (near or (confirmed and x <= APPROACH_FORWARD_M)):
                self._crossings.setdefault(tid, _Crossing(first_seen, timestamp, track))

        self._reconcile_identity(timestamp, observed)
        released = []
        for tid, state in self._crossings.items():
            track = observed.get(tid)
            if track is not None:
                state.last_seen = timestamp
                state.last_track = track
            if (
                not track
                or track["warning"]
                or track["position_source"] == "clipped_feet"
                or _corner(track)
                or abs(track["lateral_m"]) < EXIT_LATERAL_M
            ):
                state.outside_since = None
                continue
            side = 1 if track["lateral_m"] > 0 else -1
            if gap or state.outside_since is None or side != state.side:
                state.side = side
                state.outside_since = timestamp
            elif timestamp - state.outside_since >= EXIT_CONFIRM_S:
                released.append(tid)
        for tid in released:
            del self._crossings[tid]
        self._departed.update(released)
        self._departed.intersection_update(t["track_id"] for t in forecast["tracks"])

        # A partly hidden pedestrian can jump outside the measured roadside
        # strip for a few frames. Preserve only the speed cap across this gap.
        if nearby - self._departed:
            self._approach_until = timestamp + APPROACH_HOLD_S
        if timestamp <= self._uncertain_until or warning or self._crossings:
            mode = "yield"
            self._restart_until = -float("inf")
            self._approach_until = -float("inf")
        elif timestamp < self._approach_until:
            mode = "approach"
            self._restart_until = -float("inf")
        else:
            if released:
                self._restart_until = timestamp + RESTART_WINDOW_S
            mode = "restart" if timestamp < self._restart_until else "clear"
        return {
            "mode": mode,
            "pending_ids": sorted(self._crossings),
            "released_ids": released,
            "unresolved_box": uncertain_in_path,
            "outward_corner_ids": sorted(outward),
        }
