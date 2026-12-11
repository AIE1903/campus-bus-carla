"""Select and verify the service-brake torque on the simulated 12 m campus bus."""

from __future__ import annotations

import math
import os
from typing import Any

CAMPUS_BUS_ID = "vehicle.aie1903.campusbus"
BRAKE_TORQUE_NM = {"corrected_1800": 1800.0, "legacy_450": 450.0}


def resolve_bus_brake_profile(profile: str | None) -> str:
    if profile is None:
        profile = os.environ.get("CAMPUS_BUS_BRAKE_PROFILE", "corrected_1800")
    if profile not in BRAKE_TORQUE_NM:
        raise ValueError(f"Unknown campus bus brake profile {profile!r}. Choose from {tuple(BRAKE_TORQUE_NM)}")
    return profile


def configure_bus_brakes(ego: Any, profile: str | None = None) -> dict | None:
    """Apply a profile to a freshly spawned ego and return the server readback for its log."""
    if ego.type_id != CAMPUS_BUS_ID:
        return None
    profile = resolve_bus_brake_profile(profile)
    torque = BRAKE_TORQUE_NM[profile]
    physics = ego.get_physics_control()
    wheels = physics.wheels
    if len(wheels) != 4:
        raise RuntimeError(f"Expected four wheels on {CAMPUS_BUS_ID}, got {len(wheels)}")
    before = [wheel.max_brake_torque for wheel in wheels]
    if any(value != torque for value in before):
        for wheel in wheels:
            wheel.max_brake_torque = torque
        # CARLA exposes wheels as a list of value objects; assign the edited list back.
        physics.wheels = wheels
        ego.apply_physics_control(physics)
    verified = ego.get_physics_control()
    after = [wheel.max_brake_torque for wheel in verified.wheels]
    if len(after) != 4 or any(not math.isclose(value, torque, rel_tol=0, abs_tol=0.01) for value in after):
        raise RuntimeError(f"Campus bus {ego.id}: requested {torque} N m per wheel, read back {after}")
    return {
        "profile": profile,
        "blueprint": ego.type_id,
        "mass_kg": verified.mass,
        "before_nm": before,
        "after_nm": after,
    }
