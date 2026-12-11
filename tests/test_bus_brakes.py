import sys
from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from campus_vla.sim.bus_brakes import CAMPUS_BUS_ID, configure_bus_brakes
from campus_vla.sim.world import CarlaEnv


class Bus:
    id = 41
    type_id = CAMPUS_BUS_ID

    def __init__(self):
        self.physics = SimpleNamespace(
            mass=12000,
            wheels=[
                SimpleNamespace(max_brake_torque=450.0, max_handbrake_torque=handbrake, radius=54.4)
                for handbrake in [0, 0, 900, 900]
            ],
        )
        self.writes = 0

    def get_physics_control(self):
        return deepcopy(self.physics)

    def apply_physics_control(self, physics):
        self.writes += 1
        self.physics = deepcopy(physics)


def test_default_profile_and_idempotent_readback(monkeypatch):
    monkeypatch.delenv("CAMPUS_BUS_BRAKE_PROFILE", raising=False)
    bus = Bus()
    receipt = configure_bus_brakes(bus)
    assert receipt == {
        "profile": "corrected_1800", "blueprint": CAMPUS_BUS_ID, "mass_kg": 12000,
        "before_nm": [450.0] * 4, "after_nm": [1800.0] * 4,
    }
    assert all(w.radius == 54.4 for w in bus.physics.wheels)
    assert [w.max_handbrake_torque for w in bus.physics.wheels] == [0, 0, 900, 900]
    assert configure_bus_brakes(bus)["before_nm"] == [1800.0] * 4
    assert bus.writes == 1


def test_legacy_and_explicit_profile(monkeypatch):
    monkeypatch.setenv("CAMPUS_BUS_BRAKE_PROFILE", "legacy_450")
    bus = Bus()
    assert configure_bus_brakes(bus)["after_nm"] == [450.0] * 4
    assert bus.writes == 0
    assert configure_bus_brakes(bus, "corrected_1800")["after_nm"] == [1800.0] * 4
    assert configure_bus_brakes(bus, "legacy_450")["before_nm"] == [1800.0] * 4
    assert [w.max_brake_torque for w in bus.physics.wheels] == [450.0] * 4


def test_unrelated_vehicle_needs_no_physics_api():
    assert configure_bus_brakes(SimpleNamespace(type_id="vehicle.carlamotors.european_hgv")) is None


def test_setup_rejects_unknown_profile_and_incompatible_wheels():
    bus = Bus()
    with pytest.raises(ValueError, match="Unknown campus bus brake profile"):
        configure_bus_brakes(bus, "other")
    bus.physics.wheels.pop()
    with pytest.raises(RuntimeError, match="Expected four wheels"):
        configure_bus_brakes(bus, "corrected_1800")
    assert bus.writes == 0


def test_rejects_ignored_server_write():
    bus = Bus()
    bus.apply_physics_control = lambda physics: None
    with pytest.raises(RuntimeError, match="read back"):
        configure_bus_brakes(bus, "corrected_1800")


def test_invalid_bus_profile_does_not_connect_or_change_world(monkeypatch):
    client = Mock()
    monkeypatch.setitem(sys.modules, "carla", SimpleNamespace(Client=client))
    with pytest.raises(ValueError, match="Unknown campus bus brake profile"):
        CarlaEnv(ego_blueprint=CAMPUS_BUS_ID, bus_brake_profile="mistyped")
    client.assert_not_called()


def test_failed_spawn_restores_previous_world_settings(monkeypatch):
    original = SimpleNamespace(synchronous_mode=False, fixed_delta_seconds=None, no_rendering_mode=True)
    world = Mock()
    world.get_settings.side_effect = lambda: deepcopy(original)
    carla_client = Mock()
    carla_client.return_value.get_world.return_value = world
    monkeypatch.setitem(sys.modules, "carla", SimpleNamespace(Client=carla_client))
    monkeypatch.setattr(CarlaEnv, "_check_map", lambda self: None)
    monkeypatch.setattr(CarlaEnv, "_cleanup_stale_actors", lambda self: None)
    monkeypatch.setattr(CarlaEnv, "_spawn_ego", Mock(side_effect=RuntimeError("brake readback failed")))
    with pytest.raises(RuntimeError, match="brake readback failed"):
        CarlaEnv(town=None, ego_blueprint=CAMPUS_BUS_ID, bus_brake_profile="corrected_1800")
    applied = [call.args[0] for call in world.apply_settings.call_args_list]
    assert len(applied) == 2
    assert applied[0].synchronous_mode is True
    assert applied[1] == original
