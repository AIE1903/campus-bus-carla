"""Pure-python checks for the VLA trajectory replay geometry.

The replay script converts UniDriveVLA's ego-frame points (x right, y forward,
metres) into CARLA world coordinates using the pose of the frame that produced
them. That transform is the one thing a future refactor could silently break, so
it gets its own test that needs no CARLA.
"""
import importlib.util
import math
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "replay_vla_trajectory.py"


def load_module():
    spec = importlib.util.spec_from_file_location("replay_vla_trajectory", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def replay():
    return load_module()


def test_ego_to_world_identity_pose(replay):
    pose = {"x": 10.0, "y": -3.0, "yaw_deg": 0.0}
    world = replay.ego_to_world([(0.0, 5.0)], pose)
    # yaw=0: forward is +x, right is -y (CARLA world axes)
    assert world[0] == pytest.approx((15.0, -3.0))


def test_ego_to_world_right_is_negative_y_at_zero_yaw(replay):
    pose = {"x": 0.0, "y": 0.0, "yaw_deg": 0.0}
    world = replay.ego_to_world([(1.0, 0.0)], pose)
    assert world[0] == pytest.approx((0.0, -1.0))


def test_ego_to_world_rotates_with_yaw(replay):
    pose = {"x": 0.0, "y": 0.0, "yaw_deg": 90.0}
    forward = replay.ego_to_world([(0.0, 1.0)], pose)[0]
    right = replay.ego_to_world([(1.0, 0.0)], pose)[0]
    assert forward == pytest.approx((0.0, 1.0), abs=1e-9)
    assert right == pytest.approx((1.0, 0.0), abs=1e-9)


def test_lookahead_picks_first_point_beyond_distance(replay):
    path = [(0.0, 0.0), (0.0, 3.0), (0.0, 8.0)]
    assert replay.lookahead_target(path, (0.0, 0.0), 5.0) == (0.0, 8.0)


def test_lookahead_falls_back_to_last_point(replay):
    path = [(0.0, 0.0), (0.0, 3.0)]
    assert replay.lookahead_target(path, (0.0, 0.0), 50.0) == (0.0, 3.0)
