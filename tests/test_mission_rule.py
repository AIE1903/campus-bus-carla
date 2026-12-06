"""任务速度约束的纯函数行为。"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission.rule import MissionRule  # noqa: E402


def test_far_remaining_cruises() -> None:
    action = MissionRule().action(100.0, 0.0)
    assert action.throttle > 0.0
    assert action.brake == 0.0
    assert action.intent == "CRUISE"
    assert action.steer == 0.0


def test_near_remaining_brakes() -> None:
    action = MissionRule().action(3.0, 5.0)
    assert action.brake > 0.0
    assert action.throttle == 0.0
    assert action.intent == "BRAKE"


@pytest.mark.parametrize("remaining", [0.0, -0.1, -50.0])
def test_at_or_past_target_forces_stop(remaining: float) -> None:
    action = MissionRule().action(remaining, 1.0)
    assert action.brake == 1.0
    assert action.throttle == 0.0
    assert action.intent == "STOP"


def test_invalid_rule_config_rejected() -> None:
    with pytest.raises(ValueError):
        MissionRule(cruise_speed_mps=0.0)
    with pytest.raises(ValueError):
        MissionRule(decel_mps2=-1.0)
