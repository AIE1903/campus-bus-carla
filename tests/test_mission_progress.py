"""100 m 技能任务进度的纯 Python 测试：无 CARLA、无渲染。"""

from __future__ import annotations

import math

import pytest

from campus_vla.sim.ego_state import MissionProgress


def test_initial_state_is_zero_progress():
    mission = MissionProgress(target_m=100.0)
    assert mission.target_m == pytest.approx(100.0)
    assert mission.travelled_m == 0.0
    assert mission.remaining_m == pytest.approx(100.0)
    assert mission.progress == 0.0
    assert mission.completed is False
    assert mission.overshoot_m == 0.0


def test_partial_update_reports_progress_and_remaining():
    mission = MissionProgress(target_m=100.0)
    returned = mission.update(30.0)
    assert returned == pytest.approx(30.0)
    assert mission.travelled_m == pytest.approx(30.0)
    assert mission.remaining_m == pytest.approx(70.0)
    assert mission.progress == pytest.approx(0.3)
    assert mission.completed is False


def test_exact_target_completes_with_zero_remaining():
    mission = MissionProgress(target_m=100.0)
    mission.update(40.0)
    mission.update(100.0)
    assert mission.travelled_m == pytest.approx(100.0)
    assert mission.remaining_m == 0.0
    assert mission.progress == 1.0
    assert mission.completed is True
    assert mission.overshoot_m == 0.0


def test_overshoot_is_recorded_and_progress_is_clamped():
    mission = MissionProgress(target_m=100.0)
    mission.update(112.5)
    assert mission.travelled_m == pytest.approx(112.5)
    assert mission.remaining_m == 0.0
    assert mission.progress == 1.0
    assert mission.completed is True
    assert mission.overshoot_m == pytest.approx(12.5)


def test_repeated_update_is_idempotent():
    mission = MissionProgress(target_m=100.0)
    mission.update(50.0)
    mission.update(50.0)
    mission.update(50.0)
    assert mission.travelled_m == pytest.approx(50.0)
    assert mission.progress == pytest.approx(0.5)


def test_rewind_does_not_undo_progress():
    """传感器抖动／回退不能把已完成的进度撤回。"""
    mission = MissionProgress(target_m=100.0)
    mission.update(80.0)
    mission.update(20.0)
    assert mission.travelled_m == pytest.approx(80.0)
    assert mission.remaining_m == pytest.approx(20.0)
    mission.update(105.0)
    mission.update(99.0)
    assert mission.travelled_m == pytest.approx(105.0)
    assert mission.completed is True
    assert mission.progress == 1.0


def test_update_zero_is_allowed_and_does_nothing():
    mission = MissionProgress(target_m=10.0)
    assert mission.update(0.0) == 0.0
    assert mission.completed is False


@pytest.mark.parametrize("bad", [-1.0, -1e-9, float("nan"), float("inf")])
def test_update_rejects_negative_and_non_finite(bad):
    mission = MissionProgress(target_m=100.0)
    with pytest.raises(ValueError):
        mission.update(bad)
    # 非法更新不能污染已有状态
    assert mission.travelled_m == 0.0


@pytest.mark.parametrize("target", [0.0, -1.0, float("nan"), float("inf")])
def test_target_must_be_positive_and_finite(target):
    with pytest.raises(ValueError, match="target_m"):
        MissionProgress(target_m=target)


def test_initial_travelled_must_be_non_negative():
    with pytest.raises(ValueError, match="travelled_m"):
        MissionProgress(target_m=100.0, travelled_m=-0.5)


def test_resume_from_existing_travelled_distance():
    mission = MissionProgress(target_m=100.0, travelled_m=60.0)
    assert mission.progress == pytest.approx(0.6)
    mission.update(70.0)
    assert mission.remaining_m == pytest.approx(30.0)


def test_reset_returns_to_start_but_keeps_target():
    mission = MissionProgress(target_m=100.0)
    mission.update(100.0)
    mission.reset()
    assert mission.target_m == pytest.approx(100.0)
    assert mission.travelled_m == 0.0
    assert mission.completed is False
    assert mission.progress == 0.0


def test_as_dict_matches_properties():
    mission = MissionProgress(target_m=100.0)
    mission.update(120.0)
    payload = mission.as_dict()
    assert payload["target_m"] == pytest.approx(100.0)
    assert payload["travelled_m"] == pytest.approx(120.0)
    assert payload["remaining_m"] == 0.0
    assert payload["progress"] == 1.0
    assert payload["completed"] is True
    assert payload["overshoot_m"] == pytest.approx(20.0)
    assert set(payload) == {
        "target_m",
        "travelled_m",
        "remaining_m",
        "progress",
        "completed",
        "overshoot_m",
    }


def test_fractional_target_and_many_small_updates():
    """100 m 任务是整米数，但状态机不能依赖整数步长。"""
    mission = MissionProgress(target_m=100.0)
    for step in range(1, 201):
        mission.update(step * 0.5)
    assert mission.travelled_m == pytest.approx(100.0)
    assert math.isclose(mission.progress, 1.0)
    assert mission.completed is True
    assert mission.remaining_m == 0.0
