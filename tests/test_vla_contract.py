"""契约测试：换模型时最先被破坏的就是这些东西。

这几条测试存在的意义：任何新适配器都必须满足同样的形状，
否则「换模型只改一行」就是句空话。
"""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.config import BRAKE_DISTANCE_M, STOP_DISTANCE_M
from campus_vla.vla import Action, Observation, VLAAdapter, available, build


def _obs(distance, speed=0.0):
    return Observation(
        timestamp=0.0,
        frame=np.zeros((8, 8, 3), dtype=np.uint8),
        speed_mps=speed,
        instruction="test",
        extra={"nearest_distance_m": distance},
    )


# ---------------------------------------------------------------- 注册表

def test_mock_is_registered():
    assert "mock" in available()


def test_unknown_adapter_raises():
    with pytest.raises(KeyError):
        build("no_such_model")


def test_built_adapter_satisfies_protocol():
    adapter = build("mock")
    assert isinstance(adapter, VLAAdapter)
    adapter.reset("x")
    assert isinstance(adapter.act(_obs(None)), Action)


def test_latency_hint_is_declared():
    """延迟提示必须存在：调度器靠它决定异步策略。"""
    adapter = build("mock")
    assert isinstance(adapter.latency_hint_s, float)


# ---------------------------------------------------------------- Action

def test_action_is_clamped():
    a = Action(throttle=3.0, brake=-1.0, steer=-9.0).clamped()
    assert a.throttle == 1.0 and a.brake == 0.0 and a.steer == -1.0


def test_action_keeps_intent():
    assert Action(brake=1.0, intent="STOP").clamped().intent == "STOP"


# ---------------------------------------------------------------- mock 行为

def test_mock_stops_when_close():
    """进停车线就 STOP。阈值从 config 取，改参数不用改测试。"""
    assert build("mock").act(_obs(STOP_DISTANCE_M - 0.5)).intent == "STOP"


def test_mock_brakes_between_thresholds():
    """距离在刹车区和停车区之间、且还在动 → 减速。"""
    between = (STOP_DISTANCE_M + BRAKE_DISTANCE_M) / 2.0
    assert build("mock").act(_obs(between, speed=3.0)).intent == "BRAKE"


def test_mock_keeps_creeping_when_stopped_far_away():
    """停住了但还离得远 → 应该继续往前蹭，不能锁死成 STOP。

    回归测试：早先的 hold 规则只看「距离在刹车区 + 速度低」，于是车在离
    障碍物十几米处就判成 STOP 再也不动。现在改成看**目标速度**。
    """
    action = build("mock").act(_obs(10.0, speed=0.0))
    assert action.intent == "BRAKE" and action.throttle > 0.0


def test_mock_holds_stop_near_stop_line():
    """贴到停车线就全力刹停，不再慢慢蹭。"""
    action = build("mock").act(_obs(STOP_DISTANCE_M - 0.2, speed=0.5))
    assert action.intent == "STOP" and action.brake == 1.0
    assert action.throttle == 0.0


def test_mock_keeps_creep_speed_in_brake_zone():
    """刹车区里目标速度有下限，不允许掉到 0（否则重卡推不动、收敛不了）。"""
    action = build("mock").act(_obs(5.5, speed=1.0))
    assert action.intent == "BRAKE"
    # 爬行下限 1.0 m/s，速度已经到 1.0 → 不该继续给油，也不该重刹
    assert action.throttle == pytest.approx(0.0, abs=1e-6)
    assert action.brake == pytest.approx(0.0, abs=1e-6)


def test_mock_cruises_when_clear():
    assert build("mock").act(_obs(None)).intent == "CRUISE"


def test_mock_throttles_up_when_slow():
    """速度低于目标速度时应该给油，不是一直踩刹车。"""
    action = build("mock").act(_obs(None, speed=0.0))
    assert action.throttle > 0.0 and action.brake == 0.0
