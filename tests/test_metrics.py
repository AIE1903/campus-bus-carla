"""指标单测：手算一个期望值再断言。没有测试的指标不可信。

不需要 CARLA、不需要 GPU、不需要图像。
"""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.metrics import check_expectations, compute_metrics, compute_route_metrics

#: 一条完整的「巡航 → 减速 → 停车」序列，每帧 0.1 s
#: (时刻, 状态, 真值距离)
STOP_SEQUENCE = [
    (0.0, "CRUISE", 16.0),
    (0.1, "CRUISE", 15.0),
    (0.2, "CRUISE", 14.0),
    (0.3, "BRAKE", 13.0),
    (0.4, "BRAKE", 10.0),
    (0.5, "BRAKE", 6.0),
    (0.6, "STOP", 5.0),
    (0.7, "STOP", 5.0),
    (0.8, "STOP", 5.0),
    (0.9, "STOP", 5.0),
    (1.0, "STOP", 5.0),
]


def _rec(ts, state, distance, *, collision=False, in_lane=True):
    """造一条与 recorder 落盘格式一致的记录。"""
    return {
        "frame_timestamp": ts,
        "cmd_timestamp": ts,
        "state": state,
        "obstacle": distance is not None,
        "in_lane": in_lane,
        "nearest_distance_m": distance,
        "speed_mps": 0.0,
        "collision": collision,
    }


def _records(sequence=STOP_SEQUENCE):
    return [_rec(*row) for row in sequence]


# ---------------------------------------------------------------- 核心指标

def test_stop_sequence_metrics():
    m = compute_metrics(_records())

    assert m["stop_distance_m"] == 5.0
    # 0.1 s 首次构成危险（≤15 m）→ 0.3 s 首次刹车 = 200 ms
    assert m["brake_latency_ms"] == 200.0
    assert m["false_stop_count"] == 0
    assert m["collision"] is False
    assert m["frame_count"] == len(STOP_SEQUENCE)


def test_first_brake_distance_is_distance_at_brake_frame():
    m = compute_metrics(_records())
    assert m["brake_onset_distance_m"] == 13.0
    assert m["hazard_onset_distance_m"] == 15.0


def test_false_stop_is_counted():
    """全程无危险却进 STOP —— 必须被计成误停。"""
    sequence = [
        (0.0, "CRUISE", None),
        (0.1, "STOP", None),
        (0.2, "STOP", None),
        (0.3, "CRUISE", None),
    ]
    m = compute_metrics([_rec(*row) for row in sequence])
    assert m["false_stop_count"] == 1
    assert m["stop_episode_count"] == 1


def test_off_lane_obstacle_is_not_a_hazard():
    """障碍物在车道外时不算危险，此时的停车属于误停。"""
    sequence = [
        (0.0, "CRUISE", 10.0),
        (0.1, "STOP", 10.0),
        (0.2, "STOP", 10.0),
    ]
    records = [_rec(ts, state, dist, in_lane=False) for ts, state, dist in sequence]
    assert compute_metrics(records)["false_stop_count"] == 1


def test_stop_after_pedestrian_left_is_not_a_false_stop():
    """行人横穿：刹车时人在走廊内，等车停稳人已经走出走廊。

    这类「因真实危险而停、但停住那一帧危险已消失」的停车不该算误停。
    回归测试：`pedestrian_crossing` 曾因此被判 1 次误停。
    """
    sequence = [
        (0.0, "CRUISE", 12.0, True),
        (0.1, "BRAKE", 8.0, True),
        (0.2, "BRAKE", 5.5, True),
        (0.3, "STOP", 3.4, False),   # 停稳时人已走过
        (0.4, "STOP", 3.4, False),
        (0.5, "STOP", 3.4, False),
    ]
    records = [_rec(ts, st, d, in_lane=il) for ts, st, d, il in sequence]
    m = compute_metrics(records)
    assert m["false_stop_count"] == 0
    assert m["stop_episode_count"] == 1


def test_stop_long_after_hazard_is_still_a_false_stop():
    """危险早就消失、很久之后才停 —— 仍然算误停。

    回看窗口是有限的（5 s），不能把「路上空了半天才无故停车」洗白。
    """
    sequence = [
        (0.0, "CRUISE", 12.0, True),    # 有危险
        (3.0, "CRUISE", 30.0, False),   # 危险早已离开
        (8.0, "STOP", 40.0, False),     # 8 s 后无故停车
        (8.1, "STOP", 40.0, False),
    ]
    records = [_rec(ts, st, d, in_lane=il) for ts, st, d, il in sequence]
    assert compute_metrics(records)["false_stop_count"] == 1


def test_collision_from_event_field():
    records = _records() + [_rec(1.1, "STOP", 0.4, collision=True)]
    m = compute_metrics(records)
    assert m["collision"] is True
    assert m["collision_source"] == "carla_event"


def test_ground_truth_source_is_reported():
    """nearest_distance_m 是 CARLA 真值 → ground_truth；只有退化到 distance_m 才算感知估计。"""
    assert compute_metrics(_records())["data_source"] == "ground_truth"

    records = _records()
    for rec in records:                       # 去掉真值字段，退化成感知估计值
        rec["distance_m"] = rec.pop("nearest_distance_m")
    assert compute_metrics(records)["data_source"] == "perception_estimated"


def test_empty_records_raise():
    with pytest.raises(ValueError):
        compute_metrics([])


def test_unknown_protection_policy_raises():
    with pytest.raises(ValueError):
        compute_metrics(_records(), protection_policy="weighted")


# ---------------------------------------------------------------- 保护介入口径

def _with_sources(records, sources):
    for record, source in zip(records, sources):
        if source is not None:
            record["action_source"] = source
    return records


def test_protection_stop_is_excluded_and_reported_separately():
    """watchdog 刹停不是「感知误停」，默认口径下剔除并单列。"""
    sequence = [
        (0.0, "CRUISE", None),
        (0.1, "STOP", None),
        (0.2, "STOP", None),
        (0.3, "CRUISE", None),
    ]
    records = _with_sources(
        [_rec(*row) for row in sequence],
        [None, "watchdog", "watchdog", None],
    )
    excluded = compute_metrics(records)
    assert excluded["protection_policy"] == "exclude"
    assert excluded["protection_stop_count"] == 1
    assert excluded["protection_frame_count"] == 2
    assert excluded["protection_frame_ratio"] == pytest.approx(0.5)
    assert excluded["protection_action_sources"] == {"watchdog": 2}
    assert excluded["false_stop_count"] == 0          # 不再算感知误停
    assert excluded["stop_episode_count"] == 1        # 原始停车段仍如实保留

    counted = compute_metrics(records, protection_policy="count")
    assert counted["false_stop_count"] == 1           # 旧口径：当成普通停车
    assert counted["protection_stop_count"] == 1      # 仍然单列


def test_protection_brake_does_not_define_brake_latency():
    """保护层先踩的刹车不能算成「感知反应快」。"""
    sequence = [
        (0.0, "CRUISE", None),
        (0.1, "STOP", None),        # watchdog
        (0.2, "CRUISE", None),
        (0.3, "CRUISE", 14.0),      # 危险起点
        (0.4, "BRAKE", 12.0),       # 真实制动
    ]
    records = _with_sources(
        [_rec(*row) for row in sequence],
        [None, "watchdog", None, None, None],
    )
    excluded = compute_metrics(records)
    assert excluded["brake_latency_ms"] == pytest.approx(100.0)
    counted = compute_metrics(records, protection_policy="count")
    assert counted["brake_latency_ms"] is None        # 保护制动早于危险起点，算不出延迟


def test_unconfirmed_stop_frames_are_counted():
    """单帧闪现授权的满刹帧数要能被评估层看到。"""
    records = [
        _rec(0.0, "STOP", 3.0),
        _rec(0.1, "STOP", 3.0),
    ]
    records[0]["selected_track_established"] = False
    records[1]["selected_track_established"] = True
    assert compute_metrics(records)["unconfirmed_stop_frames"] == 1


def test_observation_age_is_reported():
    records = _records()
    records[0]["observation_age_ms"] = 40.0
    records[1]["observation_age_ms"] = 120.0
    m = compute_metrics(records)
    assert m["observation_age_ms_max"] == 120.0
    assert m["observation_age_ms_mean"] == pytest.approx(80.0)


# ---------------------------------------------------------------- 期望校验

def test_expectations_pass_for_bundled_scenario():
    yaml = pytest.importorskip("yaml")  # noqa: F841  仅在装了 PyYAML 时跑

    from campus_vla.scenarios import load

    scenario = load("straight_static")
    checks = check_expectations(compute_metrics(_records()), scenario["expect"])

    assert checks, "应当读到 straight_static.yaml 的 expect"
    assert all(c["ok"] for c in checks), checks


def test_unknown_expect_key_is_skipped():
    checks = check_expectations({"collision": False}, {"no_such_key": 1})
    assert len(checks) == 1 and checks[0]["ok"] is True


def test_range_expectation_fails_when_out_of_range():
    checks = check_expectations({"stopping_clearance_m": 99.0}, {"stopping_clearance_m": [0, 5]})
    assert checks[0]["ok"] is False


def test_stopping_clearance_and_stop_distance_are_same_value():
    """两个名字指向同一个量：新名对 proposal，旧名兼容老场景 yaml。"""
    m = compute_metrics(_records())
    assert m["stopping_clearance_m"] == m["stop_distance_m"] == 5.0


def test_task_completion_requires_route_length():
    """不给 route_length 就不算完成率，避免凭空判分。"""
    m = compute_metrics(_records())
    assert m["completed"] is None and m["completion_ratio"] is None


def test_task_completion_reaches_route_end():
    records = []
    for i in range(11):
        rec = _rec(i * 0.1, "CRUISE", None)
        rec["truth_progress_m"] = i * 12.0        # 0 → 120 m
        records.append(rec)
    m = compute_metrics(records, route_length_m=120.0)
    assert m["completed"] is True
    assert m["completion_ratio"] == 1.0
    assert m["completion_time_s"] == 1.0


def test_task_completion_stopped_short():
    records = []
    for i in range(11):
        rec = _rec(i * 0.1, "CRUISE", None)
        rec["truth_progress_m"] = i * 5.0         # 只走了 50 m
        rec["truth_speed_mps"] = 0.0 if i > 5 else 4.0
        records.append(rec)
    m = compute_metrics(records, route_length_m=120.0)
    assert m["completed"] is False
    assert m["completion_reason"] == "stopped"


def test_route_metrics_use_actual_lateral_goal_and_dwell_fields():
    records = [
        {
            "frame_timestamp": index * 0.1,
            "route_state": state,
            "mission_state": "SUCCEEDED" if index == 4 else "EXECUTING",
            "route_leg_index": 1 if index == 4 else 0,
            "route_target": "route:straight" if index == 4 else "station:gate",
            "route_dwell_left_s": 0.0,
            "skill_station_id": "gate" if index == 3 else None,
            "goal_distance_m": 0.4 if index == 4 else (1.2 if index == 3 else 10.0),
            "station_remaining_m": 1.0 if index == 3 else None,
            "lateral_m": lateral,
            "follower_config_version": "pure-pursuit-v2",
        }
        for index, (state, lateral) in enumerate([
            ("driving", 0.0),
            ("driving", 3.0),
            ("driving", 4.0),
            ("dwelling", 0.0),
            ("done", 0.0),
        ])
    ]
    result = compute_route_metrics(records)
    assert result["route_lateral_rms_m"] == pytest.approx(2.236, abs=0.001)
    assert result["route_lateral_p95_abs_m"] == 4.0
    assert result["route_lateral_max_abs_m"] == 4.0
    assert result["route_station_arrival_count"] == 1
    assert result["route_station_arrivals"][0]["goal_distance_m"] == 1.2
    assert result["route_final_goal_error_m"] == 0.4
    assert result["route_dwell_frames"] == 1
    assert result["route_leg_count"] == 2
    assert result["route_mission_succeeded"] is True
    assert result["route_follower_versions"] == ["pure-pursuit-v2"]
