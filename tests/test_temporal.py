"""多帧 A：关联、滤波、恢复规则与结构化 CLI 重放。"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.agent.inference import action_to_dict
from campus_vla.config import CAMERA_FOV, CAMERA_HEIGHT, CAMERA_WIDTH, CAMERA_Z
from campus_vla.perception.camera import PinholeCamera
from campus_vla.perception.measurement import DetectionMeasurement
from campus_vla.perception.yolo import Detection
from campus_vla.temporal.rule import TemporalRule
from campus_vla.temporal.tracking import MultiObjectTracker
from campus_vla.vla.base import Observation
from campus_vla.vla.registry import available, build


def _measurement(
    distance: float,
    lateral: float = 0.0,
    class_name: str = "car",
    bbox=(300.0, 100.0, 340.0, 200.0),
) -> DetectionMeasurement:
    detection = Detection(
        class_id=2 if class_name == "car" else 0,
        class_name=class_name,
        confidence=0.9,
        x1=float(bbox[0]),
        y1=float(bbox[1]),
        x2=float(bbox[2]),
        y2=float(bbox[3]),
    )
    return DetectionMeasurement(
        detection=detection,
        raw_distance_m=distance,
        raw_lateral_m=lateral,
        distance_m=distance,
        lateral_m=lateral,
        in_corridor=abs(lateral) <= 1.75,
    )


def test_two_targets_keep_stable_ids_and_one_to_one_association() -> None:
    tracker = MultiObjectTracker(max_gate_m=2.0)
    first = tracker.update(1.0, [
        _measurement(10.0, bbox=(300, 100, 340, 200)),
        _measurement(6.0, lateral=3.0, bbox=(450, 100, 490, 200)),
    ])
    second = tracker.update(1.1, [
        _measurement(9.8, bbox=(302, 100, 342, 200)),
        _measurement(6.2, lateral=3.0, bbox=(452, 100, 492, 200)),
    ])
    by_distance = {track.last_measurement.raw_distance_m: track.track_id for track in second}
    assert by_distance[9.8] == first[0].track_id
    assert by_distance[6.2] == first[1].track_id
    assert len({track.track_id for track in second}) == 2


def test_missing_target_reacquires_same_track() -> None:
    tracker = MultiObjectTracker()
    track_id = tracker.update(1.0, [_measurement(10.0)])[0].track_id
    assert tracker.update(1.1, [_measurement(9.9)])[0].confirmed
    missing = tracker.update(1.2, [])[0]
    assert not missing.observed_now and missing.misses == 1
    recovered = tracker.update(1.3, [_measurement(9.8)])[0]
    assert recovered.track_id == track_id
    assert recovered.hits == 3 and recovered.misses == 0
    assert recovered.consecutive_hits == 1 and not recovered.confirmed


def test_short_window_median_rejects_single_distance_spike() -> None:
    """位置在关联上限内的单帧距离尖峰由短窗中位数压住。"""
    tracker = MultiObjectTracker(filter_window=3, max_gate_m=1.0)
    tracker.update(1.0, [_measurement(10.0)])
    tracker.update(2.0, [_measurement(10.0)])
    track = tracker.update(3.0, [_measurement(13.0)])[0]
    assert track.filtered_distance_m == pytest.approx(10.0)
    assert track.last_measurement.raw_distance_m == pytest.approx(13.0)
    assert len(track.history) == 3


def test_position_cap_prevents_iou_from_bridging_an_18m_jump() -> None:
    """高 IoU 不能越过位置硬上限把十几米外的框并进同一 Track。

    只按「位置超门限且 IoU 低才拒绝」时，一个与旧框几乎重合的大框测出 18 m
    也会被合并，短窗中位数随即被两个目标污染。
    """
    tracker = MultiObjectTracker(max_gate_m=1.0, association_speed_cap_mps=15.0)
    first_id = tracker.update(1.0, [_measurement(10.0)])[0].track_id
    tracks = tracker.update(1.1, [_measurement(28.0)])   # 位置差 18 m，IoU 仍为 1
    assert [track.track_id for track in tracks] == [first_id, 2]
    assert tracks[0].last_measurement.raw_distance_m == pytest.approx(10.0)
    assert tracks[1].last_measurement.raw_distance_m == pytest.approx(28.0)


def test_association_limit_grows_with_observation_gap() -> None:
    """同一个位移在间隔更长时允许关联：上限随时间间隔放大，不是固定常数。"""
    tracker = MultiObjectTracker(max_gate_m=1.0, association_speed_cap_mps=15.0)
    tracker.update(1.0, [_measurement(10.0)])
    tight = tracker.update(1.1, [_measurement(20.0)])     # 上限 2.5 m → 新 Track
    assert len(tight) == 2
    tracker.reset()
    tracker.update(1.0, [_measurement(10.0)])
    loose = tracker.update(2.0, [_measurement(20.0)])     # 上限 16 m → 同一 Track
    assert len(loose) == 1 and loose[0].track_id == 1


def test_track_expiry_uses_simulation_time_not_update_count() -> None:
    tracker = MultiObjectTracker(max_missing_s=0.5)
    tracker.update(1.0, [_measurement(10.0)])
    assert len(tracker.update(1.1, [])) == 1
    assert tracker.update(1.51, []) == []


def test_tracker_reset_prevents_cross_run_leakage() -> None:
    tracker = MultiObjectTracker()
    tracker.update(1.0, [_measurement(10.0)])
    tracker.reset()
    tracks = tracker.update(20.0, [_measurement(8.0)])
    assert len(tracks) == 1 and tracks[0].track_id == 1
    assert tracks[0].hits == 1


def test_tracker_rejects_repeated_or_decreasing_time() -> None:
    tracker = MultiObjectTracker()
    tracker.update(1.0, [_measurement(10.0)])
    with pytest.raises(ValueError):
        tracker.update(1.0, [_measurement(10.0)])
    with pytest.raises(ValueError):
        tracker.update(0.9, [_measurement(10.0)])


def test_near_loss_stays_safe_but_observed_off_lane_track_recovers() -> None:
    rule = TemporalRule(far_missing_s=0.2, near_missing_s=10.0)
    # 连续两帧命中才建立确认；单帧目标丢失后不进入保持（见 established 语义）。
    first = None
    for timestamp in (1.0, 1.05):
        first = rule.decide(timestamp, [_measurement(5.0)], speed_mps=2.0)
    assert first is not None
    track_id = first.meta["selected_track_id"]
    assert track_id is not None and first.meta["selected_track_observed"]
    assert first.meta["selected_track_established"] is True

    missing = rule.decide(1.1, [], speed_mps=0.0)
    assert missing.intent == "STOP"
    assert missing.meta["selection_source"] == "missing_near_track"
    assert missing.meta["selected_track_id"] == track_id
    assert missing.meta["near_loss_guard"] is True

    off_lane = rule.decide(1.15, [_measurement(5.0, lateral=3.0)], speed_mps=0.0)
    assert off_lane.meta["selected_track_id"] is None
    assert off_lane.meta["perception_distance_m"] is None
    assert off_lane.meta["near_loss_guard"] is False
    assert off_lane.intent == "CRUISE"
    still_off_lane = rule.decide(1.2, [], speed_mps=0.0)
    assert still_off_lane.meta["selected_track_id"] is None


def test_single_frame_ghost_does_not_hold_near_brake_after_it_disappears() -> None:
    """从未确认过的 Track 消失后不能继续锁住近场制动。"""
    rule = TemporalRule(far_missing_s=0.2, near_missing_s=10.0)
    for timestamp in (1.0, 1.05):
        rule.decide(timestamp, [_measurement(10.0)], speed_mps=2.0)
    ghost = rule.decide(1.10, [_measurement(2.0)], speed_mps=2.0)
    assert ghost.meta["selected_track_established"] is False
    cleared = rule.decide(1.15, [], speed_mps=1.0)
    assert cleared.meta["selection_source"] == "missing_far_track"
    assert cleared.meta["perception_distance_m"] == pytest.approx(10.0)
    assert cleared.intent != "STOP"


def test_far_missing_track_stops_authorizing_brake_after_its_time_limit() -> None:
    rule = TemporalRule(far_missing_s=0.2, near_missing_s=10.0)
    rule.decide(1.0, [_measurement(12.0)], speed_mps=2.0)
    action = rule.decide(2.0, [], speed_mps=2.0)
    assert action.meta["selected_track_id"] is None
    assert action.meta["perception_distance_m"] is None
    assert action.intent == "CRUISE"


def test_single_frame_near_spike_does_not_trigger_stop() -> None:
    """单帧测距突降必须被拒绝，否则幽灵刹车会污染误停指标。

    位置硬上限让这个 8 m 突降变成一条新 Track，而新 Track 未达连续命中，
    因此允许重刹但不允许满刹；下一帧目标回到原位时仍是原 Track 在管。
    """
    rule = TemporalRule(max_step_m=4.0)
    first_id = None
    for timestamp in (1.0, 1.05, 1.10):
        first_id = rule.decide(timestamp, [_measurement(10.0)], speed_mps=4.0).meta[
            "selected_track_id"
        ]
    spike = rule.decide(1.15, [_measurement(2.0)], speed_mps=4.0)
    assert spike.meta["selected_track_id"] != first_id
    assert spike.meta["stop_suppressed_unconfirmed"] is True
    assert spike.intent != "STOP"
    recovered = rule.decide(1.20, [_measurement(10.0)], speed_mps=4.0)
    assert recovered.meta["selected_track_id"] == first_id
    assert recovered.meta["perception_distance_m"] == pytest.approx(10.0)
    assert recovered.intent != "STOP"


def test_persistent_near_jump_is_accepted_on_second_frame() -> None:
    """真实逼近连续两帧变近：第二帧确认后正常满刹，确认门控只推迟一帧。"""
    rule = TemporalRule(max_step_m=4.0)
    for timestamp in (1.0, 1.05, 1.10):
        rule.decide(timestamp, [_measurement(10.0)], speed_mps=4.0)
    first = rule.decide(1.15, [_measurement(2.0)], speed_mps=4.0)
    assert first.meta["stop_suppressed_unconfirmed"] is True and first.intent != "STOP"
    assert first.brake == pytest.approx(rule.controller.max_brake)
    second = rule.decide(1.20, [_measurement(2.0)], speed_mps=4.0)
    assert second.meta["selected_track_confirmed"] is True
    assert second.meta["stop_suppressed_unconfirmed"] is False
    assert second.meta["perception_distance_m"] == pytest.approx(2.0)
    assert second.intent == "STOP"


def test_gradual_approach_is_not_rejected() -> None:
    """匀速逼近每帧变化小于门限，不得被跳变门限误伤。"""
    rule = TemporalRule(max_step_m=4.0)
    rejected = []
    for index, distance in enumerate((12.0, 10.8, 9.6, 8.4, 7.2, 6.0)):
        action = rule.decide(1.0 + index * 0.05, [_measurement(distance)], speed_mps=4.0)
        rejected.append(bool(action.meta["near_jump_rejected"]))
        assert action.meta["perception_distance_m"] == pytest.approx(distance)
    assert not any(rejected)


def test_timestamp_rewind_resets_tracks_instead_of_failing_every_frame() -> None:
    """环境重载后仿真时间回到 0，应自动重置，而不是此后每帧都抛错。"""
    rule = TemporalRule()
    rule.decide(9.0, [_measurement(10.0)], speed_mps=2.0)
    action = rule.decide(0.5, [_measurement(8.0)], speed_mps=2.0)
    assert action.meta["time_rewound"] is True
    assert action.meta["selected_track_id"] == 1
    assert action.meta["perception_distance_m"] == pytest.approx(8.0)
    assert rule.decide(0.55, [_measurement(7.9)], speed_mps=2.0).meta["time_rewound"] is False


def test_describe_covers_every_parameter_that_changes_decisions() -> None:
    """run meta 依赖 describe()，缺一个参数重放就无法判断是否同配置。"""
    described = TemporalRule().describe()
    assert set(described) == {
        "corridor_half_width_m",
        "filter_window",
        "max_gate_m",
        "far_missing_s",
        "near_missing_s",
        "near_field_distance_m",
        "max_step_m",
        "association_speed_cap_mps",
        "min_consecutive_hits",
        "require_confirmed_for_stop",
        "near_recheck_s",
        "near_recheck_speed_mps",
        "prediction",
    }


def test_invalid_step_limit_is_rejected() -> None:
    with pytest.raises(ValueError):
        TemporalRule(max_step_m=0.0)


def test_temporal_adapter_exposes_config_for_run_meta() -> None:
    with patch("campus_vla.vla.rule_yolo.YoloDetector", return_value=object()):
        adapter = build("yolo_temporal_rule", filter_window=5, max_step_m=2.5)
    config = adapter.describe()
    assert config["temporal"]["filter_window"] == 5
    assert config["temporal"]["max_step_m"] == 2.5
    assert config["conf"] == 0.25


def test_temporal_adapter_is_registered_and_emits_full_track_metadata() -> None:
    assert "yolo_temporal_rule" in available()
    camera = PinholeCamera(
        width=CAMERA_WIDTH,
        height=CAMERA_HEIGHT,
        fov_deg=CAMERA_FOV,
        height_m=CAMERA_Z,
    )
    detection = _measurement(5.0).detection
    detection = Detection(
        class_id=detection.class_id,
        class_name=detection.class_name,
        confidence=detection.confidence,
        x1=detection.x1,
        y1=detection.y1,
        x2=detection.x2,
        y2=camera.bottom_for_distance(5.0),
    )

    class FakeDetector:
        def __init__(self) -> None:
            self.calls = 0

        def detect(self, frame):
            self.calls += 1
            return [] if self.calls == 1 else [detection]

    with patch("campus_vla.vla.rule_yolo.YoloDetector", return_value=FakeDetector()):
        adapter = build("yolo_temporal_rule")
        adapter.reset("test")
        obs = Observation(
            timestamp=1.0,
            frame=np.zeros((CAMERA_HEIGHT, CAMERA_WIDTH, 3), dtype=np.uint8),
            speed_mps=2.0,
            instruction="test",
        )
        action = adapter.act(obs)
    assert action.meta["selected_track_id"] == 1
    assert len(action.meta["tracks"]) == 1
    assert len(action.meta["measurements"]) == 1
    assert action.meta["perception"].endswith("+temporal")


def test_near_loss_releases_into_low_speed_recheck_after_standstill() -> None:
    """近场丢失不能无限期满刹：停稳并保持到阈值后转入低速复查。"""
    rule = TemporalRule(near_recheck_s=0.5, near_recheck_speed_mps=1.0)
    for timestamp in (1.0, 1.05):
        rule.decide(timestamp, [_measurement(3.0)], speed_mps=3.0)
    held = rule.decide(1.1, [], speed_mps=1.0)
    assert held.intent == "STOP" and held.meta["near_recheck"] is False
    assert held.meta["selection_source"] == "missing_near_track"

    # 车已停稳、丢失持续超过 near_recheck_s → 放开 1.2 m 钳制
    recheck = rule.decide(1.7, [], speed_mps=0.0)
    assert recheck.meta["near_recheck"] is True
    assert recheck.meta["selection_source"] == "missing_near_recheck"
    assert recheck.meta["perception_distance_m"] is None
    assert recheck.intent == "CRUISE"
    # 低速上限：目标速度被压到 1 m/s，不能直接按巡航速度起步
    assert recheck.throttle == pytest.approx((1.0 - 0.0) * rule.controller.gain)
    assert recheck.brake == 0.0

    # 已经放行就锁存，不会因为车动起来（速度回升）又变回满刹
    creeping = rule.decide(1.75, [], speed_mps=0.4)
    assert creeping.meta["near_recheck"] is True and creeping.brake == 0.0

    # 重新观测到目标 → 撤销锁存；再次丢失时重新进入保持
    seen = rule.decide(1.8, [_measurement(2.0)], speed_mps=0.4)
    assert seen.meta["near_recheck"] is False and seen.meta["selected_track_observed"]
    again = rule.decide(1.85, [], speed_mps=0.4)
    assert again.intent == "STOP" and again.meta["near_recheck"] is False


def test_near_recheck_expiry_stops_instead_of_restoring_cruise() -> None:
    """Track 到期不等于目标消失；没有有效复观时不能恢复正常巡航。"""
    rule = TemporalRule(near_missing_s=1.0, near_recheck_s=0.5)
    for timestamp in (1.0, 1.05):
        rule.decide(timestamp, [_measurement(3.0)], speed_mps=3.0)

    recheck = rule.decide(1.7, [], speed_mps=0.0)
    assert recheck.meta["near_recheck"] is True
    assert recheck.meta["near_loss_guard"] is False
    assert recheck.throttle > 0.0

    expired = rule.decide(2.06, [], speed_mps=1.0)
    assert expired.meta["tracks"] == []
    assert expired.meta["near_loss_guard"] is True
    assert expired.meta["near_loss_guard_track_ids"] == [1]
    assert expired.intent == "STOP"
    assert expired.brake == 1.0 and expired.throttle == 0.0

    unrelated = rule.decide(2.11, [_measurement(20.0)], speed_mps=1.0)
    assert unrelated.meta["selected_track_id"] == 2
    assert unrelated.meta["near_loss_guard"] is True
    assert unrelated.intent == "STOP"
    assert unrelated.brake == 1.0 and unrelated.throttle == 0.0

    rule.reset()
    cleared = rule.decide(3.0, [], speed_mps=0.0)
    assert cleared.meta["near_loss_guard"] is False
    assert cleared.intent == "CRUISE"


def test_confirmation_gate_can_be_disabled_for_comparison() -> None:
    """两套口径都要能跑：默认拒绝单帧满刹，关掉门控回到旧行为以便对比。"""
    gated = TemporalRule().decide(1.0, [_measurement(1.5)], speed_mps=4.0)
    assert gated.intent == "BRAKE"
    assert gated.meta["stop_suppressed_unconfirmed"] is True
    ungated = TemporalRule(require_confirmed_for_stop=False).decide(
        1.0, [_measurement(1.5)], speed_mps=4.0
    )
    assert ungated.intent == "STOP"
    assert ungated.meta["stop_suppressed_unconfirmed"] is False


def test_rule_output_saturates_across_most_of_the_brake_zone() -> None:
    """锁定已知限制：刹车区大部分小区间输出完全相同，滤波收益只在阈值附近可见。

    4 m/s 时 5 m 与 12 m 的油门／刹车都是 (0.0, 0.6)：三档规则在刹车区里很快
    就饱和到 ``max_brake``。所以多帧 A 的对照必须专门构造跨越 2.5 m（停车线）
    和 15 m（刹车线）的逼近或闪现场景；否则两组指标几乎必然「无显著差异」，
    而这个结论反映的是控制器分辨力，不是多帧方法本身。
    """
    controller = TemporalRule().controller
    saturated = [controller.decide(distance, 4.0) for distance in (5.0, 8.0, 10.0, 12.0)]
    for action in saturated:
        assert action.intent == "BRAKE"
        assert action.throttle == pytest.approx(0.0)
        assert action.brake == pytest.approx(controller.max_brake)
    # 靠近刹车线上沿才离开饱和区 —— 变化只发生在阈值附近。
    assert controller.decide(14.9, 4.0).brake < controller.max_brake
    assert controller.decide(2.4, 4.0).intent == "STOP"


def test_measurement_from_dict_rejects_incomplete_records() -> None:
    payload = {
        "class_id": 2,
        "class_name": "car",
        "confidence": 0.9,
        "bbox": [300.0, 100.0, 340.0, 200.0],
        "raw_distance_m": 5.0,
        "raw_lateral_m": 0.0,
        "distance_m": 5.0,
        "lateral_m": 0.0,
    }
    restored = DetectionMeasurement.from_dict(payload)
    assert restored.raw_distance_m == pytest.approx(5.0)
    broken = [
        {key: value for key, value in payload.items() if key != "bbox"},
        {**payload, "bbox": [300.0, 100.0]},
        {**payload, "raw_distance_m": "far"},
        {**payload, "distance_m": float("nan")},
    ]
    for record in broken:
        with pytest.raises(ValueError):
            DetectionMeasurement.from_dict(record)


def test_temporal_recorder_to_cli_replay_roundtrip(tmp_path: Path) -> None:
    """真实链路证据：Recorder 落盘 → 结构化 CLI 重放 → 动作逐条一致、配置校验通过。"""
    from types import SimpleNamespace

    from campus_vla.agent.loop import AgentLoop
    from campus_vla.recorder import Recorder

    camera = PinholeCamera(
        width=CAMERA_WIDTH, height=CAMERA_HEIGHT, fov_deg=CAMERA_FOV, height_m=CAMERA_Z
    )
    base = _measurement(8.0).detection
    detection = Detection(
        class_id=base.class_id,
        class_name=base.class_name,
        confidence=base.confidence,
        x1=base.x1,
        y1=base.y1,
        x2=base.x2,
        y2=camera.bottom_for_distance(8.0),
    )

    class FakeDetector:
        def detect(self, frame):
            return [detection]

    class FakeEnv:
        camera_height_m = CAMERA_Z
        camera_pitch_deg = -19.0

        def __init__(self) -> None:
            self.world_time = 0.0
            self.progress_m = 0.0

        def tick(self, action):
            self.world_time += 0.05
            self.progress_m += action.throttle * 0.1
            return SimpleNamespace(
                timestamp=self.world_time,
                frame=np.zeros((CAMERA_HEIGHT, CAMERA_WIDTH, 3), dtype=np.uint8),
                speed_mps=2.0,
                truth_distance_m=8.0,
                truth_target="vehicle.test",
                truth_in_corridor=True,
                collision=False,
                progress_m=self.progress_m,
            )

    with patch("campus_vla.vla.rule_yolo.YoloDetector", return_value=FakeDetector()):
        adapter = build("yolo_temporal_rule")
        with Recorder(
            run_id="temporal-source",
            out_root=tmp_path,
            scenario="straight_static",
            meta={"adapter": "yolo_temporal_rule", "adapter_config": adapter.describe()},
            image_every_n=1000,
        ) as recorder:
            stats = AgentLoop(FakeEnv(), adapter, recorder=recorder).run(0.3)
            run_dir = recorder.dir

    assert stats["inference_submitted"] > 0
    frames = [
        json.loads(line)
        for line in (run_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert any(frame["tracks"] for frame in frames), "逐帧记录应带 Track 时间线"
    assert any(frame["history_length"] for frame in frames), "适配器应消费观测历史"

    output = tmp_path / "temporal-replayed"
    completed = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "replay_temporal.py"), str(run_dir),
         "--output", str(output)],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
        timeout=60,
    )
    summary = json.loads((output / "summary.json").read_text(encoding="utf-8"))
    assert summary["status"] == "completed"
    assert summary["source_config_verified"] is True
    assert summary["compared_original_actions"] > 0
    assert summary["matched_original_actions"] == summary["compared_original_actions"]
    assert (
        summary["skipped_missing_measurements"] + summary["replayed_inputs"]
        == stats["inference_submitted"]
    )
    assert "时序重放产物" in completed.stdout


def test_structured_temporal_cli_replay_is_deterministic_without_images(tmp_path: Path) -> None:
    run_dir = tmp_path / "source"
    run_dir.mkdir()
    (run_dir / "meta.json").write_text(json.dumps({"code_commit": "test"}), encoding="utf-8")
    rule = TemporalRule()
    records = []
    for timestamp, distance in ((1.0, 5.0), (1.1, 4.8)):
        inference_id = f"inf-{len(records) // 2 + 1:06d}"
        observation_id = f"obs-{len(records) // 2 + 1:06d}"
        measurement = _measurement(distance)
        action = rule.decide(timestamp, [measurement], speed_mps=2.0)
        records.append({
            "event": "submitted",
            "inference_id": inference_id,
            "observation_id": observation_id,
            "observation": {
                "timestamp": timestamp,
                "speed_mps": 2.0,
                "image_file": None,
            },
        })
        records.append({
            "event": "completed",
            "inference_id": inference_id,
            "validated_action": action_to_dict(action),
        })
    (run_dir / "inferences.jsonl").write_text(
        "\n".join(json.dumps(record) for record in records) + "\n",
        encoding="utf-8",
    )
    output = tmp_path / "replayed"
    completed = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "replay_temporal.py"), str(run_dir),
         "--output", str(output)],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
        timeout=30,
    )
    summary = json.loads((output / "summary.json").read_text(encoding="utf-8"))
    rows = [json.loads(line) for line in (output / "actions.jsonl").read_text(encoding="utf-8").splitlines()]
    assert summary["input_mode"] == "structured_measurements"
    assert summary["status"] == "completed"
    assert summary["replayed_inputs"] == 2
    assert summary["matched_original_actions"] == 2
    assert summary["physical_simulation"] is False
    assert rows[0]["action"]["meta"]["selected_track_id"] == 1
    assert rows[1]["action"]["meta"]["selected_track_id"] == 1
    assert "时序重放产物" in completed.stdout


def test_temporal_replay_persists_why_it_stopped_halfway(tmp_path: Path) -> None:
    """中途异常必须留下 failed summary 和 partial 文件，不能只剩半截 actions.jsonl。"""
    run_dir = tmp_path / "broken"
    run_dir.mkdir()
    rule = TemporalRule()
    rows = []
    for index, (distance, broken) in enumerate(((5.0, False), (4.8, True)), start=1):
        measurement = _measurement(distance).as_dict()
        if broken:
            measurement.pop("bbox")   # 记录损坏：反序列化必须报错
        action = rule.decide(1.0 + (index - 1) * 0.1, [_measurement(distance)], speed_mps=2.0)
        payload = action_to_dict(action)
        payload["meta"]["measurements"] = [measurement]
        rows.append({
            "event": "submitted",
            "inference_id": f"inf-{index:06d}",
            "observation_id": f"obs-{index:06d}",
            "observation": {"timestamp": 1.0 + (index - 1) * 0.1, "speed_mps": 2.0},
        })
        rows.append({
            "event": "completed",
            "inference_id": f"inf-{index:06d}",
            "validated_action": payload,
        })
    (run_dir / "inferences.jsonl").write_text(
        "\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8"
    )
    output = tmp_path / "partial"
    failed = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "replay_temporal.py"), str(run_dir),
         "--output", str(output)],
        cwd=ROOT,
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert failed.returncode != 0
    summary = json.loads((output / "summary.json").read_text(encoding="utf-8"))
    assert summary["status"] == "failed"
    assert "bbox" in summary["error"]
    assert summary["compared_original_actions"] == 1
    assert (output / "actions.partial.jsonl").exists()
    assert not (output / "actions.jsonl").exists()
