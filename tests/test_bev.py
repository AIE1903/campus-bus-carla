"""C 侧六相机契约、同步、几何、融合与展示测试。"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.bev import (
    CAMERA_LAYOUT,
    CameraFrame,
    CameraSpec,
    EgoPose,
    MultiCameraFrame,
    BevFusionEngine,
    BevRuntime,
    camera_ground_to_vehicle,
    evaluate_bev_result,
    truth_from_actors,
    project_vehicle_ground_point,
    vehicle_to_camera_ground,
)
from campus_vla.bev.render import write_bev_svg
from campus_vla.bev.runtime import limit_object_range
from campus_vla.perception.yolo import Detection
from campus_vla.recorder import Recorder


def test_surround_spawn_preserves_all_targets_after_collision(monkeypatch):
    from campus_vla.sim import scenario, world
    from scripts.run_bev import prepare_scene

    def make_env(**kwargs):
        index = kwargs["ego_spawn"]["spawn_index"]
        env = SimpleNamespace(index=index, closed=False)
        env.close = lambda: setattr(env, "closed", True)
        env.world = SimpleNamespace(get_map=lambda: SimpleNamespace(get_spawn_points=lambda: [0, 1]))
        created.append(env)
        return env

    def build(env, spec):
        assert len(spec["targets"]) == 4
        if env.index == 0:
            raise world.TargetSpawnCollision("left target collides")
        return "runtime"

    created = []
    monkeypatch.setattr(world, "CarlaEnv", make_env)
    monkeypatch.setattr(scenario, "build", build)
    args = SimpleNamespace(scenario="bev_surround", spawn_index=None, spawn_attempts=24,
                           town="Town10HD_Opt", no_render=False)
    env, runtime, index, rejected = prepare_scene(args, {"targets": [{}, {}, {}, {}]}, ())
    assert created[0].closed and env is created[1] and runtime == "runtime"
    assert index == 1 and rejected == [{"index": 0, "error": "left target collides"}]


def _spec(
    camera_id="front",
    x=0.0,
    y=0.0,
    z=3.0,
    pitch=0.0,
    yaw=0.0,
    roll=0.0,
    fov=110.0,
    config_version="test-v1",
):
    return CameraSpec(
        camera_id=camera_id,
        mount_role=camera_id + "_roof",
        width=640,
        height=360,
        fov_deg=fov,
        x_m=x,
        y_m=y,
        z_m=z,
        roll_deg=roll,
        pitch_deg=pitch,
        yaw_deg=yaw,
        config_version=config_version,
    )


def _frame(spec, frame_id=40, timestamp=5.0, **kwargs):
    kwargs.setdefault("config_version", spec.config_version)
    return CameraFrame(
        camera_id=spec.camera_id,
        sensor_frame=frame_id,
        sim_timestamp=timestamp,
        image_id="%s-%d" % (spec.camera_id, frame_id),
        **kwargs,
    )


def _batch(specs, frames=None, frame_id=40, timestamp=5.0, ego_pose=None):
    default_frames = [
        _frame(spec, frame_id=frame_id, timestamp=timestamp) for spec in specs
    ]
    return MultiCameraFrame(
        target_frame=frame_id,
        sim_timestamp=timestamp,
        frames=tuple(frames if frames is not None else default_frames),
        ego_pose=ego_pose,
    )


def _det_for_point(spec, x, y, class_name="car", confidence=0.9):
    center_x, bottom = project_vehicle_ground_point(spec, x, y)
    return Detection(
        class_id=2 if class_name == "car" else 0,
        class_name=class_name,
        confidence=confidence,
        x1=center_x - 20.0,
        y1=bottom - 60.0,
        x2=center_x + 20.0,
        y2=bottom,
    )


def test_fixed_six_camera_layout_is_explicit():
    assert CAMERA_LAYOUT == (
        ("front", "front_roof", "forward"),
        ("rear", "rear_roof", "backward"),
        ("left_front", "left_front_roof", "backward"),
        ("right_front", "right_front_roof", "backward"),
        ("left_rear", "left_rear_roof", "forward"),
        ("right_rear", "right_rear_roof", "forward"),
    )


def test_ground_rotation_translation_roundtrip():
    spec = _spec(x=1.0, y=2.0, yaw=90.0)
    point = camera_ground_to_vehicle(spec, forward_m=3.0, lateral_m=2.0)
    assert point == pytest.approx((-1.0, 5.0))
    assert vehicle_to_camera_ground(spec, *point) == pytest.approx((3.0, 2.0))


def test_two_extrinsics_project_same_known_point_to_same_bev_position():
    front = _spec("front", x=0.0, y=0.0, yaw=0.0)
    oblique = _spec("left_front", x=1.0, y=-1.0, yaw=45.0)
    specs = (front, oblique)
    target = (8.0, 1.0)
    detections = {
        spec.camera_id: [_det_for_point(spec, *target, confidence=0.8 + index * 0.1)]
        for index, spec in enumerate(specs)
    }
    result = BevFusionEngine(specs, merge_distance_m=0.05).process(
        _batch(specs), detections
    )
    assert result.complete
    assert len(result.objects) == 1
    fused = result.objects[0]
    assert (fused.bev_x_m, fused.bev_y_m) == pytest.approx(target)
    assert fused.source_camera_ids == ("front", "left_front")
    assert fused.max_confidence == pytest.approx(0.9)
    assert result.summary_dict()["duplicate_sources_merged"] == 1


def test_out_of_order_arrival_still_selects_exact_target_frame():
    front = _spec("front")
    rear = _spec("rear", yaw=180.0)
    specs = (front, rear)
    frames = (
        _frame(rear, frame_id=41, timestamp=5.05),
        _frame(front),
        _frame(front, frame_id=39, timestamp=4.95),
        _frame(rear),
    )
    result = BevFusionEngine(specs).process(
        _batch(specs, frames=frames),
        {front.camera_id: [], rear.camera_id: []},
    )
    assert result.complete
    assert [frame.sensor_frame for frame in result.sync.frames] == [40, 40]
    assert result.sync.max_time_delta_s == 0.0


def test_missing_stale_duplicate_and_mismatched_frames_are_incomplete():
    specs = (_spec("front"), _spec("rear", yaw=180.0))
    front, rear = specs
    cases = (
        ([_frame(front)], "missing_target_frame"),
        ([_frame(front), _frame(rear, frame_id=39)], "stale_frame:39"),
        ([_frame(front), _frame(rear), _frame(rear)], "duplicate_target_frame"),
        ([_frame(front), _frame(rear, timestamp=5.05)], "timestamp_mismatch"),
    )
    for frames, reason in cases:
        result = BevFusionEngine(specs).process(
            _batch(specs, frames=frames),
            {front.camera_id: [], rear.camera_id: []},
        )
        assert not result.complete
        assert result.objects == ()
        assert result.errors["rear"] == reason


def test_invalid_and_mismatched_config_frames_do_not_fuse():
    specs = (_spec("front"), _spec("rear", yaw=180.0))
    front, rear = specs
    invalid = _frame(rear, valid=False, invalid_reason="sensor_error")
    result = BevFusionEngine(specs).process(
        _batch(specs, frames=[_frame(front), invalid]),
        {front.camera_id: [], rear.camera_id: []},
    )
    assert result.errors["rear"] == "invalid_frame:sensor_error"

    mismatched = _frame(rear, config_version="other")
    result = BevFusionEngine(specs).process(
        _batch(specs, frames=[_frame(front), mismatched]),
        {front.camera_id: [], rear.camera_id: []},
    )
    assert result.errors["rear"] == "config_version_mismatch"


def test_mismatched_frame_identity_and_actual_delta_are_retained():
    specs = (_spec("front"), _spec("rear", yaw=180.0))
    mismatched = _frame(specs[1], timestamp=5.05)
    result = BevFusionEngine(specs).process(
        _batch(specs, frames=[_frame(specs[0]), mismatched]),
        {spec.camera_id: [] for spec in specs},
    )
    assert result.sync.max_time_delta_s == pytest.approx(0.05)
    candidates = result.sync.as_dict()["candidates"]
    assert candidates[1]["sensor_frame"] == 40
    assert candidates[1]["sim_timestamp"] == pytest.approx(5.05)
    assert result.errors["rear"] == "timestamp_mismatch"


def test_detection_not_run_is_not_an_empty_detection_list():
    front = _spec("front")
    rear = _spec("rear", yaw=180.0)
    specs = (front, rear)
    detection = _det_for_point(front, 8.0, 0.0)
    missing = BevFusionEngine(specs).process(
        _batch(specs), {front.camera_id: [detection]}
    )
    assert not missing.complete
    assert missing.errors["rear"] == "detections_not_run"
    assert missing.objects == ()

    empty = BevFusionEngine(specs).process(
        _batch(specs), {front.camera_id: [detection], rear.camera_id: []}
    )
    assert empty.complete
    assert len(empty.objects) == 1
    assert empty.objects[0].source_camera_ids == ("front",)


def test_invalid_measurement_is_preserved_without_zero_coordinate():
    front = _spec("front")
    camera = front.pinhole()
    detection = Detection(
        class_id=0,
        class_name="person",
        confidence=0.7,
        x1=100.0,
        y1=100.0,
        x2=140.0,
        y2=camera.horizon_v,
    )
    result = BevFusionEngine((front,)).process(
        _batch((front,)), {front.camera_id: [detection]}
    )
    assert result.complete
    assert result.objects == ()
    measured = result.cameras[0].detections[0]
    assert measured.invalid_reason == "bottom_edge_geometry"
    assert measured.bev_x_m is None
    assert measured.bev_y_m is None


def test_non_finite_measurement_is_invalid_instead_of_reaching_fusion():
    front = _spec("front")
    detection = Detection(
        class_id=2,
        class_name="car",
        confidence=0.9,
        x1=100.0,
        y1=100.0,
        x2=140.0,
        y2=float("nan"),
    )
    result = BevFusionEngine((front,)).process(
        _batch((front,)), {front.camera_id: [detection]}
    )
    measured = result.cameras[0].detections[0]
    assert measured.invalid_reason == "non_finite_measurement"
    assert measured.bev_x_m is None
    assert result.objects == ()


def test_bev_uses_raw_geometry_instead_of_clipped_control_distance():
    front = _spec("front", x=2.0)
    detection = Detection(
        class_id=2,
        class_name="car",
        confidence=0.9,
        x1=200.0,
        y1=160.0,
        x2=440.0,
        y2=360.0,
    )
    result = BevFusionEngine((front,)).process(
        _batch((front,)), {front.camera_id: [detection]}
    )
    measured = result.cameras[0].detections[0]
    assert measured.measurement.clipped
    assert measured.measurement.distance_m == pytest.approx(1.2)
    assert result.objects[0].bev_x_m == pytest.approx(
        2.0 + measured.measurement.raw_distance_m
    )


def test_same_camera_and_different_class_detections_are_not_merged():
    front = _spec("front")
    other = _spec("left_front", x=1.0, y=-1.0, yaw=45.0)
    target = (8.0, 1.0)
    same_camera = [_det_for_point(front, *target), _det_for_point(front, *target)]
    result = BevFusionEngine((front,)).process(
        _batch((front,)), {front.camera_id: same_camera}
    )
    assert len(result.objects) == 2

    specs = (front, other)
    different_classes = {
        front.camera_id: [_det_for_point(front, *target, class_name="car")],
        other.camera_id: [_det_for_point(other, *target, class_name="person")],
    }
    result = BevFusionEngine(specs).process(_batch(specs), different_classes)
    assert len(result.objects) == 2
    assert {item.class_name for item in result.objects} == {"car", "person"}


def test_nonzero_roll_fails_instead_of_using_unverified_geometry():
    spec = _spec("front", roll=2.0)
    with pytest.raises(ValueError, match="roll=0"):
        BevFusionEngine((spec,)).process(
            _batch((spec,)), {spec.camera_id: []}
        )


def test_result_is_json_serializable_and_svg_is_written(tmp_path):
    front = _spec("front")
    pose = EgoPose(
        sensor_frame=40,
        sim_timestamp=5.0,
        x_m=10.0,
        y_m=20.0,
        z_m=0.0,
        roll_deg=0.0,
        pitch_deg=0.0,
        yaw_deg=15.0,
        config_version="pose-v1",
    )
    result = BevFusionEngine((front,)).process(
        _batch((front,), ego_pose=pose),
        {front.camera_id: [_det_for_point(front, 8.0, 0.0)]},
        detection_ms={front.camera_id: 3.5},
    )
    payload = result.as_dict()
    assert json.loads(json.dumps(payload))["ego_pose"]["position_m"] == [10.0, 20.0, 0.0]
    assert "track_id" not in payload["objects"][0]
    assert payload["objects"][0]["merge_distance_m"] == 1.0
    assert payload["camera_specs"][0]["camera_id"] == "front"
    assert payload["timing_ms"]["detection_by_camera"]["front"] == 3.5

    output = tmp_path / "bev" / "sample.svg"
    elapsed_ms = write_bev_svg(result, (front,), output)
    assert elapsed_ms >= 0.0
    svg = output.read_text(encoding="utf-8")
    assert svg.startswith("<svg")
    assert "front" in svg
    assert "complete" in svg


def test_frame_local_ids_do_not_become_cross_frame_tracks():
    front = _spec("front")
    detections = {front.camera_id: [_det_for_point(front, 8.0, 0.0)]}
    engine = BevFusionEngine((front,))
    first = engine.process(_batch((front,), frame_id=40), detections)
    second = engine.process(_batch((front,), frame_id=41, timestamp=5.05), detections)
    assert first.objects[0].frame_local_object_id != second.objects[0].frame_local_object_id
    assert first.objects[0].bev_x_m == pytest.approx(second.objects[0].bev_x_m)


class _FakeBevDetector:
    weights = "fake.pt"
    conf = 0.25
    iou = 0.45
    device = "cpu"
    imgsz = 640

    def __init__(self, fail_camera_value=None):
        self.calls = []
        self.fail_camera_value = fail_camera_value

    def detect(self, image):
        value = int(image[0, 0, 0])
        self.calls.append(value)
        if value == self.fail_camera_value:
            raise RuntimeError("synthetic detector failure")
        return []


def _runtime_batch(specs, include_rear=True):
    frames = [
        _frame(specs[0], image=np.full((2, 2, 3), 1, dtype=np.uint8)),
    ]
    if include_rear:
        frames.append(_frame(specs[1], image=np.full((2, 2, 3), 2, dtype=np.uint8)))
    return _batch(specs, frames=frames)


def test_runtime_detects_only_exact_complete_target_frame():
    specs = (_spec("front"), _spec("rear", yaw=180.0))
    detector = _FakeBevDetector()
    runtime = BevRuntime(specs, detector)
    result = runtime.process(_runtime_batch(specs))

    assert result.complete
    assert sorted(detector.calls) == [1, 2]
    assert set(result.timing_ms["detection_by_camera"]) == {"front", "rear"}
    assert runtime.describe()["schedule"].startswith("exact_target_frame")


def test_runtime_skips_detection_when_sync_incomplete_and_records_camera_error():
    specs = (_spec("front"), _spec("rear", yaw=180.0))
    detector = _FakeBevDetector()
    runtime = BevRuntime(specs, detector)
    missing = runtime.process(_runtime_batch(specs, include_rear=False))
    assert not missing.complete
    assert detector.calls == []

    detector = _FakeBevDetector(fail_camera_value=2)
    runtime = BevRuntime(specs, detector)
    failed = runtime.process(_runtime_batch(specs))
    assert not failed.complete
    assert "detection_error:RuntimeError" in failed.errors["rear"]
    assert failed.objects == ()


def test_truth_evaluation_is_after_fusion_and_reports_errors():
    spec = _spec("front")
    detection = _det_for_point(spec, 8.0, 1.0)
    result = BevFusionEngine((spec,)).process(
        _batch((spec,)), {"front": [detection]}
    )
    evaluation = evaluate_bev_result(result, [{
        "truth_id": 7,
        "class_name": "car",
        "bev_x_m": 8.5,
        "bev_y_m": 1.0,
    }])
    assert evaluation["matched_count"] == 1
    assert evaluation["error_max_m"] == pytest.approx(0.5)
    assert "not an input" in evaluation["note"]


def test_recorder_writes_bev_sample_images_and_evaluation(tmp_path: Path):
    specs = (_spec("front"), _spec("rear", yaw=180.0))
    batch = _runtime_batch(specs)
    result = BevFusionEngine(specs).process(batch, {"front": [], "rear": []})
    recorder = Recorder(
        run_id="bev_record",
        out_root=tmp_path,
        scenario="bev_test",
        image_every_n=10_000,
    )
    recorder.write_bev(
        result,
        batch,
        record_images=True,
        extra={"evaluation": {"matched_count": 0}, "truth_objects": []},
    )
    recorder.close()

    lines = (recorder.dir / "bev" / "samples.jsonl").read_text(encoding="utf-8").splitlines()
    assert len(lines) == 1
    payload = json.loads(lines[0])
    assert payload["status"] == "complete"
    assert payload["evaluation"]["matched_count"] == 0
    assert len(payload["images"]) == 2
    for image in payload["images"]:
        assert image["queued"] is True
        assert (recorder.dir / image["image_file"]).is_file()
    assert recorder.image_stats["dropped"] == 0


def test_object_range_limit_uses_linear_ego_distance():
    front = _spec("front")
    engine = BevFusionEngine((front,))
    result = engine.process(_batch((front,)), {front.camera_id: [_det_for_point(front, 8.0, 0.0)]})
    assert len(result.objects) == 1

    kept, dropped = limit_object_range(result.objects, 5.0)
    assert kept == () and dropped == 1
    near, near_dropped = limit_object_range(result.objects, 20.0)
    assert len(near) == 1 and near_dropped == 0
    assert limit_object_range(result.objects, None) == (tuple(result.objects), 0)
    with pytest.raises(ValueError):
        limit_object_range(result.objects, 0.0)


def test_runtime_range_limit_drops_far_object_and_records_filter():
    front = _spec("front")
    detection = _det_for_point(front, 8.0, 0.0)

    class FixedDetector:
        weights = "fake.pt"
        conf = 0.25
        iou = 0.45
        device = "cpu"
        imgsz = 640

        def detect(self, image):
            return [detection]

    runtime = BevRuntime((front,), FixedDetector(), max_range_m=5.0)
    result = runtime.process(_runtime_batch((front,), include_rear=False))
    assert result.objects == ()
    assert result.timing_ms["range_filter"] == {"limit_m": 5.0, "dropped": 1}
    assert runtime.describe()["max_range_m"] == 5.0
