"""采集真实六路图像，逐路 YOLO、同帧融合、Recorder 与真值对照。"""

from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla import scenarios  # noqa: E402
from campus_vla.bev.render import write_bev_svg  # noqa: E402
from campus_vla.bev.rig import validate_rig  # noqa: E402
from campus_vla.bev.runtime import (  # noqa: E402
    BevRuntime,
    evaluate_bev_result,
    truth_from_actors,
)
from campus_vla.perception.yolo import YoloDetector  # noqa: E402
from campus_vla.recorder import Recorder  # noqa: E402
from campus_vla.run_info import git_state  # noqa: E402
from campus_vla.sim.camera_specs import bus_camera_specs  # noqa: E402
from campus_vla.vla.base import Action  # noqa: E402

BEV_SAMPLE_DELAY_TICKS = 3
BEV_IMAGE_WRITE_TIMEOUT_S = 30.0


def prepare_scene(args, spec, specs):
    from campus_vla.sim.scenario import build as build_scenario
    from campus_vla.sim.world import CarlaEnv, TargetSpawnCollision

    ego = spec.get("ego") or {}
    authored_spawn = ego.get("spawn_xodr")
    auto_search = args.scenario == "bev_surround" and authored_spawn is None and args.spawn_index is None
    if args.spawn_index is not None:
        candidates = [args.spawn_index]
    elif auto_search:
        candidates = range(args.spawn_attempts)
    else:
        candidates = [None]
    rejected = []
    for index in candidates:
        spawn = authored_spawn if index is None else {"spawn_index": index}
        env = CarlaEnv(town=args.town or spec.get("town"), render=not args.no_render,
                       ego_blueprint=ego.get("blueprint"), ego_spawn=spawn,
                       bev_rig=True, bev_specs=specs)
        try:
            runtime = build_scenario(env, spec)
        except TargetSpawnCollision as exc:
            count = len(env.world.get_map().get_spawn_points())
            env.close()
            if not auto_search:
                raise
            rejected.append({"index": index, "error": str(exc)})
            print(f"BEV spawn {index} rejected: {exc}", file=sys.stderr, flush=True)
            if index + 1 >= count:
                break
        except BaseException:
            env.close()
            raise
        else:
            return env, runtime, index, rejected
    raise RuntimeError(f"四方位布局在 {len(rejected)} 个出生点均碰撞，详情见日志")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default="bev_surround")
    parser.add_argument("--town", default=None)
    parser.add_argument("--frames", type=int, default=30)
    parser.add_argument("--run-id", default=None)
    parser.add_argument("--spawn-index", type=int, default=None,
                        help="固定 BEV 自车的 CARLA 出生点索引")
    parser.add_argument("--spawn-attempts", type=int, default=24,
                        help="bev_surround 无固定出生点时的最大尝试次数")
    parser.add_argument("--weights", default="yolo11n.pt")
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--device", default=None)
    parser.add_argument("--merge-distance-m", type=float, default=1.0)
    parser.add_argument("--max-match-distance-m", type=float, default=10.0)
    parser.add_argument("--record-images", action="store_true")
    parser.add_argument("--svg", action="store_true")
    parser.add_argument("--no-render", action="store_true")
    args = parser.parse_args()
    if args.frames <= 0:
        parser.error("--frames 必须为正数")
    if args.spawn_attempts <= 0 or (args.spawn_index is not None and args.spawn_index < 0):
        parser.error("--spawn-attempts 必须为正数，--spawn-index 不得为负")

    specs = validate_rig(bus_camera_specs())
    detector = YoloDetector(
        weights=args.weights, conf=args.conf, device=args.device
    )
    bev = BevRuntime(specs, detector, merge_distance_m=args.merge_distance_m)

    spec = scenarios.load(args.scenario)
    if args.spawn_index is not None and (spec.get("ego") or {}).get("spawn_xodr") is not None:
        parser.error("--spawn-index 与场景的 spawn_xodr 只能使用其中一个")
    env, runtime, spawn_index, rejected_spawns = prepare_scene(args, spec, specs)
    samples = []
    try:
        meta = {
            "adapter": "bev_yolo_fusion",
            "scenario": args.scenario,
            **git_state(),
            "map": env.world.get_map().name,
            "vehicle_dynamics_blueprint": str(env.ego.type_id),
            "ego_spawn_index": spawn_index,
            "rejected_spawn_candidates": rejected_spawns,
            "bev_runtime": bev.describe(),
            "frames_requested": args.frames,
            "sensor_frame_delay_ticks": BEV_SAMPLE_DELAY_TICKS,
            "record_bev_images": args.record_images,
            "bev_image_write_timeout_s": (
                BEV_IMAGE_WRITE_TIMEOUT_S if args.record_images else None
            ),
            "truth_usage": "evaluation_only_after_fusion",
        }
        with Recorder(
            run_id=args.run_id,
            scenario=args.scenario,
            meta=meta,
        ) as recorder:
            truth_by_frame = {}
            for index in range(args.frames + BEV_SAMPLE_DELAY_TICKS):
                tick = env.tick(Action(brake=1.0, intent="STOP"))
                runtime.update(tick.timestamp)
                truth_by_frame[tick.ego_state.frame] = truth_from_actors(runtime.targets, env.ego)
                if index < BEV_SAMPLE_DELAY_TICKS:
                    continue
                batch = env.multi_camera_frame(frame_delay=BEV_SAMPLE_DELAY_TICKS)
                result = bev.process(batch)
                truth = truth_by_frame.pop(batch.target_frame)
                evaluation = evaluate_bev_result(
                    result,
                    truth,
                    max_match_distance_m=args.max_match_distance_m,
                )
                svg_file = None
                if args.svg:
                    path = recorder.dir / "bev" / "svg" / f"{result.sensor_frame:06d}.svg"
                    result.timing_ms["render"] = write_bev_svg(result, specs, path)
                    svg_file = str(path.relative_to(recorder.dir))
                recorder.write_bev(
                    result,
                    batch,
                    record_images=args.record_images,
                    image_write_timeout_s=(
                        BEV_IMAGE_WRITE_TIMEOUT_S if args.record_images else None
                    ),
                    extra={
                        "truth_objects": truth,
                        "evaluation": evaluation,
                        "svg_file": svg_file,
                    },
                )
                samples.append({
                    **result.summary_dict(),
                    "evaluation": evaluation,
                    "sync_status": result.sync.status,
                })

        errors = Counter()
        for sample in samples:
            errors.update(sample.get("errors") or {})
        detection_times = [
            float(value)
            for sample in samples
            for value in (sample.get("timing_ms") or {}).get("detection_by_camera", {}).values()
        ]
        summary = {
            "scenario": args.scenario,
            "samples": len(samples),
            "complete_samples": sum(sample["status"] == "complete" for sample in samples),
            "incomplete_samples": sum(sample["status"] != "complete" for sample in samples),
            "measured_detections": sum(sample["measured_detections"] for sample in samples),
            "valid_detections": sum(sample["valid_detections"] for sample in samples),
            "fused_objects": sum(sample["fused_objects"] for sample in samples),
            "matched_truth_objects": sum(
                sample["evaluation"]["matched_count"] for sample in samples
            ),
            "errors": dict(errors),
            "detection_ms_mean": (
                sum(detection_times) / len(detection_times) if detection_times else None
            ),
            "detection_ms_max": max(detection_times) if detection_times else None,
            "image_writer": recorder.image_stats,
            "samples_detail": samples,
        }
        (recorder.dir / "summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        print(json.dumps({key: value for key, value in summary.items() if key != "samples_detail"},
                         ensure_ascii=False, indent=2))
        print(f"产物目录: {recorder.dir}")
        if summary["complete_samples"] == 0:
            return 2
        stats = recorder.image_stats
        if args.record_images and (
            stats["dropped"] or stats["errors"] or stats["written"] != stats["submitted"]
        ):
            return 1
        return 0
    finally:
        try:
            runtime.close()
        finally:
            env.close()


if __name__ == "__main__":
    raise SystemExit(main())
