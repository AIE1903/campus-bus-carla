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


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default="bev_surround")
    parser.add_argument("--town", default=None)
    parser.add_argument("--frames", type=int, default=30)
    parser.add_argument("--run-id", default=None)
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

    specs = validate_rig(bus_camera_specs())
    detector = YoloDetector(
        weights=args.weights, conf=args.conf, device=args.device
    )
    bev = BevRuntime(specs, detector, merge_distance_m=args.merge_distance_m)

    from campus_vla.sim.scenario import build as build_scenario
    from campus_vla.sim.world import CarlaEnv

    spec = scenarios.load(args.scenario)
    ego = spec.get("ego") or {}
    env = CarlaEnv(
        town=args.town or spec.get("town"),
        render=not args.no_render,
        ego_blueprint=ego.get("blueprint"),
        ego_spawn=ego.get("spawn_xodr"),
        bev_rig=True,
        bev_specs=specs,
    )
    runtime = None
    samples = []
    try:
        runtime = build_scenario(env, spec)
        meta = {
            "adapter": "bev_yolo_fusion",
            "scenario": args.scenario,
            **git_state(),
            "map": env.world.get_map().name,
            "vehicle_dynamics_blueprint": str(env.ego.type_id),
            "campus_bus_brakes": env.bus_brakes,
            "bev_runtime": bev.describe(),
            "frames_requested": args.frames,
            "record_bev_images": args.record_images,
            "truth_usage": "evaluation_only_after_fusion",
        }
        with Recorder(
            run_id=args.run_id,
            scenario=args.scenario,
            meta=meta,
        ) as recorder:
            for _ in range(args.frames):
                tick = env.tick(Action(brake=1.0, intent="STOP"))
                runtime.update(tick.timestamp)
                batch = env.multi_camera_frame()
                result = bev.process(batch)
                truth = truth_from_actors(runtime.targets, env.ego)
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
        if args.record_images and recorder.image_stats["dropped"]:
            return 1
        return 0
    finally:
        if runtime is not None:
            runtime.close()
        env.close()


if __name__ == "__main__":
    raise SystemExit(main())
