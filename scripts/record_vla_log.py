"""录制六路严格同帧图像、同帧位姿与同步状态的 VLA 输入包。"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Any, Dict, Optional

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.recorder import (  # noqa: E402
    _AsyncImageWriter,
    json_safe,
    unique_run_dir,
)


def _camera_record(spec: Any) -> Dict[str, Any]:
    return {
        **spec.as_dict(),
        "x_m": spec.x_m,
        "y_m": spec.y_m,
        "z_m": spec.z_m,
        "roll_deg": spec.roll_deg,
        "pitch_deg": spec.pitch_deg,
        "yaw_deg": spec.yaw_deg,
    }


def _pose_record(pose: Any) -> Optional[Dict[str, Any]]:
    if pose is None:
        return None
    return {
        **pose.as_dict(),
        "x": float(pose.x_m),
        "y": float(pose.y_m),
        "z": float(pose.z_m),
        "roll": float(pose.roll_deg),
        "pitch": float(pose.pitch_deg),
        "yaw": float(pose.yaw_deg),
    }


class VlaLogWriter:
    """按仿真时间抽稀；图像写盘默认背压，不能把丢帧包伪装成完整输入。"""

    def __init__(
        self,
        out_dir: Path,
        run_id: str,
        camera_specs: Any,
        record_hz: float = 10.0,
        queue_size: int = 32,
        assemble_delay: int = 0,
    ) -> None:
        if not math.isfinite(float(record_hz)) or record_hz <= 0.0:
            raise ValueError("record_hz 必须为正有限数")
        self.dir = unique_run_dir(Path(out_dir), run_id)
        self.run_id = self.dir.name
        self.images_dir = self.dir / "images"
        self.images_dir.mkdir(parents=True, exist_ok=True)
        self._frames_fp = open(self.dir / "frames.jsonl", "w", encoding="utf-8")
        self._record_dt = 1.0 / float(record_hz)
        self._next_ts = 0.0
        self._last_recorded_frame = -1
        self._closed = False
        self._stats: Optional[Dict[str, Any]] = None
        self.written_frames = 0
        self.incomplete_ticks = 0
        self.missing_poses = 0
        self.skipped_out_of_schedule = 0
        #: 组装六路同帧时故意落后最新帧几拍，等迟到的相机补齐（见 record()）。
        self._assemble_delay = max(0, int(assemble_delay))
        import cv2

        self._jpeg_params = [int(cv2.IMWRITE_JPEG_QUALITY), 95]
        self._image_writer = _AsyncImageWriter(max_pending=queue_size)
        self._specs = tuple(camera_specs)
        self.manifest: Dict[str, Any] = {
            "schema_version": 1,
            "run_id": self.run_id,
            "requested_run_id": run_id,
            "record_hz": float(record_hz),
            "image_write_policy": "bounded_queue_backpressure",
            "cameras": [_camera_record(spec) for spec in self._specs],
        }

    def due(self, sim_ts: float) -> bool:
        if sim_ts + 1e-9 < self._next_ts:
            return False
        self._next_ts = float(sim_ts) + self._record_dt
        return True

    def record(self, env: Any) -> int:
        recorded = 0
        available = getattr(env, "available_frames", None) or env.assemblable_frames
        ids = list(available())
        if self._assemble_delay:
            # 与只读 BEV 的 frame_delay 同口径：六路图像是异步到达的，最新几拍的
            # 同帧一定还没凑齐。不减这个余量时，抽到的每一拍都只有 2–4 路到齐，
            # 记录全是 incomplete、没有一张图落盘（12-07 实测 20/20 incomplete）。
            ids = ids[: -self._assemble_delay] if len(ids) > self._assemble_delay else []
        for frame_id in ids:
            if frame_id <= self._last_recorded_frame:
                continue
            sync = env.multi_camera_frame_at(frame_id)
            self._last_recorded_frame = frame_id
            if not self.due(sync.target_timestamp):
                self.skipped_out_of_schedule += 1
                continue
            try:
                pose = env.ego_pose_at(frame_id)
            except RuntimeError:
                if sync.complete:
                    # 帧还在相机历史里，但同帧自车位姿已经滑出缓存窗口。
                    # 不能拿当前 tick 位姿冒充（那会破坏「严格同帧」证据），
                    # 跳过这一帧并计数，而不是让整场录制第一帧就崩。
                    self.missing_poses += 1
                    continue
                pose = None
            if not sync.complete:
                self.incomplete_ticks += 1
                self._write_record({
                    "frame_id": int(frame_id),
                    "sim_ts": sync.target_timestamp,
                    "ego": _pose_record(pose),
                    "sync": sync.as_dict(),
                    "images": None,
                })
                continue

            image_dir = self.images_dir / f"{frame_id:06d}"
            image_dir.mkdir(exist_ok=True)
            images = {}
            for frame in sync.frames:
                name = f"{frame.camera_id}.jpg"
                import numpy as np

                image = np.ascontiguousarray(frame.image[:, :, ::-1])
                queued = self._image_writer.submit(
                    image_dir / name, image, self._jpeg_params
                )
                if not queued:
                    raise RuntimeError("背压写图在未设置超时时返回了丢弃")
                images[frame.camera_id] = f"images/{frame_id:06d}/{name}"
            self._write_record({
                "frame_id": int(frame_id),
                "sim_ts": sync.target_timestamp,
                "ego": _pose_record(pose),
                "sync": sync.as_dict(),
                "images": images,
            })
            self.written_frames += 1
            recorded += 1
        return recorded

    def _write_record(self, record: Dict[str, Any]) -> None:
        self._frames_fp.write(
            json.dumps(json_safe(record), ensure_ascii=False, allow_nan=False) + "\n"
        )
        self._frames_fp.flush()

    def close(self, extra_manifest: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        if self._closed:
            return dict(self._stats or {})
        self._closed = True
        image_stats = self._image_writer.close()
        self._frames_fp.flush()
        self._frames_fp.close()
        scheduled_frames = self.written_frames + self.incomplete_ticks
        stats = {
            "written_frames": self.written_frames,
            "incomplete_ticks": self.incomplete_ticks,
            "scheduled_frames": scheduled_frames,
            "complete_frame_ratio": (
                self.written_frames / scheduled_frames if scheduled_frames else None
            ),
            "skipped_out_of_schedule": self.skipped_out_of_schedule,
            "missing_poses": self.missing_poses,
            "submitted_images": image_stats["submitted"],
            "written_images": image_stats["written"],
            "dropped_images": image_stats["dropped"],
            "backpressure_waits": image_stats["backpressure_waits"],
            "backpressure_wait_s": image_stats["backpressure_wait_s"],
            "image_errors": image_stats["errors"],
        }
        manifest = {
            **self.manifest,
            **(extra_manifest or {}),
            "stats": stats,
        }
        (self.dir / "manifest.json").write_text(
            json.dumps(json_safe(manifest), ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        self._stats = stats
        return dict(stats)

    def __enter__(self) -> "VlaLogWriter":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default="straight_static")
    parser.add_argument("--adapter", default="yolo_rule")
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--record-hz", type=float, default=10.0)
    parser.add_argument("--run-id", default=None)
    parser.add_argument("--out", default="runs")
    parser.add_argument("--town", default=None)
    parser.add_argument("--no-render", action="store_true")
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0.0:
        parser.error("--duration 必须为正有限数")
    if not math.isfinite(args.record_hz) or args.record_hz <= 0.0:
        parser.error("--record-hz 必须为正有限数")

    from campus_vla import scenarios
    from campus_vla.agent.loop import AgentLoop
    from campus_vla.bev.rig import validate_rig
    from campus_vla.run_info import git_state
    from campus_vla.sim.camera_specs import bus_camera_specs
    from campus_vla.sim.scenario import build as build_scenario
    from campus_vla.sim.world import CarlaEnv
    from campus_vla.vla import build as build_adapter

    spec = scenarios.load(args.scenario)
    ego_cfg = spec.get("ego") or {}
    town = args.town or spec.get("town")
    run_id = args.run_id or time.strftime("vla_%Y%m%d_%H%M%S")
    specs = validate_rig(bus_camera_specs())
    env = CarlaEnv(
        town=town,
        render=not args.no_render,
        ego_blueprint=ego_cfg.get("blueprint"),
        ego_spawn=ego_cfg.get("spawn_xodr"),
        bev_rig=True,
        bev_specs=specs,
    )
    runtime = None
    writer = None
    loop_stats = {}
    try:
        runtime = build_scenario(env, spec)
        writer = VlaLogWriter(
            Path(args.out), run_id, specs,
            record_hz=args.record_hz,
            # 六路异步到达：组装落后 3 拍，与 run_mission --bev-readonly 的
            # frame_delay=3 一致（实测该延迟下 1798/1798 完整）。
            assemble_delay=3,
        )

        def on_tick(sim_ts: float) -> None:
            runtime.update(sim_ts)
            writer.record(env)

        adapter = build_adapter(args.adapter)
        loop = AgentLoop(
            env,
            adapter,
            max_inference_s=5.0,
            max_observation_age_s=1.0,
            on_tick=on_tick,
        )
        loop_stats = loop.run(args.duration, stop_when=lambda: runtime.completed)
    finally:
        stats = writer.close({
            "scenario": args.scenario,
            "adapter": args.adapter,
            "town": town,
            "map": env.world.get_map().name,
            "vehicle_dynamics_blueprint": str(env.ego.type_id),
            "loop": loop_stats,
            **git_state(),
        }) if writer is not None else {}
        if runtime is not None:
            runtime.close()
        env.close()

    print(json.dumps(stats, ensure_ascii=False, indent=2))
    print(f"产物目录: {writer.dir}")
    print(f"下一步: python tools/vla/replay_openloop.py --run {writer.dir}")
    complete = (
        stats.get("written_frames", 0) > 0
        and stats.get("submitted_images") == stats.get("written_images")
        and not stats.get("dropped_images")
        and not stats.get("image_errors")
    )
    return 0 if complete else 1


if __name__ == "__main__":
    raise SystemExit(main())
