#!/usr/bin/env python3
"""录制一包 VLA 输入数据：六路同帧图像 + 自车位姿 + 同步状态。

格式见 `docs/vla-replay.md` §4：

    runs/<run_id>/
      manifest.json         环境与口径（相机规格、录制帧率、地图、git）
      frames.jsonl          每个 tick 一行；不完整的 tick 也写，只带 sync 原因
      images/<frame_id>/    六路 *.jpg

要点（都是文档里定死的）：
  * **只用能凑齐六路的帧**（`CarlaEnv.assemblable_frames()`）；
    凑不齐的帧不落图，但要在 frames.jsonl 里留下 `excluded` 原因，便于统计
  * 录制帧率用**仿真时间**抽稀（`--record-hz`），不用墙钟
  * 图像写盘走后台线程，队列满就**计数丢弃**，不阻塞仿真；丢了多少必须报出来

用法：
    python scripts/record_vla_log.py --scenario straight_static --duration 60 \\
        --record-hz 10 --run-id campus_01

注意：本脚本需要 CARLA。没有 CARLA 的环境只能做 import 与参数检查。
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import threading
from pathlib import Path
from typing import Any, Dict, List, Optional

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


class VlaLogWriter:
    """把"能凑齐六路"的帧写成录制包。写盘在后台线程，队列满计数丢弃。"""

    def __init__(self, out_dir: Path, run_id: str, camera_specs: Any,
                 record_hz: float = 10.0, queue_size: int = 32,
                 frame_tolerance: int = 1) -> None:
        self.dir = Path(out_dir) / run_id
        self.images_dir = self.dir / "images"
        self.images_dir.mkdir(parents=True, exist_ok=True)
        self._frames_fp = open(self.dir / "frames.jsonl", "w", encoding="utf-8")
        self._record_dt = 1.0 / float(record_hz)
        self._frame_tolerance = int(frame_tolerance)
        self._next_ts = 0.0
        self._last_written_frame = -1
        self._lock = threading.Lock()
        self._queue: List[Any] = []
        self._queue_size = int(queue_size)
        self.dropped_images = 0
        self.written_frames = 0
        self.incomplete_ticks = 0

        self._specs = list(camera_specs)
        self.manifest: Dict[str, Any] = {
            "schema_version": 1,
            "run_id": run_id,
            "record_hz": float(record_hz),
            "cameras": [
                {"camera_id": s.camera_id, "width": s.width, "height": s.height,
                 "fov_deg": s.fov_deg, "x_m": s.x_m, "y_m": s.y_m, "z_m": s.z_m,
                 "yaw_deg": s.yaw_deg, "pitch_deg": s.pitch_deg,
                 "config_version": s.config_version}
                for s in self._specs
            ],
        }

        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ 写盘
    def _worker(self) -> None:
        while True:
            item = None
            with self._lock:
                if self._queue:
                    item = self._queue.pop(0)
                elif getattr(self, "_closed", False):
                    return
            if item is None:
                with self._lock:
                    pass
                threading.Event().wait(0.01)
                continue
            path, image = item
            try:
                self._write_image(path, image)
            except Exception:  # 单张图失败不该终止整包录制
                with self._lock:
                    self.dropped_images += 1

    @staticmethod
    def _write_image(path: Path, image: Any) -> None:
        import cv2  # 与 recorder.py 一致，用 cv2 写 jpg

        arr = image[:, :, ::-1] if image.shape[-1] == 3 else image  # RGB → BGR
        ok = cv2.imwrite(str(path), arr)
        if not ok:
            raise IOError("写图失败：%s" % path)

    def _submit(self, path: Path, image: Any) -> None:
        with self._lock:
            if len(self._queue) >= self._queue_size:
                self.dropped_images += 1
                return
            self._queue.append((path, image))

    # ------------------------------------------------------------------ 接口
    def due(self, sim_ts: float) -> bool:
        """按仿真时间判断这个 tick 是否该录（抽稀到 record_hz）。"""
        if sim_ts + 1e-9 < self._next_ts:
            return False
        # 对齐到录制网格，避免浮点漂移
        self._next_ts = sim_ts + self._record_dt
        return True

    def record(self, env: Any, sim_ts: float, ego_pose: Any, speed_mps: float = None) -> int:
        """把这个 tick 里"新出现且能凑齐六路"的帧落盘，返回写入帧数。

        用**容差组装**（默认 ±1 帧）：`sensor_tick > 0` 时六路相位不同步，严格同帧
        命中率极低。实际帧号与跨度都写进 ``sync``，事后可按 ``max_span_frames`` 筛样本。
        """
        written = 0
        for fid in getattr(env, "buffered_frame_ids", lambda: [])():
            if fid <= self._last_written_frame:
                continue
            # 每帧的时间戳用它自己那批的 sensor 时间（六路取 span 内首帧即可）；
            # 用当前 tick 的 sim_ts 会让同一批多帧共享一个时间戳 → 回放采样全错位
            res = env.multi_camera_frame_tolerant(fid, sim_ts, tolerance=self._frame_tolerance)
            frame_ts = float(sim_ts)
            if getattr(res, "frames", None):
                frame_ts = float(res.frames[0].sim_timestamp)
            if not res.complete:
                self.incomplete_ticks += 1
                self._write_record({
                    "frame_id": int(fid), "sim_ts": round(float(frame_ts), 4),
                    "sync": {"status": "incomplete",
                             "tolerance": self._frame_tolerance,
                             "excluded": dict(res.excluded)},
                    "images": None,
                })
                continue

            sub = self.images_dir / ("%06d" % fid)
            sub.mkdir(exist_ok=True)
            images = {}
            for f in res.frames:
                name = "%s.jpg" % f.camera_id
                self._submit(sub / name, f.image)
                images[f.camera_id] = "images/%06d/%s" % (fid, name)

            self._write_record({
                "frame_id": int(fid),
                "sim_ts": round(float(frame_ts), 4),
                "ego": {"x": float(ego_pose.x_m), "y": float(ego_pose.y_m),
                        "z": float(ego_pose.z_m), "yaw": float(ego_pose.yaw_deg),
                        "roll": float(ego_pose.roll_deg), "pitch": float(ego_pose.pitch_deg),
                        # 速度是 B1 基线（匀速外推）的必需字段；没有它回放只能报错或从相邻帧推
                        "speed_mps": float(speed_mps if speed_mps is not None
                                          else self._speed_of(env))},
                "sync": {"status": "complete",
                         "tolerance": self._frame_tolerance,
                         "max_span_frames": res.max_span_frames,
                         "frames": res.as_dict()["frames"],
                         "excluded": {}},
                "images": images,
            })
            self._last_written_frame = fid
            written += 1
        self.written_frames += written
        return written

    @staticmethod
    def _speed_of(env: Any) -> float:
        """兜底取速度。**不要指望 env.ego_state()** —— CarlaEnv 没有这个方法，
        实测它让整包数据的 speed_mps 全是 0（B0 与 B1 因此算出完全一样的结果）。
        调用方应该直接把 ``TickResult.speed_mps`` 传进 ``record()``。
        """
        for attr in ("ego_state", "ego_pose"):
            fn = getattr(env, attr, None)
            if fn is None:
                continue
            try:
                return float(getattr(fn(), "speed_mps"))
            except Exception:
                continue
        return 0.0

    def _write_record(self, rec: Dict[str, Any]) -> None:
        self._frames_fp.write(json.dumps(rec, ensure_ascii=False) + "\n")
        self._frames_fp.flush()

    def close(self, extra_manifest: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        with self._lock:
            self._closed = True
        self._thread.join(timeout=60.0)
        self._frames_fp.close()
        manifest = dict(self.manifest)
        manifest.update(extra_manifest or {})
        manifest["stats"] = {
            "written_frames": self.written_frames,
            "incomplete_ticks": self.incomplete_ticks,
            "dropped_images": self.dropped_images,
        }
        with open(self.dir / "manifest.json", "w", encoding="utf-8") as f:
            json.dump(manifest, f, ensure_ascii=False, indent=2)
        return manifest["stats"]

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False


def main() -> int:
    ap = argparse.ArgumentParser(description="录制 VLA 输入数据（六路同帧 + 位姿）")
    ap.add_argument("--scenario", default="straight_static")
    ap.add_argument("--adapter", default="yolo_rule", help="用哪个策略开车（默认规则基线）")
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--record-hz", type=float, default=10.0)
    ap.add_argument("--run-id", default=None)
    ap.add_argument("--out", default="runs")
    ap.add_argument("--town", default=None)
    ap.add_argument("--no-render", action="store_true")
    ap.add_argument("--frame-tolerance", type=int, default=1,
                    help="六路允许的帧号跨度。0=严格同帧（sensor_tick>0 时命中率极低）；"
                         "1=允许差一帧，落盘时记 max_span_frames 便于事后筛")
    ap.add_argument("--bev-sensor-tick", type=float, default=0.2,
                    help="六路相机出图间隔（秒）。0=每步都出图，实测 6 路 20Hz 回调"
                         "会把客户端压垮（几十秒后 Aborted）；0.2=5Hz 稳定，且 2Hz 采样仍有余量")
    ap.add_argument("--timeout-s", type=float, default=120.0,
                    help="CARLA 客户端超时。六路相机一个 tick 远慢于单路，"
                         "默认 20 s 会超时并把客户端拖进坏状态（实测直接访问违例崩溃）")
    args = ap.parse_args()

    try:
        from campus_vla.sim.world import CarlaEnv
        from campus_vla.agent.loop import AgentLoop
        from campus_vla.sim.scenario import build as build_scenario
        from campus_vla.sim.camera_specs import bus_camera_specs
        from campus_vla.vla import build as build_adapter
        from campus_vla import scenarios
    except Exception as exc:
        print("导入失败（可能没装 CARLA）：%r" % (exc,))
        return 2

    import time

    spec = scenarios.load(args.scenario)
    ego_cfg = spec.get("ego") or {}
    town = args.town or spec.get("town")
    run_id = args.run_id or time.strftime("vla_%Y%m%d_%H%M%S")

    env = CarlaEnv(town=town, render=not args.no_render,
                   ego_blueprint=ego_cfg.get("blueprint"), bev_rig=True,
                   timeout_s=args.timeout_s,
                   bev_sensor_tick=args.bev_sensor_tick)
    runtime = None
    writer = None
    try:
        runtime = build_scenario(env, spec)
        specs = bus_camera_specs()
        writer = VlaLogWriter(Path(args.out), run_id, specs, record_hz=args.record_hz,
                              frame_tolerance=args.frame_tolerance)

        def on_tick(sim_ts: float) -> None:
            runtime.update(sim_ts)
            # 抽稀：只有到点的 tick 才把"能凑齐六路"的新帧落盘
            if writer.due(sim_ts):
                writer.record(env, sim_ts, env.ego_pose())

        adapter = build_adapter(args.adapter)
        loop = AgentLoop(env, adapter, max_inference_s=5.0,
                         max_observation_age_s=1.0, on_tick=on_tick)
        loop.run(args.duration, stop_when=lambda: runtime.completed)
    finally:
        stats = writer.close({
            "scenario": args.scenario,
            "adapter": args.adapter,
            "town": town,
            "map": env.world.get_map().name if getattr(env, "world", None) else None,
        }) if writer else {}
        env.close()

    print(json.dumps(stats, ensure_ascii=False, indent=2))
    if stats.get("dropped_images"):
        print("警告：%d 张图因队列满丢弃，本包图像不完整" % stats["dropped_images"])
    print("下一步：python tools/vla/replay_openloop.py --run %s/%s" % (args.out, run_id))
    return 0


if __name__ == "__main__":
    sys.exit(main())
