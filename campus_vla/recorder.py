"""运行落盘：逐帧真值／实际动作、推理生命周期、事件与必要图像。

图像写入走独立线程和有界队列。默认在队列满时施加背压，保证验收要求的
``submitted == written``；只有调用方显式给出等待超时才允许丢弃并留痕。
"""

from __future__ import annotations

import dataclasses
import json
import math
import queue
import threading
import time
from pathlib import Path
from typing import Any, List, Optional

import numpy as np

from .config import IMAGE_EVERY_N, IMAGE_QUALITY, RUNS_DIR, TRUTH_MAX_AGE_MS

#: 待写图像队列上限（帧）。默认满时等待写线程，不静默牺牲验收证据。
MAX_PENDING_IMAGES = 8

#: JSONL 定期 flush 的墙钟间隔（秒）。异常退出时最多丢这么多日志。
FLUSH_INTERVAL_S = 1.0

#: 每帧从 ``Action.meta`` 抄进 ``frames.jsonl`` 的字段。
_FRAME_META_KEYS = (
    "route_progress_m",
    "station_remaining_m",
    "goal_distance_m",
    "skill_state",
    "skill_target",
    "skill_route_id",
    "skill_station_id",
    "route_control_latency_s",
    "route_state",
    "route_target",
    "route_leg_index",
    "route_dwell_left_s",
    "trajectory_source",
    "trajectory_config_version",
    "follower_config_version",
    "s_m",
    "lateral_m",
    "lookahead_m",
    "target_s_m",
    "speed_target_s_m",
    "target_speed_mps",
    "heading_error_deg",
    "steer_rad",
    "distance_to_end_m",
    "steer_authority",
    "inference_ms",
    "selected_track_id",
    "selected_track_observed",
    "selected_track_confirmed",
    "selected_track_established",
    "selected_track_age_s",
    "selected_track_time_since_seen_s",
    "selected_track_lifetime_s",
    "selected_raw_distance_m",
    "selected_filtered_distance_m",
    "selection_source",
    "near_jump_rejected",
    "near_recheck",
    "near_recheck_track_id",
    "near_loss_guard",
    "near_loss_guard_track_ids",
    "stop_suppressed_unconfirmed",
    "time_rewound",
    "history_length",
    "predictions",
    "prediction_control_role",
    # ---- 任务层（mission）逐帧诊断；旧 run 没有这些键时为 None ----
    "mission_id",
    "plan_id",
    "plan_revision",
    "mission_state",
    "mission_progress_m",
    "mission_remaining_m",
    "mission_target_m",
    "mission_stop_reason",
    "mission_action_intent",
    "obstacle_action_intent",
    "composition",
    "unsupported_steer",
    "mission_action_time_ms",
)


def json_safe(value: Any) -> Any:
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else repr(value)
    if isinstance(value, Path):
        return str(value)
    if dataclasses.is_dataclass(value):
        return json_safe(dataclasses.asdict(value))
    if isinstance(value, dict):
        return {str(key): json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    if hasattr(value, "tolist"):
        return json_safe(value.tolist())
    if hasattr(value, "item"):
        return json_safe(value.item())
    return repr(value)


def _imwrite_unicode(path: Path, image: Any, params: List[int]) -> None:
    """图像编码后写字节，绕开 cv2.imwrite 对中文路径的支持问题。"""
    import cv2

    ok, buf = cv2.imencode(path.suffix, image, params)
    if not ok:
        raise OSError(f"图像编码失败: {path}")
    buf.tofile(str(path))


def imread_unicode(path: Path) -> Optional[Any]:
    """从文件解码图像，同样为中文路径兜底。"""
    import cv2
    import numpy as np

    data = np.fromfile(str(path), dtype=np.uint8)
    if data.size == 0:
        return None
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def unique_run_dir(out_root: Path, run_id: str) -> Path:
    """给 run_id 分配一个没被占用的目录，绝不 append 进旧 run。

    默认 run_id 只精确到秒，两次启动撞在同一秒里会把两段日志写进同一个
    ``frames.jsonl``，重放和评估都无从分辨。冲突时改用 ``<run_id>_2``，
    并把目录名当作实际 run_id 落进 meta。
    """
    root = Path(out_root)
    base = root / run_id
    if not base.exists():
        return base
    suffix = 2
    while True:
        candidate = root / f"{run_id}_{suffix}"
        if not candidate.exists():
            return candidate
        suffix += 1


class _AsyncImageWriter:
    """有界队列＋单写线程；默认背压，显式超时才丢弃并计数。"""

    def __init__(self, max_pending: int = MAX_PENDING_IMAGES) -> None:
        self.max_pending = max(1, int(max_pending))
        self._queue: "queue.Queue[Any]" = queue.Queue(maxsize=self.max_pending)
        self._lock = threading.Lock()
        self._stop = object()
        self.submitted = 0
        self.written = 0
        self.dropped = 0
        self.backpressure_waits = 0
        self.backpressure_wait_s = 0.0
        self.errors: List[str] = []
        self._thread = threading.Thread(
            target=self._run, name="recorder-image-writer", daemon=True
        )
        self._thread.start()

    def submit(
        self,
        path: Path,
        image: Any,
        params: List[int],
        *,
        timeout_s: Optional[float] = None,
    ) -> bool:
        """入队；默认等待慢盘，显式超时才允许丢弃并返回 False。"""
        if timeout_s is not None and (not math.isfinite(timeout_s) or timeout_s <= 0.0):
            raise ValueError("图像写队列等待超时必须为正有限数")
        with self._lock:
            self.submitted += 1
        item = (path, image, params)
        waited = self._queue.full()
        started = time.monotonic()
        if waited:
            with self._lock:
                self.backpressure_waits += 1
        try:
            if timeout_s is None:
                self._queue.put(item, block=True)
            else:
                self._queue.put(item, block=True, timeout=timeout_s)
            return True
        except queue.Full:
            with self._lock:
                self.dropped += 1
            return False
        finally:
            if waited:
                with self._lock:
                    self.backpressure_wait_s += time.monotonic() - started

    def _run(self) -> None:
        while True:
            item = self._queue.get()
            try:
                if item is self._stop:
                    return
                path, image, params = item
                try:
                    _imwrite_unicode(path, image, params)
                    with self._lock:
                        self.written += 1
                except Exception as exc:  # noqa: BLE001 - 单张图失败不能打死写线程
                    with self._lock:
                        self.errors.append(f"{path.name}: {type(exc).__name__}: {exc}")
            finally:
                self._queue.task_done()

    def stats(self) -> dict:
        with self._lock:
            return {
                "submitted": self.submitted,
                "written": self.written,
                "dropped": self.dropped,
                "backpressure_waits": self.backpressure_waits,
                "backpressure_wait_s": round(self.backpressure_wait_s, 6),
                "errors": list(self.errors),
            }

    def close(self, timeout_s: float = 30.0) -> dict:
        """等队列写完再停线程；超时仍返回统计，不让收尾无限期挂住。"""
        deadline = time.monotonic() + timeout_s
        while self._queue.unfinished_tasks and time.monotonic() < deadline:
            time.sleep(0.01)
        try:
            self._queue.put_nowait(self._stop)
        except queue.Full:
            pass
        self._thread.join(timeout=max(0.1, deadline - time.monotonic()))
        return self.stats()


class Recorder:
    """一次运行的产物：meta、frames、inferences、events 与图像。"""

    def __init__(
        self,
        run_id: Optional[str] = None,
        out_root: Path = RUNS_DIR,
        scenario: str = "unknown",
        image_every_n: int = IMAGE_EVERY_N,
        image_quality: int = IMAGE_QUALITY,
        meta: Optional[dict] = None,
        record_inference_images: bool = False,
        max_pending_images: int = MAX_PENDING_IMAGES,
    ) -> None:
        requested_id = run_id or time.strftime("%Y%m%d_%H%M%S")
        self.dir = unique_run_dir(Path(out_root), requested_id)
        #: 实际 run_id 就是目录名；与请求不同时说明发生了重名改名。
        self.run_id = self.dir.name
        self.images_dir = self.dir / "images"
        self.images_dir.mkdir(parents=True, exist_ok=True)
        self.inference_images_dir = self.dir / "inference_images"
        self.mission_images_dir = self.dir / "mission_images"
        self.bev_dir = self.dir / "bev"
        self.bev_images_dir = self.bev_dir / "images"
        self.record_inference_images = bool(record_inference_images)
        if self.record_inference_images:
            self.inference_images_dir.mkdir(parents=True, exist_ok=True)

        import cv2

        self.image_every_n = max(1, int(image_every_n))
        self._jpeg_params = [int(cv2.IMWRITE_JPEG_QUALITY), int(image_quality)]
        self._inference_params = [int(cv2.IMWRITE_PNG_COMPRESSION), 3]
        self._image_writer = _AsyncImageWriter(max_pending=max_pending_images)
        payload = {
            "run_id": self.run_id,
            "requested_run_id": requested_id,
            "run_id_renamed": self.run_id != requested_id,
            "scenario": scenario,
            "started_at": time.time(),
            "image_every_n": self.image_every_n,
            "image_quality": image_quality,
            "decision_schema_version": 1,
            "record_inference_images": self.record_inference_images,
            "image_writer": {
                "mode": "async_thread_backpressure",
                "full_policy": "block_unless_explicit_timeout",
                "max_pending_images": self._image_writer.max_pending,
            },
        }
        payload.update(meta or {})
        (self.dir / "meta.json").write_text(
            json.dumps(json_safe(payload), ensure_ascii=False, indent=2), encoding="utf-8"
        )
        self._fp = open(self.dir / "frames.jsonl", "w", encoding="utf-8")
        self._inference_fp = open(self.dir / "inferences.jsonl", "w", encoding="utf-8")
        self._event_fp = open(self.dir / "events.jsonl", "w", encoding="utf-8")
        #: 任务记录懒创建：旧 run 不因为没跑任务而多一个空文件。
        self._mission_fp: Optional[Any] = None
        self._bev_fp: Optional[Any] = None
        #: 主循环和 AgentLoop 工作线程都可能写事件，JSONL 追加必须串行化。
        self._write_lock = threading.RLock()
        self._count = 0
        self._last_flush = time.monotonic()
        self._closed = False

    def update_meta(self, extra: dict) -> None:
        """把额外字段合并进 meta.json（重复调用会累加覆盖）。

        典型用法：Recorder 先建好，路线／站点库后加载，再把两个库的
        ``describe()``（含版本号）写进 meta，保证「这份记录用的是哪版路线」
        在文件里查得到，而不是只在命令行历史里。
        """
        with self._write_lock:
            path = self.dir / "meta.json"
            payload = json.loads(path.read_text(encoding="utf-8"))
            payload.update(extra or {})
            payload["meta_updated_at"] = time.time()
            path.write_text(
                json.dumps(json_safe(payload), ensure_ascii=False, indent=2),
                encoding="utf-8",
            )

    def update_meta(self, extra: dict) -> None:
        """把额外字段合并进 meta.json（重复调用会累加覆盖）。

        典型用法：Recorder 先建好、路线／站点库后加载，再把两个库的
        ``describe()``（含版本号）写进 meta，保证「这份记录用的是哪版路线」
        在文件里查得到，而不是只在命令行历史里。
        """
        with self._write_lock:
            path = self.dir / "meta.json"
            payload = json.loads(path.read_text(encoding="utf-8"))
            payload.update(extra or {})
            payload["meta_updated_at"] = time.time()
            path.write_text(
                json.dumps(json_safe(payload), ensure_ascii=False, indent=2),
                encoding="utf-8",
            )

    def _frame_tracks(self, perceived: dict) -> Optional[List[dict]]:
        """把完整 Track 快照压成逐帧时间线；完整测量仍只在 inferences.jsonl。"""
        tracks = perceived.get("tracks")
        if not isinstance(tracks, (list, tuple)):
            return None
        return [
            {
                "track_id": track.get("track_id"),
                "class_name": track.get("class_name"),
                "observed_now": track.get("observed_now"),
                "confirmed": track.get("confirmed"),
                "established": track.get("established"),
                "filtered_distance_m": track.get("filtered_distance_m"),
                "filtered_lateral_m": track.get("filtered_lateral_m"),
                "time_since_last_seen_s": track.get("time_since_last_seen_s"),
                "hits": track.get("hits"),
                "misses": track.get("misses"),
            }
            for track in tracks
            if isinstance(track, dict)
        ]

    def write(self, result: Any, action: Any, decision: Optional[dict] = None) -> None:
        """记录一帧真值与实际执行动作，并关联其来源推理。"""
        image_file: Optional[str] = None
        if self._count % self.image_every_n == 0:
            name = f"{self._count:06d}.jpg"
            # ascontiguousarray：写线程拿到的是副本，不能是随帧失效的视图。
            image = np.ascontiguousarray(result.frame[:, :, ::-1])
            if self._image_writer.submit(self.images_dir / name, image, self._jpeg_params):
                image_file = f"images/{name}"

        perceived = getattr(action, "meta", None) or {}
        decision = decision or {}
        observation_age_s = decision.get("observation_age_s")
        record = {
            "frame_id": self._count,
            "frame_timestamp": result.timestamp,
            "image_file": image_file,
            "truth_distance_m": result.truth_distance_m,
            "truth_target": result.truth_target,
            "truth_in_corridor": result.truth_in_corridor,
            "truth_speed_mps": round(result.speed_mps, 4),
            "truth_progress_m": round(result.progress_m, 3),
            "truth_collision": bool(result.collision),
            "truth_capture_time": result.timestamp,
            "truth_max_age_ms": TRUTH_MAX_AGE_MS,
            "ego_state": getattr(result, "ego_state", None),
            "perception_distance_m": perceived.get("perception_distance_m"),
            "perception_lateral_m": perceived.get("perception_lateral_m"),
            "perception_class": perceived.get("class_name"),
            "perception_conf": perceived.get("confidence"),
            "perception_detections": perceived.get("detections"),
            "inference_ms": perceived.get("inference_ms"),
            "off_lane_distance_m": perceived.get("off_lane_distance_m"),
            "inference_id": decision.get("inference_id"),
            "observation_id": decision.get("observation_id"),
            "observation_timestamp": decision.get("observation_timestamp"),
            "observation_age_ms": (
                round(float(observation_age_s) * 1000.0, 3)
                if observation_age_s is not None else None
            ),
            "action_source": decision.get("action_source"),
            "watchdog_reason": decision.get("watchdog_reason"),
            # 任务字段：推理帧来自 Action.meta；规划前/首帧由 decision 兜底。
            "mission_id": perceived.get("mission_id") or decision.get("mission_id"),
            "plan_id": perceived.get("plan_id") or decision.get("plan_id"),
            "mission_state": (
                perceived.get("mission_state") or decision.get("mission_state")
            ),
            "state": action.intent,
            "throttle": round(float(action.throttle), 4),
            "brake": round(float(action.brake), 4),
            "steer": round(float(action.steer), 4),
            # 逐帧 track 演化：完整数据在 inferences.jsonl，这里只留时间线必需的。
            "tracks": self._frame_tracks(perceived),
        }
        for key in _FRAME_META_KEYS:
            if key not in record:
                record[key] = perceived.get(key)
        self._write(self._fp, record)
        self._count += 1

    def _write(self, fp: Any, record: dict) -> None:
        with self._write_lock:
            fp.write(json.dumps(
                json_safe(record), ensure_ascii=False, allow_nan=False
            ) + "\n")
            now = time.monotonic()
            if now - self._last_flush >= FLUSH_INTERVAL_S:
                self._flush_all()
                self._last_flush = now

    def _flush_all(self) -> None:
        for fp in (self._fp, self._inference_fp, self._event_fp, self._mission_fp, self._bev_fp):
            if fp is not None and not fp.closed:
                fp.flush()

    def record_inference_input(
        self,
        inference_id: str,
        observation_id: str,
        observation: Any,
        adapter_name: str,
        submitted_at_wall: float,
    ) -> None:
        image_file = None
        if self.record_inference_images:
            name = f"{inference_id}.png"
            image = np.ascontiguousarray(observation.frame[:, :, ::-1])
            if self._image_writer.submit(
                self.inference_images_dir / name, image, self._inference_params
            ):
                image_file = f"inference_images/{name}"
        self.write_inference({
            "event": "submitted",
            "inference_id": inference_id,
            "observation_id": observation_id,
            "adapter": adapter_name,
            "submitted_at_wall": submitted_at_wall,
            "observation": {
                "observation_id": observation_id,
                "timestamp": observation.timestamp,
                "speed_mps": observation.speed_mps,
                "instruction": observation.instruction,
                "extra": observation.extra,
                "image_file": image_file,
                "image_shape": list(observation.frame.shape),
            },
        })

    def write_inference(self, record: dict) -> None:
        payload = {
            "schema_version": 1,
            "run_id": self.run_id,
            "recorded_at_wall": time.time(),
            **record,
        }
        self._write(self._inference_fp, payload)

    def record_event(self, event_type: str, **fields: Any) -> None:
        self._write(self._event_fp, {
            "schema_version": 1,
            "run_id": self.run_id,
            "recorded_at_wall": time.time(),
            "frame_id": self._count,
            "event": event_type,
            **fields,
        })

    def write_mission(self, record: dict) -> None:
        """追加一条任务生命周期记录；``missions.jsonl`` 在首次写入时创建。"""
        with self._write_lock:
            if self._mission_fp is None:
                self._mission_fp = open(
                    self.dir / "missions.jsonl", "w", encoding="utf-8"
                )
            payload = {
                "schema_version": 1,
                "run_id": self.run_id,
                "recorded_at_wall": time.time(),
                **record,
            }
            self._write(self._mission_fp, payload)

    def write_bev(
        self,
        result: Any,
        batch: Any = None,
        *,
        record_images: bool = False,
        image_write_timeout_s: Optional[float] = None,
        extra: Optional[dict] = None,
    ) -> None:
        payload = {
            "schema_version": 1,
            "run_id": self.run_id,
            "recorded_at_wall": time.time(),
            **result.as_dict(),
        }
        images = []
        if record_images:
            if batch is None:
                raise ValueError("记录 BEV 图像时必须提供 batch")
            self.bev_images_dir.mkdir(parents=True, exist_ok=True)
            import cv2

            for frame in batch.frames:
                if frame.image is None:
                    continue
                name = "%06d_%s.png" % (frame.sensor_frame, frame.camera_id)
                path = self.bev_images_dir / name
                bgr = np.ascontiguousarray(frame.image[:, :, ::-1])
                queued = self._image_writer.submit(
                    path,
                    bgr,
                    [int(cv2.IMWRITE_PNG_COMPRESSION), 3],
                    timeout_s=image_write_timeout_s,
                )
                images.append({
                    "camera_id": frame.camera_id,
                    "sensor_frame": frame.sensor_frame,
                    "image_file": f"bev/images/{name}" if queued else None,
                    "queued": queued,
                })
        payload["images"] = images
        payload.update(extra or {})
        with self._write_lock:
            if self._bev_fp is None:
                self.bev_dir.mkdir(parents=True, exist_ok=True)
                self._bev_fp = open(self.bev_dir / "samples.jsonl", "w", encoding="utf-8")
            self._write(self._bev_fp, payload)

    def save_mission_image(self, image: Any, name: str) -> str:
        """同步保存计划所依据的 RGB 图，返回相对路径。

        规划前只写一张图，同步写盘不会影响 20 Hz 控制；它必须成功，否则
        「计划来自哪张图」的追溯就不完整。
        """
        import cv2

        self.mission_images_dir.mkdir(parents=True, exist_ok=True)
        safe_name = Path(str(name)).name
        if not safe_name.lower().endswith(".png"):
            safe_name += ".png"
        path = self.mission_images_dir / safe_name
        bgr = np.ascontiguousarray(image[:, :, ::-1])
        _imwrite_unicode(path, bgr, [int(cv2.IMWRITE_PNG_COMPRESSION), 3])
        return f"mission_images/{path.name}"

    @property
    def count(self) -> int:
        return self._count

    @property
    def closed(self) -> bool:
        return self._closed

    @property
    def image_stats(self) -> dict:
        return self._image_writer.stats()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        stats = self._image_writer.close()
        if stats["dropped"] or stats["errors"] or stats["written"] != stats["submitted"]:
            # 丢图、写盘错误或收尾超时都必须留痕，不能静默破坏重放前提。
            self._write(self._event_fp, {
                "schema_version": 1,
                "run_id": self.run_id,
                "recorded_at_wall": time.time(),
                "frame_id": self._count,
                "event": "image_writer_summary",
                **stats,
            })
        for fp in (self._fp, self._inference_fp, self._event_fp, self._mission_fp, self._bev_fp):
            if fp is not None and not fp.closed:
                fp.flush()
                fp.close()

    def __enter__(self) -> "Recorder":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()
