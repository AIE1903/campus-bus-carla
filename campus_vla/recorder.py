"""逐帧落盘：真值 + 动作 + 图像。

★ 一条来自上一个项目（aie1903-campus-bus）的教训：
  评估要用的真值字段**必须在写入时就有**。当时的 recorder 只收
  (帧, 感知结果, 指令) 三元组，真值（真实距离、碰撞事件、真实车速）
  根本没有入口，导致所有指标只能退化成「感知估计值」，事后补不了。

  所以这里的 write() 直接把 TickResult 里的真值一起落盘——
  `nearest_distance_m` / `speed_mps` / `collision` 都是 CARLA 真值。
"""

from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any, Optional

from .config import IMAGE_EVERY_N, IMAGE_QUALITY, RUNS_DIR, TRUTH_MAX_AGE_MS


def _imwrite_unicode(path: Path, image: Any, params: list[int]) -> None:
    """JPEG 编码后写字节，绕开 cv2.imwrite 对中文路径的支持问题。"""
    import cv2

    ok, buf = cv2.imencode(path.suffix, image, params)
    if not ok:
        raise OSError(f"图像编码失败: {path}")
    buf.tofile(str(path))


def _imread_unicode(path: Path) -> Optional[Any]:
    """从文件解码图像，同样为中文路径兜底。"""
    import cv2
    import numpy as np

    data = np.fromfile(str(path), dtype=np.uint8)
    if data.size == 0:
        return None
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


class Recorder:
    """一次运行的产物：meta.json + frames.jsonl + images/。"""

    def __init__(
        self,
        run_id: Optional[str] = None,
        out_root: Path = RUNS_DIR,
        scenario: str = "unknown",
        image_every_n: int = IMAGE_EVERY_N,
        image_quality: int = IMAGE_QUALITY,
        meta: Optional[dict] = None,
    ) -> None:
        self.run_id = run_id or time.strftime("%Y%m%d_%H%M%S")
        self.dir = Path(out_root) / self.run_id
        self.images_dir = self.dir / "images"
        self.images_dir.mkdir(parents=True, exist_ok=True)

        import cv2

        self.image_every_n = max(1, int(image_every_n))
        self._jpeg_params = [int(cv2.IMWRITE_JPEG_QUALITY), int(image_quality)]

        payload = {
            "run_id": self.run_id,
            "scenario": scenario,
            "started_at": time.time(),
            "image_every_n": self.image_every_n,
            "image_quality": image_quality,
        }
        payload.update(meta or {})
        (self.dir / "meta.json").write_text(
            json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
        )

        self._fp = open(self.dir / "frames.jsonl", "a", encoding="utf-8")
        self._count = 0

    def write(self, result: Any, action: Any) -> None:
        """记录一帧：真值 + 执行的动作（+ 抽样图像）。"""
        image_file: Optional[str] = None
        if self._count % self.image_every_n == 0:
            name = f"{self._count:06d}.jpg"
            # 模型和 recorder 之间统一用 RGB，cv2 要 BGR
            _imwrite_unicode(self.images_dir / name, result.frame[:, :, ::-1], self._jpeg_params)
            image_file = f"images/{name}"

        # 适配器看到的（图像 → 距离），和真值分开存，才能算感知误差
        perceived = getattr(action, "meta", None) or {}

        record = {
            "frame_id": self._count,
            "frame_timestamp": result.timestamp,
            "image_file": image_file,
            # ---- 真值（proposal §4.2：truth_ 前缀 + 采集时刻 + 有效期）----
            # 距离 = 前保险杠中点 → 最近目标表面
            "truth_distance_m": result.truth_distance_m,
            "truth_target": result.truth_target,
            "truth_in_corridor": result.truth_in_corridor,
            "truth_speed_mps": round(result.speed_mps, 4),
            "truth_progress_m": round(result.progress_m, 3),
            "truth_collision": bool(result.collision),
            "truth_capture_time": result.timestamp,
            "truth_max_age_ms": TRUTH_MAX_AGE_MS,
            # ---- 感知输出（适配器自己报的）----
            "perception_distance_m": perceived.get("perception_distance_m"),
            "perception_lateral_m": perceived.get("perception_lateral_m"),
            "perception_class": perceived.get("class_name"),
            "perception_conf": perceived.get("confidence"),
            "perception_detections": perceived.get("detections"),
            "inference_ms": perceived.get("inference_ms"),
            "off_lane_distance_m": perceived.get("off_lane_distance_m"),
            # ---- 执行的动作 ----
            "state": action.intent,
            "throttle": round(action.throttle, 4),
            "brake": round(action.brake, 4),
            "steer": round(action.steer, 4),
        }
        self._fp.write(json.dumps(record, ensure_ascii=False) + "\n")
        self._count += 1

    @property
    def count(self) -> int:
        return self._count

    def close(self) -> None:
        if not self._fp.closed:
            self._fp.flush()
            self._fp.close()

    def __enter__(self) -> "Recorder":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()
