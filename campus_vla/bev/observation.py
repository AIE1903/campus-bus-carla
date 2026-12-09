"""把严格同帧 BEV 融合结果接入 Agent 观测，但明确禁止参与控制。"""

from __future__ import annotations

from typing import Any, Dict

BEV_OBSERVATION_SOURCE = "bev_yolo_fusion_readonly_v1"


class ReadonlyBevBridge:
    def __init__(
        self,
        env: Any,
        runtime: Any,
        recorder: Any,
        *,
        frame_delay: int = 3,
        record_images: bool = False,
    ) -> None:
        if frame_delay < 0:
            raise ValueError("BEV 帧延迟不能为负")
        self.env = env
        self.runtime = runtime
        self.recorder = recorder
        self.frame_delay = int(frame_delay)
        self.record_images = bool(record_images)
        self.samples = 0
        self.complete_samples = 0
        self.errors = 0
        self._latest: Dict[str, Any] = {
            "enabled": True,
            "read_only": True,
            "control_role": "observation_only",
            "source": BEV_OBSERVATION_SOURCE,
            "status": "waiting_for_frames",
        }

    def update(self) -> None:
        try:
            batch = self.env.multi_camera_frame(frame_delay=self.frame_delay)
            result = self.runtime.process(batch)
            self.recorder.write_bev(
                result,
                batch,
                record_images=self.record_images,
                image_write_timeout_s=30.0 if self.record_images else None,
            )
        except Exception as exc:  # noqa: BLE001 - 只读观测失败不能击穿控制链
            self.errors += 1
            self._latest = {
                **self._latest,
                "status": "error",
                "error": f"{type(exc).__name__}: {exc}",
            }
            self.recorder.record_event(
                "bev_readonly_error",
                frame_delay=self.frame_delay,
                error=self._latest["error"],
            )
            return
        self.samples += 1
        self.complete_samples += int(result.complete)
        self._latest = {
            "enabled": True,
            "read_only": True,
            "control_role": "observation_only",
            "source": BEV_OBSERVATION_SOURCE,
            "status": result.status,
            "sensor_frame": result.sensor_frame,
            "sim_timestamp": result.sim_timestamp,
            "objects": [item.as_dict() for item in result.objects],
            "errors": dict(result.errors),
            "sync": result.sync.as_dict(),
        }

    def context(self, result: Any = None) -> Dict[str, Any]:
        latest = dict(self._latest)
        timestamp = latest.get("sim_timestamp")
        current_timestamp = getattr(result, "timestamp", None)
        latest["observation_age_s"] = (
            max(0.0, float(current_timestamp) - float(timestamp))
            if timestamp is not None and current_timestamp is not None
            else None
        )
        return {"bev": latest}

    def summary(self) -> Dict[str, Any]:
        return {
            "enabled": True,
            "read_only": True,
            "control_role": "observation_only",
            "source": BEV_OBSERVATION_SOURCE,
            "frame_delay": self.frame_delay,
            "record_images": self.record_images,
            "samples": self.samples,
            "complete_samples": self.complete_samples,
            "errors": self.errors,
            "latest": dict(self._latest),
            "runtime": self.runtime.describe(),
        }
