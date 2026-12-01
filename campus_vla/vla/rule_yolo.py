"""YOLO + 固定规则：第一版真正「看图」的适配器。

链路：
    图像 → YOLO 检测（COCO 80 类，只留车/人/自行车等）
         → 共享地面假设测距＋横向偏移
         → 只选走廊内最近目标
         → 一个最近危险距离＋丢失次数的简单记忆
         → FixedRuleController 输出 CRUISE / BRAKE / STOP

和 ``mock`` 的唯一区别是**距离从哪来**：mock 读真值，这里从图像里算。
决策规则是同一个对象，所以两者的成绩差异可以直接归因到感知。

局限（写在前面，免得误读指标）：
  - 只有 80 个 COCO 类，货柜、路障这类道具认不出来；
  - 远距离测距误差大（误差随距离平方增长），15 m 内才可信；
  - bbox 底边给的是**物体表面**距离，而真值取的是车辆/道具的**原点**，
    两者差了大约半个车长（轿车 ≈2 m）。这个偏差会体现在
    ``perception_error_m`` 里，是预期内的。
"""

from __future__ import annotations

import time
from typing import List, Optional, Sequence, Tuple

from ..config import (
    BRAKE_DISTANCE_M,
    CAMERA_FOV,
    CAMERA_HEIGHT,
    CAMERA_WIDTH,
    CAMERA_Z,
    CLIPPED_TARGET_DISTANCE_M,
    CRUISE_SPEED_MPS,
    LOST_HAZARD_HOLD_FRAMES,
    NEAR_FIELD_LOSS_M,
    SLOW_SPEED_MPS,
    STOP_DISTANCE_M,
    CORRIDOR_HALF_WIDTH_M,
)
from ..perception.camera import PinholeCamera
from ..perception.measurement import measure_detections
from ..perception.yolo import OBSTACLE_CLASSES, Detection, YoloDetector
from .base import Action, Observation
from .registry import register
from .rules import FixedRuleController


@register("yolo_rule")
class YoloRuleVLA:
    """YOLO 感知 + 固定三档规则的适配器。"""

    name = "yolo_rule"

    def __init__(
        self,
        weights: str = "yolo11n.pt",
        conf: float = 0.25,
        lane_roi_x: Tuple[float, float] = (0.30, 0.70),
        corridor_half_width_m: float = CORRIDOR_HALF_WIDTH_M,
        obstacle_classes: Sequence[str] = OBSTACLE_CLASSES,
        device: Optional[str] = None,
        brake_distance_m: float = BRAKE_DISTANCE_M,
        stop_distance_m: float = STOP_DISTANCE_M,
        cruise_speed_mps: float = CRUISE_SPEED_MPS,
        slow_speed_mps: float = SLOW_SPEED_MPS,
    ) -> None:
        self.weights = weights
        self.camera = PinholeCamera(
            width=CAMERA_WIDTH,
            height=CAMERA_HEIGHT,
            fov_deg=CAMERA_FOV,
            height_m=CAMERA_Z,
        )
        self.detector = YoloDetector(weights=weights, conf=conf, device=device)
        self.controller = FixedRuleController(
            cruise_speed_mps=cruise_speed_mps,
            slow_speed_mps=slow_speed_mps,
            brake_distance_m=brake_distance_m,
            stop_distance_m=stop_distance_m,
        )
        self.corridor_half_width_m = corridor_half_width_m
        self.obstacle_classes = tuple(obstacle_classes)
        self._instruction = ""
        self._warmed = False
        self._last_hazard_distance: Optional[float] = None
        self._lost_frames = 0
        #: 落进 run meta 供复现/重放校验；子类可在此基础上追加自己的参数。
        self.describe_params: dict = {
            "weights": weights,
            "conf": conf,
            "lane_roi_x": list(lane_roi_x),
            "corridor_half_width_m": corridor_half_width_m,
            "obstacle_classes": list(self.obstacle_classes),
            "device": device,
            "brake_distance_m": brake_distance_m,
            "stop_distance_m": stop_distance_m,
            "cruise_speed_mps": cruise_speed_mps,
            "slow_speed_mps": slow_speed_mps,
        }

    def describe(self) -> dict:
        """影响行为的构造参数，写入 meta.json 的 adapter_config。"""
        return dict(self.describe_params)

    @property
    def latency_hint_s(self) -> float:
        return 0.10

    def reset(self, instruction: str) -> None:
        self._instruction = instruction
        self._last_hazard_distance = None
        self._lost_frames = 0
        self._warmup()

    def _warmup(self) -> None:
        """跑一次空推理，把 CUDA context / cuDNN 初始化移出控制循环。"""
        if self._warmed:
            return
        import numpy as np

        dummy = np.full((CAMERA_HEIGHT, CAMERA_WIDTH, 3), 128, dtype=np.uint8)
        self.detector.detect(dummy)
        self._warmed = True

    def _sync_camera(self, obs: Observation) -> None:
        height = obs.extra.get("camera_height_m")
        pitch = obs.extra.get("camera_pitch_deg", 0.0)
        if height is None:
            return
        height = float(height)
        pitch = float(pitch)
        if (abs(height - self.camera.height_m) < 1e-3
                and abs(pitch - self.camera.pitch_deg) < 1e-3):
            return
        self.camera = PinholeCamera(
            width=CAMERA_WIDTH,
            height=CAMERA_HEIGHT,
            fov_deg=CAMERA_FOV,
            height_m=height,
            pitch_deg=pitch,
        )

    def act(self, obs: Observation) -> Action:
        self._sync_camera(obs)
        started = time.perf_counter()
        detections: List[Detection] = self.detector.detect(obs.frame)
        inference_ms = (time.perf_counter() - started) * 1000.0
        obstacle_names = set(self.obstacle_classes)
        measurements = measure_detections(
            detections, self.camera, self.corridor_half_width_m
        )
        hazard_measurements = [
            measurement for measurement in measurements
            if measurement.detection.class_name in obstacle_names
        ]
        hazards = [measurement.detection for measurement in hazard_measurements]

        nearest: Optional[Tuple[float, Detection, float]] = None
        off_lane: Optional[Tuple[float, Detection, float]] = None
        for measurement in hazard_measurements:
            distance = measurement.distance_m
            lateral = measurement.lateral_m
            if distance is None or lateral is None:
                continue
            det = measurement.detection
            if measurement.in_corridor:
                if nearest is None or distance < nearest[0]:
                    nearest = (distance, det, lateral)
            elif off_lane is None or distance < off_lane[0]:
                off_lane = (distance, det, lateral)

        distance = nearest[0] if nearest is not None else None

        # 近场丢失保持制动；普通远距丢帧只短暂沿用，不能无限把旧目标当当前障碍。
        if distance is not None:
            self._last_hazard_distance = distance
            self._lost_frames = 0
        elif (self._last_hazard_distance is not None
                and self._lost_frames < LOST_HAZARD_HOLD_FRAMES):
            self._lost_frames += 1
            if self._last_hazard_distance <= NEAR_FIELD_LOSS_M:
                distance = min(self._last_hazard_distance, CLIPPED_TARGET_DISTANCE_M)
            else:
                distance = self._last_hazard_distance
        else:
            self._lost_frames += 1

        action = self.controller.decide(distance, obs.speed_mps)

        chosen = nearest[1] if nearest is not None else None
        meta = {
            "perception": self.weights,
            "perception_distance_m": distance,
            "perception_lateral_m": nearest[2] if nearest is not None else None,
            "detections": len(detections),
            "hazards": len(hazards),
            "inference_ms": round(inference_ms, 1),
            "class_name": chosen.class_name if chosen else None,
            "confidence": chosen.confidence if chosen else None,
            "bbox": [chosen.x1, chosen.y1, chosen.x2, chosen.y2] if chosen else None,
            "off_lane_distance_m": off_lane[0] if off_lane is not None else None,
            "measurements": [
                {
                    **measurement.as_dict(),
                    "is_obstacle": measurement.detection.class_name in obstacle_names,
                }
                for measurement in measurements
            ],
        }

        return Action(
            throttle=action.throttle,
            brake=action.brake,
            steer=action.steer,
            intent=action.intent,
            meta=meta,
        )
