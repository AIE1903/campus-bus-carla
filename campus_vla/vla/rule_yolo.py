"""YOLO + 固定规则：第一版真正「看图」的适配器。

链路：

    图像 → YOLO 检测（COCO 80 类，只留车/人/自行车等）
         → 按 ROI 判断目标在不在本车道
         → 用 bbox 底边 + 地面假设测距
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
from typing import Any, List, Optional, Sequence, Tuple

from ..config import (
    BRAKE_DISTANCE_M,
    CAMERA_FOV,
    CAMERA_HEIGHT,
    CAMERA_WIDTH,
    CAMERA_Z,
    CLIPPED_MIN_BOX_HEIGHT_FRAC,
    CLIPPED_TARGET_DISTANCE_M,
    CRUISE_SPEED_MPS,
    LOST_HAZARD_HOLD_FRAMES,
    NEAR_FIELD_LOSS_M,
    SLOW_SPEED_MPS,
    STOP_DISTANCE_M,
    CORRIDOR_HALF_WIDTH_M,
)
from ..perception.camera import PinholeCamera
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
        #: 上一次有效检测到的危险距离，以及连续丢失的帧数（用于迟滞）
        self._last_hazard_distance: Optional[float] = None
        self._lost_frames = 0

    @property
    def latency_hint_s(self) -> float:
        # 实测：空闲时 ~32 ms，和 CARLA 抢 GPU 时会涨到 100–300 ms
        return 0.10

    def reset(self, instruction: str) -> None:
        self._instruction = instruction
        self._warmup()

    def _warmup(self) -> None:
        """跑一次空推理，把 CUDA context / cuDNN 初始化的开销挪出控制循环。

        不做这一步的后果很直观：第一次真实推理会阻塞十几秒，而这段时间
        循环里还没有任何动作，车就是**零油门原地不动**——第一次试跑前
        19 秒一帧都没检测到，就是这么来的。
        """
        if self._warmed:
            return
        import numpy as np

        dummy = np.full((CAMERA_HEIGHT, CAMERA_WIDTH, 3), 128, dtype=np.uint8)
        self.detector.detect(dummy)
        self._warmed = True

    def _sync_camera(self, obs: Observation) -> None:
        """相机高度/俯仰变了就重建测距模型。

        单目地面假设测距 d = f*H/(v_bottom - v_horizon)：
            H 是相机离地高度      —— 车头 1.6 m 还是挡风玻璃 2.7 m，差 1.7 倍
            v_horizon 受俯仰影响  —— 低头会把地平线往上推，近处才看得见
        两个都得由仿真侧传进来，不能写死。
        """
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

    def _lateral_offset_m(self, detection: Detection, distance_m: float) -> float:
        """由像素横向偏移反推目标的侧向距离（米）。

        u 方向：``x_offset_px = f * X / Z``，所以 ``X = (u - u0) * Z / f``。
        比图像 ROI 可靠得多——3 m 的侧向偏移在 60 m 外只差十几像素，
        用固定像素区间判「在不在车道内」根本判不准。
        """
        return (detection.center_x - self.camera.width / 2.0) * distance_m / self.camera.focal_px

    def _in_corridor(self, lateral_m: float) -> bool:
        return abs(lateral_m) <= self.corridor_half_width_m

    def act(self, obs: Observation) -> Action:
        self._sync_camera(obs)
        started = time.perf_counter()
        detections: List[Detection] = self.detector.detect(obs.frame)
        inference_ms = (time.perf_counter() - started) * 1000.0
        hazards = YoloDetector.filter_classes(detections, self.obstacle_classes)

        # 只取「在走廊内、且能算出距离」的最近目标
        nearest: Optional[Tuple[float, Detection, float]] = None
        off_lane: Optional[Tuple[float, Detection, float]] = None

        for det in hazards:
            distance = self.camera.distance_from_bottom(det.bottom)
            if distance is None:
                continue
            # 目标框底边被画面下缘裁掉 → 它其实比能测到的还近。
            # 不处理的话，公式会沿地面外推出一个偏大的距离（实测 3.1 m），
            # 车会以为还有余量，一直停不住。
            #
            # ★ 但必须要求框够大：真正贴到车头的东西会占掉相当一部分画面，
            #   而画面最下缘的**误检**小框也会满足「底边贴边」，如果不加这个
            #   条件，开局一个假框就能让车在 31 m 外急停（实测踩过）。
            box_is_large = det.height >= CLIPPED_MIN_BOX_HEIGHT_FRAC * self.camera.height
            if det.bottom >= self.camera.height - 2.0 and box_is_large:
                distance = min(distance, CLIPPED_TARGET_DISTANCE_M)
            lateral = self._lateral_offset_m(det, distance)
            if self._in_corridor(lateral):
                if nearest is None or distance < nearest[0]:
                    nearest = (distance, det, lateral)
            elif off_lane is None or distance < off_lane[0]:
                off_lane = (distance, det, lateral)

        distance = nearest[0] if nearest is not None else None

        # ★ 危险目标短暂消失的记忆。
        #   目标贴到 2–3 m 时 YOLO 往往整个检测不到（车身占满画面），
        #   没有记忆的话规则会立刻恢复巡航、直接撞上去。
        #   为危险刹过车之后，消失不超过 LOST_HAZARD_HOLD_FRAMES 帧就沿用
        #   上一次的距离继续制动。真消失（行人走开）也会在 2 秒后恢复。
        if distance is not None:
            self._last_hazard_distance = distance
            self._lost_frames = 0
        elif (self._last_hazard_distance is not None
                and self._lost_frames < LOST_HAZARD_HOLD_FRAMES):
            self._lost_frames += 1
            if self._last_hazard_distance <= NEAR_FIELD_LOSS_M:
                # 近距离丢失 = 目标已贴到车头（落进画面下缘盲区），不是走了。
                # 按最近距离保持制动，绝不能当成还有余量继续蹭。
                distance = min(self._last_hazard_distance, CLIPPED_TARGET_DISTANCE_M)
            else:
                # 远距离丢帧：多半是检测抖动，沿用上一次的距离继续判断即可，
                # 不要拉到最近距离，否则会在几十米外无故急停。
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
            # 走廊外目标：用于分析「该减速没减速」和误停
            "off_lane_distance_m": off_lane[0] if off_lane is not None else None,
        }

        return Action(
            throttle=action.throttle,
            brake=action.brake,
            steer=action.steer,
            intent=action.intent,
            meta=meta,
        )
