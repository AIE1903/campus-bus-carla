"""消费检测测量和 Track 的独立时序规则，不依赖 YOLO／CARLA。"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Set, Tuple

from ..config import (
    ASSOCIATION_SPEED_CAP_MPS,
    BRAKE_DISTANCE_M,
    CLIPPED_TARGET_DISTANCE_M,
    CORRIDOR_HALF_WIDTH_M,
    CRUISE_SPEED_MPS,
    NEAR_FIELD_LOSS_M,
    NEAR_LOSS_RECHECK_S,
    NEAR_RECHECK_SPEED_MPS,
    SLOW_SPEED_MPS,
    STOP_DISTANCE_M,
)
from ..perception.measurement import DetectionMeasurement
from ..perception.yolo import OBSTACLE_CLASSES
from ..vla.base import Action
from ..vla.rules import FixedRuleController
from .prediction import ConstantVelocityPredictor
from .tracking import MultiObjectTracker, TrackSnapshot


@dataclass(frozen=True)
class _Selection:
    """一帧的最近目标选择结果；重放与记录都只依赖这些字段。"""

    distance: Optional[float]
    track: Optional[TrackSnapshot]
    lateral: Optional[float]
    source: Optional[str]
    jump_rejected: bool


class TemporalRule:
    """短窗轨迹辅助的固定规则；安全保持与 Track 恢复分开记录。"""

    def __init__(
        self,
        corridor_half_width_m: float = CORRIDOR_HALF_WIDTH_M,
        obstacle_classes: Sequence[str] = OBSTACLE_CLASSES,
        controller: Optional[FixedRuleController] = None,
        tracker: Optional[MultiObjectTracker] = None,
        filter_window: int = 3,
        max_gate_m: float = 3.0,
        far_missing_s: float = 0.75,
        near_missing_s: float = 10.0,
        near_field_distance_m: float = NEAR_FIELD_LOSS_M,
        max_step_m: float = 4.0,
        association_speed_cap_mps: float = ASSOCIATION_SPEED_CAP_MPS,
        min_consecutive_hits: int = 2,
        require_confirmed_for_stop: bool = True,
        near_recheck_s: float = NEAR_LOSS_RECHECK_S,
        near_recheck_speed_mps: float = NEAR_RECHECK_SPEED_MPS,
        predictor: Optional[ConstantVelocityPredictor] = None,
    ) -> None:
        if far_missing_s <= 0.0 or near_missing_s < far_missing_s:
            raise ValueError("近场保留时间必须不短于远场保留时间，且远场必须为正数")
        if max_step_m <= 0.0:
            raise ValueError("单帧距离跳变门限必须为正数")
        if association_speed_cap_mps <= 0.0:
            raise ValueError("关联位移上限速度必须为正数")
        if min_consecutive_hits < 1:
            raise ValueError("连续命中确认门限必须至少为 1")
        if near_recheck_s < 0.0:
            raise ValueError("低速复查等待时间不能为负")
        if not 0.0 < near_recheck_speed_mps <= CRUISE_SPEED_MPS:
            raise ValueError("低速复查速度必须在 (0, 巡航速度] 之间")
        self.corridor_half_width_m = float(corridor_half_width_m)
        self.obstacle_classes = tuple(obstacle_classes)
        self.filter_window = int(filter_window)
        self.max_gate_m = float(max_gate_m)
        self.controller = controller or FixedRuleController(
            cruise_speed_mps=CRUISE_SPEED_MPS,
            slow_speed_mps=SLOW_SPEED_MPS,
            brake_distance_m=BRAKE_DISTANCE_M,
            stop_distance_m=STOP_DISTANCE_M,
        )
        self.tracker = tracker or MultiObjectTracker(
            filter_window=filter_window,
            max_missing_s=near_missing_s,
            max_gate_m=max_gate_m,
            min_consecutive_hits=min_consecutive_hits,
            association_speed_cap_mps=association_speed_cap_mps,
        )
        self.far_missing_s = float(far_missing_s)
        self.near_missing_s = float(near_missing_s)
        self.near_field_distance_m = float(near_field_distance_m)
        self.max_step_m = float(max_step_m)
        self.association_speed_cap_mps = float(association_speed_cap_mps)
        self.min_consecutive_hits = int(min_consecutive_hits)
        self.require_confirmed_for_stop = bool(require_confirmed_for_stop)
        self.near_recheck_s = float(near_recheck_s)
        self.near_recheck_speed_mps = float(near_recheck_speed_mps)
        self.predictor = predictor or ConstantVelocityPredictor()
        #: 已经进入低速复查的 Track ID。只在内存里，按 Track 生命周期清理；
        #: 重放时由同一串观测重放出来，因此不引入墙钟依赖。
        self._recheck_ids: Set[int] = set()
        #: 已建立确认的近场目标丢失后，Track 到期也不能静默恢复巡航。
        self._near_loss_guard_ids: Set[int] = set()

    def reset(self) -> None:
        self.tracker.reset()
        self._recheck_ids.clear()
        self._near_loss_guard_ids.clear()

    def describe(self) -> dict:
        """返回影响决策的可复现参数，供 run meta 落盘与重放校验。

        关联相关参数直接读 tracker 实例：注入自定义 tracker 时，meta 里记录的
        必须是实际生效的值，而不是构造参数。
        """
        return {
            "corridor_half_width_m": self.corridor_half_width_m,
            "filter_window": self.tracker.filter_window,
            "max_gate_m": self.tracker.max_gate_m,
            "far_missing_s": self.far_missing_s,
            "near_missing_s": self.near_missing_s,
            "near_field_distance_m": self.near_field_distance_m,
            "max_step_m": self.max_step_m,
            "association_speed_cap_mps": self.tracker.association_speed_cap_mps,
            "min_consecutive_hits": self.tracker.min_consecutive_hits,
            "require_confirmed_for_stop": self.require_confirmed_for_stop,
            "near_recheck_s": self.near_recheck_s,
            "near_recheck_speed_mps": self.near_recheck_speed_mps,
            "prediction": self.predictor.describe(),
        }

    # ------------------------------------------------------------ 选择与保持

    def _recheck_ready(self, track: TrackSnapshot, speed_mps: float) -> bool:
        """近场丢失是否已可以转入低速复查。

        两个条件缺一不可：丢失持续到 ``near_recheck_s``，并且车已经停稳
        （速度不高于控制器的停稳阈值）。前者由仿真时间判断，后者由当前速度
        判断，都不读墙钟，因此结构化重放能复现同一条路径。
        """
        if self.near_recheck_s <= 0.0:
            return False
        if track.track_id in self._recheck_ids:
            return True
        if track.time_since_last_seen_s < self.near_recheck_s:
            return False
        return float(speed_mps) <= self.controller.hold_speed_mps

    def _prune_recheck(self, tracks: Sequence[TrackSnapshot]) -> None:
        """重新观测到目标就撤销复查锁存；Track 消失后不再占用内存。"""
        alive = {track.track_id for track in tracks}
        observed = {track.track_id for track in tracks if track.observed_now}
        self._recheck_ids = (self._recheck_ids & alive) - observed

    def _update_near_loss_guard(self, tracks: Sequence[TrackSnapshot]) -> None:
        """近场丢失保护不能随 Track 到期消失；有效复观才可解除。"""
        for track in tracks:
            measurement = track.last_measurement
            distance = measurement.distance_m
            lateral = measurement.lateral_m
            if track.observed_now:
                if track.track_id not in self._near_loss_guard_ids:
                    continue
                if distance is None or lateral is None:
                    continue
                if (abs(lateral) > self.corridor_half_width_m
                        or distance > self.near_field_distance_m):
                    self._near_loss_guard_ids.discard(track.track_id)
                continue
            if not track.established or track.filtered_distance_m > self.near_field_distance_m:
                continue
            if track.time_since_last_seen_s > self.near_missing_s:
                continue
            if lateral is not None and abs(lateral) <= self.corridor_half_width_m:
                self._near_loss_guard_ids.add(track.track_id)

    def _select_track(
        self,
        tracks: Sequence[TrackSnapshot],
        speed_mps: float,
    ) -> _Selection:
        best_distance: Optional[float] = None
        best: Optional[_Selection] = None
        for track in tracks:
            measurement = track.last_measurement
            if track.observed_now:
                distance = measurement.distance_m
                lateral = measurement.lateral_m
                if distance is None or lateral is None:
                    continue
                if abs(lateral) > self.corridor_half_width_m:
                    continue
                filtered = track.filtered_distance_m
                # 单帧近跳若未被短窗确认，退回滤波值。中位数仍高说明这是孤立点；
                # 真实逼近连续两帧变近时中位数自身会下降，跳变消失后自动放行，
                # 因此不需要额外状态，代价最多一帧延迟。
                if len(track.history) >= 2 and distance < filtered - self.max_step_m:
                    distance = filtered
                    jump_rejected = True
                else:
                    distance = min(filtered, distance)
                    jump_rejected = False
                source = "observed_track"
            else:
                jump_rejected = False
                # 从未被确认过的 Track（单帧闪现）丢失后不能再当危险保持：
                # 否则一个幽灵框就能锁住近场制动的整个保持窗口。
                if not track.established:
                    continue
                near = track.filtered_distance_m <= self.near_field_distance_m
                max_missing = self.near_missing_s if near else self.far_missing_s
                if track.time_since_last_seen_s > max_missing:
                    continue
                lateral = measurement.lateral_m
                if lateral is None or abs(lateral) > self.corridor_half_width_m:
                    continue
                if near:
                    if self._recheck_ready(track, speed_mps):
                        # 复查放行：不再把距离钳到 1.2 m 满刹。用 +inf 让它输给
                        # 任何真实观测，避免「挡住已观测到的远处目标」。
                        distance = math.inf
                        source = "missing_near_recheck"
                    else:
                        distance = min(track.filtered_distance_m, CLIPPED_TARGET_DISTANCE_M)
                        source = "missing_near_track"
                else:
                    distance = track.filtered_distance_m
                    source = "missing_far_track"
            if best is None or best_distance is None or distance < best_distance:
                best_distance = distance
                best = _Selection(
                    distance=distance,
                    track=track,
                    lateral=lateral,
                    source=source,
                    jump_rejected=jump_rejected,
                )
        return best or _Selection(None, None, None, None, False)

    def _update_tracks(
        self,
        timestamp_s: float,
        hazards: Sequence[DetectionMeasurement],
    ) -> Tuple[List[TrackSnapshot], bool]:
        """观测时间回退说明进入了新的 run：自动重置而不是让此后每帧都失败。"""
        rewound = self.tracker.needs_reset(timestamp_s)
        if rewound:
            self.tracker.reset()
            self._recheck_ids.clear()
            self._near_loss_guard_ids.clear()
        return self.tracker.update(timestamp_s, hazards), rewound

    def decide(
        self,
        timestamp_s: float,
        measurements: Sequence[DetectionMeasurement],
        speed_mps: float,
    ) -> Action:
        started = time.perf_counter()
        measurements = list(measurements)
        obstacle_names = set(self.obstacle_classes)
        hazards = [
            measurement for measurement in measurements
            if measurement.detection.class_name in obstacle_names
        ]
        tracks, time_rewound = self._update_tracks(timestamp_s, hazards)
        predictions = self.predictor.predict_many(tracks)
        self._prune_recheck(tracks)
        self._update_near_loss_guard(tracks)
        selection = self._select_track(tracks, speed_mps)
        selected = selection.track
        distance = selection.distance
        lateral = selection.lateral

        near_recheck = selection.source == "missing_near_recheck"
        if near_recheck and selected is not None:
            # 放行后由「没有障碍」+ 低速目标上限接管，让车缓慢前移重新观测。
            self._recheck_ids.add(selected.track_id)
            distance = None

        action = self.controller.decide(
            distance,
            speed_mps,
            target_cap_mps=self.near_recheck_speed_mps if near_recheck else None,
        )
        stop_suppressed = False
        if (
            self.require_confirmed_for_stop
            and action.intent == "STOP"
            and selected is not None
            and selected.observed_now
            and not selected.established
        ):
            # 单帧闪现（连续命中未达 ``min_consecutive_hits``）不能授权满刹，
            # 只允许重刹：50 ms 后若仍被检出就会确认并正常 STOP，若是幽灵框
            # 则在下一帧消失。这条与「单帧距离跳变退回滤波值」同一口径——
            # 连续两帧才采信；代价是最多一帧延迟。
            action = Action(brake=self.controller.max_brake, intent="BRAKE")
            stop_suppressed = True

        active_track_id = (
            selected.track_id
            if selected is not None and (selected.observed_now or near_recheck)
            else None
        )
        blocking_guard_ids = set(self._near_loss_guard_ids)
        if active_track_id is not None:
            blocking_guard_ids.discard(active_track_id)
        near_loss_guard = bool(blocking_guard_ids)
        if near_loss_guard:
            action = Action(brake=1.0, intent="STOP")
            stop_suppressed = False

        off_lane_distances = [
            measurement.distance_m for measurement in hazards
            if measurement.distance_m is not None
            and measurement.lateral_m is not None
            and abs(measurement.lateral_m) > self.corridor_half_width_m
        ]
        chosen = selected.last_measurement.detection if selected is not None else None
        meta: Dict[str, object] = {
            "perception_distance_m": distance,
            "perception_lateral_m": lateral,
            "detections": len(measurements),
            "hazards": len(hazards),
            "class_name": chosen.class_name if chosen else None,
            "confidence": chosen.confidence if chosen else None,
            "bbox": (
                [chosen.x1, chosen.y1, chosen.x2, chosen.y2] if chosen else None
            ),
            "off_lane_distance_m": (
                min(off_lane_distances) if off_lane_distances else None
            ),
            "selected_track_id": selected.track_id if selected is not None else None,
            "selected_track_observed": selected.observed_now if selected is not None else None,
            "selected_track_confirmed": selected.confirmed if selected is not None else None,
            "selected_track_established": (
                selected.established if selected is not None else None
            ),
            # 旧名保留：它一直是「距上次观测」而不是 Track 寿命。
            "selected_track_age_s": (
                selected.time_since_last_seen_s if selected is not None else None
            ),
            "selected_track_time_since_seen_s": (
                selected.time_since_last_seen_s if selected is not None else None
            ),
            "selected_track_lifetime_s": (
                selected.lifetime_s if selected is not None else None
            ),
            "selected_raw_distance_m": (
                selected.last_measurement.distance_m if selected is not None else None
            ),
            "selected_filtered_distance_m": (
                selected.filtered_distance_m if selected is not None else None
            ),
            "selection_source": selection.source,
            "near_jump_rejected": selection.jump_rejected,
            "near_recheck": near_recheck,
            "near_recheck_track_id": (
                selected.track_id if near_recheck and selected is not None else None
            ),
            "near_loss_guard": near_loss_guard,
            "near_loss_guard_track_ids": sorted(blocking_guard_ids),
            "stop_suppressed_unconfirmed": stop_suppressed,
            "max_step_m": self.max_step_m,
            "time_rewound": time_rewound,
            "tracks": [track.as_dict() for track in tracks],
            "predictions": [prediction.as_dict() for prediction in predictions],
            "prediction_control_role": "read_only",
            "measurements": [
                {
                    **measurement.as_dict(),
                    "is_obstacle": measurement.detection.class_name in obstacle_names,
                }
                for measurement in measurements
            ],
            "temporal_ms": (time.perf_counter() - started) * 1000.0,
        }
        return Action(
            throttle=action.throttle,
            brake=action.brake,
            steer=action.steer,
            intent=action.intent,
            meta=meta,
        )
