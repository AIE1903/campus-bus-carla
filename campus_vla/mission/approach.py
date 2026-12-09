"""路线末段进站过程的只读诊断。

目的只有一个：回答「车是不是带着速度冲进来、踩了刹车还来不及停」，
为是否修改末段速度剖面提供证据，**不参与任何控制决策**。

记录三类东西：

- 第一次跨过若干距离标记时的速度（``speed_at_mark_mps``）——进站速度画像；
- 在这些标记处按「还需要多少减速度才能在停站半径内停住」反算所需减速度
  （``required_decel_at_mark_mps2``）——直接对上生成器的 ``max_decel_mps2``；
- 实际减速统计与制动指令到掉速的时延（``max_decel_mps2`` / ``brake_latency_s``）
  ——用来核对 ``control_latency_s`` 这个预算是否与实际相符。

所有字段都是被动采样，改这里不会改变动作输出。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Optional, Tuple

#: 距离标记（米）：车到目标点的欧氏距离第一次小于等于该值时记一次速度。
DEFAULT_DISTANCE_MARKS_M: Tuple[float, ...] = (
    40.0, 30.0, 20.0, 15.0, 12.0, 10.0, 8.0, 6.0, 5.0, 4.0, 3.0, 2.0, 1.0,
)

#: 只为最近一段保留细节样本，避免长路线累积内存。
DEFAULT_MAX_SAMPLES = 600

#: 判定「开始掉速」的速度差（米/秒）。
DEFAULT_SLOWDOWN_EPS_MPS = 0.5

#: 制动指令阈值：brake 大于等于该值算「已经踩下去」。
DEFAULT_BRAKE_CMD = 0.5


@dataclass
class ApproachSample:
    t: float
    speed_mps: float
    remaining_m: float
    goal_distance_m: float
    brake: float


def _percentile(values: List[float], q: float) -> Optional[float]:
    if not values:
        return None
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    pos = max(0.0, min(1.0, q)) * (len(ordered) - 1)
    low = int(math.floor(pos))
    high = int(math.ceil(pos))
    if low == high:
        return ordered[low]
    weight = pos - low
    return ordered[low] * (1.0 - weight) + ordered[high] * weight


def _decel_stats(samples: Iterable[ApproachSample]) -> Dict[str, Optional[float]]:
    """由相邻样本估计减速度（正值表示在减速）。"""
    decels: List[float] = []
    previous: Optional[ApproachSample] = None
    for sample in samples:
        if previous is not None:
            dt = sample.t - previous.t
            if 1e-3 < dt <= 0.5:
                dv = previous.speed_mps - sample.speed_mps
                if dv > 0.0:
                    decels.append(dv / dt)
        previous = sample
    if not decels:
        return {"max_decel_mps2": None, "p90_decel_mps2": None, "mean_decel_mps2": None}
    return {
        "max_decel_mps2": round(max(decels), 3),
        "p90_decel_mps2": round(float(_percentile(decels, 0.9)), 3),
        "mean_decel_mps2": round(sum(decels) / len(decels), 3),
    }


class ApproachRecorder:
    """一段路线技能的进站诊断记录器。"""

    def __init__(
        self,
        *,
        marks_m: Tuple[float, ...] = DEFAULT_DISTANCE_MARKS_M,
        max_samples: int = DEFAULT_MAX_SAMPLES,
        slowdown_eps_mps: float = DEFAULT_SLOWDOWN_EPS_MPS,
        brake_cmd: float = DEFAULT_BRAKE_CMD,
    ) -> None:
        marks = tuple(sorted({float(mark) for mark in marks_m if float(mark) > 0.0}, reverse=True))
        if not marks:
            raise ValueError("marks_m 至少要有一个正数标记")
        if max_samples <= 0:
            raise ValueError("max_samples 必须为正数")
        if slowdown_eps_mps <= 0.0:
            raise ValueError("slowdown_eps_mps 必须为正数")
        self.marks_m = marks
        self.max_samples = int(max_samples)
        self.slowdown_eps_mps = float(slowdown_eps_mps)
        self.brake_cmd = float(brake_cmd)
        self.reset()

    # ---- 生命周期 ---------------------------------------------------
    def reset(
        self,
        *,
        target: Optional[str] = None,
        stop_radius_m: Optional[float] = None,
        control_latency_s: Optional[float] = None,
    ) -> None:
        self.target = target
        self.stop_radius_m = None if stop_radius_m is None else float(stop_radius_m)
        self.control_latency_s = None if control_latency_s is None else float(control_latency_s)
        self._samples: List[ApproachSample] = []
        self._marks: Dict[str, float] = {}
        self._first_t: Optional[float] = None
        self._last_t: Optional[float] = None
        self._first_goal_distance: Optional[float] = None
        self._min_goal_distance: Optional[float] = None
        self._finished = False
        self._stop: Optional[ApproachSample] = None

    def sample(
        self,
        *,
        now_s: float,
        speed_mps: float,
        remaining_m: float,
        goal_distance_m: float,
        brake: float = 0.0,
    ) -> None:
        t = float(now_s)
        speed = float(speed_mps)
        remaining = float(remaining_m)
        distance = float(goal_distance_m)
        if not all(math.isfinite(v) for v in (t, speed, remaining, distance)):
            return
        sample = ApproachSample(
            t=t,
            speed_mps=max(0.0, speed),
            remaining_m=remaining,
            goal_distance_m=distance,
            brake=max(0.0, float(brake)),
        )
        if self._first_t is None:
            self._first_t = t
            self._first_goal_distance = distance
        self._last_t = t
        if self._min_goal_distance is None or distance < self._min_goal_distance:
            self._min_goal_distance = distance
        for mark in self.marks_m:
            key = _mark_key(mark)
            if key not in self._marks and distance <= mark:
                self._marks[key] = round(sample.speed_mps, 3)
        self._samples.append(sample)
        if len(self._samples) > self.max_samples:
            self._samples = self._samples[-self.max_samples:]

    def finish(self, *, now_s: Optional[float] = None, speed_mps: Optional[float] = None) -> None:
        """标记该段结束；可选补一个收尾样本（停稳那一帧）。"""
        if speed_mps is not None and now_s is not None and self._samples:
            last = self._samples[-1]
            self.sample(
                now_s=now_s,
                speed_mps=speed_mps,
                remaining_m=last.remaining_m,
                goal_distance_m=last.goal_distance_m,
                brake=last.brake,
            )
        self._finished = True
        self._stop = self._samples[-1] if self._samples else None

    # ---- 汇总 -------------------------------------------------------
    def summary(self) -> Optional[Dict[str, Any]]:
        if not self._samples:
            return None
        sample_count = len(self._samples)
        decel = _decel_stats(self._samples)
        stop = self._stop or self._samples[-1]
        summary: Dict[str, Any] = {
            "target": self.target,
            "stop_radius_m": self.stop_radius_m,
            "control_latency_s": self.control_latency_s,
            "samples": sample_count,
            "finished": bool(self._finished),
            "approach_start_s": None if self._first_t is None else round(self._first_t, 3),
            "approach_end_s": None if self._last_t is None else round(self._last_t, 3),
            "first_goal_distance_m": (
                None if self._first_goal_distance is None
                else round(self._first_goal_distance, 3)
            ),
            "min_goal_distance_m": (
                None if self._min_goal_distance is None
                else round(self._min_goal_distance, 3)
            ),
            "speed_at_mark_mps": dict(sorted(self._marks.items(), key=_mark_sort_key, reverse=True)),
            "required_decel_at_mark_mps2": self._required_decel(),
            "max_decel_mps2": decel["max_decel_mps2"],
            "p90_decel_mps2": decel["p90_decel_mps2"],
            "mean_decel_mps2": decel["mean_decel_mps2"],
            "brake_onset_speed_mps": None,
            "brake_latency_s": None,
            "stop_speed_mps": round(stop.speed_mps, 3),
            "stop_goal_distance_m": round(stop.goal_distance_m, 3),
            "stop_remaining_m": round(stop.remaining_m, 3),
            "stop_short_m": None,
        }
        onset_speed, latency = self._brake_latency()
        summary["brake_onset_speed_mps"] = onset_speed
        summary["brake_latency_s"] = latency
        if self.stop_radius_m is not None:
            summary["stop_short_m"] = round(stop.goal_distance_m - self.stop_radius_m, 3)
        return summary

    # ---- 内部 -------------------------------------------------------
    def _required_decel(self) -> Dict[str, Optional[float]]:
        """按 ``v^2 / (2·(d − r))`` 反算在每个标记处刹停所需减速度。

        ``d − r`` 内停不住时给 ``None``（意味着按当前速度进站必冲过）。
        """
        if self.stop_radius_m is None:
            return {}
        out: Dict[str, Optional[float]] = {}
        for key, speed in self._marks.items():
            distance = float(key)
            available = distance - self.stop_radius_m
            if available <= 0.0:
                out[key] = None
            else:
                out[key] = round(speed * speed / (2.0 * available), 3)
        return dict(sorted(out.items(), key=_mark_sort_key, reverse=True))

    def _brake_latency(self) -> Tuple[Optional[float], Optional[float]]:
        onset: Optional[ApproachSample] = None
        for sample in self._samples:
            if sample.brake >= self.brake_cmd:
                onset = sample
                break
        if onset is None:
            return None, None
        for sample in self._samples:
            if sample.t <= onset.t:
                continue
            if sample.speed_mps <= onset.speed_mps - self.slowdown_eps_mps:
                return round(onset.speed_mps, 3), round(sample.t - onset.t, 3)
        return round(onset.speed_mps, 3), None


def _mark_key(mark: float) -> str:
    return ("%.1f" % float(mark)).rstrip("0").rstrip(".")


def _mark_sort_key(item: Tuple[str, Any]) -> float:
    try:
        return float(item[0])
    except (TypeError, ValueError):
        return 0.0
