"""六路相机的历史环：按 CARLA 帧号精确取「同一帧的六路」。

为什么需要它
------------
`CarlaEnv` 的 `_bev_latest` 每路只留**最新一帧**，够 BEV 融合用，但不够录制：
相机有 1–2 帧到达延迟，且各路的延迟不一定同步，所以严格按帧号取六路时，
常常需要回看前一两帧才能凑齐。只留最新一帧就没有回看余地。

`bev/sync.synchronize_frames` 已经负责「严格同帧、缺就不完整」，本模块只负责
**把最近若干帧留在手里**，然后把候选喂给它。语义全部集中在那里，这里不重复判断。

纯 Python，不 import CARLA —— 假帧就能单测。
"""
from __future__ import annotations

from collections import deque
from typing import Deque, Dict, Iterable, List, Optional, Sequence

from .contracts import CameraFrame, CameraSpec
from .sync import SyncResult, synchronize_frames


class CameraHistory:
    """每路相机保留最近 ``max_frames`` 帧，按帧号精确组装六路。

    Args:
        specs: 六路规格（顺序即期望顺序）。
        max_frames: 每路保留多少帧。相机延迟 1–2 帧时 4 已足够；给到 8 更稳。
    """

    def __init__(self, specs: Sequence[CameraSpec], max_frames: int = 8) -> None:
        if max_frames < 2:
            raise ValueError("max_frames 至少为 2（要留回看余地），得到 %r" % (max_frames,))
        self._specs = tuple(specs)
        if not self._specs:
            raise ValueError("specs 不能为空")
        self._max = int(max_frames)
        self._by_cam: Dict[str, Deque[CameraFrame]] = {
            spec.camera_id: deque(maxlen=self._max) for spec in self._specs
        }
        self._camera_ids = tuple(spec.camera_id for spec in self._specs)

    # ------------------------------------------------------------------ 写入
    def push(self, frame: CameraFrame) -> None:
        """收一路新帧。未知的 camera_id 直接报错（rig 变了要显式处理）。"""
        if frame.camera_id not in self._by_cam:
            raise ValueError(
                "收到未声明的 camera_id：%s（期望 %s）"
                % (frame.camera_id, ", ".join(self._camera_ids))
            )
        self._by_cam[frame.camera_id].append(frame)

    # ------------------------------------------------------------------ 读
    def candidates(self) -> List[CameraFrame]:
        """当前缓冲里的全部候选帧（顺序不重要，sync 会自己挑）。"""
        out: List[CameraFrame] = []
        for cam in self._camera_ids:
            out.extend(self._by_cam[cam])
        return out

    def select(self, target_frame: int, target_timestamp: float) -> SyncResult:
        """按帧号精确组装六路；不完整时 ``result.complete`` 为 False。"""
        return synchronize_frames(
            frames=self.candidates(),
            specs=self._specs,
            target_frame=int(target_frame),
            target_timestamp=float(target_timestamp),
        )

    def frame_ids(self) -> List[int]:
        """缓冲里出现过的全部帧号（升序、去重）——录制端据此决定试哪些目标帧。"""
        return sorted({f.sensor_frame for f in self.candidates()})

    def latest_frame_id(self) -> Optional[int]:
        ids = self.frame_ids()
        return ids[-1] if ids else None

    def complete_frame_ids(self) -> List[int]:
        """**能够凑齐六路**的帧号（升序）。录制时按这个列表逐个取即可。"""
        out = []
        for fid in self.frame_ids():
            ts = self._timestamp_of(fid)
            if ts is None:
                continue
            if self.select(fid, ts).complete:
                out.append(fid)
        return out

    def _timestamp_of(self, frame_id: int) -> Optional[float]:
        """同一帧号下各路的时间戳应一致；取任意一路（优先 front）。"""
        for cam in self._camera_ids:
            for f in self._by_cam[cam]:
                if f.sensor_frame == frame_id:
                    return float(f.sim_timestamp)
        return None

    # ------------------------------------------------------------------ 其它
    def __len__(self) -> int:
        return sum(len(v) for v in self._by_cam.values())

    def describe(self) -> Dict[str, object]:
        return {
            "camera_ids": list(self._camera_ids),
            "max_frames": self._max,
            "buffered": int(len(self)),
            "frame_ids": self.frame_ids(),
        }

    def select_with_tolerance(
        self, target_frame: int, target_timestamp: float, tolerance: int = 1
    ) -> "TolerantFrame":
        """允许每路离目标帧差 ±``tolerance`` 帧，**取最近的那一帧**。

        为什么需要：`sensor_tick > 0` 时六路的出图相位并不同步，严格同帧的命中率极低
        （实测 5/700）。而 20 Hz 仿真下 1 帧只差 0.05 s，对低速车约 0.4 m —— 可接受，
        但**必须记录**：返回的 ``TolerantFrame`` 带每路实际帧号与最大跨度，
        落盘时写进 ``sync``，事后能按跨度筛样本。

        仍然不做"每路取最新帧"：必须是**离目标帧最近**且跨度在容差内。
        """
        tol = int(tolerance)
        if tol < 0:
            raise ValueError("tolerance 不能为负")
        target = int(target_frame)
        chosen: Dict[str, CameraFrame] = {}
        missing: Dict[str, str] = {}
        for cam in self._camera_ids:
            best = None
            best_d = None
            for f in self._by_cam[cam]:
                d = abs(f.sensor_frame - target)
                if best_d is None or d < best_d:
                    best, best_d = f, d
            if best is None:
                missing[cam] = "missing_any_frame"
                continue
            if best_d > tol:
                missing[cam] = "outside_tolerance:%d" % best_d
                continue
            if not best.valid:
                missing[cam] = "invalid_frame:%s" % best.invalid_reason
                continue
            chosen[cam] = best
        if missing:
            return TolerantFrame(None, target, float(target_timestamp), {}, missing, tol, False)
        frames = tuple(chosen[c] for c in self._camera_ids)
        span = max(f.sensor_frame for f in frames) - min(f.sensor_frame for f in frames)
        return TolerantFrame(frames, target, float(target_timestamp), chosen, {}, tol, True, span)


class TolerantFrame:
    """``select_with_tolerance`` 的返回值：要么六路齐（带跨度），要么带缺失原因。"""

    def __init__(self, frames, target_frame, target_timestamp, chosen, missing,
                 tolerance, complete, span=0):
        self.frames = frames
        self.target_frame = target_frame
        self.target_timestamp = target_timestamp
        self.chosen = chosen
        self.excluded = missing
        self.tolerance = tolerance
        self.complete = complete
        self.max_span_frames = int(span)

    def as_dict(self):
        return {
            "target_frame": self.target_frame,
            "tolerance": self.tolerance,
            "max_span_frames": self.max_span_frames,
            "frames": {c: int(f.sensor_frame) for c, f in self.chosen.items()},
            "excluded": dict(self.excluded),
        }
