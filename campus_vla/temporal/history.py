"""模型适配器内部使用的有界观测历史；不修改公共 Observation 契约。"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple

from ..vla.base import Observation


@dataclass(frozen=True)
class HistoryEntry:
    observation_id: str
    observation: Observation


@dataclass(frozen=True)
class TemporalInputBatch:
    """按 oldest→newest 排列的实际模型历史，最后一项是当前观测。"""

    entries: Tuple[HistoryEntry, ...]

    @property
    def current(self) -> Observation:
        if not self.entries:
            raise ValueError("空历史没有当前观测")
        return self.entries[-1].observation

    @property
    def frames(self) -> Tuple[object, ...]:
        return tuple(entry.observation.frame for entry in self.entries)

    def metadata(self) -> dict:
        current_timestamp = self.current.timestamp
        return {
            "history_observation_ids": [
                entry.observation_id for entry in self.entries
            ],
            "history_timestamps_s": [
                entry.observation.timestamp for entry in self.entries
            ],
            "history_relative_times_s": [
                entry.observation.timestamp - current_timestamp
                for entry in self.entries
            ],
            "history_length": len(self.entries),
            "history_order": "oldest_to_newest",
        }


class ObservationHistory:
    """保存最近若干次有效推理观测，拒绝重复、乱序和跨 run 残留。"""

    def __init__(self, max_observations: int = 4) -> None:
        if max_observations < 1:
            raise ValueError("历史长度必须至少包含当前观测")
        self.max_observations = int(max_observations)
        self.reset()

    def reset(self) -> None:
        self._entries: Deque[HistoryEntry] = deque(maxlen=self.max_observations)
        self._sequence = 0
        self._last_timestamp: Optional[float] = None

    def append(
        self,
        observation: Observation,
        observation_id: Optional[str] = None,
    ) -> TemporalInputBatch:
        timestamp = float(observation.timestamp)
        if not math.isfinite(timestamp):
            raise ValueError("历史观测时间必须为有限数")
        if self._last_timestamp is not None and timestamp <= self._last_timestamp:
            raise ValueError("历史观测时间必须严格递增；reset 后才能开始新 run")
        self._sequence += 1
        entry = HistoryEntry(
            observation_id=observation_id or f"obs-{self._sequence:06d}",
            observation=observation,
        )
        self._entries.append(entry)
        self._last_timestamp = timestamp
        return self.batch()

    def batch(self) -> TemporalInputBatch:
        return TemporalInputBatch(tuple(self._entries))

    def __len__(self) -> int:
        return len(self._entries)
