"""工作包 B：通用模型观测历史，不宣称具体模型已支持多图。"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.temporal.history import ObservationHistory
from campus_vla.vla.base import Observation


def _obs(timestamp: float, value: int = 0) -> Observation:
    return Observation(
        timestamp=timestamp,
        frame=np.full((2, 2, 3), value, dtype=np.uint8),
        speed_mps=0.0,
        instruction="test",
    )


def test_history_is_bounded_chronological_and_has_actual_ids() -> None:
    history = ObservationHistory(max_observations=2)
    history.append(_obs(1.0, 1))
    history.append(_obs(2.0, 2))
    batch = history.append(_obs(3.0, 3))
    metadata = batch.metadata()
    assert metadata["history_observation_ids"] == ["obs-000002", "obs-000003"]
    assert metadata["history_timestamps_s"] == [2.0, 3.0]
    assert metadata["history_relative_times_s"] == [-1.0, 0.0]
    assert metadata["history_length"] == 2
    assert metadata["history_order"] == "oldest_to_newest"
    assert [int(frame[0, 0, 0]) for frame in batch.frames] == [2, 3]


def test_history_reset_clears_frames_timestamps_and_id_sequence() -> None:
    history = ObservationHistory()
    history.append(_obs(10.0, 1))
    history.reset()
    assert len(history) == 0
    batch = history.append(_obs(0.5, 2), observation_id="external-observation")
    assert batch.metadata()["history_observation_ids"] == ["external-observation"]
    assert batch.metadata()["history_timestamps_s"] == [0.5]
    assert int(batch.frames[0][0, 0, 0]) == 2


def test_history_rejects_repeated_decreasing_and_nonfinite_time() -> None:
    history = ObservationHistory()
    history.append(_obs(1.0))
    with pytest.raises(ValueError):
        history.append(_obs(1.0))
    with pytest.raises(ValueError):
        history.append(_obs(0.9))
    with pytest.raises(ValueError):
        history.append(_obs(float("nan")))
