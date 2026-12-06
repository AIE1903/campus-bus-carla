"""默认关闭的显式故障注入适配器；只用于受控验收运行。"""

from __future__ import annotations

import time
from typing import Any, Dict


class BlockOnceAdapter:
    def __init__(
        self,
        base: Any,
        *,
        block_s: float,
        after_calls: int = 0,
        block_calls: int = 1,
    ) -> None:
        if block_s <= 0.0:
            raise ValueError("block_s 必须为正数")
        if after_calls < 0 or block_calls <= 0:
            raise ValueError("after_calls 必须非负，block_calls 必须为正数")
        self.base = base
        self.block_s = float(block_s)
        self.after_calls = int(after_calls)
        self.block_calls = int(block_calls)
        self.name = "%s_block_once" % getattr(base, "name", type(base).__name__)
        self.calls = 0
        self.remaining = self.block_calls

    @property
    def latency_hint_s(self) -> float:
        return float(getattr(self.base, "latency_hint_s", 0.1))

    def reset(self, instruction: str) -> None:
        self.calls = 0
        self.remaining = self.block_calls
        reset = getattr(self.base, "reset", None)
        if callable(reset):
            reset(instruction)

    def act(self, obs):
        self.calls += 1
        if self.calls > self.after_calls and self.remaining > 0:
            self.remaining -= 1
            time.sleep(self.block_s)
        return self.base.act(obs)

    def describe(self) -> Dict[str, Any]:
        describe = getattr(self.base, "describe", None)
        base_config = describe() if callable(describe) else {
            "class": type(self.base).__name__
        }
        return {
            "fault_injection": "block_once",
            "block_s": self.block_s,
            "after_calls": self.after_calls,
            "block_calls": self.block_calls,
            "base": base_config,
        }
