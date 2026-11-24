"""★ 接口契约：上层只通过这些类型与 VLA 交互。

**换模型不许改这个文件。** 要接新模型，去同目录下新建适配器。

为什么单独定义 Action，而不是把模型输出直接往上送：
  - 有的 VLA 输出 7 维归一化连续动作，有的输出离散 token，有的输出
    「加速/减速/保持」三个词；
  - 有的模型自带动作平滑和迟滞，有的没有；
  - 控制层、录制层、评估层不应该知道这些差异。

适配器负责把模型输出翻译成 Action；上层只认 Action。这样一来，
换模型退化成「加一个文件 + 改一个字符串」，而不是重写整条链路。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, Protocol, runtime_checkable

import numpy as np


@dataclass(frozen=True)
class Observation:
    """一帧观测：模型能看到的全部输入。

    Attributes:
        timestamp: 仿真时刻（CARLA world time，秒）。**用它做对齐，不要用
            time.time()** —— 墙钟时间在同步模式、在集群上都对不上。
        frame: RGB，uint8，(H, W, 3)。给原始分辨率，尺寸/归一化由适配器决定。
        speed_mps: 自车纵向速度（米/秒）。
        instruction: 语言指令，如「沿车道行驶，遇障碍减速停车」。
        extra: 额外字段。第一版有 nearest_distance_m（真值，仅供 mock 用）。
            真模型不该依赖它——那是开卷考试。
    """

    timestamp: float
    frame: np.ndarray
    speed_mps: float
    instruction: str
    extra: Dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class Action:
    """一个控制动作：上层唯一认的输出类型。

    Attributes:
        throttle: 油门 0.0 ~ 1.0
        brake: 刹车 0.0 ~ 1.0
        steer: 方向 -1.0（左）~ 1.0（右）
        intent: 语义标签（CRUISE / BRAKE / STOP），只用于记录和兜底判定；
            执行时以 throttle/brake/steer 为准。
    """

    throttle: float = 0.0
    brake: float = 0.0
    steer: float = 0.0
    intent: str = "CRUISE"
    #: 诊断信息，**不参与控制**。适配器可以把自己「看到了什么」放进来
    #: （感知距离、检测框、置信度……），recorder 会落盘、metrics 会算误差。
    #: 仿真侧必须忽略这个字段。
    meta: Dict[str, Any] = field(default_factory=dict)

    def clamped(self) -> "Action":
        """夹到合法区间。模型输出越界是常态，不能让它直接把车开飞。"""
        return Action(
            throttle=float(np.clip(self.throttle, 0.0, 1.0)),
            brake=float(np.clip(self.brake, 0.0, 1.0)),
            steer=float(np.clip(self.steer, -1.0, 1.0)),
            intent=self.intent,
            meta=self.meta,
        )


@runtime_checkable
class VLAAdapter(Protocol):
    """适配器契约。三个成员实现齐了就能接进来。"""

    name: str

    @property
    def latency_hint_s(self) -> float:
        """预期单次推理耗时（秒），调度器据此决定是否异步。

        老实填。填 0 会让调度退化成同步，模型一慢控制就抖。
        """
        ...

    def reset(self, instruction: str) -> None:
        """episode 开始时调用一次，清掉内部状态（历史帧、缓存等）。"""
        ...

    def act(self, obs: Observation) -> Action:
        """给定一帧观测，产出一个动作。不允许返回 None。"""
        ...
