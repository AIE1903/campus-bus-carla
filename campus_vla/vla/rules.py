"""固定规则决策：把「距离 + 车速」映射成 Action。

这是全项目的**决策基线**。``mock``（吃真值距离）和 ``yolo_rule``（吃感知距离）
共用同一个控制器——所以两者跑出来的差异**只来自感知**。
要做消融时这一点很关键：不用怀疑规则本身有 bug。

规则（三档，和课程项目一致）：

    无障碍 / 障碍不在车道    → CRUISE，目标 = cruise_speed
    距离 > stop 且 <= brake  → BRAKE，目标按距离线性下降
    距离 <= stop             → STOP，全力刹车

另外有一条「停稳保持」：已经基本停住、且前方还有障碍，就直接保持刹停。
少了它会出现一个很典型的失败——车停在停车线**外侧**不动，距离一直大于
stop 阈值，于是永远判成 BRAKE，全程进不了 STOP，评估里「停车距离」恒为 None。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from .base import Action


@dataclass(frozen=True)
class FixedRuleController:
    """无记忆的三档规则控制器。"""

    cruise_speed_mps: float
    slow_speed_mps: float
    brake_distance_m: float
    stop_distance_m: float
    hold_speed_mps: float = 0.3
    #: 刹车区内的**爬行下限**（m/s）。见 decide() 里的说明。
    min_creep_mps: float = 1.0
    #: 速度误差 → 油门/刹车的比例增益
    gain: float = 0.25
    max_throttle: float = 0.7
    max_brake: float = 0.6

    def __post_init__(self) -> None:
        if self.stop_distance_m >= self.brake_distance_m:
            raise ValueError(
                f"stop_distance ({self.stop_distance_m}) 必须小于 "
                f"brake_distance ({self.brake_distance_m})"
            )

    def decide(
        self,
        distance_m: Optional[float],
        speed_mps: float,
        steer: float = 0.0,
        target_cap_mps: Optional[float] = None,
    ) -> Action:
        """给定（可能是 None 的）障碍距离和当前车速，返回动作。

        ``target_cap_mps`` 只降不升：给「没有可用距离、但又不该按巡航行速开」
        的场景用（例如近场丢失后的低速复查）。默认 None，基线行为不变。
        """
        if target_cap_mps is not None and target_cap_mps <= 0.0:
            raise ValueError("目标速度上限必须为正数")

        # 1) 进入停车区 → 全力刹停
        if distance_m is not None and distance_m <= self.stop_distance_m:
            return Action(brake=1.0, steer=steer, intent="STOP")

        # 2) 目标速度随距离下降：到刹车线是 slow_speed，再往下有爬行下限兜底。
        #    纯按速度控制会在阈值附近来回蹭，必须让距离也参与。
        if distance_m is None or distance_m > self.brake_distance_m:
            intent, target = "CRUISE", self.cruise_speed_mps
        else:
            span = self.brake_distance_m - self.stop_distance_m
            ratio = (distance_m - self.stop_distance_m) / span
            intent = "BRAKE"
            # ★ 爬行下限：不能让目标速度一路线性掉到 0。
            # 目标速度→0 意味着油门也→0，而重型车在这个开度下根本推不动，
            # 结果就是「速度 0.04 m/s、距离永远差 2 米」，渐近线收敛不了。
            # 给一个 1 m/s 的爬行速度，最后那段用 STOP 一击刹停。
            target = max(self.slow_speed_mps * ratio, self.min_creep_mps)

        if target_cap_mps is not None:
            target = min(target, float(target_cap_mps))

        # 3) 兜底：目标速度已经接近 0、车也确实停住了 → 保持刹停。
        #    默认 min_creep=1.0 > hold=0.3，所以正常情况下这条不会触发；
        #    它存在是为了防止有人把 min_creep 调到 0 之后又退回「渐近线收敛」。
        if target <= self.hold_speed_mps and speed_mps < self.hold_speed_mps:
            return Action(brake=1.0, steer=steer, intent="STOP")

        error = target - speed_mps
        return Action(
            throttle=min(max(error * self.gain, 0.0), self.max_throttle),
            brake=min(max(-error * self.gain, 0.0), self.max_brake),
            steer=steer,
            intent=intent,
        )
