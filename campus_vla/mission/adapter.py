"""把任务执行器包成一个现有 ``VLAAdapter``。

``AgentLoop`` 只认识适配器；这里在内部先跑现有 YOLO／规则障碍适配器，再把
任务约束和障碍动作做保守合成。这样 hold-last、watchdog 和来源记录可以复用；
**任务决策重放尚未实现**，不能把这个适配器说成已支持 ``replay_decisions.py``。
"""

from __future__ import annotations

import time
from typing import Any, Callable, Dict, Optional

from ..vla.base import Action, Observation
from .composer import compose_actions
from .executor import MissionExecutor, MissionFeedback
from .rule import MissionRule


class MissionAdapter:
    """任务层适配器：内部包一个障碍适配器，对外仍是 ``VLAAdapter``。"""

    name = "mission_agent"

    def __init__(
        self,
        executor: MissionExecutor,
        obstacle_adapter: Any,
        rule: Optional[MissionRule] = None,
        review_hold: Optional[Callable[[], bool]] = None,
    ) -> None:
        self.executor = executor
        self.obstacle = obstacle_adapter
        self.rule = rule or executor.rule
        self.review_hold = review_hold

    @property
    def latency_hint_s(self) -> float:
        hint = getattr(self.obstacle, "latency_hint_s", 0.1)
        return float(hint) if isinstance(hint, (int, float)) else 0.1

    def describe(self) -> Dict[str, Any]:
        obstacle_describe = getattr(self.obstacle, "describe", None)
        obstacle_config = obstacle_describe() if callable(obstacle_describe) else {
            "class": type(self.obstacle).__name__,
        }
        plan = self.executor.plan
        return {
            "adapter": self.name,
            "obstacle_adapter": getattr(self.obstacle, "name", type(self.obstacle).__name__),
            "obstacle_config": obstacle_config,
            "mission": self.executor.describe(),
            "mission_id": self.executor.mission_id,
            "plan_id": plan.plan_id if plan is not None else None,
        }

    def reset(self, instruction: str) -> None:
        """只重置障碍适配器；任务计划/目标属于当前 mission，不能在这里丢。"""
        reset = getattr(self.obstacle, "reset", None)
        if reset is not None:
            reset(instruction)

    def act(self, obs: Observation) -> Action:
        started = time.perf_counter()
        obstacle_action = self.obstacle.act(obs)

        progress = obs.extra.get("route_progress_m")
        if progress is None:
            # 反馈契约缺失时必须显式失败，不能默认 0 米让任务从头算。
            raise ValueError("Observation.extra 缺少 route_progress_m；任务层无法判断进度")
        observation_id = str(
            obs.extra.get("observation_id") or f"obs-{obs.timestamp:.3f}"
        )
        feedback = MissionFeedback(
            timestamp=float(obs.timestamp),
            route_progress_m=float(progress),
            speed_mps=float(obs.speed_mps),
            observation_id=observation_id,
            observation_timestamp=float(obs.timestamp),
            obstacle_action=obstacle_action,
            ego_state=obs.extra.get("ego_state"),
            review_hold=self.review_hold is not None and self.review_hold(),
        )
        mission_action = self.executor.update(feedback)
        composed, diagnostics = compose_actions(
            mission_action,
            obstacle_action,
            self.executor.state,
            allow_mission_steer=self.executor.route_active,
        )
        snapshot = self.executor.snapshot()

        meta: Dict[str, Any] = dict(obstacle_action.meta or {})
        meta.update(mission_action.meta or {})
        meta.update(diagnostics)
        meta.update({
            "mission_id": snapshot.mission_id,
            "plan_id": snapshot.plan_id,
            "plan_revision": snapshot.revision,
            "mission_state": snapshot.state,
            "mission_remaining_m": snapshot.remaining_m,
            "mission_target_m": snapshot.target_progress_m,
            "mission_stop_reason": snapshot.stop_reason,
            "mission_speed_mps": snapshot.speed_mps,
            "mission_progress_m": snapshot.current_progress_m,
            "mission_action_time_ms": round((time.perf_counter() - started) * 1000.0, 1),
            "route_state": snapshot.route_state,
            "route_target": snapshot.route_target,
            "route_leg_index": snapshot.route_leg_index,
            "route_dwell_left_s": snapshot.route_dwell_left_s,
        })
        return Action(
            throttle=composed.throttle,
            brake=composed.brake,
            steer=composed.steer,
            intent=composed.intent,
            meta=meta,
        ).clamped()
