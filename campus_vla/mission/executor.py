"""确定性任务执行器：目标锁存、状态迁移、停稳确认与完成判定。

执行器不认识 CARLA，也不调用模型。它只消费 ``MissionFeedback``（仿真进度、
速度、来源观测、底层障碍动作），返回任务层约束动作。所有状态迁移通过
``on_event`` 交给运行器写记录，执行器本身不依赖 Recorder。
"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Tuple

from ..config import (
    MISSION_OBSTACLE_CLEAR_HOLD_S,
    MISSION_STANDSTILL_HOLD_S,
    MISSION_STANDSTILL_MPS,
)
from ..traj import (
    PurePursuitFollower,
    RouteLibrary,
    RouteTrajectoryGenerator,
    StationLibrary,
)
from ..vla.base import Action
from .route_skills import RouteSkillError, RouteSkillSequence, RouteSkillStatus, resolve_spec
from .rule import MissionRule
from .schema import (
    ROUTE_SKILLS,
    TERMINAL_STATES,
    MissionState,
    ValidatedMissionPlan,
)

#: ``on_event(event_type, **fields)``；由运行器绑定到 Recorder。
EventCallback = Callable[..., None]


class MissionStateError(ValueError):
    """任务状态不允许当前操作。"""


@dataclass(frozen=True)
class MissionFeedback:
    """一帧任务反馈。``route_progress_m`` 来自仿真定位，不是障碍物真值。"""

    timestamp: float
    route_progress_m: float
    speed_mps: float
    observation_id: str
    observation_timestamp: float
    obstacle_action: Action
    ego_state: Optional[Any] = None
    review_hold: bool = False


@dataclass(frozen=True)
class MissionSnapshot:
    """可 JSON 化的任务快照，用于逐帧/总结记录。"""

    mission_id: str
    plan_id: Optional[str]
    revision: int
    state: str
    start_progress_m: Optional[float]
    target_progress_m: Optional[float]
    current_progress_m: float
    remaining_m: Optional[float]
    speed_mps: float
    goal_reached_at: Optional[float]
    standstill_started_at: Optional[float]
    succeeded_at: Optional[float]
    overshoot_m: Optional[float]
    stop_reason: Optional[str]
    failure_reason: Optional[str]
    last_observation_id: Optional[str]
    route_state: Optional[str] = None
    route_target: Optional[str] = None
    route_leg_index: Optional[int] = None
    route_dwell_left_s: Optional[float] = None

    def as_dict(self) -> Dict[str, Any]:
        return {
            "mission_id": self.mission_id,
            "plan_id": self.plan_id,
            "revision": int(self.revision),
            "state": self.state,
            "start_progress_m": self.start_progress_m,
            "target_progress_m": self.target_progress_m,
            "current_progress_m": self.current_progress_m,
            "remaining_m": self.remaining_m,
            "speed_mps": self.speed_mps,
            "goal_reached_at": self.goal_reached_at,
            "standstill_started_at": self.standstill_started_at,
            "succeeded_at": self.succeeded_at,
            "overshoot_m": self.overshoot_m,
            "stop_reason": self.stop_reason,
            "failure_reason": self.failure_reason,
            "last_observation_id": self.last_observation_id,
            "route_state": self.route_state,
            "route_target": self.route_target,
            "route_leg_index": self.route_leg_index,
            "route_dwell_left_s": self.route_dwell_left_s,
        }


def _stop_action() -> Action:
    return Action(throttle=0.0, brake=1.0, steer=0.0, intent="STOP")


def _obstacle_blocks(action: Action) -> bool:
    return action.intent == "STOP" or action.brake >= 1.0


class MissionExecutor:
    """一个 mission 一个执行器；首版只接受一个合法计划。"""

    def __init__(
        self,
        mission_id: str,
        *,
        rule: Optional[MissionRule] = None,
        standstill_mps: float = MISSION_STANDSTILL_MPS,
        standstill_hold_s: float = MISSION_STANDSTILL_HOLD_S,
        obstacle_clear_hold_s: float = MISSION_OBSTACLE_CLEAR_HOLD_S,
        on_event: Optional[EventCallback] = None,
        routes: Optional[RouteLibrary] = None,
        stations: Optional[StationLibrary] = None,
        route_generator: Optional[RouteTrajectoryGenerator] = None,
        route_follower: Optional[PurePursuitFollower] = None,
        route_control_latency_s: float = 0.0,
    ) -> None:
        if not mission_id or not isinstance(mission_id, str):
            raise ValueError("mission_id 必须是非空字符串")
        if not math.isfinite(float(standstill_mps)) or standstill_mps < 0.0:
            raise ValueError("停稳速度阈值必须是非负有限数")
        if not math.isfinite(float(standstill_hold_s)) or standstill_hold_s <= 0.0:
            raise ValueError("停稳保持时间必须为正数")
        if (
            not math.isfinite(float(obstacle_clear_hold_s))
            or obstacle_clear_hold_s <= 0.0
        ):
            raise ValueError("障碍解除保持时间必须为正数")
        if not math.isfinite(float(route_control_latency_s)) or route_control_latency_s < 0.0:
            raise ValueError("路线控制延迟必须是非负有限数")

        self.mission_id = mission_id
        self.rule = rule or MissionRule()
        self.standstill_mps = float(standstill_mps)
        self.standstill_hold_s = float(standstill_hold_s)
        self.obstacle_clear_hold_s = float(obstacle_clear_hold_s)
        self._on_event = on_event
        self.routes = routes
        self.stations = stations
        self.route_generator = route_generator or RouteTrajectoryGenerator()
        self.route_follower = route_follower or PurePursuitFollower()
        self.route_control_latency_s = float(route_control_latency_s)

        # RLock：update() 在持有状态锁时也会发出少量状态事件；回调只写记录，
        # 不会反向调用执行器，但用可重入锁避免以后加回调时死锁。
        self._lock = threading.RLock()
        self._state = MissionState.WAITING_FOR_PLAN
        self._plan: Optional[ValidatedMissionPlan] = None
        self._revision = 0
        self._start_progress_m: Optional[float] = None
        self._target_progress_m: Optional[float] = None
        self._current_progress_m = 0.0
        self._speed_mps = 0.0
        self._last_timestamp: Optional[float] = None
        self._last_observation_id: Optional[str] = None
        self._last_obstacle_blocks = False
        self._obstacle_clear_since: Optional[float] = None
        self._goal_reached_at: Optional[float] = None
        self._standstill_since: Optional[float] = None
        self._standstill_started_at: Optional[float] = None
        self._succeeded_at: Optional[float] = None
        self._overshoot_m: Optional[float] = None
        self._stop_reason: Optional[str] = None
        self._failure_reason: Optional[str] = None
        self._resume_state: Optional[MissionState] = None
        self._route_sequence: Optional[RouteSkillSequence] = None
        self._route_status: Optional[RouteSkillStatus] = None
        self._route_legs_recorded = 0
        self._events: List[Dict[str, Any]] = []

    # ------------------------------------------------------------ 只读状态

    @property
    def state(self) -> MissionState:
        with self._lock:
            return self._state

    @property
    def plan(self) -> Optional[ValidatedMissionPlan]:
        with self._lock:
            return self._plan

    @property
    def revision(self) -> int:
        with self._lock:
            return self._revision

    @property
    def route_active(self) -> bool:
        return self._route_sequence is not None

    @property
    def route_status(self) -> Optional[RouteSkillStatus]:
        return self._route_status

    @property
    def route_history(self) -> List[Dict[str, Any]]:
        if self._route_sequence is None:
            return []
        return self._route_sequence.history()

    @property
    def route_approach(self) -> Optional[Dict[str, Any]]:
        """只读进站诊断（已完成各段 ＋ 当前段），用于事后判断制动余量。"""
        if self._route_sequence is None:
            return None
        return self._route_sequence.approach_diagnostics()

    @property
    def is_terminal(self) -> bool:
        with self._lock:
            return self._state in TERMINAL_STATES

    @property
    def events(self) -> List[Dict[str, Any]]:
        with self._lock:
            return [dict(event) for event in self._events]

    def snapshot(self) -> MissionSnapshot:
        with self._lock:
            remaining = None
            if self._target_progress_m is not None:
                remaining = max(self._target_progress_m - self._current_progress_m, 0.0)
            return MissionSnapshot(
                mission_id=self.mission_id,
                plan_id=self._plan.plan_id if self._plan is not None else None,
                revision=self._revision,
                state=self._state.value,
                start_progress_m=self._start_progress_m,
                target_progress_m=self._target_progress_m,
                current_progress_m=self._current_progress_m,
                remaining_m=remaining,
                speed_mps=self._speed_mps,
                goal_reached_at=self._goal_reached_at,
                standstill_started_at=self._standstill_started_at,
                succeeded_at=self._succeeded_at,
                overshoot_m=self._overshoot_m,
                stop_reason=self._stop_reason,
                failure_reason=self._failure_reason,
                last_observation_id=self._last_observation_id,
                route_state=self._route_status.state if self._route_status else None,
                route_target=self._route_status.target if self._route_status else None,
                route_leg_index=self._route_status.leg_index if self._route_status else None,
                route_dwell_left_s=(
                    self._route_status.dwell_left_s if self._route_status else None
                ),
            )

    # ------------------------------------------------------------ 计划与命令

    def submit(
        self,
        plan: ValidatedMissionPlan,
        *,
        start_progress_m: float,
        now_s: float,
        ego_state: Optional[Any] = None,
    ) -> None:
        """接受计划并锁存任务起点；失败抛 ``MissionStateError``。"""
        if not math.isfinite(float(start_progress_m)) or not math.isfinite(float(now_s)):
            raise MissionStateError("任务起点和仿真时刻必须是有限数")
        events: List[Dict[str, Any]] = []
        with self._lock:
            if self._state != MissionState.WAITING_FOR_PLAN:
                raise MissionStateError(f"当前状态 {self._state.value} 不接受新计划")
            if plan.mission_id != self.mission_id:
                raise MissionStateError("计划 mission_id 与执行器不一致")
            if plan.revision < 1:
                raise MissionStateError("计划 revision 必须为正整数")
            if not plan.skills:
                raise MissionStateError("任务计划不能为空")
            if len(plan.skills) != 1 and any(
                item.name not in ROUTE_SKILLS for item in plan.skills
            ):
                raise MissionStateError("多技能计划只允许有序路线技能")
            skill = plan.skills[0]
            if self._target_progress_m is not None:
                raise MissionStateError("任务目标已经锁存，不能用新计划重加距离")

            self._plan = plan
            self._revision = int(plan.revision)
            self._start_progress_m = float(start_progress_m)
            self._current_progress_m = float(start_progress_m)
            if skill.name in ROUTE_SKILLS:
                if self.routes is None or ego_state is None:
                    raise MissionStateError("路线任务需要路线库和预规划帧 ego_state")
                try:
                    specs = [
                        resolve_spec(item, self.routes, self.stations)
                        for item in plan.skills
                    ]
                    route_ids = {spec.route.route_id for spec in specs}
                    if len(route_ids) != 1:
                        raise MissionStateError("首版路线任务不支持隐式跨路线拼接")
                    sequence = RouteSkillSequence(
                        specs,
                        generator=self.route_generator,
                        follower=self.route_follower,
                        control_latency_s=self.route_control_latency_s,
                    )
                    sequence.start(ego_state)
                except (RouteSkillError, KeyError, ValueError) as exc:
                    raise MissionStateError(f"路线计划不可执行: {exc}") from exc
                route = specs[0].route
                self._route_sequence = sequence
                self._start_progress_m = route.project(
                    float(getattr(ego_state, "x")), float(getattr(ego_state, "y"))
                )[0]
                self._current_progress_m = self._start_progress_m
                final = specs[-1]
                self._target_progress_m = (
                    float(final.station_s_m)
                    if final.kind == "stop_at_station"
                    else float(route.length_m)
                )
                self._state = MissionState.READY
                events.append(self._event(
                    "plan_latched",
                    now_s,
                    start_progress_m=self._start_progress_m,
                    target_progress_m=self._target_progress_m,
                    skills=[item.as_dict() for item in plan.skills],
                    route_id=route.route_id,
                ))
                events.append(self._event(
                    "state_transition",
                    now_s,
                    from_state=MissionState.WAITING_FOR_PLAN.value,
                    to_state=self._state.value,
                    reason="plan_ready",
                ))
            elif len(plan.skills) == 1 and skill.name == "go_forward":
                assert skill.distance_m is not None
                self._target_progress_m = float(start_progress_m) + float(skill.distance_m)
                self._state = MissionState.READY
                events.append(self._event(
                    "plan_latched",
                    now_s,
                    start_progress_m=self._start_progress_m,
                    target_progress_m=self._target_progress_m,
                    skill=skill.as_dict(),
                ))
                events.append(self._event(
                    "state_transition",
                    now_s,
                    from_state=MissionState.WAITING_FOR_PLAN.value,
                    to_state=self._state.value,
                    reason="plan_ready",
                ))
            elif len(plan.skills) == 1 and skill.name == "stop":
                self._target_progress_m = None
                self._state = MissionState.STOPPING
                self._stop_reason = "task_requested_stop"
                events.append(self._event(
                    "plan_latched",
                    now_s,
                    start_progress_m=self._start_progress_m,
                    target_progress_m=None,
                    skill=skill.as_dict(),
                ))
                events.append(self._event(
                    "state_transition",
                    now_s,
                    from_state=MissionState.WAITING_FOR_PLAN.value,
                    to_state=self._state.value,
                    reason="stop_skill",
                ))
            else:
                raise MissionStateError(f"未知技能 {skill.name!r}")
        self._emit_all(events)

    def reject(self, reason: str, *, now_s: float) -> bool:
        """规划/解析被拒绝；只有尚未接受计划时有效。"""
        with self._lock:
            if self._state != MissionState.WAITING_FOR_PLAN:
                return False
            self._state = MissionState.REJECTED
            self._failure_reason = str(reason)
            self._stop_reason = "plan_rejected"
            event = self._event("state_transition", now_s,
                                from_state=MissionState.WAITING_FOR_PLAN.value,
                                to_state=self._state.value, reason=str(reason))
        self._emit_all([event])
        return True

    def fail(self, reason: str, *, now_s: float) -> bool:
        """规划异常/超时或其它不可恢复失败；终态后不再改变。"""
        with self._lock:
            if self._state in TERMINAL_STATES:
                return False
            previous = self._state.value
            self._state = MissionState.FAILED
            self._failure_reason = str(reason)
            self._stop_reason = str(reason)
            event = self._event("state_transition", now_s,
                                from_state=previous,
                                to_state=self._state.value, reason=str(reason))
        self._emit_all([event])
        return True

    def command(self, kind: str, *, source: str, now_s: float) -> bool:
        """外部监督命令：pause / resume / abort。

        模型计划不能产生 resume；``source`` 必须由调用方显式给出，首版只允许
        ``supervisor_cli``。
        """
        if not source or not isinstance(source, str):
            raise ValueError("外部命令必须带明确 source")
        events: List[Dict[str, Any]] = []
        with self._lock:
            if kind == "pause":
                if self._state not in (
                    MissionState.READY,
                    MissionState.EXECUTING,
                    MissionState.BLOCKED,
                ):
                    return False
                previous = self._state
                self._resume_state = previous
                self._state = MissionState.PAUSED
                self._stop_reason = "external_pause"
                events.append(self._event(
                    "state_transition", now_s,
                    from_state=previous.value, to_state=self._state.value,
                    reason="pause", command_source=source,
                ))
            elif kind == "resume":
                if self._state != MissionState.PAUSED:
                    return False
                previous = self._state
                if self._last_obstacle_blocks:
                    next_state = MissionState.BLOCKED
                    self._stop_reason = "obstacle_stop"
                    self._obstacle_clear_since = None
                else:
                    next_state = self._resume_state or MissionState.BLOCKED
                    if next_state == MissionState.PAUSED:
                        next_state = MissionState.BLOCKED
                    self._stop_reason = None
                    self._standstill_since = None
                self._state = next_state
                events.append(self._event(
                    "state_transition", now_s,
                    from_state=previous.value, to_state=self._state.value,
                    reason="resume", command_source=source,
                ))
            elif kind == "abort":
                if self._state in TERMINAL_STATES:
                    return False
                previous = self._state
                self._state = MissionState.ABORTED
                self._stop_reason = "external_abort"
                events.append(self._event(
                    "state_transition", now_s,
                    from_state=previous.value, to_state=self._state.value,
                    reason="abort", command_source=source,
                ))
            else:
                raise ValueError(f"未知外部命令 {kind!r}")
        self._emit_all(events)
        return True

    # ------------------------------------------------------------ 每帧更新

    def update(self, feedback: MissionFeedback) -> Action:
        """推进状态并返回任务约束动作。终态/暂停/无计划一律 STOP。"""
        for name, value in (
            ("timestamp", feedback.timestamp),
            ("route_progress_m", feedback.route_progress_m),
            ("speed_mps", feedback.speed_mps),
        ):
            if not math.isfinite(float(value)):
                raise MissionStateError(f"feedback.{name} 必须是有限数")

        events: List[Dict[str, Any]] = []
        action = _stop_action()
        with self._lock:
            rewound = (
                self._last_timestamp is not None
                and feedback.timestamp < self._last_timestamp - 1e-6
            )
            if rewound:
                events.append(self._event(
                    "progress_rewound",
                    feedback.timestamp,
                    last_timestamp=self._last_timestamp,
                    last_observation_id=self._last_observation_id,
                ))
                # 时钟回退时不采纳本帧进度，也不推进状态。
                self._emit_all(events)
                return action

            self._last_timestamp = float(feedback.timestamp)
            if not self.route_active:
                self._current_progress_m = float(feedback.route_progress_m)
            self._speed_mps = float(feedback.speed_mps)
            self._last_observation_id = feedback.observation_id
            self._last_obstacle_blocks = _obstacle_blocks(feedback.obstacle_action)

            if self._state in TERMINAL_STATES or self._state in (
                MissionState.WAITING_FOR_PLAN,
                MissionState.PAUSED,
            ):
                self._emit_all(events)
                return action

            if self._state == MissionState.READY:
                if self._last_obstacle_blocks:
                    previous = self._state
                    self._state = MissionState.BLOCKED
                    self._stop_reason = "obstacle_stop"
                    self._obstacle_clear_since = None
                    events.append(self._event(
                        "state_transition", feedback.timestamp,
                        from_state=previous.value, to_state=self._state.value,
                        reason="obstacle_stop",
                    ))
                    self._emit_all(events)
                    return action
                previous = self._state
                self._state = MissionState.EXECUTING
                events.append(self._event(
                    "state_transition", feedback.timestamp,
                    from_state=previous.value, to_state=self._state.value,
                    reason="observation_ready",
                ))

            if self._state == MissionState.BLOCKED:
                if self._last_obstacle_blocks:
                    # 任一帧重新识别到障碍都从零开始计时。
                    self._obstacle_clear_since = None
                    self._emit_all(events)
                    return action
                if self._obstacle_clear_since is None:
                    self._obstacle_clear_since = float(feedback.timestamp)
                    events.append(self._event(
                        "obstacle_clear_pending", feedback.timestamp,
                        clear_hold_s=self.obstacle_clear_hold_s,
                    ))
                    self._emit_all(events)
                    return action
                if (
                    feedback.timestamp - self._obstacle_clear_since
                    < self.obstacle_clear_hold_s
                ):
                    self._emit_all(events)
                    return action
                previous = self._state
                self._state = MissionState.EXECUTING
                self._stop_reason = None
                self._obstacle_clear_since = None
                events.append(self._event(
                    "state_transition", feedback.timestamp,
                    from_state=previous.value, to_state=self._state.value,
                    reason="obstacle_cleared",
                    clear_hold_s=self.obstacle_clear_hold_s,
                ))

            if self._state == MissionState.EXECUTING:
                dwelling = (
                    self.route_active
                    and self._route_status is not None
                    and self._route_status.state == "dwelling"
                )
                if feedback.review_hold and not self._last_obstacle_blocks and not dwelling:
                    # 冻结下一段技能的进度；进站停留期间不冻结，否则复查窗口内
                    # 逐帧 route_state 会停在 arriving，把实到 dwell 记短
                    # （2026-12-07 实测 sports-field 记成 4.5 s）。
                    self._emit_all(events)
                    return action
                if self.route_active:
                    if self._last_obstacle_blocks:
                        previous = self._state
                        self._state = MissionState.BLOCKED
                        self._stop_reason = "obstacle_stop"
                        self._obstacle_clear_since = None
                        events.append(self._event(
                            "state_transition", feedback.timestamp,
                            from_state=previous.value, to_state=self._state.value,
                            reason="obstacle_stop",
                        ))
                        self._emit_all(events)
                        return action
                    if feedback.ego_state is None:
                        self._state = MissionState.FAILED
                        self._failure_reason = "missing_ego_state"
                        self._stop_reason = "missing_ego_state"
                        events.append(self._event(
                            "state_transition", feedback.timestamp,
                            from_state=MissionState.EXECUTING.value,
                            to_state=self._state.value,
                            reason="missing_ego_state",
                        ))
                        self._emit_all(events)
                        return action
                    assert self._route_sequence is not None
                    try:
                        action, status = self._route_sequence.step(
                            feedback.ego_state,
                            speed_mps=self._speed_mps,
                            now_s=float(feedback.timestamp),
                        )
                    except (RouteSkillError, TypeError, ValueError) as exc:
                        self._state = MissionState.FAILED
                        self._failure_reason = "route_skill_error"
                        self._stop_reason = "route_skill_error"
                        approach = None
                        try:
                            approach = self._route_sequence.approach_diagnostics().get("active")
                        except Exception:  # 诊断永远不能影响失败路径本身
                            approach = None
                        events.append(self._event(
                            "state_transition", feedback.timestamp,
                            from_state=MissionState.EXECUTING.value,
                            to_state=self._state.value,
                            reason="route_skill_error",
                            error=f"{type(exc).__name__}: {exc}",
                            approach=approach,
                        ))
                        self._emit_all(events)
                        return _stop_action()
                    self._route_status = status
                    self._current_progress_m = float(status.progress_m)
                    history = self._route_sequence.history()
                    for record in history[self._route_legs_recorded:]:
                        events.append(self._event(
                            "route_leg_finished",
                            feedback.timestamp,
                            **record,
                        ))
                    self._route_legs_recorded = len(history)
                    if self._route_sequence.finished:
                        previous = self._state
                        self._state = MissionState.STOPPING
                        self._goal_reached_at = float(feedback.timestamp)
                        self._stop_reason = "goal_reached"
                        events.append(self._event(
                            "state_transition", feedback.timestamp,
                            from_state=previous.value, to_state=self._state.value,
                            reason="goal_reached",
                            target_progress_m=self._target_progress_m,
                            current_progress_m=self._current_progress_m,
                        ))
                    self._emit_all(events)
                    return action

                assert self._target_progress_m is not None
                remaining = self._target_progress_m - self._current_progress_m
                if remaining <= 0.0:
                    previous = self._state
                    self._state = MissionState.STOPPING
                    self._goal_reached_at = float(feedback.timestamp)
                    self._stop_reason = "goal_reached"
                    events.append(self._event(
                        "state_transition", feedback.timestamp,
                        from_state=previous.value, to_state=self._state.value,
                        reason="goal_reached",
                        target_progress_m=self._target_progress_m,
                        current_progress_m=self._current_progress_m,
                    ))
                    self._emit_all(events)
                    return action
                if self._last_obstacle_blocks:
                    previous = self._state
                    self._state = MissionState.BLOCKED
                    self._stop_reason = "obstacle_stop"
                    self._obstacle_clear_since = None
                    events.append(self._event(
                        "state_transition", feedback.timestamp,
                        from_state=previous.value, to_state=self._state.value,
                        reason="obstacle_stop",
                    ))
                    self._emit_all(events)
                    return action
                action = self.rule.action(remaining, self._speed_mps)
                self._emit_all(events)
                return action

            if self._state == MissionState.STOPPING:
                if self._speed_mps <= self.standstill_mps:
                    if self._standstill_since is None:
                        self._standstill_since = float(feedback.timestamp)
                        self._standstill_started_at = float(feedback.timestamp)
                        events.append(self._event(
                            "standstill_detected", feedback.timestamp,
                            stop_reason=self._stop_reason,
                        ))
                    elif (
                        feedback.timestamp - self._standstill_since
                        >= self.standstill_hold_s
                    ):
                        previous = self._state
                        self._state = MissionState.SUCCEEDED
                        self._succeeded_at = float(feedback.timestamp)
                        if self._target_progress_m is not None:
                            self._overshoot_m = max(
                                self._current_progress_m - self._target_progress_m,
                                0.0,
                            )
                        events.append(self._event(
                            "state_transition", feedback.timestamp,
                            from_state=previous.value, to_state=self._state.value,
                            reason="standstill_confirmed",
                            standstill_started_at=self._standstill_started_at,
                            overshoot_m=self._overshoot_m,
                        ))
                else:
                    if self._standstill_since is not None:
                        events.append(self._event(
                            "standstill_lost", feedback.timestamp,
                            speed_mps=self._speed_mps,
                        ))
                    self._standstill_since = None
                    self._standstill_started_at = None
                self._emit_all(events)
                return action

            # 未知状态：保持停车，绝不默认前进。
            self._emit_all(events)
            return action

    # ------------------------------------------------------------ 内部记录

    def _event(self, name: str, timestamp: float, **fields: Any) -> Dict[str, Any]:
        return {
            "event": name,
            "timestamp": float(timestamp),
            "mission_id": self.mission_id,
            "plan_id": self._plan.plan_id if self._plan is not None else None,
            **fields,
        }

    def _emit_all(self, events: List[Dict[str, Any]]) -> None:
        """追加到内部历史并回调；调用方可能已持有 RLock，允许重入。"""
        if not events:
            return
        with self._lock:
            self._events.extend(events)
            if len(self._events) > 256:
                del self._events[: len(self._events) - 256]
        if self._on_event is not None:
            for event in events:
                payload = dict(event)
                name = payload.pop("event")
                self._on_event(name, **payload)

    def describe(self) -> Dict[str, Any]:
        """影响任务的配置，写入 run meta，便于复现。"""
        return {
            "mission_rule": {
                "cruise_speed_mps": self.rule.cruise_speed_mps,
                "creep_speed_mps": self.rule.creep_speed_mps,
                "decel_mps2": self.rule.decel_mps2,
                "gain": self.rule.gain,
                "max_throttle": self.rule.max_throttle,
                "max_brake": self.rule.max_brake,
            },
            "standstill_mps": self.standstill_mps,
            "standstill_hold_s": self.standstill_hold_s,
            "obstacle_clear_hold_s": self.obstacle_clear_hold_s,
            "routes": self.routes.describe() if self.routes is not None else None,
            "stations": self.stations.describe() if self.stations is not None else None,
            "route_generator": self.route_generator.describe(),
            "route_follower": self.route_follower.describe(),
            "route_control_latency_s": self.route_control_latency_s,
        }


#: 供测试和外部检查使用：允许的技能集合。
SUPPORTED_MISSION_SKILLS: Tuple[str, ...] = tuple(
    sorted({"go_forward", "stop", *ROUTE_SKILLS})
)
