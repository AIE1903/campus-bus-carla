"""任务层的路线／车站技能运行时：``follow_route`` 与 ``stop_at_station`` 的状态机。

为什么单独一层
--------------
``campus_vla.traj`` 给的是纯几何（轨迹 + 纯追踪 + 到站判定），
``MissionExecutor`` 管的是任务状态（READY／EXECUTING／SUCCEEDED…）。
把「开到站 → 停稳 → 停留 → 再起步」塞进任何一边都会污染它：
执行器不该知道纵向加速度，几何层不该知道任务终态。

本模块因此只做一件事：**把一条技能变成一个可推进的小状态机**，输入是
「我在哪、多快、现在几点」，输出是「这一帧给什么动作、现在处于哪个阶段」。

阶段
----
- ``driving``：沿轨迹行驶（动作来自 ``PurePursuitFollower``）；
- ``arriving``：已进入判定半径但还没停稳（继续减速，仍由跟随器给动作）；
- ``dwelling``：已停稳，计时停留，动作固定为 STOP；
- ``done``：停留结束（或 ``follow_route`` 到达路线终点），交给上层决定成功／下一步。

``RouteSkillSequence`` 支持多段串联：前一段 ``done`` 后，用**当前位姿**重建下一段
轨迹继续开——这才是「dwell 后起步」的实际含义。计划解析器只把有序路线技能交给
这里；直线／停止技能仍保持单技能语义。

不做的事
--------
- 不在没有路线库／站点库时「猜」一条路线：id 查不到直接抛错，不会静默替换；
- 不判任务成败（执行器负责），不写记录（runner／recorder 负责）；
- 不处理障碍物：障碍由执行器的既有安全层拦，本模块的 STOP 只来自到站逻辑。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

from campus_vla.traj import (
    DEFAULT_MAX_SNAP_M,
    DEFAULT_STOP_SPEED_EPS_MPS,
    EgoTrajectory,
    PurePursuitFollower,
    Route,
    RouteLibrary,
    RouteTrajectoryGenerator,
    Station,
    StationLibrary,
    follow_route,
    stop_at_station,
)
from campus_vla.vla.base import Action
from .approach import ApproachRecorder

#: 进入「已停稳」的速度阈值；与 ``traj.should_stop`` 的默认值保持一致。
DEFAULT_ARRIVE_SPEED_EPS_MPS = DEFAULT_STOP_SPEED_EPS_MPS

#: ``follow_route`` 判定「到路线终点」的距离阈值（米）。
DEFAULT_ROUTE_END_EPS_M = 0.5


class RouteSkillError(RuntimeError):
    """技能无法执行：id 不存在、站点与路线不匹配、路线太短等。"""


@dataclass(frozen=True)
class RouteSkillSpec:
    """一段技能声明：要么跟路线，要么到站停。

    计划里的 ``MissionSkill`` 只带 id；这里的 spec 已经解析成具体的
    ``Route``／``Station`` 与目标弧长，执行时不再查库。
    """

    kind: str  # "follow_route" | "stop_at_station"
    route: Route
    station: Optional[Station] = None
    station_s_m: Optional[float] = None
    dwell_s: float = 0.0
    stop_radius_m: float = 5.0

    def target_label(self) -> str:
        if self.kind == "stop_at_station" and self.station is not None:
            return "station:%s" % self.station.station_id
        return "route:%s" % self.route.route_id


@dataclass(frozen=True)
class RouteSkillStatus:
    """一帧的技能状态，供记录与上层判定使用。"""

    state: str
    target: str
    progress_m: float
    distance_to_goal_m: float
    dwell_left_s: float
    leg_index: int

    @property
    def finished(self) -> bool:
        return self.state == "done"

    def to_dict(self) -> Dict[str, Any]:
        return {
            "state": self.state,
            "target": self.target,
            "progress_m": round(float(self.progress_m), 3),
            "distance_to_goal_m": round(float(self.distance_to_goal_m), 3),
            "dwell_left_s": round(float(self.dwell_left_s), 3),
            "leg_index": int(self.leg_index),
        }


def resolve_spec(
    skill: Any,
    routes: RouteLibrary,
    stations: Optional[StationLibrary] = None,
    *,
    generator: Optional[RouteTrajectoryGenerator] = None,
) -> RouteSkillSpec:
    """把计划里的技能解析成具体路线／站点。

    ``skill`` 可以是 ``MissionSkill``，也可以是带同名属性的对象（便于测试）。
    """
    name = str(getattr(skill, "name", ""))
    if name == "follow_route":
        route_id = getattr(skill, "route_id", None)
        if not route_id:
            raise RouteSkillError("follow_route 缺少 route_id")
        try:
            route = routes.get(str(route_id))
        except KeyError as exc:
            raise RouteSkillError(str(exc)) from exc
        return RouteSkillSpec(kind="follow_route", route=route)

    if name == "stop_at_station":
        if stations is None:
            raise RouteSkillError("stop_at_station 需要站点库，运行器没有注入")
        station_id = getattr(skill, "station_id", None)
        if not station_id:
            raise RouteSkillError("stop_at_station 缺少 station_id")
        try:
            station = stations.get(str(station_id))
        except (KeyError, ValueError) as exc:
            raise RouteSkillError(str(exc)) from exc
        route = routes.get(station.route_id)
        dwell = getattr(skill, "dwell_s", None)
        radius = getattr(skill, "stop_radius_m", None)
        spec = RouteSkillSpec(
            kind="stop_at_station",
            route=route,
            station=station,
            dwell_s=float(dwell) if dwell is not None else float(station.dwell_s),
            stop_radius_m=float(radius) if radius is not None else float(station.stop_radius_m),
        )
        # 立刻解析一次站点弧长：站点点错位置时在规划期就炸，而不是开到一半。
        try:
            object.__setattr__(spec, "station_s_m", station.resolved_s_m(route))
        except ValueError as exc:
            raise RouteSkillError(str(exc)) from exc
        return spec

    raise RouteSkillError("不支持的路线技能 %r" % (name,))


class RouteSkillController:
    """单段技能的运行时状态机。

    Args:
        spec: 已解析的技能。
        generator: 轨迹生成器；默认 ``RouteTrajectoryGenerator()``。
        follower: 跟随器；默认 ``PurePursuitFollower()``。
        arrive_speed_eps_mps: 判定「已停稳」的速度阈值。
        route_end_eps_m: ``follow_route`` 判定到达终点的距离阈值。
        control_latency_s: 旧观测与 hold-last 的延迟预算，用于末段制动余量。
    """

    def __init__(
        self,
        spec: RouteSkillSpec,
        *,
        generator: Optional[RouteTrajectoryGenerator] = None,
        follower: Optional[PurePursuitFollower] = None,
        arrive_speed_eps_mps: float = DEFAULT_ARRIVE_SPEED_EPS_MPS,
        route_end_eps_m: float = DEFAULT_ROUTE_END_EPS_M,
        max_snap_m: float = DEFAULT_MAX_SNAP_M,
        control_latency_s: float = 0.0,
    ) -> None:
        self.spec = spec
        self.generator = generator or RouteTrajectoryGenerator()
        self.follower = follower or PurePursuitFollower()
        self.arrive_speed_eps_mps = float(arrive_speed_eps_mps)
        self.route_end_eps_m = float(route_end_eps_m)
        if not math.isfinite(float(control_latency_s)) or control_latency_s < 0.0:
            raise ValueError("control_latency_s 必须是非负有限数")
        self.control_latency_s = float(control_latency_s)
        if max_snap_m <= 0.0:
            raise ValueError("max_snap_m 必须为正数")
        self.max_snap_m = float(max_snap_m)
        self._state = "driving"
        self._arrived_at_s: Optional[float] = None
        self._trajectory: Optional[EgoTrajectory] = None
        self._start_s_m: Optional[float] = None
        # 只读进站诊断：每帧被动采样，不参与动作决策。
        self._approach = ApproachRecorder()
        self._last_speed_mps = 0.0
        self._last_now_s = 0.0

    # ---- 构造 -------------------------------------------------------
    @property
    def trajectory(self) -> EgoTrajectory:
        if self._trajectory is None:
            raise RouteSkillError("轨迹还没生成：先调用 start(ego)")
        return self._trajectory

    def start(self, ego: Any) -> EgoTrajectory:
        """用当前位姿生成这一段的轨迹（每段只生成一次）。"""
        try:
            start_s, lateral = self.spec.route.project(
                float(getattr(ego, "x")), float(getattr(ego, "y"))
            )
            if abs(float(lateral)) > self.max_snap_m:
                raise RouteSkillError(
                    "自车距路线 %.3f m，超过最大吸附距离 %.3f m"
                    % (abs(float(lateral)), self.max_snap_m)
                )
            self._start_s_m = start_s
            if self.spec.kind == "stop_at_station":
                assert self.spec.station is not None
                plan = stop_at_station(
                    self.spec.route,
                    self.spec.station,
                    ego,
                    generator=self.generator,
                )
            else:
                plan = follow_route(
                    self.spec.route,
                    ego,
                    generator=self.generator,
                    stop_at_end=True,
                )
        except ValueError as exc:
            raise RouteSkillError(str(exc)) from exc
        self._trajectory = plan.trajectory
        self._state = "driving"
        self._arrived_at_s = None
        self._approach.reset(
            target=self.spec.target_label(),
            stop_radius_m=self._arrival_threshold(),
            control_latency_s=self.control_latency_s,
        )
        return self._trajectory

    # ---- 每帧 -------------------------------------------------------
    def step(
        self,
        ego: Any,
        *,
        speed_mps: float,
        now_s: float,
    ) -> Tuple[Action, RouteSkillStatus]:
        """推进一帧，返回动作与状态。"""
        if not math.isfinite(float(speed_mps)) or float(speed_mps) < 0.0:
            raise RouteSkillError("speed_mps 必须是非负有限数")
        if not math.isfinite(float(now_s)):
            raise RouteSkillError("now_s 必须是有限数")
        trajectory = self.trajectory
        x = float(getattr(ego, "x"))
        y = float(getattr(ego, "y"))
        s_local, _ = trajectory.project(x, y)
        remaining = max(0.0, trajectory.length_m - s_local)
        goal = trajectory.at(trajectory.length_m)
        goal_distance = math.hypot(float(goal.x) - x, float(goal.y) - y)
        speed = float(speed_mps)
        self._last_speed_mps = speed
        self._last_now_s = float(now_s)

        if self._state == "done":
            return self._tag(self._stop(), s_local, remaining, goal_distance), self._status(s_local, remaining, 0.0)

        if self._state == "dwelling":
            assert self._arrived_at_s is not None
            left = max(0.0, self.spec.dwell_s - (float(now_s) - self._arrived_at_s))
            if left <= 1e-6:
                self._state = "done"
                return self._tag(self._stop(), s_local, remaining, goal_distance), self._status(s_local, remaining, 0.0)
            return self._tag(self._stop(), s_local, remaining, goal_distance), self._status(s_local, remaining, left)

        # driving / arriving：投影到末端不等于物理上到达目标。
        projected_at_end = remaining <= self._arrival_threshold()
        near_goal = projected_at_end and goal_distance <= self._arrival_threshold()
        if projected_at_end and not near_goal and speed <= self.arrive_speed_eps_mps:
            raise RouteSkillError(
                "车辆已停稳但距目标 %.3f m，超过判定半径 %.3f m；可能已冲过目标"
                % (goal_distance, self._arrival_threshold())
            )
        if near_goal and speed <= self.arrive_speed_eps_mps:
            if self.spec.kind == "stop_at_station" and self.spec.dwell_s > 1e-6:
                self._state = "dwelling"
                self._arrived_at_s = float(now_s)
                return self._tag(self._stop(), s_local, remaining, goal_distance), self._status(s_local, remaining, self.spec.dwell_s)
            self._state = "done"
            return self._tag(self._stop(), s_local, remaining, goal_distance), self._status(s_local, remaining, 0.0)

        if near_goal:
            self._state = "arriving"
        elif self._state == "arriving":
            # 又被推远（例如倒车／滑移），回到 driving 重新收敛。
            self._state = "driving"

        # 旧控制动作在下一结果前仍可能执行，制动余量必须覆盖这段行驶距离。
        latency_margin = speed * self.control_latency_s
        allowed = math.sqrt(
            2.0 * float(self.generator.max_decel_mps2)
            * max(0.0, remaining - self._arrival_threshold() - latency_margin)
        )
        action = self.follower.compute(trajectory, ego, current_speed_mps=speed)
        if speed > allowed + 0.05:
            brake = min(1.0, 0.5 + (speed - allowed) * 0.3)
            action = Action(
                throttle=0.0,
                brake=brake,
                steer=action.steer,
                intent="BRAKE",
                meta=dict(action.meta),
            )
        return self._tag(action, s_local, remaining, goal_distance), self._status(s_local, remaining, 0.0)

    # ---- 内部 -------------------------------------------------------
    def _arrival_threshold(self) -> float:
        if self.spec.kind == "stop_at_station":
            return self.spec.stop_radius_m
        return self.route_end_eps_m

    def _tag(
        self, action: Action, s_local: float, remaining_m: float, goal_distance_m: float
    ) -> Action:
        """把记录需要的进度写进 ``Action.meta``；recorder 据此写 frames.jsonl。"""
        progress_m = float(self._start_s_m or 0.0) + float(s_local)
        action.meta.update({
            "route_progress_m": round(progress_m, 3),
            "station_remaining_m": (
                round(float(remaining_m), 3)
                if self.spec.kind == "stop_at_station" else None
            ),
            "goal_distance_m": round(float(goal_distance_m), 3),
            "skill_state": self._state,
            "skill_target": self.spec.target_label(),
            "skill_route_id": self.spec.route.route_id,
            "route_control_latency_s": self.control_latency_s,
            "skill_station_id": (
                self.spec.station.station_id if self.spec.station is not None else None
            ),
        })
        self._approach.sample(
            now_s=self._last_now_s,
            speed_mps=self._last_speed_mps,
            remaining_m=remaining_m,
            goal_distance_m=goal_distance_m,
            brake=float(getattr(action, "brake", 0.0) or 0.0),
        )
        return action

    def approach_summary(self) -> Optional[Dict[str, Any]]:
        """当前（或刚结束的）这一段的只读进站诊断。"""
        return self._approach.summary()

    def mark_approach_finished(self) -> None:
        """该段结束时的收尾采样，把停稳那一帧记进诊断。"""
        self._approach.finish(now_s=self._last_now_s, speed_mps=self._last_speed_mps)

    @staticmethod
    def _stop() -> Action:
        return Action(throttle=0.0, brake=1.0, steer=0.0, intent="STOP")

    def _status(
        self, s_local: float, remaining_m: float, dwell_left_s: float
    ) -> RouteSkillStatus:
        return RouteSkillStatus(
            state=self._state,
            target=self.spec.target_label(),
            progress_m=float(self._start_s_m or 0.0) + float(s_local),
            distance_to_goal_m=float(remaining_m),
            dwell_left_s=dwell_left_s,
            leg_index=0,
        )


class RouteSkillSequence:
    """多段技能串联：前一段 ``done`` 后，用当前位姿开始下一段。

    这是「dwell 后起步」的实现位置：``stop_at_station`` 的 dwell 走完 → 该段
    ``done`` → 切到下一段并重新 ``start(ego)``，于是车从静止重新起步。

    计划解析器与执行器负责把有序路线技能交给这里；直线／停止技能仍保持
    原有的单技能语义。
    """

    def __init__(
        self,
        specs: Sequence[RouteSkillSpec],
        *,
        generator: Optional[RouteTrajectoryGenerator] = None,
        follower: Optional[PurePursuitFollower] = None,
        control_latency_s: float = 0.0,
    ) -> None:
        if not specs:
            raise RouteSkillError("至少需要一段技能")
        self._specs = list(specs)
        self._control_latency_s = float(control_latency_s)
        self._controller = RouteSkillController(
            self._specs[0],
            generator=generator,
            follower=follower,
            control_latency_s=self._control_latency_s,
        )
        self._index = 0
        self._started = False
        self._history: List[Dict[str, Any]] = []
        self._approach_history: List[Dict[str, Any]] = []

    @property
    def current_index(self) -> int:
        return self._index

    @property
    def finished(self) -> bool:
        return self._index >= len(self._specs)

    @property
    def specs(self) -> Tuple[RouteSkillSpec, ...]:
        return tuple(self._specs)

    def start(self, ego: Any) -> None:
        if self.finished or self._started:
            return
        self._controller.start(ego)
        self._started = True

    def step(
        self, ego: Any, *, speed_mps: float, now_s: float
    ) -> Tuple[Action, RouteSkillStatus]:
        if self.finished:
            return Action(throttle=0.0, brake=1.0, intent="STOP"), RouteSkillStatus(
                state="done",
                target="none",
                progress_m=0.0,
                distance_to_goal_m=0.0,
                dwell_left_s=0.0,
                leg_index=self._index,
            )
        self.start(ego)

        action, status = self._controller.step(ego, speed_mps=speed_mps, now_s=now_s)
        leg_index = self._index
        if status.finished:
            self._controller.mark_approach_finished()
            record = {**status.to_dict(), "leg_index": leg_index}
            approach = self._controller.approach_summary()
            if approach is not None:
                record["approach"] = approach
                self._approach_history.append(approach)
            self._history.append(record)
            self._index += 1
            self._started = False
            if not self.finished:
                self._controller = RouteSkillController(
                    self._specs[self._index],
                    generator=self._controller.generator,
                    follower=self._controller.follower,
                    control_latency_s=self._control_latency_s,
                )
                self._controller.start(ego)
                self._started = True
        status = RouteSkillStatus(
            state=status.state,
            target=status.target,
            progress_m=status.progress_m,
            distance_to_goal_m=status.distance_to_goal_m,
            dwell_left_s=status.dwell_left_s,
            leg_index=leg_index,
        )
        return action, status

    def history(self) -> List[Dict[str, Any]]:
        return list(self._history)

    def approach_diagnostics(self) -> Dict[str, Any]:
        """只读进站诊断：已完成各段 ＋ 当前段（如果还没结束）。"""
        active = None
        if not self.finished:
            active = self._controller.approach_summary()
        return {
            "legs": [dict(item) for item in self._approach_history],
            "active": dict(active) if active is not None else None,
        }
