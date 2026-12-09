"""任务会话编排：预规划停车、规划超时、计划校验、AgentLoop 执行与总结。

这一层不 import carla，测试可以用 FakeEnv 完整跑一遍；真正的 CLI 只负责把
CarlaEnv、场景、Recorder 和规划器接起来。
"""

from __future__ import annotations

import math
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from concurrent.futures import TimeoutError as FutureTimeout
from typing import Any, Callable, Dict, Optional

from ..agent.loop import AgentLoop, ControlOverride
from ..config import (
    MISSION_OBSTACLE_CLEAR_HOLD_S,
    MISSION_PLAN_LATE_GRACE_S,
    MISSION_PLAN_MAX_S,
    MISSION_POST_FAILURE_HOLD_S,
)
from ..temporal.history import ObservationHistory
from ..vla.base import Action, Observation
from .adapter import MissionAdapter
from .campus_accept import plan_signature, signature_text
from .executor import MissionExecutor, MissionSnapshot
from .planner import PlannerUnavailable
from .review import MissionFeedbackLoop, bev_review_context
from .rule import MissionRule
from .schema import (
    MISSION_CONTRACT_VERSION,
    MISSION_PARSER_VERSION,
    MissionPlanParser,
    MissionRequest,
    MissionState,
    MissionValidator,
    PlanParseError,
    PlannerOutput,
)

_STOP = Action(throttle=0.0, brake=1.0, steer=0.0, intent="STOP")


def generate_mission_id(now: float | None = None) -> str:
    """运行器分配的任务身份；不允许模型载荷自带。"""
    stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
    return f"m-{stamp}-{uuid.uuid4().hex[:6]}"


def _outcome(snapshot: MissionSnapshot) -> str:
    state = MissionState(snapshot.state)
    if state == MissionState.SUCCEEDED:
        return "succeeded"
    if state == MissionState.REJECTED:
        return "plan_rejected"
    if state == MissionState.FAILED:
        return f"failed:{snapshot.failure_reason or 'unknown'}"
    if state == MissionState.ABORTED:
        return "aborted"
    if state == MissionState.BLOCKED:
        return "blocked_timeout"
    if state == MissionState.PAUSED:
        return "paused_timeout"
    if state == MissionState.STOPPING:
        return "stopping_timeout"
    if state == MissionState.WAITING_FOR_PLAN:
        return "no_plan"
    return "timeout"


def _record(recorder: Any, event: str, **fields: Any) -> None:
    if recorder is not None:
        recorder.write_mission({"event": event, **fields})


def run_mission_session(
    *,
    env: Any,
    runtime: Any = None,
    planner: Any,
    obstacle_adapter: Any,
    recorder: Any,
    instruction: str,
    mission_id: Optional[str] = None,
    max_plan_s: float = MISSION_PLAN_MAX_S,
    plan_late_grace_s: float = MISSION_PLAN_LATE_GRACE_S,
    max_duration_s: float = 120.0,
    post_failure_hold_s: float = MISSION_POST_FAILURE_HOLD_S,
    obstacle_clear_hold_s: float = MISSION_OBSTACLE_CLEAR_HOLD_S,
    max_inference_s: float = 5.0,
    max_observation_age_s: float = 1.0,
    pause_at_m: Optional[float] = None,
    resume_after_s: Optional[float] = None,
    rule: Optional[MissionRule] = None,
    routes: Any = None,
    stations: Any = None,
    route_generator: Any = None,
    route_follower: Any = None,
    required_plan: Any = None,
    tick_callback: Optional[Callable[[float], None]] = None,
    bev_bridge: Any = None,
    plan_history_frames: int = 1,
    mission_feedback: bool = False,
    feedback_timeout_s: float = 60.0,
    feedback_wait_budget_s: float = 60.0,
    feedback_arbitration_max_waits: int = 4,
    feedback_reask_heartbeat_s: float = 10.0,
    feedback_bev_bridge: Any = None,
) -> Dict[str, Any]:
    """跑一次任务会话；返回 ``mission`` 总结和底层 ``loop`` 统计。

    Args:
        required_plan: 本次任务要求的计划（``ParsedMissionPlan``）。给了以后，
            模型即使给出合法 JSON，只要技能身份序列不一致就不执行、判
            ``plan_not_required`` 失败——校园验收靠它避免「执行了一条意外路线」。
        tick_callback: 每个仿真步的额外回调（第三人称跟随等），不影响控制。
        bev_bridge: 可选只读 BEV 桥；结果进入 Observation.extra，不驱动控制。
        plan_history_frames: Qwen 规划前停车采集的前视历史帧数（1–4）。
        mission_feedback: 技能完成、保护停车和终态触发受限模型复查。
        feedback_bev_bridge: 停稳复查时采样六路目标级观测。
    """
    if max_plan_s <= 0.0:
        raise ValueError("规划超时必须为正数")
    if not math.isfinite(float(plan_late_grace_s)) or plan_late_grace_s < 0.0:
        raise ValueError("迟到规划收尾窗口必须是非负有限数")
    if max_duration_s <= 0.0 or post_failure_hold_s <= 0.0:
        raise ValueError("运行时长/失败保持时间必须为正数")
    if not 1 <= int(plan_history_frames) <= 4:
        raise ValueError("规划历史帧数必须在 1–4 之间")
    plan_history_frames = int(plan_history_frames)
    if not instruction or not isinstance(instruction, str):
        raise ValueError("任务 instruction 必须是非空字符串")
    if not math.isfinite(feedback_timeout_s) or feedback_timeout_s <= 0.0:
        raise ValueError("反馈超时必须为正有限数")
    if not math.isfinite(feedback_wait_budget_s) or feedback_wait_budget_s <= 0.0:
        raise ValueError("反馈等待预算必须为正有限数")
    if int(feedback_arbitration_max_waits) < 1:
        raise ValueError("仲裁前的最大等待次数必须是正整数")
    if not math.isfinite(feedback_reask_heartbeat_s) or feedback_reask_heartbeat_s <= 0.0:
        raise ValueError("复查重问心跳必须为正有限数")
    if mission_feedback and not callable(getattr(planner, "review", None)):
        raise ValueError("任务反馈需要实现 review() 的规划器")
    if feedback_bev_bridge is not None and not mission_feedback:
        raise ValueError("反馈 BEV 需要启用任务反馈")

    mission_id = mission_id or generate_mission_id()
    parser = MissionPlanParser()
    validator = MissionValidator()
    mission_events: list[Dict[str, Any]] = []
    feedback_loop: Optional[MissionFeedbackLoop] = None

    def on_event(event_type: str, **fields: Any) -> None:
        if feedback_loop is not None:
            feedback_loop.note_event(event_type, **fields)
        mission_events.append({"event": event_type, **fields})
        _record(recorder, event_type, **fields)

    executor = MissionExecutor(
        mission_id,
        rule=rule or MissionRule(),
        on_event=on_event,
        obstacle_clear_hold_s=obstacle_clear_hold_s,
        routes=routes,
        stations=stations,
        route_generator=route_generator,
        route_follower=route_follower,
        route_control_latency_s=max_observation_age_s,
    )

    # 1) 规划期间保持停车；多图模式逐帧保存真实前视历史，不能重复同一张图。
    requires_image = getattr(planner, "requires_image", False)
    if plan_history_frames > 1 and not requires_image:
        raise ValueError("只有需要图像的规划器才能启用规划历史帧")
    read_planning_image = getattr(env, "planning_observation", None)
    history = (
        ObservationHistory(max_observations=plan_history_frames)
        if plan_history_frames > 1 else None
    )
    history_image_files: list[str] = []
    sensor_frame = None
    capture_count = plan_history_frames if requires_image else 1
    for capture_index in range(capture_count):
        if requires_image and callable(read_planning_image):
            pre, sensor_frame, observation_timestamp = read_planning_image(_STOP)
        else:
            pre = env.tick(_STOP)
            observation_timestamp = float(pre.timestamp)
            ego_state = getattr(pre, "ego_state", None)
            sensor_frame = getattr(ego_state, "frame", None)
        pre_obs = "obs-mission-preplan-%06d" % (capture_index + 1)
        recorder.write(pre, _STOP, decision={
            "action_source": "mission_preplan_hold",
            "observation_id": pre_obs,
            "observation_timestamp": observation_timestamp,
            "watchdog_reason": None,
            "mission_id": mission_id,
            "mission_state": MissionState.WAITING_FOR_PLAN.value,
        })
        if history is not None:
            history.append(Observation(
                timestamp=float(observation_timestamp),
                frame=pre.frame,
                speed_mps=float(pre.speed_mps),
                instruction=instruction,
                extra={"observation_id": pre_obs, "sensor_frame": sensor_frame},
            ), observation_id=pre_obs)
    allowed_skills = ["go_forward", "stop"]
    if routes is not None:
        allowed_skills.append("follow_route")
    if routes is not None and stations is not None:
        allowed_skills.append("stop_at_station")
    request = MissionRequest(
        mission_id=mission_id,
        instruction=instruction,
        observation_id=pre_obs,
        observation_timestamp=observation_timestamp,
        frame=pre.frame,
        route_progress_m=float(pre.progress_m),
        speed_mps=float(pre.speed_mps),
        state=MissionState.WAITING_FOR_PLAN,
        allowed_skills=tuple(allowed_skills),
        route_ids=tuple(routes.ids()) if routes is not None else (),
        station_ids=tuple(stations.ids()) if stations is not None else (),
        history=history.batch() if history is not None else None,
        min_distance_m=parser.min_distance_m,
        max_distance_m=parser.max_distance_m,
    )

    image_file: Optional[str] = None
    planning_error: Optional[str] = None
    try:
        if history is not None:
            for index, entry in enumerate(request.history.entries, 1):
                history_image_files.append(recorder.save_mission_image(
                    entry.observation.frame,
                    f"{mission_id}_preplan_{index:02d}",
                ))
            image_file = history_image_files[-1]
        elif requires_image:
            image_file = recorder.save_mission_image(
                pre.frame, f"{mission_id}_preplan"
            )
    except Exception as exc:  # noqa: BLE001 - 图像缺失必须失败停车
        planning_error = f"image_save_error: {type(exc).__name__}: {exc}"

    try:
        planner_desc = planner.describe()
    except Exception as exc:  # noqa: BLE001 - 描述失败不阻断，但留痕
        planner_desc = {"describe_error": f"{type(exc).__name__}: {exc}"}

    _record(
        recorder,
        "plan_submitted",
        mission_id=mission_id,
        instruction=instruction,
        observation_id=pre_obs,
        observation_timestamp=observation_timestamp,
        sensor_frame=sensor_frame,
        route_progress_m=request.route_progress_m,
        speed_mps=request.speed_mps,
        image_file=image_file,
        history_image_files=history_image_files,
        history=(request.history.metadata() if request.history is not None else None),
        planner=planner_desc,
        max_plan_s=max_plan_s,
    )

    # 2) 规划（独立超时）。超时/异常后车辆保持 STOP。
    output: Optional[PlannerOutput] = None
    raw_text: Optional[str] = None
    plan_latency_ms: Optional[float] = None
    accepted_at_s: Optional[float] = None
    plan_worker: Optional[Dict[str, Any]] = None
    plan_state: Dict[str, Any] = {
        "timed_out": False,
        "done": False,
        "late_recorded": False,
        "started": time.monotonic(),
        "future": None,
    }
    plan_callback_lock = threading.Lock()

    def _safe_mission_record(record: Dict[str, Any]) -> bool:
        if recorder is None or getattr(recorder, "closed", False):
            return False
        try:
            recorder.write_mission(record)
            return True
        except Exception:  # noqa: BLE001 - 迟到记录不能反向影响控制
            return False

    if planning_error is None:
        pool = ThreadPoolExecutor(max_workers=1)
        future = None

        def _on_plan_done(fut) -> None:
            """超时后迟到结果只写 missions.jsonl，绝不交给执行器。"""
            with plan_callback_lock:
                plan_state["done"] = True
                if not plan_state["timed_out"] or plan_state["late_recorded"]:
                    return
                record: Dict[str, Any] = {
                    "event": "plan_late_discarded",
                    "mission_id": mission_id,
                    "revision": 1,
                    "proposed_plan_id": f"{mission_id}-p1",
                    "worker": "thread_after_timeout",
                    "process_exit": "not_guaranteed",
                    "max_plan_s": max_plan_s,
                }
                try:
                    late_output = fut.result()
                except BaseException as exc:  # noqa: BLE001 - 迟到异常也要留痕
                    record.update({
                        "status": "error",
                        "error": f"{type(exc).__name__}: {exc}",
                    })
                else:
                    if isinstance(late_output, PlannerOutput):
                        record.update({
                            "status": "ok",
                            "raw_text": late_output.text,
                            "planner_type": late_output.planner_type,
                            "model_id": late_output.model_id,
                            "model_revision": late_output.model_revision,
                            "model_commit_hash": late_output.model_commit_hash,
                            "prompt_version": late_output.prompt_version,
                            "runtime_versions": late_output.runtime_versions,
                            "latency_ms": late_output.latency_ms,
                            "input_metadata": late_output.input_metadata,
                        })
                    else:
                        record.update({
                            "status": "invalid_result",
                            "result_type": type(late_output).__name__,
                        })
                plan_state["late_recorded"] = _safe_mission_record(record)

        try:
            future = pool.submit(planner.plan, request)
            plan_state["future"] = future
            future.add_done_callback(_on_plan_done)
            output = future.result(timeout=max_plan_s)
        except FutureTimeout:
            plan_state["timed_out"] = True
            planning_error = "plan_timeout"
            # result() 超时与 worker 完成可能只差一个调度窗口；已经完成的结果
            # 也要按迟到结果记录，不能静默丢掉。
            if future is not None and future.done():
                _on_plan_done(future)
            _record(
                recorder,
                "plan_timeout",
                mission_id=mission_id,
                max_plan_s=max_plan_s,
                worker_alive=bool(future is not None and not future.done()),
                process_exit="not_guaranteed",
            )
        except PlannerUnavailable as exc:
            planning_error = f"planner_unavailable: {exc}"
        except Exception as exc:  # noqa: BLE001 - 模型异常必须安全停车
            planning_error = f"planner_error: {type(exc).__name__}: {exc}"
        finally:
            done = bool(future.done()) if future is not None else True
            plan_worker = {
                "timed_out": bool(plan_state["timed_out"]),
                "done": done,
                "late_recorded": bool(plan_state["late_recorded"]),
                "left_running": bool(plan_state["timed_out"] and not done),
                "late_grace_s": float(plan_late_grace_s),
                "elapsed_ms": round((time.monotonic() - plan_state["started"]) * 1000.0, 1),
                "process_exit": "not_guaranteed",
            }
            pool.shutdown(wait=False, cancel_futures=True)

    if output is not None and not isinstance(output, PlannerOutput):
        planning_error = f"planner_error: 返回类型 {type(output).__name__}"
        output = None
    if output is None and planning_error is None:
        planning_error = "planner_error: 规划器返回空结果"

    if output is not None:
        raw_text = output.text
        plan_latency_ms = output.latency_ms
        _record(
            recorder,
            "plan_raw",
            mission_id=mission_id,
            raw_text=raw_text,
            planner_type=output.planner_type,
            model_id=output.model_id,
            model_revision=output.model_revision,
            model_commit_hash=output.model_commit_hash,
            prompt_version=output.prompt_version,
            runtime_versions=output.runtime_versions,
            started_at_wall=output.started_at_wall,
            ended_at_wall=output.ended_at_wall,
            decode_config=output.decode_config,
            cuda_max_memory_mb=output.cuda_max_memory_mb,
            input_metadata=output.input_metadata,
            history_image_files=history_image_files,
        )

    validated = None
    required_mismatch: Optional[Dict[str, Any]] = None
    if planning_error is None and output is not None:
        try:
            parsed = parser.parse(output.text)
            _record(
                recorder,
                "plan_parsed",
                mission_id=mission_id,
                plan=parsed.canonical(),
                parser_version=MISSION_PARSER_VERSION,
                normalization=parsed.normalization,
            )
            accepted_at_s = float(env.world_time)
            validated = validator.validate(
                parsed,
                request,
                output,
                mission_id=mission_id,
                plan_id=f"{mission_id}-p1",
                revision=1,
                accepted_at_s=accepted_at_s,
            )
        except PlanParseError as exc:
            planning_error = f"plan_rejected:{exc.code}"
            executor.reject(exc.code, now_s=float(env.world_time))
            _record(
                recorder,
                "plan_rejected",
                mission_id=mission_id,
                error_code=exc.code,
                error=str(exc),
                raw_text=raw_text,
            )
        else:
            # 要求的计划与模型计划不一致：不执行，保持停车并判失败。
            # 这里比较的是「技能身份序列」，不比 dwell／半径等默认参数。
            if required_plan is not None:
                actual_sig = plan_signature(validated.payload)
                required_sig = plan_signature(required_plan)
                required_plan_matches = actual_sig == required_sig
                if not required_plan_matches:
                    required_mismatch = {
                        "required": signature_text(required_sig),
                        "actual": signature_text(actual_sig),
                    }
                    planning_error = "plan_not_required"
                    executor.reject("plan_not_required", now_s=float(env.world_time))
                    _record(
                        recorder,
                        "plan_rejected",
                        mission_id=mission_id,
                        error_code="plan_not_required",
                        error=(
                            "模型计划与本次任务要求的路线／站点顺序不一致："
                            f"{required_mismatch['actual']} != {required_mismatch['required']}"
                        ),
                        required_plan=required_sig,
                        actual_plan=actual_sig,
                        raw_text=raw_text,
                    )
            if required_mismatch is None:
                try:
                    executor.submit(
                        validated,
                        start_progress_m=request.route_progress_m,
                        now_s=float(env.world_time),
                        ego_state=getattr(pre, "ego_state", None),
                    )
                except Exception as exc:  # noqa: BLE001 - 状态机异常也必须停车留痕
                    planning_error = (
                        f"mission_state_error: {type(exc).__name__}: {exc}"
                    )
                    executor.fail("mission_state_error", now_s=float(env.world_time))
                    _record(
                        recorder,
                        "plan_rejected",
                        mission_id=mission_id,
                        error_code="mission_state_error",
                        error=str(exc),
                        raw_text=raw_text,
                    )
                else:
                    _record(
                        recorder,
                        "plan_accepted",
                        mission_id=mission_id,
                        plan=validated.as_dict(),
                        image_file=image_file,
                        route_progress_m=request.route_progress_m,
                        speed_mps=request.speed_mps,
                        plan_latency_ms=plan_latency_ms,
                        plan_observation_age_s=max(
                            0.0, accepted_at_s - request.observation_timestamp
                    ),
                )

    if planning_error is not None and executor.state == MissionState.WAITING_FOR_PLAN:
        reason = planning_error.split(":", 1)[0]
        executor.fail(reason, now_s=float(env.world_time))
        _record(
            recorder,
            "planning_failed",
            mission_id=mission_id,
            error=planning_error,
        )

    # 3) 规划合法后执行；失败时只跑一段 STOP 作为证据，不移动。
    serialize_review_inference = planner_desc.get("worker_mode") == "spawn_main_thread"

    def read_review_bev(result: Any) -> dict:
        if feedback_bev_bridge is not bev_bridge or serialize_review_inference:
            feedback_bev_bridge.update()
        return bev_review_context(
            feedback_bev_bridge.context(result)["bev"], max_observation_age_s,
        )

    if mission_feedback and not executor.is_terminal:
        def save_review_image(frame: Any, name: str) -> Optional[str]:
            save = getattr(recorder, "save_mission_image", None)
            return save(frame, name) if save is not None else None

        feedback_loop = MissionFeedbackLoop(
            executor, planner.review, on_event, save_review_image, instruction,
            timeout_s=feedback_timeout_s, max_observation_age_s=max_observation_age_s,
            read_bev=read_review_bev if feedback_bev_bridge is not None else None,
            serialize_inference=serialize_review_inference,
            wait_budget_s=feedback_wait_budget_s,
            arbitration_max_waits=feedback_arbitration_max_waits,
            reask_heartbeat_s=feedback_reask_heartbeat_s,
        )
    adapter = MissionAdapter(
        executor, obstacle_adapter, rule=executor.rule,
        review_hold=feedback_loop.holding if feedback_loop is not None else None,
    )
    pause_triggered = False
    pause_started: Optional[float] = None
    resume_done = False

    def mission_override() -> Optional[ControlOverride]:
        """只有 EXECUTING 允许旧动作继续；其余状态一律强制 STOP。"""
        state = executor.state
        review_hold = feedback_loop is not None and feedback_loop.holding()
        if state == MissionState.EXECUTING and not review_hold:
            return None
        plan = executor.plan
        snapshot = executor.snapshot()
        discard = state in (
            MissionState.WAITING_FOR_PLAN,
            MissionState.PAUSED,
            MissionState.REJECTED,
            MissionState.ABORTED,
            MissionState.FAILED,
        )
        return ControlOverride(
            action=Action(
                throttle=0.0,
                brake=1.0,
                steer=0.0,
                intent="STOP",
                meta={
                    "mission_id": mission_id,
                    "plan_id": plan.plan_id if plan is not None else None,
                    "mission_state": state.value,
                    # 复查 hold 期间逐帧也要带路线状态，否则验收按帧统计 dwell 时
                    # 会把 hold 窗口整段漏掉（2026-12-07 实测 5 s 记成 1.9 s）。
                    "route_state": snapshot.route_state,
                    "route_target": snapshot.route_target,
                    "route_leg_index": snapshot.route_leg_index,
                    "route_dwell_left_s": snapshot.route_dwell_left_s,
                    "route_control_latency_s": executor.route_control_latency_s,
                    "mission_remaining_m": snapshot.remaining_m,
                    "mission_progress_m": snapshot.current_progress_m,
                },
            ),
            action_source="mission_supervisor",
            reason=(
                "mission_review" if state == MissionState.EXECUTING
                else f"mission_{state.value.lower()}"
            ),
            # READY/BLOCKED/STOPPING 仍要接收执行器反馈，才能进入 EXECUTING、
            # 解除阻断或确认停稳；只有暂停/中止/失败才让旧结果失效。
            discard_inference=discard,
        )

    def on_tick(sim_time: float) -> None:
        nonlocal pause_triggered, pause_started, resume_done
        if runtime is not None:
            runtime.update(sim_time)
        if bev_bridge is not None and not (
            serialize_review_inference and feedback_loop is not None and feedback_loop.holding()
        ):
            bev_bridge.update()
        if tick_callback is not None:
            # 第三人称跟随只摆相机，不参与控制；异常也不该打断验收。
            try:
                tick_callback(sim_time)
            except Exception:  # noqa: BLE001 - 视角失败不影响任务安全
                pass
        if (
            pause_at_m is not None
            and not pause_triggered
            and executor.snapshot().current_progress_m >= float(pause_at_m)
        ):
            if executor.command("pause", source="supervisor_cli", now_s=sim_time):
                pause_triggered = True
                pause_started = float(sim_time)
        if (
            pause_started is not None
            and not resume_done
            and resume_after_s is not None
            and sim_time - pause_started >= float(resume_after_s)
        ):
            if executor.command("resume", source="supervisor_cli", now_s=sim_time):
                resume_done = True

    loop = AgentLoop(
        env,
        adapter,
        instruction=instruction,
        recorder=recorder,
        max_inference_s=max_inference_s,
        max_observation_age_s=max_observation_age_s,
        on_tick=on_tick,
        control_override=mission_override,
        on_applied=feedback_loop.on_applied if feedback_loop is not None else None,
        on_inference_health=feedback_loop.on_inference_health if feedback_loop is not None else None,
        allow_inference_submission=(
            feedback_loop.allow_inference_submission if feedback_loop is not None else None
        ),
        observation_context=(bev_bridge.context if bev_bridge is not None else None),
        initial_action=Action(
            throttle=0.0,
            brake=1.0,
            steer=0.0,
            intent="STOP",
            meta={
                "mission_id": mission_id,
                "plan_id": executor.plan.plan_id if executor.plan is not None else None,
                "mission_state": executor.state.value,
            },
        ),
    )

    try:
        if executor.is_terminal:
            loop_stats = loop.run(post_failure_hold_s)
        else:
            loop_stats = loop.run(
                max_duration_s,
                stop_when=lambda: (
                    executor.is_terminal and (feedback_loop is None or not feedback_loop.holding())
                ),
            )
    finally:
        if feedback_loop is not None:
            feedback_loop.close()

    if not executor.is_terminal:
        _record(
            recorder,
            "run_timeout",
            mission_id=mission_id,
            timestamp=float(env.world_time),
            state=executor.state.value,
            max_duration_s=max_duration_s,
        )

    snapshot = executor.snapshot()
    outcome = _outcome(snapshot)
    if plan_worker is not None:
        pending_future = plan_state.get("future")
        if (
            plan_worker["timed_out"]
            and pending_future is not None
            and not pending_future.done()
            and plan_late_grace_s > 0.0
        ):
            try:
                pending_future.result(timeout=plan_late_grace_s)
            except Exception:
                pass
        if pending_future is not None and pending_future.done():
            _on_plan_done(pending_future)
        done = bool(pending_future.done()) if pending_future is not None else plan_worker["done"]
        plan_worker.update({
            "done": done,
            "late_recorded": bool(plan_state["late_recorded"]),
            "left_running": bool(plan_worker["timed_out"] and not done),
            "elapsed_ms": round((time.monotonic() - plan_state["started"]) * 1000.0, 1),
        })
        if plan_worker["left_running"]:
            _record(
                recorder,
                "plan_worker_left_running",
                mission_id=mission_id,
                revision=1,
                elapsed_ms=plan_worker["elapsed_ms"],
                process_exit="not_guaranteed",
                note="Python thread cannot be killed; os._exit is not lifecycle management",
            )
    mission_summary = {
        "mission_id": mission_id,
        "plan_id": snapshot.plan_id,
        "planner_type": getattr(planner, "planner_type", "unknown"),
        "realtime_vlm": getattr(planner, "planner_type", None) == "qwen",
        "instruction": instruction,
        "image_file": image_file,
        "history_image_files": history_image_files,
        "plan_history": request.history.metadata() if request.history is not None else None,
        "planning_sensor_frame": sensor_frame,
        "planning_observation_timestamp": observation_timestamp,
        "raw_text": raw_text,
        "parser_version": MISSION_PARSER_VERSION,
        "normalization": validated.normalization if validated is not None else None,
        "validated_plan": validated.as_dict() if validated is not None else None,
        "executed_plan": (
            executor.plan.as_dict() if executor.plan is not None else None
        ),
        "plan_error": planning_error,
        "required_plan": (
            required_plan.canonical() if required_plan is not None else None
        ),
        "required_plan_matches": (
            None if required_plan is None else required_mismatch is None and validated is not None
        ),
        "plan_latency_ms": plan_latency_ms,
        "model_commit_hash": output.model_commit_hash if output is not None else None,
        "runtime_versions": output.runtime_versions if output is not None else None,
        "plan_observation_age_s": (
            max(0.0, accepted_at_s - request.observation_timestamp)
            if accepted_at_s is not None else None
        ),
        "outcome": outcome,
        "mission_succeeded": snapshot.state == MissionState.SUCCEEDED.value,
        "final_state": snapshot.state,
        "start_progress_m": snapshot.start_progress_m,
        "target_progress_m": snapshot.target_progress_m,
        "final_progress_m": snapshot.current_progress_m,
        "remaining_m": snapshot.remaining_m,
        "route_state": snapshot.route_state,
        "route_target": snapshot.route_target,
        "route_leg_index": snapshot.route_leg_index,
        "route_dwell_left_s": snapshot.route_dwell_left_s,
        "route_history": executor.route_history,
        "route_approach": executor.route_approach,
        "goal_reached_at": snapshot.goal_reached_at,
        "standstill_started_at": snapshot.standstill_started_at,
        "succeeded_at": snapshot.succeeded_at,
        "overshoot_m": snapshot.overshoot_m,
        "stop_reason": snapshot.stop_reason,
        "failure_reason": snapshot.failure_reason,
        "collision": int(loop_stats.get("collisions", 0)) > 0,
        "protection_frames": int(loop_stats.get("watchdog_frames", 0)),
        "supervisor_frames": int(loop_stats.get("supervisor_frames", 0)),
        "supervisor_discards": int(loop_stats.get("supervisor_discards", 0)),
        "plan_worker": plan_worker,
        "mission_config": {
            **executor.describe(),
            "mission_contract_version": MISSION_CONTRACT_VERSION,
            "mission_parser_version": MISSION_PARSER_VERSION,
            "min_distance_m": parser.min_distance_m,
            "max_distance_m": parser.max_distance_m,
            "max_plan_observation_age_s": validator.max_observation_age_s,
            "max_plan_s": max_plan_s,
            "plan_history_frames": plan_history_frames,
            "plan_late_grace_s": float(plan_late_grace_s),
            "post_failure_hold_s": post_failure_hold_s,
            "max_inference_s": max_inference_s,
            "max_observation_age_s": max_observation_age_s,
        },
        "events": list(mission_events),
        "planner": planner_desc,
    }
    if mission_feedback:
        mission_summary["feedback_enabled"] = True
        mission_summary["feedback_timeout_s"] = feedback_timeout_s
        mission_summary["feedback_wait_budget_s"] = feedback_wait_budget_s
        if feedback_loop is not None:
            mission_summary["feedback"] = feedback_loop.summary()
        if planner_desc.get("worker_mode") == "spawn_main_thread":
            mission_summary["planner"] = planner.describe()
        if feedback_bev_bridge is not None:
            mission_summary["feedback_bev"] = {
                **feedback_bev_bridge.summary(),
                "control_role": "mission_feedback",
            }
    _record(recorder, "summary", **mission_summary)
    return {
        "mission": mission_summary,
        "loop": loop_stats,
        "bev": bev_bridge.summary() if bev_bridge is not None else None,
    }
