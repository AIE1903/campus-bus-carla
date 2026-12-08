"""跑一次 VLM 自然语言任务：CARLA + 任务规划器 + 现有安全底座。

示例：
    python scripts/run_mission.py --scenario mission_free_100 \
      --adapter yolo_rule --planner json \
      --mission-file missions/go_forward_100.json

    python scripts/run_mission.py --scenario mission_free_100 \
      --adapter yolo_rule --planner qwen \
      --instruction "沿当前直道前进100米，最后停稳"

``--planner json`` 是显式结构化对照/回退；同一个 run 不会静默切换规划器。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla import scenarios  # noqa: E402
from campus_vla.agent.faults import BlockOnceAdapter  # noqa: E402
from campus_vla.config import (  # noqa: E402
    MISSION_MAX_DISTANCE_M,
    MISSION_MAX_PLAN_OBSERVATION_AGE_S,
    MISSION_MIN_DISTANCE_M,
    MISSION_PLAN_LATE_GRACE_S,
    MISSION_OBSTACLE_CLEAR_HOLD_S,
    MISSION_PLAN_MAX_S,
    MISSION_POST_FAILURE_HOLD_S,
    MISSION_STANDSTILL_HOLD_S,
    MISSION_STANDSTILL_MPS,
)
from campus_vla.mission.campus_accept import (
    CampusGateError,
    LaunchFacts,
    require_launch,
)  # noqa: E402
from campus_vla.mission.executor import MissionExecutor  # noqa: E402
from campus_vla.mission.isolated_planner import IsolatedMissionPlanner, WORKER_LOG_NAME  # noqa: E402
from campus_vla.mission.planner import JsonMissionPlanner, PlannerUnavailable  # noqa: E402
from campus_vla.mission.qwen_planner import QwenMissionPlanner  # noqa: E402
from campus_vla.mission.review import REVIEW_MAX_RANGE_M  # noqa: E402
from campus_vla.mission.rule import MissionRule  # noqa: E402
from campus_vla.mission.runner import generate_mission_id, run_mission_session  # noqa: E402
from campus_vla.mission.schema import (  # noqa: E402
    MISSION_CONTRACT_VERSION,
    MISSION_PARSER_VERSION,
    MissionPlanParser,
)
from campus_vla.recorder import Recorder  # noqa: E402
from campus_vla.run_info import git_state  # noqa: E402
from campus_vla.traj import (  # noqa: E402
    PurePursuitFollower,
    RouteLibrary,
    RouteTrajectoryGenerator,
    StationLibrary,
)
from campus_vla.vla.registry import available, build  # noqa: E402


def _adapter_config(adapter) -> object:
    describe = getattr(adapter, "describe", None)
    if callable(describe):
        return describe()
    return getattr(adapter, "config", None)


def _build_planner(args):
    if args.planner == "json":
        if not args.mission_file:
            raise SystemExit("--planner json 必须提供 --mission-file")
        return JsonMissionPlanner(Path(args.mission_file))
    if not args.instruction:
        raise SystemExit("--planner qwen 必须提供 --instruction")
    planner = QwenMissionPlanner(
        model_id=args.model,
        model_revision=args.model_revision,
    )
    return IsolatedMissionPlanner(planner) if args.mission_feedback else planner


def _local_weights(value: str) -> str:
    path = Path(value).expanduser().resolve()
    if not path.is_file() or path.stat().st_size == 0:
        raise ValueError(f"YOLO 权重未在本地就绪: {path}。请指定已有文件，验收不从网络下载。")
    return str(path)


def _load_json(path_text):
    path = Path(path_text)
    raw = path.read_bytes()
    return json.loads(raw.decode("utf-8")), {
        "path": str(path),
        "sha256": hashlib.sha256(raw).hexdigest(),
    }


def _load_route_libraries(args):
    if args.stations and not args.routes:
        raise SystemExit("--stations 必须同时提供 --routes")
    if args.require_verified_stations and not args.stations:
        raise SystemExit("--require-verified-stations 必须同时提供 --stations")
    routes = stations = None
    provenance = {"routes": None, "stations": None}
    try:
        if args.routes:
            data, provenance["routes"] = _load_json(args.routes)
            routes = RouteLibrary.from_dict(data)
        if args.stations:
            data, provenance["stations"] = _load_json(args.stations)
            if args.require_verified_stations:
                data["require_verified"] = True
            stations = StationLibrary.from_dict(data, routes)
    except (OSError, UnicodeError, ValueError, TypeError, json.JSONDecodeError) as exc:
        raise SystemExit(f"路线／站点库加载失败: {type(exc).__name__}: {exc}") from exc
    return routes, stations, provenance


def _load_required_plan(path_text):
    """读「这次任务要求的计划」；用于拒绝模型给出的意外路线／站点顺序。"""
    try:
        raw = Path(path_text).read_bytes()
    except OSError as exc:
        raise SystemExit(f"必需计划文件读不到: {path_text}: {exc}") from exc
    text = raw.decode("utf-8")
    try:
        parsed = MissionPlanParser().parse(text)
    except (ValueError, UnicodeError) as exc:
        raise SystemExit(f"必需计划文件不合法: {type(exc).__name__}: {exc}") from exc
    if not parsed.skills:
        raise SystemExit("必需计划文件里没有任何技能")
    return parsed, {
        "path": str(path_text),
        "sha256": hashlib.sha256(raw).hexdigest(),
        "plan": parsed.canonical(),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="VLM 自然语言任务 Agent（受限技能）")
    parser.add_argument("--scenario", default="mission_free_100")
    parser.add_argument("--adapter", default="yolo_rule",
                        help=f"底层障碍适配器，可选: {', '.join(available())}")
    parser.add_argument("--planner", choices=["json", "qwen"], default="json")
    parser.add_argument("--mission-file", default=None,
                        help="结构化计划文件（planner=json 必填）")
    parser.add_argument("--routes", default=None, help="版本化路线库 JSON")
    parser.add_argument("--stations", default=None, help="绑定路线库的站点库 JSON")
    parser.add_argument("--require-verified-stations", action="store_true",
                        help="拒绝 verified=false 的站点")
    parser.add_argument("--instruction", default=None,
                        help="自然语言任务（planner=qwen 必填）")
    parser.add_argument("--required-plan", default=None,
                        help="本次任务要求的计划文件；模型给出别的路线／站点顺序时保持停车并判失败")
    parser.add_argument("--campus-accept", action="store_true",
                        help="校园验收硬检查：必须是 undergarden_real＋校巴＋qwen＋无 --mission-file")
    parser.add_argument("--allow-protection", nargs="*", default=None,
                        help="显式声明允许的保护介入计数；会写入 meta 供独立复核")
    parser.add_argument("--follow", action="store_true",
                        help="窗口模式下让观察者第三人称跟随自车（录屏用）")
    parser.add_argument("--model", default="Qwen/Qwen2.5-VL-7B-Instruct")
    parser.add_argument("--model-revision", default=None)
    parser.add_argument("--max-plan-s", type=float, default=MISSION_PLAN_MAX_S,
                        help="单次规划墙钟超时；超时后保持停车")
    parser.add_argument("--plan-late-grace-s", type=float, default=MISSION_PLAN_LATE_GRACE_S,
                        help="超时后仅为迟到留痕等待的墙钟窗口；不执行迟到计划")
    parser.add_argument("--plan-history-frames", type=int, choices=range(1, 5), default=1,
                        help="Qwen 规划前停车采集 1–4 帧真实前视历史；默认单图")
    parser.add_argument("--mission-feedback", action="store_true",
                        help="停车后让 Qwen 复查技能结束、安全事件和任务终态")
    parser.add_argument("--feedback-timeout-s", type=float, default=60.0,
                        help="一次任务反馈或等待有效底层安全结果的墙钟上限")
    parser.add_argument("--feedback-wait-budget-s", type=float, default=60.0,
                        help="单次事件允许等待的仿真时长；超时交安全层仲裁，不再判任务失败")
    parser.add_argument("--feedback-arbitration-max-waits", type=int, default=4,
                        help="连续相同上下文的 wait 达到该次数即提前交安全层仲裁")
    parser.add_argument("--feedback-reask-heartbeat-s", type=float, default=10.0,
                        help="上下文未变化时的最小重问间隔（仿真秒）")
    parser.add_argument("--duration", type=float, default=120.0,
                        help="任务最长仿真时长（秒）")
    parser.add_argument("--hold-s", type=float, default=MISSION_POST_FAILURE_HOLD_S,
                        help="规划失败后保持 STOP 并记录的时长")
    parser.add_argument("--town", default=None, help="覆盖场景文件里的 town")
    parser.add_argument("--seed", type=int, default=None, help="覆盖场景交通 seed")
    parser.add_argument("--obstacle-clear-hold-s", type=float,
                        default=MISSION_OBSTACLE_CLEAR_HOLD_S,
                        help="解除 BLOCKED 前要求障碍持续不挡路的仿真时长")
    parser.add_argument("--run-id", default=None)
    parser.add_argument("--mission-id", default=None)
    parser.add_argument("--no-render", action="store_true")
    parser.add_argument("--max-inference-s", type=float, default=5.0,
                        help="底层障碍适配器在飞推理超时")
    parser.add_argument("--fault-block-s", type=float, default=0.0,
                        help="显式故障注入：阻塞底层适配器；0 关闭")
    parser.add_argument("--fault-after-calls", type=int, default=5,
                        help="故障注入前允许的正常底层推理次数")
    parser.add_argument("--fault-block-calls", type=int, default=1,
                        help="阻塞的底层推理次数，默认 1 次后恢复")
    parser.add_argument("--max-observation-age-s", type=float, default=1.0,
                        help="底层动作允许的来源观测年龄（仿真秒）")
    parser.add_argument("--record-inference-images", action="store_true",
                        help="保存每次底层推理输入；任务计划图始终单独保存")
    parser.add_argument("--bev-readonly", action="store_true",
                        help="六路严格同帧 BEV 只读接入 Observation.extra，不参与控制")
    parser.add_argument("--feedback-bev", action="store_true",
                        help="把停稳时的六路融合目标提供给 Qwen 任务复查")
    parser.add_argument("--yolo-weights", help="本地前视 YOLO 权重；校园及反馈模式禁止回源下载")
    parser.add_argument("--bev-weights", help="BEV YOLO 权重；默认复用前视权重路径")
    parser.add_argument("--bev-conf", type=float, default=0.25)
    parser.add_argument("--bev-device", default=None)
    parser.add_argument("--bev-record-images", action="store_true",
                        help="同时保存六路 BEV PNG；默认背压写盘")
    parser.add_argument("--pause-at-m", type=float, default=None,
                        help="受控测试钩子：到达该里程时外部暂停")
    parser.add_argument("--resume-after-s", type=float, default=None,
                        help="受控测试钩子：暂停多少仿真秒后恢复")
    args = parser.parse_args()
    if args.mission_feedback and args.planner != "qwen":
        parser.error("--mission-feedback 需要 --planner qwen")
    if args.feedback_bev and not args.mission_feedback:
        parser.error("--feedback-bev 需要 --mission-feedback")
    if not math.isfinite(args.feedback_timeout_s) or args.feedback_timeout_s <= 0.0:
        parser.error("--feedback-timeout-s 必须为正有限数")
    if not math.isfinite(args.feedback_wait_budget_s) or args.feedback_wait_budget_s <= 0.0:
        parser.error("--feedback-wait-budget-s 必须为正有限数")
    if args.feedback_arbitration_max_waits < 1:
        parser.error("--feedback-arbitration-max-waits 必须是正整数")
    if not math.isfinite(args.feedback_reask_heartbeat_s) or args.feedback_reask_heartbeat_s <= 0.0:
        parser.error("--feedback-reask-heartbeat-s 必须为正有限数")
    bev_enabled = args.bev_readonly or args.feedback_bev
    if args.bev_record_images and not bev_enabled:
        parser.error("--bev-record-images 需要 --bev-readonly 或 --feedback-bev")
    yolo_adapter = args.adapter in ("yolo_rule", "yolo_temporal_rule")
    if args.yolo_weights and not yolo_adapter:
        parser.error("--yolo-weights 仅适用于 YOLO 障碍适配器")
    local_only = args.campus_accept or args.mission_feedback
    front_weights = args.yolo_weights
    try:
        if yolo_adapter and (front_weights is not None or local_only):
            front_weights = _local_weights(front_weights or "yolo11n.pt")
        bev_weights = args.bev_weights or front_weights or "yolo11n.pt"
        if bev_enabled and local_only:
            bev_weights = _local_weights(bev_weights)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    routes, stations, route_files = _load_route_libraries(args)
    required_plan, required_plan_file = (None, None)
    if args.required_plan:
        required_plan, required_plan_file = _load_required_plan(args.required_plan)
    if args.campus_accept and args.no_render:
        raise SystemExit("--campus-accept 不允许 --no-render：验收必须有可见画面")
    route_generator = RouteTrajectoryGenerator()
    route_follower = PurePursuitFollower()

    spec = scenarios.load(args.scenario)
    if args.seed is not None and spec.get("traffic") is not None:
        spec["traffic"]["seed"] = args.seed
    ego_cfg = spec.get("ego") or {}
    town = args.town or spec.get("town")
    mission_id = args.mission_id or generate_mission_id()
    instruction = args.instruction or "结构化任务（JSON 文件）"

    planner = _build_planner(args)
    try:
        planner.ensure_available()
    except PlannerUnavailable as exc:
        print(f"规划器不可用: {exc}", file=sys.stderr)
        return 2

    obstacle = build(args.adapter, **({"weights": front_weights} if front_weights else {}))
    if args.fault_block_s < 0.0:
        raise SystemExit("--fault-block-s 不能为负数")
    if args.fault_block_s > 0.0:
        obstacle = BlockOnceAdapter(
            obstacle,
            block_s=args.fault_block_s,
            after_calls=args.fault_after_calls,
            block_calls=args.fault_block_calls,
        )
    rule = MissionRule()

    bev_runtime = bev_specs = bev_bridge = None
    if bev_enabled:
        from campus_vla.bev.observation import ReadonlyBevBridge
        from campus_vla.bev.rig import validate_rig
        from campus_vla.bev.runtime import BevRuntime
        from campus_vla.perception.yolo import YoloDetector
        from campus_vla.sim.camera_specs import bus_camera_specs

        bev_specs = validate_rig(bus_camera_specs())
        bev_detector = YoloDetector(
            weights=bev_weights, conf=args.bev_conf, device=args.bev_device
        )
        bev_runtime = BevRuntime(
        bev_specs, bev_detector,
        # 复查只看近场：六路远景会给出「airplane 51 m、侧向 46 m」这类幻觉目标。
        max_range_m=REVIEW_MAX_RANGE_M if args.feedback_bev else None,
    )

    from campus_vla.sim.scenario import build as build_scenario
    from campus_vla.sim.world import CarlaEnv

    env = CarlaEnv(
        town=town,
        render=not args.no_render,
        ego_blueprint=ego_cfg.get("blueprint"),
        ego_spawn=ego_cfg.get("spawn_xodr"),
        bev_rig=bev_enabled,
        bev_specs=bev_specs,
    )
    campus_facts = None
    if args.campus_accept:
        # 地图名／车辆蓝图只能在连上 CARLA 之后才知道；不满足就立刻退出，
        # 不进入场景搭建，更不产生「看起来像验收」的 run 目录。
        campus_facts = LaunchFacts(
            map_name=env.world.get_map().name,
            ego_blueprint=str(env.ego.type_id),
            planner_type=str(planner.planner_type),
            realtime_vlm=planner.planner_type == "qwen",
            mission_file=args.mission_file,
            routes_file=args.routes,
            stations_file=args.stations,
            require_verified_stations=bool(args.require_verified_stations),
        )
        try:
            require_launch(campus_facts)
        except CampusGateError as exc:
            print(str(exc), file=sys.stderr)
            env.close()
            return 3
    runtime = None
    try:
        runtime = build_scenario(env, spec, routes)
        mission_config = MissionExecutor(
            "meta",
            rule=rule,
            standstill_mps=MISSION_STANDSTILL_MPS,
            standstill_hold_s=MISSION_STANDSTILL_HOLD_S,
            obstacle_clear_hold_s=args.obstacle_clear_hold_s,
            routes=routes,
            stations=stations,
            route_generator=route_generator,
            route_follower=route_follower,
        ).describe()
        mission_config.update({
            "mission_contract_version": MISSION_CONTRACT_VERSION,
            "mission_parser_version": MISSION_PARSER_VERSION,
            "min_distance_m": MISSION_MIN_DISTANCE_M,
            "max_distance_m": MISSION_MAX_DISTANCE_M,
            "max_plan_observation_age_s": MISSION_MAX_PLAN_OBSERVATION_AGE_S,
            "max_plan_s": args.max_plan_s,
            "plan_history_frames": args.plan_history_frames,
            "plan_late_grace_s": args.plan_late_grace_s,
            "post_failure_hold_s": args.hold_s,
            "max_inference_s": args.max_inference_s,
            "max_observation_age_s": args.max_observation_age_s,
        })
        meta = {
            "adapter": "mission_agent",
            "adapter_class": "campus_vla.mission.adapter.MissionAdapter",
            "adapter_config": {
                "obstacle": _adapter_config(obstacle),
                "mission": mission_config,
            },
            "obstacle_adapter": args.adapter,
            "planner_type": planner.planner_type,
            "planner_config": planner.describe(),
            "realtime_vlm": planner.planner_type == "qwen",
            "fault_injection": (
                _adapter_config(obstacle) if args.fault_block_s > 0.0 else None
            ),
            "mission_schema_version": MISSION_CONTRACT_VERSION,
            "mission_parser_version": MISSION_PARSER_VERSION,
            "mission_config": mission_config,
            "mission_id": mission_id,
            "mission_instruction": instruction,
            "mission_file": args.mission_file,
            "render_mode": "no_render" if args.no_render else "rgb",
            "vehicle_dynamics_blueprint": str(env.ego.type_id),
            "ego_spawn_xodr": ego_cfg.get("spawn_xodr"),
            "scenario_targets": spec.get("targets") or [],
            "scenario_ego": ego_cfg,
            "traffic_seed": (spec.get("traffic") or {}).get("seed"),
            "route_id": None,
            "route_ids": list(routes.ids()) if routes is not None else [],
            "station_ids": list(stations.ids()) if stations is not None else [],
            "route_files": route_files,
            "route_library": routes.describe() if routes is not None else None,
            "station_library": stations.describe() if stations is not None else None,
            "route_generator": route_generator.describe(),
            "route_follower": route_follower.describe(),
            "required_plan": required_plan_file,
            "campus_acceptance": (
                {
                    **campus_facts.describe(),
                    "enabled": True,
                    "allow_protection": list(args.allow_protection or []),
                }
                if campus_facts else {"enabled": False}
            ),
            "follow_camera": bool(args.follow),
            "mission_feedback": {
                "enabled": args.mission_feedback,
                "timeout_s": args.feedback_timeout_s,
                "wait_budget_s": args.feedback_wait_budget_s,
                "arbitration_max_waits": args.feedback_arbitration_max_waits,
                "reask_heartbeat_s": args.feedback_reask_heartbeat_s,
                "bev": args.feedback_bev,
            },
            "bev_observation": (
                {
                    "enabled": True,
                    "read_only": True,
                    "control_role": "mission_feedback" if args.feedback_bev else "observation_only",
                    "frame_delay": 3,
                    "record_images": bool(args.bev_record_images),
                    "runtime": bev_runtime.describe(),
                }
                if bev_runtime is not None else {"enabled": False}
            ),
            **git_state(),
            "python_version": sys.version.split()[0],
            "town": town,
            "map": env.world.get_map().name,
            "route_length_m": runtime.route_length_m,
            "duration_s": args.duration,
            "max_plan_s": args.max_plan_s,
            "max_inference_s": args.max_inference_s,
            "max_observation_age_s": args.max_observation_age_s,
        }
        with Recorder(
            run_id=args.run_id,
            scenario=args.scenario,
            meta=meta,
            record_inference_images=args.record_inference_images,
        ) as recorder:
            if isinstance(planner, IsolatedMissionPlanner):
                planner.log_path = recorder.dir / WORKER_LOG_NAME
            if bev_runtime is not None:
                bev_bridge = ReadonlyBevBridge(
                    env,
                    bev_runtime,
                    recorder,
                    frame_delay=3,
                    record_images=args.bev_record_images,
                )
            result = run_mission_session(
                env=env,
                runtime=runtime,
                planner=planner,
                obstacle_adapter=obstacle,
                recorder=recorder,
                instruction=instruction,
                mission_id=mission_id,
                max_plan_s=args.max_plan_s,
                plan_late_grace_s=args.plan_late_grace_s,
                max_duration_s=args.duration,
                post_failure_hold_s=args.hold_s,
                obstacle_clear_hold_s=args.obstacle_clear_hold_s,
                max_inference_s=args.max_inference_s,
                max_observation_age_s=args.max_observation_age_s,
                pause_at_m=args.pause_at_m,
                resume_after_s=args.resume_after_s,
                rule=rule,
                routes=routes,
                stations=stations,
                route_generator=route_generator,
                route_follower=route_follower,
                required_plan=required_plan,
                tick_callback=(env.update_spectator if args.follow else None),
                bev_bridge=bev_bridge if args.bev_readonly else None,
                plan_history_frames=args.plan_history_frames,
                mission_feedback=args.mission_feedback,
                feedback_timeout_s=args.feedback_timeout_s,
                feedback_wait_budget_s=args.feedback_wait_budget_s,
                feedback_arbitration_max_waits=args.feedback_arbitration_max_waits,
                feedback_reask_heartbeat_s=args.feedback_reask_heartbeat_s,
                feedback_bev_bridge=bev_bridge if args.feedback_bev else None,
            )
            executed = result["mission"].get("executed_plan") or {}
            skills = (executed.get("plan") or {}).get("skills") or []
            executed_stations = [
                item["station_id"] for item in skills if item.get("name") == "stop_at_station"
            ]
            executed_routes = {
                item["route_id"] for item in skills if item.get("name") == "follow_route"
            }
            if stations is not None:
                executed_routes.update(
                    stations.get(station_id).route_id for station_id in executed_stations
                )
            recorder.update_meta({
                "route_id": (
                    next(iter(executed_routes)) if len(executed_routes) == 1 else None
                ),
                "executed_route_ids": sorted(executed_routes),
                "executed_station_ids": executed_stations,
            })

        stats = {
            **result["loop"],
            "scenario": args.scenario,
            "adapter": "mission_agent",
            "obstacle_adapter": args.adapter,
            "planner_type": planner.planner_type,
            "fault_injection": (
                _adapter_config(obstacle) if args.fault_block_s > 0.0 else None
            ),
            "town": town,
            "route_length_m": runtime.route_length_m,
            "mission": result["mission"],
            "bev_readonly": result.get("bev"),
            "image_writer": recorder.image_stats,
        }
        (recorder.dir / "summary.json").write_text(
            json.dumps(stats, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        print(json.dumps(stats, ensure_ascii=False, indent=2))
        print(f"\n产物目录: {recorder.dir}")
        print("任务记录:   missions.jsonl；逐帧字段见 frames.jsonl")
        sys.stdout.flush()
    finally:
        if isinstance(planner, IsolatedMissionPlanner):
            planner.close()
        if runtime is not None:
            runtime.close()
        env.close()

    return 0


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
