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
from campus_vla.mission.executor import MissionExecutor  # noqa: E402
from campus_vla.mission.planner import JsonMissionPlanner, PlannerUnavailable  # noqa: E402
from campus_vla.mission.qwen_planner import QwenMissionPlanner  # noqa: E402
from campus_vla.mission.rule import MissionRule  # noqa: E402
from campus_vla.mission.runner import generate_mission_id, run_mission_session  # noqa: E402
from campus_vla.mission.schema import MISSION_CONTRACT_VERSION, MISSION_PARSER_VERSION  # noqa: E402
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
    return QwenMissionPlanner(
        model_id=args.model,
        model_revision=args.model_revision,
    )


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
    parser.add_argument("--model", default="Qwen/Qwen2.5-VL-7B-Instruct")
    parser.add_argument("--model-revision", default=None)
    parser.add_argument("--max-plan-s", type=float, default=MISSION_PLAN_MAX_S,
                        help="单次规划墙钟超时；超时后保持停车")
    parser.add_argument("--plan-late-grace-s", type=float, default=MISSION_PLAN_LATE_GRACE_S,
                        help="超时后仅为迟到留痕等待的墙钟窗口；不执行迟到计划")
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
    parser.add_argument("--pause-at-m", type=float, default=None,
                        help="受控测试钩子：到达该里程时外部暂停")
    parser.add_argument("--resume-after-s", type=float, default=None,
                        help="受控测试钩子：暂停多少仿真秒后恢复")
    args = parser.parse_args()
    routes, stations, route_files = _load_route_libraries(args)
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

    obstacle = build(args.adapter)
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

    from campus_vla.sim.scenario import build as build_scenario
    from campus_vla.sim.world import CarlaEnv

    env = CarlaEnv(
        town=town,
        render=not args.no_render,
        ego_blueprint=ego_cfg.get("blueprint"),
        ego_spawn=ego_cfg.get("spawn_xodr"),
    )
    runtime = None
    try:
        runtime = build_scenario(env, spec)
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
            "campus_bus_brakes": env.bus_brakes,
            "ego_spawn_xodr": ego_cfg.get("spawn_xodr"),
            "traffic_seed": (spec.get("traffic") or {}).get("seed"),
            "route_id": None,
            "route_ids": list(routes.ids()) if routes is not None else [],
            "station_ids": list(stations.ids()) if stations is not None else [],
            "route_files": route_files,
            "route_library": routes.describe() if routes is not None else None,
            "station_library": stations.describe() if stations is not None else None,
            "route_generator": route_generator.describe(),
            "route_follower": route_follower.describe(),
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
        if runtime is not None:
            runtime.close()
        env.close()

    return 0


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
