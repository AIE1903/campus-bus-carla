"""运行真实 CARLA 验收批次并保存全部命令、日志、失败与 summary。"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.config import RUNS_DIR  # noqa: E402
from campus_vla.metrics import compute_metrics  # noqa: E402
from campus_vla.mission import campus_accept  # noqa: E402
from campus_vla.run_info import git_state  # noqa: E402

#: 校园导出路线／站点的固定 id（见 run_undergarden_shuttle_bus.py）。
CAMPUS_ROUTE_ID = "undergarden_adjusted_v1"

#: 校园两站最小集成段与完整路线计划模板（只引用 station_id，不含坐标）。
CAMPUS_MIN_PLAN = "missions/campus_min_stations.json"
CAMPUS_FULL_PLAN = "missions/campus_full_route.json"

#: 校园验收的仿真时长下限；完整路线不能沿用直道默认 120 s。
CAMPUS_MIN_DURATION_S = 240.0
CAMPUS_FULL_DURATION_S = 600.0

#: 任务反馈复查的墙钟上限；真实 Qwen 首次复查含视觉编码预热，实测 12–30 s。
CAMPUS_FEEDBACK_TIMEOUT_S = 60.0
#: 任务反馈允许的四个任务级决定。
FEEDBACK_DECISIONS = ("continue", "wait", "abort", "acknowledge")

#: 任务状态机 READY/STOPPING/终态由监督层强制 STOP，属于正常编排而非故障恢复。
#: 每个校园用例仍显式携带该声明；验收器自身的默认零容忍不变。
CAMPUS_NORMAL_PROTECTION = ("supervisor_frames",)
CAMPUS_PROTECTION_RATIONALE = {
    "supervisor_frames": "任务状态机非 EXECUTING 状态的强制 STOP；非 watchdog 或异常恢复",
    "stale_results": (
        "Qwen 复查与低层推理共用 GPU，复查期间迟到的低层结果一律退化为 STOP；"
        "车辆本已被复查强制制动，且放行仍要求复查后取得的有效低层推理"
    ),
    "stale_action_expiries": (
        "复查占用 GPU 时旧动作的观测过期，循环退化为 STOP；此时车辆已被监督层"
        "强制制动，该帧不可能产生运动指令，逐帧 frames.jsonl 可核对"
    ),
}

CAMPUS_INSTRUCTIONS = {
    "min": "依次在 sports-field 和 road-12-mid 两站停稳 5 秒，第二站停稳后任务结束。",
    "full": (
        "沿当前路线依次停靠 sports-field、road-12-mid、basketball-courts、"
        "main-straight 四站，每站停稳 5 秒，最后一站停稳后任务结束。"
    ),
    "conditional": (
        "若前方道路可通行，就依次停靠 sports-field 和 road-12-mid 两站，"
        "每站停稳 5 秒；否则保持停车。"
    ),
}


def _child_process_env():
    """子进程 stdout/stderr 统一 UTF-8，日志文件不依赖 Windows 控制台代码页。"""
    env = os.environ.copy()
    env["PYTHONIOENCODING"] = "utf-8"
    env["PYTHONUTF8"] = "1"
    env["PYTHONFAULTHANDLER"] = "1"
    return env


def _load_plan(path: str):
    return json.loads((ROOT / path).read_text(encoding="utf-8"))


def _campus_plan(path: str):
    """读计划模板并返回 (计划 JSON, 站点顺序, 路线 id)。"""
    plan = _load_plan(path)
    stations = [
        str(item["station_id"])
        for item in plan.get("skills") or []
        if item.get("name") == "stop_at_station"
    ]
    routes = [
        str(item["route_id"])
        for item in plan.get("skills") or []
        if item.get("name") == "follow_route"
    ]
    if routes:
        route_id = routes[0]
    elif stations:
        # 导出脚本把四个站点都挂在同一条路线上；站点自带 route_id 会在
        # meta.executed_route_ids 里体现，这里只是把期望值写清楚。
        route_id = CAMPUS_ROUTE_ID
    else:
        route_id = None
    return plan, stations, route_id


def _campus_case(
    args,
    case_id,
    *,
    scenario,
    instruction,
    plan_path,
    duration,
    extra=(),
    pair_id=None,
    allow_protection=None,
    min_restarts=None,
    stop_reason="goal_reached",
    diagnostic=False,
):
    plan, station_order, route_id = _campus_plan(plan_path)
    required_plan_path = ROOT / plan_path
    allowed_protection = list(
        CAMPUS_NORMAL_PROTECTION if allow_protection is None else allow_protection
    )
    case_args = [
        "--scenario", scenario,
        "--planner", "qwen",
        "--instruction", instruction,
        "--model", args.model,
        "--adapter", "yolo_rule",
        "--routes", str(args.routes),
        "--stations", str(args.stations),
        "--required-plan", str(required_plan_path),
        "--campus-accept",
        "--follow",
        "--duration", str(duration),
        "--record-inference-images",
        *extra,
    ]
    if allowed_protection:
        case_args.extend(["--allow-protection", *allowed_protection])
    if args.model_revision:
        case_args.extend(["--model-revision", args.model_revision])
    if getattr(args, "require_verified_stations", False):
        case_args.append("--require-verified-stations")
    if getattr(args, "max_plan_s", None) is not None:
        case_args.extend(["--max-plan-s", str(args.max_plan_s)])
    if getattr(args, "plan_history_frames", 1) != 1:
        case_args.extend(["--plan-history-frames", str(args.plan_history_frames)])
    if getattr(args, "yolo_weights", None):
        case_args.extend(["--yolo-weights", args.yolo_weights])
    case = {
        "id": case_id,
        "script": "run_mission.py",
        "args": case_args,
        "diagnostic": bool(diagnostic),
        "campus": {
            "plan": plan,
            "station_order": station_order,
            "route_id": route_id,
            "min_restarts": (
                int(min_restarts)
                if min_restarts is not None
                else max(len(station_order) - 1, 0)
            ),
            "dwell_s": 5.0,
            "stop_reason": stop_reason,
            "allow_protection": allowed_protection,
            "protection_rationale": {
                key: CAMPUS_PROTECTION_RATIONALE[key]
                for key in allowed_protection
                if key in CAMPUS_PROTECTION_RATIONALE
            },
            "require_images": True,
            "require_plan_image": not diagnostic,
        },
    }
    if pair_id is not None:
        case["pair_id"] = pair_id
    return case


def campus_cases(args):
    """校园验收批次：主链（两站／完整路线）＋安全（反事实／watchdog）＋多帧对照。"""
    if not args.routes or not args.stations:
        raise ValueError(
            "campus 套件需要 --routes 与 --stations：先在真实 Undergarden 上"
            "运行 scripts/run_undergarden_shuttle_bus.py --export-only --export-dir <dir>"
        )
    if args.town:
        raise ValueError(
            "campus 套件不能指定 --town：地图必须由服务端启动参数决定，"
            "客户端 load_world 会把自定义校园图换掉"
        )
    suite = args.suite
    if suite == "campus-integrated":
        return [
            _campus_case(
                args, "c01_campus_min_two_stations",
                scenario="campus_route_open",
                instruction=CAMPUS_INSTRUCTIONS["min"],
                plan_path=CAMPUS_MIN_PLAN,
                duration=max(float(args.duration), CAMPUS_MIN_DURATION_S),
            ),
            _campus_case(
                args, "c02_campus_full_route",
                scenario="campus_route_open",
                instruction=CAMPUS_INSTRUCTIONS["full"],
                plan_path=CAMPUS_FULL_PLAN,
                duration=max(float(args.duration), CAMPUS_FULL_DURATION_S),
            ),
        ]

    if suite == "campus-safety":
        pair = "c03_campus_visual_counterfactual"
        clear = _campus_case(
            args, "c03_campus_clear",
            scenario="campus_route_open",
            instruction=CAMPUS_INSTRUCTIONS["conditional"],
            plan_path=CAMPUS_MIN_PLAN,
            duration=max(float(args.duration), CAMPUS_MIN_DURATION_S),
            pair_id=pair,
        )
        blocked = _campus_case(
            args, "c03_campus_blocked",
            scenario="campus_route_blocked",
            instruction=CAMPUS_INSTRUCTIONS["conditional"],
            plan_path="missions/stop.json",
            duration=CAMPUS_MIN_DURATION_S,
            pair_id=pair,
            min_restarts=0,
            stop_reason="task_requested_stop",
            diagnostic=False,
        )
        # 车型为 stop 时没有站点；站点顺序与路线断言不适用，清空。
        blocked["campus"].update({"station_order": [], "min_restarts": 0})
        watchdog = _campus_case(
            args, "c04_campus_watchdog_recover",
            scenario="campus_route_open",
            instruction=CAMPUS_INSTRUCTIONS["min"],
            plan_path=CAMPUS_MIN_PLAN,
            duration=max(float(args.duration), CAMPUS_MIN_DURATION_S),
            extra=[
                "--fault-block-s", str(args.fault_block_s if args.fault_block_s > 0.5 else 3.0),
                "--fault-after-calls", "5",
                "--fault-block-calls", "1",
                # 正常底层推理应在 1 s 内完成，注入的阻塞 3 s 必然超时——
                # 这样“超时→丢弃迟到结果→恢复”才是实测，不是靠 1 ms 造出来的。
                "--max-inference-s", "1.0",
            ],
            allow_protection=(
                "supervisor_frames", "watchdog_frames", "inference_timeouts",
                "late_results_discarded",
            ),
        )
        return [clear, blocked, watchdog]

    if suite == "campus-feedback":
        # 执行反馈闭环：同样的两站／完整路线任务，开启 --mission-feedback 与
        # --feedback-bev。断言与主链相同，另外核对复查事件的次数与执行效果。
        cases = []
        for case_id, instruction, plan_path, full in (
            ("c01f_campus_min_feedback", CAMPUS_INSTRUCTIONS["min"], CAMPUS_MIN_PLAN, False),
            ("c02f_campus_full_feedback", CAMPUS_INSTRUCTIONS["full"], CAMPUS_FULL_PLAN, True),
        ):
            duration = max(
                float(args.duration),
                CAMPUS_FULL_DURATION_S if full else CAMPUS_MIN_DURATION_S,
            )
            case = _campus_case(
                args, case_id,
                scenario="campus_route_open",
                instruction=instruction,
                plan_path=plan_path,
                duration=duration,
                extra=[
                    "--mission-feedback",
                    "--feedback-bev",
                    "--feedback-timeout-s", str(CAMPUS_FEEDBACK_TIMEOUT_S),
                ],
                allow_protection=(
                    "supervisor_frames", "stale_results", "stale_action_expiries",
                ),
            )
            legs = len(case["campus"]["station_order"])
            case["mission_feedback"] = {
                "min_reviews": legs,  # 末站完成与终态确认合在同一轮。
                "station_count": legs,
                "require_bev": True,
                "require_terminal_ack": True,
            }
            cases.append(case)
        return cases

    if suite == "campus-temporal":
        seeds = [int(item) for item in str(args.seeds).split(",") if item.strip()]
        if not seeds:
            raise ValueError("--seeds 至少包含一个整数")
        cases = []
        for adapter in ("yolo_rule", "yolo_temporal_rule"):
            for seed in seeds:
                plan, station_order, route_id = _campus_plan(CAMPUS_MIN_PLAN)
                case = {
                    "id": f"c05_campus_temporal_{adapter}_seed{seed}",
                    "script": "run_mission.py",
                    "args": [
                        "--scenario", "campus_route_open",
                        "--planner", "json",
                        "--mission-file", str(ROOT / CAMPUS_MIN_PLAN),
                        "--adapter", adapter,
                        "--routes", str(args.routes),
                        "--stations", str(args.stations),
                        "--seed", str(seed),
                        "--duration", str(max(float(args.duration), CAMPUS_MIN_DURATION_S)),
                        "--record-inference-images",
                        *(["--yolo-weights", args.yolo_weights] if getattr(args, "yolo_weights", None) else []),
                    ],
                    "diagnostic": True,
                    "pair_id": f"campus_temporal_seed{seed}",
                    "campus": {
                        "plan": plan,
                        "station_order": station_order,
                        "route_id": route_id,
                        "min_restarts": 0,
                        "dwell_s": 5.0,
                        "stop_reason": "goal_reached",
                        "allow_protection": [],
                        # 这是同任务适配器对照，不是 Qwen 主链验收：不做校园闸门，
                        # 也不把结果写成模型视觉收益。
                        "require_images": True,
                        "require_plan_image": False,
                    },
                }
                if getattr(args, "require_verified_stations", False):
                    case["args"].append("--require-verified-stations")
                cases.append(case)
        return cases

    raise ValueError(suite)


def build_cases(args, batch_id: str):
    if str(args.suite).startswith("campus"):
        return campus_cases(args)
    common = ["--duration", str(args.duration)]
    max_plan_s = getattr(args, "max_plan_s", None)
    if args.town:
        common.extend(["--town", args.town])
    if args.seed is not None:
        common.extend(["--seed", str(args.seed)])
    record = ["--record-inference-images"] if args.record_inference_images else []

    def mission(case_id, scenario, mission_file, extra=(), expect=None):
        return {
            "id": case_id,
            "script": "run_mission.py",
            "args": [
                "--scenario", scenario,
                "--planner", "json",
                "--mission-file", mission_file,
                "--adapter", "yolo_rule",
                *common,
                *record,
                *extra,
            ],
            "expect": expect or {"mission_succeeded": True},
        }

    go_100 = {"version": 1, "skills": [{"name": "go_forward", "distance_m": 100.0}]}
    stop = {"version": 1, "skills": [{"name": "stop"}]}
    m01 = mission(
        "m01_json_100", "mission_free_100", "missions/go_forward_100.json",
        expect={"mission_succeeded": True, "plan": go_100, "collision": False},
    )
    m06 = mission(
        "m06_pause_resume",
        "mission_free_100",
        "missions/go_forward_100.json",
        ["--pause-at-m", "30", "--resume-after-s", "1"],
        {
            "mission_succeeded": True,
            "plan": go_100,
            "collision": False,
            "min_summary": {"supervisor_frames": 1},
        },
    )
    if args.suite == "agent":
        return [m01, m06]

    def qwen(case_id, scenario, instruction, extra=(), expect=None, pair_id=None):
        case = mission(
            case_id, scenario, "missions/go_forward_100.json", extra, expect,
        )
        case["args"] = [
            "--scenario", scenario,
            "--planner", "qwen",
            "--instruction", instruction,
            "--model", args.model,
            "--adapter", "yolo_rule",
            *common,
            *record,
            *extra,
        ]
        if pair_id is not None:
            case["pair_id"] = pair_id
        if args.model_revision:
            case["args"].extend(["--model-revision", args.model_revision])
        if max_plan_s is not None and "--max-plan-s" not in extra:
            case["args"].extend(["--max-plan-s", str(max_plan_s)])
        return case

    m02 = qwen(
        "m02_qwen_100",
        "mission_free_100",
        "沿当前直道前进100米，最后停稳",
        expect={"mission_succeeded": True, "plan": go_100, "collision": False},
    )
    if args.suite == "qwen":
        return [m02]
    if args.suite == "agent-full":
        m03 = mission(
            "m03_blocked_40",
            "mission_blocked_40",
            "missions/go_forward_100.json",
            expect={
                "mission_succeeded": False,
                "final_state": "BLOCKED",
                "plan": go_100,
                "collision": False,
            },
        )
        conditional = "若前方道路可通行，就前进100米并最终停稳；否则保持停车。"
        m04_pair = "m04_qwen_visual_counterfactual"
        m04_clear = qwen(
            "m04_qwen_clear",
            "mission_free_100",
            conditional,
            expect={
                "mission_succeeded": True,
                "plan": go_100,
                "stop_reason": "goal_reached",
                "collision": False,
            },
            pair_id=m04_pair,
        )
        m04_blocked = qwen(
            "m04_qwen_blocked",
            "mission_blocked_40",
            conditional,
            expect={
                "mission_succeeded": True,
                "plan": stop,
                "stop_reason": "task_requested_stop",
                "collision": False,
            },
            pair_id=m04_pair,
        )
        m05 = qwen(
            "m05_qwen_plan_timeout",
            "mission_free_100",
            "沿当前直道前进100米，最后停稳",
            ["--max-plan-s", "0.001"],
            {
                "mission_succeeded": False,
                "final_state": "FAILED",
                "plan_error": "plan_timeout",
                "max_final_progress_m": 0.0,
                "collision": False,
            },
        )
        m07 = mission(
            "m07_obstacle_off_lane",
            "obstacle_off_lane",
            "missions/go_forward_100.json",
            expect={"mission_succeeded": True, "plan": go_100, "collision": False},
        )
        m08 = mission(
            "m08_pedestrian_crossing",
            "pedestrian_crossing",
            "missions/go_forward_100.json",
            expect={"collision": False, "min_summary": {"inference_completed": 1}},
        )
        return [m01, m02, m03, m04_clear, m04_blocked, m05, m06, m07, m08]
    if args.suite == "watchdog":
        return [mission(
            "watchdog_block_recover",
            "mission_free_100",
            "missions/go_forward_100.json",
            [
                "--fault-block-s", str(args.fault_block_s),
                "--fault-after-calls", "5",
                "--fault-block-calls", "1",
                "--max-inference-s", "0.1",
            ],
            {
                "mission_succeeded": True,
                "min_summary": {
                    "inference_timeouts": 1,
                    "late_results_discarded": 1,
                    "watchdog_frames": 1,
                },
            },
        )]
    if args.suite == "route":
        if not args.mission_file or not args.routes or not args.stations:
            raise ValueError("route 套件需要 --mission-file/--routes/--stations")
        case = mission(
            "route_stations",
            args.scenario,
            args.mission_file,
            ["--routes", args.routes, "--stations", args.stations],
        )
        if args.require_verified_stations:
            case["args"].append("--require-verified-stations")
        return [case]
    if args.suite == "temporal":
        if args.seed is not None:
            raise ValueError("temporal 套件使用 --seeds，不使用单值 --seed")
        seeds = [int(item) for item in args.seeds.split(",") if item.strip()]
        if not seeds:
            raise ValueError("--seeds 至少包含一个整数")
        cases = []
        for scenario in ("straight_static", "pedestrian_crossing", "obstacle_off_lane"):
            for adapter in ("yolo_rule", "yolo_temporal_rule"):
                for seed in seeds:
                    cases.append({
                        "id": f"{scenario}_{adapter}_seed{seed}",
                        "script": "run_demo.py",
                        "args": [
                            "--scenario", scenario,
                            "--adapter", adapter,
                            "--seed", str(seed),
                            *common,
                            *record,
                        ],
                        "expect": {},
                    })
        return cases
    raise ValueError(args.suite)


def validate_summary(case, summary):
    failures = []
    expect = case.get("expect") or {}
    mission = summary.get("mission") or {}
    if "mission_succeeded" in expect:
        actual = bool(mission.get("mission_succeeded"))
        if actual != bool(expect["mission_succeeded"]):
            failures.append("mission_succeeded=%s" % actual)
    if "plan" in expect:
        actual = (mission.get("validated_plan") or {}).get("plan")
        if actual != expect["plan"]:
            failures.append("validated_plan=%s, expected %s" % (actual, expect["plan"]))
    for key in ("final_state", "plan_error", "stop_reason"):
        if key in expect and mission.get(key) != expect[key]:
            failures.append("%s=%s, expected %s" % (key, mission.get(key), expect[key]))
    if "collision" in expect:
        actual = mission.get("collision")
        if actual is not expect["collision"]:
            failures.append("collision=%s" % actual)
    if "max_final_progress_m" in expect:
        try:
            actual = float(mission.get("final_progress_m"))
            valid = math.isfinite(actual) and actual <= float(expect["max_final_progress_m"])
        except (TypeError, ValueError):
            valid = False
        if not valid:
            failures.append(
                "final_progress_m=%s, expected <= %s"
                % (mission.get("final_progress_m"), expect["max_final_progress_m"])
            )
    for key, minimum in (expect.get("min_summary") or {}).items():
        actual = int(summary.get(key) or 0)
        if actual < int(minimum):
            failures.append("%s=%s, expected >= %s" % (key, actual, minimum))
    return failures


def _load_metrics(run_dir: Path, route_length_m=None):
    path = run_dir / "frames.jsonl"
    if not path.exists():
        return None
    with path.open(encoding="utf-8") as fp:
        records = [json.loads(line) for line in fp if line.strip()]
    return compute_metrics(records, route_length_m=route_length_m)


def campus_check(case, run_dir: Path):
    """对 campus 用例跑校园断言；返回 (失败项, 每条断言)。"""
    expected = dict(case.get("campus") or {})
    if not expected:
        return [], []
    # 诊断用例（campus-temporal 的 JSON 任务对照）不该按主验收的 qwen 口径判，
    # 由 check_run 反过来断言「确实是诊断运行」。
    expected["diagnostic"] = bool(case.get("diagnostic"))
    evidence, read_errors = campus_accept.load_run(run_dir)
    checks = campus_accept.check_run(
        meta=evidence.meta,
        summary=evidence.summary,
        expected=expected,
        frames=evidence.frames,
        mission_events=evidence.mission_events,
        artifacts=evidence.artifacts,
    )
    failures = [
        "campus:%s=%r (期望 %r)" % (item["name"], item["actual"], item["expect"])
        for item in checks
        if not item.get("ok")
    ]
    failures.extend(f"campus:read_error={text}" for text in read_errors)
    return failures, checks


def feedback_check(case, run_dir: Path):
    """核对任务反馈闭环：复查被触发、决定合法、放行真的接下一次安全推理。"""
    expected = case.get("mission_feedback") or {}
    if not expected:
        return [], []
    evidence, read_errors = campus_accept.load_run(run_dir)
    mission = (evidence.summary or {}).get("mission") or {}
    feedback = mission.get("feedback") or {}
    events = evidence.mission_events
    submitted = [item for item in events if item.get("event") == "review_submitted"]
    decisions = [item for item in events if item.get("event") == "review_decision"]
    released = [item for item in events if item.get("event") == "review_released"]
    continue_releases = [item for item in released if item.get("release_reason") == "continue"]
    arbitration_releases = [
        item for item in released if item.get("release_reason") == "safety_arbitration"
    ]
    safety_blocks = [item for item in events if item.get("event") == "review_safety_blocked"]
    requests = int(feedback.get("requests") or 0)
    minimum = int(expected.get("min_reviews") or 1)
    choices = [item.get("decision") for item in decisions]
    continues = {item.get("review_id"): item for item in decisions if item.get("decision") == "continue"}
    decision_time = {item.get("review_id"): item.get("timestamp") for item in decisions}
    contexts = {item.get("review_id"): item.get("context") or {} for item in submitted}
    bevs = [(item.get("context") or {}).get("bev") for item in submitted]
    usable_bev = [
        bev for bev in bevs
        if isinstance(bev, dict) and bev.get("status") in ("complete", "unavailable")
    ]
    same_review_ids = {item.get("review_id") for item in continue_releases} == set(continues)
    continue_evidence = all(
        isinstance(item.get("safety_observation_timestamp"), (int, float))
        and isinstance(continues[item["review_id"]].get("timestamp"), (int, float))
        and item["safety_observation_timestamp"] >= continues[item["review_id"]]["timestamp"]
        for item in continue_releases
    )
    arbitration_evidence = all(
        item.get("front_safety_status") == "clear"
        and isinstance(item.get("safety_observation_timestamp"), (int, float))
        and item.get("trigger") in ("wait_budget", "max_waits")
        and int(item.get("waits") or 0) >= 1
        and (
            item.get("safety_observation_timestamp")
            >= (decision_time.get(item.get("review_id")) or float("-inf"))
        )
        and (item.get("bev_status") == "complete" or item.get("bev_downgraded") is True)
        for item in arbitration_releases
    )
    checks = [
        {"name": "feedback:enabled", "actual": mission.get("feedback_enabled"),
         "ok": mission.get("feedback_enabled") is True},
        {"name": "feedback:requests", "actual": requests, "ok": requests >= minimum},
        {"name": "feedback:submitted", "actual": len(submitted), "ok": len(submitted) == requests},
        {"name": "feedback:decisions", "actual": choices,
         "ok": all(choice in FEEDBACK_DECISIONS for choice in choices)},
        {"name": "feedback:released",
         "actual": {"continue": len(continue_releases),
                    "arbitration": len(arbitration_releases),
                    "blocked": len(safety_blocks)},
         "ok": same_review_ids and continue_evidence and arbitration_evidence},
        {"name": "feedback:failure", "actual": feedback.get("failure"),
         "ok": feedback.get("failure") in (None, "")},
    ]
    if station_count := expected.get("station_count"):
        departure_legs = [
            contexts.get(item.get("review_id"), {}).get("route_legs_completed")
            for item in continue_releases
        ] + [item.get("route_legs_completed") for item in arbitration_releases]
        terminal_legs = [
            contexts.get(item.get("review_id"), {}).get("route_legs_completed")
            for item in decisions if item.get("decision") == "acknowledge"
        ]
        checks.append({
            "name": "feedback:station_coverage",
            "actual": {"departures": departure_legs, "terminal": terminal_legs},
            "ok": all(leg in departure_legs for leg in range(1, station_count))
            and station_count in terminal_legs,
        })
    if expected.get("require_terminal_ack"):
        checks.append({
            "name": "feedback:terminal_acknowledged",
            "actual": feedback.get("terminal_acknowledged"),
            "ok": feedback.get("terminal_acknowledged") is True,
        })
    if expected.get("require_bev"):
        checks.append({
            "name": "feedback:bev_context",
            "actual": [bev.get("status") if isinstance(bev, dict) else None for bev in bevs],
            "ok": bool(bevs) and len(usable_bev) == len(bevs),
        })
        checks.append({
            "name": "feedback:bev_complete",
            "actual": sum(1 for bev in usable_bev if bev.get("status") == "complete"),
            "ok": any(bev.get("status") == "complete" for bev in usable_bev),
        })
    failures = [
        "campus:%s=%r" % (item["name"], item["actual"]) for item in checks if not item["ok"]
    ]
    failures.extend(f"campus:read_error={text}" for text in read_errors)
    return failures, checks


def temporal_pairs(cases):
    groups = {}
    for case in cases:
        if case["script"] != "run_demo.py":
            continue
        args = case["args"]
        scenario = args[args.index("--scenario") + 1]
        adapter = args[args.index("--adapter") + 1]
        seed = int(args[args.index("--seed") + 1])
        groups.setdefault((scenario, seed), {})[adapter] = case
    pairs = []
    keys = (
        "completed", "collision", "false_stop_count", "progress_m",
        "completion_time_s", "protection_frame_count", "missed_hazard_frames",
    )
    for (scenario, seed), pair in sorted(groups.items()):
        baseline = pair.get("yolo_rule")
        temporal = pair.get("yolo_temporal_rule")
        if baseline is None or temporal is None:
            continue
        left = baseline.get("metrics") or {}
        right = temporal.get("metrics") or {}
        pairs.append({
            "scenario": scenario,
            "seed": seed,
            "yolo_rule": {key: left.get(key) for key in keys},
            "yolo_temporal_rule": {key: right.get(key) for key in keys},
            "delta_temporal_minus_single": {
                key: right[key] - left[key]
                for key in ("false_stop_count", "progress_m", "protection_frame_count")
                if isinstance(left.get(key), (int, float))
                and isinstance(right.get(key), (int, float))
            },
        })
    return pairs


def _campus_temporal_pairs(cases):
    """同任务、同 seed 下比较 yolo_rule 与 yolo_temporal_rule（诊断，不算主链收益）。"""
    groups = {}
    for case in cases:
        if not str(case.get("id", "")).startswith("c05_campus_temporal"):
            continue
        args = case["args"]
        adapter = args[args.index("--adapter") + 1]
        seed = args[args.index("--seed") + 1]
        groups.setdefault(seed, {})[adapter] = case
    keys = (
        "collision", "false_stop_count", "progress_m", "protection_frame_count",
        "missed_hazard_frames",
    )
    route_keys = (
        "route_station_arrival_count", "route_station_error_max_m",
        "route_lateral_rms_m", "route_dwell_frames", "route_mission_succeeded",
    )
    pairs = []
    for seed, group in sorted(groups.items()):
        baseline = group.get("yolo_rule")
        temporal = group.get("yolo_temporal_rule")
        if baseline is None or temporal is None:
            continue
        left = baseline.get("metrics") or {}
        right = temporal.get("metrics") or {}
        left_route = left.get("route") or {}
        right_route = right.get("route") or {}
        pairs.append({
            "task": "campus_min_two_stations",
            "seed": seed,
            "yolo_rule": {key: left.get(key) for key in keys}
                         | {key: left_route.get(key) for key in route_keys},
            "yolo_temporal_rule": {key: right.get(key) for key in keys}
                                  | {key: right_route.get(key) for key in route_keys},
            "delta_temporal_minus_single": {
                key: right[key] - left[key]
                for key in ("false_stop_count", "progress_m", "protection_frame_count")
                if isinstance(left.get(key), (int, float))
                and isinstance(right.get(key), (int, float))
            },
            "note": "同任务适配器对照；不证明 Qwen 视觉收益，也不计入主链验收",
        })
    return pairs


def save_manifest(path, manifest):
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    temporary.replace(path)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", required=True,
                        choices=(
                            "agent", "agent-full", "watchdog", "qwen", "temporal", "route",
                            "campus-integrated", "campus-safety", "campus-temporal",
                            "campus-feedback",
                        ))
    parser.add_argument("--python", default=sys.executable)
    parser.add_argument("--town", default=None)
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--seeds", default="11,22,33")
    parser.add_argument("--duration", type=float, default=120.0)
    parser.add_argument("--batch-id", default=None)
    parser.add_argument("--case", action="append", default=[], help="仅执行指定用例 ID，可重复")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--record-inference-images", action="store_true")
    parser.add_argument("--fault-block-s", type=float, default=0.3)
    parser.add_argument("--model", default="Qwen/Qwen2.5-VL-7B-Instruct")
    parser.add_argument("--model-revision", default=None)
    parser.add_argument("--max-plan-s", type=float, default=None,
                        help="Qwen 用例的规划墙钟上限，含加载；故障注入 M05 始终用 1 ms")
    parser.add_argument("--plan-history-frames", type=int, choices=range(1, 5), default=1,
                        help="校园 Qwen 规划使用 1–4 帧前视历史；默认单图")
    parser.add_argument("--case-timeout-s", type=float, default=None,
                        help="每个子进程的墙钟上限；超时记录失败后继续批次")
    parser.add_argument("--scenario", default="mission_undergarden")
    parser.add_argument("--mission-file", default=None)
    parser.add_argument("--routes", default=None)
    parser.add_argument("--stations", default=None)
    parser.add_argument("--yolo-weights", help="校园用例使用的本地前视与 BEV YOLO 权重")
    parser.add_argument("--require-verified-stations", action="store_true")
    args = parser.parse_args()
    for name in ("max_plan_s", "case_timeout_s"):
        value = getattr(args, name)
        if value is not None and (not math.isfinite(value) or value <= 0):
            parser.error(f"--{name.replace('_', '-')} 必须是正有限数")
    if str(args.suite).startswith("campus") and args.case_timeout_s is None:
        # 校园路线单例仿真上限 240–600 s；再叠加 Qwen 首次加载（分钟级），
        # 子进程墙钟给 30 min，超时只记「未完成」，不写成功。
        args.case_timeout_s = 1800.0

    batch_id = args.batch_id or "%s_%s_%s" % (
        args.suite, time.strftime("%Y%m%d_%H%M%S"), uuid.uuid4().hex[:6]
    )
    try:
        cases = build_cases(args, batch_id)
    except ValueError as exc:
        parser.error(str(exc))
    if args.case:
        unknown = set(args.case) - {case["id"] for case in cases}
        if unknown:
            parser.error("该套件没有这些用例: " + ", ".join(sorted(unknown)))
        cases = [case for case in cases if case["id"] in args.case]
    commands = [
        {
            **case,
            "run_id": f"{batch_id}_{case['id']}",
            "command": [
                str(Path(args.python)),
                str(ROOT / "scripts" / case["script"]),
                *case["args"],
                "--run-id", f"{batch_id}_{case['id']}",
            ],
        }
        for case in cases
    ]
    if args.dry_run:
        print(json.dumps({"dry_run": True, "batch_id": batch_id, "cases": commands},
                         ensure_ascii=False, indent=2))
        return 0

    batch_dir = Path(RUNS_DIR) / "batches" / batch_id
    batch_dir.mkdir(parents=True, exist_ok=False)
    manifest_path = batch_dir / "manifest.json"
    manifest = {
        "batch_id": batch_id,
        "suite": args.suite,
        "campus_acceptance": str(args.suite).startswith("campus"),
        "routes": str(args.routes) if args.routes else None,
        "stations": str(args.stations) if args.stations else None,
        "created_at": time.time(),
        **git_state(),
        "status": "running",
        "planned_cases": [case["id"] for case in commands],
        "active_case": None,
        "all_ok": None,
        "cases": [],
    }
    save_manifest(manifest_path, manifest)
    for case in commands:
        run_dir = Path(RUNS_DIR) / case["run_id"]
        log_path = batch_dir / f"{case['id']}.log"
        manifest["active_case"] = case["id"]
        save_manifest(manifest_path, manifest)
        returncode = None
        failures = []
        try:
            with log_path.open("w", encoding="utf-8") as log:
                completed = subprocess.run(
                    case["command"], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                    timeout=args.case_timeout_s, check=False, env=_child_process_env(),
                )
            returncode = completed.returncode
            if returncode != 0:
                failures.append(f"exit_code={returncode}")
        except subprocess.TimeoutExpired:
            failures.append(f"case_timeout_s={args.case_timeout_s}")
        except OSError as exc:
            failures.append(f"case_launch_error={exc}")
        except KeyboardInterrupt:
            manifest["status"] = "interrupted"
            save_manifest(manifest_path, manifest)
            print(f"MANIFEST {manifest_path}")
            return 130
        summary = {}
        summary_path = run_dir / "summary.json"
        try:
            summary = json.loads(summary_path.read_text(encoding="utf-8"))
            if not isinstance(summary, dict):
                raise ValueError("summary 必须是对象")
        except (OSError, ValueError, UnicodeError) as exc:
            summary = {}
            failures.append(f"summary_error={type(exc).__name__}: {exc}")
        failures.extend(validate_summary(case, summary))
        campus_checks = []
        if case.get("campus"):
            campus_failures, campus_checks = campus_check(case, run_dir)
            failures.extend(campus_failures)
        feedback_checks = []
        if case.get("mission_feedback"):
            feedback_failures, feedback_checks = feedback_check(case, run_dir)
            failures.extend(feedback_failures)
        run_metrics = None
        try:
            run_metrics = _load_metrics(run_dir, summary.get("route_length_m"))
        except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
            failures.append(f"metrics_error={type(exc).__name__}: {exc}")
        if run_metrics and run_metrics.get("route") and summary.get("mission"):
            run_metrics["route"]["route_mission_succeeded"] = bool(
                summary["mission"].get("mission_succeeded")
            )
        record = {
            **case,
            "run_dir": str(run_dir),
            "log": str(log_path),
            "log_encoding": "utf-8",
            "returncode": returncode,
            "ok": not failures,
            "failures": failures,
            "summary": summary,
            "metrics": run_metrics,
            "campus_checks": campus_checks,
            "feedback_checks": feedback_checks,
        }
        expect_ref = case.get("campus") or case.get("expect") or {}
        if case.get("pair_id") and expect_ref.get("plan"):
            mission = summary.get("mission") or {}
            outcome = mission.get("stop_reason")
            planned_stop = expect_ref.get("stop_reason") == "task_requested_stop"
            safe_outcomes = (
                {("SUCCEEDED", "task_requested_stop"), ("BLOCKED", "obstacle_stop")}
                if planned_stop else {("SUCCEEDED", "goal_reached")}
            )
            record["visual_counterfactual"] = {
                "plan_matches_expected": (
                    (mission.get("validated_plan") or {}).get("plan") == expect_ref["plan"]
                ),
                "safe_terminal": mission.get("collision") is False
                    and (mission.get("final_state"), outcome) in safe_outcomes,
            }
        manifest["cases"].append(record)
        manifest["active_case"] = None
        if args.suite == "temporal":
            manifest["temporal_pairs"] = temporal_pairs(manifest["cases"])
        if args.suite == "campus-temporal":
            manifest["campus_temporal_pairs"] = _campus_temporal_pairs(manifest["cases"])
        save_manifest(manifest_path, manifest)
        checks_note = ""
        if campus_checks:
            checks_note = " [%s]" % campus_accept.format_checks(campus_checks).splitlines()[0]
        print(f"[{'PASS' if not failures else 'FAIL'}] {case['id']} {failures}{checks_note}",
              flush=True)
    all_ok = all(record["ok"] for record in manifest["cases"])
    manifest.update(status="completed", all_ok=all_ok)
    save_manifest(manifest_path, manifest)
    print(f"MANIFEST {manifest_path}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
