"""校园验收（campus-integrated）的硬检查：启动闸门 + 运行后断言。

为什么单独一层
--------------
``run_validation_matrix.py`` 原来只比对 ``summary.json`` 里的 ``mission_succeeded``。
在 Town10 的 ``route`` 套件里已经出现「任务成功但 ``collision=true`` 仍判 PASS」，
再把它直接套到校园验收，等于把「跑了」当成「验收通过」。所以校园套件把断言
集中到这里，全部是**纯函数**（不 import carla、不读 yaml、不调模型），既能被
矩阵调用，也能被 ``scripts/verify_campus_run.py`` 事后复核。

两级检查
--------
1. ``require_launch``：**启动前**（拿到真实地图名和车辆蓝图之后、跑任何仿真之前）
   确认地图／车辆／规划器／实时 VLM／不带 ``--mission-file``。任何一条不满足
   就退出，不产生「看起来像验收」的 run。
2. ``check_run``：**跑完之后**逐条核对地图、车辆、真实 Qwen 原文、实际执行计划、
   到站停稳、dwell 时长、再起步、终态、零碰撞、保护介入、记录与图片完整性。

口径说明
--------
- 只认 ``undergarden_real``（按 ``RoadMap.name`` 的最后一段判断，CARLA 返回的是
  带包路径的全名）；
- 「停稳」用速度阈值判断，不是「进入站点判定半径」；
- dwell 用逐帧 ``route_state == 'dwelling'`` 的实际仿真时长累计，不用计划值自证；
- 再起步要求下一段实际出现过 ``speed >= restart_speed_mps`` 的帧；
- 保护介入默认零容忍；只有当用例显式声明 ``allow_protection`` 时，才允许对应
  计数非零（watchdog 故障注入用例），且仍要求碰撞为零、终态成功。
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

#: 校园验收唯一认可的地图。按 ``map_name.rsplit("/", 1)[-1]`` 比较。
CAMPUS_MAP_BASENAME = "undergarden_real"

#: 校园验收唯一认可的车辆蓝图。
CAMPUS_VEHICLE_BLUEPRINT = "vehicle.aie1903.campusbus"

#: 默认停稳速度阈值（m/s）；与 ``MISSION_STANDSTILL_MPS`` 一致。
STANDSTILL_MPS = 0.1

#: 「再起步」判定：下一段至少达到这个速度。
RESTART_SPEED_MPS = 1.0

#: dwell 时长与帧间隔的容差（秒）。
DWELL_TOLERANCE_S = 0.2

#: 记录产物里必须存在的文件。
REQUIRED_ARTIFACTS = (
    "meta.json",
    "summary.json",
    "frames.jsonl",
    "missions.jsonl",
)


class CampusGateError(RuntimeError):
    """启动前的校园硬检查失败；消息里带全部失败项。"""


def map_basename(name: Optional[str]) -> str:
    """CARLA 的地图全名（``/Game/.../undergarden_real``）只取最后一段。"""
    text = str(name or "").strip().replace("\\", "/")
    return text.rsplit("/", 1)[-1]


@dataclass(frozen=True)
class LaunchFacts:
    """启动时可从 CARLA／CLI 直接读到的事实。"""

    map_name: str
    ego_blueprint: str
    planner_type: str
    realtime_vlm: bool
    mission_file: Optional[str] = None
    routes_file: Optional[str] = None
    stations_file: Optional[str] = None
    require_verified_stations: bool = False

    def describe(self) -> Dict[str, Any]:
        return {
            "map_name": self.map_name,
            "map_basename": map_basename(self.map_name),
            "ego_blueprint": self.ego_blueprint,
            "planner_type": self.planner_type,
            "realtime_vlm": bool(self.realtime_vlm),
            "mission_file": self.mission_file,
            "routes_file": self.routes_file,
            "stations_file": self.stations_file,
            "require_verified_stations": bool(self.require_verified_stations),
        }


def check_launch(facts: LaunchFacts) -> List[str]:
    """返回失败项列表；空列表表示可以开始跑校园验收。"""
    failures: List[str] = []
    if map_basename(facts.map_name) != CAMPUS_MAP_BASENAME:
        failures.append(
            "地图必须是 %s，实际是 %r" % (CAMPUS_MAP_BASENAME, facts.map_name or None)
        )
    if str(facts.ego_blueprint or "").strip() != CAMPUS_VEHICLE_BLUEPRINT:
        failures.append(
            "车辆蓝图必须是 %s，实际是 %r"
            % (CAMPUS_VEHICLE_BLUEPRINT, facts.ego_blueprint)
        )
    if str(facts.planner_type or "").strip() != "qwen":
        failures.append(f"规划器必须是 qwen，实际是 {facts.planner_type!r}")
    if facts.realtime_vlm is not True:
        failures.append(f"realtime_vlm 必须为 true，实际是 {facts.realtime_vlm!r}")
    if facts.mission_file:
        failures.append(f"主验收不得携带 --mission-file（实际 {facts.mission_file!r}）")
    if not facts.routes_file or not facts.stations_file:
        failures.append(
            "路线／站点库必须显式给出：--routes 与 --stations 都不能缺"
        )
    return failures


def require_launch(facts: LaunchFacts) -> None:
    """启动闸门；不满足就抛 ``CampusGateError``（不跑仿真、不产生 run）。"""
    failures = check_launch(facts)
    if failures:
        raise CampusGateError(
            "校园验收启动前置条件不满足：\n  - " + "\n  - ".join(failures)
        )


# ---------------------------------------------------------------- 计划比对


def plan_signature(payload: Any) -> Tuple[Tuple[str, Optional[str]], ...]:
    """把计划压成「技能身份序列」，忽略 dwell／半径等默认参数差异。

    ``payload`` 可以是 ``ParsedMissionPlan``／``{'skills': [...]}``／技能列表。
    """
    if payload is None:
        return ()
    skills: Sequence[Any]
    if hasattr(payload, "skills"):
        skills = list(payload.skills)
    elif isinstance(payload, dict):
        # 兼容 ``ValidatedMissionPlan.as_dict()`` 的 {"plan": {...}} 包装。
        inner = payload.get("plan")
        if isinstance(inner, dict) and "skills" not in payload:
            payload = inner
        skills = list(payload.get("skills") or [])
    elif isinstance(payload, (list, tuple)):
        skills = list(payload)
    else:
        raise TypeError(f"无法识别的计划类型: {type(payload)!r}")

    signature: List[Tuple[str, Optional[str]]] = []
    for item in skills:
        if isinstance(item, dict):
            name = str(item.get("name") or "")
            target = (
                item.get("station_id")
                or item.get("route_id")
                or (
                    "%.6f" % float(item["distance_m"])
                    if item.get("distance_m") is not None
                    else None
                )
            )
        else:
            name = str(getattr(item, "name", ""))
            target = getattr(item, "station_id", None) or getattr(item, "route_id", None)
            if target is None:
                distance = getattr(item, "distance_m", None)
                target = "%.6f" % float(distance) if distance is not None else None
        signature.append((name, str(target) if target is not None else None))
    return tuple(signature)


def signature_text(signature: Sequence[Tuple[str, Optional[str]]]) -> str:
    if not signature:
        return "（空计划）"
    return " -> ".join(
        "%s(%s)" % (name, target if target is not None else "") for name, target in signature
    )


# ---------------------------------------------------------------- 运行后断言


def _frame_speed(frame: Dict[str, Any]) -> Optional[float]:
    for key in ("truth_speed_mps", "speed_mps"):
        value = frame.get(key)
        if value is None:
            continue
        try:
            number = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(number):
            return number
    return None


def _frame_time(frame: Dict[str, Any]) -> Optional[float]:
    try:
        value = float(frame.get("frame_timestamp"))
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _median_interval(frames: Sequence[Dict[str, Any]]) -> float:
    times = [t for t in (_frame_time(item) for item in frames) if t is not None]
    if len(times) < 2:
        return 0.0
    gaps = sorted(b - a for a, b in zip(times, times[1:]) if b >= a)
    if not gaps:
        return 0.0
    return gaps[len(gaps) // 2]


def _add(checks: List[Dict[str, Any]], name: str, expect: Any, actual: Any, ok: bool) -> None:
    checks.append({
        "name": name,
        "expect": expect,
        "actual": actual,
        "ok": bool(ok),
    })


def _planned_dwell(mission: Dict[str, Any]) -> Dict[str, float]:
    executed = (mission.get("executed_plan") or {}).get("plan") or {}
    result: Dict[str, float] = {}
    for item in executed.get("skills") or []:
        if item.get("name") == "stop_at_station":
            dwell = item.get("dwell_s")
            if dwell is not None:
                result[str(item.get("station_id"))] = float(dwell)
    return result


def _require_float(value: Any) -> Optional[float]:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def check_run(
    *,
    meta: Dict[str, Any],
    summary: Dict[str, Any],
    expected: Dict[str, Any],
    frames: Iterable[Dict[str, Any]] = (),
    mission_events: Iterable[Dict[str, Any]] = (),
    image_stats: Optional[Dict[str, Any]] = None,
    artifacts: Optional[Dict[str, bool]] = None,
) -> List[Dict[str, Any]]:
    """跑完后的校园验收断言；返回 ``[{'name','expect','actual','ok'}]``。

    Args:
        meta: ``meta.json`` 内容。
        summary: ``summary.json`` 内容。
        expected: 用例声明，支持 ``plan``（必需身份序列）、``station_order``、
            ``route_id``、``min_restarts``、``allow_protection``、
            ``require_images``（默认 True 当 ``record_inference_images``）、
            ``image_write_timeout_s`` 不参与判定。
        frames: ``frames.jsonl`` 记录（可为生成器）。
        mission_events: ``missions.jsonl`` 记录。
        image_stats: ``summary['image_writer']``；缺省时从 summary 里取。
        artifacts: 产物存在性（相对文件名 → bool）。
    """
    frame_list = list(frames)
    event_list = list(mission_events)
    checks: List[Dict[str, Any]] = []
    mission = summary.get("mission") or {}
    if image_stats is None:
        image_stats = summary.get("image_writer")

    # ---- 1) 地图／车辆／规划器：同一个 run 里必须自洽 ----
    diagnostic = bool(expected.get("diagnostic"))
    actual_map = map_basename(meta.get("map"))
    _add(
        checks,
        "map_basename",
        CAMPUS_MAP_BASENAME,
        actual_map,
        actual_map == CAMPUS_MAP_BASENAME,
    )
    blueprint = str(meta.get("vehicle_dynamics_blueprint") or "")
    _add(
        checks,
        "vehicle_blueprint",
        CAMPUS_VEHICLE_BLUEPRINT,
        blueprint,
        blueprint == CAMPUS_VEHICLE_BLUEPRINT,
    )
    if diagnostic:
        # 诊断用例（JSON 任务 + 规则适配器，如 campus-temporal 的 A/B 对照）本来
        # 就不是真实 Qwen 运行。这里把主验收的三条断言**反过来**断言，仍然证明
        # 「它确实是诊断运行」，而不是把这些检查悄悄放掉。
        planner = str(meta.get("planner_type") or "")
        _add(checks, "planner_diagnostic", "json", planner, planner == "json")
        _add(
            checks,
            "realtime_vlm_off",
            False,
            meta.get("realtime_vlm"),
            meta.get("realtime_vlm") is False,
        )
        _add(
            checks,
            "mission_file_present",
            True,
            bool(meta.get("mission_file")),
            bool(meta.get("mission_file")),
        )
    else:
        _add(checks, "planner_type", "qwen", meta.get("planner_type"),
             str(meta.get("planner_type") or "") == "qwen")
        _add(checks, "realtime_vlm", True, meta.get("realtime_vlm"),
             meta.get("realtime_vlm") is True)
        _add(checks, "mission_file_absent", None, meta.get("mission_file"),
             not meta.get("mission_file"))

    # ---- 2) 路线／站点库的版本、来源与文件哈希 ----
    library = meta.get("route_library") or {}
    routes = (library.get("routes") or {}) if isinstance(library, dict) else {}
    library_version = (library.get("library_version") if isinstance(library, dict) else None)
    first_route = next(iter(routes.values()), {}) if isinstance(routes, dict) else {}
    route_version = first_route.get("version")
    route_source = first_route.get("source")
    _add(
        checks,
        "route_library_provenance",
        "library_version/route version/source 均非空",
        {
            "library_version": library_version,
            "route_version": route_version,
            "source": route_source,
        },
        bool(library_version) and bool(route_version) and bool(route_source),
    )
    route_files = meta.get("route_files") or {}
    hashes_ok = True
    hash_detail: Dict[str, Any] = {}
    for kind in ("routes", "stations"):
        record = route_files.get(kind) or {}
        digest = str(record.get("sha256") or "")
        hash_detail[kind] = digest[:12] or None
        if len(digest) != 64:
            hashes_ok = False
    _add(checks, "route_file_sha256", "routes/stations 都有 64 位 SHA-256", hash_detail, hashes_ok)

    station_library = meta.get("station_library") or {}
    station_rows = station_library.get("stations") or {}
    station_order_expected = [str(item) for item in (expected.get("station_order") or [])]
    if expected.get("require_verified_stations", True) and station_order_expected:
        unverified = [
            sid for sid, item in station_rows.items()
            if isinstance(item, dict) and not item.get("verified")
        ]
        version_match = (
            station_library.get("routes_library_version") == library_version
        )
        _add(
            checks,
            "station_library_verified",
            "require_verified=true、全部站点 verified、库版本与路线库一致",
            {
                "require_verified": bool(station_library.get("require_verified")),
                "unverified": unverified,
                "routes_library_version": station_library.get("routes_library_version"),
                "route_library_version": library_version,
            },
            bool(station_library.get("require_verified"))
            and not unverified
            and bool(station_rows)
            and version_match,
        )

    # ---- 3) 真实模型原文、解析结果与实际执行计划一致 ----
    raw_text = mission.get("raw_text")
    _add(checks, "raw_model_text", "非空", "空" if not raw_text else f"{len(str(raw_text))} 字符",
         bool(raw_text))
    _add(checks, "plan_error", None, mission.get("plan_error"), mission.get("plan_error") is None)

    expected_sig = plan_signature(expected.get("plan"))
    validated_sig = plan_signature(mission.get("validated_plan"))
    executed_sig = plan_signature(mission.get("executed_plan"))
    if expected_sig:
        _add(checks, "validated_plan_matches", signature_text(expected_sig),
             signature_text(validated_sig), validated_sig == expected_sig)
        _add(checks, "executed_plan_matches", signature_text(expected_sig),
             signature_text(executed_sig), executed_sig == expected_sig)
    _add(checks, "validated_equals_executed", "一致",
         "一致" if validated_sig == executed_sig else signature_text(executed_sig),
         validated_sig == executed_sig)

    station_order = [str(item) for item in (expected.get("station_order") or [])]
    executed_stations = [str(item) for item in (meta.get("executed_station_ids") or [])]
    if station_order:
        _add(checks, "station_order", " -> ".join(station_order),
             " -> ".join(executed_stations), executed_stations == station_order)
    route_id = expected.get("route_id")
    executed_routes = [str(item) for item in (meta.get("executed_route_ids") or [])]
    if route_id:
        _add(checks, "route_id", route_id, executed_routes,
             executed_routes == [str(route_id)])

    plan_latched = next(
        (item for item in event_list if item.get("event") == "plan_latched"), {}
    )
    latched_skills = plan_signature({"skills": plan_latched.get("skills") or []})
    if expected_sig:
        _add(
            checks,
            "latched_plan_matches",
            signature_text(expected_sig),
            signature_text(latched_skills),
            latched_skills == expected_sig,
        )

    # ---- 4) 终态与碰撞 ----
    expected_stop_reason = str(expected.get("stop_reason", "goal_reached"))
    _add(checks, "final_state", "SUCCEEDED", mission.get("final_state"),
         mission.get("final_state") == "SUCCEEDED")
    _add(checks, "stop_reason", expected_stop_reason, mission.get("stop_reason"),
         mission.get("stop_reason") == expected_stop_reason)
    _add(checks, "mission_succeeded", True, mission.get("mission_succeeded"),
         mission.get("mission_succeeded") is True)
    _add(checks, "collision", False, mission.get("collision"), mission.get("collision") is False)
    if not frame_list:
        _add(checks, "truth_collision_frames", "无碰撞帧", "frames.jsonl 为空", False)
    else:
        collided = [item for item in frame_list if item.get("truth_collision")]
        _add(checks, "truth_collision_frames", 0, len(collided), not collided)

    # ---- 5) 到站停稳 / dwell / 再起步（逐帧证据）----
    dwell_plan = _planned_dwell(mission)
    dwell_required = _require_float(expected.get("dwell_s"))
    frame_interval = _median_interval(frame_list)
    for station_id in station_order:
        frames_at = [
            item
            for item in frame_list
            if item.get("route_state") == "dwelling"
            and str(item.get("skill_station_id")) == station_id
        ]
        if not frames_at:
            _add(checks, f"station_dwell[{station_id}]", "出现 dwelling 帧", 0, False)
            _add(checks, f"station_standstill[{station_id}]", "dwell 期间速度 <= %g" % STANDSTILL_MPS,
                 None, False)
            continue
        speeds = [s for s in (_frame_speed(item) for item in frames_at) if s is not None]
        max_speed = max(speeds) if speeds else None
        _add(
            checks,
            f"station_standstill[{station_id}]",
            "dwell 期间速度 <= %g" % STANDSTILL_MPS,
            None if max_speed is None else round(max_speed, 3),
            max_speed is not None and max_speed <= STANDSTILL_MPS + 1e-6,
        )
        times = [t for t in (_frame_time(item) for item in frames_at) if t is not None]
        measured = (max(times) - min(times) + frame_interval) if len(times) >= 2 else 0.0
        required = dwell_required if dwell_required is not None else dwell_plan.get(station_id, 0.0)
        _add(
            checks,
            f"station_dwell_seconds[{station_id}]",
            ">= %.2f s" % required,
            round(measured, 2),
            required <= 0.0 or measured + DWELL_TOLERANCE_S >= required,
        )
        errors = [
            _require_float(item.get("goal_distance_m")) for item in frames_at
        ]
        errors = [value for value in errors if value is not None]
        radius = None
        for item in (mission.get("executed_plan") or {}).get("plan", {}).get("skills", []):
            if item.get("name") == "stop_at_station" and str(item.get("station_id")) == station_id:
                radius = _require_float(item.get("stop_radius_m"))
        _add(
            checks,
            f"station_arrival_radius[{station_id}]",
            "到站距离 <= %s" % (radius if radius is not None else "判定半径"),
            None if not errors else round(min(errors), 3),
            bool(errors) and radius is not None and min(errors) <= radius + 1e-6,
        )

    # 再起步：除最后一段外的每一段都要有实际运动
    leg_speeds: Dict[int, List[float]] = {}
    for item in frame_list:
        leg = item.get("route_leg_index")
        if leg is None:
            continue
        try:
            index = int(leg)
        except (TypeError, ValueError):
            continue
        speed = _frame_speed(item)
        if speed is not None:
            leg_speeds.setdefault(index, []).append(speed)
    min_restarts = int(expected.get("min_restarts", max(len(station_order) - 1, 0)))
    restarted = [
        index for index, speeds in leg_speeds.items()
        if index > 0 and speeds and max(speeds) >= RESTART_SPEED_MPS
    ]
    if min_restarts > 0 or leg_speeds:
        _add(
            checks,
            "restart_after_dwell",
            ">= %d 段再起步（speed >= %g）" % (min_restarts, RESTART_SPEED_MPS),
            restarted,
            len(restarted) >= min_restarts,
        )
    history = [item.get("leg_index") for item in (mission.get("route_history") or [])]
    if station_order:
        _add(
            checks,
            "route_legs_completed",
            len(station_order),
            len(history),
            len(history) >= len(station_order),
        )

    # ---- 6) 保护介入：默认零容忍 ----
    allowed = set(expected.get("allow_protection") or [])
    if diagnostic:
        # 诊断用例不接 Qwen，也没有 --allow-protection 声明；supervisor_frames
        # 来自规则适配器的 hold-last 判定，属预期行为，单独放行并在 expect 里
        # 写明，不污染主验收「未声明保护介入为 0」的口径。
        allowed.add("supervisor_frames")
    protection_keys = (
        "protection_frames",
        "supervisor_frames",
        "supervisor_discards",
        "inference_timeouts",
        "late_results_discarded",
        "watchdog_frames",
        "stale_results",
        "stale_action_expiries",
        "adapter_errors",
    )
    protection_detail = {key: summary.get(key) for key in protection_keys}
    undeclared = [
        key for key in protection_keys
        if key not in allowed and int(summary.get(key) or 0) != 0
    ]
    _add(
        checks,
        "protection_interventions",
        "未声明的保护介入为 0" if not allowed else f"只允许 {sorted(allowed)}",
        {"undeclared": undeclared, **protection_detail},
        not undeclared,
    )

    # ---- 7) 记录与图片完整性 ----
    present = dict(artifacts or {})
    missing = [name for name in REQUIRED_ARTIFACTS if not present.get(name, True)]
    _add(checks, "artifacts", "meta/summary/frames/missions 齐全", missing, not missing)
    if present.get("frames_lines") is not None:
        _add(checks, "frames_nonempty", ">= 1 帧", present.get("frames_lines"),
             int(present.get("frames_lines") or 0) >= 1)
    if present.get("missions_lines") is not None:
        _add(checks, "missions_nonempty", ">= 1 条", present.get("missions_lines"),
             int(present.get("missions_lines") or 0) >= 1)
    plan_image = mission.get("image_file")
    if bool(expected.get("require_plan_image", True)):
        _add(checks, "plan_image", "计划依据图已保存", plan_image, bool(plan_image))

    require_images = bool(expected.get("require_images", True))
    if require_images:
        if not isinstance(image_stats, dict):
            _add(checks, "image_integrity", "written == submitted 且 dropped/errors 为 0", None, False)
        else:
            submitted = int(image_stats.get("submitted") or 0)
            written = int(image_stats.get("written") or 0)
            dropped = int(image_stats.get("dropped") or 0)
            errors = list(image_stats.get("errors") or [])
            summary_text = {
                "submitted": submitted,
                "written": written,
                "dropped": dropped,
                "errors": len(errors),
            }
            _add(
                checks,
                "image_integrity",
                "written == submitted 且 dropped/errors 为 0",
                summary_text,
                submitted > 0 and written == submitted and dropped == 0 and not errors,
            )
    return checks


def expected_from_meta(
    meta: Dict[str, Any],
    *,
    allow_protection: Optional[Sequence[str]] = None,
    dwell_s: Optional[float] = None,
) -> Dict[str, Any]:
    """从 ``meta.json`` 重建验收期望，供事后复核（不需要再调矩阵）。

    依赖 ``run_mission.py`` 记录的两块：``required_plan.plan``（这次要求的计划）
    与 ``station_library``（站点属于哪条路线）。缺 ``required_plan`` 时拒绝复核——
    没有「要求的计划」就无法判断模型是否执行了意外路线。
    """
    if allow_protection is None:
        declared = (meta.get("campus_acceptance") or {}).get("allow_protection") or []
        if not isinstance(declared, (list, tuple)):
            raise ValueError("campus_acceptance.allow_protection 必须是列表")
        allow_protection = declared
    required = (meta.get("required_plan") or {}).get("plan")
    if not required:
        raise ValueError("meta.json 里没有 required_plan.plan：这次 run 不是校园验收运行")
    skills = list(required.get("skills") or [])
    stations = [
        str(item.get("station_id"))
        for item in skills
        if item.get("name") == "stop_at_station"
    ]
    routes = [
        str(item.get("route_id"))
        for item in skills
        if item.get("name") == "follow_route"
    ]
    route_id = routes[0] if routes else None
    if route_id is None and stations:
        library = (meta.get("station_library") or {}).get("stations") or {}
        first = library.get(stations[0]) if isinstance(library, dict) else None
        route_id = (first or {}).get("route_id")
    plan_dwell = [
        float(item["dwell_s"])
        for item in skills
        if item.get("name") == "stop_at_station" and item.get("dwell_s") is not None
    ]
    return {
        "plan": required,
        "station_order": stations,
        "route_id": route_id,
        "min_restarts": max(len(stations) - 1, 0),
        "dwell_s": float(dwell_s) if dwell_s is not None else (max(plan_dwell) if plan_dwell else 0.0),
        "stop_reason": "task_requested_stop" if not stations and not routes else "goal_reached",
        "allow_protection": list(allow_protection),
        "require_images": True,
        "require_plan_image": str(meta.get("planner_type") or "") == "qwen",
    }


def all_ok(checks: Sequence[Dict[str, Any]]) -> bool:
    return all(item.get("ok") is True for item in checks) and bool(checks)


def format_checks(checks: Sequence[Dict[str, Any]], limit: int = 40) -> str:
    """终端输出：先列失败项，再给总数。"""
    failures = [item for item in checks if not item.get("ok")]
    lines = [
        "校园验收断言：%d/%d 通过" % (len(checks) - len(failures), len(checks))
    ]
    for item in failures[:limit]:
        lines.append(
            "  [FAIL] {name}: 期望 {expect}, 实际 {actual}".format(**item)
        )
    if len(failures) > limit:
        lines.append("  ...（还有 %d 项失败）" % (len(failures) - limit))
    return "\n".join(lines)


def load_jsonl(path: Any) -> List[Dict[str, Any]]:
    """读 JSONL；空行跳过，坏行抛 ValueError（不静默丢证据）。"""
    records: List[Dict[str, Any]] = []
    with open(path, encoding="utf-8") as fp:
        for number, line in enumerate(fp, start=1):
            text = line.strip()
            if not text:
                continue
            try:
                records.append(json.loads(text))
            except json.JSONDecodeError as exc:
                raise ValueError(f"{path}:{number}: {exc}") from exc
    return records


@dataclass
class CampusRunEvidence:
    """一次 run 的验收输入，便于脚本组装。"""

    run_dir: Any
    meta: Dict[str, Any] = field(default_factory=dict)
    summary: Dict[str, Any] = field(default_factory=dict)
    frames: List[Dict[str, Any]] = field(default_factory=list)
    mission_events: List[Dict[str, Any]] = field(default_factory=list)
    artifacts: Dict[str, Any] = field(default_factory=dict)


def load_run(run_dir: Any) -> Tuple[CampusRunEvidence, List[str]]:
    """读一个 run 目录；返回证据与**读取失败项**（缺文件也记成失败，不抛）。"""
    from pathlib import Path

    base = Path(run_dir)
    errors: List[str] = []
    evidence = CampusRunEvidence(run_dir=base)
    artifacts: Dict[str, Any] = {}
    for name in REQUIRED_ARTIFACTS:
        artifacts[name] = (base / name).is_file()
    frames_path = base / "frames.jsonl"
    missions_path = base / "missions.jsonl"
    try:
        evidence.meta = json.loads((base / "meta.json").read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        errors.append(f"meta.json: {type(exc).__name__}: {exc}")
    try:
        evidence.summary = json.loads((base / "summary.json").read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        errors.append(f"summary.json: {type(exc).__name__}: {exc}")
    try:
        evidence.frames = load_jsonl(frames_path)
    except (OSError, ValueError) as exc:
        errors.append(f"frames.jsonl: {type(exc).__name__}: {exc}")
    try:
        evidence.mission_events = load_jsonl(missions_path)
    except (OSError, ValueError) as exc:
        errors.append(f"missions.jsonl: {type(exc).__name__}: {exc}")
    artifacts["frames_lines"] = len(evidence.frames)
    artifacts["missions_lines"] = len(evidence.mission_events)
    evidence.artifacts = artifacts
    return evidence, errors
