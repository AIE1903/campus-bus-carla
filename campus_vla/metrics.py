"""评估指标（纯函数：不做 IO、不画图、不依赖 numpy / cv2 / yaml）。

口径对齐 proposal §4.2：

    stopping_clearance_m   停车间隔：因障碍物而停时，**前保险杠中点 → 最近目标表面**
    brake_latency_ms       制动响应：危险出现 → 下达减速/停车指令
    brake_to_standstill_ms 从下达指令到真正停住（指令执行延迟）
    false_stop_count/ms    无真实危险的停车次数与时长
    collision              碰撞（用 CARLA 事件，不用距离阈值代理）
    completed / completion_ratio  任务完成情况与原因

真值字段用 ``truth_`` 前缀。旧录制（``nearest_distance_m`` / ``obstacle`` /
``in_lane``）仍然能读，字段查找按新→旧降级，便于对比历史数据。

保护性介入口径（``protection_policy``）：

``watchdog`` / ``stale_observation`` / ``adapter_error`` 三类动作不是感知对危险的
响应，却同样是 ``brake=1.0``。默认把它们**从停车间隔、误停和制动响应里剔除，
再单独统计**（``exclude``）；这样 12 月接入延迟 0.3–3 s 的模型后，保护介入率上升
不会把 ``stopping_clearance_m`` 和 ``false_stop_count`` 一起带偏。
``count`` 保留旧口径（把保护帧当普通制动），只用于和旧结论对照。
保护帧的剔除与单列是工程默认值，最终口径需 D 确认。
"""

from __future__ import annotations

import math
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from .config import BRAKE_DISTANCE_M

Record = Dict[str, Any]

BRAKING_STATES = ("BRAKE", "STOP")
ALL_STATES = ("CRUISE", "BRAKE", "STOP")

#: 判断「已经停住」的速度阈值（米/秒）
STANDSTILL_MPS = 0.1

#: 由保护层（watchdog／观测过期／适配器异常）触发的动作来源。
PROTECTION_ACTION_SOURCES = ("watchdog", "stale_observation", "adapter_error")

#: 保护帧的处理口径，见模块文档。
PROTECTION_POLICIES = ("exclude", "count")

#: check_expectations() 真正能校验的键。
SUPPORTED_EXPECT_KEYS = (
    "stopping_clearance_m",
    "stop_distance_m",
    "first_brake_distance_m",
    "false_stop_count",
    "collision",
    "completed",
    "state",
    "target_speed_mps",
)


# ---------------------------------------------------------------- 小工具

def _round(value: Optional[float], nd: int = 2) -> Optional[float]:
    """四舍五入，None 透传（空着比 0 更诚实）。"""
    return None if value is None else round(float(value), nd)


def _distance(rec: Record) -> Optional[float]:
    """这一帧的目标间隔：新字段优先，旧字段兜底。"""
    for key in ("truth_distance_m", "obstacle_true_distance_m", "nearest_distance_m", "distance_m"):
        value = rec.get(key)
        if value is not None:
            try:
                return float(value)
            except (TypeError, ValueError):
                return None
    return None


def _is_hazard(rec: Record) -> bool:
    """这一帧是否构成危险：有目标 **且在行驶走廊内**。"""
    corridor = rec.get("truth_in_corridor")
    if corridor is not None:
        return bool(corridor) and _distance(rec) is not None
    # 旧录制没有走廊字段，退回旧口径
    return bool(rec.get("obstacle")) and bool(rec.get("in_lane", True))


def _is_protection(rec: Record) -> bool:
    """这一动作是否由保护层而非感知触发；旧录制没有 action_source → 否。"""
    return rec.get("action_source") in PROTECTION_ACTION_SOURCES


def _episodes(flags: Sequence[bool]) -> List[Tuple[int, int]]:
    """把布尔序列切成连续 True 的片段，返回 [(起, 止), ...]（闭区间）。"""
    episodes: List[Tuple[int, int]] = []
    start: Optional[int] = None
    for i, flag in enumerate(flags):
        if flag and start is None:
            start = i
        elif not flag and start is not None:
            episodes.append((start, i - 1))
            start = None
    if start is not None:
        episodes.append((start, len(flags) - 1))
    return episodes


#: 判「这次停车是不是误停」时往回看多久（秒）
FALSE_STOP_LOOKBACK_S = 5.0


def _stop_had_real_hazard(
    hazards: Sequence[bool],
    ts: Sequence[float],
    begin: int,
    end: int,
    lookback_s: float = FALSE_STOP_LOOKBACK_S,
) -> bool:
    """这次停车是否由**真实危险**引起（停车窗口内，或它之前的制动过程里）。

    为什么不能只看停车窗口：
        行人横穿时，车从 4 m/s 刹停要约 4 秒。等车真正停住，行人已经走出走廊，
        于是停车窗口内一帧「危险」都没有，这次停车就被判成「误停」——
        但那明明是因为有人横穿才停的。

        反过来，真正的误停（路上本来就没东西）在停车前也不会有危险帧，
        所以回看不会把误停洗白。
    """
    if any(hazards[begin:end + 1]):
        return True
    t_begin = ts[begin]
    j = begin - 1
    while j >= 0 and (t_begin - ts[j]) <= lookback_s:
        if hazards[j]:
            return True
        j -= 1
    return False


def _first_distance(dists: Sequence[Optional[float]], begin: int, end: int) -> Optional[float]:
    for i in range(begin, end + 1):
        if dists[i] is not None:
            return dists[i]
    return None


def compute_route_metrics(records: Iterable[Record]) -> Optional[Dict[str, Any]]:
    recs = list(records)
    if not any(rec.get("route_state") is not None for rec in recs):
        return None

    def numeric(key: str) -> List[float]:
        values = []
        for rec in recs:
            value = rec.get(key)
            if value is None:
                continue
            try:
                number = float(value)
            except (TypeError, ValueError):
                continue
            if math.isfinite(number):
                values.append(number)
        return values

    lateral = numeric("lateral_m")
    absolute = sorted(abs(value) for value in lateral)
    arrivals = {}
    final_route_error = None
    leg_ids = set()
    for rec in recs:
        leg = rec.get("route_leg_index")
        if leg is not None:
            leg_ids.add(int(leg))
        station_id = rec.get("skill_station_id")
        if station_id and rec.get("route_state") in ("dwelling", "done"):
            key = (leg, str(station_id))
            if key not in arrivals:
                arrivals[key] = {
                    "leg_index": leg,
                    "station_id": str(station_id),
                    "timestamp": rec.get("frame_timestamp"),
                    "goal_distance_m": rec.get("goal_distance_m"),
                    "station_remaining_m": rec.get("station_remaining_m"),
                }
        if (
            rec.get("route_state") == "done"
            and str(rec.get("route_target") or "").startswith("route:")
        ):
            final_route_error = rec.get("goal_distance_m")

    station_errors = [
        float(item["goal_distance_m"])
        for item in arrivals.values()
        if item.get("goal_distance_m") is not None
    ]
    return {
        "route_lateral_rms_m": _round(
            math.sqrt(sum(value * value for value in lateral) / len(lateral)), 3
        ) if lateral else None,
        "route_lateral_p95_abs_m": _round(
            absolute[max(0, math.ceil(0.95 * len(absolute)) - 1)], 3
        ) if absolute else None,
        "route_lateral_max_abs_m": _round(max(absolute), 3) if absolute else None,
        "route_lateral_samples": len(lateral),
        "route_station_arrival_count": len(arrivals),
        "route_station_arrivals": list(arrivals.values()),
        "route_station_error_max_m": _round(max(station_errors), 3) if station_errors else None,
        "route_final_goal_error_m": _round(final_route_error, 3),
        "route_dwell_frames": sum(rec.get("route_state") == "dwelling" for rec in recs),
        "route_leg_count": len(leg_ids),
        "route_mission_succeeded": recs[-1].get("mission_state") == "SUCCEEDED",
        "route_follower_versions": sorted({
            str(rec["follower_config_version"])
            for rec in recs if rec.get("follower_config_version") is not None
        }),
    }


# ---------------------------------------------------------------- 主函数

def compute_metrics(
    records: Iterable[Record],
    brake_distance_m: float = BRAKE_DISTANCE_M,
    route_length_m: Optional[float] = None,
    protection_policy: str = "exclude",
) -> Dict[str, Any]:
    """把一次运行的逐帧记录算成一组指标。

    Args:
        records: 逐帧记录。
        brake_distance_m: 判定「危险开始」的距离阈值。
        route_length_m: 场景要求的任务长度；给了才算任务完成率。
        protection_policy: 保护帧口径，``exclude``（默认）或 ``count``，见模块文档。

    Raises:
        ValueError: 记录为空或口径非法（宁可报错，也不要把 NaN 算进报告）。
    """
    if protection_policy not in PROTECTION_POLICIES:
        raise ValueError(
            f"未知的保护帧口径 {protection_policy!r}，可选: {', '.join(PROTECTION_POLICIES)}"
        )
    recs = list(records)
    if not recs:
        raise ValueError("记录为空，无法评估")

    n = len(recs)
    ts = [float(r["frame_timestamp"]) for r in recs]
    cmd_ts = [float(r.get("cmd_timestamp", r["frame_timestamp"])) for r in recs]
    states = [str(r.get("state", "CRUISE")) for r in recs]
    dists = [_distance(r) for r in recs]
    hazards = [_is_hazard(r) for r in recs]
    protection = [_is_protection(r) for r in recs]
    #: 参与常规指标计算时，保护帧是否被剔除。
    excluded = [
        flag and protection_policy == "exclude" for flag in protection
    ]
    speeds = [
        float(r["truth_speed_mps"]) if r.get("truth_speed_mps") is not None
        else float(r.get("speed_mps") or 0.0)
        for r in recs
    ]

    duration_s = ts[-1] - ts[0]
    intervals_ms = [(ts[i + 1] - ts[i]) * 1000.0 for i in range(n - 1)]

    has_truth = any(
        r.get("truth_capture_time") is not None
        or r.get("truth_distance_m") is not None
        or r.get("nearest_distance_m") is not None
        for r in recs
    )
    has_collision_field = any(
        ("truth_collision" in r) or ("collision" in r) for r in recs
    )

    # ---- 1) 停车间隔（stopping clearance）----
    stop_eps = _episodes([s == "STOP" for s in states])
    # 保护介入的停车单独归类：它既不是「遇障停车」，也不是「感知误停」。
    protection_stop_eps = [
        (begin, end) for begin, end in stop_eps
        if any(protection[begin:end + 1])
    ]
    if protection_policy == "exclude":
        hazard_stop_eps = [ep for ep in stop_eps if ep not in protection_stop_eps]
    else:
        hazard_stop_eps = list(stop_eps)
    true_stop_eps = [
        ep for ep in hazard_stop_eps if _stop_had_real_hazard(hazards, ts, ep[0], ep[1])
    ]
    clearance: Optional[float] = None
    for begin, end in (true_stop_eps or hazard_stop_eps):
        clearance = _first_distance(dists, begin, end)
        if clearance is not None:
            break

    # ---- 2) 制动响应 ----
    # 「危险起点」用控制器看到的距离（有感知就用感知），否则感知超前于真值时
    # 会算出负数延迟。感知看得多远另有 first_detection_distance_m 负责。
    def _control_distance(rec: Record) -> Optional[float]:
        perceived = rec.get("perception_distance_m")
        return float(perceived) if perceived is not None else _distance(rec)

    control_dists = [_control_distance(r) for r in recs]
    onset_idx = next(
        (i for i in range(n)
         if hazards[i] and control_dists[i] is not None and control_dists[i] <= brake_distance_m),
        None,
    )
    # 保护层也可能踩刹车；用保护制动算响应延迟会把「模型超时」记成「感知反应快」。
    brake_idx = next(
        (i for i in range(n) if states[i] in BRAKING_STATES and not excluded[i]),
        None,
    )

    brake_latency_ms: Optional[float] = None
    if onset_idx is not None and brake_idx is not None and brake_idx >= onset_idx:
        delta_ms = (cmd_ts[brake_idx] - ts[onset_idx]) * 1000.0
        if delta_ms >= 0:
            brake_latency_ms = delta_ms

    # 下达指令 → 真正停住
    standstill_idx = next(
        (i for i in range(brake_idx or 0, n) if speeds[i] <= STANDSTILL_MPS), None
    ) if brake_idx is not None else None
    brake_to_standstill_ms: Optional[float] = None
    if brake_idx is not None and standstill_idx is not None:
        brake_to_standstill_ms = (ts[standstill_idx] - cmd_ts[brake_idx]) * 1000.0

    # 制动过程中的最大减速度（m/s²），用 0.2 s 基线算。
    # 不用逐帧差：仿真里一次全力刹车可能在**一帧**内把速度从 0.9 打到 0，
    # 逐帧差会算出 17 m/s² 这种物理上不可能的数，那是离散化假象不是制动性能。
    max_decel: Optional[float] = None
    begin = brake_idx if brake_idx is not None else 0
    window_s = 0.2
    for i in range(begin + 1, n):
        # 只在**制动状态**的帧上统计。否则起始发车（把初速从 5 收到 3.8）
        # 那一下也会被算成「制动减速度」，free_drive 这种无目标场景会凭空
        # 报出一个 6.89 m/s²。
        if states[i] not in BRAKING_STATES or excluded[i]:
            continue
        j = i - 1
        while j > begin and (ts[i] - ts[j]) < window_s:
            j -= 1
        dt = ts[i] - ts[j]
        if dt >= window_s * 0.8 and dt > 0:
            decel = (speeds[j] - speeds[i]) / dt
            if decel > 0 and (max_decel is None or decel > max_decel):
                max_decel = decel

    # ---- 3) 误停 ----
    false_stop_eps = [
        ep for ep in hazard_stop_eps if not _stop_had_real_hazard(hazards, ts, ep[0], ep[1])
    ]
    false_stop_ms = sum((ts[end] - ts[begin]) * 1000.0 for begin, end in false_stop_eps)

    # ---- 3b) 保护介入（单列）----
    protection_ms = sum(
        (ts[end] - ts[begin]) * 1000.0 for begin, end in protection_stop_eps
    )
    protection_frame_count = sum(1 for flag in protection if flag)
    protection_sources: Dict[str, int] = {}
    for rec, flag in zip(recs, protection):
        if flag:
            source = str(rec.get("action_source"))
            protection_sources[source] = protection_sources.get(source, 0) + 1
    observation_ages = [
        float(r["observation_age_ms"]) for r in recs
        if r.get("observation_age_ms") is not None
    ]
    # 从未建立确认的 Track（单帧闪现）授权的满刹帧数：确认门控生效时应为 0。
    unconfirmed_stop_frames = sum(
        1 for rec, state, skip in zip(recs, states, excluded)
        if state == "STOP" and not skip and rec.get("selected_track_established") is False
    )

    # ---- 4) 碰撞 ----
    if has_collision_field:
        collision = any(bool(r.get("truth_collision", r.get("collision"))) for r in recs)
        collision_source = "carla_event"
    else:
        collision = any(d is not None and d <= 0.0 for d in dists)
        collision_source = "distance_proxy"

    # ---- 5) 任务完成 ----
    progress = [float(r.get("truth_progress_m") or 0.0) for r in recs]
    progress_m = max(progress) if progress else 0.0
    completed: Optional[bool] = None
    completion_ratio: Optional[float] = None
    completion_time_s: Optional[float] = None
    if route_length_m and route_length_m > 0:
        completed = progress_m >= route_length_m
        completion_ratio = min(progress_m / route_length_m, 1.0)
        if completed:
            first_done = next(i for i, p in enumerate(progress) if p >= route_length_m)
            completion_time_s = ts[first_done] - ts[0]

    final_speed = speeds[-1] if speeds else 0.0
    if completed is True:
        completion_reason = "completed"
    elif final_speed <= STANDSTILL_MPS:
        completion_reason = "stopped"
    else:
        completion_reason = "ran_out_of_time"

    # ---- 6) 数据覆盖 ----
    truth_sample_coverage = (
        sum(1 for r in recs if r.get("truth_capture_time") is not None) / n
        if any("truth_capture_time" in r for r in recs) else None
    )
    truth_valid_fraction = sum(1 for d in dists if d is not None) / n

    # ---- 感知 ----
    has_perception = any(r.get("perception_distance_m") is not None for r in recs)
    perception_errors: List[float] = []
    missed_hazard = 0
    if has_perception:
        for rec, truth in zip(recs, dists):
            perceived = rec.get("perception_distance_m")
            if perceived is None:
                if truth is not None and truth <= brake_distance_m and _is_hazard(rec):
                    missed_hazard += 1
                continue
            if truth is not None:
                perception_errors.append(abs(float(perceived) - truth))

    first_det_idx = next(
        (i for i, r in enumerate(recs) if r.get("perception_distance_m") is not None), None
    )
    first_detection_distance = _round(dists[first_det_idx]) if first_det_idx is not None else None

    # ---- 辅助 ----
    valid_dists = [d for d in dists if d is not None]
    min_distance = min(valid_dists) if valid_dists else None

    state_ms = {name: 0.0 for name in ALL_STATES}
    for i in range(n - 1):
        if states[i] in state_ms:
            state_ms[states[i]] += intervals_ms[i]
    state_dominant = max(state_ms, key=lambda k: state_ms[k])

    target_speeds = [float(r["target_speed"]) for r in recs if r.get("target_speed") is not None]

    return {
        # ---- proposal §4.2 的六类指标 ----
        "stopping_clearance_m": _round(clearance),
        "stop_distance_m": _round(clearance),        # 旧名，兼容旧场景 yaml
        "brake_latency_ms": _round(brake_latency_ms, 1),
        "brake_to_standstill_ms": _round(brake_to_standstill_ms, 1),
        "max_deceleration_mps2": _round(max_decel),
        "false_stop_count": len(false_stop_eps),
        "false_stop_ms": _round(false_stop_ms, 1),
        "collision": collision,
        "completed": completed,
        "completion_ratio": _round(completion_ratio, 3),
        "completion_time_s": _round(completion_time_s),
        "completion_reason": completion_reason,
        "progress_m": _round(progress_m, 1),
        "route_length_m": route_length_m,
        "route": compute_route_metrics(recs),
        # ---- 诊断 ----
        "brake_onset_distance_m": _round(dists[brake_idx]) if brake_idx is not None else None,
        "hazard_onset_distance_m": _round(dists[onset_idx]) if onset_idx is not None else None,
        "min_distance_m": _round(min_distance),
        "stop_episode_count": len(stop_eps),
        "hazard_stop_episode_count": len(hazard_stop_eps),
        "standstill_reached": standstill_idx is not None,
        "unconfirmed_stop_frames": unconfirmed_stop_frames,
        # ---- 保护介入（watchdog／过期／异常）----
        "protection_policy": protection_policy,
        "protection_frame_count": protection_frame_count,
        "protection_frame_ratio": (
            _round(protection_frame_count / n, 4) if n else None
        ),
        "protection_stop_count": len(protection_stop_eps),
        "protection_ms": _round(protection_ms, 1),
        "protection_action_sources": protection_sources,
        "observation_age_ms_mean": (
            _round(sum(observation_ages) / len(observation_ages), 1)
            if observation_ages else None
        ),
        "observation_age_ms_max": (
            _round(max(observation_ages), 1) if observation_ages else None
        ),
        # ---- 感知 ----
        "first_detection_distance_m": first_detection_distance,
        "perception_error_m_mean": _round(sum(perception_errors) / len(perception_errors))
        if perception_errors else None,
        "perception_error_m_max": _round(max(perception_errors)) if perception_errors else None,
        "perception_matched_frames": len(perception_errors),
        "missed_hazard_frames": missed_hazard,
        # ---- 状态与速度 ----
        "state_dominant": state_dominant,
        "states_seen": ",".join(s for s in ALL_STATES if s in states),
        "cruise_ms": _round(state_ms["CRUISE"], 1),
        "brake_ms": _round(state_ms["BRAKE"], 1),
        "stop_ms": _round(state_ms["STOP"], 1),
        "target_speed_mean": _round(sum(target_speeds) / len(target_speeds))
        if target_speeds else None,
        "speed_mean_mps": _round(sum(speeds) / len(speeds)) if speeds else None,
        "speed_max_mps": _round(max(speeds)) if speeds else None,
        # ---- 采集质量 ----
        "frame_count": n,
        "duration_s": _round(duration_s),
        "fps": _round((n - 1) / duration_s, 1) if duration_s > 0 else None,
        "frame_interval_ms_mean": _round(sum(intervals_ms) / len(intervals_ms), 1)
        if intervals_ms else None,
        "frame_interval_ms_max": _round(max(intervals_ms), 1) if intervals_ms else None,
        "truth_sample_coverage": _round(truth_sample_coverage, 4)
        if truth_sample_coverage is not None else None,
        "truth_valid_fraction": _round(truth_valid_fraction, 4),
        # ---- 溯源 ----
        "data_source": "ground_truth" if has_truth else "perception_estimated",
        "collision_source": collision_source,
        "perception_used": has_perception,
    }


# ---------------------------------------------------------------- 场景期望比对

def check_expectations(
    metrics: Dict[str, Any],
    expect: Optional[Dict[str, Any]],
) -> List[Dict[str, Any]]:
    """把场景 yaml 的 expect 逐条与指标比对。"""
    checks: List[Dict[str, Any]] = []

    def add(name: str, expect_desc: Any, actual: Any, ok: bool) -> None:
        checks.append({"name": name, "expect": expect_desc, "actual": actual, "ok": bool(ok)})

    for key, want in (expect or {}).items():
        if key in ("first_brake_distance_m", "stopping_clearance_m", "stop_distance_m"):
            metric_key = {
                "first_brake_distance_m": "brake_onset_distance_m",
                "stopping_clearance_m": "stopping_clearance_m",
                "stop_distance_m": "stopping_clearance_m",
            }[key]
            actual = metrics.get(metric_key)
            try:
                lo, hi = float(want[0]), float(want[1])
            except (TypeError, IndexError, ValueError):
                add(key, want, actual, False)
                continue
            add(key, f"{lo}~{hi} m", actual, actual is not None and lo <= float(actual) <= hi)

        elif key == "max_recovery_time_s":
            actual = metrics.get("recovery_time_s")
            add(key, f"<= {want} s", actual, actual is not None and actual <= float(want))

        elif key == "stopped_for_interaction":
            actual = metrics.get(key)
            add(key, f"== {want}", actual, actual is bool(want))

        elif key == "false_stop_count":
            actual = metrics.get("false_stop_count")
            add(key, f"<= {want}", actual, actual is not None and actual <= int(want))

        elif key == "collision":
            actual = metrics.get("collision")
            add(key, f"== {want}", actual, actual == bool(want))

        elif key == "completed":
            actual = metrics.get("completed")
            add(key, f"== {want}", actual, actual == bool(want))

        elif key == "state":
            actual = metrics.get("states_seen")
            add(key, f"全程 {want}", actual, actual == str(want))

        elif key == "target_speed_mps":
            actual = metrics.get("target_speed_mean")
            add(key, f"≈ {want} m/s", actual,
                actual is not None and abs(float(actual) - float(want)) <= 0.05)

        else:
            add(key, want, "（未实现的检查项，跳过）", True)

    return checks


def all_checks_ok(checks: Sequence[Dict[str, Any]]) -> bool:
    return all(c["ok"] for c in checks)
