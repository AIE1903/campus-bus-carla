"""三组验收用例的统一跑批器（横穿 / 前车制动 / 下园全线）。

同一份 ``configs/acceptance.yaml`` 定义场景与参数；三种决策入口只换命令：

* ``rule``  —— ``run_demo.py --adapter yolo_rule``（CARLA 闭环）
* ``vlm``   —— ``run_mission.py --planner json``（固定 JSON 计划，CARLA 闭环；不依赖 Qwen）
* ``vla``   —— 离线回放（``replay_vla_trajectory.py``），没有录制轨迹时记 invalid

输出 ``acceptance.csv``（一行一次运行）+ ``acceptance.md``（按组汇总）到 ``--out``。

用法：
    python scripts/run_acceptance.py --list
    python scripts/run_acceptance.py --only cross_v3_d20,lead_medium
    python scripts/run_acceptance.py --group crossing
    python scripts/run_acceptance.py --group lead --out runs/acceptance/lead
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

# 子进程必须用装了 carla 的解释器；本机是 py312 环境，可用 ACCEPTANCE_PYTHON 覆盖。
_DEFAULT_PY312 = Path(r"D:\carla\_py312env\Scripts\python.exe")
PYTHON = os.environ.get("ACCEPTANCE_PYTHON") or (
    str(_DEFAULT_PY312) if _DEFAULT_PY312.is_file() else sys.executable)

import yaml  # noqa: E402

FIELDS = [
    "case_id", "group", "scheme", "mode", "status", "reason",
    "collision", "stopped_for_interaction", "recovery_s",
    "trigger_speed_mps", "lead_peak_decel_mps2", "ego_peak_decel_mps2",
    "brake_distance_m", "stop_gap_m", "jerk_p95_mps3",
    "frames", "sim_duration_s", "run_id", "notes",
    # blocking + 大模型专用：没有这两列时，「模型一次没跑」会被误读成
    # 「车停着没遇到」（no_encounter）。vla_calls == 0 必须判 invalid。
    "vla_calls", "adapter_errors",
]


def load_config(path: Path) -> Dict[str, Any]:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _percentile(values: List[float], p: float) -> Optional[float]:
    if not values:
        return None
    ordered = sorted(values)
    k = max(0, min(len(ordered) - 1, int(round((p / 100.0) * (len(ordered) - 1)))))
    return ordered[k]


def metrics_from_run(run_dir: Path) -> Dict[str, Any]:
    """从 frames.jsonl 里算自车制动指标；日志不足时返回 None 而不是猜。"""
    path = run_dir / "frames.jsonl"
    if not path.is_file():
        return {}
    rows = []
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    if len(rows) < 3:
        return {"frames": len(rows)}

    speeds, times, brakes, gaps = [], [], [], []
    for row in rows:
        ego = row.get("ego_state") or {}
        speed = ego.get("speed_mps", row.get("truth_speed_mps"))
        stamp = row.get("frame_timestamp") or ego.get("timestamp")
        if speed is None or stamp is None:
            continue
        speeds.append(float(speed))
        times.append(float(stamp))
        brakes.append(float(row.get("brake") or 0.0))
        gap = row.get("truth_distance_m")
        gaps.append(float(gap) if gap is not None else None)
    if len(speeds) < 3:
        return {"frames": len(rows)}

    onset = next((i for i, b in enumerate(brakes) if b >= 0.2), None)
    out: Dict[str, Any] = {"frames": len(rows), "brake_onset_index": onset}
    if onset is None:
        return out

    peak_decel = 0.0
    jerk_values: List[float] = []
    distance = 0.0
    prev_speed = speeds[onset]
    prev_accel: Optional[float] = None
    stop_index = None
    for i in range(onset + 1, len(speeds)):
        dt = times[i] - times[i - 1]
        if dt <= 0.005 or dt > 0.5:
            prev_speed = speeds[i]
            continue
        accel = (speeds[i] - prev_speed) / dt
        peak_decel = max(peak_decel, -accel)
        if prev_accel is not None:
            jerk_values.append(abs((accel - prev_accel) / dt))
        prev_accel = accel
        distance += max(0.0, (prev_speed + speeds[i]) * 0.5 * dt)
        prev_speed = speeds[i]
        if speeds[i] <= 0.2:
            stop_index = i
            break

    out.update({
        "ego_peak_decel_mps2": round(peak_decel, 3),
        "brake_distance_m": round(distance, 2),
        "jerk_p95_mps3": round(_percentile(jerk_values, 95), 3) if jerk_values else None,
        "jerk_samples": len(jerk_values),
        "stopped": stop_index is not None,
    })
    window = [g for g in gaps[onset:] if g is not None]
    out["stop_gap_m"] = round(min(window), 2) if window else None
    if times[-1] > times[onset]:
        out["sim_duration_s"] = round(times[-1] - times[0], 2)
    return out


def resolve_run_dir(runs_root: Path, run_id: str,
                    since: Optional[float] = None) -> Optional[Path]:
    """定位一次运行的真实产物目录（``runs/<run_id>`` 可能已被改名成 ``<run_id>_N``）。

    ``Recorder.unique_run_dir()`` 在 ``runs/<run_id>`` 已存在时改用 ``<run_id>_2``、
    ``_3`` …，真实 run_id 只写在那个目录的 ``meta.json`` 里。这里必须按同一规则
    找回来，否则撞名后 summary 明明在 ``<run_id>_7``，验收却只会看原名目录、判
    ``no_summary_rc0`` —— 一次完全成功的运行被静默记成 invalid。

    只认「含 summary.json」的目录：有目录没 summary 说明它正在写或上次崩了，
    不能当作本次结果。后缀目录取冲突序号 N 最大的那个（同 N 再比 mtime），
    因为那才是最新一次改名。``since``（墙钟秒）给定时还要求 summary 是本次
    跑批之后写的：否则会把上一轮同名残留的 summary 认成本次成功，那是反方向
    的静默造假。都没有则返回 None，让调用方老实报 invalid。
    """
    runs_root = Path(runs_root)
    pattern = re.compile(r"^%s_(\d+)$" % re.escape(run_id))

    def _usable(path: Path) -> bool:
        summary = path / "summary.json"
        if not summary.is_file():
            return False
        if since is None:
            return True
        try:
            return summary.stat().st_mtime >= since
        except OSError:
            return False

    base = runs_root / run_id
    if _usable(base):
        return base
    if not runs_root.is_dir():
        return None
    best: Optional[tuple] = None
    for child in runs_root.iterdir():
        if not child.is_dir():
            continue
        match = pattern.match(child.name)
        if not match or not _usable(child):
            continue
        try:
            mtime = child.stat().st_mtime
        except OSError:
            mtime = 0.0
        key = (int(match.group(1)), mtime)
        if best is None or key > best[0]:
            best = (key, child)
    return best[1] if best else None


def build_command(case: Dict[str, Any], scheme: str, cfg: Dict[str, Any],
                  run_id: str, port: int, out_dir: Path) -> Optional[List[str]]:
    python = PYTHON
    overrides: List[str] = []
    for item in case.get("overrides") or []:
        overrides += ["--set", item]
    spec = cfg["schemes"][scheme]
    if scheme == "rule":
        return [python, str(ROOT / "scripts/run_demo.py"),
                "--scenario", case["scenario"], "--adapter", spec["adapter"],
                "--duration", str(case["duration"]), "--run-id", run_id,
                "--port", str(port)] + overrides
    if scheme == "vlm":
        plan = case.get("mission_file")
        if not plan:
            return None
        return [python, str(ROOT / "scripts/run_mission.py"),
                "--scenario", case["scenario"], "--adapter", "yolo_rule",
                "--planner", "json", "--mission-file", str(plan),
                "--duration", str(case["duration"]), "--run-id", run_id,
                "--port", str(port)] + overrides
    if scheme == "vla":
        # 与 rule 唯一的结构差别：adapter 换成真模型，且 tick 前阻塞等推理
        # （--blocking）。世界在推理期间不推进，所以开销是真实时间不是仿真时间。
        # --vla-latency-s 0 让调度退化成同步；--max-inference-s 默认放大，
        # 否则首次加载（历史冷启动 52 s）会被立刻判超时。
        repo = os.environ.get("ACCEPTANCE_VLA_REPO", "")
        ckpt = os.environ.get("ACCEPTANCE_VLA_CKPT", "")
        vlm = os.environ.get("ACCEPTANCE_VLA_VLM", "")
        if not repo or not ckpt:
            return None
        extra = ["--vla-repo", repo, "--vla-ckpt", ckpt,
                 "--vla-plan-every-n",
                 os.environ.get("ACCEPTANCE_VLA_PLAN_EVERY_N", "20"),
                 # 下园地图首次 get_world() 超过默认 20 s，不放大会直接
                 # 报 time-out of 20000ms 而整个用例作废。
                 "--carla-timeout",
                 os.environ.get("ACCEPTANCE_VLA_CARLA_TIMEOUT", "180"),
                 # 相机 5 Hz，控制跑 20 Hz 只是同一张图重复四次。
                 "--fps", os.environ.get("ACCEPTANCE_VLA_FPS", "5"),
                 # 这个 checkpoint 在 eval 模式下前向仍消费 RNG：不固定种子时
                 # 同一输入连跑 4 次末点纵向坐标极差 3 m 量级，任何改动都会被
                 # 噪声淹没。默认固定成 0；设成 -1 可以复现"不干预"的旧行为。
                 "--vla-seed", os.environ.get("ACCEPTANCE_VLA_SEED", "0")]
        if vlm:
            extra += ["--vla-vlm", vlm]
        return [python, str(ROOT / "scripts/run_demo.py"),
                "--scenario", case["scenario"], "--adapter", "unidrivevla",
                "--blocking", "--vla-latency-s", "0",
                "--max-inference-s",
                os.environ.get("ACCEPTANCE_VLA_MAX_INFERENCE_S", "600"),
                ] + extra + [
                "--duration", str(case["duration"]), "--run-id", run_id,
                "--port", str(port)] + overrides
    return None


def run_case(case: Dict[str, Any], scheme: str, cfg: Dict[str, Any],
             port: int, out_dir: Path, timeout: float) -> Dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    run_id = "acc_%s_%s" % (case["id"], scheme)
    row = {key: "" for key in FIELDS}
    row.update({"case_id": case["id"], "group": case.get("group", ""),
                "scheme": scheme, "mode": cfg["schemes"][scheme]["mode"], "run_id": run_id})
    if case.get("status") == "pending_runner":
        row.update({"status": "invalid", "reason": "pending_runner", "notes": case.get("note", "")})
        return row
    if scheme not in (case.get("schemes") or ["rule"]):
        row.update({"status": "skipped", "reason": "scheme_not_applicable"})
        return row

    command = build_command(case, scheme, cfg, run_id, port, out_dir)
    if command is None:
        row.update({"status": "invalid", "reason": "missing_command"})
        return row
    env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUTF8="1")
    print("RUN", " ".join(command), flush=True)
    started_at = time.time()
    try:
        # 显式 utf-8：子进程被注入 PYTHONIOENCODING=utf-8，父进程若按系统默认编码
        # （中文 Windows 是 GBK）解码就会在 _readerthread 里抛 UnicodeDecodeError，
        # 结果是子进程输出被整段丢弃、只剩下 csv 里 300 字的尾巴，排查时会误判。
        proc = subprocess.run(command, cwd=str(ROOT), env=env, capture_output=True,
                              text=True, encoding="utf-8", errors="replace",
                              timeout=timeout)
    except subprocess.TimeoutExpired:
        row.update({"status": "invalid", "reason": "timeout"})
        return row
    (out_dir / ("%s.log" % run_id)).write_text(
        (proc.stdout or "") + "\n--- stderr ---\n" + (proc.stderr or ""), encoding="utf-8")

    # 撞名时 Recorder 会把新目录改名成 <run_id>_N，原名目录里没有 summary；
    # 只按原名找会把「跑成功」判成 invalid，所以按改名规则解析出真实目录。
    # started_at 之前的 summary 属于上一轮残留，不能算这次的结果（留 1 s 余量
    # 给文件系统时间戳粒度）。
    run_dir = resolve_run_dir(ROOT / "runs", run_id, since=started_at - 1.0)
    if run_dir is None:
        row.update({"status": "invalid",
                    "reason": "no_summary_rc%d" % proc.returncode,
                    "notes": (proc.stderr or proc.stdout or "")[-300:]})
        return row
    if run_dir.name != run_id:
        # 真实目录记进 notes：CSV 的 run_id 是请求名，磁盘上是改名后的目录，
        # 不写下来的话事后无法追溯这份 summary 到底来自哪个目录。
        row["notes"] = "run_dir=%s（原名 %s 撞名，Recorder 已改名）" % (run_dir.name, run_id)
    summary_path = run_dir / "summary.json"
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    metrics = metrics_from_run(run_dir)
    scenario = summary.get("scenario_metrics") or {}
    walkers = scenario.get("walkers") or []
    lead = scenario.get("lead") or {}
    interaction = summary.get("interaction") or {}

    row.update({
        "collision": summary.get("collisions", ""),
        "stopped_for_interaction": interaction.get("stopped_for_interaction", ""),
        "recovery_s": interaction.get("recovery_time_s", ""),
        "trigger_speed_mps": walkers[0].get("ego_speed_at_trigger_mps") if walkers else "",
        "lead_peak_decel_mps2": lead.get("lead_peak_decel_mps2", ""),
        "ego_peak_decel_mps2": metrics.get("ego_peak_decel_mps2", ""),
        "brake_distance_m": metrics.get("brake_distance_m", ""),
        "stop_gap_m": metrics.get("stop_gap_m", ""),
        "jerk_p95_mps3": metrics.get("jerk_p95_mps3", ""),
        "frames": summary.get("frames", metrics.get("frames", "")),
        "sim_duration_s": metrics.get("sim_duration_s", summary.get("duration_s", "")),
        "vla_calls": summary.get("vla_calls", ""),
        "adapter_errors": summary.get("adapter_errors", ""),
    })

    # blocking 模式下的硬门槛：一次推理都没成功，这趟不能算有效实验。
    if summary.get("vla_calls") is not None and int(summary.get("vla_calls") or 0) == 0:
        row.update({"status": "invalid", "reason": "vla_never_ran",
                    "notes": "summary.vla_calls == 0：适配器一次都没产出动作"})
        return row

    group = case.get("group")
    if group == "crossing":
        if not walkers or walkers[0].get("triggered_at_s") is None:
            row.update({"status": "no_encounter", "reason": "walker_never_triggered"})
        elif (walkers[0].get("ego_speed_at_trigger_mps") or 0.0) < 0.5:
            row.update({"status": "no_encounter", "reason": "ego_barely_moving_at_trigger"})
        else:
            row.update({"status": "valid"})
    elif group == "lead":
        if (lead.get("lead_peak_decel_mps2") or 0.0) < 0.5:
            row.update({"status": "no_encounter", "reason": "lead_never_braked"})
        elif metrics.get("brake_onset_index") is None:
            row.update({"status": "no_encounter", "reason": "ego_never_braked"})
        else:
            row.update({"status": "valid"})
    else:
        row.update({"status": "valid"})
    return row


def collision_frames(row: Dict[str, Any]) -> int:
    """把一行里的 ``collision`` 还原成碰撞帧数。

    CSV 里这一列是 ``AgentLoop`` 逐帧累加的 ``int(result.collision)``，含义是
    「碰撞传感器连续为真的帧数」（实测 83 / 81 / 95 / 45 …），既不是独立撞击
    次数，也不是布尔量。汇总曾经用 ``in (1, "1", True)`` 过滤，真实值一个都
    匹配不上，于是 md 的「碰撞」列恒为 0、和同一份 CSV 自相矛盾。这里按原值
    求和，缺值/空串按 0 计，绝不把「有碰撞」静默折成 0。
    """
    value = row.get("collision")
    if value is None or value == "":
        return 0
    try:
        return int(float(value))
    except (TypeError, ValueError):
        return 0


def write_reports(rows: List[Dict[str, Any]], out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / "acceptance.csv"
    merged: Dict[tuple, Dict[str, Any]] = {}
    if csv_path.is_file():
        with csv_path.open(encoding="utf-8-sig", newline="") as old:
            for item in csv.DictReader(old):
                merged[(item.get("case_id"), item.get("scheme"))] = item
    for row in rows:
        merged[(row["case_id"], row["scheme"])] = {k: row.get(k, "") for k in FIELDS}
    rows = list(merged.values())
    with csv_path.open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)

    groups: Dict[str, List[Dict[str, Any]]] = {}
    for row in rows:
        groups.setdefault(row["group"], []).append(row)
    lines = ["# 验收汇总", "",
             "| 组 | 尝试 | 有效 | 无效 | 未遇到 | 完成 | 碰撞帧数 |",
             "|---|---|---|---|---|---|---|"]
    for group, items in groups.items():
        attempts = len(items)
        valid = sum(1 for r in items if r["status"] == "valid")
        invalid = sum(1 for r in items if r["status"] == "invalid")
        no_enc = sum(1 for r in items if r["status"] == "no_encounter")
        completed = sum(1 for r in items if r.get("stopped_for_interaction") in (True, "True"))
        collisions = sum(collision_frames(r) for r in items)
        lines.append("| %s | %d | %d | %d | %d | %d | %d |" %
                     (group, attempts, valid, invalid, no_enc, completed, collisions))
    lines += ["",
              "碰撞帧数 = 该组各 run 的 `collision` 列原值之和，"
              "即「碰撞传感器为真的帧数」，不是独立撞击次数；与 `acceptance.csv` 同口径。",
              "CSV：`acceptance.csv`（每次运行一行，含计算口径与 invalid 原因）", ""]
    (out_dir / "acceptance.md").write_text("\n".join(lines), encoding="utf-8")
    print(csv_path)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "configs/acceptance.yaml")
    parser.add_argument("--group", default=None, choices=["crossing", "lead", "full_line"])
    parser.add_argument("--only", default=None, help="逗号分隔的 case_id")
    parser.add_argument("--scheme", action="append", default=None)
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=240.0)
    parser.add_argument("--out", type=Path, default=ROOT / "runs/acceptance")
    parser.add_argument("--list", action="store_true")
    args = parser.parse_args()

    cfg = load_config(args.config)
    cases = cfg["cases"]
    if args.group:
        cases = [c for c in cases if c.get("group") == args.group]
    if args.only:
        wanted = {x.strip() for x in args.only.split(",")}
        cases = [c for c in cases if c["id"] in wanted]
    if args.list:
        for case in cases:
            print(case["id"], case.get("group"), case.get("schemes", ["rule"]))
        return 0

    rows = []
    for case in cases:
        for scheme in (args.scheme or case.get("schemes") or ["rule"]):
            timeout = args.timeout
            if scheme == "vla":
                # blocking 模式下每 tick 都要等一次推理。35 s 场景 = 700 帧，
                # 按 0.9 s/次就是 630 s，默认 240 s 会把子进程直接杀掉、
                # 连 log 都不留（invalid(timeout)）。给个能覆盖全线的大预算。
                timeout = float(os.environ.get("ACCEPTANCE_VLA_TIMEOUT", "7200"))
            rows.append(run_case(case, scheme, cfg, args.port, args.out, timeout))
    write_reports(rows, args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
