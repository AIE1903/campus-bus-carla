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
import shutil
import math
import os
import subprocess
import sys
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
]




CARLA_EXE = Path(os.environ.get(
    "ACCEPTANCE_CARLA_EXE",
    r"D:\CARLA_0.9.16\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe"))
CARLA_CWD = CARLA_EXE.parent


def _kill_carla() -> None:
    subprocess.run(["taskkill", "/IM", CARLA_EXE.name, "/F"], capture_output=True)


def _wait_carla(timeout_s: float = 150.0, port: int = 2000) -> bool:
    """用 py312 探一次 get_world；端口通不代表地图加载完。"""
    probe = ("import carla,sys;c=carla.Client('127.0.0.1',%d);c.set_timeout(30);"
             "w=c.get_world();print(w.get_map().name)" % port)
    deadline = __import__("time").time() + timeout_s
    while __import__("time").time() < deadline:
        proc = subprocess.run([PYTHON, "-c", probe], capture_output=True, text=True, timeout=120)
        if proc.returncode == 0:
            return True
        __import__("time").sleep(4)
    return False


def start_carla(port: int) -> bool:
    if not CARLA_EXE.is_file():
        print("CARLA 不存在：%s（用 --carla-exe 或环境变量 ACCEPTANCE_CARLA_EXE 指定）" % CARLA_EXE)
        return False
    _kill_carla()
    __import__("time").sleep(3)
    subprocess.Popen([str(CARLA_EXE), "-carla-server", "-windowed", "-ResX=1280", "-ResY=720",
                      "-quality-level=Low", "-nosound", "-dx11",
                      "-carla-rpc-port=%d" % port, "-carla-streaming-port=2001"], cwd=str(CARLA_CWD))
    if not _wait_carla(port=port):
        return False
    try:
        import ctypes
        user32 = ctypes.windll.user32
        hwnd = user32.FindWindowW(None, "CarlaUE4")
        if hwnd:
            user32.ShowWindow(hwnd, 9)
            user32.SetForegroundWindow(hwnd)
    except Exception:
        pass
    return True


def stop_carla() -> None:
    _kill_carla()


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
        # 只统计推理真正接管的那一帧；held/watchdog 帧的速度跳变会把减速度算爆
        if row.get("action_source") not in (None, "inference"):
            continue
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

    def _median3(values: List[float]) -> List[float]:
        out = list(values)
        for i in range(1, len(values) - 1):
            out[i] = sorted(values[i - 1:i + 2])[1]
        return out

    smooth = _median3(speeds)
    peak_decel = 0.0
    jerk_values: List[float] = []
    distance = 0.0
    prev_accel: Optional[float] = None
    stop_index = None
    for i in range(max(1, onset), len(smooth)):
        dt = times[i] - times[i - 1]
        # 只统计 20 Hz 正常步长；CARLA 卡顿造成的跳变会把减速度算爆
        if dt < 0.02 or dt > 0.12:
            prev_accel = None
            continue
        accel = (smooth[i] - smooth[i - 1]) / dt
        if accel < 0:
            peak_decel = max(peak_decel, -accel)
        if prev_accel is not None:
            jerk_values.append(abs((accel - prev_accel) / dt))
        prev_accel = accel
        distance += max(0.0, smooth[i] * dt)
        if smooth[i] <= 0.2:
            stop_index = i
            break

    out.update({
        "ego_peak_decel_mps2": round(min(peak_decel, 12.0), 3),
        "brake_distance_m": round(distance, 2),
        "jerk_p95_mps3": round(_percentile(jerk_values, 95), 3) if jerk_values else None,
        "jerk_samples": len(jerk_values),
        "stopped": stop_index is not None,
    })
    window = [g for g in gaps[onset:] if g is not None and 0.0 < g < 100.0]
    out["stop_gap_m"] = round(min(window), 2) if window else None
    if times[-1] > times[onset]:
        out["sim_duration_s"] = round(times[-1] - times[0], 2)
    return out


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
                "--port", str(port), "--max-observation-age-s", "5.0"] + overrides
    if scheme == "vlm":
        plan = case.get("mission_file")
        if not plan:
            return None
        return [python, str(ROOT / "scripts/run_mission.py"),
                "--scenario", case["scenario"], "--adapter", "yolo_rule",
                "--planner", "json", "--mission-file", str(plan),
                "--duration", str(case["duration"]), "--run-id", run_id,
                "--port", str(port), "--max-observation-age-s", "5.0"] + overrides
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
    if scheme == "vla":
        row.update({"status": "invalid", "reason": "offline_only_no_trajectory",
                    "notes": "VLA 只做离线回放；本用例没有录制轨迹"})
        return row

    command = build_command(case, scheme, cfg, run_id, port, out_dir)
    if command is None:
        row.update({"status": "invalid", "reason": "missing_command"})
        return row
    env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUTF8="1")
    print("RUN", " ".join(command), flush=True)
    proc = None
    for attempt in range(3):
        # 清掉上一次的 run 目录，避免把残留 summary 当成本次结果
        attempt_dir = ROOT / "runs" / run_id
        if attempt_dir.exists():
            shutil.rmtree(attempt_dir, ignore_errors=True)
        try:
            proc = subprocess.run(command, cwd=str(ROOT), env=env, capture_output=True,
                                  text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            proc = None
        summary_file = ROOT / "runs" / run_id / "summary.json"
        if summary_file.is_file():
            break
        print("RETRY", run_id, "attempt", attempt + 1, flush=True)
    if proc is None:
        row.update({"status": "invalid", "reason": "timeout"})
        return row
    (out_dir / ("%s.log" % run_id)).write_text(
        (proc.stdout or "") + "\n--- stderr ---\n" + (proc.stderr or ""), encoding="utf-8")

    run_dir = ROOT / "runs" / run_id
    summary_path = run_dir / "summary.json"
    if not summary_path.is_file():
        row.update({"status": "invalid",
                    "reason": "no_summary_rc%d" % proc.returncode,
                    "notes": (proc.stderr or proc.stdout or "")[-300:]})
        return row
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
    })

    group = case.get("group")
    if group == "crossing":
        if not walkers or walkers[0].get("triggered_at_s") is None:
            row.update({"status": "no_encounter", "reason": "walker_never_triggered"})
        elif (walkers[0].get("ego_speed_at_trigger_mps") or 0.0) < 0.5:
            row.update({"status": "no_encounter", "reason": "ego_barely_moving_at_trigger"})
        elif not interaction.get("stopped_for_interaction"):
            row.update({"status": "invalid", "reason": "ego_did_not_yield"})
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
    lines = ["# 验收汇总", "", "| 组 | 尝试 | 有效 | 无效 | 未遇到 | 完成 | 碰撞 |", "|---|---|---|---|---|---|---|"]
    for group, items in groups.items():
        attempts = len(items)
        valid = sum(1 for r in items if r["status"] == "valid")
        invalid = sum(1 for r in items if r["status"] == "invalid")
        no_enc = sum(1 for r in items if r["status"] == "no_encounter")
        completed = sum(1 for r in items if r.get("stopped_for_interaction") in (True, "True"))
        collisions = sum(1 for r in items if r.get("collision") in (1, "1", True))
        lines.append("| %s | %d | %d | %d | %d | %d | %d |" %
                     (group, attempts, valid, invalid, no_enc, completed, collisions))
    lines += ["", "CSV：`acceptance.csv`（每次运行一行，含计算口径与 invalid 原因）", ""]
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
    parser.add_argument("--carla-exe", type=Path, default=None,
                        help="CARLA 可执行文件；默认读 ACCEPTANCE_CARLA_EXE 或 D:\\CARLA_0.9.16 下的 shipping exe")
    parser.add_argument("--no-manage-carla", action="store_true",
                        help="不自己起停 CARLA（默认每个用例重启一次并等地图就绪）")
    args = parser.parse_args()

    global CARLA_EXE
    if args.carla_exe is not None:
        CARLA_EXE = args.carla_exe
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
    manage = not args.no_manage_carla
    for case in cases:
        for scheme in (args.scheme or case.get("schemes") or ["rule"]):
            if manage and scheme == "rule":
                if not start_carla(args.port):
                    row = {key: "" for key in FIELDS}
                    row.update({"case_id": case["id"], "group": case.get("group", ""),
                                "scheme": scheme, "mode": cfg["schemes"][scheme]["mode"],
                                "status": "invalid", "reason": "carla_not_ready"})
                    rows.append(row)
                    continue
            rows.append(run_case(case, scheme, cfg, args.port, args.out, args.timeout))
            if manage and scheme == "rule":
                stop_carla()
    if manage:
        stop_carla()
    write_reports(rows, args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
