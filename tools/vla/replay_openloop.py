#!/usr/bin/env python3
"""离线回放的指标计算：读一包录制数据，算 ADE/FDE，并跑三个基线做对照。

设计约束（照 `docs/vla-replay.md`）：
  * 只读 `manifest.json` + `frames.jsonl`，**不需要 CARLA**；
  * 只用 `complete` 的 tick（六路同帧），不完整的 tick 只统计原因；
  * 采样按 `interval_s` 取最近帧，容差之外就丢弃并计数，**不外推、不补齐**；
  * 模型预测从 `predictions.jsonl` 读（自车系累计点，y 前向 / x 侧向），
    因此本脚本可以直接对着"还没录数据"的合成 fixture 做自测。

三个基线（缺一不可，`docs/vla-replay.md` §6）：
  B0 静止      —— p_i = 自车位置
  B1 匀速直行   —— p_i = 自车 + v·t_i·(cos yaw, sin yaw)      ← **口径探针**
  B2 规则轨迹   —— 需要 campus_vla.traj 的 RouteTrajectoryGenerator + 路线库，可选

用法：
    # 只跑基线
    python3 replay_openloop.py --run runs/xxx --out metrics.json
    # 加上模型
    python3 replay_openloop.py --run runs/xxx --predictions preds.jsonl --out metrics.json

    # 合成数据自测
    python3 replay_openloop.py --selftest
"""
import argparse
import json
import math
import os
import sys


# ---------------------------------------------------------------- 录制数据

def load_run(run_dir):
    """读 manifest.json + frames.jsonl；frames 按 sim_ts 排序。"""
    mpath = os.path.join(run_dir, "manifest.json")
    fpath = os.path.join(run_dir, "frames.jsonl")
    if not os.path.exists(mpath):
        raise SystemExit("缺 manifest.json：%s" % mpath)
    if not os.path.exists(fpath):
        raise SystemExit("缺 frames.jsonl：%s" % fpath)
    with open(mpath, encoding="utf-8") as f:
        manifest = json.load(f)
    frames = []
    with open(fpath, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                frames.append(json.loads(line))
    frames.sort(key=lambda r: float(r["sim_ts"]))
    return manifest, frames


def complete_frames(frames):
    out = []
    for r in frames:
        if (r.get("sync") or {}).get("status") == "complete" and r.get("images"):
            out.append(r)
    return out


def drop_stats(frames):
    """丢帧统计：按 excluded 的原因归类。"""
    stats = {"total": len(frames), "complete": 0, "reasons": {}}
    for r in frames:
        sync = r.get("sync") or {}
        if sync.get("status") == "complete":
            stats["complete"] += 1
            continue
        for cam, reason in (sync.get("excluded") or {}).items():
            key = str(reason).split(":")[0]
            stats["reasons"][key] = stats["reasons"].get(key, 0) + 1
    return stats


def nearest(frames, t, tol):
    """在 frames 里找时间最接近 t 的一帧；超出容差返回 None。"""
    best, best_d = None, None
    for r in frames:
        d = abs(float(r["sim_ts"]) - t)
        if best_d is None or d < best_d:
            best, best_d = r, d
    if best is None or best_d > tol:
        return None
    return best


def sample_times(t0, t1, interval_s):
    t = t0
    while t <= t1 + 1e-9:
        yield t
        t += interval_s


# ---------------------------------------------------------------- 几何

def ego_to_world(points, x0, y0, yaw_deg):
    """自车系 (x 侧向, y 前向) → carla_world。右向量 (-sinθ, cosθ)。"""
    th = math.radians(yaw_deg)
    c, s = math.cos(th), math.sin(th)
    out = []
    for xl, yf in points:
        out.append((x0 + yf * c - xl * s, y0 + yf * s + xl * c))
    return out


def world_delta(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


# ---------------------------------------------------------------- 预测器

def predict_static(frame, horizon_s, interval_s):
    n = int(round(horizon_s / interval_s))
    return [(0.0, 0.0)] * n


def predict_constant_velocity(frame, horizon_s, interval_s):
    """匀速直行：沿当前航向、当前速度外推。"""
    v = float(frame["ego"]["speed_mps"])
    n = int(round(horizon_s / interval_s))
    return [(0.0, v * interval_s * (i + 1)) for i in range(n)]


# ---------------------------------------------------------------- 指标

def evaluate(manifest, frames, predictor, horizon_s=3.0, interval_s=0.5, tol_s=0.05):
    """按采样点算 ADE/FDE。predictor(frame, horizon_s, interval_s) -> 自车系点列。"""
    comp = complete_frames(frames)
    if not comp:
        return {"error": "没有 complete 帧"}
    t0, t1 = float(comp[0]["sim_ts"]), float(comp[-1]["sim_ts"])
    n = int(round(horizon_s / interval_s))

    per_h = {k: [] for k in range(1, n + 1)}   # horizon 步数 -> 逐帧误差列表
    used, skipped_no_gt = 0, 0

    for t in sample_times(t0, t1, interval_s):
        cur = nearest(comp, t, tol_s)
        if cur is None:
            continue
        ego = cur["ego"]
        # GT：未来每个时点都要能找到帧
        gt = []
        ok = True
        for k in range(1, n + 1):
            r = nearest(comp, t + k * interval_s, tol_s)
            if r is None:
                ok = False
                break
            gt.append((float(r["ego"]["x"]), float(r["ego"]["y"])))
        if not ok:
            skipped_no_gt += 1
            continue

        pred_ego = predictor(cur, horizon_s, interval_s)
        pred = ego_to_world(pred_ego, float(ego["x"]), float(ego["y"]), float(ego["yaw"]))
        used += 1
        for k in range(1, n + 1):
            per_h[k].append(world_delta(pred[k - 1], gt[k - 1]))

    res = {"frames_used": used, "skipped_no_gt": skipped_no_gt,
           "interval_s": interval_s, "horizon_s": horizon_s, "ade": {}, "fde": {}}
    for k in range(1, n + 1):
        errs = per_h[k]
        if not errs:
            continue
        h = round(k * interval_s, 3)
        res["ade"][str(h)] = round(sum(errs) / len(errs), 3)
        res["fde"][str(h)] = round(errs[-1], 3)
    return res


# ---------------------------------------------------------------- 模型预测

def load_predictions(path):
    """predictions.jsonl：每行 {"frame_id": int, "points": [[x,y], ...]}（自车系）。"""
    table = {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            table[int(rec["frame_id"])] = rec["points"]
    return table


def predict_from_table(table, missing_default_to_cv=True):
    def _pred(frame, horizon_s, interval_s):
        pts = table.get(int(frame["frame_id"]))
        if pts is None:
            if not missing_default_to_cv:
                raise KeyError("frame %s 没有预测" % frame["frame_id"])
            return predict_constant_velocity(frame, horizon_s, interval_s)
        return [(float(p[0]), float(p[1])) for p in pts]
    return _pred


# ---------------------------------------------------------------- 自测

def _make_synthetic_run(tmpdir, n_frames=60, hz=10.0, speed=8.0, yaw_deg=0.0, drop_every=7):
    """造一包直线匀速运动的录制数据，用来验证指标逻辑本身。"""
    os.makedirs(tmpdir, exist_ok=True)
    manifest = {"schema_version": 1, "run_id": "selftest",
                "carla": {"record_hz": hz}, "cameras": [], "route": None}
    with open(os.path.join(tmpdir, "manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, ensure_ascii=False)
    th = math.radians(yaw_deg)
    with open(os.path.join(tmpdir, "frames.jsonl"), "w", encoding="utf-8") as f:
        for i in range(n_frames):
            t = i / hz
            x = 100.0 + math.cos(th) * speed * t
            y = 200.0 + math.sin(th) * speed * t
            broken = (drop_every and i % drop_every == 0 and i != 0)
            rec = {"frame_id": i, "sim_ts": round(t, 4),
                   "ego": {"x": x, "y": y, "yaw": yaw_deg, "speed_mps": speed},
                   "sync": {"status": "incomplete" if broken else "complete",
                            "excluded": {"rear": "stale_frame:0"} if broken else {}},
                   "images": None if broken else {"front": "x.jpg"}}
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
    return tmpdir


def selftest():
    import tempfile

    ok = True
    with tempfile.TemporaryDirectory() as td:
        run = _make_synthetic_run(td, speed=8.0, yaw_deg=0.0)
        manifest, frames = load_run(run)
        print("frames=%d complete=%d" % (len(frames), len(complete_frames(frames))))
        print("丢帧统计:", drop_stats(frames))

        r_cv = evaluate(manifest, frames, predict_constant_velocity)
        r_st = evaluate(manifest, frames, predict_static)
        print("B1 匀速  ADE=%s" % r_cv["ade"])
        print("B0 静止  ADE=%s" % r_st["ade"])

        # 匀速数据上，B1 的 ADE 应接近 0（只剩采样离散误差），B0 应明显更大
        cv_max = max(r_cv["ade"].values()) if r_cv["ade"] else 1e9
        st_min = min(r_st["ade"].values()) if r_st["ade"] else 0
        c1 = cv_max < 0.05
        c2 = st_min > 1.0
        print("  [%s] B1 在匀速直线上 ADE < 0.05 m（口径探针应通过）" % ("PASS" if c1 else "FAIL"))
        print("  [%s] B0 的 ADE 明显大于 B1" % ("PASS" if c2 else "FAIL"))
        ok = ok and c1 and c2

    # 斜向运动 + 侧向偏移，验证坐标变换（应仍然只有采样误差）
    with tempfile.TemporaryDirectory() as td:
        run = _make_synthetic_run(td, speed=8.0, yaw_deg=37.0)
        manifest, frames = load_run(run)
        r = evaluate(manifest, frames, predict_constant_velocity)
        cv_max = max(r["ade"].values()) if r["ade"] else 1e9
        c3 = cv_max < 0.05
        print("  [%s] yaw=37° 时 B1 仍接近 0（坐标变换正确）ADE=%s" % ("PASS" if c3 else "FAIL", r["ade"]))
        ok = ok and c3

    print()
    print("结果：" + ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", help="录制目录（含 manifest.json 与 frames.jsonl）")
    ap.add_argument("--predictions", help="模型预测 jsonl（可选）")
    ap.add_argument("--out", help="metrics.json 输出路径")
    ap.add_argument("--horizon-s", type=float, default=3.0)
    ap.add_argument("--interval-s", type=float, default=0.5)
    ap.add_argument("--tol-s", type=float, default=0.05)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()

    if args.selftest:
        return selftest()
    if not args.run:
        ap.error("要么 --run，要么 --selftest")

    manifest, frames = load_run(args.run)
    out = {"run_id": manifest.get("run_id"),
           "drop_stats": drop_stats(frames),
           "baselines": {
               "B0_static": evaluate(manifest, frames, predict_static,
                                     args.horizon_s, args.interval_s, args.tol_s),
               "B1_constant_velocity": evaluate(manifest, frames, predict_constant_velocity,
                                                args.horizon_s, args.interval_s, args.tol_s),
           },
           "note": "B2(规则轨迹) 需要 campus_vla.traj 与路线库，另行接入"}
    if args.predictions:
        table = load_predictions(args.predictions)
        out["model"] = evaluate(manifest, frames, predict_from_table(table),
                                args.horizon_s, args.interval_s, args.tol_s)
        out["model"]["predictions_loaded"] = len(table)
        out["model"]["label"] = "自实现算子版"

    text = json.dumps(out, ensure_ascii=False, indent=2)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(text)
        print("写到 %s" % args.out)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
