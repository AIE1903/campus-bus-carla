#!/bin/bash
# 单卡跑一条 Bench2Drive 官方路线（默认是 routes_debug.xml 里唯一那条 Town12 / 79 m）。
#
# 为什么需要这个脚本：官方启动脚本 run_evaluation_multi_unidrivevla.sh 写死 8 张卡 8 个 split，
# 而且直接起 CARLA 会以 root 拒跑、没有 X display 会静默退出。这里把「单卡 + 非 root + Xvfb +
# 端口清理 + 前置检查」都收好，一条命令能重复跑。
#
# 用法：
#   bash run_closed_loop.sh                     # 默认 debug 路线
#   ROUTES=.../bench2drive220_0.xml bash run_closed_loop.sh
#   SAVE_PATH=/tmp/out GPU_RANK=0 bash run_closed_loop.sh
#
# 跑完看 $SAVE_PATH/debug_route.json；逐步诊断看 $SAVE_PATH/agent_trace.jsonl（设 AGENT_TRACE 时）。

set -uo pipefail

WORK=${VLA_WORK:-/opt/vla}
REPO=${VLA_REPO:-$WORK/unidrivevla}
B2D="$REPO/Bench2Drive"
ENV_PY="$WORK/env39/bin/python"
CARLA=${CARLA_ROOT:-$WORK/carla-0.9.15}
CKPT=${CHECKPOINT:-$WORK/models/unidrivevla_b2d_stage3_plain.pth}
VLM=${VLM_PRETRAINED_PATH:-$WORK/models/Qwen3-VL-2B-Instruct}
ROUTES=${ROUTES:-$B2D/bench2drive/leaderboard/data/routes_debug.xml}
CONFIG=${CONFIG:-$B2D/projects/configs/unidrivevla_b2d_stage2_unified_2b.py}
SAVE_PATH=${SAVE_PATH:-$WORK/eval_out}
PORT=${PORT:-30000}
TM_PORT=${TM_PORT:-50000}
GPU_RANK=${GPU_RANK:-0}
DISPLAY_NUM=${DISPLAY_NUM:-:99}
AGENT="$B2D/bench2drive/leaderboard/team_code/unidrivevla_b2d_agent.py"

say() { printf '\n== %s ==\n' "$*"; }

say "1/5 前置检查"
fail=0
[ -x "$ENV_PY" ]        || { echo "  缺推理环境: $ENV_PY"; fail=1; }
[ -d "$B2D" ]           || { echo "  缺上游仓库: $B2D"; fail=1; }
[ -f "$CKPT" ]          || { echo "  缺权重: $CKPT"; fail=1; }
[ -d "$VLM" ]           || { echo "  缺 VLM 底座: $VLM"; fail=1; }
[ -f "$ROUTES" ]        || { echo "  缺路线文件: $ROUTES"; fail=1; }
[ -x "$CARLA/CarlaUE4.sh" ] || { echo "  缺 CARLA: $CARLA/CarlaUE4.sh"; fail=1; }
# 锚点必须就位（推理侧只要这三个，可从 checkpoint 导出，见 mk_anchors.py）
for a in b2d_det_900.npy b2d_map_100.npy b2d_motion_6.npy; do
    [ -f "$B2D/data/kmeans/$a" ] || { echo "  缺锚点: $B2D/data/kmeans/$a（跑 mk_anchors.py）"; fail=1; }
done
[ "$fail" -eq 0 ] || { echo; echo "前置检查未通过，退出。"; exit 1; }
echo "  ok"

say "2/5 准备 Xvfb（CARLA 即使 -RenderOffScreen 也要一个 X display，否则紧跟版本号后静默退出）"
if ! pgrep -f "[X]vfb $DISPLAY_NUM" >/dev/null 2>&1; then
    mkdir -p /tmp/.X11-unix && chmod 1777 /tmp/.X11-unix
    setsid nohup Xvfb "$DISPLAY_NUM" -screen 0 1280x720x24 > /tmp/xvfb.log 2>&1 < /dev/null &
    sleep 3
fi
pgrep -f "[X]vfb" >/dev/null 2>&1 && echo "  ok ($DISPLAY_NUM)" || { echo "  Xvfb 没起来，看 /tmp/xvfb.log"; exit 1; }

say "3/5 清理残留（上一轮没退干净的 CARLA 会占住端口，导致 bind: Address already in use 然后段错误）"
# 注意：pkill 的 pattern 用方括号，否则会匹配到自己这条命令
pkill -9 -f "[C]arlaUE4-Linux-Shipping" 2>/dev/null
pkill -9 -f "[l]eaderboard_evaluator" 2>/dev/null
sleep 5
# 端口用十六进制查 /proc/net/tcp，容器里通常没有 ss/netstat。
# 只看 LISTEN（状态列 $4 == 0A）；否则 TIME_WAIT 的残留连接会被误判成"占用"。
port_busy() { awk 'NR>1 && $4=="0A" {print $2}' /proc/net/tcp | grep -qi ":$1\$"; }
hexport() { printf '%04X' "$1"; }
if port_busy "$(hexport "$PORT")"; then
    echo "  端口 $PORT 仍被占用，退出"; exit 1
fi
echo "  ok"

say "4/5 启动评测（CARLA 由 evaluator 自己拉起，约 30 s 后开始推进）"
mkdir -p "$SAVE_PATH"
export CARLA_ROOT="$CARLA" DISPLAY="$DISPLAY_NUM"
export WORK_DIR="$B2D" PROJECT_DIR="$B2D"
export VLM_PRETRAINED_PATH="$VLM"
export PATH="$(dirname "$ENV_PY"):$PATH"
export PYTHONPATH="$B2D:$B2D/bench2drive:$B2D/bench2drive/leaderboard:$B2D/bench2drive/scenario_runner${PYTHONPATH:+:$PYTHONPATH}"
# 可选诊断钩子
[ -n "${AGENT_TRACE:-}" ] && { rm -f "$AGENT_TRACE"; export AGENT_TRACE; }
[ -n "${AGENT_DUMP:-}" ] && export AGENT_DUMP

echo "  路线   $ROUTES"
echo "  权重   $CKPT"
echo "  输出   $SAVE_PATH/debug_route.json"
bash "$B2D/bench2drive/leaderboard/scripts/run_evaluation.sh" \
    "$PORT" "$TM_PORT" True "$ROUTES" "$AGENT" "$CONFIG+$CKPT" \
    "$SAVE_PATH/debug_route.json" "$SAVE_PATH" traj "$GPU_RANK"
rc=$?

say "5/5 收尾"
pkill -9 -f "[C]arlaUE4-Linux-Shipping" 2>/dev/null
if [ -f "$SAVE_PATH/debug_route.json" ]; then
    "$ENV_PY" - "$SAVE_PATH/debug_route.json" <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))
recs = d.get("_checkpoint", {}).get("records", [])
if not recs:
    print("  评测器没有落 records（多半是被中断）")
else:
    r = recs[-1]
    print("  状态:", r.get("status"))
    print("  scores:", r.get("scores"))
    m = r.get("meta", {})
    print("  路线长度:", m.get("route_length"), " 仿真时长:", m.get("duration_game"))
    for k, v in (r.get("infractions") or {}).items():
        if v:
            print(f"  违章 {k}: {len(v) if isinstance(v, list) else v}")
PY
fi
exit $rc
