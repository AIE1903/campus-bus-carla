# 验收跑批操作手册（队友版）

> 适用：`test/acceptance-matrix` 分支。目标是用同一份配置跑同一批用例，只替换决策入口。
> 详细设计与结果见 `docs/acceptance.md`；本文件只讲「怎么跑、结果长什么样、怎么判读」。

## 0. 前置条件

| 项 | 要求 |
|---|---|
| 系统 | Windows + CARLA **0.9.16** packaged（能正常起 `CarlaUE4-Win64-Shipping.exe`） |
| Python | 3.12 环境，装有 `carla`、`ultralytics`、`numpy`、`cv2`（本机为 `D:\carla\_py312env`） |
| 代码 | `git switch test/acceptance-matrix`，提交 `909bad3` 或更新 |
| 显示 | CARLA 窗口必须保持前台，否则相机不出帧 |

两个环境变量（路径不同才需要设）：

```powershell
$env:ACCEPTANCE_PYTHON   = "D:\carla\_py312env\Scripts\python.exe"
$env:ACCEPTANCE_CARLA_EXE = "D:\CARLA_0.9.16\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe"
```

## 1. 最小可跑（先跑这一条）

```powershell
cd D:\projects\campus-bus-carla
git fetch origin test/acceptance-matrix
git switch test/acceptance-matrix

python scripts/run_acceptance.py --only lead_hard --out runs/acceptance/team_lead
```

- 跑批器会**自己 kill 旧的 CARLA、重新起、等地图就绪**，再跑用例；失败最多重试 3 次。
- 单次约 2–3 分钟（起 CARLA 约 40–60 s + 仿真 30 s）。
- 结果写到 `runs/acceptance/team_lead/`。

再跑汇总（不依赖 CARLA）：

```powershell
python scripts/collect_acceptance.py --out runs/acceptance/team_lead/summary.csv
```

## 2. 常用命令

```powershell
# 看有哪些用例
python scripts/run_acceptance.py --list

# 只跑某个用例（可逗号分隔）
python scripts/run_acceptance.py --only lead_hard,cross_smoke --out runs/acceptance/t1

# 跑一整组：crossing / lead / full_line
python scripts/run_acceptance.py --group crossing --out runs/acceptance/t1

# 自己先起好 CARLA、不想让脚本重启它
python scripts/run_acceptance.py --no-manage-carla --only lead_hard --out runs/acceptance/t1

# CARLA 不在默认路径
python scripts/run_acceptance.py --only lead_hard --carla-exe "E:\CARLA\...\CarlaUE4-Win64-Shipping.exe" --out runs/acceptance/t1
```

> `--out` 相同目录时会按 `(case_id, scheme)` 合并 CSV，不会覆盖之前的结果。

## 3. 输出长什么样

### 3.1 一次运行的目录（`runs/<run_id>/`）

```
runs/acc_lead_hard_rule/
  summary.json       # 汇总指标（1–2 KB，最常用）
  frames.jsonl       # 每 tick 一行（1.5 MB / 30 s）
  inferences.jsonl   # 每次推理一行（87 KB）
  events.jsonl       # 事件（held/stale/watchdog 等）
  meta.json          # 场景、覆盖参数、adapter 配置、代码版本
  images/            # 只有 --record-inference-images 时才有图
```

`summary.json` 关键字段：

| 字段 | 含义 |
|---|---|
| `scenario` / `scenario_overrides` | 场景名与实际覆盖参数（复现用） |
| `collisions` | 碰撞次数 |
| `frames` / `duration_s` | 仿真帧数与时长 |
| `mean_speed_mps` / `progress_m` | 均速与里程 |
| `interaction.stopped_for_interaction` | 是否停让 |
| `interaction.recovery_time_s` | 恢复时间 |
| `scenario_metrics.lead.lead_peak_decel_mps2` | 前车**实际**峰值减速度 |
| `scenario_metrics.walkers[0].ego_speed_at_trigger_mps` | 行人触发时自车速度 |

### 3.2 汇总 CSV（`--out` 目录下 `acceptance.csv`）

列（完整 19 列）：

```
case_id, group, scheme, mode, status, reason,
collision, stopped_for_interaction, recovery_s,
trigger_speed_mps, lead_peak_decel_mps2, ego_peak_decel_mps2,
brake_distance_m, stop_gap_m, jerk_p95_mps3,
frames, sim_duration_s, run_id, notes
```

实际两行（`docs/acceptance/2026-12-07.csv`）：

```csv
lead_hard,lead,rule,carla_closed_loop,valid,,0,True,,,6.0,12.0,4.19,2.26,87.968,600,30.0,acc_lead_hard_rule,重刹 6.0 m/s²
cross_smoke,crossing,rule,carla_closed_loop,invalid,ego_did_not_yield,0,False,1.1,3.957...,,12.0,0.93,1.02,50.404,500,25.0,acc_cross_smoke_rule,冒烟：近距离触发
```

`status` 的取值：

| status | 含义 | 处理 |
|---|---|---|
| `valid` | 形成真实交互且通过判据 | 计入结果 |
| `invalid` | 技术失败或未通过判据（看 `reason`） | 修环境/参数后同 seed 重跑 |
| `no_encounter` | 没有形成实际交互（未触发/未刹车） | 调触发距离或速度，不能算成绩 |
| `skipped` | 该方案不适用于此用例 | 忽略 |
| `pending_runner` | 入口还没接（全线） | 等改造 |

常见 `reason`：`no_summary_carla_crash`、`ego_did_not_yield`、`walker_never_triggered`、`lead_never_braked`、`carla_not_ready`、`timeout`。

### 3.3 组汇总（同目录 `acceptance.md`）

```
| 组 | 尝试 | 有效 | 无效 | 未遇到 | 完成 | 碰撞 |
| lead | 3 | 1 | 2 | 0 | 1 | 0 |
```

## 4. 指标口径（避免误读）

- `ego_peak_decel_mps2`、`brake_distance_m`、`stop_gap_m`、`jerk_p95_mps3` **只统计 `action_source=inference` 的帧**；
- 时间步只取 20 Hz 正常步长 `0.02–0.12 s`，CARLA 卡顿造成的跳变会被丢弃；
- 峰值减速度上限截到 **12 m/s²**；
- 本机规则适配器约 **1 Hz** 决策，急刹停住，jerk P95 偏高（80–170 m/s³）是**控制节拍**造成的，不是舒适性结论。

## 5. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `carla_not_ready` | 起不来或地图没加载完 | 手动起一次 CARLA 看能否进地图；确认 `ACCEPTANCE_CARLA_EXE` |
| `no_summary_carla_crash` | 客户端收尾 `0xC0000409` | 已自动重试 3 次；仍失败就换机器/时段，CSV 会保留原因 |
| `ModuleNotFoundError: No module named 'carla'` | 用错解释器 | 设 `ACCEPTANCE_PYTHON` 指向装了 carla 的 Python |
| 相机不出图 | CARLA 窗口不在前台 | 不要最小化；脚本会尝试置前 |
| CSV 里出现上次的旧结果 | 旧版本 bug | 升到 `909bad3` 之后（每次尝试前会清空 run 目录） |

## 6. 现在的可用性（2026-12-07）

- ✅ **可以发**：`lead_hard`（前车重刹），干净复跑 2/2 valid。
- ⚠️ **先别当正式验收**：`cross_smoke` 与横穿 2×2（停让判定不稳定、部分格 CARLA 崩溃）。
- ⏳ `full_line`：等 `run_undergarden_shuttle.py` 加 adapter 入口。
