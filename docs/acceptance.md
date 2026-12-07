# 三组验收测试（横穿 / 前车制动 / 下园全线）

一份配置：`configs/acceptance.yaml`。三种决策入口只换命令，不换场景、不换参数。
跑批器：`scripts/run_acceptance.py`；汇总：`scripts/collect_acceptance.py`。
**队友操作手册（命令/输出/判读/排错）：`docs/acceptance-manual.md`。**

## 1. 三种入口与执行模式

| 方案 | 入口 | 执行模式 | 命令 |
|---|---|---|---|
| 规则基线 | `yolo_rule` | CARLA 闭环 | `python scripts/run_demo.py --scenario <场景> --adapter yolo_rule --duration <秒> --set <覆盖>` |
| VLM + 指令 | `--planner json` | 固定 JSON 计划，CARLA 闭环（不依赖 Qwen） | `python scripts/run_mission.py --scenario mission_free_100 --adapter yolo_rule --planner json --mission-file plan.json --duration 30` |
| VLA | 无闭环入口 | **离线回放**（不接控制） | `python scripts/replay_vla_trajectory.py --trajectory <帧>.json --pose <帧>/meta.json --out <目录>` |

- VLM 的真实 Qwen 规划（`--planner qwen`）需要模型权重，本机未跑；固定 JSON 计划只验证「计划 → 校验 → 执行」链路。
- VLA 在本仓库只有离线轨迹回放；没有「VLA 接管 CARLA 实时控制」的入口，验收里记为 `offline_replay`。
- 下园全线（1.22 km / 4 站 + 终点）的 `scripts/run_undergarden_shuttle.py` 目前用 `GlobalRoutePlanner + LocalPlanner` 固定逻辑，**没有 adapter 入口**，所以三方案的全线验收记为 `pending_runner`。

## 2. 用例矩阵

### 遮挡横穿（2×2）

固定：行人 `offset_m=45`、遮挡车 `offset_m=41, lateral_m=3.5`、行人横穿 9.6 m、速度 1.4 m/s。
变量：接近速度 3 / 5 m/s × 触发距离 20 / 12 m（即 `trigger_ego_progress_m = 45 − 距离`，25 / 33）。

| case | 速度 | 触发距离 | 覆盖 |
|---|---|---|---|
| `cross_v3_d20` | 3 | 20 | `ego.initial_speed_mps=3`, `targets[1].trigger_ego_progress_m=25` |
| `cross_v3_d12` | 3 | 12 | 同上，33 |
| `cross_v5_d20` | 5 | 20 | `ego.initial_speed_mps=5`, 25 |
| `cross_v5_d12` | 5 | 12 | 同上，33 |
| `cross_smoke` | 8 | 5 | 冒烟：近距离触发（`trigger_ego_progress_m=40`） |

### 前车启停（轻/中/重）

固定：自车 5 m/s、初始车距 15 m、前车 4 m/s、`t=6 s` 开始刹车、`t=18 s` 起步。
变量：前车减速度 1.5 / 3.0 / 6.0 m/s²（`targets[0].decel_mps2`）。

前车实现已补上减速曲线（`ScriptedLead._speed_at`）：`stop_s − v0/decel` 开始匀减速，`release_s` 后按同一加速度恢复；`lead_peak_decel_mps2` 由实际 `(t, v)` 轨迹算出，不是配置值的回读。

### 下园全线

固定 1.22 km、4 个中途站 + 终点；seed 42 / 43 / 44；三方案同一组 seed。
当前状态 `pending_runner`：先把 `run_undergarden_shuttle.py` 的固定让行逻辑换成 adapter 入口，再跑。

## 3. 本次结果（`docs/acceptance/2026-12-07.csv`）

**可重复通过（valid）**

| case | 组 | 关键数字 | 复跑 |
|---|---|---|---|
| `lead_hard` | 前车 | 前车实际峰值减速度 **6.0 m/s²**；`stopped_for_interaction=True`；碰撞 0；制动距离 4.19 m；停车间距 2.26 m；jerk P95 88 m/s³ | 干净复跑 **2/2 valid** |

**未通过 / 不稳定 / 未遇到**

| case | 状态 | 原因 |
|---|---|---|
| `cross_smoke` | invalid | 行人触发（3.96 m/s）但自车未停让；同一用例早先有一次 valid，**不可重复** |
| `cross_v3_d12` | invalid | 触发（5.15 m/s）但未停让 |
| `cross_v3_d20` / `cross_v5_d20` / `cross_v5_d12` | invalid | CARLA 收尾崩 `0xC0000409`，summary 未落盘 |
| `lead_light` / `lead_medium` | invalid | 未产出 summary（服务端在用例间挂起） |
| `cross_default` | no_encounter | 行人始终未触发 |

> 口径：`ego_peak_decel_mps2`、`brake_distance_m`、`stop_gap_m`、`jerk_p95_mps3` 只统计
> `action_source=inference` 的帧，dt 取 20 Hz 正常步长（0.02–0.12 s），峰值减速度上限截到 12 m/s²。
> 规则适配器本机约 1 Hz 决策，急刹停下，jerk P95 偏高是控制节拍造成的，不是舒适性结论。

**结论**：前车重刹用例可以稳定复现；横穿用例目前不稳定（停让判定对触发距离/决策节拍敏感），
2×2 矩阵的多数格仍被 CARLA 收尾崩溃阻塞。**不建议现在把横穿矩阵当正式验收发给队友**；
前车 `lead_hard` 可以先发。

## 4. 复现

```powershell
# 1) 起 CARLA（本机需前台窗口，否则相机不出帧）
# 2) 跑一个用例
python scripts/run_acceptance.py --only cross_smoke --out runs/acceptance/try1
# 3) 汇总（不需要 CARLA）
python scripts/collect_acceptance.py --out docs/acceptance/2026-12-07.csv
# 4) 全量（横穿 + 前车）
python scripts/run_acceptance.py --group crossing --out runs/acceptance/try1
python scripts/run_acceptance.py --group lead --out runs/acceptance/try1
```

跑批器会按 `(case_id, scheme)` 合并 CSV，不会覆盖上一组的结果。

## 5. 下一步（按优先级）

1. **换稳定环境**：把 `yolo_rule` 放到 GPU 机器上跑（推理 <100 ms），或把 `--max-observation-age-s` 调大并在稳定 CARLA 上长跑；这是横穿/前车能否形成真实交互的前提。
2. **修全线入口**：给 `run_undergarden_shuttle.py` 加 `--adapter`，让规则/VLM/VLA 都能接管自车，再按 seed 42/43/44 跑。
3. **补 VLM 真实规划**：`--planner qwen` 需要 Qwen3-VL-2B 权重；固定 JSON 计划只能验证执行链路。
4. **VLA 闭环**：目前只有离线回放；若要进验收矩阵，需要把 `unidrivevla` 适配器接进 `AgentLoop` 并在 CARLA 里跑。
