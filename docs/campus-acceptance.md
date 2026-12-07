# 校园集成验收（campus-integrated）

**状态：2026-12-06 已完成真实 Undergarden 试跑，但尚未通过校园验收。** c01 两站任务实际 `SUCCEEDED`、零碰撞，因图像丢失与未声明监督介入判 FAIL；c02 因 128 token 截断而拒绝。2026-12-07 的背压、保护声明、日志和生成预算修复只有离线证据，必须重新实跑后才能改判。

## 1. 为什么不复用 Town10 套件

`--suite agent-full` 是官方图回归，不是校园验收。直接改它的 `--town` 会同时丢掉
「地图必须是下园」和「车辆必须是 12 米校巴」这两个前提，而且它的 `route` 断言只查
`mission_succeeded`——已经实测出现过 **任务成功但 `collision=true` 仍可能判 PASS**。
所以校园验收单独一层：

| 层 | 位置 | 作用 |
|---|---|---|
| 启动闸门 | `run_mission.py --campus-accept` | 地图／车辆／规划器／实时 VLM／不带 `--mission-file` 不对就退出（exit 3），不产生 run |
| 必需计划 | `run_mission.py --required-plan` + runner | 模型即使给出合法 JSON，只要技能身份序列不符就**不执行**并判 `plan_not_required` |
| 运行断言 | `campus_vla/mission/campus_accept.py` | 逐条核对终态、零碰撞、到站停稳、dwell、再起步、计划一致、保护介入、记录与图片 |
| 批次入口 | `run_validation_matrix.py --suite campus-*` | 组织用例、每例结束即写 manifest、失败也保留证据 |
| 事后复核 | `scripts/verify_campus_run.py` | 不重跑仿真，从 `meta.json` 的 `required_plan` 重建期望并复核产物 |

## 2. 冻结唯一代码版本

校园验收依赖一份**未提交**的工作树（`feature/mission-agent` + 本地修复）。按分支名
重新 clone 会静默丢掉这些修复，所以先冻结、再上云：

```powershell
python scripts/freeze_source.py --tag campus-accept-20261206
```

产物 `frozen/campus-accept-20261206/`：

```text
source/               完整源码快照（git 跟踪 + 未跟踪未忽略）
uncommitted.patch     相对 HEAD 的完整补丁（含已暂存/未暂存）
git-status.txt        git status --porcelain 原文
git-log.txt           最近 5 条提交
manifest.json         基线 commit、分支、补丁 SHA-256、逐文件 SHA-256 与字节数
README.txt            云端怎么核对
```

云端第一步（禁止 `git clone`、禁止自行切到最新 `main`）：

```powershell
python scripts/check_source_manifest.py --manifest frozen/campus-accept-20261206/manifest.json
```

缺失、内容不符、多出文件、补丁哈希不一致都返回 1。核对不过就停下回报差异，
不要就地修补后再跑验收。

## 3. 启动闸门

`run_mission.py --campus-accept` 在连上 CARLA、拿到真实地图名之后、搭建场景之前检查：

| 项 | 要求 |
|---|---|
| 地图 | `RoadMap.name` 最后一段必须是 `undergarden_real` |
| 车辆 | `vehicle.aie1903.campusbus` |
| 规划器 | `qwen`（`--planner json` 不再被接受为主验收） |
| `realtime_vlm` | `true` |
| `--mission-file` | **不得携带**（JSON 只能作为单独标记的诊断） |
| `--routes` / `--stations` | 都必须给 |
| `--no-render` | 不允许（验收必须有可见画面） |

不满足任一条：打印全部失败项并 `exit 3`，不写 run 目录。

## 4. 必需计划（拒绝意外路线）

主验收用 `--required-plan <file>` 声明「这次任务要求的计划」。规划器返回后、执行器
接管前比较**技能身份序列**（`stop_at_station(station_id)` / `follow_route(route_id)`）：

- 一致 → 正常执行；
- 不一致 → `executor.reject("plan_not_required")`，记 `plan_rejected`（带
  `required_plan` / `actual_plan` / 原始文本），车辆保持停车，终态 `REJECTED`，
  `summary.required_plan_matches=false`。

比较忽略 `dwell_s`、`stop_radius_m` 等默认参数；dwell 的实际要求由验收断言按
任务要求（5 s）单独核对，不用模型自己给的数值自证。

## 5. 运行断言

`campus_accept.check_run()` 对每个 run 逐条给出 `{name, expect, actual, ok}`：

| 组 | 断言 |
|---|---|
| 环境 | `map_basename=undergarden_real`、`vehicle_blueprint=vehicle.aie1903.campusbus`、`planner_type=qwen`、`realtime_vlm=true`、`mission_file_absent` |
| 路线库 | `library_version`、route `version`、`source` 非空；`route_files.routes/stations` 都有 64 位 SHA-256；站点库 `require_verified=true`、全部站点 `verified`、库版本与路线库一致 |
| 计划 | `raw_model_text` 非空、`plan_error=None`、`validated_plan_matches`、`executed_plan_matches`、`validated_equals_executed`、`latched_plan_matches`、`station_order`、`route_id` |
| 终态 | `final_state=SUCCEEDED`、`stop_reason=goal_reached`（`stop` 计划为 `task_requested_stop`）、`mission_succeeded=true`、`collision=false`、帧级 `truth_collision` 全为 false |
| 到站 | 每个站点都要有 `dwelling` 帧；期间速度 ≤ 0.1 m/s；dwell 实际仿真时长 ≥ 任务要求 −0.2 s；到站距离 ≤ 判定半径 |
| 再起步 | 除最后一段外，后续段必须出现 `speed ≥ 1.0 m/s`；`route_history` 段数 ≥ 站点数 |
| 保护 | `protection_frames/supervisor_*/inference_timeouts/late_results_discarded/watchdog_frames/stale_results/stale_action_expiries/adapter_errors` 默认必须全 0；正常状态机 STOP 或故障注入只能按用例显式 `allow_protection`，声明随命令写入 `meta.campus_acceptance` 供独立复核 |
| 产物 | `meta.json`、`summary.json`、`frames.jsonl`、`missions.jsonl` 齐全且非空；计划依据图存在 |
| 图片 | `image_writer.submitted == written` 且 `dropped == 0`、`errors` 为空 |

任何一条失败都不算 PASS；终端的 `PASS` 只是批次脚本的返回值。

## 6. 校园场景

两个场景共用起点：Road 16 / lane 1 / s 317，车辆 `vehicle.aie1903.campusbus`。

| 场景 | 内容 | 用途 |
|---|---|---|
| `campus_route_open` | 空路，无目标 | 两站最小集成段、完整四站路线、watchdog 恢复 |
| `campus_route_blocked` | 路线上 40 m 处横一辆 Audi，车头朝自车 | 与 open 成对做 Qwen 视觉反事实 |

占道目标用「路线 + 弧长」（`route_id=undergarden_adjusted_v1`、`route_s_m=40`）摆放，
不用「ego 正前方 40 m」：校园路线是弯的，直道口径可能把车摆到路肩或建筑里。
`spawn_obstacle_at()` 被占位时抛 `TargetSpawnCollision`，不会把目标静默挪走——
挪走会把「占道」变成「空路」。

## 7. 三个套件

先导出路线／站点（阶段 B，真实地图上执行）：

```powershell
python scripts/run_undergarden_shuttle_bus.py --export-only `
  --export-dir D:\campus-registry
```

再跑套件（`--routes/--stations` 指向导出目录；`--town` 禁止出现）：

| 套件 | 用例 | 说明 |
|---|---|---|
| `campus-integrated` | `c01_campus_min_two_stations`、`c02_campus_full_route` | 真实 Qwen＋Pure Pursuit＋`yolo_rule`；两站先定位问题，完整四站单独判 |
| `campus-safety` | `c03_campus_clear` / `c03_campus_blocked`（成对）、`c04_campus_watchdog_recover` | 反事实看模型计划是否随画面改变；watchdog 注入 3 s 阻塞、推理超时 1 s，要求「超时→丢弃迟到→恢复」后仍成功 |
| `campus-temporal` | `c05_campus_temporal_{yolo_rule,yolo_temporal_rule}_seedN` | **显式 JSON 诊断**，同任务适配器对照；不是主链，也不证明 Qwen 视觉收益 |

```powershell
python scripts/run_validation_matrix.py --suite campus-integrated `
  --routes D:\campus-registry\undergarden_routes.json `
  --stations D:\campus-registry\undergarden_stations.json `
  --require-verified-stations `
  --model Qwen/Qwen2.5-VL-7B-Instruct --max-plan-s 240
```

注意：

- 校园用例的仿真时长下限为两站 240 s、完整路线 600 s，不沿用直道 120 s；
- 子进程墙钟默认 1800 s（含 Qwen 首次加载），超时只记「未完成」；子进程统一 `PYTHONIOENCODING=utf-8` 与 `PYTHONUTF8=1`，日志文件按 UTF-8 保存；
- Qwen 默认 `max_new_tokens=512`，多站 prompt 只要求有序 `stop_at_station`，避免 128 token 截断与额外 `follow_route`；不放宽 schema；
- 站点必须 `verified=true` 并配 `--require-verified-stations`（导出脚本的
  `--registry-verified` 只是人工确认记录，不能替代人工核对）；
- 主验收禁止 `--mission-file`；`campus-temporal` 的 JSON 计划是诊断，单独标记。

## 8. 一键验收与证据

```powershell
powershell -ExecutionPolicy Bypass -File .\tools\windows\Run-CampusAcceptance.ps1 `
  -Tag campus-accept-20261206 -SourceManifest frozen\campus-accept-20261206\manifest.json `
  -RoutesDir D:\campus-registry -CarlaRoot D:\CARLA_0.9.16 -LaunchCarla `
  -ModelPath D:\models\Qwen2.5-VL-7B-Instruct -YoloWeights yolov8n.pt
```

脚本顺序：源码清单 → 离线预检 → 窗口启动 Undergarden（`-dx12`、`-windowed`、
`-quality-level=Epic`、`-SystemSettings=Undergarden`，不加 `-RenderOffScreen`）→
实机预检（地图／蓝图／包围盒／落地）→ **人工确认画面** → 录屏 → 跑批次 → 打包证据。

- 只有存在 `ffmpeg` 才自动录屏；没有就明确提示人工开始，不得写「录屏完成」。
- 任何一步失败都继续收证据，不删除失败 run。
- 预检报告：`scripts/preflight_campus.py`（离线项 + `--connect` 时的地图、蓝图、
  包围盒 12.0×3.15×3.59 m ±0.35、落地偏差）。
- 证据 ZIP：`scripts/pack_campus_evidence.py`，包含批次 manifest 与日志、每个 run 的
  `meta/summary/frames/missions/inferences/events`、计划依据图、源码清单与补丁、
  预检报告、录屏、截图，以及逐文件 SHA-256（`index.json` + `MANIFEST.sha256`）和
  ZIP 自身的 SHA-256。默认不收逐帧／推理大图（`--include-images` 才收）。

事后复核单个 run：

```powershell
python scripts/verify_campus_run.py runs\<run_id>
```

## 9. 本机已验证 / 未验证

已在无 CARLA 环境验证（`PYTHONUTF8=1 python -m pytest -q`：**429 passed**）：

- 启动闸门对 6 类缺失各报错；`--campus-accept` 与 `--no-render` 互斥；
- 必需计划的「不一致→拒绝且零位移」和「一致→正常完成」两条端到端（FakeEnv）；
- 运行断言对碰撞、dwell 不足、没有再起步、计划顺序错、未声明保护介入、丢图、
  缺产物、非校园地图／JSON 规划器、未核验站点的失败识别；
- 源码冻结／篡改检测（内容改、多出文件、补丁改）；证据 ZIP 的文件清单与哈希；
- 预检对「路线缺 source」「要求 verified 但站点未核验」「权重缺失／空文件」的判断；
- 批次用例构建（主验收无 `--mission-file`、时长下限、反事实配对、watchdog 注入、
  诊断对照显式 JSON）。

**真实证据与仍待复测**：12-06 已验证地图、校巴 spawn／包围盒、真实 Qwen、c01 两站停稳／dwell／再起步与零碰撞；但验收仍 FAIL。c02 不是“子进程未写 summary”，证据包中日志与 summary 均在，直接原因是生成截断。12-07 修改后的图像零丢失、监督声明、c02 完整四站、只读 BEV、在线多图和真实 watchdog 恢复仍必须在 GPU 机器复测；通过前不得写成「校园集成已验收」。
