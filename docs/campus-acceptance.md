# 校园集成验收（campus-integrated）

**状态：12 月 9 日的真实 Undergarden＋Qwen 跑批中，c01 两站和 c02 四站均通过。** 默认路径由 Qwen 在任务开始时规划一次，随后由确定性路线／站点执行器跟进，默认关闭停站反馈复查。验收标签 `campus-accept-20261209`（`53705e5`）用于固定交付基线。历史通过批次使用了同步的执行机源码副本，现场记录的五个文件哈希与 `de2d70b` 一致。本页验收需在实际交付的版本上重新执行。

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

## 2. 固定代码与注册表

历史主验收基线是标签 `campus-accept-20261209`，对应提交 `53705e5`。复现该基线时显式
检出标签，不用名称相近、仍在演进的实验分支代替：

```powershell
git fetch --tags origin
git switch --detach campus-accept-20261209
```

集成代码在 `missions/` 提供验收时使用的路线与站点库。检出历史标签时需另行提供这两个文件：

- `missions/undergarden_routes.json`：路线 `undergarden_adjusted_v1`，版本 `2026-12-04-v1`；
- `missions/undergarden_stations.json`：四个已核验站点，`require_verified=true`。

原始 CRLF 证据文件的 SHA-256 分别为
`2dde3277cc2a6fbed43db8f1464900a28ef7f8480766e6baf1c0c903d06fe81c` 与
`eb4d4ce6d19b6f3ed3380fa829c1a7cca808c90f8c8958035a5a401374f561d7`。仓库按
`.gitattributes` 统一 LF 后，仓库文件的 SHA-256 分别为
`8fafb975860eca69259187ef83e37806805afecd1e14797d96a6ddfff96f609a` 与
`19bb5c263aad22c9b7b825c59e046897a406c8f71c3feb6778b3c294f6034ec3`。
运行器以当前文件重新计算并记录哈希；换行规范化不代表路线或站点参数变化。

对新的合并提交做验收时，仍用 `scripts/freeze_source.py` 固化当次源码与未提交补丁，
再用 `scripts/check_source_manifest.py` 在执行机器核对。源码缺失、内容不符或补丁哈希
不一致都应停止验收，不要就地修补后把结果归入原标签。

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

路线／站点默认直接使用仓库内 `missions/` 的注册表。只有在真实地图上重新生成时，才执行
`scripts/run_undergarden_shuttle_bus.py --export-only`；替换入库文件前必须核对路线、站点与
内容差异，不能把新生成结果静默冒充原验收版本。

运行套件时 `--routes/--stations` 指向仓库内文件；`--town` 禁止出现：

| 套件 | 用例 | 说明 |
|---|---|---|
| `campus-integrated` | `c01_campus_min_two_stations`、`c02_campus_full_route` | 真实 Qwen＋Pure Pursuit＋`yolo_rule`；两站先定位问题，完整四站单独判 |
| `campus-safety` | `c03_campus_clear` / `c03_campus_blocked`（成对）、`c04_campus_watchdog_recover` | 反事实看模型计划是否随画面改变；watchdog 注入 3 s 阻塞、推理超时 1 s，要求「超时→丢弃迟到→恢复」后仍成功 |
| `campus-temporal` | `c05_campus_temporal_{yolo_rule,yolo_temporal_rule}_seedN` | **显式 JSON 诊断**，同任务适配器对照；不是主链，也不证明 Qwen 视觉收益 |

```powershell
python scripts/run_validation_matrix.py --suite campus-integrated `
  --routes missions\undergarden_routes.json `
  --stations missions\undergarden_stations.json `
  --require-verified-stations `
  --model Qwen/Qwen2.5-VL-7B-Instruct --max-plan-s 240
```

注意：

- `campus-integrated` 自动启用 `--wait-for-front-rgb`，前视相机每个仿真步请求出图，读取时等待新图，超时则报错。图像保留传感器原始帧号以处理渲染流水线延迟。运行产物的 `meta.wait_for_front_rgb` 记录是否启用该模式；六路 BEV 和常规跑批仍按各自原有配置采集；
- 校园用例的仿真时长下限为两站 240 s、完整路线 600 s，不沿用直道 120 s；
- 子进程墙钟默认 1800 s（含 Qwen 首次加载），超时只记「未完成」；子进程统一 `PYTHONIOENCODING=utf-8` 与 `PYTHONUTF8=1`，日志文件按 UTF-8 保存；
- Qwen 默认 `max_new_tokens=512`，多站 prompt 只要求有序 `stop_at_station`，避免 128 token 截断与额外 `follow_route`；不放宽 schema；
- 站点必须 `verified=true` 并配 `--require-verified-stations`（导出脚本的
  `--registry-verified` 只是人工确认记录，不能替代人工核对）；
- 主验收禁止 `--mission-file`；`campus-temporal` 的 JSON 计划是诊断，单独标记。

## 8. 一键验收与证据

先为当次代码生成冻结清单，再把标签与清单路径显式传给一键脚本，不要复用旧验收的 manifest：

```powershell
$tag = '<本次验收标签>'
$manifest = "frozen\$tag\manifest.json"
powershell -ExecutionPolicy Bypass -File .\tools\windows\Run-CampusAcceptance.ps1 `
  -Tag $tag -SourceManifest $manifest `
  -RoutesDir .\missions -CarlaRoot D:\CARLA_0.9.16 -LaunchCarla `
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

无 CARLA 环境的回归命令为 `PYTHONUTF8=1 python -m pytest -q`，具体数量以当次输出为准。校园相关覆盖包括：

- 启动闸门对 6 类缺失各报错；`--campus-accept` 与 `--no-render` 互斥；
- 必需计划的「不一致→拒绝且零位移」和「一致→正常完成」两条端到端（FakeEnv）；
- 运行断言对碰撞、dwell 不足、没有再起步、计划顺序错、未声明保护介入、丢图、
  缺产物、非校园地图／JSON 规划器、未核验站点的失败识别；
- 源码冻结／篡改检测（内容改、多出文件、补丁改）；证据 ZIP 的文件清单与哈希；
- 预检对「路线缺 source」「要求 verified 但站点未核验」「权重缺失／空文件」的判断；
- 批次用例构建（主验收无 `--mission-file`、时长下限、反事实配对、watchdog 注入、
  诊断对照显式 JSON）。

**真实证据与边界**：`campus-accept-20261209` 的默认路径在 12-07、12-09 均有 c01 两站与 c02 四站通过、零碰撞证据，包含逐站 dwell 与再起步。停站反馈环没有同一次完整四站全绿证据，不纳入本页默认路径的通过结论；`plan_timeout` 后等待、反馈套件时长与进站控制余量也仍是实验项。当前合并代码只有在重新跑过 c01／c02 后才能宣称对应提交通过校园验收。
