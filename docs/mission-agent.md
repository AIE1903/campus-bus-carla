# VLM 自然语言任务 Agent（第一版）

**状态：已在 Windows 的 `Town10HD_Opt` 验证 JSON 任务、watchdog 恢复和真实 Qwen 在线 100 m 目标任务。**

2026-12-06 最新 `agentfix0754` 实机批次为 **8/9**：Qwen 空路用例在 `--max-plan-s 240` 下到达 100 m 目标并停稳，最终进度 100.4 m，零碰撞；默认 30 s 的矩阵曾因首次加载耗时而超时。占道 Qwen 用例的原始计划仍为 `go_forward(100)`，由 YOLO 安全层在约 32.1 m 处拦停并保持 `BLOCKED`，零碰撞，但严格视觉计划判定仍失败。上述结果不能替代路线、六路 BEV 或模型动态收益验收。
公共字段（`route_progress_m`、`missions.jsonl`、逐帧任务字段）仍需 B／仿真／D 审查。

2026-12-05 真实 Qwen 结果：同一图像、指令和 strict 判定下，`mission-prompt-v3/v4/v5` 的语言用例分别只有 **1/5、2/5、2/5** 计划正确；直接 `go_forward` 任务仍会把冗余 `stop` 追加为第二项并被旧解析器拒绝。v5 的真实 Town10 单图／四图对照为 **2/2 计划正确、1/1 输入对照有效**，但序列是空路，双方无胜负，不能据此宣称动态避障收益。随后用户同意试做 `mission-parser-v2`，仅对上述精确冗余形式做版本化归一化；真实同输入复测为 **5/5 计划正确**，其中 3 个重复 `stop` 输出被明确记录为 `redundant_terminal_stop_removed`。真实 Qwen 复测仍未执行 CARLA，旧 schema 的静默放宽未被采用。

## 1. 边界

第一版是 **VLM 自然语言任务 Agent＋受限技能**，不是逐帧 VLA：

```text
自然语言任务＋当前 RGB＋任务状态
        ↓
JsonMissionPlanner / QwenMissionPlanner（低频，只产计划原文）
        ↓
围栏剥离 → 严格 JSON → 技能白名单/参数/身份校验
        ↓
MissionExecutor（目标锁存、状态机、停稳确认）
        ↓
MissionRule 任务动作 ＋ 现有 YOLO＋规则障碍动作 → 取更保守者
        ↓
现有 AgentLoop / hold-last / watchdog / Recorder → CARLA
```

- 模型不输出油门、制动、转向、坐标或路线点；路线技能只能引用运行器注入的 ID。
- `go_forward`/`stop` 是任务技能；`pause/resume/abort` 是外部监督命令，模型不能生成 `resume`。
- `--planner json` 是显式结构化对照/回退，run 会标成 `planner_type=json`、`realtime_vlm=false`；
  同一个 run 不会静默切换规划器。
- 直道任务保持单前视、单技能；路线任务已接有序 `follow_route`／`stop_at_station`、真实位姿反馈和 dwell 后起步。Town10 已有真实试跑，但出现 stale 超时与末端冲线失败，路线验收尚未通过。
- 多图离线输入／对照机制已实现；真实行人进入／离开走廊对照仅两组，单图与四图各胜一次，不能证明稳定收益。2026-12-07 已新增 `--plan-history-frames 2..4` 在线采集接线，但尚未做真实 CARLA 延迟／资源复测；模型反馈重规划仍未接入。BEV 可经 `--bev-readonly` 进入 Agent 观测和记录，真实六路与写盘仍待复测。

### 执行反馈模式

`run_mission.py --planner qwen --mission-feedback` 在已有计划执行期间启用反馈复查。
触发面只有两处：**每段技能完成（到站/到终点）** 与 **任务终态**。安全层介入（`BLOCKED`）、
低层推理超时／过期、外部暂停与恢复都不再触发复查——介入解除后执行器会继续原计划，
不需要模型重新确认；这样既减少与低层推理抢 GPU，也避免模型在有界等待里反复否决。
车辆保持制动，停稳后以当前前视图、触发事件、任务状态和剩余技能请求 Qwen。复查的
`front_safety` 来自通过低层时效校验的前视障碍适配器结果，区分 `clear`、`caution`、
`blocked` 和 `unknown`，并附带原因和帧龄。过期或失败结果标为未知。模型返回严格的
`{"decision":"..."}`，可带一层外部代码围栏。

可通行状态允许 `continue`、`wait` 或 `abort`，其中 `continue` 继续经校验的既定任务，
仍需收到有效的低层安全推理。**`wait` 是有界建议**：保持制动等待场景变化，到期由
安全层仲裁。人工暂停及终态可确认，确认指令无法解除人工暂停。上下文没有变化时不重复发问，
按 `--feedback-reask-heartbeat-s`（默认 10 仿真秒）心跳重问；`--feedback-wait-budget-s`
默认 60 仿真秒，连续 4 次相同 `wait` 即可提前仲裁。超时与校验失败保持停车并判链路失败，
`--feedback-timeout-s` 默认 60 墙钟秒（真实 7B 单次复查实测 12–30 s，含首次视觉编码预热）。

等待预算到期（或连续相同 `wait` 达到阈值）后进入**安全层仲裁**：取最新有效低层推理，
要求 `front_safety == clear` 且近场（纵向 12 m、横向 3 m）无 BEV 目标；满足则放行并记
`review_released{release_reason:"safety_arbitration", front_safety, safety_observation_timestamp, waits}`，
否则记 `review_safety_blocked` 并继续等新观测，**不判任务失败**。BEV 不可用时降级为只认
`front_safety`，必须在事件里写 `bev_downgraded=true`。这套设计的不变量：模型永远不能解禁
（放行必须有一份决定之后的生效低层推理）；仲裁只在车辆已停稳、低层 `clear`、近场无目标时发生；
`abort` 仍有约束力；每次放行都记录「谁放行的」。安全层介入后的停车不会再让模型重新规划，
因为执行器本来就会继续未完成的计划。

反馈模式的初始规划和复查均在同一个独立 Qwen 进程的主线程运行，复用一份预热权重。
车辆停稳后先等正在运行的低层推理结束，再把 GPU 让给 Qwen。复查返回后恢复低层推理，
放行仍要求复查决定之后取得的有效结果。复查交界处的推理超时或过期单列
`review_hold_interference`，真实障碍、碰撞及适配器异常继续进入事件处理。
模型进程提前退出时最多重启一次，仍失败则保持停车并记录退出码。
诊断见当次 run 的 `qwen-worker.log`，其中有 PID、最后一次调用及 Python 故障日志（若可捕获）。

复查请求里的 `front_safety` 不再只是一个 `clear`：`object_class/distance/lateral`、
`in_corridor_targets`、`hazards/detections` 和一句话 `note`（例如「规则没有把任何目标
判在本车道内，且不要求制动」）一起给出规则对具体目标的结论；`mission-review-v4` 提示词
要求选 `wait` 时必须指名冲突目标并解释为什么与 `front_safety` 不同，并说明 `wait` 只是
有界建议。起因是真实试跑里模型对停在站边的车辆连续 17–30 次回答 `wait`，而安全层同时
给出 `clear`。
进站停留（`route_state == dwelling`）期间不冻结执行器；`mission_override` 返回的 STOP 动作
必须带上 `route_state/route_target/route_leg_index/route_dwell_left_s` 等字段。
2026-12-07 实测 sports-field 的 dwell 被记成 4.5 s、后续站 1.9 s：复查 hold 期间逐帧
`route_state` 为空，验收按帧统计 dwell 时整段漏掉；补上字段后同一用例不再报 dwell 不足。

加 `--feedback-bev` 为复查请求提供严格同帧的六路目标摘要，包含车体系位置、置信度、相机来源和帧龄。
默认只在停稳复查时取样，和 `--bev-readonly` 同开时在复查窗口暂停后台逐帧融合。异常、不同步或过期的结果
以不可用状态进入复查。BEV 为任务层提供观测，车辆控制仍经路线执行器和障碍保护合成。
复查专用运行时按车体直线距离只保留 30 m 内目标（`BevRuntime.max_range_m`，过滤数量写进
`timing_ms.range_filter`）：六路远景会给出「airplane 51 m、侧向 46 m」这类幻觉目标，
真实试跑里模型据此持续选择等待。自车包络内的检测（车体自身被检成目标）在复查侧另行剔除。

在原有校园运行参数基础上增加 `--mission-feedback --feedback-bev` 可验收该模式。使用
`--yolo-weights <本地权重路径>` 为前视和 BEV 提供同一份已下载权重，BEV 也可单独指定本地权重。
批量入口为 `run_validation_matrix.py --suite campus-feedback`，可加
`--case c01f_campus_min_feedback` 单独复测曾崩溃的两站用例。
给复查预留运行时长，并按场景声明预计的监督制动帧。检查 `missions.jsonl` 中的
`review_submitted`、`review_raw`、`review_decision` 和 `review_released`，
以及 `summary.json` 的 `mission.feedback.terminal_acknowledged`。
正常多站、占道、watchdog 故障和外部暂停分别核对触发、停车、决定及其执行效果。
判断真实 BEV 影响时使用相同前视、任务和事件，比较改变侧方观测后的模型原文和执行轨迹。
当前修订后的隔离、确认和放行链路通过纯 Python、Windows 子进程和 Qwen 消息构造测试。
先前的真实 CARLA／Qwen 复查未通过，本次修订的真实效果需重新验收。

## 2. 计划 schema

模型或 `--mission-file` 只能提供计划载荷：

```json
{"version": 1, "skills": [{"name": "go_forward", "distance_m": 100.0}]}
{"version": 1, "skills": [{"name": "stop"}]}
{"version": 1, "skills": [{"name": "stop_at_station", "station_id": "gate"}, {"name": "follow_route", "route_id": "campus_loop"}]}
```

`mission_id` 由运行器生成，`plan_id = <mission_id>-p1`，`revision=1`；载荷里出现这些身份字段
会按未知字段拒绝。

严格解析规则：

- 只允许去空白/BOM、去**整段**最外层代码围栏；围栏外的散文、多个围栏、JSON 前后多余内容拒绝。
- 拒绝重复键、`NaN/Infinity`、未知字段、未知技能、空技能、直线／路线混合多技能、布尔/字符串冒充距离。
- `go_forward`／`stop` 保持单技能；有序路线技能可串联，但只能引用运行器注入的 route/station ID，首版不隐式拼接跨路线进度。
- **`mission-parser-v2`（契约版本 2）的唯一例外**：恰好一个 `go_forward` 后紧跟一个冗余 `stop` 时，归一化为单个 `go_forward`，并记录 `normalization=redundant_terminal_stop_removed`。其他顺序、三段技能或带非法字段的组合仍拒绝。
- 原始模型文本继续写入 `plan_raw.raw_text`；`plan_parsed` 和实际执行计划另存规范化后的技能、`parser_version` 与 `normalization`，不以原文覆盖规范化证据。
- `distance_m` 必须是有限数值，默认 `[1.0, 200.0]`；越界拒绝，不截断。
- `stop` 不接受 `distance_m`；`version` 必须是整数 `1`。
- 规范化后比较技能和参数，不比较原始空格/键顺序；`100` 与 `100.0` 视为同一计划。

`MissionRequest` 只含任务、当前图、观测身份、任务进度/速度和允许技能；**不含**
`truth_distance_m`/`truth_in_corridor`/`truth_target`。Qwen prompt 也不含 YOLO/Track/BEV 结果，
因此第一版是「VLM 直接看图规划＋共享 YOLO 安全底座」，不是纯 VLM 端到端。

## 3. 状态机

| 状态 | 进入 | 离开/动作 |
|---|---|---|
| `WAITING_FOR_PLAN` | 新任务，尚无合法计划 | 保持 STOP；合法 go→`READY`；stop→`STOPPING`；解析失败→`REJECTED`；规划异常/超时→`FAILED` |
| `READY` | 计划合法，等待有效观测 | 障碍不阻断→`EXECUTING`；阻断→`BLOCKED`；暂停→`PAUSED`；中止→`ABORTED` |
| `EXECUTING` | 执行相对距离任务 | 到目标→`STOPPING`；底层 STOP→`BLOCKED`；暂停/中止 |
| `BLOCKED` | 障碍或安全状态阻止继续 | 目标不变；障碍持续解除达到 `obstacle_clear_hold_s`→`EXECUTING`，期间重新检出会重新计时 |
| `STOPPING` | 到目标、stop 技能或中止 | 持续 STOP；停稳保持满足→`SUCCEEDED` |
| `PAUSED` | 明确监督命令 | 保持 STOP；仅合法 `resume` 且安全条件满足才回原状态/`BLOCKED` |
| `SUCCEEDED/REJECTED/ABORTED/FAILED` | 终态 | 保持 STOP；新任务必须新 `mission_id` |

- 计划接受时锁存 `start_progress_m`，目标为 `p0 + distance`；`BLOCKED` 恢复后仍指向最初目标。
- 到目标只进入 `STOPPING`；`SUCCEEDED` 还要求速度 ≤ `MISSION_STANDSTILL_MPS` 并持续
  `MISSION_STANDSTILL_HOLD_S`。记录目标、停稳开始、成功时刻和超调。
- 停稳阈值、保持时间、距离上下界是**暂定工程值**，D／仿真冻结前只报告原始值，不宣称精确停在 100 m。
- 直道 `progress_m` 是前向投影，不是弯道弧长；回退时保持 STOP 并记录，不用回退值推进。
- 路线任务使用路线弧长投影，并在任务状态内另记 `driving/arriving/dwelling/done`、段号和 dwell 剩余。只有投影到末端且实际目标距离也在判定半径内才算到站；全部路线段完成后再经停稳保持进入 `SUCCEEDED`。车辆累计里程继续单独记录。
- 路线末段允许速度额外扣除 `speed × route_control_latency_s` 的延迟行驶余量；运行器将其设为 `max_observation_age_s`，并写入任务配置和逐帧字段。到达半径不变，停稳后冲线超界仍失败。

## 4. 控制合成

`compose_actions(mission_action, obstacle_action, state)`：

1. 任务状态不允许前进，或任一输入 `STOP` → `throttle=0, brake=1, intent=STOP`。
2. 否则 `brake=max(mission.brake, obstacle.brake)`；有制动则 `throttle=0`。
3. 无制动时 `throttle=min(mission.throttle, obstacle.throttle)`。
4. 非路线任务双方 `steer` 仍必须为 0。路线任务由 Pure Pursuit 跟随器独占转向权威，障碍 STOP 和任务制动保留其方向；障碍侧再提供非零转向时记 `unsupported_steer` 并 STOP，不做隐式转向平均。
5. 保留障碍适配器 `Action.meta`（YOLO 感知字段），并附加任务诊断字段。

`MissionRule` 用剩余距离限制目标速度：

```text
remaining <= 0            → STOP
desired = min(cruise, max(creep, sqrt(2 * decel * remaining)))
throttle/brake = 速度误差比例控制（有上限）
```

## 5. 记录

新增懒创建的 `missions.jsonl`，事件包括：

```text
plan_submitted / plan_raw / plan_parsed / plan_rejected / plan_accepted /
plan_latched / state_transition / standstill_detected / run_timeout / summary /
plan_timeout / plan_late_discarded / plan_worker_left_running / route_leg_finished
```

每条带 `mission_id`、`plan_id`，计划接受时带原始文本、解析后计划、模型/提示词/来源图像身份、
延迟与观测年龄。`frames.jsonl` 新增逐帧：

```text
mission_id / plan_id / plan_revision / parser_version / normalization / mission_state / mission_progress_m /
mission_remaining_m / mission_target_m / mission_stop_reason /
mission_action_intent / obstacle_action_intent / composition / unsupported_steer /
route_state / route_target / route_leg_index / route_dwell_left_s /
trajectory_config_version / follower_config_version / lateral_m / heading_error_deg /
target_speed_mps / skill_route_id / skill_station_id / steer_authority
```

任务计划图同步保存到 `mission_images/<mission_id>_preplan.png`；它不是底层 YOLO 推理输入图，
两者不能混用。`summary.json` 保留底层 `frames/vla_calls/watchdog_frames/...`，另加 `mission`
块；保护介入仍按 `action_source` 单独统计，不混入任务停车。

任务停车归因至少区分：`task_requested_stop`、`goal_reached`、`obstacle_stop`、
`external_pause`、`external_abort`、`plan_rejected`、规划/运行超时。`protection_stop`
由现有 `action_source=watchdog/stale_observation/adapter_error` 单独计数，任务状态不伪造。

### 路线进站只读诊断

`summary.json` 的 `mission` 块新增 `route_approach`，`missions.jsonl` 的每条
`route_leg_finished` 也带该段的 `approach`；`route_skill_error` 的 `state_transition`
额外带出事那一段的 `approach`。字段全部是被动采样，**不参与动作决策**：

```text
target / stop_radius_m / control_latency_s / samples / finished /
approach_start_s / approach_end_s / first_goal_distance_m / min_goal_distance_m /
speed_at_mark_mps / required_decel_at_mark_mps2 /
max_decel_mps2 / p90_decel_mps2 / mean_decel_mps2 /
brake_onset_speed_mps / brake_latency_s /
stop_speed_mps / stop_goal_distance_m / stop_remaining_m / stop_short_m
```

- `speed_at_mark_mps`：车到目标点欧氏距离**第一次**跨过 40/30/20/15/12/10/8/6/5/4/3/2/1 m 时的速度；
- `required_decel_at_mark_mps2`：按 `v² / (2·(d − 半径))` 反算「在这个标记处要停进半径所需减速度」，
  可直接和生成器的 `max_decel_mps2`、任务规则的 `decel_mps2` 对照；
- `brake_latency_s`：`brake ≥ 0.5` 起，到速度下降超过 0.5 m/s 的时间，用来核对
  `route_control_latency_s` 这个预算是否和实车相符；
- `stop_short_m = stop_goal_distance_m − stop_radius_m`，为正表示**停稳时仍在半径外**。

用途只有一个：判断「冲过站点」到底是进站速度太高／制动余量不足，还是投影口径问题。
诊断字段不改变任何阈值或断言。

记录/评估注意：

- `run_eval.py` 的 `completed` 仍按场景 `route_length_m` 判断，**不能代表任务成功**；任务结果看
  `summary.json` 的 `mission` 块和 `missions.jsonl`。
- `replay_decisions.py` 目前只重建注册表里的适配器；`adapter=mission_agent` 的 run 还不能直接
  重放，任务层重放需要同时加载计划和任务记录，属于后续工作。
- 执行器在 `AgentLoop` 工作线程更新，相对实际应用动作可能有一帧滞后；`frames.jsonl` 同时保留
  `action_source` 和 `mission_state`，不能只看其中一列判断归因。

## 6. 运行

结构化对照：

```powershell
python scripts/run_mission.py --scenario mission_free_100 `
  --adapter yolo_rule --planner json `
  --mission-file missions/go_forward_100.json `
  --record-inference-images
```

路线／多站任务（仓内 `synthetic_*` 文件只验证 schema／FakeEnv，不是真实 CARLA 路线）：

```powershell
python scripts/run_mission.py --scenario mission_free_100 `
  --adapter yolo_rule --planner json `
  --mission-file missions/route_stations_demo.json `
  --routes missions/synthetic_routes.json `
  --stations missions/synthetic_stations.json
```

真实路线需另提供由 CARLA 路线采样导出的版本化库；`--require-verified-stations` 会拒绝 `verified=false` 站点。运行前校验库与 ID，预规划及执行失败时保持 STOP。`meta.json` 记录库版本、文件 SHA-256、生成器／跟随器配置和实际执行 ID。

实时 Qwen：

```powershell
python scripts/run_mission.py --scenario mission_free_100 `
  --adapter yolo_rule --planner qwen `
  --instruction "沿当前直道前进100米，最后停稳" `
  --record-inference-images
```

- `--planner json` 必须给 `--mission-file`；文件不存在启动前退出 2。
- `--planner qwen` 必须给 `--instruction`；缺 `torch/transformers/qwen-vl-utils` 启动前退出 2，
  提示安装 [`requirements-qwen.txt`](../requirements-qwen.txt)，不静默换 JSON。
- 校园验收另有三项：`--campus-accept`（地图必须是 `undergarden_real`、车辆必须是校巴、
  规划器必须是 qwen、不得带 `--mission-file`，不满足启动后退出 3）、`--required-plan`
  （模型计划与本次要求的路线／站点顺序不一致时保持停车并判 `plan_not_required`）、
  `--follow`（窗口第三人称跟随，录屏用）。完整口径、断言与证据流程见
  [`campus-acceptance.md`](campus-acceptance.md)。
- 规划前先以 STOP 采集前视图并写 `action_source=mission_preplan_hold`；默认一帧，
  `--plan-history-frames 2..4` 时逐帧采集严格递增的观测 ID／时刻并保存全部依据图。
  规划超时/异常后车辆保持 STOP 跑 `--hold-s` 秒，留下「没有移动」的证据。
- `AgentLoop` 用 `initial_action=STOP` 起步；结束条件用执行器终态，不用 `runtime.completed`。
- `--pause-at-m`/`--resume-after-s` 是受控测试钩子（`source=supervisor_cli`），用于 P1-M06。
- **暂停/中止不是只改状态标签**：`AgentLoop` 的 `control_override` 在每次实际 tick 前和采用异步
  结果前检查；只要执行器不在 `EXECUTING`，就强制 `throttle=0/brake=1`，`action_source` 记为
  `mission_supervisor`。暂停／中止使旧在飞结果失效，**包括已经完成但尚未采用的结果**；
  恢复后首个可前进推理必须来自恢复后的新观测。READY/BLOCKED/STOPPING 保留执行器反馈，
  但覆盖期间的推理记 `action_will_apply=false`，不计入实际采用的 `vla_calls`。
  若同一结果**既已超时又被覆盖丢弃**，事件记 `discarded_supervisor`、**不计入 `late_results_discarded`**：
  两者都不执行，差别只在计数归属；超时本身仍按实际完成时刻裁决（见 `docs/decision-foundation.md` §4）。
- 规划超时后的 worker 仍可能未结束；summary 的 `plan_worker` 记录
  `timed_out/done/late_recorded/left_running/late_grace_s`。失败 STOP 保持后，运行器按
  `--plan-late-grace-s`（暂定默认 1 秒）做**有界收尾**，只等待并记录 `plan_late_discarded`，
  不执行迟到计划；仍未结束时明确写 `plan_worker_left_running`。当前仍是 Python 线程，
  `os._exit` 只是 CLI 兜底，**不是进程隔离或生命周期管理**。

Qwen 注意：当前 `mission-prompt-v6` 明确非路线计划只能有一项技能，`go_forward` 已包含到目标后的减速、停车与停稳确认，不得在它后面再追加 `stop`；多站接驳只输出有序 `stop_at_station`，不额外添加 `follow_route`。默认 `max_new_tokens=512`，避免四站计划在 128 token 处截断；schema 仍严格校验，不做 JSON 修补或放宽解析。
权重在首次 `plan()` 时加载（可能包含下载），会计入 `--max-plan-s`；建议先在目标机器预热
缓存，否则首次运行可能按规划超时处理并保持停车。模型不可用、显存不足或输出异常都不会触发
JSON 回退，必须另起 `--planner json` run 并单独标记。

云端已验证组合（2026-12-01，`C_云环境事实表`）：Python 3.11.18、torch 2.15.0+cu132、
torchvision 0.29.2、transformers 5.24.1、qwen-vl-utils 0.0.14。仓内 `requirements-qwen.txt`
仍保留范围以兼容不同 CUDA；完整 `pip freeze` 以云侧 `env_freeze.txt` 为准，复制进仓前不把
部分版本写成完整 lock。每次 Qwen plan 的 `plan_raw` 记录实际 `model_commit_hash` 和运行时版本。

场景：

| 场景 | 用途 |
|---|---|
| `mission_free_100` | 静止起步、空路、100 m 任务 |
| `mission_blocked_40` | 前方 40 m 持续占道；验证障碍优先与视觉反事实 |

完整真实验收矩阵（M04 为成对两例，因此共 9 次运行）：

```powershell
python scripts/run_validation_matrix.py --suite agent-full `
  --town Town10HD_Opt --record-inference-images `
  --model Qwen/Qwen2.5-VL-7B-Instruct
```

M01／M02／M06／M07 要求任务成功且无碰撞，并核对实际计划；M03 要求保持 `BLOCKED` 且不碰撞，
不能把持续占道导致的超时写成任务成功；M04 要求空路计划为 `go_forward(100)`、占道计划为 `stop`，
两例都正确才算反事实配对通过；M05 用 1 ms 规划时限强制真实规划器超时，要求 `FAILED`、
`plan_error=plan_timeout` 且零位移；M08 保留行人场景完成或超时结果，但要求无碰撞且有实际推理记录。
`--suite agent` 仍是 M01／M06 快速 JSON smoke，`--suite qwen` 仍是 M02 单项，二者都不代表完整矩阵。
矩阵的 `--max-plan-s` 可给普通 Qwen 用例指定包含首次模型加载的墙钟上限。M05 始终使用 1 ms。
批次开始及每例结束时都会写 `manifest.json`，其中 `status` 和 `active_case` 可区分完整结果与中断记录。
M04 的 `visual_counterfactual` 单列模型计划和安全终态。对于占道，`BLOCKED` 且以 `obstacle_stop` 零碰撞停车属于安全通过，视觉计划仍按预期的 `stop` 严格判定。

## 7. 离线评估

```powershell
python scripts/eval_mission_plans.py --cases missions/eval_cases_static_smoke.jsonl `
  --planner static --strict
python scripts/eval_mission_plans.py --cases <cases.jsonl> --planner qwen --out result.json --require-visual
```

用例 JSONL 字段：`case_id / pair_id / image / instruction / expect / plan_text`。`static` 模式
只比较已保存的 `plan_text`；`qwen` 模式才加载模型。

配对规则：

- `ok=true` 要求恰好两个成员、两个不同 `case_id`、相同 `instruction`、两个计划都正确；
- 成员带图时 `kind=visual`，按解码后的形状、类型和像素计算 SHA-256；两张图都存在且内容不同，
  才 `visual_input_ok=true`。只有一个成员带图时 `kind=visual_incomplete`，没有图时 `kind=structural`；
- `visual_ok=true` 还要求 `evidence_mode=qwen_live`，且每个成员都有 `planner_type=qwen`、模型 ID
  和本次模型原文；模型 revision／commit hash／prompt version 随单例输出保存。`qwen_live` 只表示
  本次实际调用模型，不表示 CARLA 在线闭环；
- 静态预填计划即使有不同图片，也只能得到 `visual_input_ok`，不能得到模型视觉 `visual_ok`。
  `summary` 分列 `pairs_ok / visual_pairs / visual_input_pairs_ok / visual_pairs_ok`；
- `--strict` 检查单例计划、结构配对及已提供图像的配对有效性；`--require-visual` 隐含 strict，
  还要求至少一个配对且所有配对都有真实 Qwen 视觉证据。原始无图 static smoke 可用 `--strict`，
  但不能通过 `--require-visual`。真实 V01/V02 占道反事实图像仍需 CARLA 采集，本轮尚未形成该配对结果。

### 同模型单图／多图对照

用例可另带 `input_mode`、`comparison_id`、`motion_label` 和 `history`：

```json
{"case_id":"approach_multi","comparison_id":"approach-1","motion_label":"approaching","input_mode":"history","instruction":"判断运动并规划","expect":{"version":1,"skills":[{"name":"stop"}]},"history":[{"image":"f0.png","observation_id":"o0","timestamp":10.0},{"image":"f1.png","observation_id":"o1","timestamp":10.05}]}
```

- `history` 为 2–4 帧，经 `ObservationHistory` 校验时间严格递增；Qwen 实际收到 oldest→newest 图像和相对时间，`input_metadata` 记录图像数、ID、时刻和顺序。
- 同一 `comparison_id` 必须恰好包含 single／history 两个成员，当前图像指纹、任务和期望一致；历史帧内容不得重复。
- `model_input_ok` 要求实际返回的输入元数据与请求一致；静态预填文本只能得到 `structural_ok`，不能得到真实模型对照证据。
- 结果分列双方计划、延迟、显存、`history_plan_win／single_plan_win／both_plan_ok`。`--require-dynamic` 要求真实 Qwen 输入证据与动态标签齐全，**不要求多图必须胜出**，负收益同样保留。
- 2026-12-05 已完成真实 Town10 单图／四图离线输入对照，双方计划相同且输入元数据有效；该序列无动态障碍，因此仍没有动态收益结论。2026-12-07 的在线多图开关只负责规划前一次性采集，不是模型反馈重规划，且尚未经过真实延迟／资源验收。

## 8. 验证边界

真实 CARLA 规划会在制动中等待晚于场景布置的前视图。计划事件记录相机帧号和实际采集时刻，便于核对空路与占道两次推理的输入。

本地已完成：

- schema/解析/校验、状态机、任务速度约束、保守合成、AgentLoop 反馈增量、Recorder 任务记录、
  JSON 规划器、FakeEnv 端到端、Qwen prompt/依赖边界、暂停/中止 override、规划迟到结果和
  反事实配对完整性，以及路线计划→执行器→适配器→实际动作的多站平面 FakeEnv 端到端测试。
- `PYTHONUTF8=1 python -m pytest -q`：**429 passed**；覆盖校园验收层、六路历史／录制、
  只读 BEV、在线前视历史与相对轨迹预测。上述新增接线仍需真实 CARLA／Qwen 复测。
- 2026-12-05 已实际加载 Qwen 并完成上述语言／单图／多图离线对照；未运行 CARLA、未产生真实 100 m 或占道视觉反事实结果。`mission-parser-v2` 的同输入复测为 **5/5 计划正确**，精确冗余归一化与回归用例均有本地和云端证据，公共契约审查仍待完成。

仍需云端/GPU 或组内确认：

- M04 占道的 Qwen 原始计划仍错误；保持严格失败，不通过修改断言或把安全层拦停冒充模型判断通过。
- 本次 BEV 写盘背压与 route 延迟制动需在同一场景真实复测；校园 LG600 的 YOLO／Qwen 直道已跑通，但校园路线和 verified 站点仍未验收。
- D 的停稳/超调/误停/保护介入口径；B＋C 的 Qwen、schema 与反事实样本冻结。
- 公共字段审查；真实动态单图／四图仅两组且各胜一次。在线多图与只读 BEV 已有代码接线，但模型反馈重规划仍未接入；真实六路指标、在线多图延迟／资源和写盘限制仍需实测。
- 路线／车站已接 schema、执行器、CLI、记录和 dwell 后起步；真实 Town10 试跑已暴露 stale 与末段冲线问题，当前修复只有离线证据，真实弯道、停准、多站路线和校园 verified 站点仍待验收。

## 9. 公共契约增量

| 增量 | 兼容性 |
|---|---|
| `Observation.extra["route_progress_m"]` | 只加字典键；旧适配器忽略，`Observation` dataclass 不变 |
| `AgentLoop(initial_action=..., control_override=...)` | 可选参数；默认 `None` 保持旧行为；override 可返回 `ControlOverride(..., discard_inference=...)` |
| `mission_supervisor` action source / `supervisor_frames` | 任务层暂停/中止强制制动；与 `watchdog` 分开统计 |
| `Recorder.write_mission()` / `save_mission_image()` / 新帧字段 | 懒创建，旧 run 产物不变 |
| `PlannerOutput.model_commit_hash/runtime_versions` | 可选字段；实际模型身份可追溯 |
| `campus_vla/mission/*` | 新包；不改注册表和 `mock/yolo_rule/yolo_temporal_rule` |
| `requirements-qwen.txt` | 独立可选环境，不进入基础安装 |

`MissionAdapter` 实现现有 `VLAAdapter`，包住一个障碍适配器；因此
[`decision-foundation.md`](decision-foundation.md) 的 hold-last/watchdog/记录语义和
[`vla-contract.md`](vla-contract.md) 的适配器契约都不需要改写。
