# 决策公共底座：记录、watchdog 与决策重放（Draft）

**状态：本地实现提案，待 B／仿真侧／D 审查；未表示公共契约已经团队批准。**  
**验证边界：纯 Python 故障注入与离线 CLI 重放已覆盖；真实 CARLA 联调结果必须另行记录。**

## 1. 范围与兼容策略

本提案为后续多帧、VLM／VLA 和自车轨迹提供共同底座：

1. `perception/measurement.py` 提供检测框的共享纯测量入口，分别保存原始几何值和裁切后的控制采用值。
2. `Recorder` 增加推理生命周期、事件和来源观测身份，保留旧 `frames.jsonl` 字段。
3. `AgentLoop` 增加推理超时、来源观测过期、异常与非法动作保护，迟到结果不得恢复旧动作。
4. `scripts/replay_decisions.py` 读取历史推理输入并重新执行适配器，不连接 CARLA、不重新模拟物理。

`Observation / Action / VLAAdapter` 的公共形状不变。现有适配器仍实现 `name / reset / act`；`rule_yolo` 默认控制公式和阈值不变，只修复 `reset()` 未清除危险距离与丢失次数的问题。

任务层增量（可选、默认关闭）：

- `Observation.extra["route_progress_m"]`：仿真定位反馈，不是障碍物真值；
- `AgentLoop(initial_action=...)`：首帧前显式动作；
- `AgentLoop(control_override=...)`：每个控制帧和采用异步结果前调用，返回
  `ControlOverride(action, action_source, reason, discard_inference)` 时强制覆盖旧动作；
  `discard_inference=True` 用于暂停/中止，已完成但尚未采用的旧结果同样失效，恢复后必须等待新观测；
  `False` 用于仍需反馈推进的 READY/BLOCKED/STOPPING，反馈可保留但动作仍被覆盖，
  `action_will_apply=false`，不计入实际采用的 `vla_calls`；
- `Recorder.write_mission() / save_mission_image()` 与 `missions.jsonl` 增量，见 §3。

`replay_decisions.py` 仍只重建注册表里的适配器；`mission_agent` run 的任务计划、来源观测和
状态反馈重放尚未实现，不能宣称“决策重放全部复用”。

## 2. 共享测量语义

`DetectionMeasurement` 的主要字段：

| 字段 | 含义 |
| --- | --- |
| `raw_distance_m / raw_lateral_m` | 直接由检测框底边和相机模型得到的原始几何估计 |
| `distance_m / lateral_m` | 规则控制采用值；裁切大框可能使用保护距离 |
| `in_corridor` | 按控制采用横向位置判断是否在行驶走廊 |
| `clipped` | 是否应用底边裁切保护 |
| `invalid_reason` | 几何无效原因；无效坐标保持 `None`，不填 0 |

`from_dict` 校验必需字段（`class_id / class_name / confidence / bbox`）和坐标的有限性：
缺字段或非法值抛 `ValueError`，不静默变成全 0 的检测框——重放跑出一串「看起来成功但
语义错」的动作，比直接失败更糟。

B 需要审查 Detection 类别、框、接地点和测量等价性。后续多帧与 BEV 必须复用此入口，不能复制另一套几何公式。

## 3. 记录契约 v1

每次运行新增：

```text
runs/<run_id>/
  meta.json
  frames.jsonl
  inferences.jsonl
  events.jsonl
  images/                 # 旧抽样展示图，仍为 JPEG
  inference_images/       # 可选：每次实际推理输入，无损 PNG
  mission_images/         # 可选：任务计划所依据的当前图（VLM/Qwen）
  missions.jsonl          # 可选：任务计划、校验、状态迁移与总结（懒创建）
  summary.json
```

### `frames.jsonl`

旧真值、感知摘要和动作字段保持。新增：

- `inference_id / observation_id / observation_timestamp`：实际动作的来源；
- `observation_age_ms`：下达该动作时的来源观测年龄；
- `action_source`：`initial / inference / watchdog / adapter_error / stale_observation / mission_supervisor`；
  `mission_supervisor` 是任务层暂停/中止/非执行状态的强制制动，不是感知结果；
- `watchdog_reason`：超时、异常或过期原因；
- `selected_track_id / selection_source / near_jump_rejected / time_rewound`：逐帧 Track 选择来源；
- `selected_track_confirmed`（当前连续命中是否达标）与 `selected_track_established`
  （累计命中是否达标过）：两者的区分见 §6；
- `selected_track_time_since_seen_s / selected_track_lifetime_s`：距上次观测 vs Track 寿命；
- `near_recheck / near_recheck_track_id / near_loss_guard / near_loss_guard_track_ids /
  stop_suppressed_unconfirmed / history_length`；
- `tracks`：**逐帧 Track 时间线摘要**（ID、类别、是否本帧观测、确认状态、滤波距离／横向、
  距上次观测、命中／丢失）。完整历史与逐条测量仍只在 `inferences.jsonl`，不重复进逐帧流；
- `mission_id / plan_id / plan_revision / mission_state / mission_progress_m /
  mission_remaining_m / mission_target_m / mission_stop_reason / mission_action_intent /
  obstacle_action_intent / composition / unsupported_steer`：任务层增量；旧 run 没有这些键时为
  `None`，任务重放尚未支持。

`action_source` 缺失时按普通感知帧处理，旧日志因此保持可读。

### `meta.json` 与运行目录

- `run_id` 只精确到秒，同级目录已存在时改用 `<run_id>_2`、`_3`……并写
  `requested_run_id`、`run_id_renamed=true`；**不再向旧 run 追加**（同一 `frames.jsonl`
  里混两段日志会让重放和评估都无法分辨来源）。
- `image_writer.mode=async_thread_backpressure`、`max_pending_images`：图像由单写线程落盘。
  队列满时默认**等待并记录 backpressure 次数／耗时**，已提交图像不因慢盘静默丢失。
  只有调用方显式给出等待超时才允许丢图；`close()` 对丢图、写盘错误或收尾不完整写入
  `image_writer_summary` 事件，`run_demo.py` 把统计写进 `summary.json.image_writer`。
- 三条 JSONL 每 1 s 墙钟刷盘，`close()` 再强制 flush；异常退出最多丢 1 s 日志。

### `inferences.jsonl`

同一 `inference_id` 先出现 `submitted`，随后可能出现：

| 事件 | 含义 |
| --- | --- |
| `completed` | 新鲜且合法；未被控制覆盖时 `action_will_apply=true`，覆盖期间仅保留反馈并为 `false` |
| `error` | 适配器异常、返回类型错误或动作含 NaN／无穷；采用安全 STOP |
| `discarded_stale` | 来源观测过旧，动作被丢弃 |
| `discarded_late` | 已超时推理的迟到结果，只记录、不执行 |
| `discarded_supervisor` | 暂停/中止/非执行状态下返回的旧结果，只记录、不执行 |

`submitted` 保存观测时刻、速度、指令、完整 `extra` 和可选输入图像引用。结果记录保存原始动作、校验后动作及完整 `Action.meta`、异常、推理耗时、往返耗时、观测年龄和 `action_will_apply`。

### `events.jsonl`

记录 `inference_timeout`、`stale_action_expired`、`late_inference_discarded` 和
`run_finished_with_inference`。任务 run 另记 `inference_overridden`、
`supervisor_inference_discarded` 和 `control_override_error`。所有记录带 `run_id`；推理和事件带墙钟，用于故障分析，
观测对齐仍使用仿真时刻。沿用动作每次从 `inference` 转为过期 STOP 时记一次
`stale_action_expired`，运行摘要另记 `stale_action_expiries`。

`meta.json` 增加 `decision_schema_version=1`、适配器类／配置、代码 commit／dirty、Python 版本、超时与观测有效期配置。适配器配置取自 `describe()`，必须覆盖所有会改变决策的构造参数；缺参数时重放无法判断是否同配置。`code_dirty=true` 时，commit 不能单独作为完整复现依据。任务 run 另写 `mission_config`（规则、停稳阈值/保持时长、距离上下界、计划观测有效期、规划超时与迟到收尾窗口），并在 `missions.jsonl` 记录计划原文、校验后计划、状态迁移、迟到结果与 worker 生命周期。

## 4. watchdog 语义

默认参数由 `run_demo.py` 暴露：

- `--max-inference-s 5.0`：在飞推理的单调墙钟超时；
- `--max-observation-age-s 1.0`：实际应用动作及推理完成时允许的来源观测年龄，单位为仿真秒。

处理顺序：

1. 时限按**实际完成时刻**裁决，不是“tick 时看 `future` 有没有完成”：推理在两次 tick
   之间跨过时限才返回的，同样算超时；从下一个控制帧起应用 `brake=1.0 / STOP`，超时事件只记录一次。
2. **每个控制帧都检查当前沿用动作的来源年龄**，不是只等推理返回才检查；过期后立即转为
   安全 STOP，记录 `stale_action_expired`，旧油门不能在观测有效期之后继续保持。
3. 超时线程可能仍在运行；不假装强杀线程，也不再接受其结果。
4. 迟到线程结束后记录 `discarded_late`，随后才能提交新的推理。
5. 只有新的有效观测和有效推理才可恢复控制；异常、非法动作和过期结果均不能授权继续行驶。

**裁决实现（`85284c9`）**：主循环在 tick 顶部比较「实际完成时刻 − 提交时刻」与 `max_inference_s`；`future` 已完成时取 `InferenceResult.ended_monotonic`，未完成时取当前时刻。因此

- 「在 tick 间隙完成、但按完成时刻已超时」的结果不会被采用，也不会漏记超时；
- 超时动作与上下文统一由 `_timeout_action()` 产生，同一推理只记一次超时事件，避免顶部判定与收尾判定各记一次。

若上层另设控制覆盖（例如任务层暂停／中止先丢弃该结果），则按上层的丢弃事件记录——两者都不执行，差别只在计数归属，见任务层的 `docs/mission-agent.md`（PR #16 引入）。

**限制：**Python 线程无法安全强制终止。主循环使用 `shutdown(wait=False)` 避免收尾主动等待，但解释器退出仍可能受未结束工作线程影响；长期挂死的模型进程需要更高层进程隔离，这不包含在本 Draft 内。

阈值是可审查的工程默认值，不是实测得到的全模型统一标准。VLM／VLA 接入前必须按模型延迟与场景重新冻结，并保留保护介入指标（见 §4.1）。

### 4.1 保护介入的评估口径

保护层（`watchdog` / `stale_observation` / `adapter_error`）同样输出 `brake=1.0`，
但它的制动**不是感知对危险的响应**。`metrics.compute_metrics(protection_policy=...)`
提供两种口径：

| 口径 | 停车间隔／误停／制动响应 | 用途 |
| --- | --- | --- |
| `exclude`（默认） | 剔除保护帧，另在 `protection_*` 字段单列 | 模型延迟上升到 0.3–3 s 后，保护介入率变化不会把 `stopping_clearance_m`、`false_stop_count` 一起带偏 |
| `count` | 与旧口径一致，保护帧算普通制动 | 仅用于与既有结论对照 |

新增指标：`protection_frame_count / protection_frame_ratio / protection_stop_count /
protection_ms / protection_action_sources`、`observation_age_ms_mean|max`、
`hazard_stop_episode_count`、`unconfirmed_stop_frames`（单帧闪现授权的满刹帧数）。
`stop_episode_count` 仍是原始停车段数，不随口径变化。

`mission_supervisor` 是任务层的暂停/中止强制制动，**不属于** `protection_*`；任务 run 单独
统计 `supervisor_frames / supervisor_discards`，避免把任务安全回退混成模型延迟保护。

**这是工程默认值，最终口径需 D 确认**：剔除、单列还是加权，属于评估定义而非实现细节。

一个刻意的副作用：如果一次运行里所有停车都由保护层触发，`stopping_clearance_m` 会是
`null`（本来就没有「遇障停车」），对应场景期望会 FAIL。这是如实报告，不是回归；
需要旧口径时用 `--protection-policy count` 复算。

## 5. 决策重放

采集时必须显式保存每次实际推理输入：

```bash
python scripts/run_demo.py --scenario straight_static --adapter yolo_rule \
  --record-inference-images
python scripts/replay_decisions.py runs/<run_id>
```

可用 `--adapter <name>` 重跑另一策略，用 `--output <dir>` 指定产物目录。输出：

- `actions.jsonl`：每个来源推理的新动作、异常、原动作与是否一致；
- `summary.json`：`status`（`completed` / `failed`）、输入数、可比较数、一致数、源码版本、
  源／重放适配器配置和 `physical_simulation=false`。
- `source_config_verified`：`true` 表示源记录配置与本次实际适配器 `describe()` 一致；`false`
  表示不一致，此时动作一致率不能解释为同配置复现；`null` 表示旧日志没有配置记录。仅比较
  默认构造参数不会被视为已验证同配置，配置不一致时 CLI 会额外打印警告。

中途异常时**先写 `status=failed` 的 `summary.json`**（含 `error` 与已处理条数），
把半截产物改名为 `actions.partial.jsonl` 后重新抛出。没有 `status` 的旧 summary 视为
`completed`。`replay_temporal.py` 采用同一约定。

重放只回答“这些旧输入下，策略会输出什么”。它不产生新动作的物理轨迹；碰撞、完成时间、停车间距和随机交通表现必须重跑 CARLA。旧 `frames.jsonl` 或每 5 帧抽样图不足以恢复每次推理，缺失无损输入时工具会拒绝重放。

## 6. 多帧时序复用边界

- `temporal/tracking.py`：多目标关联、短窗中位数、按仿真时间的丢失／过期与 Track 快照；观测时间回退视为新 run，`needs_reset()` 判定后由规则层重置，不再逐帧抛错。
- `temporal/rule.py`：消费共享测量的纯时序规则；近场丢失保守保持，明确离廊观测可解除旧危险；单帧距离跳变超过 `max_step_m` 时退回短窗滤波值，连续两帧变近才采信，避免单帧误检直接触发满刹。
- `vla/rule_temporal.py`：独立 `yolo_temporal_rule`，默认单帧基线不变。
- `temporal/history.py`：工作包 B 的有界观测历史。`yolo_temporal_rule` 已实际消费它
  （维护 + 记录 `history_length`／ID／相对时间），但**决策仍是单帧的**；多图推理要由
  具体模型适配器显式读取 `last_batch`，尚未有模型接入。

### 6.1 关联门限：位置硬上限

关联原来只有「位置差在 `max_gate_m` 内，**或** IoU ≥ `min_iou`」，等于 IoU 高就无视位置：
实测位置差 18 m、`max_gate_m=1.0` 仍被合并成一个 Track，短窗中位数随即被两个目标污染。

现在位置差有硬上限 `max_gate_m + association_speed_cap_mps × Δt`（默认 15 m/s，随两次
观测的时间间隔放大，因此稀疏观测／长间隔不会误伤）。超限一律新建 Track，IoU 不能再越过它。
这条改动会改变 A 组对照语义：旧日志里的 Track ID 与滤波值无法与新配置逐帧等价，
`replay_temporal.py` 的 `source_config_verified` 会把老 run 判为 `false`（参数不一致）。

### 6.2 确认门控：`confirmed` 与 `established`

`min_consecutive_hits=2` 之前只影响一个没人消费的 `confirmed` 字段。现在区分两个状态：

| 字段 | 语义 | 用途 |
| --- | --- | --- |
| `confirmed` | **当前**连续命中是否 ≥ 门限；丢一帧即归零 | 诊断／逐帧记录 |
| `established` | **累计**命中是否曾 ≥ 门限；丢失后仍成立 | 授权保持与满刹 |

- 未 `established` 的目标（单帧闪现）**不允许授权满刹**（`require_confirmed_for_stop`，
  默认开）：只给 `max_brake` 的重刹，50 ms 后仍被检出即确认并正常 STOP。
  关掉该开关可回到旧行为，用于测量「确认门控」的延迟代价。
- 未 `established` 的 Track 丢失后**不再进入近场保持**：否则一个幽灵框就能锁住整个
  近场制动窗口（这是位置硬上限修好后才暴露出来的新失败模式）。
- 这条与「单帧跳变退回滤波值」同一口径：连续两帧才采信，代价最多一帧延迟。

### 6.3 近场丢失的低速复查出口

原实现把近场丢失目标钳到 1.2 m 并最多保持 10 s，没有出口——校园线路上一次误判等于僵死
10 秒。现在：丢失持续 `near_recheck_s`（默认 4 s）且车已停稳（速度 ≤ `hold_speed_mps`）后，
放开 1.2 m 钳制，改用 `near_recheck_speed_mps`（默认 1 m/s）的低速巡行重新观测。
复查状态按 Track 锁存（重新观测到该目标即撤销），只依赖仿真时间与当前速度，因此结构化
重放可复现。

**Track 到期不是目标已经离开的证据。**已建立确认的近场目标一旦进入丢失保持，就同时留下
`near_loss_guard`；即使 Track 到期删除，或出现无关新目标，也不能恢复正常巡航，而是锁存
安全 STOP。只有原 Track 被重新观测到且已离廊／离开近场，或显式 reset，才解除保护。低速
复查只给重新观测的机会，不授权无限制前移，更不承诺解决物理盲区。它仍可能因持续无有效
复观而保守停住并造成场景超时，必须经真实 CARLA 验证，不能宣称已经解决行人 87/120 m 问题。

### 6.4 参数与重放校验

`describe()` 记录：`corridor_half_width_m`、`filter_window`、`max_gate_m`、`far_missing_s`、
`near_missing_s`、`near_field_distance_m`、`max_step_m`、`association_speed_cap_mps`、
`min_consecutive_hits`、`require_confirmed_for_stop`、`near_recheck_s`、
`near_recheck_speed_mps`（外加 `max_missing_s`、`history_observations`）。关联参数直接读
tracker 实例，注入自定义 tracker 时 meta 记录的是实际生效值。

含测量快照的记录可直接重放：

```bash
python scripts/replay_temporal.py runs/<run_id>
```

该入口输出 Track／规则动作及原动作对照，标记 `input_mode=structured_measurements`、
`physical_simulation=false`，并在 `config` 记录本次完整时序参数。`source_config_verified`
对照源 run 的 `adapter_config.temporal`：`true` 为同配置，`false` 为参数不一致（此时对比结论无效），
`null` 为源 run 未记录参数（旧日志）。它不需要图片或模型权重，但旧日志没有 `measurements` 时不能使用。
`DetectionMeasurement.from_dict` 现在校验必需字段与数值有限性，缺 `bbox` 之类字段会直接报错，
不会静默变成全 0 的检测框。
跳过的缺 `measurements` 样本会破坏 Track 时间连续性，`skipped_missing_measurements > 0` 时重放不等价于原运行。
当前只有离线确定性证据；真实单帧／时序闭环指标留到统一 CARLA 联调窗口。通用历史缓存也
不等于完成 VLM／VLA 单图／多图实验，后者仍待模型选型和云端实测。

### 6.5 已知限制：控制器分辨力（会决定 A 组结论）

三档控制器在刹车区内很快饱和：4 m/s 时 5 m、8 m、10 m、12 m 的油门／刹车完全相同
（`0.0 / 0.6`），只有跨越 2.5 m（停车线）或接近 15 m（刹车线上沿）才改变输出。
因此**多帧 A 的「滤波收益」在闭环指标上通常不可见**，除非专门构造跨越阈值的逼近／
闪现场景，或把控制器换成连续速度规划。否则 12 月 5–6 日联调很可能得出「两者无显著差异」，
而这个结论反映的是控制器分辨力，不是多帧方法本身。该事实已用
`tests/test_temporal.py::test_rule_output_saturates_across_most_of_the_brake_zone` 锁定。

## 7. 审查与验收边界

- **B**：共享测量、Detection 语义、裁切原始值／控制值、关联样例和基线等价性；关联位置
  硬上限与 `confirmed`／`established` 的语义变更需在 B 的对照里确认口径。
- **仿真侧**：传感器／执行身份、观测仿真时刻、实际动作时序及真实 CARLA 超时／Track 恢复、
  近场低速复查在真车模下的行为。
- **D**：独立评估所需字段、**保护介入口径（剔除／单列／加权，见 §4.1）**、
  单帧闪现满刹统计、重放与第三视角视频的区分。
- **C**：记录 schema、watchdog、Track／历史、重放实现、故障注入与文档维护。

本地集成通过不代表公共字段已批准。正式提交按依赖拆为小 PR：基线／共享测量，记录／watchdog，决策重放，多帧时序；普通实现与公共契约分别遵守团队审查规则。
