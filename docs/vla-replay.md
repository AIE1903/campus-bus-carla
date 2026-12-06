# 离线回放：把仿真录下来，在 GPU 平台上离线跑模型

> **状态：方案，未实现脚本。** 本文只定链路、数据格式、指标与验收门；
> 录制端与回放端两个脚本等方案过审后再写。
> 配套：`vla-adapter.md`（模型输出怎么接成 `Action`，由另一个 PR 提交）、
> [`vla-contract.md`](vla-contract.md)（换模型的契约）、[`ego-trajectory.md`](ego-trajectory.md)（轨迹口径）。

## 1. 为什么不用实时跨机串流

仿真的主力机是 Windows（校巴资产与下园图是 Windows cooked，`issue #9` 也写了云端 Linux
加载不了），模型在有 GPU 的 Linux 算力平台。于是闭环天然跨机。三条路：

| 方案 | 要什么 | 代价 |
|---|---|---|
| **离线回放（本文）** | 仿真侧录一包数据 → 拷到 GPU 平台离线跑 | 证明不了闭环性能，只能证轨迹质量 |
| 实时串流 | 六路图每帧跨机传到 GPU，轨迹传回 | 单步 0.905 s 已占满 2 Hz 的 0.5 s 预算，再加往返，控制必然抖 |
| GPU 平台 cook 校园图 | Linux 版 UE4 源码构建 + 重新 cook | 重活，且与「路网归 wzw」无关但压在同一批人身上 |

第一版选离线回放。**它顺便绕掉了两个大成本**：回放端不需要 CARLA，
也就不需要 0.9.15 + AdditionalMaps（约 20 GB），更不用改官方那个写死 8 卡起服务的脚本。

## 2. 能证明什么、不能证明什么

| 能 | 不能 |
|---|---|
| 模型在**本校巴六路视角 + 下园图**上的轨迹是否合理 | 闭环驾驶分数（会撞不会撞、能不能到站） |
| 与匀速、规则轨迹基线的**相对**误差 | 与 Bench2Drive 官方 DS 的可比性 |
| 相机对位、坐标符号、时间间隔这些口径是否接错 | 延迟对控制的影响（离线没有控制环） |

⚠️ **`vla-handoff.md` 里 Town12 的 DS 80.0 是闭环分数、是另一套环境**，
不能挪过来当离线结果，也不能拿离线 ADE 去反推那个分数。两套口径分开记。

## 3. 链路

```text
homewindows（CARLA）                    │ 学校算力平台（GPU）
----------------------------------------│----------------------------------------
record_vla_log.py                       │ replay_openloop.py
  ├ 六路同帧筛选（synchronize_frames）    │  ├ 读 manifest + frames.jsonl
  ├ 每 tick 记位姿/速度/同步状态          │  ├ 按 2 Hz 取帧与历史
  ├ JPEG 落盘                            │  ├ 构造模型输入 → planner.plan()
  └ manifest.json + frames.jsonl        │  ├ 预测 → 指标（ADE/FDE）+ 基线对照
                                        │  └ predictions.jsonl + metrics.json
        └────────── tar / 网盘 ──────────►
```

文件不大，走 U 盘或网盘都行；不需要两边同时在线。

## 4. 录制端

### 4.1 录什么

一个 run 一个目录：

```text
runs/<run_id>/
  manifest.json        # 环境与口径：见 4.3
  frames.jsonl         # 每个 tick 一行：见 4.4
  images/<frame_id>/   # front.jpg rear.jpg left_front.jpg ...（六路）
```

### 4.2 帧率与同帧规则（**最容易出问题的一步**）

- CARLA 控制 20 Hz（`fixed_time_step=0.05`）；录制**抽到 10 Hz**。
  10 Hz 是底线：官方 `2hz` 头要 0.5 s 间隔、`5hz` 头要 0.2 s，从 10 Hz 都能整除取到。
- **六路必须同一 CARLA 帧**。用 `bev.sync.synchronize_frames(frames, specs, target_frame,
  target_timestamp)` 判定，只有 `status == "complete"` 的 tick 才落盘；
  其余 tick 把 `excluded` 的原因如实记进 `frames.jsonl`，**不许用"每路最新帧"凑一帧**。
- ⚠️ **现有的 `CarlaEnv` 不够用**：`sim/world.py` 的 `_bev_latest` 每路只留**最新一帧**，
  而相机有 1–2 帧的到达延迟，严格同帧匹配会频繁凑不齐。
  录制端要自己给每路加一个 **K=3 帧的环形缓冲**（回调里 append），
  再拿缓冲去按 `target_frame` 组装。这是方案里唯一的**必须先做的新代码**。
- 落盘前检查 `CameraFrame.valid` 与 `config_version` 与 spec 一致（`synchronize_frames`
  已经会排除并给出原因，照抄）。

### 4.3 `manifest.json`

只放**口径**，不放会变的东西：

```jsonc
{
  "schema_version": 1,
  "run_id": "2026-12-06_undergarden_bus_01",
  "recorded_at": "2026-12-06T14:02:11+08:00",
  "carla": {"version": "0.9.16", "fixed_time_step_s": 0.05, "record_hz": 10},
  "map": {"name": "undergarden", "package": "v1.0-undergarden-windows"},
  "vehicle": {"blueprint": "CampusBus_AIE1903", "wheelbase_m": 5.273},
  "cameras": [                       // 由 CameraSpec 导出，回放端据此算 projection_mat
    {"camera_id": "front", "width": 640, "height": 360, "fov_deg": 110.0,
     "x_m": 5.0, "y_m": 0.0, "z_m": 3.95, "yaw_deg": 0.0, "pitch_deg": -19.0,
     "config_version": "bus-proposed-v2"}
  ],
  "instruction_segments": [           // 语言指令随时间变化，按段记，不按帧记
    {"t_start_s": 0.0, "t_end_s": 41.0, "instruction": "沿车道行驶"}
  ],
  "route": {"route_id": "undergarden_lower_loop", "library_version": "routes-v1"},
  "git": {"sha": "<团队仓库 sha>", "dirty": false}
}
```

`cameras` 一定要写全 —— 回放端用它在 GPU 平台上算 `projection_mat` 与 `image_wh`，
**不能**假设回放端有 CARLA 或 `camera_specs.py` 的当前版本。

### 4.4 `frames.jsonl`

一个 tick 一行，字段全部来自仿真时钟（**不用墙钟**）：

```jsonc
{"frame_id": 1200, "sim_ts": 60.05, "sensor_frame": 1200,
 "ego": {"x": 12.34, "y": -56.7, "z": 0.62, "roll": 0.0, "pitch": -0.4, "yaw": 91.2,
         "speed_mps": 7.81, "accel_mps2": 0.12},
 "sync": {"status": "complete", "excluded": {}, "max_time_delta_s": 0.0},
 "images": {"front": "images/001200/front.jpg", "...": "..."}}
```

不完整的 tick 也写一行，只带 `sync.status` 和 `excluded`、`images` 为 `null`：

```jsonc
{"frame_id": 1201, "sim_ts": 60.15, "sync": {"status": "incomplete",
  "excluded": {"rear": "stale_frame:1199"}, "max_time_delta_s": null}, "images": null}
```

这样「丢了多少帧、为什么丢」在数据里能直接统计，而不是靠录制脚本自己报个数。

### 4.5 分辨率：一个必须说清的取舍

模型是在 **1600×900** 上验证的（官方 agent 的输入）；本仓库 `camera_specs` 默认 **640×360**。
`build_six_camera_specs(width=, height=)` 可以调，所以两条路：

| 选项 | 做法 | 后果 |
|---|---|---|
| **A（推荐）** | 录制时把六路调到 1600×900 | 与官方条件一致；6 路高分辨率对 5060 Ti 有压力，但录制不跑模型，只渲染 |
| B | 保持 640×360，回放端上采样到 1600×900 | 省磁盘；**但等于换了输入条件，ADE 不能与任何官方数字比**，只能做「同条件内相对比较」 |

选 B 就必须在报告里写明「上采样过」，否则又是一个「验证了口径之外的东西」。

### 4.6 体积（量级估算，实测为准）

- 640×360 JPEG q90：约 40–80 KB/帧/相机 → 六路约 0.3–0.5 MB/tick
- 1600×900 JPEG：约 150–250 KB/帧/相机 → 六路约 1–1.5 MB/tick
- 10 Hz 下：640×360 约 3–5 MB/s，1600×900 约 10–15 MB/s
- 一次 3 分钟录制：640×360 约 0.5–0.9 GB，1600×900 约 2–3 GB

先跑 10 秒称一下真实大小再定 run 长度 —— 这是**估算**，不要当准数写进报告。

## 5. 采样规则（回放端）

- 目标时刻 `t_k = t0 + k × 0.5 s`（2 Hz）或 `+ k × 0.2 s`（5 Hz）。
- 在每个 `t_k` 上取**最近的 complete 帧**，容差 **±0.05 s**（半个 10 Hz 周期）；超出容差就跳过该帧并计数。
- 历史帧（模型要的那几帧）用同一条规则往前取；不足时按 `select_history` 的做法用最旧帧顶替，
  **并在记录里标 `history_complete: false`** —— 别让「历史不全」的样本混进指标。
- 起点/终点的边界处理：不足一个预测时域的末尾帧整帧丢弃，**不补齐、不外推**。

## 6. 指标

设一帧预测 `p_1..p_N`（2 Hz 下 N=6，对应 0.5…3.0 s），真值 `g_1..g_N` 来自
`frames.jsonl` 里对应时刻的 ego 位姿（同样按最近帧取、同样容差）：

```text
ADE_3s = 平均帧  平均_i  ||p_i - g_i||
FDE_3s = 平均帧  ||p_N - g_N||
```

再按 1 s / 2 s 各算一遍（`ADE_1s` / `FDE_1s` …）。只报 3 s 一个数会把「前半段准、后半段飘」
藏起来。

### 三个基线（缺一不可）

| 基线 | 是什么 | 为什么必须有 |
|---|---|---|
| **B0 静止** | `p_i = ego`（原地不动） | 检验对齐是否离谱：3 s 下 B0 的 ADE 应该约等于平均速度 × 1.5 s 量级 |
| **B1 匀速直行** | `p_i = ego + v·t_i·(cos yaw, sin yaw)` | **口径探针**：直道多、速度变化小的数据上，B1 的 ADE 应该很小；若 B1 就很大，多半是坐标或时间对错了，此时模型分数毫无意义 |
| **B2 规则轨迹** | `RouteTrajectoryGenerator` 用 `manifest.route` 生成的轨迹 | 相对参考。注意它不是同条件对手：规则用了路线几何，模型没用，只能当「参考线」引用 |

**没有 B1 的模型 ADE 不要上报。** 这是这套方案唯一想防的事：
把「坐标系接反了」误读成「模型不行」或者反过来。

## 7. 验收门

按顺序过，前一条不过就不要看下一条：

| 门 | 判据 | 不过怎么办 |
|---|---|---|
| **G1 录制完整** | 有效帧率（complete / 计划帧数）≥ 95%，丢帧原因分布有记录 | 调环形缓冲深度、查 `excluded` 的主流原因 |
| **G2 回放可复现** | 同一 run、同一 seed 跑两次，`predictions.jsonl` 逐点一致 | 模型有随机采样（flow-matching），必须固定 seed 并记进 manifest |
| **G3 基线自洽** | B1 在直道段的 ADE_3s 落在合理量级；B0 ≫ B1 | 说明坐标/时间/单位接错了，回到 4.4 查 `sim_ts` 与 `ego` |
| **G4 模型可比** | 同 run 上 B1 / B2 / 模型三方 ADE/FDE 并列，附样本数与丢弃数 | —— |

G2 有个容易搞反的地方：**闭环里「每 tick 固定 seed」我们实测过、结果更差**
（见 `vla-handoff.md`），但**离线回放必须固定 seed**，否则同一个输入两次结果不同，
指标没有意义。两者不矛盾：一个是控制抖动，一个是可复现性。

## 8. 落地步骤

| # | 在哪 | 做什么 | 产出 |
|---|---|---|---|
| 1 | 本仓库 | 给 `sim/world.py` 加相机环形缓冲（不改现有 `multi_camera_frame` 的语义） | 能凑齐同帧六路 |
| 2 | 本仓库 | 新增 `scripts/record_vla_log.py`：按 4.2–4.4 落盘 | `runs/<run_id>/` |
| 3 | homewindows | 跑一次 3 分钟下园路线录制（先跑 10 秒称体积） | 数据包 |
| 4 | —— | 拷到 GPU 平台 | —— |
| 5 | `tools/vla/` | 新增 `replay_openloop.py`：采样、构造输入、算 ADE/FDE、跑三个基线 | `metrics.json` |
| 6 | GPU 平台 | 先只跑 B0/B1/B2（不需要模型）过 G3 | 基线数 |
| 7 | GPU 平台 | 接 `UniDriveVLAAdapter`（注入真实 planner）过 G2/G4 | 模型数 |

第 6 步是关键设计：**基线不需要模型**，所以它可以在模型环境还没准备好时先跑，
把口径问题一次性排掉。第 7 步的 `planner` 注入点已经在
`campus_vla/vla/unidrivevla.py` 里留好了，回放脚本复用同一个适配器，不另写一套。

## 9. 已知缺口

- **`Recorder` 不会录六路**：它只落 `observation.frame`（前路）一张图，`camera_id`
  在整个 `recorder.py` 里没有出现。所以六路录制是新增路径，不是给现有 Recorder 加个开关。
- **`CarlaEnv.multi_camera_frame()` 只给「当前 tick 最新帧」**，够 BEV 融合用，
  不够严格同帧录制（见 4.2）。
- **闭环仍未设计**：本方案只做开环。真要闭环，得让 CARLA 与模型同机——
  那是「GPU 平台 cook 校园图」或「模型搬到 Windows」两条已被否掉的路之一，需要重新讨论。
- **指令来源**：`instruction` 现在按时间分段手写。接 #16 的任务层之后应该由它给，
  这一版先不管。
