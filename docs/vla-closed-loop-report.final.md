# VLA 闭环接入：定稿

> 面向 DL4 汇报与组员交接。**先读 §0 勘误** —— 此前对外报过的成绩全部作废。
>
> 本文件中所有与模型相关的数字都是「自实现算子版」，来自本仓库自实现的 UniDriveVLA 推理路径，不是官方算子复现的结果。
>
> **地图口径**：`LG600` 是 80 m 测试直道，八条用例按它校准；真实校园地图是整片下院（`undergarden_real`）。本文件全部成绩只代表**测试直道**，不代表校园路线。

---

## 0. 勘误：此前所有对外数字作废

**结论先行：本项目此前报过的全部 VLA 成绩（包括 v3 那批 6/8、v4 那批 0/8、以及当晚全部冒烟）都跑在了这批用例不适用的地图上——服务端起在真实下院，用例按测试直道校准——全部作废，不得引用。**

### 0.1 错在哪：用例与地图对不上

服务端这个 build **忽略命令行地图参数**，永远起在 `undergarden/Maps/undergarden_real/undergarden_real` 上——那是**真实校园地图**，不是错图。而本批八条用例是按 **80 m 测试直道 `LG600`** 校准的，出生点、行人横穿距离、跟驰距离都在这条直道上量过。两套资产没有绑定，于是用例跑到了不适用它的图上。

在下院上发生了一连串连锁反应：

```
用例没写出生点，用地图第一个 spawn point → 自车开不出去，车速 0.01 m/s
                                        → truth_collision 连续 287 帧为真
                                        → 行人永远触发不了 → 全部 no_encounter
```

### 0.2 为什么没被发现

**因为这些运行看起来是「正常」的**：有帧、有推理次数、有碰撞记录、CSV 里能读出数。一批有产物的运行，比一批报错的运行更容易让人相信。`v3` 那批没留下可复核产物，但同一台机器默认就起在真实下院上、当时 runbook 也没有 `load_world` 步骤，所以极可能同样情况。

### 0.3 教训

代码早就在打印这一行：

```
⚠️ 当前地图是 undergarden_real，不是预期的 LG600
```

**团队（包括本人）把它当噪声读过去了。**

> **告警被当噪声，比没有告警更危险。** 没有告警时人会主动怀疑；有告警而它长期没造成后果时，人会把告警训成背景音——等到它真的指向问题的那一次，已经没人看了。
>
> 对应的工程动作：告警要么能被处理，要么应该直接失败。所以代码侧已改成**自动切图 + 切不过去直接失败**（见 §6.1 第 1 条），不再依赖人读日志。

---

## 1. 一页结论（第一批有效数据，跑在测试直道 `LG600` 上）

1. **第一批有效数据出来了：8/8 valid，0 次 CARLA 超时、0 次仿真器掉线。** 配置见 §2。
2. **前车跟驰可用。** 前车按 1.5 / 3.0 / 6.0 m/s² 减速，自车峰值减速 16.0 / 9.5 / 12.9 m/s²，跟停后停在前车后 1.83 / 2.58 / 2.76 m（`lead_light` 观测到恢复 3.6 s，另两条窗口内未观测到）。
3. **行人横穿不作为。** 5/5 条行人**真的触发了**（触发时车速 4.84 / 4.96 / 4.91 / 5.94 / 6.21 m/s），自车以原速通过，通过时与行人最小距离 6.8 / 9.1 / 6.2 / 9.0 / 12.4 m，**全程零让行**（`cross_v5_d20` 的 ego 峰值减速只有 0.66 m/s²）。
4. **8 条里 7 条的"碰撞"与行人无关。** 自车正常行驶到路线尽头（全长 80 m）的 78–81 m 处撞上终点并卡住 40–95 帧。详见 §5.2。
5. **`stopped_for_interaction` 全 False 不能直接读成"模型从不刹车"。** 这个标志的语义只覆盖 walker，不覆盖 lead。lead 三条物理上确实停住了，标志却仍是 False —— 这是口径缺口。详见 §5.2。

**正确的一句话口径**：

> **前车跟驰可用；行人横穿不作为 —— 不是不会刹车，而是场景里根本没有为行人让行的行为。**

---

## 2. 数字口径（读成绩表前必须看）

| 项 | 本批配置 |
|---|---|
| 地图 | **`LG600` 测试直道**（80 m；客户端 `client.load_world("LG600")` 后确认） |
| `ego_status` | **真实量**，6 维按官方顺序 `[speed, 纵向加速度, −横向加速度, roll_rate, pitch_rate, steer]`：前三维与 steer 取真实读数（横向按官方 converter 左手→右手约定取反号）；**roll / pitch 两维置 0**——训练标签是车体 x/y 轴角速度、平路恒零，我们只有绕 z 的偏航角速度 |
| `projection_mat` | **真实投影**：用 `CameraSpec` 的内外参算 `lidar2img`，非单位阵 |
| 前向随机性 | `torch.manual_seed(0)` 每次前向之前重设（`--vla-seed 0`） |
| 控制频率 | `--fps 5`（相机 5 Hz，控制同为 5 Hz） |
| 决策间隔 | `--vla-plan-every-n 20` |
| 模型参数量 | **1,790,305,280（1.79 B）** —— 实测 `all params` |
| 权重文件 | 5.6 GB |
| 算子来源 | **自实现**，非官方复现 |

> **参数量按实测写 1.79 B，不要按 ckpt 文件名里的 `2B` 推断。** 权重文件名是 `UniDriveVLA_Stage3_Bench2drive_2B.pt`，但 `all params` 实测 1,790,305,280；文件名里的 `2B` 是命名习惯，不是实测值。

**评测模式声明（写进任何对外材料）**：

- 这是**同步等待、世界暂停**的评测模式，不是部署形态。真实车上做不到「推理期间把世界停下」。它测的是 VLA 决策能力的上限，不是实时性。
- 仍有**固定一拍延迟**：结果采纳发生在 `tick()` 之后，5 Hz 下固定 200 ms。
- **VLA 的成绩不与 YOLO / VLM 合成同一指标**：三路场景配置与判定标准一致，但时间语义不同。
- CPU 路径无实用价值：单帧 438 s。

---

## 3. 交付信息

| 项 | 值 |
|---|---|
| 分支 | `feat/vla-closed-loop-blocking` |
| PR | **#33** |
| 模型 | UniDriveVLA Stage3 Bench2drive（1.79 B 参数，5.6 GB 权重） |
| 环境 | `C:\vla\env310`（Py3.10.22、torch 2.8.0+cu128、mmcv 1.7.2、mmdet 2.28.2、carla） |
| CARLA | 0.9.16，地图 **LG600**（测试直道） |
| 测试 | 438 → **489**（uv 环境 484 passed + 6 skipped） |

`C:\carla\env312` 只有 CPU 版 torch 且无 mmcv，**跑不了 VLA**，别用错环境。

---

## 4. A 位做了什么

### 4.1 已完成（可验证）

| 项 | 内容 | 证据 |
|---|---|---|
| 校园资产 | 下园 3D 模型半比例导入（双基准校准 1.998 / 1.996）、法线翻正、独立碰撞地形、RoadRunner 路网 | PR #1–#8 |
| 校巴资产 | 12 m 校巴 FBX、四轮骨骼绑定、Unreal 车辆蓝图与物理资产 | PR #12/#14 |
| 六路相机 | `bus_camera_specs()` 六个机位、同帧凑齐机制、`sensor_tick=0.2` | PR #16/#27 |
| VLA 适配器 | 六路 → `(N,2)` 自车系轨迹 → Pure Pursuit → `Action` | PR #25 |
| 免编译推理链路 | Windows 上真实前向、GPU 延迟 3.0 s/次 | PR #24/#28 |
| **闭环接入** | VLA 接进 `run_acceptance.py`，`blocking` 模式让世界在推理期间暂停 | **PR #33** |

### 4.2 PR #33 新增

1. **`unidrivevla_model.py`** —— 把 mmdet 模型包成 `Planner` 协议。延迟 import torch/mmcv；DeepSpeed ckpt 解包；`torch.load(mmap=True)`；假父包绕开 `deepspeed` 依赖。
2. **`AgentLoop` 加 `blocking`** —— tick 前阻塞等 `future.result()`，物理在这段时间不推进。
3. **六路接线** —— 原来 `CarlaEnv` 没开 `bev_rig`、`AgentLoop` 也没往 `extra` 塞 `multi_camera`，VLA 每帧拿不到图被吞成 STOP，而验收会记成 `no_encounter`（**假通过**）。
4. **性能** —— 轨迹复用 + 5 Hz 控制，八条从 5.7 小时压到 8 分钟（实测 3:46:16→3:54:20）；日志剥掉六路图像（原来一帧 45 MB）。
5. **验收侧** —— `vla` 档从 `offline_replay` 改成 `carla_closed_loop`；`vla_calls == 0` 直接判 `invalid`。

### 4.3 12-12 补做的三项输入修复

| # | 修什么 | 为什么 |
|---|---|---|
| ① | `ego_status` 从全 0 → 真实 6 维 | 官方 prompt 模板会把前三维**格式化成文本念给模型**（`Ego speed: {speed:.2f} m/s, acceleration: ({ax:.2f}, {ay:.2f})`）。填 0 不是中性默认值，是明确说「车停着」——与正在动的图像直接矛盾 |
| ② | `projection_mat` 从单位阵 → 真实 `lidar2img` | 单位阵等于说六路相机都在原点直视前方。`CameraSpec` 本来就带完整内外参，**不需要另做标定** |
| ③ | 前向随机性固定 | eval 模式下前向仍消费 RNG，同一帧能差 3.05 m。不固定则任何改动效果都被淹没 |

**第 ③ 项不是计划内的**，是做 ①② 的 A/B 对比时撞出来的，但影响最大，详见 §6.2。

---

## 5. 八条验收结果（第一批有效数据）

### 5.1 成绩表

配置见 §2。批次时间 3:46:16 → 3:54:20。**0 次 CARLA 超时、0 次仿真器掉线。**

| case_id | status | 碰撞帧数 | 推理次数 | 恢复时间 (s) | stopped_for_interaction | wall (s) |
|---|---|---|---|---|---|---|
| `cross_v3_d20` | valid | 83 | 174 | 0.6 | False | 62.0 |
| `cross_v3_d12` | valid | 81 | 174 | 0.8 | False | 60.5 |
| `cross_v5_d20` | valid | **0** | 76 | 0.6 | False | 43.2 |
| `cross_v5_d12` | valid | 95 | 174 | 0.8 | False | 58.9 |
| `cross_smoke` | valid | 45 | 124 | 2.6 | False | 52.4 |
| `lead_light` | valid | 40 | 149 | 3.6 | False | 55.0 |
| `lead_medium` | valid | 46 | 149 | – | False | 55.3 |
| `lead_hard` | valid | 49 | 149 | – | False | 55.4 |

**8/8 valid。**

### 5.2 读这张表必须一起读的两句话

**第一句：「碰撞帧数」不是独立撞击次数。**

8 条里 7 条是**同一个形态**：自车正常行驶（`cross_v3_d20` 一路加速到 7.15 m/s、progress 71.7 m 期间全程零碰撞），在**路线尽头 78–81 m 处撞上终点**（路线全长 80 m）后卡住 40–95 帧。

**这与行人无关。** 场景侧缺终点停车语义，模型也不认识"路线终点"这个概念。唯一的例外是 `cross_v5_d20`，碰撞帧数 0。

> 验收时这种"撞终点"算不算碰撞，需要 D 位拍板。当前 CSV 按发生即记，所以看起来碰撞很多。

**第二句：`stopped_for_interaction` 的语义只覆盖 walker，不覆盖 lead。**

lead 三条物理上**确实停住了**（最终停在前车后 1.83 / 2.58 / 2.76 m），但该标志仍是 False。

**这是口径缺口，不是模型缺陷。** 否则"8 条全 False"会被误读成"模型从不刹车"——而事实上前车跟驰三条都成功跟停了。

### 5.3 这次唯一可以引用的模型结论（在正确地图上得到）

| 能力 | 证据 | 判读 |
|---|---|---|
| 行人触发 | 5/5 触发成功，触发时车速 4.84 / 4.96 / 4.91 / 5.94 / 6.21 m/s | 场景与触发逻辑正常 |
| 行人让行 | 通过时与行人最小距离 6.8 / 9.1 / 6.2 / 9.0 / 12.4 m；原速通过，零让行；`cross_v5_d20` ego 峰值减速仅 0.66 m/s² | **不作为** |
| 前车跟驰 | 前车设计减速 1.5 / 3.0 / 6.0 m/s²；自车峰值减速 16.0 / 9.5 / 12.9 m/s²；跟停后停在前车后 1.83 / 2.58 / 2.76 m；`lead_light` 恢复 3.6 s；`lead_medium` / `lead_hard` 的恢复列为空，指 30 s 跑批窗口内未观测到恢复事件（自车帧数 150 / 5 Hz = 30 s），不是「前车没再起步」 | **可用** |

> 前车跟驰能跟停，说明刹车通路本身是通的（峰值减速到 12–16 m/s²）。所以行人场景的零让行**不是"不会踩刹车"**，而是**场景里没有形成为行人让行的行为**。这两件事必须在报告里区分开。

---

## 6. 已知问题与边界

### 6.1 未解决问题（8 条）

1. **地图不会自动对。** 命令行 map 参数无效，必须每次 `client.load_world("LG600")`，漏做整批为噪声（就是 §0 那件事）。已在代码侧改成**自动切图 + 切不过去直接失败**。副作用要留意：这会把任何没标 `LG600` 的运行拉回测试直道，跑真实下院时要显式放行（`CAMPUS_ALLOW_OTHER_MAP=1`）。
2. **`stopped_for_interaction` 语义只覆盖 walker**，lead 场景该标志无判定意义。
3. **路线尽头无终止逻辑。** 自车在 78–81 m 撞上终点并卡 40–95 帧，8 条里 7 条如此。场景侧缺终点停车语义 + 模型不认识路线终点。验收时算不算碰撞需要拍板。
4. **`acceptance.md` 静默低报碰撞**：md 的「碰撞」列恒为 0，与 CSV 矛盾（正在修）。
5. **run-id 撞名导致成功被记成失败**：`run_demo.py` 撞名时会改名为 `..._N`，而 `run_acceptance.py` 硬编码找原名 → 误判 `no_summary_rc0`（正在修）。
6. **GBK 解码 bug 已修**：子进程 UTF-8 输出曾被按 locale 解码，整段丢弃。真日志一直在 `runs/acceptance/<out>/<run_id>.log`。
7. **前向随机性未完全归零。** 不固定 seed 时末点 y 极差 **3.05 m**；`manual_seed(0)` 后 **0.059 m**；换一组长序列 repeat 仍有 **0.52 m**，`CUBLAS_WORKSPACE_CONFIG=:4096:8` 无效。固定 seed 不是修好模型，只是让评测可复现。
8. **两项输入修复的效果量级**：`projection_mat` 真实 vs 单位阵差 **0.80 m**（1.5× 噪声地板，单帧不显著）；`ego_status` 真实 vs 全 0 差 **11.20 m**（21× 噪声地板，显著）。

### 6.2 三项输入修复的效果量级（离线 A/B，自实现算子版）

**这组数据是离线跑的（随机图像、不走 CARLA、不涉及地图），所以不受 §0 勘误影响。**

| 对比 | 轨迹最大差异 | 相对噪声地板（0.52 m） |
|---|---|---|
| `ego_status` 真实值 vs 全 0 | **11.20 m** | 21× —— 显著 |
| `projection_mat` 真实值 vs 单位阵 | 0.80 m | 1.5× —— **边缘，单帧不足以定论** |
| 同输入重复（噪声地板） | 0.52 m | 1× |

两个差值在独立进程里复跑逐位相同（`11.1954` / `0.8029`），对比本身稳定；不确定的是「0.80 m 是否代表真实效果」，要定论需多帧取平均。一个很有说服力的现象：`ego_status` 全 0 时模型真的规划出**原地起步**——3 秒只走 6.5 m、前三点几乎不动（`(0.002,0.007) → (0.013,0.328)`）；给真实 6 m/s 后同样三点变成走出 9.6 m。

**口径描述曾有一处错误，已修正。** 最初对外说的是「`ego_status` 的横向维度按训练口径置 0」，实现查证后确认第 2 维是**真实横向加速度取反号**，置 0 的只有第 3、4 维（rotation_rate 的 roll / pitch 分量）。留痕写在这里：口径的可靠性取决于勘误是否被记录，而不是取决于一次说对。

---

## 7. 黄宇嘉三问

### 7.1 版本

| 项 | 值 |
|---|---|
| 代码分支 | `feat/vla-closed-loop-blocking`（PR #33） |
| 模型权重 | `C:\vla\ckpt\UniDriveVLA_Stage3_Bench2drive_2B.pt`（实测 1.79 B 参数，`missing=0 unexpected=0`） |
| VLM 权重 | `C:\vla\models\Qwen3-VL-2B-Instruct` |
| Python 环境 | `C:\vla\env310`（Py3.10.22 / torch 2.8.0+cu128 / mmcv 1.7.2 / mmdet 2.28.2） |
| CARLA | 0.9.16，地图 **LG600** |

### 7.2 运行方式（从零到一条 case 的最短命令序列）

```bat
REM 1) 起 CARLA —— 必须无头模式 + 必须 LG600，两件事都不能漏
schtasks /create /tn CarlaHeadless /tr "\"C:\carla\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe\" -carla-rpc-port=2000 -quality-level=Low -nosound -RenderOffScreen -ResX=800 -ResY=450" /sc once /st 23:59 /f
schtasks /run /tn CarlaHeadless
REM 等 60-90 秒让地图加载完

REM 2) 环境变量
set ACCEPTANCE_PYTHON=C:\vla\env310\Scripts\python.exe
set ACCEPTANCE_VLA_REPO=C:\vla\unidrivevla
set ACCEPTANCE_VLA_CKPT=C:\vla\ckpt\UniDriveVLA_Stage3_Bench2drive_2B.pt
set ACCEPTANCE_VLA_VLM=C:\vla\models\Qwen3-VL-2B-Instruct
set ACCEPTANCE_VLA_SEED=0
set ACCEPTANCE_VLA_PLAN_EVERY_N=20
set ACCEPTANCE_VLA_FPS=5
set ACCEPTANCE_VLA_TIMEOUT=7200
set ACCEPTANCE_VLA_CARLA_TIMEOUT=180

REM 3) 跑一条
cd /d C:\vla\campus_repo
C:\vla\env310\Scripts\python.exe scripts\run_acceptance.py --only cross_smoke --scheme vla --out runs\acceptance\check
```

**关于地图**：服务端 build 忽略命令行地图参数，永远起在 `undergarden_real`（真实下院）。代码侧已改成**自动 `client.load_world("LG600")`，切不过去直接失败**——这保住了直道用例，但也会把真实下院的运行拉走，那类运行要显式放行（`CAMPUS_ALLOW_OTHER_MAP=1`）。所以正常情况下上面这套命令即可；如果你在别的分支或别的地方跑，必须自己确认地图：

```python
world = client.get_world()      # 或 client.load_world("LG600")
print(world.get_map().name)     # 期望包含 LG600，不是 undergarden_real
```

单条跑通判据：`runs\acceptance\check\acceptance.csv` 里该行 `status` 不是 `invalid`，且日志里出现地图确认。

> 未解决问题见 §6.1 的 8 条，对使用者影响最大的是前三条：地图不会自动对（已封堵）、`stopped_for_interaction` 口径缺口、路线尽头撞终点。

---

## 8. 改进路线

| # | 项 | 状态 |
|---|---|---|
| ① | 补 `ego_status` | ✅ 12-12 已实现 |
| ② | 接真实 `projection_mat` | ✅ 12-12 已实现 |
| ③ | 前向随机性固定 | ✅ 12-12 已实现（计划外） |
| ④ | 导航命令跟路线走 | ❌ **已作废** |
| ⑤ | 自有数据微调 | ⬜ 未开始（成本最高，治本） |
| ⑥ | 换用与 rig 匹配的权重 | ⬜ 未开始 |

### 8.1 ④ 为什么作废

原判断「下园固定路线是有弯的」是**推测，没核实**。核实结果：

- `sim/world.py:578` 的 `progress_m` 注释写明：「沿起始朝向走过的距离（米）。**弯道上不适用，本项目是直道。**」
- 八条验收用的两个场景文件（`occluded_pedestrian_recovery.yaml`、`lead_vehicle_stop_resume.yaml`）**没有航点序列**，只给 `route_length_m: 80 / 85` 一个标量，目标物体用 `offset_m` / `lateral_m` 摆放。
- 仓库里**没有 `GlobalRoutePlanner`**，`AgentLoop` 也不持有路线库。

**所以 `gt_ego_fut_cmd` 写死「直行」是正确行为，不是缺陷。** 哪天场景里真的出现弯道了再回来做。

### 8.2 ⑤ ⑥ 的判据

前车跟驰已可用，问题集中在**行人让行**；证据指向**训练分布里没有「为行人让行」这类行为**，而不是输入缺通道（输入已补齐，`ego_status` 影响量级 11.20 m 显著）。所以下一步是 ⑤（自有数据微调）或 ⑥（换匹配权重），**不要再在输入上耗**。

---

## 9. 复现与证据

- 完整历史（含已作废的旧成绩表，仅供追溯）：`docs/vla-closed-loop-report.md`
- 改进路线的详细记录：`docs/vla-improvement-roadmap.md`
- CARLA 重启 runbook：`docs/carla-restart-runbook.md`
- 单测：`tests/test_camera_projection.py`（21 条几何）、`tests/test_unidrivevla_model_contract.py`（12 条契约）、`tests/test_ego_state.py`、`tests/test_unidrivevla_adapter.py`
- 离线冒烟脚本：`scripts/smoke_vla_conditioning.py`（A/B 对比）、`scripts/smoke_vla_determinism.py`（随机性排查）

**单点投影自检**（不需要 CARLA，numpy 即可复现，证明投影矩阵没接反）：

| ego 系点 | 投影像素（front，960×544） |
|---|---|
| (10, 0, 1.5) | (480.0, 313.9) |
| (30, 0, 1.5) | (480.0, 191.9) |
| (5, 0, 0) | (480.0, 1248.1) —— 出画，正常 |
| (20, 3, 1.5) | u > 480（落在右半幅） |

六路 spec 光轴朝向与 `EXPECTED_FACING` 一致：`left_front` / `right_front` **朝后**，`left_rear` / `right_rear` **朝前**（反直觉，按直觉接会整体错位而画面看起来仍有内容）。
