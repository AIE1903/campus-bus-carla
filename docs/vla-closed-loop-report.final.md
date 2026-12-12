# VLA 闭环接入：定稿

> 面向 DL4 汇报与组员交接。结构优先，数字待填（见 `<!-- NUMBERS -->` 占位块）。
>
> **本文件中所有与模型相关的数字都是「自实现算子版」** —— 来自本仓库自实现的 UniDriveVLA 推理路径，不是官方算子复现的结果。跑不出来的用例按 `invalid` 记录，不填估算值。

---

## 0. 一页结论

1. **链路是通的。** 六路图像进、轨迹出、方向盘跟，每一步都在出结果，没有断过（过期 0 次）。
2. **前车跟驰能用。** 1.5 / 3.0 / 6.0 m/s² 三档减速下都能跟停并恢复，恢复时间 2.4–2.6 s，都在 5 s 判定内，零碰撞。
3. **行人横穿不行。** 八条用例的 `stopped_for_interaction` **全部为 false** —— 模型从未产出过「为交互停车」的动作，对行人的处理是绕过去或者直接撞过去。
4. **根因不在接线，在两处。** 一是相机 rig 与训练分布不一致（自定义六机位、FOV 110°、640×360 升采样到 960×544，训练时是 1600×900、约 70° FOV）；二是模型前向**原本不可复现**（同一帧能差 3.05 m），已修复但残余噪声未归零。
5. **本次补了三项输入修复，但重跑验收尚未完成。** 下面的成绩表是补齐之前的口径，新口径数字待填。

---

## 1. 数字口径（读成绩表前必须看）

| 项 | 本批配置 |
|---|---|
| `ego_status` | **真实量**，6 维按官方顺序 `[speed, 纵向加速度, −横向加速度, roll_rate, pitch_rate, steer]`：前三维与 steer 取真实读数（横向按官方 converter 的左手→右手约定取反号）；**roll / pitch 两维置 0**——训练标签是车体 x/y 轴角速度、平路恒零，我们只有绕 z 的偏航角速度，硬填会让一个恒零通道突然出现大值 |
| `projection_mat` | **真实投影**：用 `CameraSpec` 的内外参算 `lidar2img`，非单位阵 |
| 前向随机性 | `torch.manual_seed(0)` 每次前向之前重设（`--vla-seed 0`） |
| 控制频率 | `--fps 5`（相机 5 Hz，控制同为 5 Hz） |
| 决策间隔 | `--vla-plan-every-n 20`（每 20 个控制步真跑一次模型，中间沿用上一条世界系轨迹） |
| 算子来源 | **自实现**，非官方复现 |

**评测模式声明（写进任何对外材料）**：

- 这是**同步等待、世界暂停**的评测模式，不是部署形态。真实车上做不到「推理期间把世界停下」。它测的是 VLA 决策能力的上限，不是实时性。
- 仍有**固定一拍延迟**：结果采纳发生在 `tick()` 之后，5 Hz 下固定 200 ms，不是零延迟。
- **VLA 的成绩不与 YOLO / VLM 合成同一指标**。三路场景配置与判定标准一致，但时间语义不同（VLA 暂停世界，另两路按实时跑）。
- CPU 路径无实用价值：单帧 438 s。

---

## 2. 交付信息

| 项 | 值 |
|---|---|
| 分支 | `feat/vla-closed-loop-blocking` |
| PR | **#33** |
| 模型 | UniDriveVLA Stage3 Bench2drive 2B（2.96 B 参数，5.6 GB 权重） |
| 环境 | `C:\vla\env310`（Py3.10.22、torch 2.8.0+cu128、mmcv 1.7.2、mmdet 2.28.2、carla） |
| CARLA | 0.9.16，地图 `undergarden_real` |
| 测试 | 438 → **489**（uv 环境 484 passed + 6 skipped） |

`C:\carla\env312` 只有 CPU 版 torch 且无 mmcv，**跑不了 VLA**，别用错环境。

---

## 3. A 位做了什么

### 3.1 已完成（可验证）

| 项 | 内容 | 证据 |
|---|---|---|
| 校园资产 | 下园 3D 模型半比例导入（双基准校准 1.998 / 1.996）、法线翻正、独立碰撞地形、RoadRunner 路网 | PR #1–#8 |
| 校巴资产 | 12 m 校巴 FBX、四轮骨骼绑定、Unreal 车辆蓝图与物理资产 | PR #12/#14 |
| 六路相机 | `bus_camera_specs()` 六个机位、同帧凑齐机制、`sensor_tick=0.2` | PR #16/#27 |
| VLA 适配器 | 六路 → `(N,2)` 自车系轨迹 → Pure Pursuit → `Action` | PR #25 |
| 免编译推理链路 | Windows 上真实前向、GPU 延迟 3.0 s/次 | PR #24/#28 |
| **闭环接入** | VLA 接进 `run_acceptance.py`，`blocking` 模式让世界在推理期间暂停 | **PR #33** |

### 3.2 PR #33 新增

1. **`unidrivevla_model.py`** —— 把 mmdet 模型包成 `Planner` 协议。延迟 import torch/mmcv；DeepSpeed ckpt 解包；`torch.load(mmap=True)`；假父包绕开 `deepspeed` 依赖。
2. **`AgentLoop` 加 `blocking`** —— tick 前阻塞等 `future.result()`，物理在这段时间不推进。
3. **六路接线** —— 原来 `CarlaEnv` 没开 `bev_rig`、`AgentLoop` 也没往 `extra` 塞 `multi_camera`，VLA 每帧拿不到图被吞成 STOP，而验收会记成 `no_encounter`（**假通过**）。
4. **性能** —— 轨迹复用 + 5 Hz 控制，八条从 5.7 小时压到约 1 小时；日志剥掉六路图像（原来一帧 45 MB）。
5. **验收侧** —— `vla` 档从 `offline_replay` 改成 `carla_closed_loop`；`vla_calls == 0` 直接判 `invalid`。

### 3.3 12-12 补做的三项输入修复

| # | 修什么 | 为什么 |
|---|---|---|
| ① | `ego_status` 从全 0 → 真实 6 维 | 官方 prompt 模板会把前三维**格式化成文本念给模型**（`Ego speed: {speed:.2f} m/s, acceleration: ({ax:.2f}, {ay:.2f})`）。填 0 不是中性默认值，是明确说「车停着」——与正在动的图像直接矛盾 |
| ② | `projection_mat` 从单位阵 → 真实 `lidar2img` | 单位阵等于说六路相机都在原点直视前方。`CameraSpec` 本来就带完整内外参，**不需要另做标定** |
| ③ | 前向随机性固定 | eval 模式下前向仍消费 RNG，同一帧能差 3.05 m。不固定则任何改动效果都被淹没 |

**第 ③ 项不是计划内的**，是做 ①② 的 A/B 对比时撞出来的，但影响最大，详见 §5。

---

## 4. 八条验收结果

<!-- NUMBERS: 八条验收表 -->

> 待填：本批（新口径）八条用例的 `case_id / status / collision / stopped_for_interaction / recovery_s / vla_calls`。
>
> **不要**把历史跑批（v3 那批 4 valid / 2 no_encounter / 3 invalid）混进这张主表 —— 那是补齐三项修复之前的配置，口径不同不可比。历史记录见 `docs/vla-closed-loop-report.md` §3.3。

三条判读（数字填完后对照）：

- 前车跟驰三档是否仍全 valid、零碰撞、恢复 < 5 s；
- `stopped_for_interaction` 是否出现 true —— 这是「模型是否会为行人停车」的唯一证据；
- `cross_v3_d20` 的 `progress_m` 是否显著超过 41.8 m（旧口径值），碰撞是否下降。

---

## 5. 已知问题与边界

### 5.1 VLA 在本配置下开不好（本次最重要结论）

冒烟（5 秒）能开：10.0 m、零碰撞、98 次推理有效、过期 0。但正式用例里只有前车跟驰稳定通过，行人横穿失败。

**不是接线问题**：`vla_calls` 正常、`adapter_errors` ≤1、观测年龄 197 ms、过期 0 —— 链路通、模型每步都在出轨迹。

**原因分析（按可能性）**：

1. **相机 rig 与训练分布不一致。** Stage3 权重在 Bench2Drive 上训，输入 1600×900、六路标准位姿、约 70° FOV；我们是自定义六机位、FOV 110°、640×360 升采样到 960×544。投影矩阵接对只保证「告诉模型的相机位置是对的」，**不保证模型见过这种视角**。
2. **条件输入曾不完整。** `ego_motion` / `T_global` 至今仍是单位阵。官方 agent 给的是带历史帧间位姿增量的版本。
3. **改进 ③ 的前提经核实不成立，已作废** —— 见 §7。

### 5.2 三项修复的效果量级（自实现算子版，离线 A/B）

| 对比 | 轨迹最大差异 | 相对噪声地板（0.52 m） |
|---|---|---|
| `ego_status` 真实值 vs 全 0 | **11.20 m** | 21× —— 显著 |
| `projection_mat` 真实值 vs 单位阵 | 0.80 m | 1.5× —— **边缘，单帧不足以定论** |
| 同输入重复（噪声地板） | 0.52 m | 1× |

两个差值在独立进程里复跑逐位相同（`11.1954` / `0.8029`），对比本身稳定；不确定的是「0.80 m 是否代表真实效果」。要定论需对多帧取平均。

一个很有说服力的现象：`ego_status` 全 0 时，模型真的规划出**原地起步** —— 3 秒只走 6.5 m，前三点几乎不动（`(0.002,0.007) → (0.013,0.328)`）；给真实 6 m/s 后同样三点变成走出 9.6 m。

---

## 6. 黄宇嘉三问

### 6.1 版本

| 项 | 值 |
|---|---|
| 代码分支 / commit | `feat/vla-closed-loop-blocking` @ 见 §2 交付信息 |
| 模型权重 | `C:\vla\ckpt\UniDriveVLA_Stage3_Bench2drive_2B.pt`（2.96 B 参数，`missing=0 unexpected=0`） |
| VLM 权重 | `C:\vla\models\Qwen3-VL-2B-Instruct` |
| Python 环境 | `C:\vla\env310`（Py3.10.22 / torch 2.8.0+cu128 / mmcv 1.7.2 / mmdet 2.28.2） |
| CARLA | 0.9.16，地图 `undergarden_real` |

### 6.2 运行方式（从零到一条 case 的最短命令序列）

```bat
REM 1) 起 CARLA（必须无头模式，见 §7 第 ① 条）
schtasks /create /tn CarlaHeadless /tr "\"C:\carla\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe\" -carla-rpc-port=2000 -quality-level=Low -nosound -RenderOffScreen -ResX=800 -ResY=450" /sc once /st 23:59 /f
schtasks /run /tn CarlaHeadless
REM 等 90 秒让地图加载完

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

单条跑通判据：`runs\acceptance\check\acceptance.csv` 里该行的 `status` 不是 `invalid`。

### 6.3 未解决问题（6 条）

1. **CARLA 在 RDP 断开的会话里用普通窗口模式起不来。** `qwinsta` 显示 robin 会话是「断开」时，`-windowed` 模式的 UE 渲染线程会静默退出（进程不在、端口不监听、无报错）。只能用 `-RenderOffScreen` 无头模式。这是本轮踩得最久的一个坑。
2. **前向随机性未完全归零。** 不固定 seed 时末点 y 极差 **3.05 m**；每次前向之前 `manual_seed(0)` 后降到 **0.059 m**；但换一组长序列 repeat 仍有 **0.52 m** 差异，`CUBLAS_WORKSPACE_CONFIG=:4096:8` 无效。根因是 RNG（seed 能固定绝大部分），残余来自非确定性算子。**固定 seed 不是修好模型，只是让评测可复现。**
3. **`projection_mat` 的效果在噪声边缘。** 真实 vs 单位阵只差 0.80 m，约为噪声地板（0.52 m）的 1.5 倍，**单帧不显著**。
4. **`ego_status` 的效果是明确的。** 真实 vs 全 0 差 11.20 m（21 倍噪声地板）；全 0 会让模型规划「原地起步」。
5. **CARLA 中途掉线会让 case 变 `invalid`。** 报错 `RuntimeError: time-out of 180000ms while waiting for the simulator`，退出码 `no_summary_rc3221226505`（= `0xC0000409`）。崩溃点在 `world.py` 的 `bumper_location()` 读包围盒 —— 最基础的 RPC 调用，**属于仿真器问题，不是模型或适配器代码问题**。这一现象在 12-07 的 `diag_noop.py` 里也出现过。
6. **口径描述曾有一处错误，已修正。** 最初对外说的是「`ego_status` 的横向维度按训练口径置 0」，实现查证后确认第 2 维是**真实横向加速度取反号**，置 0 的只有第 3、4 维（rotation_rate 的 roll / pitch 分量，对应车体 x/y 轴转动速率，我们的 `EgoState` 拿不到）。这条留痕写在这里：口径的可靠性取决于勘误是否被记录，而不是取决于一次说对。

---

## 7. 改进路线

| # | 项 | 状态 |
|---|---|---|
| ① | 补 `ego_status` | ✅ 12-12 已实现 |
| ② | 接真实 `projection_mat` | ✅ 12-12 已实现 |
| ③ | 前向随机性固定 | ✅ 12-12 已实现（计划外） |
| ④ | 导航命令跟路线走 | ❌ **已作废** |
| ⑤ | 自有数据微调 | ⬜ 未开始（成本最高，治本） |
| ⑥ | 换用与 rig 匹配的权重 | ⬜ 未开始 |

### ④ 为什么作废

原判断「下园固定路线是有弯的」是**推测，没核实**。核实结果：

- `sim/world.py:578` 的 `progress_m` 注释写明：「沿起始朝向走过的距离（米）。**弯道上不适用，本项目是直道。**」
- 八条验收用的两个场景文件（`occluded_pedestrian_recovery.yaml`、`lead_vehicle_stop_resume.yaml`）**没有航点序列**，只给 `route_length_m: 80 / 85` 一个标量，目标物体用 `offset_m` / `lateral_m` 摆在车前方或侧方，ego 沿 spawn 朝向直行。
- 仓库里**没有 `GlobalRoutePlanner`**，`AgentLoop` 也不持有路线库，`extra` 里不传路线点。

**所以 `gt_ego_fut_cmd` 写死「直行」是正确行为，不是缺陷。** 按原计划去接路线航向等于为一个不存在的问题改代码，还会引入命令抖动的新风险。哪天场景里真的出现弯道了再回来做。

### ⑤ ⑥ 的判据

先重跑八条拿到新口径成绩，然后看：若 `cross_v3_d20` 的 `progress_m` 仍停在 40 米出头、碰撞不降，说明瓶颈在视觉先验而非输入 —— 那时直接跳 ⑤ 或 ⑥，**不要再在输入上耗**。

---

## 8. 复现与证据

- 完整历史（含旧口径成绩表）：`docs/vla-closed-loop-report.md`
- 改进路线的详细记录：`docs/vla-improvement-roadmap.md`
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
