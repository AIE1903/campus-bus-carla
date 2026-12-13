# VLA 闭环接入：完成情况与边界

> 本文件对应 DL4 交付里 A 位（仿真 / 资产 / VLA）的部分。数据来自 `scripts/run_acceptance.py --scheme vla` 的实机跑批，跑不出来的项按 `invalid` 记录，没有估算值。

## 交付信息

| 项 | 值 |
|---|---|
| 分支 | `feat/vla-closed-loop-blocking` |
| HEAD | `02bef05` |
| 基线 | `main@cb3af1a`（2026-12-07） |
| PR | **#33**（draft） |
| 提交 | `740536f`（闭环接入）、`b547767`（性能）、`02bef05`（本报告） |

**与 PR #32 的重叠**：两者都改 `campus_vla/sim/world.py` 的取帧语义。本 PR 只加了 `--carla-timeout` 与 `--fps` 两个 env 通道，没有动 `world.py` 的取帧逻辑；若 #32 先合，需要重新核对它的 `wait_for_front_rgb` 与本 PR 的 `--fps` 是否互相抵消（前者每仿真步出图，后者降低控制频率，方向相反）。

**全套环境变量**：

```
ACCEPTANCE_PYTHON           = C:\vla\env310\Scripts\python.exe
ACCEPTANCE_VLA_REPO         = C:\vla\unidrivevla
ACCEPTANCE_VLA_CKPT         = C:\vla\ckpt\UniDriveVLA_Stage3_Bench2drive_2B.pt
ACCEPTANCE_VLA_VLM          = C:\vla\models\Qwen3-VL-2B-Instruct
ACCEPTANCE_VLA_PLAN_EVERY_N = 5      # 每 5 个控制步跑一次模型
ACCEPTANCE_VLA_FPS          = 5      # 相机 5 Hz，控制也 5 Hz
ACCEPTANCE_VLA_TIMEOUT      = 7200
ACCEPTANCE_VLA_CARLA_TIMEOUT = 180
```

> `env310` 是同时装了 carla + CUDA torch + mmcv + mmdet 的那套（Py3.10.22、torch 2.8.0+cu128、mmcv 1.7.2、mmdet 2.28.2）。`C:\carla\env312` 只有 CPU 版 torch 且没有 mmcv，跑不了 VLA。

## 一、项目目标

在下园的固定路线上，用三种决策方式（YOLO+规则、VLM 任务规划、UniDriveVLA 轨迹模型）分别驾驶校巴完成同一组验收用例，比较它们在同一套场景、同一组指标下的表现。

VLA 这一路的问题在于：模型单次推理要 1.5–3 s（实测 3.2–3.7 s），而驾驶控制需要 10–20 Hz，差两个数量级。组内定的方案是**延迟期间让引擎暂停**——客户端不调 `world.tick()`，仿真世界就停在原地，等推理结果出来再推进下一步物理。

## 二、四人分工

| 人 | 岗位 | 负责内容 |
|---|---|---|
| 王子文（muinePPX） | D 位 · 集成/展示 | 路网（OpenDRIVE）、五场景、报告框架与格式、DL3 展示组织 |
| 张积志（AtreideJZ） | C 位 · 决策底座 | VLM 任务规划、BEV、多帧时序、PR #32 校园集成验收基线 |
| 黄宇嘉（rikka314） | B 位 · 感知 | YOLO 训练与调优、三组验收的配置与跑批器、实机实验数据 |
| 张琢晓（Josh-Zhangccc） | A 位 · 仿真/资产/VLA | 校园 3D 资产导入、校巴建模与四轮绑定、六路相机、VLA 适配器与闭环接入 |

## 三、A 位完成情况

### 3.1 已完成（可验证）

| 项 | 内容 | 证据 |
|---|---|---|
| 校园资产 | 下园 3D 模型按半比例导入（跑道/足球场双基准校准到 1.998 / 1.996）、法线翻正、独立碰撞地形、RoadRunner 导路网 | PR #1–#8、`docs/undergarden-import.md` |
| 校巴资产 | 12 m 校巴 FBX、四轮骨骼绑定、Unreal 车辆蓝图与物理资产 | PR #12/#14 |
| 六路相机 | `bus_camera_specs()` 六个机位、同帧凑齐机制、`sensor_tick=0.2`（5 Hz） | PR #16/#27、`docs/bev_camera_spec.md` |
| VLA 适配器 | `UniDriveVLAAdapter`：六路 → `(N,2)` 自车系轨迹 → Pure Pursuit → `Action` | PR #25、`campus_vla/vla/unidrivevla.py` |
| 免编译推理链路 | Windows 上建成 2960.7 M 模型、真实前向、GPU 延迟 3.0 s/次 | PR #24/#28 |
| **闭环接入（本次）** | VLA 接进 `run_acceptance.py`，`blocking` 模式让世界在推理期间暂停 | **PR #33** |

### 3.2 本次新增的工作（PR #33）

给 VLA 补上 CARLA 闭环入口，对齐组员 YOLO/VLM 用的验收流程：

1. **`unidrivevla_model.py`（新增）**——把 mmdet 模型包成 `Planner` 协议。延迟 import torch/mmcv；DeepSpeed ckpt 解包；`torch.load(mmap=True)`；假父包绕开 `deepspeed` 依赖。
2. **`AgentLoop` 加 `blocking`**——tick 前阻塞等 `future.result()`，物理在这段时间不推进。
3. **六路接线**——原来 `CarlaEnv` 没开 `bev_rig`、`AgentLoop` 也没往 `extra` 塞 `multi_camera`，VLA 每帧都拿不到图，被吞成 STOP，而验收会把它记成 `no_encounter`（假通过）。
4. **性能**——轨迹复用（`plan_every_n`）+ 5 Hz 控制，把八条用例从 5.7 小时压到约 1 小时；日志剥掉六路图像（原来一帧 45 MB）。
5. **验收侧**——`vla` 档从 `offline_replay` 改成 `carla_closed_loop`；`vla_calls == 0` 直接判 `invalid`，不让「模型一次没跑」被读成「车停着没遇到」。

**12-12 补做**（不计入上面的实机结果——那批是在补齐之前跑的）：

6. **真实 `projection_mat`**（`camera_projection.py` 新增）——用 `CameraSpec` 现成的内外参算 `lidar2img`，替掉原来的单位阵。
7. **真实 `ego_status`**——按 Bench2Drive 训练口径填 6 维（速度 / 纵横向加速度 / 角速度 / 转向角），替掉原来的全 0。**其中前三项会以文本形式进 prompt，原来等于告诉模型「车停着」。**
8. **固定前向随机性**——见下面 3.3 的附注，这条比 6、7 都重要。

### 3.3 实机结果

> **重要附注（12-12 发现）：下面的成绩是在「同一帧能给出差 3 m 的轨迹」这个条件下测出来的。**
>
> 给 `ego_status`/`projection_mat` 做 A/B 对比时撞出来的：同一个 checkpoint、同一张图、eval 模式（98 个 dropout 全关），连跑 4 次，末点纵向坐标从 15.98 漂到 19.03，**极差 3.05 m**。每次前向之前 `manual_seed(0)` 后极差降到 0.059 m；但另一组调用序列里重复得到 0.52 m，`CUBLAS_WORKSPACE_CONFIG=:4096:8` 也没改变，残余噪声的来源没有完全查明 —— 量级在 **0.06–0.52 m**。
>
> 也就是说，那批结果里「模型能力不行」和「评测不可复现」是混在一起的。5 Hz 闭环下每帧轨迹抖 3 m，Pure Pursuit 跟出来的方向盘量必然跟着抖。
>
> 已在 `UniDriveVLAPlanner` 里固定种子（`--vla-seed` / `ACCEPTANCE_VLA_SEED`，默认 0，传 -1 回到旧行为）。注意这**不是修好模型**，只是让评测可复现——真实的不确定性还在，只是每次抽同一个样本。
>
> 重跑验收是下一步，本文所有实机数字都需要在新口径下重测才可比。

跑批：`scripts/run_acceptance.py --scheme vla --out runs/acceptance/v3`，5 Hz 控制、决策间隔 1 s、单次推理 3.2–3.7 s，八条用例总耗时 **1873 s（31 分钟）**。

| 用例 | 状态 | 碰撞 | 推理次数 | 恢复时间 | 备注 |
|---|---|---|---|---|---|
| `cross_v3_d20` | **valid** | 0 | 172 | 2.6 s | 行人触发于 21.6 s，车速 2.64 m/s |
| `cross_v3_d12` | no_encounter | **99** | 173 | — | 行人从未触发；99 次碰撞说明它一路在撞 |
| `cross_v5_d20` | invalid | — | — | — | `no_summary_rc3221226505`（0xC0000409，客户端栈溢出） |
| `cross_v5_d12` | no_encounter | 2 | 173 | — | 行人从未触发 |
| `cross_smoke` | invalid | — | — | — | `no_summary_rc3221226505` |
| `lead_light` | **valid** | 0 | 147 | 2.4 s | 前车 1.5 m/s² 减速 |
| `lead_medium` | **valid** | 0 | 147 | 2.6 s | 前车 3.0 m/s² 减速 |
| `lead_hard` | **valid** | 0 | 147 | 2.6 s | 前车 6.0 m/s² 急刹 |
| `fullline_seed42` | invalid | — | — | — | `pending_runner`：全线跑批器未接 |

**4 valid / 2 no_encounter / 3 invalid。**

三条稳定的结论：

1. **前车跟驰场景（lead）三档全 valid、零碰撞。** 1.5 / 3.0 / 6.0 m/s² 三档减速下都能跟停并恢复，恢复时间 2.4–2.6 s，都在 5 s 判定内。这是本轮唯一可以直接说「VLA 在这类交互里能用」的证据。
2. **行人横穿场景（crossing）不可用。** 五条里只有 `cross_v3_d20` 拿到 valid；`cross_v3_d12` 撞了 99 次，另两条行人根本没被触发。**而且八条用例的 `stopped_for_interaction` 全部为 false** —— 模型从未产出过「为交互停车」的动作，它对行人的处理是绕过去或者直接撞过去。
3. **两条崩溃是客户端侧**（0xC0000409 栈溢出保护），不是 CARLA 服务端。与 12-07 那次 `diag_noop.py` 在同一位置崩的情况一致，属于已知未决问题。

### 3.4 边界：VLA 在本配置下开不好

**这是本次最重要的结论，也是必须写进报告的部分。**

冒烟（5 s）能开：10.0 m、零碰撞、98 次推理全部有效、过期 0。但正式用例里只有前车跟驰三档稳定通过，行人横穿五条里四条失败（一条 99 次碰撞、两条行人没触发、两条崩溃）。八条用例的 `stopped_for_interaction` **全部为 false**——模型从未主动为行人停车。

**不是接线问题**：`vla_calls=123`、`adapter_errors=1`、观测年龄 197 ms、过期 0，链路是通的、模型每步都在出轨迹。

**原因分析（三条，按可能性排序）**：

1. **相机 rig 与训练分布不一致。** UniDriveVLA 的 Stage3 权重是在 Bench2Drive 上训的，输入是 1600×900、六路标准位姿（约 70° FOV）。我们的校巴是自定义六个机位、FOV 110°、斜向外看（为绕开校巴车顶缺材质），还把 640×360 升采样到 960×544。模型看到的几何关系和训练时不一样，输出轨迹自然不可靠。
2. **条件输入不完整。** 当时 `ego_motion`/`T_global`/`projection_mat` 都填单位阵，`ego_status` 全为 0。官方 agent 给的是真实 `lidar2img` 和 `[speed, acc_x, acc_y, angvel_x, angvel_y, steer]`。这些是模型 conditioning 的一部分，缺了会让轨迹质量下降。**其中影响最直接的是 `ego_status[0:3]`：官方 prompt 模板会把它格式化成文本念给模型（"Ego speed: {speed:.2f} m/s, acceleration: ({ax:.2f}, {ay:.2f})"），填 0 不是中性默认值，而是明确告诉模型「车停着」——与图像直接矛盾。** 12-12 补做了真实 `projection_mat` 与真实 `ego_status`（见 `docs/vla-improvement-roadmap.md` 的落地记录），`ego_motion`/`T_global` 仍是单位阵。
3. **导航命令是常量。** `gt_ego_fut_cmd` 现在恒为「直行」。固定路线里其实有弯，模型拿不到转向意图。

**改进方法（按性价比排序）**：

1. **补 `ego_status`** ✅ 12-12 已做——新增横向加速度 / 偏航角速度 / 转向角三个量，按官方顺序组装成 6 维。速度与加速度原来不是"填了速度其余为 0"而是**全 0**。
2. **接真实投影矩阵** ✅ 12-12 已做——`CameraSpec` 本来就带完整内外参（不需要另做标定），换成真实 `lidar2img`。这两项做完后还没重跑验收，所以**上面的成绩表仍然是补齐之前的口径**。
3. **让导航命令跟着路线走**——从 `GlobalRoutePlanner` 的下一段航向推出 `TURN_LEFT/RIGHT/G0_STRAIGHT`，而不是写死直行。
4. **在自有数据上微调**——录一批校巴六路帧 + 人工轨迹，做少量 epoch 的微调。这是最治本但成本最高的路径。
5. **换用与 rig 匹配的开源权重**——如果找不到，就承认这一路在当前算力与时间下的天花板，用 YOLO/VLM 两路撑结论。

### 3.5 口径声明（写成绩表时必须一起给）

- **这是同步评测模式，不是部署形态。** 世界在推理期间暂停，真实车上做不到。它测的是 VLA 决策能力的上限，不是实时性。
- **仍有固定一拍的延迟。** 结果采纳发生在 `tick()` 之后，5 Hz 下固定 200 ms，不是零延迟。相对异步模式（可能落后数帧）是量级改善。
- **VLA 的成绩不与 YOLO/VLM 合成同一指标。** 三路的场景配置、判定标准一致，但时间语义不同（VLA 暂停世界，另两路按实时跑）。
- **CPU 不可用**：单帧 438 s，`--vla-device cpu` 没有实用价值。

## 四、复现

```bash
# 环境
ACCEPTANCE_PYTHON=C:\vla\env310\Scripts\python.exe     # carla + CUDA torch + mmcv + mmdet
ACCEPTANCE_VLA_REPO=C:\vla\unidrivevla
ACCEPTANCE_VLA_CKPT=C:\vla\ckpt\UniDriveVLA_Stage3_Bench2drive_2B.pt
ACCEPTANCE_VLA_VLM=C:\vla\models\Qwen3-VL-2B-Instruct

# 单条
python scripts/run_acceptance.py --only cross_smoke --scheme vla --out runs/acceptance/x

# 全套
python scripts/run_acceptance.py --scheme vla --out runs/acceptance/y
```

CARLA 服务端必须跑在**有桌面的会话**里（Windows Session 0 会让 UE 渲染线程在 2–3 分钟内退出）。这台机器上用计划任务指定会话：

```powershell
schtasks /create /tn CarlaSrv /tr '"C:\carla\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe" -carla-rpc-port=2000 -quality-level=Low -nosound -windowed -ResX=800 -ResY=450' /sc once /st 23:59 /it /f
schtasks /run /tn CarlaSrv
```
