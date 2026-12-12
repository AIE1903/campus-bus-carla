# 校巴自动驾驶：CARLA + UniDriveVLA

下园（Undergarden）校巴的仿真、六路相机采集与 VLA 决策底座。本仓库负责「仿真 ↔ 数据 ↔ 模型」的边界：CARLA 里的校巴与六路相机、VLA 的输入/输出契约、异步推理保护、轨迹跟随、记录与重放，以及把校巴录制导出成 UniDriveVLA 能直接消费的 Bench2Drive 帧格式。

> **本次整合（2026-12-06）**：本机原停在 PR #14，现已接入远端 `main`（#15–#23）并合并三个 VLA PR：#24 推理环境、#25 UniDriveVLA 适配器、#26 离线回放方案。合并后 `pytest` **277 passed**。

[下载实验复核包和校园 YOLO 让行更新](docs/experiments/2026-12-handoff/README.md) · [新版接入说明](examples/campus_yolo/school-adapter.md) · [历史实验报告与回放](docs/experiments/2026-12-campus-bus/README.md)

## 当前状态

| 能力 | 状态 | 入口 |
|---|---|---|
| 校园前视 YOLO 与行人入道预测 | 原生 1080p 检测、下一秒横向轨迹、离线预警回放 | [三帧示例、运行与验收](examples/campus_yolo/README.md) |
| 下园地图 + 穿梭车闭环 | 可用 | `scripts/run_undergarden_shuttle.py` |
| 六路相机挂载（唯一入口） | 可用 | `campus_vla/sim/mount.py`、`scripts/mount_cameras.py` |
| 六路相机规格（`bus-proposed-v2`） | 提案值，未标定 | `campus_vla/sim/camera_specs.py` |
| 六路同帧采集（缺帧不补） | 代码就绪，受本机渲染阻塞 | `scripts/record_six_cam.py` |
| VLA 决策底座（异步、超时、保护、重放） | 可用 | `campus_vla/agent/loop.py` |
| VLM 任务 Agent（计划—执行—失败回退） | 可用（离线测试） | `campus_vla/mission/` |
| 轨迹跟随（EgoTrajectory / PurePursuit） | 可用 | `campus_vla/traj/` |
| UniDriveVLA 适配器（六路对位 + 轨迹→Action） | 可用，39 个用例 | `campus_vla/vla/unidrivevla.py` |
| UniDriveVLA 模型推理 | 在集群 GPU 平台，仓库只注入 planner | `tools/vla/`、集群脚本 |
| 校巴录制 → Bench2Drive 帧格式 | 可用，已做往返校验 | `scripts/export_b2d_frames.py` |
| 校巴六路 → 实拍离线轨迹 | 待相机渲染恢复 | 见「六路采集」 |

## 目录结构

```
campus_vla/
  agent/       闭环主循环（异步推理、超时/过期/异常保护、迟到结果只记录）
  bev/         六路契约、按帧同步、几何、目标级融合、SVG 渲染
  temporal/    多目标短窗跟踪与观测历史
  mission/     VLM 任务 Agent：一句话任务 → 结构化计划 → 技能执行 → 失败回退
  traj/        EgoTrajectory、PurePursuitFollower、路线/站点、技能
  perception/  单目相机模型、YOLO、共享检测测量
  vla/         Observation/Action 契约与适配器（mock / rule_yolo / rule_temporal / unidrivevla）
  sim/         CARLA 世界、场景、交通、校巴资产、相机规格、六路挂载、自车状态
  recorder.py  逐帧记录（frames.jsonl / inferences.jsonl）
  metrics.py   指标与期望校验（含保护帧口径）
tools/vla/     5090 环境自检/搭建、8 处上游补丁、闭环与前瞻基准脚本
scripts/       demo、穿梭车、六路采集、B2D 导出、决策重放、地图工具
docs/          VLA 契约/适配器/回放/交接、BEV 契约、轨迹口径、下园部署
tests/         277 个纯 Python 测试（不依赖 CARLA）
maps/          下园车道图与 xodr
assets/        12 m 校巴资产（FBX / UE 绑定 / 预览）
```

## 快速开始

```powershell
# Python 3.9–3.12（CARLA 客户端只提供到 cp312）
pip install -r requirements.txt
python -m pytest -q tests          # 277 passed，不需要 CARLA

python scripts/run_demo.py --scenario straight_static --adapter rule_yolo
python scripts/run_undergarden_shuttle.py --carla-root D:\CARLA_0.9.16
```

CARLA 0.9.16 启动（本机能起 RPC 的路线）：

```powershell
$exe='D:\CARLA_0.9.16\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe'
$wd='D:\CARLA_0.9.16\CarlaUE4\Binaries\Win64'
Start-Process $exe -WorkingDirectory $wd -ArgumentList `
  '-carla-server','-windowed','-ResX=640','-ResY=360','-quality-level=Low','-nosound','-dx11',
  '-carla-rpc-port=2000','-carla-streaming-port=2001'
```

必须显式 `-WorkingDirectory` 与 `-carla-streaming-port=2001`，否则进程秒退或客户端连不上流端口。

## VLA 契约与适配器

公共契约（`campus_vla/vla/base.py`，**换模型不许改**）：

```python
Observation(timestamp, frame, speed_mps, instruction, extra)
Action(throttle, brake, steer, intent, meta)
VLAAdapter: name / latency_hint_s / reset(instruction) / act(obs)
```

- **异步推理**：控制保持 20 Hz，推理在独立线程；超时、观测过期、适配器异常或非法动作走安全动作，迟到结果只记录、不恢复旧动作。
- **适配器**：`mock`、`rule_yolo`、`rule_temporal`、`unidrivevla`。新增模型只需在 `vla/registry.py` 注册一行。

### UniDriveVLA 适配器（PR #25）

模型输出不是动作而是未来轨迹 `(N,2)`，适配器做三件事：

1. **输入**：从 `Observation.extra["multi_camera"]` 取六路图（契约本身仍是单图），自行维护 0.5 s 历史环形缓冲；
2. **输出**：轨迹 → `EgoTrajectory` → `PurePursuitFollower` → `Action`，**不另写控制律**；
3. **来源**：轨迹固定标 `source="unidrivevla"`，避免与几何规则轨迹混淆。

模型推理通过注入 `planner` 完成；仓库内不含 CUDA 代码。**`lateral_sign` 的符号尚未实测确认**，需用一条右转弯道对比 CARLA 真值 yaw 后定标。详见 `docs/vla-adapter.md`。

### VLM 任务 Agent（PR #16）

`campus_vla/mission/` 把「一句话任务」变成结构化计划，再交给 `AgentLoop` 执行：

- `planner` / `qwen_planner`：任务 → 技能序列（JSON schema），不让模型逐帧开低层车；
- `executor` / `runner` / `rule` / `composer`：技能执行、失败回退、无合法计划时不授权行驶；
- `ControlOverride`：暂停/中止；异步结果采用前再做一次 supervisor 复查；
- 记录 `missions.jsonl`，与 `frames.jsonl` / `inferences.jsonl` 按 observation_id 关联。

未在真实 CARLA / 真实 Qwen 上跑过，也未执行 M01–M08；公共契约仍待审查。

## 六路相机与 UniDriveVLA 离线链路

### 规格与挂载

- 规格：`campus_vla/sim/camera_specs.py`（`bus-proposed-v2`，640×360，车顶 3.95 m，侧向 ±1.50 m，front 朝前 / rear 朝后 / 左前右前朝后 / 左后右后朝前）。
- 挂载：**只走** `campus_vla/sim/mount.py::attach_six_cameras`（CLI：`scripts/mount_cameras.py`），避免多套安装位。
- 提案值不是标定；装车实测后必须换版本号。

### 采集

```powershell
python scripts/record_six_cam.py --frames 60 --out runs/six_cam_001 --command LANE_FOLLOW
```

- 只有六路都拿到**同一 CARLA frame id** 才落盘；缺帧写 `missing.json` 并跳过，**绝不用上一帧补齐**；
- 每帧六张 JPG + `meta.json`（仿真时间、位姿、车速、控制量、指令、内参、外参、标定版本）；
- 有限缓冲（默认 8 帧）+ 单帧等待 + 总超时，失败也写 `run.log`。

### 采集的两个硬坑（2026-12-07 实测）

- **`sensor_tick=0.0` 会让多相机挂起**：六路每帧都渲染时，服务端在挂第 3 个相机处卡死；
  实测 `sensor_tick=0.2`（5 Hz）后六路 618 帧/8 秒正常。录制脚本默认值已改为 `0.2`。
- **窗口必须在前台**：CARLA 窗口被遮住时单路只投递 1–3 帧；`SetForegroundWindow` 后恢复。
- 相机帧号在 `sensor_tick>0` 时落后于 `world.get_snapshot().frame`，录制按**六路共同帧号**落盘，
  不再用 snapshot 帧号硬匹配。
- 另提供 `scripts/record_six_cam_async.py`（异步模式、服务端自己 tick），以及
  `scripts/replay_vla_trajectory.py`（把 VLA 轨迹用 PurePursuit 回放驱动校巴，带前视录像）。

### 导出与离线推理

```powershell
python scripts/export_b2d_frames.py --recording runs/six_cam_001 `
  --out runs/b2d_export_001 --command LANE_FOLLOW
```

输出 `bench2drive-frame-XXXXX/{ego.json, rgb_*.jpg}`，集群侧用 `run_stage3_sequence.py` 跑。已完成往返校验：从 Bench2Drive `00050` 反向构造校巴录制再导出，`x/y/speed/theta/command` 与原帧完全一致，六路图 1600×900。

### 坐标与编码

| 项目 | 校巴/本仓库 | Bench2Drive / UniDriveVLA | 转换 |
|---|---|---|---|
| 车体系 | `x` 前、`y` 右 | `x` 侧向、`y` 前向 | `world = ego + forward*y + right*x`，`lateral_sign` 待实测 |
| 朝向 | CARLA yaw（度） | `theta`（弧度） | `radians(yaw)` |
| 车速 | m/s | m/s | 直接使用 |
| 指令 | 语义标签 | 原始码 1–6（模型内部再 −1） | `TURN_LEFT=1 … CHANGE_LANE_RIGHT=6` |
| 图像 | 640×360 | 1600×900 | 导出时 LANCZOS 放大，`manifest.json` 记录倍率 |

内参：B2D 离线脚本用固定矩阵（前 `fx=1142.5`、后 `fx=560`），**校巴接入必须替换成自己的标定**；缩放图像时投影参数同步缩放。

## 集群推理环境（tools/vla）

`tools/vla/` 把「在 RTX 5090（sm_120）上跑 UniDriveVLA」固化成脚本：

| 脚本 | 用途 |
|---|---|
| `check_env.py` | 一条命令自检版本/capability/mmcv ops/flash-attn/权重/锚点 |
| `setup_env.sh` | 从零搭环境（含两个源码编译，`--with-carla` 可连 CARLA） |
| `run_closed_loop.sh` | 单卡跑一条官方路线（含 Xvfb、端口清理） |
| `patches/apply_patches.py` | 应用 8 处上游补丁（含 DeepSpeed checkpoint 解包；missing 过多时硬失败） |
| `forward_bench.py` / `mk_anchors.py` / `analyze_trace.py` | 前向基准、锚点导出、轨迹诊断 |

2026-12-04 实测：Py 3.9.25 / torch 2.8.0+cu128 / nvcc 12.8.93 / mmcv 1.7.2 / mmdet3d 1.0.0rc6 / flash-attn 2.8.3；模型 2960.7 M 参数，权重 missing 0 / unexpected 0。

## 已知问题

1. **本机 CARLA 相机渲染不出帧**（2026-12-06）：服务端 tick 正常（~16 fps）、窗口存在，单路 RGB 只投递 1–3 帧后静默；`Town10HD_Opt` 与 `undergarden_real` 均复现，Editor 路线 10 分钟未起 RPC。修复方向：桌面会话把 `CarlaUE4-Win64-Shipping.exe` 设为「高性能 NVIDIA 处理器」。
2. **加速度/角速度**：`record_six_cam.py` 未采集，导出时显式填 0 并在 `manifest.json` 标注。
3. **标定**：`bus-proposed-v2` 是提案值；`lateral_sign` 未实测。
4. **六路 BEV 闭环**：仍是离线 Draft，`Observation` 为单图；六路 → VLA 走「录制 → 导出 → 离线推理」。

## PR 来源

本地基线 `fbab855`（PR #14）。本次接入：

| PR | 内容 | 状态 |
|---|---|---|
| #15–#23 | 校巴 UE 资产、材质、发布说明、构建链、EgoTrajectory、路线/站点、README | 远端已合并，本次 merge 进本地 |
| #24 | 推理环境与官方闭环（sm_120 配方 + 8 处补丁 + 自检/启动脚本） | 已合并（MERGED） |
| #25 | UniDriveVLA 适配器（六路对位 + 离线用例） | 已合并（MERGED） |
| #26 | 离线回放方案（录制格式、采样、指标、验收门） | 已合并（MERGED） |
| #16 | VLM 任务 Agent（计划—执行—失败回退 + 任务级记录） | 已合并（MERGED） |

本地补充：下园地图/穿梭车改动、`metrics.py` 的两个校验键、`scripts/record_six_cam.py`、`scripts/export_b2d_frames.py`、本 README。

## 待办

- [ ] 修好本机相机渲染，录出六路连续同帧样本
- [ ] 用已知点/右转弯道核对 `lateral_sign` 与 `(x_bus, y_bus) = (y_b2d, x_b2d)`
- [ ] 替换 Bench2Drive 固定内参为校巴实测标定
- [ ] 六路实拍跑通 UniDriveVLA 离线轨迹
- [ ] 旁路验证（现有控制器开车，VLA 只记录）后再做闭环
