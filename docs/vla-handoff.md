# VLA 第 1 步交接清单

> 依据：用户已通过的《下园校巴六路 VLA 实施方案》；本文件只列**第 1 步**可执行项，不展开后续。

## 第 1 步：可独立运行（2026-12-04 状态）

> 详细记录与证据在 `docs/vla-step1.md`；本表只放结论与卡点归属。

| # | 事项 | 状态 | 卡在谁手上 |
|---|---|---|---|
| 1 | 推理环境 | **完成**：Py 3.9.25 + torch 2.8.0+cu128（sm_120 实测）、nvcc 12.8、mmcv/mmdet3d/自定义算子全部编成并跑通；上游 `9ab5308`；权重公开无需申请 | —— |
| 2 | Bench2Drive 依赖与规划锚点 | **推理侧完成**：`query_select` 不含 plan，推理只需 det/map/motion 三个锚点，已从 checkpoint 直接导出；plan 锚点只用于训练/loss | —— |
| 3 | 作者样本单次推理 | **口径完成**：轨迹 `(6,2)`、坐标 **y 前向 / x 侧向**、间隔 2 Hz=0.5 s / 5 Hz=0.2 s、显存 8.38 GB、延迟 0.905 s；用真实 CARLA 六路帧（非作者样本数据集）验证 —— 作者样本数据集本身仍未下 | ——（数据集可选） |
| 4 | 官方短路线一次 | **完成**：Town12 route 2086 判 **Completed**——`score_route=100`、`score_penalty=0.8`、**`score_composed=80.0`**；79.058 m / 17.4 s 仿真（平均 4.50 m/s，峰值 8.31 m/s）；1 次 stop_infraction + 多条 min_speed 违章 | —— |

### 已经拿到的确定事实

- 环境：单卡 CUDA 容器（RTX 5090 工作站宿主），RTX 5090 32 GB / sm_120，容器 Ubuntu 20.04，32 GB 内存**无 swap 权限**
- **官方配方与本机不兼容**：checkpoint 内嵌 env 是 torch 2.5.1+cu118 / 8×H20（sm_90）；cu118/cu121 无 sm_120 kernel，必须换 cu128 的 torch
- 轨迹维度：自车 `(B, 3 命令, 48 模式, 6 时间步, 2)`，沿时间维 `cumsum`
- **时间间隔**：Bench2Drive 数据 10 Hz；`2hz` = 0.5 s/步（6 步 = 3.0 s）、`5hz` = 0.2 s/步（6 步 = 1.2 s）；训练 GT 默认 2 Hz
- 模型规模：3271.4 M 参数 / 2809 张量
- **闭环结果**：Town12 官方 debug 路线 Completed，Driving Score **80.0**；单卡 0.036× 实时（79 m 需 8 分钟真时）
- **坑（已写进文档）**：agent 用 mmcv `load_checkpoint` 读 `{"state_dict": ...}` 会静默丢整个 planning head（跑的是随机头）；state dict 必须存顶层
- 六路相机参考布置（官方 agent，1600×900）：`front / front_left / front_right / back / back_left / back_right`，前侧两台向后看、后侧两台向前看

## 第 1 步：可独立运行（原始验收条款，结果见上表）

目标：模型侧能在自己的环境里跑通一次官方推理，不依赖仿真侧。

| # | 事项 | 验收 |
|---|---|---|
| 1 | 推理环境：CUDA / 权重权限 / 上游代码版本与官方配置 | 一条命令跑通，记录版本 |
| 2 | 官方 Bench2Drive 依赖与规划锚点 | 能按官方指南加载 |
| 3 | 作者样本单次推理 | 输出轨迹维度、坐标基准、时间间隔 |
| 4 | 官方短路线一次 | 保存原始预测点、显存、推理耗时 |

## 与仿真侧的交接接口（本仓库负责的一半）

- 输入：`frame_id`、仿真时间、六路命名图像、相机内外参与版本、自车位姿历史、导航命令
- 输出：源 `frame_id`、轨迹坐标系、每个未来点的时间与位置、推理耗时
- 六路相机挂载：`campus_vla/sim/mount.py`（已实现，见 `docs/camera_mount.md`）
- 规格：`Unreal/CarlaUE4/Content/CampusBus/camera_spec_v2.json`（`bus-proposed-v2`）

## 下一步（不在本文件范围）

第 2 步起的离线轨迹、闭环、对照实验，等第 1 步验收通过后再排。
