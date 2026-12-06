# 校巴自动驾驶：CARLA + UniDriveVLA

下园（Undergarden）校巴的仿真、六路相机采集与 VLA 决策底座。本仓库负责「仿真 ↔ 数据 ↔ 模型」的边界：CARLA 里的校巴、六路相机与同步采集，VLA 的输入/输出契约、异步推理保护、记录与重放，以及把校巴录制导出成 UniDriveVLA 能直接消费的 Bench2Drive 帧格式。

> **本次整合（2026-12-06）**：把仓库里更完整的 VLA 决策底座（BEV / temporal / 异步推理 / 记录重放）合入本机，保留本地在下园地图、穿梭车与六路采集上的改动。合并后 `pytest` **189 passed**。

## 当前状态

| 能力 | 状态 | 入口 |
|---|---|---|
| 下园地图 + 穿梭车闭环 | 可用 | `scripts/run_undergarden_shuttle.py` |
| 六路相机规格（`bus-proposed-v2`） | 提案值，未标定 | `campus_vla/sim/camera_specs.py` |
| 六路相机采集（同帧、缺帧不补） | 代码就绪，受本机渲染阻塞 | `scripts/record_six_cam.py` |
| VLA 决策底座（异步、超时、保护、重放） | 可用，189 测试通过 | `campus_vla/agent/loop.py` |
| UniDriveVLA Stage 3 离线推理 | 已在集群跑通（Bench2Drive 20 帧） | 集群 `run_stage3_sequence.py` |
| 校巴录制 → Bench2Drive 帧格式 | 可用，已做往返校验 | `scripts/export_b2d_frames.py` |
| 校巴六路 → UniDriveVLA 实拍推理 | 待相机渲染恢复后执行 | 见「六路采集」一节 |

## 目录结构

```
campus_vla/
  agent/           闭环主循环（异步推理、超时/过期/异常保护）与推理封装
  bev/             六路契约、按帧同步、几何、目标级融合、SVG 渲染
  temporal/        多目标短窗跟踪与观测历史
  perception/      单目相机模型、YOLO、共享检测测量
  vla/             Observation/Action 契约与适配器（mock / rule_yolo / rule_temporal）
  sim/             CARLA 世界、场景、交通、校巴资产、相机规格、自车状态
  recorder.py      逐帧记录（frames.jsonl / inferences.jsonl）
  metrics.py       指标与期望校验（含保护帧口径）
  run_info.py      运行元信息
scripts/           demo、穿梭车、六路采集、B2D 导出、决策重放、地图工具
docs/              VLA 契约、BEV 契约、决策底座、下园地图与部署说明
tests/             189 个纯 Python 测试（不依赖 CARLA）
maps/              下园车道图与 xodr
assets/            12 m 校巴资产（FBX / UE 绑定 / 预览）
```

## 快速开始

```powershell
# Python 3.9–3.12（CARLA 客户端只提供到 cp312）
pip install -r requirements.txt

# 全量测试（不需要 CARLA）
python -m pytest -q tests

# 规则版闭环 demo（需要 CARLA 服务）
python scripts/run_demo.py --scenario straight_static --adapter rule_yolo

# 下园穿梭车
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

必须显式设置 `-WorkingDirectory` 与 `-carla-streaming-port=2001`，否则进程秒退或客户端连不上流端口。

## VLA 决策底座

公共契约（`campus_vla/vla/base.py`，**换模型不许改**）：

```python
Observation(timestamp, frame, speed_mps, instruction, extra)
Action(throttle, brake, steer, intent, meta)
VLAAdapter: name / latency_hint_s / reset(instruction) / act(obs)
```

- **异步推理**：控制保持 20 Hz，推理在独立线程完成；超时、观测过期、适配器异常或非法动作一律走安全动作，迟到的结果只记录、不恢复旧动作。
- **记录/重放**：`recorder.py` 落 `frames.jsonl` 与 `inferences.jsonl`；`scripts/replay_decisions.py` 可离线重放原始输入，不连 CARLA。
- **适配器**：`mock`、`rule_yolo`、`rule_temporal`（多目标短窗）。新增模型只需在 `vla/registry.py` 注册一行。

## 六路相机与 UniDriveVLA

### 规格

`campus_vla/sim/camera_specs.py` 给出 `bus-proposed-v2`：六路 640×360、车顶 3.95 m、侧向 ±1.50 m，`front` 朝前、`rear` 朝后、左前/右前朝后、左后/右后朝前，俯仰 -19°/-15°/-12°。**这是提案值，装车后必须实测并换版本号**。

### 采集

```powershell
python scripts/record_six_cam.py --frames 60 --out runs/six_cam_001 --command LANE_FOLLOW
```

- 只有六路都拿到**同一 CARLA frame id** 才落盘；缺帧写入 `missing.json` 并跳过，**绝不用上一帧补齐**；
- 每帧保存六张 JPG + `meta.json`（仿真时间、车辆位姿、车速、控制量、指令、内参、外参、标定版本）；
- 有限缓冲（默认 8 帧）+ 单帧等待超时 + 总超时，失败也写 `run.log`。

### 导出给 UniDriveVLA

```powershell
python scripts/export_b2d_frames.py --recording runs/six_cam_001 `
  --out runs/b2d_export_001 --command LANE_FOLLOW
```

输出是 UniDriveVLA 离线脚本直接可读的 `bench2drive-frame-XXXXX/{ego.json, rgb_*.jpg}`。已完成往返校验：从 Bench2Drive `00050` 反向构造校巴录制再导出，`x/y/speed/theta/command` 与原帧完全一致，六路图均为 1600×900。

### 坐标与编码（重要）

| 项目 | 校巴/本仓库 | Bench2Drive / UniDriveVLA | 转换 |
|---|---|---|---|
| 车体系 | `x` 前、`y` 右 | `x` 右、`y` 前 | `(x_bus, y_bus) = (y_b2d, x_b2d)`，符号需用已知点实测 |
| 朝向 | CARLA yaw（度） | `theta`（弧度） | `radians(yaw)` |
| 车速 | m/s | m/s | 直接使用 |
| 指令 | 语义标签 | 原始码 1–6（模型内部再 −1） | `TURN_LEFT=1 … CHANGE_LANE_RIGHT=6` |
| 图像 | 640×360 | 1600×900 | 导出时 LANCZOS 放大，`manifest.json` 记录倍率 |

内参：B2D 离线脚本用固定矩阵（前 `fx=1142.5`、后 `fx=560`），**校巴接入时必须替换成自己的标定**；缩放图像时投影参数需同步缩放。

## 已知问题

1. **本机 CARLA 相机渲染不出帧**（2026-12-06 排查）：服务端 tick 正常（~16 fps）、窗口存在，但单路 RGB 只投递 1–3 帧后静默；`Town10HD_Opt` 与 `undergarden_real` 均复现。UE4 Editor 路线 10 分钟未起 RPC。修复方向：在桌面会话把 `CarlaUE4-Win64-Shipping.exe` 指定为「高性能 NVIDIA 处理器」。
2. **加速度/角速度**：`record_six_cam.py` 暂未采集，导出时显式填 0 并在 `manifest.json` 标注，不是静默伪造。
3. **相机标定**：`bus-proposed-v2` 是提案值，未实测。
4. **六路 BEV 闭环**：当前是可复跑的离线 Draft，`Observation` 仍是单图；六路 → VLA 走「录制 → 导出 → 离线推理」链路，不经过 BEV 融合。

## 版本来源

- `main`：`fbab855`（PR #14，六路 CameraSpec / 自车状态 / 12 m 校巴资产）
- VLA 决策底座：`origin/docs/c-stage-delivery`（`ee0b75a`）中的 39 个文件（`bev/`、`temporal/`、`agent/inference.py`、`perception/measurement.py`、`vla/rule_temporal.py`、记录/重放与文档测试）
- 本地补充：下园地图与穿梭车改动、`campus_vla/metrics.py` 的两个校验键、`scripts/record_six_cam.py`、`scripts/export_b2d_frames.py`

## 待办

- [ ] 修好本机相机渲染，录出六路连续同帧样本
- [ ] 用已知点核对 `(x_bus, y_bus) = (y_b2d, x_b2d)` 的符号
- [ ] 替换 Bench2Drive 固定内参为校巴实测标定
- [ ] 六路实拍数据跑通 UniDriveVLA 离线轨迹
- [ ] 旁路验证（现有控制器开车，VLA 只记录）后再做闭环
