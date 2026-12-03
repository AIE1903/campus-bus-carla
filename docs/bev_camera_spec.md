# 校巴六路相机规格（提案 `bus-proposed-v2`）

> **状态：提案值，不是标定结果。** 装车实测后必须换新版本号替换。
> 本页对应 12-01 阶段报告里「仿真／A：提供六份真实、版本化 `CameraSpec`」
> 的第一版交付：先给出按 12 m 校巴推导、可审查、可复现的提案，
> 再用 [verify_bev_rig.py](../scripts/verify_bev_rig.py) 在 CARLA 里核对。

## 1. 范围与相关文件

| 文件 | 作用 |
|---|---|
| [camera_specs.py](../campus_vla/sim/camera_specs.py) | 六路提案值、`bus_camera_specs()`、`validate_specs()` |
| [ego_state.py](../campus_vla/sim/ego_state.py) | 自车位姿／速度／加速度、100 m 任务进度状态机 |
| [verify_bev_rig.py](../scripts/verify_bev_rig.py) | CARLA 实测：尺寸／帧号／时刻／朝向／FPS／延迟 |
| [test_camera_specs.py](../tests/test_camera_specs.py) | 提案与校验的纯 Python 用例 |
| [test_ego_state.py](../tests/test_ego_state.py)、[test_mission_progress.py](../tests/test_mission_progress.py) | 位姿与任务反馈用例 |

六路按 [contracts.py](../campus_vla/sim/camera_specs.py) 的 `CAMERA_LAYOUT`
顺序返回，id 为 `front`、`rear`、`left_front`、`right_front`、
`left_rear`、`right_rear`。`validate_specs()` 的返回值也按这个顺序排列，
调用方不需要再排序。

## 2. 坐标与角度约定

与 `bev.contracts.EGO_COORDINATE_FRAME = "ego_x_forward_y_right_z_up"` 一致：

- 原点：车辆 actor 原点（地面、车身水平中心）；
- `+x` 向前，`+y` 向右，`+z` 向上；
- 平移单位米，角度单位度；
- `yaw=0` 指向 `+x`，`yaw=90` 指向 `+y`（CARLA 约定）；
- `pitch` 为负表示低头；
- `roll` 固定 `0.0`：共享测量模型（`CameraSpec.pinhole()`）只支持 `roll=0`。

`pitch`/`yaw` 是**相对车体**的安装角。相机通过 `attach_to=vehicle` 挂到车上，
CARLA 会把车体位姿乘上去；因此记录里读到的世界系角度还要叠加车辆自身的
roll/pitch/yaw，不能直接当作安装角。

## 3. 提案值

车身按 **12 m（长）× 2.55 m（宽）× 3.2 m（高）** 校巴、车顶支架再抬高
0.10 m 推导，安装平面高度 `z = 3.95 m`。分辨率 640×360，FOV 110°（水平）。

| camera_id | mount_role | x (m) | y (m) | z (m) | yaw (°) | pitch (°) | FOV (°) | 朝向 |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `front` | `front_roof` | 5.00 | 0.00 | 3.95 | 0 | -19 | 110 | 前 |
| `rear` | `rear_roof` | -5.00 | 0.00 | 3.95 | 180 | -15 | 110 | 后 |
| `left_front` | `left_front_roof` | 4.20 | -1.50 | 3.95 | 180 | -12 | 110 | 后 |
| `right_front` | `right_front_roof` | 4.20 | 1.50 | 3.95 | 180 | -12 | 110 | 后 |
| `left_rear` | `left_rear_roof` | -4.20 | -1.50 | 3.95 | 0 | -12 | 110 | 前 |
| `right_rear` | `right_rear_roof` | -4.20 | 1.50 | 3.95 | 0 | -12 | 110 | 前 |

`y_m` 的符号：左侧为负、右侧为正（`+y` 向右）。

### 取值理由

- **前视与既有单目链路对齐**：`front` 的 FOV 与 pitch 直接取
  [config.py](../campus_vla/config.py) 的 `CAMERA_FOV=110`、
  `CAMERA_PITCH_DEG=-19`。前视是当前测距/控制的主链路，提案不能悄悄改它的
  内外参；`tests/test_camera_specs.py` 会检查这两个值没有漂移。
- **侧面成对、对向安装**：`left_front`/`right_front` 朝后，
  `left_rear`/`right_rear` 朝前。单侧两台相机对向看，12 m 车身中段由两边
  重叠覆盖；如果把四台侧面相机都朝外，车身中段反而会出现缝隙。
- **俯仰角**：前视 -19° 沿用 config（相机高 3.95 m 时画面下缘约看到 2.1 m
  处地面）；后视 -15°；侧面 -12°——侧面要看得更远，避免 12 m 长边中段
  掉出画面下缘。
- **安装位置**：纵向留出约 1 m 的保险杠/支架余量；横向 `±1.50 m` 对应
  2.55 m 车宽内收约 0.095 m 的车顶纵梁。
- **FOV 110°**：与 config 一致，保证共享测量模型只有一套焦距口径；
  代价是画面边缘畸变较大，见「已知限制」。

## 4. 与 BEV 契约的兼容处理

1. **优先复用契约类**：`camera_specs.py` 先尝试
   `from ..bev.contracts import CameraSpec, CAMERA_LAYOUT, DEFAULT_CAMERA_IDS`；
   成功时 `bus_camera_specs()` 返回的就是 `bev.contracts.CameraSpec`，
   可直接传给 `bev.rig.validate_rig()` 或 `CarlaEnv(bev_specs=...)`。
2. **导入失败才用后备类**：只有契约模块不可用时，才退回本模块的
   `FallbackCameraSpec`。字段名、默认值、`as_dict()` schema 与契约一一对应，
   并有测试比对 `dataclasses.fields()`。
3. **校验逻辑复刻**：`validate_specs()` 不 import `bev.rig`（避免在契约缺失时
   二次失败），而是复刻 `validate_rig` 的检查并补上契约没检查的两项：
   - id 六路齐全、不重复、无契约外相机；
   - `mount_role` 必须是契约角色；
   - `roll_deg == 0`；
   - `z_m > 0`；
   - yaw 与 `CAMERA_LAYOUT` 的 forward/backward 约定一致（±60° 容差）。
4. **版本可区分**：提案统一 `config_version="bus-proposed-v2"`，
   与 C 侧占位 `placeholder-v1` 明确区分。记录里看到版本号就能判断
   这批数据是不是标定结果。

## 5. 在 CARLA 里实测并替换

### 5.1 先跑探针

```bash
python scripts/verify_bev_rig.py --frames 60 \
    --json-out runs/bev_rig/report.json \
    --png-dir runs/bev_rig/png
```

脚本做的事：

1. 连接 CARLA，切同步模式、固定步长（默认 0.05 s）；
2. spawn 一辆自车（优先 `vehicle.*bus*`，没有就用 `european_hgv` 替身）；
3. 按 `bus_camera_specs()` spawn 六路 RGB 相机并挂到车上；
4. 采 N 帧，逐路检查：
   - 图像尺寸是否等于规格；
   - 帧号是否连续、六路帧号集合是否一致；
   - 图像 `timestamp.elapsed_seconds` 与仿真时刻的偏差；
   - 相机世界朝向减去车辆朝向，是否等于规格里的 yaw/pitch/roll；
   - 安装点是否在当前车辆包围盒内（CARLA 替身车比 12 m 校巴短，
     这里通常会给出警告）；
5. 输出每路仿真 FPS、墙钟 FPS、回调延迟和首帧 PNG。

`--help` 不连接 CARLA；脚本顶层也没有 `import carla`。

### 5.2 读报告，定实测值

- `cameras.<id>.images.shapes` 必须是 `[[640, 360]]`；
- `cameras.<id>.timing.max_timestamp_error_s` 应在 1 ms 以内；
- `cameras.<id>.orientation.yaw_error_deg` 应小于 1°；
- `cameras.<id>.mount_fit.outside_by_m > 0` 说明当前车辆不是 12 m 校巴，
  不能拿这次结果当作真实安装位；
- `latency_ms` / `wall_fps` 是渲染开销的实测基线，换机器要重跑。

### 5.3 替换数值的纪律

1. 在 [camera_specs.py](../campus_vla/sim/camera_specs.py) 里保留
   `_PROPOSED_MOUNTS` 作为对照，新增实测表（例如 `_MEASURED_MOUNTS`）
   和新的构造函数；
2. 版本号换成实测版本，例如 `bus-measured-2026-12-08`；
3. 不要复用 `bus-proposed-v2`，也不要在原表上静默改数字——历史记录必须能
   区分「提案」和「实测」；
4. 实测报告 JSON、PNG 与运行日期写进当轮交付记录。

前视相机的离地高度和俯仰还可以用
[calibrate_camera.py](../scripts/calibrate_camera.py) 交叉核对：它会把
CARLA 读数、检测框底边和地面假设测距摆在一起比较。

## 6. 已知限制

- **CARLA 0.9.16 没有 12 m 校巴蓝图。** 现有最长的是
  `carlamotors.european_hgv`（7.94 × 2.89 × 3.46 m）。按 12 m 推导的
  `x=±5.0` 会超出替身车头/车尾；`verify_bev_rig.py` 的 `mount_fit`
  会给出警告。替身车上的画面、重叠区和安装位不能当作真实校巴结论。
- **没有真实标定。** 高度只按「车顶 3.2 m + 支架 0.10 m」估算；
  悬挂压缩、载重、支架实际高度都会让 `z` 变化，必须实测。
- **中央盲区没有消除。** 车顶环视离地约 3.95 m，画面下缘最近地面约
  2.1–2.7 m；紧贴车身正下方仍是盲区，不能宣称「无死角」。
- **侧面相机内缘会拍到自己车顶。** 相机内收在车顶纵梁上，近距离图像
  底部会出现本车车顶/行李架；真实安装可考虑外移或加高支架。
- **110° 边缘畸变未评估。** 水平 FOV 110° 时画面边缘拉伸明显，
  YOLO 在边缘的召回没有验证；本提案不声称六路都能稳定检出。
- **横向覆盖与重叠区未验收。** 12 m 车身中段的重叠宽度、
  路口场景的角点盲区都还没有实测数据。
- **提案朝向沿用 11-30 约定**（前/后朝外，侧面成对向内），
  若装车后改为四角朝外，必须整体换版本并重跑探针。

## 7. 自车状态与任务反馈

同一轮交付里的 [ego_state.py](../campus_vla/sim/ego_state.py) 提供：

- `EgoState`：`timestamp`、`frame`、`x/y/z`、`roll/pitch/yaw`、
  `speed_mps`、`accel_mps2`、`mission_distance_m`、`mission_progress`；
- `ego_state_from_actor(vehicle, mission=None)`：从 actor 的
  `get_transform()`／`get_velocity()`／`get_acceleration()` 整理读数，
  不 import carla；
- `MissionProgress(target_m=100.0)`：累计里程只增不减，处理重复更新、
  传感器回退和超调；`progress` 钳在 `[0, 1]`，`overshoot_m` 单独记录。

读取 `EgoState` 不会推进任务进度；推进必须显式调用
`mission.update(distance_m)`，避免同一帧被读两次就重复计程。

## 8. 验证命令

```bash
python -m pytest -q tests/test_camera_specs.py \
                      tests/test_ego_state.py \
                      tests/test_mission_progress.py
python scripts/verify_bev_rig.py --help
python scripts/check_encoding.py docs/bev_camera_spec.md
```

纯 Python 用例不需要 CARLA、GPU 或 OpenCV；只有真正采集时才需要
`carla` 客户端与渲染中的服务端。
