# 六相机 BEV 契约、离线实现与真实运行入口

**状态：六路采集、逐路检测调度、同帧融合、Recorder 与只读 Agent 观测已有真实运行样本；相机标定、融合覆盖、误差、耗时及控制收益尚未完成验收，公共契约仍待 B、仿真／A、D 审查。**
**范围：公共类型、同步、共享测量、同帧融合、结构化输出、SVG、真实运行入口与评估。自车轨迹生成与跟随不属本契约。**

## 1. 已锁定的边界

- 采用六相机、目标级几何 BEV，不新增整图 IPM 或学习型 BEV，不替换 `yolo_rule`。
- 固定 ID 与概念方向：`front` 朝前、`rear` 朝后、`left_front／right_front` 朝后、`left_rear／right_rear` 朝前。
- 车体系为 `x` 向前、`y` 向右、`z` 向上，平移单位为米；图像 `u` 向右、`v` 向下；角度采用 CARLA 度数约定，负俯仰向下。
- 精确安装值必须来自仿真实际 `CameraSpec`，概念方向不是标定结果。
- 首版复用 `PinholeCamera` 和 `measure_detection`，只支持 `roll=0`。非零 roll 会明确报错，不能仅靠坐标矩阵补救。
- BEV 使用 `raw_distance_m／raw_lateral_m`，裁切后的 `distance_m／lateral_m` 仍只属于控制保护层。

## 2. 本地模块

| 模块 | 责任 |
| --- | --- |
| `campus_vla/bev/contracts.py` | `CameraSpec`、`CameraFrame`、`MultiCameraFrame`、`EgoPose` 与六路布局 |
| `campus_vla/bev/sync.py` | 按目标 CARLA 帧号精确选帧，输出 `complete／incomplete` 和排除原因 |
| `campus_vla/bev/geometry.py` | 相机地面坐标与自车地面坐标的旋转、平移及合成投影 |
| `campus_vla/bev/fusion.py` | 每路共享测量、同帧去重、来源追溯、JSON 样本与摘要 |
| `campus_vla/bev/render.py` | 自车、相机位置／视场、融合目标及状态的 SVG 展示 |
| `campus_vla/bev/runtime.py` | 先精确同帧筛选、再逐路检测；检测异常留痕；真值仅在融合后用于评估 |
| `campus_vla/sim/world.py` | 默认关闭的六路 RGB 采集与目标帧组、自车位姿反馈 |
| `campus_vla/recorder.py` | `bev/samples.jsonl`、可选六路 PNG 引用和写盘统计 |
| `scripts/run_bev.py` | 真实六路 YOLO／融合／真值对照入口，不接入默认控制分支 |
| `tests/test_bev.py` | C 侧合成、故障、调度、记录和产物测试；不占用 B 的多相机语义测试文件 |

公共 `Observation` 未改；`AgentLoop` 仅增加可选位姿 extra。真实运行入口仍是独立感知／评估分支，不代表六路真实闭环或公共契约批准。

## 3. 同步与降级语义

1. `MultiCameraFrame.target_frame` 是目标世界 snapshot 帧号，每路必须存在相同 `sensor_frame`。
2. 每路 `sim_timestamp` 必须与目标仿真时刻一致；当前不另设时间容差。
3. 输入可以乱序到达，选择器按帧号查找，而不是按列表位置或“每路最新帧”配对。
4. 缺帧、只有旧帧、目标帧未到、重复目标帧、无效帧、配置版本不一致或时刻不一致均输出 `incomplete`；全部候选帧身份和目标帧的实际时间差仍保留在同步摘要中。
5. `detections_not_run` 与空检测列表不同：前者是不完整输入，后者表示检测器已运行且没有检测结果。
6. 同步或检测输入不完整时不输出融合对象，避免把部分结果误当成“六路均无目标”。后续若增加部分展示，必须继续带 `incomplete` 标记。
7. `EgoPose` 只承载自车定位，不承载障碍物真值。

## 4. 融合语义与限制

- 每路检测按枚举得到帧内 `detection_index`，融合对象使用 `frame_local_object_id`；二者都不是跨帧 `track_id`。
- 首版只融合同一帧、同类别、车体系距离不超过 `merge_distance_m` 的检测。
- 一个融合对象最多采纳每路相机的一份检测，避免同一路相邻双框被直接合并。
- 匹配到多个候选时选择距离当前簇均值最近者，再按确定顺序输出。
- 融合位置为源检测车体系坐标的算术均值，方法记录为 `class_constrained_mean_centroid_v1`；阈值与源身份随结果保存。
- 单路独有目标保留；无有效几何的检测保留在原相机测量中，`bev_x_m／bev_y_m` 为 `null`，不得填 0。
- 近距离真实双目标仍可能被误合并，远距离、遮挡和框底边误差也仍存在。阈值必须用重叠区样例审查，不能宣称已经解决去重或覆盖问题。

## 5. 数据产物接口

`Recorder.write_bev()` 把 `BevResult.as_dict()` 写入 `runs/<run_id>/bev/samples.jsonl`，包含：

- 样本／目标帧身份、状态、自车位姿、实际 `CameraSpec` 和六路同步摘要；
- 每路原始检测、接地点、原始／控制测量、无效原因及车体系坐标；
- 融合对象、源相机、源检测、融合方法和置信度；
- 每路检测耗时（由调用方实测传入）、同步与融合耗时。

`BevResult.summary_dict()` 提供数量、合并来源数、错误和耗时摘要。`write_bev_svg()` 输出对应 SVG，并返回实际绘图耗时。`run_bev.py` 汇总完整／不完整样本、检出、融合、真值匹配、错误和检测耗时；`--record-images` 保存六路 PNG 引用，丢图进入 `image_writer` 统计。真值和匹配误差作为 `truth_objects／evaluation` 附加在融合结果之后，不参与在线检测或融合。生成文件继续放本地 `runs/`，不进入 Git。

## 6. 给各成员的审查／依赖清单

### B

- 审查共享测量的每路独立性、接地点、类别／置信度、裁切分离与无效原因。
- 在自己的 `tests/test_multicamera_semantics.py` 补检测语义和视觉方向用例，不改旧单相机契约测试。
- 审查 `merge_distance_m`、同相机不合并、跨相机同类去重和单路独有目标是否符合实际重叠视野。
- 用真实图像核验前／后／侧向方向、覆盖空洞、检测召回和 SVG 来源标注；离线合成测试不能替代这一步。

### 仿真／A

- 从实际安装提供六份版本化 `CameraSpec`，包括 `x／y／z`、roll／pitch／yaw、宽高和 FOV；首版安装保持 roll 为 0。
- 在传感器回调保留 `camera_id／image.frame／image.timestamp／config_version`，提供目标世界 snapshot 和实际 RGB／图像引用。
- 不使用“每路取最新”代替同帧选择；提供与目标帧同刻的 `EgoPose`。
- 核验实际安装方向、渲染／采集开销和 reset 清理；真实传感器接入仍属后续公共改动。

### D／评估

- 确认 `samples.jsonl`、摘要、失败与降级字段能否支持独立复算。
- 准备 `straight_static`、`obstacle_off_lane`、`pedestrian_crossing` 的固定场景／seed 和全部运行清单。
- 前方／前侧向定量真值与后方／正侧向视觉核验分开；现有后方真值缺口未由本草案解决，无法比较时记 `N/A`。
- 确认误差参考点、目标匹配和覆盖／耗时指标；障碍物真值不得进入在线检测或融合。

## 7. 验证与尚未完成

```bash
python -m pytest -q tests/test_bev.py
python -m pytest -q
python scripts/check_encoding.py docs/bev-contract.md
python scripts/verify_bev_rig.py --frames 60 --json-out runs/bev_rig.json
python scripts/run_bev.py --scenario bev_surround --frames 30 --record-images --svg
```

默认四方位场景按索引尝试地图出生点。目标碰撞时保留整套四目标布局并换一个出生点。
可用 `--spawn-index` 固定已验证点，`--spawn-attempts` 限制搜索次数。`meta.json` 记录最终索引和被拒绝的位置。
采集使用 CARLA `SensorData.timestamp` 的浮点仿真时间，取前三个 tick 的实际相机帧与当时的自车位姿、目标真值配对。三帧延迟写入 `meta.json`，迟到缺帧仍保留缺失状态。
显式 `--record-images` 时，六路 PNG 在队列满时等待写盘（单张最多 30 秒）；普通控制循环的异步写图也默认背压。只有显式超时才允许丢图；丢图、写盘错误或收尾后 `written != submitted` 均使 BEV 退出码为 1。

尚待公共审查和真实联调：实际安装外参、真实六路逐帧同步与图像、逐路 YOLO 检出、真实覆盖／误差／耗时、后方真值扩展以及三类 CARLA 场景。`bus-proposed-v2` 仍是提案值，不是实测标定。不得把合成测试、假检测器调度测试或纯 Python 通过写成真实六相机闭环已完成。

## 8. world 接线进度（2026-12-01）

已落地（默认关闭，不影响现有单相机路径）：

- `campus_vla/bev/rig.py`：六路 `CameraSpec` 构造、契约顺序与朝向校验、同帧帧组组装、缺帧统计；纯函数，不依赖 CARLA。
- `CarlaEnv(bev_rig=True)`：按 spec spawn 六路 RGB 相机，回调各自绑定 `camera_id`，保留 `image.frame`／`image.timestamp`／`config_version`。
- `CarlaEnv.multi_camera_frame(frame_delay=...)`：读取指定历史 tick 的缓存帧与同 tick `EgoPose`，完整性仍由 `bev.sync` 判定。
- `CarlaEnv.bev_capture_report()`：记录本帧哪些相机有画面、哪些缺；缺帧不得等同于"没有目标"。
- `tests/test_bev_rig.py`：纯 Python 用例覆盖顺序、朝向、重复／缺失／契约外 id、帧组组装、键不匹配、延迟帧与规划图身份。

**仍缺、且必须由仿真侧给真值后才能算完成：**

| 项 | 负责人 | 状态 |
|---|---|---|
| 真实安装位／外参 | 仿真侧 | 默认仍为 `placeholder-v1`；`run_bev.py` 显式用 `bus-proposed-v2` 提案值，两者都不是实测标定 |
| 多路 YOLO 调度与融合 | C | 代码与假检测器测试已完成；真实检出待跑 |
| Recorder 正式接入 | C（字段经 D 审） | `samples.jsonl`、PNG 引用和汇总已实现；字段仍待 D 审 |
| 真实覆盖／误差／耗时 | C＋仿真 | 未做；需要真实六路画面才能谈覆盖 |

结论不变：**采集、检测、融合和记录代码已就位，但本分支没有跑过真实六路，不得写成"真实六相机 BEV 已完成"。**

## 9. 严格同帧录制与只读 Agent 接线（2026-12-07）

- `bev/history.py::CameraHistory` 统一保存每路最近 8 帧；`CarlaEnv.multi_camera_frame_at()` 仍由 `bev.sync` 判定完整性，`assemblable_frames()` 只列可凑齐六路的帧号。
- `scripts/record_vla_log.py` 对每个历史帧读取其**自身仿真时刻和同帧位姿**，不以当前 tick 替代。图像默认有界队列背压；manifest 分别记录帧数、图片数、丢图和写盘错误，任一图像不完整或整包无有效帧都返回非零。
- `run_mission.py --bev-readonly` 通过 `ReadonlyBevBridge` 把融合目标、同步状态和来源写入 `Observation.extra["bev"]`，同时落到 `inferences.jsonl` 与 `bev/samples.jsonl`。该上下文 `control_role=observation_only`，不改变 Action；`--bev-record-images` 可额外保存六路 PNG。
- 上述接线只有纯 Python 与假运行时验证。真实六路齐全率、覆盖／误差、端到端延迟和资源占用仍须在 CARLA 复测；外参提案值不得写成标定值。

