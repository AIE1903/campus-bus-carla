# campus-bus-carla — 校巴自动驾驶：CARLA + VLA

在真机之前，先在一个**真实的校园场景**里把「相机 → 感知 → 决策 → 控制」闭环跑通。

- **地图**：把学校的 LG600 三维模型（glb）导入 CARLA 源码版，生成可加载、可行驶的自定义地图
- **车辆**：CARLA 自带重型卡车 `european_hgv` 当校巴替身（CARLA 0.9.16 没有 bus 蓝图）
- **感知**：YOLO 检测 + 单目地面假设测距，**只看图像，不读真值**
- **决策**：固定规则（这是留给 VLA 的位置）
- **评估**：五类指标，口径对齐课程 proposal §4.2

> 本仓库的第一目标是「把闭环跑通」，不是「把模型调好」。默认适配器 `yolo_rule`
> 是一版能真实工作的基线；换 VLA 只改一行 `--adapter`。

---

## 快速开始

### 1. 环境

CARLA 官方只支持 **Python 3.7–3.12**，且 **Python 版本必须和 CARLA 预编译的客户端
wheel 一致**（我们是 3.11）：

```powershell
conda create -n carla-vla python=3.11 -y
conda activate carla-vla

# RTX 5060 是 Blackwell(sm_120)，必须 cu128，否则 CUDA 加载不了
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
pip install -r requirements.txt
pip install carla==0.9.16        # 版本必须和服务器一致
```

### 2. 地图

**导入**自定义地图必须有 **CARLA 源码版**（打包版没有 Unreal 编辑器）。
完整流程和踩过的坑见 [`docs/campus-import-report.md`](docs/campus-import-report.md)，
最短操作路径见 [`maps/README.md`](maps/README.md)。

已经编译好的话，直接用我们导出的地图启动（着色器缓存过后约 60 秒）：

```powershell
& "D:\UE4\Engine\Binaries\Win64\UE4Editor.exe" `
    "D:\carla\Unreal\CarlaUE4\CarlaUE4.uproject" `
    "/Game/map_package/Maps/LG600/LG600" `
    -game -carla-server -windowed -ResX=960 -ResY=540 -quality-level=Low
```

#### 没有这张图怎么办

**只跑算法的话不需要校园图**，用官方地图一样能测全部五类指标：

```powershell
python scripts/run_demo.py --town Town10HD_Opt --scenario free_drive --adapter yolo_rule
```

#### 校园图能不能分发给队友（已验证：目前不行）

结论先说：**cook 出来的地图，在官方 0.9.16 打包版上加载不进去。**

验证过程（`runs/campus_map/packaged_*.png` 有截图）：

1. 用 `-run=Cook` 把地图 cook 出来 → 220 MB / 698 个文件，成功
2. 拷进官方打包版 `CARLA_0.9.16/CarlaUE4/Content/map_package`
3. `client.get_available_maps()` **能列出 `LG600`**（资源被发现了）
4. 但启动后画面是 **Town10HD**，不是校园；三种参数形式
   （位置参数全路径 / `-map=` / 短名 `LG600`）都是同一结果
5. 对照组：用打包版自带的 `/Game/Carla/Maps/Town05` 启动 → **正常加载 Town05**
   → 说明地图参数是生效的，问题出在我们的地图资源本身

**原因**：本仓库用的 CARLA 源码是 `ue4-dev @ 33441fe`，比 0.9.16 发行版**新**。
cook 出来的资源带的是新版本的包格式，0.9.16 的打包程序读不了。
客户端 API 版本也对不上（`33441fe` vs `0.9.16`），连 RPC 都会断言失败。

**所以现在只有两条路**：

| 方案 | 队友要下多少 | 代价 |
|---|---|---|
| A. 用与我们一致的源码自行编译 | 约 100 GB + 数小时 | 已验证可行，但重 |
| B. 用官方 0.9.16 打包版 + 官方地图 | 18 GB | 只能跑算法，**没有校园图** |

彻底解决要么把这份 cooked 地图用 0.9.16 的源码重 cook 一遍，要么用本仓库的源码
`make package` 打一个配套的包分发出去（体积约 15–20 GB）。两种都还没做。

### 3. 跑一次闭环

```powershell
python scripts/run_demo.py --scenario straight_static --adapter yolo_rule --duration 40
```

`--town` 不传时用服务端当前已加载的地图（自定义地图必须这样）。

### 4. 看结果

```powershell
python scripts/run_eval.py runs/<run_id>          # 指标 + 场景期望校验
python scripts/summarize_run.py runs/<run_id>     # 逐帧时间线
python scripts/annotate_run.py runs/<run_id>      # 在录好的图上重画检测框
```

产物在 `runs/<run_id>/`：`frames.jsonl`（逐帧真值 + 感知 + 动作）、`images/`（JPEG）、
`meta.json`、`summary.json`。

---

## 结构

```
scripts/run_demo.py              入口
  │
  ├── campus_vla/sim/            仿真层（CARLA 相关的一切）
  │     world.py      同步世界 / 自车 / 相机 / 真值
  │     scenario.py   读 yaml、摆目标、触发、完成判定
  │     traffic.py    Traffic Manager 背景车流
  │
  ├── campus_vla/perception/     感知层（像素 → 米）
  │     yolo.py       检测 → Detection
  │     camera.py     单目地面假设测距
  │
  ├── campus_vla/vla/            决策层（观测 → 动作）
  │     base.py       ★ 契约：Observation / Action / VLAAdapter
  │     rule_yolo.py  ★ 现在在用的适配器
  │     rules.py      纯规则控制器（不依赖感知）
  │     mock.py       吃真值的冒烟适配器
  │     registry.py   build("yolo_rule")
  │
  ├── campus_vla/agent/loop.py   主循环：异步推理 + hold-last
  │
  └── campus_vla/                记录与评估
        recorder.py   逐帧落盘
        metrics.py    五类指标（纯函数，可脱机重算）
        config.py     所有可调参数集中于此
```

### 一次 tick 的顺序

```
env.tick(action)
  → 应用控制、world.tick()、取相机图、算真值（保险杠→目标表面）
runtime.update(now)
  → 行人走动、触发判定、完成判定
recorder.write(result, action)
  → frames.jsonl + 每 5 帧存一张图
若上一帧的推理回来了 → 换动作；没回来 → 沿用（hold-last）
空闲 → 把 Observation 丢给线程池跑 adapter.act()
```

---

## 三个关键设计

**① 契约先行。** 上层只认 `Observation` / `Action`，模型原始输出由适配器翻译。
换模型 = 新增一个适配器文件 + 改一行 `--adapter`。理由见
[`docs/vla-contract.md`](docs/vla-contract.md)。

**② 真值与感知严格分离。** `Observation.extra` 里确实带真值，但**只有 `mock` 允许读**
——它是验证管线通不通的冒烟工具。`rule_yolo` 只看像素。记录里
`perception_distance_m` 和 `truth_distance_m` 是两个字段，`data_src` 标明这组数是不是真值算的。

**③ 异步推理 + hold-last。** 控制跑 20 Hz，但 YOLO 一次 19–142 ms。推理不阻塞循环，
同一时刻最多一个在飞，没回来就沿用上一次的动作。代价是**有效控制频率约 5–7 Hz**，
这个数字写在指标里（`held_frames`），不假装是 20 Hz。

---

## 场景

`scenarios/*.yaml` 是纯数据，不含代码。加一个测试场景不用改 Python：

| 场景 | 考什么 | 期望 |
|---|---|---|
| `free_drive` | 空路巡航 120 m | 不停车、不碰撞、跑完 |
| `straight_static` | 正前方静止障碍 | 停车间隔 0–10 m、无碰撞 |
| `obstacle_off_lane` | 障碍在车道外 | **不停车**（误停 0 次） |
| `pedestrian_crossing` | 行人横穿 | 停车让行、不碰撞 |
| `dynamic_traffic` | TM 驱动的 12 辆背景车 | 不碰撞、跑完 |
| `scan_matrix` | 速度 × 距离参数扫描 | 批量实验 |

---

## 指标（`metrics.py`）

纯函数，不碰 IO、不依赖 numpy/cv2/yaml，所以能脱机重算、能单测。

| 指标 | 口径 |
|---|---|
| `stopping_clearance_m` | 前保险杠中点 → 最近目标**表面**（不是中心距） |
| `brake_latency_ms` | 危险出现 → 下达减速指令 |
| `brake_to_standstill_ms` | 下达指令 → 真正停住 |
| `false_stop_count` | 无真实危险的停车次数 |
| `collision` | CARLA 碰撞事件（不用距离阈值代理） |
| `first_detection_distance_m` | 感知第一次报出目标时真值有多远 |
| `perception_error_m_*` | 测距偏差（感知 − 真值） |
| `missed_hazard_frames` | 真值已经很近、感知却没报的帧数 |

---

## 实测结果（校园图 LG600，`straight_static`）

```
停车间隔   2.20 m        首次检测  32.95 m
制动响应   0.0 ms        测距偏差  0.89 m（最大 1.92）
指令→停稳  1500 ms       漏检      11 帧
误停/碰撞  0 / 无        场景期望  全部通过
```

| 场景 | 结果 |
|---|---|
| `free_drive` | ✅ 通过（120.2 m，0 次误停） |
| `straight_static` | ✅ 通过 |
| `obstacle_off_lane` | ✅ 通过（120.1 m，正确忽略道外目标） |
| `dynamic_traffic` | ✅ 通过（120.2 m） |
| `pedestrian_crossing` | ⚠️ 未通过：误停 1 次，首次检测偏晚（7.7 m） |

---

## 相机怎么装的

装在车顶前缘「额头」（自动驾驶激光雷达的常见位置），不是挡风玻璃中部。

| 参数 | 值 | 为什么 |
|---|---|---|
| 安装位置 | `roof`，车顶 +0.1 m，距车头 0.1 m | 挡风玻璃中部会拍到雨刷；退后 1 m 会拍到自己的车顶 |
| 水平 FOV | 110° | 90° 时地面最近可见 4.66 m，停车线在 6 m，余量太小 |
| 俯角 | −19° | 天空占 28.6%（目标 25–30%），地面最近可见 2.24 m |

**相机高度必须传给感知层**：单目测距 `d = f·H/(v_bottom − v_horizon)` 里的 `H`
就是它，俯仰还会移动地平线。只改仿真侧不改感知，距离会错同样的倍数。

调参用 `scripts/camera_geometry.py` 算盲区和天空占比。

---

## 已知限制

- **CARLA 0.9.16 没有 bus 蓝图**：用 `european_hgv`（7.94×2.89×3.46 m）当校巴替身
- **近距离盲区约 2.2 m**：目标贴到车头后相机会看不见，靠「近距离丢失 = 锁死制动」处理
- **锁死 10 秒后会重新试探**：给横穿行人场景留的恢复通道；静态障碍场景会再往前挪
- **YOLO 只认 COCO 80 类**：货柜、路障认不出来，场景里的障碍物必须是车/行人/自行车
- **远距离测距不准**：误差随距离增长，15 m 内可信
- **语义分割不可用**：导入的网格全部归在 `Terrain` 一类
- **行人 AI 导航不可用**：缺 `FBX2OBJ.exe`，`controller.ai.walker` 用不了
- **推理和 CARLA 抢 GPU**：8 GB 显存只能跑 CARLA + 小模型

---

## 目录

```
campus_vla/          代码（见上面「结构」）
scenarios/           场景即考卷
scripts/             run_demo / run_eval / summarize_run / annotate_run /
                     calibrate_camera / camera_geometry / 地图导入工具
docs/                campus-import-report.md（地图导入全流程）
                     vla-contract.md（为什么要这层契约）
tests/               纯 Python 单测，不需要 CARLA（38 个）
maps/                LG600.xodr（路网）+ LG600_environment.fbx（几何源文件）
```

## 换一个 VLA

1. 在 `campus_vla/vla/` 下新建 `my_model.py`
2. 实现 `VLAAdapter` 的三个成员：`name` / `reset()` / `act(obs) -> Action`
3. 用 `@register("my_model")` 装饰
4. `--adapter my_model`

参考 `campus_vla/vla/mock.py`。
