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

## 下园地图与四站试跑

已发布适用于 **CARLA 0.9.16 Windows 打包版**的下园地图包。可以用现有的官方打包版查看场景，或试跑从 Road 16 到 Road 10 的四站单程。[下载安装和试跑说明](docs/UNDERGARDEN_WINDOWS.md)

## 快速开始

> 第一次部署、或者要交给别人 / 别的 agent 执行，请看
> [`docs/DEPLOY.md`](docs/DEPLOY.md) —— 那里有逐条命令、每步的验证方法和故障排查表。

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

#### 校园图怎么给队友（已验证：**只传 221 MB**）

**结论：队友用官方 CARLA 0.9.16 + 我们这份 221 MB 的地图就够了，不用传十几 GB。**

证据：`runs/campus_map/official_final_verified.png` —— 那是**官方 0.9.16 打包版**
的窗口截图，跑的就是我们的校园图。`official_with_our_cooked_town.png` 是配套的
对照实验（把我们 cook 的 Town10HD_Opt 覆盖进官方包，也能正常渲染）。

队友需要的东西：

| 项 | 来源 | 大小 |
|---|---|---|
| CARLA 0.9.16 打包版 | 官方下载（本来就要下） | 18 GB |
| cooked 的 `map_package/` | 我们提供 | **221 MB** |
| `maps/LG600.xodr` | 本仓库 | 1.8 KB |

**已验证到什么程度**（2026-11-24，用的是官方那一套，不是我们的源码环境）：

| 验证项 | 结果 | 证据 |
|---|---|---|
| 官方 0.9.16 加载地图并渲染 | ✅ | `runs/campus_map/official_final_verified.png` |
| 官方客户端连官方服务端读到地图 | ✅ `map_package/Maps/LG600/LG600`，xodr 1893 字节 | 见下 |
| 生成车辆并行驶 | ✅ `vehicle.audi.a2`，1.11 m/s | `official_client_check.png` |
| 车上相机出图 | ✅ 画面是校园道路 | `runs/campus_map/official_client_check.png` |
| **本项目的 YOLO 闭环跑在官方包上** | ⚠️ **未验证** | 需要在 3.12 环境重装 torch/ultralytics |

最后一项没做的原因：我们的客户端是源码版 `33441fe`，和官方 `0.9.16` 的 RPC 不兼容，
必须用官方 wheel（Python **3.12**）才行。地图与传感器链路已经验证通了，
剩下的 YOLO 部分与地图无关，但确实还没在官方环境里跑过一遍。

⚠️ **Windows 上不要用 `pip install carla==0.9.16`**（PyPI 上未必有 Windows 轮子）。
用官方发行包里自带的那个 wheel，且必须是 **Python 3.12**：

```powershell
# 官方包里的文件：PythonAPI\carla\dist\carla-0.9.16-cp312-cp312-win_amd64.whl
py -3.12 -m venv D:\carla\env312
D:\carla\env312\Scripts\python.exe -m pip install `
    "<CARLA_ROOT>\PythonAPI\carla\dist\carla-0.9.16-cp312-cp312-win_amd64.whl"
```

装好地图后，直接用官方客户端验证：

```powershell
D:\carla\env312\Scripts\python.exe scripts\verify_with_official_client.py
```

一条命令装好（拷地图、拷 xodr、改默认图）：

```powershell
python scripts/install_campus_map.py --carla-root "D:\CARLA_0.9.16"
```

然后直接启动 `CarlaUE4-Win64-Shipping.exe`，起来就是校园图。

##### 为什么必须改默认图

**打包版不认命令行指定的自定义地图。** 实测
`CarlaUE4-Win64-Shipping.exe /Game/map_package/Maps/LG600/LG600`
会静默回退到 `GameDefaultMap`（Town10HD）；但同样方式传自带的
`/Game/Carla/Maps/Town05` 却能加载。

所以对自定义地图，靠谱的办法是直接把 `Config/DefaultEngine.ini` 里
`GameDefaultMap` / `ServerDefaultMap` / `EditorStartupMap` 改成我们的地图
（脚本会自动改并备份原文件）。另一条路是用**版本匹配**的 Python 客户端调
`client.load_world('LG600')`。

##### 两个必须知道的坑

1. **`.xodr` 不是 UE 资源，cook 和 stage 都不会带它。**
   少装它的症状很容易误判：地图文件都在、`get_available_maps()` 也能列出 `LG600`，
   但一加载就报 `unable to parse the OpenDRIVE XML string`，然后回退默认图。
2. **命令行传地图参数对自定义地图无效**（见上）。

> 早先我一度以为是「cooked 资源格式不兼容」，那是错的——把我们的
> `Town10HD_Opt` 覆盖进官方包同样能跑，说明资源格式是通的，问题只在加载方式。

##### 如果要自己打独立包（可选）

不需要官方包、想连引擎一起发，可以 `make package` 打一个和官方下载包同类的独立目录：

```powershell
D:\carla\_build.bat package        # 内部调 Util\BuildTools\Package.bat
```

产物 `D:\carla\Build\UE4Carla\<version>\WindowsNoEditor\`，带 `CarlaUE4.exe`，
**不需要 UE4、不需要源码**。

| 版本 | 体积 | 说明 |
|---|---|---|
| 完整包（cook 全部 Town 地图） | 18.36 GB | 备份在 `33441fe-FULL-backup` |
| 瘦身包（只 cook 校园图） | 13.44 GB | `33441fe-dirty` |

瘦身做法：`DefaultGame.ini` 里把 Town01–Town10HD 的 `MapsToCook` 注释掉，只留我们这张；
`DefaultEngine.ini` 的 `GameDefaultMap` 改成校园图。cook 包数 13774 → 4653。

⚠️ 打包三个坑：

1. **仓库没有 git tag** → `Package.bat` 取不到版本号直接退出（已加兜底版本号）。
2. **32 个并行编译打爆 15.3 GB 内存**（`C3859`/`C1076`）。已写
   `D:\UE4\Engine\Saved\UnrealBuildTool\BuildConfiguration.xml` 限制 `MaxParallelActions=8`。
3. **打包时的 cook 会清空 `Saved/Cooked`**，之前单独 cook 的产物会被冲掉。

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
| `false_stop_count` | 无真实危险的停车次数。**回看 5 秒**：停车前的制动过程里出现过走廊内的目标，就算合法停车（行人横穿时车停稳那一刻人已经走过，只看停车窗口会误判） |
| `collision` | CARLA 碰撞事件（不用距离阈值代理） |
| `first_detection_distance_m` | 感知第一次报出目标时真值有多远 |
| `perception_error_m_*` | 测距偏差（感知 − 真值） |
| `missed_hazard_frames` | 真值已经很近、感知却没报的帧数 |

---

## 实测结果（校园图 LG600，`straight_static`）

> 数据来自**源码版构建**（`UE4Editor -game -carla-server` + 本仓库的 conda 环境）。
> 官方打包版上跑闭环需要额外装 torch/ultralytics，这一步还没验证
> （见 [`docs/DEPLOY.md`](docs/DEPLOY.md) 第 8 步）。数值随运行有小幅波动，属正常。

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
| `pedestrian_crossing` | ✅ 通过（误停 0，停车间隔 3.25 m）。但**未跑完全程**（87 m，`ran_out_of_time`）——见「已知限制」 |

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
- **锁死 10 秒后才重新试探**：这是有意的保守设计——盲区里看不见目标时，
  宁可多停也不敢往前挪（早期版本「保持上次距离」会让车以 0.7 m/s 一路蹭到贴死）。
  代价是**行人横穿场景跑不完全程**（实测 87 m / 应跑 120 m，`ran_out_of_time`）：
  行人 12 秒就过去了，车却要停到 22 秒。想改掉需要近场传感器或更广的俯视相机。
- **YOLO 只认 COCO 80 类**：货柜、路障认不出来，场景里的障碍物必须是车/行人/自行车
- **远距离测距不准**：误差随距离增长，15 m 内可信
- **语义分割不可用**：导入的网格全部归在 `Terrain` 一类
- **行人 AI 导航不可用**：缺 `FBX2OBJ.exe`，`controller.ai.walker` 用不了
- **推理和 CARLA 抢 GPU**：8 GB 显存只能跑 CARLA + 小模型

### 开发注意：别用 PowerShell 改含中文的文件

在 Windows 上这样写会把 UTF-8 当 GBK 读、再以 UTF-8 写回，中文全变成
「合法但错误」的乱码字形，**git 看不出任何异常**：

```powershell
$t = Get-Content x.md -Raw      # ← 按系统 ANSI 解码，中文已错
Set-Content x.md -Value $t -Encoding UTF8
```

本仓库的 README 就这样被弄坏过一次（275 个乱码字）。改文档请用编辑器或 `edit` 工具；
提交前跑一下 `python scripts/check_encoding.py`，`tests/test_docs_encoding.py` 也会拦。

---

## 目录

```
campus_vla/          代码（见上面「结构」）
scenarios/           场景即考卷
scripts/             run_demo / run_eval / summarize_run / annotate_run /
                     calibrate_camera / camera_geometry / check_encoding / check_links /
                     地图导入工具
docs/                DEPLOY.md（部署指南）
                     campus-import-report.md（地图导入全流程）
                     vla-contract.md（为什么要这层契约）
                     roadmap.md（提案 vs 现状、gap、各方向的成本与风险）
                     meeting-onepager.md（组会一页纸）
                     meeting-2026-11-27.md（11.27 组会纪要，任务与负责人）
tests/               纯 Python 单测，不需要 CARLA（47 个）
maps/                LG600.xodr（路网）+ LG600_environment.fbx（几何源文件）
```

---

## 改代码时请同步文档

**改了文件就要检查对应的 README**，否则文档会和代码对不上（本项目已经吃过一次亏：
README 被编码工具弄坏，且场景结果一度和实际不符）。

| 你改了什么 | 必须同步哪些文档 |
|---|---|
| `campus_vla/metrics.py`（指标口径、字段名） | 本 README「指标」表 + `docs/DEPLOY.md` 第 8 步参考值 + 团队仓库 README 的结果表 |
| `campus_vla/config.py`（相机、速度、阈值） | 本 README「相机怎么装的」+ `maps/README.md` 里相关参数 |
| `campus_vla/sim/world.py`（地图路径、真值口径、相机安装） | 本 README「结构」+ `docs/campus-import-report.md` |
| `scenarios/*.yaml`（新增/修改场景） | 本 README「场景」表 + 团队仓库 `scenarios/README.md` |
| `scripts/install_campus_map.py`、地图产物 | `docs/DEPLOY.md` 第 3–4 步 + GitHub Release 说明 |
| 新增/删除任何文档 | 本 README 的「目录」章节 |
| 任何改动 | 提交前跑 `python scripts/check_encoding.py`、`python scripts/check_links.py` 和 `pytest`（47 条） |

两条硬规矩：

1. **改了行为就改数字。** 文档里的指标、体积、耗时都是实测值，代码一变就可能过期；
   写"约 X"时要能被复现，不能凭印象。
2. **拿不准就写"未验证"。** 宁可标 ⚠️，也不要把"应该行"写成"已验证"
   （本项目在"官方包能不能加载地图"上就是这么翻车的，见 `docs/DEPLOY.md` 第 7.5 节）。

## 换一个 VLA

1. 在 `campus_vla/vla/` 下新建 `my_model.py`
2. 实现 `VLAAdapter` 的三个成员：`name` / `reset()` / `act(obs) -> Action`
3. 用 `@register("my_model")` 装饰
4. `--adapter my_model`

参考 `campus_vla/vla/mock.py`。
