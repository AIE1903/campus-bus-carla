# campus-bus-carla — 校巴自动驾驶：CARLA + VLA

在真机之前，先在一个**真实的校园场景**里把「相机 → 感知 → 决策 → 控制」闭环跑通。

- **地图**：把学校的 LG600 三维模型（glb）导入 CARLA 源码版，生成可加载、可行驶的自定义地图
- **车辆**：项目 Release 提供 12 m `vehicle.aie1903.campusbus`；未安装校巴资产时可用 `european_hgv` 做替身，结果分开记录
- **感知**：YOLO 检测 + 单目地面假设测距，**只看图像，不读真值**
- **决策**：固定规则（这是留给 VLA 的位置）
- **评估**：五类指标，口径对齐课程 proposal §4.2

> 本仓库的第一目标是「把闭环跑通」，不是「把模型调好」。默认适配器 `yolo_rule`
> 是一版能真实工作的基线；换 VLA 只改一行 `--adapter`。

---

## 下园地图与四站试跑

已发布适用于 **CARLA 0.9.16 Windows 打包版**的下园地图包。可以用现有的官方打包版查看场景，或试跑从 Road 16 到 Road 10 的四站单程。[下载安装和试跑说明](docs/UNDERGARDEN_WINDOWS.md)

## 校巴资产（不进 git）

12 米校巴的 UE 资产**不放在仓库里**（方案 B）。唯一来源是 release：

- 清单：`assets/manifest.json`（包名、sha256、100 个文件的逐个 hash）
- 下载：<https://github.com/AIE1903/campus-bus-carla/releases/tag/v1.1.1-campusbus-windows>
- 安装：`release/Install-CampusBus.ps1 -CarlaRoot C:\carla`
- 从 FBX 重建：`docs/carla-build-chain.md`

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

需要离线决策重放时，采集阶段必须无损保存每次实际推理输入：

```powershell
python scripts/run_demo.py --scenario straight_static --adapter yolo_rule --duration 40 --record-inference-images
```

多帧 A 实验把适配器改为 `--adapter yolo_temporal_rule`；默认 `yolo_rule` 保留为单帧基线。
当前时序分支只有纯 Python／结构化重放证据，真实 CARLA 对照留到统一联调窗口。

推理超时和来源观测有效期分别由 `--max-inference-s`（默认 5 秒墙钟）与
`--max-observation-age-s`（默认 1 秒仿真时间）控制。字段与审查边界见
[`docs/decision-foundation.md`](docs/decision-foundation.md)。

### 4. 看结果

```powershell
python scripts/run_eval.py runs/<run_id>          # 指标 + 场景期望校验
python scripts/summarize_run.py runs/<run_id>     # 逐帧时间线
python scripts/annotate_run.py runs/<run_id>      # 在录好的图上重画检测框
python scripts/replay_decisions.py runs/<run_id>  # 原始输入决策重放，不重新模拟物理
python scripts/replay_temporal.py runs/<run_id>   # 测量快照 → Track／规则，无需图片
```

产物在 `runs/<run_id>/`：`frames.jsonl`（逐帧真值＋实际动作＋来源推理＋Track 时间线）、
`inferences.jsonl`（每次推理输入／原始输出／校验结果／是否采用）、`events.jsonl`
（超时与丢弃事件）、`images/`（抽样 JPEG）、`inference_images/`（可选无损 PNG）、
`meta.json` 和 `summary.json`。旧日志没有完整推理输入，不能直接做决策重放。原始输入重放的
`summary.json.source_config_verified` 用 `true／false／null` 区分同配置、配置不一致和旧日志
未记录配置；默认构造参数不会被静默当成“已验证同配置”。

图像由**单写线程＋有界队列**落盘。队列满时默认施加背压，保证已提交的验收图像
全部写入；`summary.json.image_writer` 记录背压等待次数与耗时。只有显式设置单次
写队列等待超时的调用才允许丢图，此时会在计数和 `events.jsonl` 中留下异常记录。
默认 `run_id` 只到秒，目录已存在时自动改成 `<run_id>_2`，**不会**把两段日志写进同一个
`frames.jsonl`。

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
  │     yolo.py         检测 → Detection
  │     camera.py       单目地面假设测距
  │     measurement.py  共享原始几何值／控制采用值
  │
  ├── campus_vla/vla/            决策层（观测 → 动作）
  │     base.py          ★ 契约：Observation / Action / VLAAdapter
  │     rule_yolo.py     ★ 默认单帧 YOLO＋规则基线
  │     rule_temporal.py 独立多帧 YOLO＋Track＋规则实验
  │     rules.py         纯规则控制器（不依赖感知）
  │     mock.py          吃真值的冒烟适配器
  │     registry.py      build("yolo_rule") / build("yolo_temporal_rule")
  │
  ├── campus_vla/temporal/       无训练时序支持
  │     tracking.py   类别＋IoU＋地面位置关联、短窗中位数、Track 快照
  │     rule.py       检测测量后的独立时序规则
  │     history.py    工作包 B 通用模型观测历史（离线对照＋在线可选输入）
  │     prediction.py Track 历史的自车相对短时匀速预测（只读）
  │
  ├── campus_vla/bev/            六路目标级几何 BEV（真实结果待验收）
  │     contracts.py  相机／帧／自车位姿契约
  │     sync.py       精确同帧选择与 incomplete 降级
  │     geometry.py   roll=0 的共享测量坐标变换
  │     fusion.py     同帧跨相机目标级融合与来源追溯
  │     rig.py        六路挂载骨架、朝向校验与帧组组装
  │     render.py     JSON 对应的 SVG 展示
  │     runtime.py    同帧筛选后逐路检测、异常留痕与真值评估
  │     history.py    每路历史环与可组装帧枚举
  │     observation.py 只读 BEV → Agent Observation.extra
  │
  ├── campus_vla/agent/          异步运行与失效保护
  │     loop.py       主循环：hold-last + watchdog
  │     inference.py  适配器异常／非法动作校验
  │     faults.py     默认关闭的显式阻塞故障注入
  │
  ├── campus_vla/mission/        VLM 任务层（低频规划，非逐帧控制）
  │     schema.py     计划 schema / 严格解析 / 身份校验
  │     planner.py    JSON 规划器与共同接口
  │     qwen_planner.py  Qwen2.5-VL 惰性加载与 prompt
  │     executor.py   目标锁存、状态机、停稳确认
  │     rule.py       剩余距离 → 任务速度约束
  │     composer.py   与底层障碍动作取更保守者
  │     adapter.py    把任务层包成现有 VLAAdapter
  │     runner.py     预规划停车、超时、记录与总结
  │
  └── campus_vla/                记录与评估
        recorder.py   逐帧＋推理生命周期＋事件＋missions＋BEV 样本落盘
        run_info.py   代码 commit／dirty 运行清单
        metrics.py    场景指标＋路线横向误差／到站／dwell（纯函数）
        config.py     相机／速度／记录默认值
```

### 一次 tick 的顺序

```
若上一推理已超墙钟时限，或当前沿用动作的来源观测已过期 → 下一动作安全制动
env.tick(action)
  → 应用控制、world.tick()、取相机图、算真值（保险杠→目标表面）
runtime.update(now)
  → 行人走动、触发判定、完成判定
recorder.write(result, action, decision)
  → frames.jsonl：实际动作关联 inference_id／来源观测
若上一帧的推理回来了
  → 新鲜且合法：换动作；异常／过期／已超时：安全处理或丢弃
没回来 → 来源观测仍新鲜时沿用（hold-last）；已超时／过期保持安全制动
空闲 → 记录 Observation，丢给线程池跑 adapter.act()
```

---

## 三个关键设计

**① 契约先行。** 上层只认 `Observation` / `Action`，模型原始输出由适配器翻译。
换模型 = 新增一个适配器文件 + 改一行 `--adapter`。理由见
[`docs/vla-contract.md`](docs/vla-contract.md)。

**② 真值与感知严格分离。** `Observation.extra` 里确实带真值，但**只有 `mock` 允许读**
——它是验证管线通不通的冒烟工具。`rule_yolo` 只看像素。记录里
`perception_distance_m` 和 `truth_distance_m` 是两个字段，`data_src` 标明这组数是不是真值算的。

**③ 异步推理 + hold-last + watchdog。** 控制跑 20 Hz，但 YOLO 一次 19–142 ms。
推理不阻塞循环，同一时刻最多一个在飞；正常等待且来源观测仍新鲜时沿用上一次动作，`held_frames`
不冒充 20 Hz 有效决策。每个控制帧都会重新检查沿用动作的来源年龄，过期后不等待下一次
推理返回就安全制动并记录 `stale_action_expired`。超过 `--max-inference-s` 后安全制动，
迟到结果只记录不执行；适配器异常或动作含 NaN／无穷也不能直接控制。
完整语义见 [`docs/decision-foundation.md`](docs/decision-foundation.md)。

---

## 多帧时序（本地 Draft）

### 工作包 A：无训练多目标 Track＋规则

`yolo_temporal_rule` 与默认 `yolo_rule` 并列。关联使用类别、检测框 IoU 和地面位置门控，
并且位置差有**硬上限** `max_gate_m + association_speed_cap_mps × Δt`：IoU 高也不能把
十几米外的框并进同一 Track（否则短窗中位数会被两个目标污染）。原始距离／横向位置用最近
3 次命中的中位数滤波，所有丢失与过期判断使用观测仿真时间。

单帧闪现默认**不能授权满刹**：`min_consecutive_hits=2` 区分 `confirmed`（当前连续命中）
与 `established`（累计命中达标过），未建立确认的目标只允许 `max_brake` 重刹，下一帧仍被
检出才确认并正常 STOP；从未确认过的 Track 丢失后也不进入近场保持。近场丢失保守保持，
停稳并持续 4 秒后可转入 ≤1 m/s 的**低速复查**；若 Track 到期仍无有效复观，则锁存 STOP，
不能把 Track 删除当作目标已经离开，也不能因无关新目标出现就恢复巡航。只有原 Track 复观
确认已离廊或离开近场，或显式 reset，才解除该保护。因此它仍可能保守停住并导致场景超时，
不是已验证的盲区解决方案。远场丢失最多 0.75 秒参与控制；以上阈值是待联调工程默认值，
不是已验证最优参数；参数与完整语义见 [`docs/decision-foundation.md`](docs/decision-foundation.md) §6。

每次 `Action.meta` 保存完整测量、Track ID、命中／丢失、原始历史、滤波值、选中 Track
和恢复来源。`temporal/prediction.py` 另对 Track 原始相对测量做最小二乘匀速外推，
默认输出 0.5/1.0/1.5/2.0 s 的相对距离与横向位置；坐标包含自车运动影响，不能解释为
世界坐标障碍物速度，首版只读、不直接改变刹车。预测配置和结果同样进入记录与重放。
对含 `measurements` 的历史推理，可直接做纯 CPU 结构化重放：

```powershell
python scripts/replay_temporal.py runs/<run_id>
```

它不需要图片、YOLO 权重或 CARLA，但不重新检测图像，也不产生新动作的物理后果。
双目标身份、漏检重关联、位置硬上限、时间过期、离廊恢复、确认门控、低速复查和同版本
CLI 确定性已有离线测试；单帧／时序真实场景对照仍未运行。

**对照注意**：三档控制器在刹车区内很快饱和（4 m/s 时 5 m 与 12 m 的输出完全一样），
所以「滤波收益」只在跨越 2.5 m / 15 m 阈值时才体现在闭环指标上。不专门构造这类场景，
很可能得出「两者无显著差异」——那反映的是控制器分辨力，不是多帧方法本身。

### 工作包 B：模型历史输入

`temporal/history.py` 提供有界 `ObservationHistory`，按 oldest→newest 输出最近若干次
有效推理观测，并记录实际 ID、时刻、相对时间和长度；重复／乱序时间被拒绝，`reset()`
清除图片、时间和 ID 序列。`yolo_temporal_rule` 已实际消费它（维护历史并把
`history_length`／ID／相对时间写进 `Action.meta`，观测 ID 与 `frames.jsonl` 对齐），
`yolo_temporal_rule` 的决策仍是单帧；Qwen 任务规划器可显式消费 2–4 帧历史，记录图像顺序、ID、相对时间和输入元数据。离线评估支持同模型 single／history 配对、动态标签、计划胜平负、延迟和显存对照。在线任务入口新增 `--plan-history-frames 2..4`：规划前持续 STOP，逐帧采集并保存真实前视历史，默认仍为单图。该接线尚未做真实 CARLA 延迟／资源验收，也没有动态收益结论；模型反馈重规划不在其内。

### 六路 BEV 运行入口

```powershell
python scripts/verify_bev_rig.py --frames 60 --json-out runs/bev_rig.json
python scripts/run_bev.py --scenario bev_surround --frames 30 --record-images --svg
python scripts/record_vla_log.py --scenario straight_static --duration 60 --record-hz 10
```

`run_bev.py` 使用 `bus-proposed-v2` 提案外参，先精确同帧筛选再逐路 YOLO，写 `bev/samples.jsonl`、可选 PNG／SVG、真值匹配和耗时摘要；缺帧或单路检测异常不会输出“完整融合”。`record_vla_log.py` 复用每路历史环，按历史帧自身时间与同帧位姿落盘，默认背压而非丢图。任务主链可另加 `--bev-readonly`，把融合结果写进 `Observation.extra["bev"]` 和 `inferences.jsonl`，但明确不参与控制。真实六路验收仍未执行。

---

## VLM 任务 Agent（本地代码路径）

第一版是「自然语言任务＋当前图像→受限技能→确定性执行」，不是逐帧 VLA。Qwen 只在任务开始
低频产计划；计划经严格 JSON/白名单/参数校验后交给 `MissionExecutor`，任务速度约束再与现有
YOLO＋规则障碍动作取更保守者，复用 `AgentLoop` 的 hold-last／watchdog／记录。模型不输出油门、
刹车、转向、坐标或路线点，也不能生成 `resume`；路线技能只能引用运行器注入的 route/station ID。

```powershell
# 结构化对照（显式 JSON 文件，不是实时 VLM）
python scripts/run_mission.py --scenario mission_free_100 `
  --adapter yolo_rule --planner json `
  --mission-file missions/go_forward_100.json --record-inference-images

# 实时 Qwen（需要 requirements-qwen.txt；缺依赖会启动前失败，不静默回退）
python scripts/run_mission.py --scenario mission_free_100 `
  --adapter yolo_rule --planner qwen `
  --instruction "沿当前直道前进100米，最后停稳" --record-inference-images

# 有序路线／多站（synthetic 文件只用于离线示例，不是真实 CARLA 路线）
python scripts/run_mission.py --scenario mission_free_100 `
  --planner json --mission-file missions/route_stations_demo.json `
  --routes missions/synthetic_routes.json --stations missions/synthetic_stations.json

# 真实批次：逐 run 保存命令、日志、summary 和 manifest；dry-run 不执行
python scripts/run_validation_matrix.py --suite agent --dry-run
python scripts/run_validation_matrix.py --suite agent-full --town Town10HD_Opt --dry-run
python scripts/run_validation_matrix.py --suite watchdog
python scripts/run_validation_matrix.py --suite temporal --seeds 11,22,33
```

`agent-full` 覆盖 M01–M08（M04 为两例，共 9 次运行），逐例核对实际技能计划、任务终态、碰撞与超时；
持续占道的 `BLOCKED` 和强制规划超时不会被误记为任务成功。`agent`／`qwen` 仍是快速单项套件，
不替代完整矩阵。

Undergarden registry 用 `scripts/run_undergarden_shuttle_bus.py --export-only --export-dir <dir>` 从同一 GlobalRoutePlanner 路线导出；`scenarios/mission_undergarden.yaml` 固定 Road 16 起点。随后用 `--suite route` 和导出的三份 JSON 运行 C 的跟随器。LocalPlanner 旧指标不能归给 Pure Pursuit。

`missions.jsonl` 保存计划原文、校验后计划、状态迁移、目标/停稳/超调和失败原因；
`frames.jsonl` 逐帧带 `mission_id/plan_id/mission_state/remaining/stop_reason`。
`--planner json` 的 run 标为 `planner_type=json`、`realtime_vlm=false`，不能写成实时 VLM。
暂停／中止也会使已完成但尚未采用的旧推理失效，恢复后只接受新观测产生的动作。规划超时后可用
`--plan-late-grace-s` 有界等待迟到留痕，但不会执行迟到计划，也不能保证卡死线程退出。
离线计划评估用 `evidence_mode=static_saved/qwen_live` 区分预填文本与实际模型调用；
`--strict` 校验结构／图像配对，`--require-visual` 进一步要求真实 Qwen 视觉证据。

**当前边界**：2026-12-06 真实 Undergarden＋12 m 校巴＋Qwen 的 c01 已跑到两站 `SUCCEEDED`、零碰撞，但因丢图和未声明监督介入仍判验收 FAIL；c02 原文在 128 token 处截断。2026-12-07 已修背压、显式保护声明、UTF-8 日志、512 token 预算与多站 prompt，并补齐六路录制、只读 BEV、在线多图和相对轨迹预测接线；这些修改只有 **429 项纯 Python 测试**证据，必须经真实 CARLA／Qwen 复测后才能宣称验收通过或动态收益。完整契约、状态表、记录字段和未实现项见
[`docs/mission-agent.md`](docs/mission-agent.md)。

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
| `mission_free_100` | 静止起步、空路、100 m 任务 | 任务执行器停稳后 `SUCCEEDED` |
| `mission_blocked_40` | 前方 40 m 持续占道 | 底层障碍优先，任务不能绕过安全层 |
| `mission_undergarden` | 固定 Road 16 起点的校巴路线任务 | 需另导出 registry，真实结果待验收 |
| `bev_surround` | 静止自车四周车辆 | 六路检测／融合／真值对照，真实结果待验收 |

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
| `protection_*` | 保护层（watchdog／观测过期／适配器异常）介入的帧数、停车次数与时长的**单列**统计 |

**保护介入口径**：保护层的 `brake=1.0` 不是感知对危险的响应。默认
（`--protection-policy exclude`）把它们从停车间隔、误停和制动响应里剔除再单列，
避免模型延迟上升后 `stopping_clearance_m`、`false_stop_count` 被保护介入带偏；
`--protection-policy count` 保留旧口径用于对照。这是工程默认值，最终口径需 D 确认。

```powershell
python scripts/run_eval.py runs/<run_id> --protection-policy exclude
```

---

## 实测结果（校园图 LG600，`straight_static`）

> 数据来自**源码版构建**（`UE4Editor -game -carla-server` + 本仓库的 conda 环境）。
> 官方打包版上跑闭环需要额外装 torch/ultralytics，这一步还没验证
> （见 [`docs/DEPLOY.md`](docs/DEPLOY.md) 第 8 步）。数值随运行有小幅波动，属正常。
> 这些是决策公共底座分支之前的历史基线；本分支只完成纯 Python 与离线重放验证，
> 尚未重新运行 CARLA，不能把这些数值当成本分支的闭环复现结果。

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

- **校巴蓝图来自项目 Release**：`vehicle.aie1903.campusbus` 已有真实 spawn／行驶记录；未安装资产时默认仍可能选 `european_hgv`，两者结果不得混写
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
- **任务 Agent 尚未真实验收**：`mission/` 的代码与纯 Python 测试已完成，但未跑 CARLA／Qwen；
  停稳阈值、超调和距离上下界是暂定值，D／仿真冻结前不能宣称精确停车
- **路线／车站只有离线闭环证据**：有序路线技能、弧长进度、转向和 dwell 已接入；直道 `progress_m`、路线弧长与车辆累计里程分列。真实 CARLA 路线、在线多图和模型反馈重规划仍待验收／接入
- **任务暂停/中止由 `mission_supervisor` override 强制制动**，旧在飞推理不会继续巡航；但规划
  仍是 Python 线程，永久卡住时 `os._exit` 只是 CLI 兜底，不是进程隔离或线程回收，迟到结果也
  只在 Recorder 仍可写时留痕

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
campus_vla/          代码（见上面「结构」；mission/ 为任务 Agent 层）
scenarios/           场景即考卷
missions/            结构化任务文件与离线计划用例样例
scripts/             run_demo / run_eval / run_mission / run_bev /
                     run_validation_matrix / eval_mission_plans /
                     replay_decisions / replay_temporal / calibrate_camera /
                     camera_geometry / check_encoding / check_links / 地图导入工具
docs/                DEPLOY.md（部署指南）
                     campus-import-report.md（地图导入全流程）
                     vla-contract.md（为什么要这层契约）
                     roadmap.md（提案 vs 现状、gap、各方向的成本与风险）
                     meeting-onepager.md（组会一页纸）
                     meeting-2026-11-27.md（11.27 组会纪要，任务与负责人）
                     decision-foundation.md（记录／watchdog／重放 Draft）
                     bev-contract.md（六路 BEV 契约、运行入口与验证边界）
                     mission-agent.md（VLM 任务 Agent 契约与验证边界）
tests/               纯 Python 单测，不需要 CARLA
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
| `agent/loop.py`、`recorder.py`、`perception/measurement.py`、决策重放 | 本 README「结构／一次 tick／关键设计」+ `docs/decision-foundation.md` + `docs/vla-contract.md` |
| `campus_vla/temporal/`、`rule_temporal.py`、`replay_temporal.py` | 本 README「多帧时序／结构／目录」+ 根目录多帧实施方案的状态边界 |
| `campus_vla/mission/`、`scripts/run_mission.py`、`missions/` | 本 README「VLM 任务 Agent／场景／目录」+ `docs/mission-agent.md` |
| 新增/删除任何文档 | 本 README 的「目录」章节 + `scripts/check_encoding.py` + `tests/test_docs_encoding.py` |
| 任何改动 | 提交前跑 `python scripts/check_encoding.py`、`python scripts/check_links.py` 和 `pytest` |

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
