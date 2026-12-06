# 下园（Undergarden）CARLA 地图 — 交接说明

> 这份文档写给**接手的人**和**他的 AI 助手**。
> 目标是：不用问原作者，看完这份就能把环境跑起来、看懂现状、继续往下做。
>
> 最后更新：2026-12-01

---

## 0. 一句话概括

把港中深下园校区的 3D 模型（来自 GitHub 开源仓库）做成了 **CARLA 0.9.16 里可驾驶的地图**：
建筑有贴图、地面有铺装、路网与视觉对齐、车辆能自动驾驶。

**当前状态：可用于部分路段试驾。普通启动脚本默认关闭 AO 和距离场 AO。Road 16 仍有碰撞异常，见 §7。**

---

## 1. 硬件/软件前提

| 项 | 值 |
|---|---|
| 系统 | Windows 10/11 x64 |
| UE 引擎 | Unreal Engine **4.26.2**，装在 `D:\UE4` |
| CARLA | **0.9.16 源码版**，工程在 `D:\carla` |
| Python | `C:\Users\20552\.conda\envs\carla-vla\python.exe`（已装 carla 模块） |
| 显卡 | NVIDIA，≥8 GB 显存 |

> 注意：CARLA 用的是**源码编译版**（`D:\carla\Unreal\CarlaUE4`），
> 不是官方打包版 `D:\CARLA_0.9.16`。两者不通用，地图只装在源码版里。

---

## 2. 目录结构

```
D:\carla\
├── Unreal\CarlaUE4\                        UE4 工程（CARLA 源码版）
│   ├── Config\DefaultEngine.ini
│   └── Content\undergarden\                ★ 下园地图的全部资产
│       ├── Maps\undergarden_real\
│       │   ├── undergarden_real.umap       关卡文件（0.79 MB）
│       │   └── OpenDrive\
│       │       └── undergarden_real.xodr   路网（0.22 MB）
│       ├── Static\Terrain\undergarden\     579 个网格 + 406 张贴图（602 MB）
│       ├── Collision\                      碰撞网格（4.3 MB）
│       └── FixedMaterials\                 406 个重建材质（38 MB）
│
├── Import\                                 导入管线的工作目录
│   ├── undergarden.fbx                     当前用于导入的 FBX（443.9 MB）
│   ├── undergarden.xodr
│   └── undergarden.json
│
├── importsetting_fix.json                  ★ 导入设置（关键，见 §5）
│
├── campus_src\                             原始素材（3.19 GB）
│   ├── undergarden_flip.fbx                法线翻转后的 FBX
│   ├── undegarden_orig.fbx                 翻转前的备份
│   ├── collision_full.fbx                  碰撞面源文件
│   └── textures\                           415 张解包 PNG
│
├── _snapshots\2026-12-01_0110\             存档（文档 + 脚本 + 关卡备份）
│
├── open_undergarden.bat                    ★ 双击启动（默认关闭 AO）
├── open_undergarden_ao_off.bat             兼容入口，转到普通启动脚本
├── open_undergarden.py                     设正午天气 + 放车自动驾驶
└── campus_weather.py                       天气设置（可被别的脚本 import）
```

其他相关路径：

```
D:\UE4\                                     UE 4.26.2 引擎
D:\港中深文件\...\AIE1903\_campus_assets\   原始 Blender 模型
    undergarden.blend                       285.5 MB，5,625 个网格
D:\projects\roadrunner-campus\              RoadRunner 路网工程
D:\projects\campus-bus-carla\               团队仓库
```

---

## 3. 怎么跑起来（最重要）

### 最简：双击

```
D:\carla\open_undergarden.bat
```

等 2–3 分钟，窗口里出现校园。用**鼠标拖动 + WASD** 自由查看。

### 完整（推荐）：两张图同时开

**终端 1**：双击 `open_undergarden.bat`

**终端 2**：

```powershell
C:\Users\20552\.conda\envs\carla-vla\python.exe D:\carla\open_undergarden.py
```

这个脚本会：设正午光照 → 放一辆车自动驾驶 → 相机跟车，持续 10 分钟。

### 命令行手动启动

```powershell
& "D:\UE4\Engine\Binaries\Win64\UE4Editor.exe" `
  "D:\carla\Unreal\CarlaUE4\CarlaUE4.uproject" `
  "/Game/undergarden/Maps/undergarden_real/undergarden_real" `
  -game -carla-server -windowed -ResX=1280 -ResY=720 -quality-level=Epic `
  "-ExecCmds=ShowFlag.AmbientOcclusion 0,r.DistanceFieldAO 0"
```

参数含义：
- `-game` 不开编辑器，直接跑游戏
- `-carla-server` 开 CARLA 服务端，Python 才能连 2000 端口
- `-quality-level=Epic` 画质

---

## 4. 当前状态（都实测过）

| 项 | 结果 | 怎么验证 |
|---|---|---|
| 地图加载 | ✅ | `MAP: undergarden/Maps/undergarden_real/undergarden_real` |
| 路网 | 20 条路 / 522 waypoints / 26 出生点 | `len(map.generate_waypoints(5))` |
| 视觉 | 建筑有贴图、地面有铺装/草地/标线 | 截图 |
| 车道对齐 | 326 采样点，中位偏差 **0.00 m** | — |
| 高程 | 286 条 `<elevation>`，z 0.28–2.10 m | 看 xodr |
| 车辆站立 | **12/12**，最大掉落 0.33 m | `_test_full.py` |
| 自动驾驶 | 40 秒 **144.9 m**，末速 28.6 km/h | `_drive_test.py` |
| 光照 | ⚠️ 默认偏暗，需要设天气（§6） | 肉眼看 |

验证脚本（在存档里）：

```powershell
$py = "C:\Users\20552\.conda\envs\carla-vla\python.exe"
& $py "D:\carla\_snapshots\2026-12-01_0110\scripts\_test_full.py"
& $py "D:\carla\_snapshots\2026-12-01_0110\scripts\_drive_test.py"
```

---

## 5. 制作流程（要重做/换模型时看这里）

### 5.1 前提事实（都是实测的，别自己重推）

**① 模型是真实尺寸的 2 倍。**
两处独立测量：100 m 直道量出 199.75 m，105 m 足球场量出 209.57 m。
所以**所有导入都要 ×0.5**。

**② 模型有 1,422 / 5,625 个网格法线朝下。**
Mesh1 / Mesh14 / Mesh1350 / Mesh1422 是 100% 朝下，Mesh1384 是 99.9%。
单面材质从上往下看会被**背面剔除** → 地面整个消失。
**这是"地面看不见"的真正原因，必须翻转法线。**

### 5.2 五步流程

**第 1 步：Blender 翻转法线**

对"平均法线 z < −0.5"的网格执行 `bmesh.ops.reverse_faces`。

**第 2 步：用原版参数导出**

```python
bpy.ops.export_scene.fbx(
    filepath=...,
    apply_scale_options="FBX_SCALE_ALL",     # 必须
    bake_space_transform=True,               # 必须，少了坐标系会偏几百米
    axis_forward="-Z", axis_up="Y",
    embed_textures=False, path_mode="COPY",
)
```

脚本：`_snapshots\...\scripts\_export_flip2.py`

**第 3 步：用 ImportAssets 导入（⚠️ 不能用原生 AssetImportTask）**

```powershell
# 先把 FBX 放到 Import\undergarden.fbx
UE4Editor.exe D:\carla\Unreal\CarlaUE4\CarlaUE4.uproject ^
  -run=ImportAssets -importSettings="D:\carla\importsetting_fix.json" ^
  -nosourcecontrol -replaceexisting
```

`importsetting_fix.json` 的关键字段：

```json
"DestinationPath": "/Game/undergarden/Static/Terrain/undergarden",
"bReplaceExisting": "true"
```

原版 `importsetting.json` 指向旧路径 `/Game/undergarden/Maps/undergarden`，会导入失败。

为什么不能用原生导入：
- 不做单位换算（模型缩 100 倍）
- 不建材质，表面全黑
- 坐标系和 ImportAssets 不一致

耗时约 8 分钟（468 秒）。

**第 4 步：不要新建关卡**

用 `EditorLevelLibrary.new_level()` 建的关卡在 `-game` 模式下**渲染全黑**
（编辑器里能看到演员、umap 有内容、CARLA 也能加载，但画面什么都没有）。
**沿用已有 umap，资产同名替换即可。**

**第 5 步：关掉视觉网格的碰撞**

ImportAssets 的 `bAutoGenerateCollision=1` 会给每个合并网格生成碰撞。
合并网格的包围盒横跨全校，结果整个校区变成实心，**车辆无法生成**。

```python
for a in static_mesh_actors:
    if "collision" in mesh_name:
        continue
    c = a.static_mesh_component
    c.set_collision_profile_name("NoCollision")
    c.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
```

碰撞只靠独立制作的碰撞面（2 m 网格，115,746 顶点，HiddenInGame，Complex-as-Simple）。

### 5.3 坐标变换（重要）

```
世界坐标 = 0.5 × 模型坐标 - (0.5 × 模型包围盒中心)

模型包围盒中心 = (-676.1, 1013.2) 米
所以 actor 的 location = (33805, 50660, 0) 厘米
actor 的 scale = 0.5
```

UE 单位是厘米，CARLA Python API 是米。**CARLA 加载 xodr 时会把 y 取反**。

---

## 6. 光照

### 现象

默认天气下，建筑背光面和大片深色沥青会接近纯黑。

### 原因（排查过的）

1. **CARLA 的 `BP_Sky` 蓝图控制光照。** 关卡里存的天光/太阳数值，游戏启动时会被它覆盖。
   实测：把天光强度改成 2500 保存，重新读回来还是 869.6。
   → **改关卡里的灯光参数没用，要用天气 API。**
2. 默认天气太阳高度角低，阴影又长又硬。

### 解法（已验证）

```python
import carla
world.set_weather(carla.WeatherParameters(
    cloudiness=0.0, precipitation=0.0, precipitation_deposits=0.0,
    wind_intensity=0.0, sun_azimuth_angle=90.0,
    sun_altitude_angle=70.0,          # ← 关键：正午
    fog_density=0.0, fog_distance=0.0, wetness=0.0))
```

脚本：`D:\carla\campus_weather.py`（`apply(world)` 直接调）。

正午天气会改变太阳投影的方向和长度。

### 环境光遮蔽复测

在同一视角和默认天气下，单独关闭 `ShowFlag.AmbientOcclusion` 后，路面和背光墙仍有大片近黑区域。再关闭 `r.DistanceFieldAO` 后，墙面和路面恢复细节，太阳投影仍然可见。此次测试确认距离场环境光遮蔽是这些区域过黑的主要原因。

```
"-ExecCmds=ShowFlag.AmbientOcclusion 0,r.DistanceFieldAO 0"
```

普通入口 `open_undergarden.bat` 已带上这两项参数，实机日志确认两项均为 `0`。旧入口 `open_undergarden_ao_off.bat` 会调用普通入口。该设置对通过启动脚本打开的下园实例生效。

---

## 7. 已知问题 / 可以继续做的

| 问题 | 状态 | 建议 |
|---|---|---|
| Road 16 碰撞 | `s=130–180 m` 右侧高程异常，中心最大高出约 1.6 m | 2 m 碰撞网格生成时接受了有顶步道一带的高层表面。需按实际通行地面重建，并复测整条车道宽度 |
| 道路终点 | Road 10 和 Road 16 有终点；Road 16 前方可见场景边界 | 先确认实际路线、终点和掉头位置，再调整模型和路网 |
| 实机路网 | 已同步至团队仓库 `maps/undergarden_real.xodr`，与 RoadRunner 高程版一致 | `maps/undergarden.xodr` 为旧版绘制工具工作文件 |
| 默认天气偏暗 | 启动时关闭 AO 和距离场 AO，背光区域恢复细节 | 可用 `campus_weather.py` 设置正午天气 |
| 泥地/沥青偏黑 | 材质本身深色 | 可调材质 base color |
| 打包 cook | **没做** | `D:\carla\_package.bat`，约 30–60 分钟 |
| 安装脚本 | **没写** | 参照 `campus-bus-carla\scripts\install_campus_map.py`（LG600 版） |
| Git 提交 | **没提交** | 文档已放进 `campus-bus-carla\docs\`，等提交 |
| 行人/交通流 | 无行人导航数据，随机导航点返回 `None` | 先确认并烘焙可行走区域，再验证行人路线 |
| 语义分割 | 运行时 571 个对象归为 `Terrain`，道路和建筑标签数为零 | 从源资产按场景语义重新分类和导出 |

---

## 8. 排除掉的错误方向（别重复踩）

| 曾经怀疑 | 实测结论 |
|---|---|
| "按材质合并破坏了模型" | ❌ A（944 个独立对象）和 B（72 个合并）顶点/三角面/UV **完全一致**（6,578,189 / 8,985,397） |
| "贴图丢了" | ❌ 406 张全部导入，零占位图 |
| "曝光过冲" | ❌ 调曝光无变化 |
| "z-fighting" | ❌ 隐藏全部网格画面几乎不变，说明是"被剔除"不是重叠 |
| "地面没有几何" | ❌ 几何都在，是法线朝下被背面剔除了 |
| "补光灯能提亮暗部" | ❌ 补光也被 BP_Sky 覆盖，无效 |

---

## 9. 给 AI 助手的提示

1. **UI 相关**：CARLA 窗口 = UE4 的 `-game` 模式，视角由 `world.get_spectator()` 控制。
2. **改关卡前先关服务器**：`Get-Process UE4Editor | Stop-Process -Force`，否则文件被占用。
3. **UE Python 只能用 `-ExecutePythonScript=` 交互模式跑**，commandlet 模式下 `new_level`/`spawn_actor` 会崩。
4. **导入耗时约 8 分钟，启动约 3–4 分钟**，别以为是卡死。
5. **`_test_full.py` 输出 12/12 才算碰撞正常**，0/12 通常是碰撞网格问题。
6. **xodr 在运行时读取**，改 xodr 不用重新 cook，但要重启服务器。
7. **中文路径**：`D:\港中深文件\...` 存在，PowerShell 处理时注意编码。
8. **不要用 `cd /d`**（cmd 语法），PowerShell 用 `Set-Location`。

---

## 10. 数据来源与许可

- 3D 模型：<https://github.com/Josh-Zhangccc/cuhk-sz-campus-3d-models>
  许可证 **CC BY 4.0** — 使用时必须署名原作者团队。
- 路网：RoadRunner R2025a 手绘，导出 OpenDRIVE 1.4。
- CARLA：MIT License。

---

## 11. 附：关键脚本清单

存档在 `D:\carla\_snapshots\2026-12-01_0110\scripts\`：

| 脚本 | 作用 |
|---|---|
| `_export_flip2.py` | Blender：翻转法线 + 合并 + 导出 |
| `_swap_import.py` | UE：ImportAssets 导入 |
| `_no_collision.py` | UE：关掉视觉网格碰撞 |
| `_test_full.py` | CARLA：12 个出生点站立测试 |
| `_drive_test.py` | CARLA：自动驾驶测距 |
| `_measure_level.py` | UE：测关卡包围盒 |
| `check_normals.py` | Blender：统计法线朝向 |
