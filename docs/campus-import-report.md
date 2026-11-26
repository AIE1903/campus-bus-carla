# LG600 校园地图导入 CARLA —— 结果报告

**日期**：2026-11-18 凌晨
**结论**：校园几何已成功导入 CARLA 源码版并可以加载、行驶、出图。材质贴图尚未修复（几何全为默认灰白）。

---

## 最终证据

### 闭环跑通（2026-11-18 12:46）

在校园地图上跑 `straight_static` + `yolo_rule`，40 秒 800 帧：

```
地图        : map_package/Maps/LG600/LG600
停车间隔    : 5.3 m
制动响应    : 0.0 ms
指令→停稳   : 1000 ms
最大减速度  : 7.88 m/s²
误停 / 碰撞 : 0 / 无
首次检测    : 32.44 m
测距偏差    : 均值 0.69 m
```

产物：`runs/20261118_124651/`（含 8 张带检测框的标注图）。
Traffic Manager 也认了我们的路网：加载时能读到
`map_package/Maps/LG600/TM/LG600.bin`。

> ⚠️ 上面这组数是**导入当天（11-18）的第一次闭环**，相机和停车阈值后来都调过，
> 所以数字与现在不同（停车间隔现在约 2.2 m，测距偏差约 0.9 m）。
> **当前指标与五个场景的通过情况以仓库根目录 [`README.md`](../README.md) 为准**，
> 本文只负责记录「地图导入」这件事本身。

环境截图：`runs/campus_map/` 下 `campus_road_eye.jpg`、`campus_street.jpg`、
`campus_aerial.jpg`。

---

## 地图基本信息

| 项 | 值 |
|---|---|
| 地图名 | `map_package/Maps/LG600/LG600` |
| OpenDRIVE | 1893 字节（我们生成的 600 m 直线路网） |
| 出生点 | 2 个 |
| 静态网格 | 270 个（从 glb 导入，命名保留原节点名） |
| 关卡 actor | 1506 个 StaticMeshActor |
| 服务端启动 | `UE4Editor.exe <uproject> /Game/map_package/Maps/LG600/LG600 -game -carla-server` |
| 启动耗时 | 首次约 40 分钟（编译着色器），之后 60 秒 |

截图（`runs/campus_map/`）：

- `campus_road_eye.jpg` —— 路面视角，能看到路灯、栏杆、建筑
- `campus_street.jpg` —— 街道视角
- `campus_aerial.jpg` —— 俯视
- `campus_first_look.jpg` —— 首次加载验证

---

## 完整流程（可复现）

### 0. 工具链

```
Visual Studio 2022 (NativeGame + NativeDesktop workload)
Windows SDK 10.0.26100 · MSVC 14.44
CMake 3.31.6 + Ninja（VS 自带）
GNU Make 3.81（GnuWin32，CARLA 强制要求）
7-Zip · Blender 5.3
UE4_ROOT=D:\UE4
```

### 1. 编译 Unreal Engine 4.26（CARLA fork）

```powershell
git clone --depth 1 -b carla https://github.com/CarlaUnreal/UnrealEngine.git D:\UE4
cd D:\UE4
Setup.bat                    # 下载约 40 GB 依赖
GenerateProjectFiles.bat     # 顺带编译 UnrealBuildTool
Engine\Build\BatchFiles\Build.bat UE4Editor Win64 Development -MaxParallelActions=8
```

⚠️ **必须限制 `-MaxParallelActions`**。默认按 32 个逻辑核开进程，16 GB 内存会
被 PCH 打爆（`C1076 / C3859`），系统直接卡死重启。8 是这台机器的安全值。

⚠️ `Setup.bat` 会在最后报一个 403（`Engine/Source/ThirdParty/Licenses/Avid_DNxHD...pdf`
下载失败）。那是个许可证 PDF，**不影响任何功能**，`BinaryPrerequisitesMarker.dat`
照样生成，可以忽略。

### 2. 编译 CARLA

```powershell
git clone -b ue4-dev https://github.com/carla-simulator/carla D:\carla
cd D:\carla
Update.bat                   # 拉 47 GB 资产（Bitbucket LFS）

# 关键：必须先进 MSVC 环境，否则找不到 cl.exe
# 见 D:\carla\_build.bat
make server                  # LibCarla，约 40 分钟（含 Boost/Xerces 编译）
make CarlaUE4Editor          # CARLA 插件，约 40 分钟
```

⚠️ **Python 版本必须和 Boost 一致**。第一次 `make server` 时系统 Python 3.13
在 PATH 里，Boost 编出了 `libboost_python313`；后来用 Python 3.11 编译 PythonAPI
时链接失败（79 个未解析符号）。解决办法是删掉 boost 安装目录，
把 conda 的 3.11 放到 PATH 前面重跑 `make setup`，得到 `libboost_python311`。

### 3. 生成路网与几何

```powershell
# 由 route.json 生成 OpenDRIVE（600 m 直线，左右各 2 车道）
python scripts/make_xodr.py

# glb -> fbx（Blender headless）
blender --background --factory-startup --python scripts/glb_to_fbx.py -- input.glb output.fbx
```

### 4. 导入

文件必须放 `D:\carla\Import\`（**不是** `Unreal\CarlaUE4\Import`），
且 **fbx 与 xodr 同名**：

```
D:\carla\Import\
    LG600.fbx
    LG600.xodr
```

```powershell
python D:\carla\Util\BuildTools\Import.py --package map_package
```

⚠️ `make import` 在 Windows 上跑不起来（它直接执行 `.py`，cmd 不认），
要用 Python 显式调用。

⚠️ 先禁用 RenderDocPlugin（`CarlaUE4.uproject` 里 `"Enabled": false`），
否则会弹一个 "Locate main RenderDoc executable..." 的模态框把流程卡死。

⚠️ 导入前必须删干净 `Content/map_package`，否则第二次导入会报 270 个
「资产已存在」错误。

⚠️ 需要先编 `ShaderCompileWorker`，否则材质着色器编不了：
```
Build.bat ShaderCompileWorker Win64 Development
```

### 5. 建关卡（CARLA 不会自动做这一步）

`make import` 只把 FBX 导成**资产**，不会放进关卡。用 UE Python 脚本摆：

```
UE4Editor.exe D:\carla\Unreal\CarlaUE4\CarlaUE4.uproject ^
    -ExecutePythonScript="D:\carla\_build_level.py" -nosplash
```

脚本逻辑（`D:\carla\_build_level.py`）：
1. 载入 `Static/Terrain/LG600/` 下 270 个 StaticMesh
2. 新建关卡 `/Game/map_package/Maps/LG600/LG600`
3. **每个网格放在原点、actor 缩放设 0.01**
4. 保存

为什么放原点 + 0.01 缩放：探针确认这些网格的顶点是**世界坐标烘焙**的，
而且整体大了 100 倍（原点 X 到 578 万 cm）。统一放原点、等比缩小，
相对位置保持不变。

⚠️ 必须用 `-ExecutePythonScript`（完整编辑器会话），不能用
`-run=pythonscript`（commandlet 不允许建关卡，直接崩）。

### 6. 运行

```powershell
UE4Editor.exe D:\carla\Unreal\CarlaUE4\CarlaUE4.uproject ^
    /Game/map_package/Maps/LG600/LG600 -game -carla-server ^
    -windowed -ResX=960 -ResY=540 -quality-level=Low
```

验证：`python scripts/verify_campus_map.py`
拍照：`python scripts/shot_campus.py`

---

## 还没解决的问题

### 1. ~~材质贴图全部丢失~~ —— 已解决

**症状**：所有材质回落到默认灰白，UE 日志里 270 次
`Unable to find Texture file ...\maps\textures\packed\Image_16`。

**根因**：glb 里的贴图是内嵌的，Blender 载入后处于「打包」状态。
`embed_textures=True` 导出的 FBX 存的是 Blender **会话内的绝对临时路径**，
UE 端自然找不到。

**修复**：导出前先把 27 张图显式解包成 PNG，落到 FBX 同目录的
`textures/` 和 `LG600.fbm/`，再用 `path_mode='COPY'` 导出相对路径。
重新导入后 `Unable to find Texture` 从 270 次降到 **0 次**，
并生成了 **28 个贴图资产**。

**顺带发现的第二个错误**：同一次修改里我把 `global_scale` 从 100 改成了 1.0，
结果几何尺寸从「大 100 倍」变成正确——见下一条。两个问题是一起修的。

### 1b. ~~几何大了 100 倍~~ —— 已解决

**症状**：关卡实测 `X 64000 m / Y 12000 m / Z 9452 m`，
正好是期望值（640/120/94.5）的 100 倍。

**根因**：`glb_to_fbx.py` 导出时 `global_scale=100`（米→厘米），
而 CARLA 导入用的 `bConvertSceneUnit=1` 又会再做一次米→厘米，乘了两遍。

**修复**：导出时 `global_scale=1.0`，让 UE 自己做单位转换。

**验证**：`_measure_level.py` 实测 `X 640.0 / Y 120.0 / Z 94.5`，
与 glb 原始包围盒一分不差，`VERDICT: SIZE_OK`。

⚠️ 中途试过用「在原点摆放 + actor 缩放 0.01」来补救，**失败了**：
`StaticMeshActor` 默认是 Static 组件，`set_actor_scale3d` 被静默忽略
（测出来 scale 分布仍是 1.000）。正确做法是从源头修单位，不是事后缩放。

### 2. 过曝与黑天空

自定义关卡没有 Sky Sphere / Sky Light / PostProcessVolume，所以：
- 晴天直接过曝（亮度 195），细节被冲掉
- 阴天/低太阳角时天空是全黑

当前靠 `world.set_weather()` 折中（cloudiness=55, sun_altitude=28），
亮度 149，勉强能看。根治办法是往关卡里加一个 PostProcessVolume
固定曝光 + 一个 Sky Light。

### 3. 语义标签未打

CARLA 的 `MoveAssets` 把所有网格都归到了 `Terrain` 一类。
要支持语义分割相机，需要按 `Roads / Sidewalks / Buildings / Vegetation`
重新分类。

### 4. 行人导航未烘焙

`build_binary_for_navigation` 需要 `FBX2OBJ.exe`，`Util/DockerUtils/dist`
里没有（官方靠 Docker 镜像提供）。所以 `controller.ai.walker` 在这张图上不能用。

### 5. 路网与几何可能不完全对齐

xodr 是从 `route.json` 独立生成的（原点在路线起点、朝 +X、单位米），
几何是 glb 自带的坐标系。目前没做精确对齐验证，只能说车辆能在路上跑、
出生点合理。要做逐点比对需要额外标定。

---

## 关键数字

| 项 | 值 |
|---|---|
| UE 源码 + 编译产物 | 104 GB |
| CARLA 仓库 + 资产 + 编译 | 约 90 GB |
| 磁盘总消耗 | 约 195 GB |
| 完整编译时间 | UE 约 45 分钟（8 并行）、CARLA 约 80 分钟 |
| 首次加载地图 | 约 40 分钟（着色器编译），之后 60 秒 |
