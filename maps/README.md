# 校园地图材料

本目录是「把 LG600 校园搬进 CARLA」的**源材料**。

| 文件 | 是什么 |
|---|---|
| `LG600_environment.fbx` | 21.9 MB，270 网格 / 353,466 面，27 张贴图解包在同目录的 `textures/` 和 `LG600.fbm/` |
| `LG600.xodr` | 600 m 直线路网，左右各 2 车道，宽 3.5 m，2 个出生点 |

生成脚本：`scripts/inspect_glb.py`（看资产结构）、`scripts/glb_to_fbx.py`（Blender 转换）、
`scripts/make_xodr.py`（生成路网）。三个都可以重跑。

> **完整的导入流程和每一个坑的成因，见
> [`docs/campus-import-report.md`](../docs/campus-import-report.md)。**
> 本文只给最短的操作路径，细节和排查过程都在那份报告里。

---

## 前提

**导入**自定义地图必须有 **CARLA 源码版**（打包版没有 Unreal 编辑器）。
官方文档写明：打包版只能走 Linux + Docker 导入。

编译步骤（Windows，UE 4.26 源码 + CARLA）同样记在
[`docs/campus-import-report.md`](../docs/campus-import-report.md) 的「完整流程」一节。

---

## 第 1 步：放进 Import 目录

**注意是 `<CARLA_ROOT>\Import\`，不是 `Unreal\CarlaUE4\Import\`。**

```
<CARLA_ROOT>\Import\
    ├── LG600.fbx       ← 文件名必须和 xodr 同基，所以要从 LG600_environment.fbx 改名
    ├── LG600.xodr
    ├── LG600.fbm\      ← 27 张解包贴图
    └── textures\
```

**`.fbx` 和 `.xodr` 必须同名同基**，否则 `Import.py` 匹配不上。

## 第 2 步：导入

```powershell
# Windows 上 make import 跑不起来（它直接执行 .py，cmd 不认），要显式调 Python
python <CARLA_ROOT>\Util\BuildTools\Import.py --package map_package
```

⚠️ 三个前置条件，缺一个就会卡住：

1. **先禁用 RenderDocPlugin**（`CarlaUE4.uproject` 里 `"Enabled": false`）。
   否则会弹一个 "Locate main RenderDoc executable..." 的模态框把流程锁死。
2. **先编出 `ShaderCompileWorker`**，否则材质着色器编不了：
   `Build.bat ShaderCompileWorker Win64 Development`
3. **导入前删干净 `Content/map_package`**，否则第二次导入会报 270 个「资产已存在」。

成功后产物位置（**不是** `Content/Carla/Maps/`）：

```
Content/map_package/Maps/LG600/LG600.umap          ← 但这时是空关卡
Content/map_package/Static/Terrain/LG600/*.uasset  ← 270 个静态网格
Content/map_package/Maps/LG600/OpenDrive/LG600.xodr
```

## 第 3 步：建关卡（`Import.py` 不会做这一步）

`Import.py` 只把 FBX 导成**资产**，不会摆进关卡——它假设 FBX 是 RoadRunner 导出的
整块地图。我们这种 270 个对象的场景它不处理。

```powershell
UE4Editor.exe <uproject> -ExecutePythonScript="D:\carla\_build_level.py" -nosplash
```

脚本做三件事：载入 `Static/Terrain/LG600/` 下 270 个网格 → 新建关卡 →
**每个网格放在原点** → 保存。

⚠️ 必须用 `-ExecutePythonScript`（完整编辑器会话），不能用 `-run=pythonscript`
（commandlet 不允许新建关卡，会直接崩）。

⚠️ **不要**试图用 actor 缩放来修尺寸：`StaticMeshActor` 默认是 Static 组件，
`set_actor_scale3d` 会被静默忽略（实测 scale 分布仍是 1.000）。

## 第 4 步：补光照

自定义关卡是从空模板建的，没有天空球/天光/后处理，会出现「晴天过曝、阴天全黑」。

```powershell
UE4Editor.exe <uproject> -ExecutePythonScript="D:\carla\_add_lighting.py" -nosplash
```

加一个 PostProcessVolume（曝光钳在 0.4–2.0）、一个平行光、一个天光。

## 第 5 步：跑起来

```powershell
UE4Editor.exe <uproject> /Game/map_package/Maps/LG600/LG600 ^
    -game -carla-server -windowed -ResX=960 -ResY=540 -quality-level=Low
```

**客户端配置**（`campus_vla/config.py`）：

```python
TOWN = None      # ★ 必须是 None，让服务端带着地图启动
```

⚠️ **不要写 `TOWN = "LG600"`**：CARLA 的 `load_world()` 只在 `/Game/Carla/Maps/`
下找短名，自定义地图不在那儿，找不到会一直等到超时（实测踩过）。

客户端要用**源码版编译出来的 wheel**，版本必须和服务端一致：

```powershell
pip uninstall carla
pip install <CARLA_ROOT>\PythonAPI\carla\dist\carla-0.9.16-cp311-*.whl
```

## 第 6 步：验证

```powershell
python scripts/verify_campus_map.py       # 地图能加载、车能开、相机能出图
python scripts/check_road_network.py      # 路网四件套：OpenDRIVE/拓扑/出生点/TM
python scripts/check_lanes.py             # 逐条车道探测
python scripts/shot_campus.py             # 出校园环境截图
```

`check_road_network.py` 的第 6 项最关键：把车放到 waypoint 上，看它落在路面网格的
什么高度。偏差 < 1 m 才说明**虚拟路网和三维几何是对齐的**（实测 −0.03 ~ −0.09 m）。

---

## 三个必须知道的坑

### 1. 尺度：导出时**不要**乘 100

`glb` 是米，CARLA 导入时的 `bConvertSceneUnit=1` 会自己做米→厘米。
导出时再 `global_scale=100` 就大了一百倍（实测原点跑到 578 万 cm，整场景 58 km）。

正确做法：`global_scale=1.0`。验证方法是量关卡包围盒，应该是 640 × 120 × 94.5 m。

### 2. 贴图：必须解包到磁盘再导出

`glb` 里的贴图是内嵌的，Blender 载入后是「打包」状态，`embed_textures=True`
导出的 FBX 存的是 Blender 会话内的**绝对临时路径**，UE 端全是
`Unable to find Texture file`。

正确做法：导出前把 27 张图存成 PNG 到 FBX 同目录，再 `path_mode='COPY'` 导出相对路径。

### 3. 语义标签和行人导航还没做

| 缺口 | 影响 |
|---|---|
| 270 个网格全部归在 `Terrain` 一类 | 语义分割相机不可用 |
| 行人导航未烘焙 | `controller.ai.walker` 用不了（缺 `FBX2OBJ.exe`，官方靠 Docker 镜像提供） |

打标签用 UE 编辑器的 Actor Tag（`Roads` / `Sidewalks` / `Buildings` / `Vegetation` /
`Poles` / `Fences`），导航用 `Window → AI → Generate Pedestrian Navigation`。
