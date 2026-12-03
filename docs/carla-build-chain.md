# 从零重建校巴资产（Windows）

> **状态：2026-12-04 已实跑验证。** 从仓库内脚本完整走了一遍：Blender 重导 → UE 导入（42 资产 / 39 材质槽）
> → 重建物理体 → cook（84 文件）→ 装包 → 42 辆 / 落地 0.4 m 稳定 / 三角度外观图。
> 与 v1.1.2 清单对比：96 个文件全部存在、无多余；其中 42 个（网格+材质+骨骼+物理体）hash 不同
> （重导入会产生新 GUID，属预期），蓝图与注册表 54 个逐字节一致。


> 目标：一个新克隆 + 一台干净 Windows，能只靠仓库内脚本，从 FBX 重建出可安装的资产。
> 资产本身不进 git（方案 B），见 `assets/manifest.json`。

## 前置

| 依赖 | 版本 / 位置 |
|---|---|
| UE4.26 源码版（CARLA fork） | `C:\carla\build\UE4`，已编译出 `UE4Editor-Cmd.exe` |
| CARLA 源码工程 | `C:\carla\build\carla\Unreal\CarlaUE4` |
| 官方 CARLA | 0.9.16 Windows 打包版，`C:\carla\CarlaUE4` |
| Blender | 4.x（Linux 或 Windows 均可，脚本无头运行） |
| Python | 3.12 + `carla==0.9.16`、`numpy` |

## 步骤

### 1. 重导 FBX（Blender）

```bash
blender -b -noaudio --python tools/blender/reexport_fbx_cm.py
# 输入 assets/vehicles/CampusBus_AIE1903/CampusBus_AIE1903.fbx
# 输出 /tmp/CampusBus_AIE1903_cm2.fbx（网格 1200 单位 = 12 m，轮骨 285 cm）
```

脚本会打印 `DIMS (1200.0, 314.77, 358.75)` 与轮骨位置，这两个数必须对上。

### 2. 导入 UE（带材质）

```powershell
# 先把 FBX 拷到 C:\carla\CampusBus_AIE1903_cm2.fbx
UE4Editor-Cmd.exe <proj> -run=pythonscript -script="C:\carla\tools\import_fbx_with_materials.py" -unattended -nosplash -nullrhi -stdout
```

关键参数：`automated=True`（否则 Slate 断言崩溃）、`import_uniform_scale=0.01`、
`import_materials=True`、`create_physics_asset=True`。
导入后应得到 42 个资产（网格 + 39 材质 + Skeleton + PhysicsAsset）。

### 3. 补物理体（commandlet）

把 `Unreal/Tools/CreatePhysicsAssetCommandlet.{h,cpp}` 拷进
`C:\carla\build\carla\Unreal\CarlaUE4\Source\CarlaUE4\`，然后：

```powershell
tools\windows\build.cmd        # 增量编译，约 2 秒
tools\windows\run_pa6.cmd      # 在 Vehicle_Base 上放盒体 550×140×120 cm，中心 z=230
```

### 4. cook

```powershell
tools\windows\cook.ps1
# 输出 Saved\Cooked\WindowsNoEditor\CarlaUE4\Content\CampusBus，应为 84 个文件
```

### 5. 装进官方包

```powershell
tools\windows\install_bus.ps1        # 备份 VehicleFactory 后拷贝 cooked 资产
```

使用者从 release 装的是 `release/Install-CampusBus.ps1`，二者等价。

### 6. 验证

```powershell
tools\windows\clean_start.ps1        # 杀进程 + 起官方服务
python scripts/run_undergarden_shuttle_bus.py --carla-root C:\carla --no-render
```

期望：`PASS | 684.6 m, 3 intermediate stops, collisions=3`。

## 已知坑

1. **FBX 单位**：UE 对顶点做单位换算、对骨骼不做。必须先在 Blender 里把网格+骨架一起放大 100 倍。
2. **Python 导入**：`automated=False` 会调用 Slate 弹窗，在 commandlet 里直接崩溃。
3. **工作目录**：`CarlaUE4-Win64-Shipping.exe` 必须从 `Binaries\Win64` 启动，否则不监听端口。
4. **子进程**：ssh 会话结束会杀掉子进程；起服务、跑客户端、杀进程必须写在同一个脚本里。
5. **cook 输出目录**：`-cookdir` 不生效时落在 `Saved/Cooked/WindowsNoEditor`。
6. **残留进程**：源码 `UE4Editor` 会占住 2000 端口，客户端连上它会报 `failed to generate map`。
