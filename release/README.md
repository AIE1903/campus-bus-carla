# 校巴 CampusBus_AIE1903 · CARLA 0.9.16 Windows

12 米校巴（`vehicle.aie1903.campusbus`）的 CARLA 资产包。装进官方 CARLA 0.9.16
Windows 打包版后，可以在场景里生成、驾驶、挂六路相机。

> 本文档按「没参与过这个项目的人照着做就能跑通」写。
> 每一步都给了**命令**、**期望输出**；期望对不上就停下，别往下走——
> 后面会给出看起来正常、实际是错的结果。

---

## 0. 用哪个包

| 版本 | 用不用 | 说明 |
|---|---|---|
| **`v1.1.2-campusbus-windows`** | ✅ **用这个** | 资产完整，安装脚本可用 |
| `v1.1.1-campusbus-windows` | ❌ | 资产与 v1.1.2 **逐字节相同**，但安装脚本坏了（见下） |
| `v1.1-campusbus-windows` | ❌ | 39 个材质槽全空，车是灰模 |
| `v1.0-undergarden-windows` | 另装 | 下园地图包，不是校巴 |

> **旧版安装脚本为什么坏**：`Install-CampusBus.ps1` 存成 UTF-8 **无 BOM**，
> Windows PowerShell 5.1 会按 ANSI 读，中文字符串乱码后引号错位，**整个脚本一行都不执行**，
> 却也不报错——`Content/CampusBus` 保持为空，看着像装上了。
> 如果已经装了旧版，去 `CarlaUE4/Content/CampusBus` 数一下文件：84 个就是装上了，资产本身没问题。

---

## 1. 前置条件

| 项 | 要求 | 怎么检查 |
|---|---|---|
| CARLA 0.9.16 Windows 打包版 | `CarlaUE4/Binaries/Win64/CarlaUE4-Win64-Shipping.exe` 存在 | `Test-Path <CARLA根>\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe` |
| Python **3.12** | 官方 CARLA 客户端只发 cp312 的 Windows 轮子 | `py -3.12 -V` |
| CARLA Python 客户端 | **必须装**，否则第 4 步跑不了 | `py -3.12 -c "import carla"` |
| 仓库访问权限 | 仓库是 private，下载 release 需要 AIE1903 组织成员身份 | 浏览器能打开 release 页 |

装 CARLA 客户端（用打包版自带的轮子，不要 conda/pip 另找版本）：

```powershell
py -3.12 -m pip install "C:\carla\PythonAPI\carla\dist\carla-0.9.16-cp312-cp312-win_amd64.whl"
py -3.12 -c "import carla; print('ok')"
```

**本包实测过的环境**（别的不保证，但下面的数都出在这台上）：
Windows 11 专业版 build 26300 · RTX 5060 Ti · 32 GB 内存 · Python 3.12.10。

---

## 2. 下载并解压

到 [releases](https://github.com/AIE1903/campus-bus-carla/releases) 下 `CampusBus_v112.zip`（8.84 MB）：

```powershell
$zip = "$env:USERPROFILE\Downloads\CampusBus_v112.zip"
# 浏览器下载也行；核一下哈希
(Get-FileHash $zip -Algorithm SHA256).Hash.ToLower()
# 期望：3633d21f5f0bb3d6348b5f9af3f895cdd3715b5ef2d1c470d95b50a76ec4e656

Expand-Archive $zip -DestinationPath "$env:USERPROFILE\Downloads\CampusBus_v112" -Force
cd "$env:USERPROFILE\Downloads\CampusBus_v112"
dir    # 期望看到：Content（目录）、Install-CampusBus.ps1、README.md
```

> 解压出来应该是 **98 个文件**（96 个资产 + 脚本 + 本说明）。
> 右键「全部解压缩」有时会多套一层同名目录，`dir` 看不到 `Install-CampusBus.ps1` 就是套了，
> `cd` 进内层即可。

---

## 3. 安装

```powershell
powershell -ExecutionPolicy Bypass -File .\Install-CampusBus.ps1 -CarlaRoot C:\carla
```

`-CarlaRoot` 填 CARLA 打包版的根目录（里面有 `CarlaUE4\` 的那一层，**不是** `CarlaUE4` 里面）。

脚本做三件事：

1. 备份官方 `VehicleFactory` → `VehicleFactory.bak-<时间戳>.uasset/.uexp`
2. 拷贝 `Content/CampusBus`、`Content/Carla/Blueprints/Vehicles/CampusBus`
3. 用带校巴的 `VehicleFactory` 替换官方版本

**不改 `DefaultEngine.ini`**，所以和地图包可以按任意顺序装。

跑完应该看到（中文）：

```text
已备份 VehicleFactory 至 VehicleFactory.bak-<时间戳>.*
已拷贝 96 个资产文件
校巴已安装完
...
```

### 装完先数文件（30 秒，别跳过）

```powershell
(Get-ChildItem C:\carla\CarlaUE4\Content\CampusBus -Recurse -File).Count                       # 期望 84
(Get-Item   C:\carla\CarlaUE4\Content\Carla\Blueprints\Vehicles\VehicleFactory.uasset).Length   # 期望 65551
```

- `84` = 6 个核心资产 + 78 个材质。**少于 84 说明材质没装**，车会变灰模但仍能开，不数看不出来。
- `65551` = 带校巴的 VehicleFactory（官方是 `64945`）。

---

## 4. 验证（四条，全部要过）

### 4.1 起服务

工作目录**必须**是 `Binaries\Win64`，否则不监听端口而且不报错：

```powershell
Set-Location C:\carla\CarlaUE4\Binaries\Win64
.\CarlaUE4-Win64-Shipping.exe -carla-server -world-port=2000 -RenderOffScreen -windowed
```

> 注意是 PowerShell：`cd /d C:\...` 是 cmd.exe 的写法，在 PowerShell 里会报
> 「找不到接受实际参数的位置形式参数」，用 `Set-Location` 或直接 `cd C:\...`。

这台机器上约 **9 秒**端口就通了（地图大时会到 1–2 分钟）。别急着连，先等提示窗口出现。
不要加 `-abslog`，会让进程静默退出。

想要有画面的窗口（不是验证必需）：

```powershell
CarlaUE4-Win64-Shipping.exe -dx12 -windowed -quality-level=Epic -SystemSettings=Undergarden
```

### 4.2 车数（期望 `42 True`）

把下面存成 `check.py` 再跑，别在 REPL 里手敲：

```python
import carla
c = carla.Client('127.0.0.1', 2000); c.set_timeout(30)
lib = c.get_world().get_blueprint_library()
vehicles = [b.id for b in lib.filter('vehicle.*')]
print(len(vehicles), 'vehicle.aie1903.campusbus' in vehicles)
```

```powershell
py -3.12 check.py
# 期望：42 True
```

### 4.3 生成一辆并量尺寸

```python
import carla
c = carla.Client('127.0.0.1', 2000); c.set_timeout(30)
w = c.get_world()
bp = w.get_blueprint_library().filter('vehicle.aie1903.campusbus')[0]
v = w.spawn_actor(bp, w.get_map().get_spawn_points()[0])
print(v.bounding_box.extent)   # 期望 (6.00, 1.57, 1.79)
v.destroy()                    # 清掉，免得后面几段再生成时占住同一个生成点
```

`extent` 是**半长**，乘 2 才是 12.0 × 3.15 × 3.59 m。
在下园图上 `get_spawn_points()` 有 26 个点，第 0 个能放下 12 米车。

### 4.4 落地稳定性（**注意口径**）

生成瞬间车身在路面上方，会**下落约 0.5 米并回弹一次**，约 3.4 秒收敛。这是正常的，
不是模型坏了。所以要测的不是"下落多少"，而是"停稳之后还漂不漂"。

**口径**：同步模式 `fixed_delta_seconds = 0.05`，生成后 tick 100 次，取最后 20 次（1 秒）的 z 变化。

```python
import carla
c = carla.Client('127.0.0.1', 2000); c.set_timeout(30)
w = c.get_world()
s = w.get_settings(); s.synchronous_mode = True; s.fixed_delta_seconds = 0.05
w.apply_settings(s); w.tick()

bp = w.get_blueprint_library().filter('vehicle.aie1903.campusbus')[0]
v = w.spawn_actor(bp, w.get_map().get_spawn_points()[0])
zs = []
for _ in range(100):
    w.tick(); zs.append(v.get_location().z)

final = zs[-1]
settle = next((i + 1 for i in range(len(zs) - 1, -1, -1) if abs(zs[i] - final) > 0.01), 0)
print('drop_from_first_tick =', round(zs[0] - final, 3))   # 期望 ~0.504
print('settle_ticks_to_1cm  =', settle)                    # 期望 ~68
print('steady_dz_last_1s    =', round(max(zs[-20:]) - min(zs[-20:]), 4))  # 期望 0.0
print('steady_dz_last_2s    =', round(max(zs[-40:]) - min(zs[-40:]), 4))  # 期望 ~0.025

v.destroy(); s.synchronous_mode = False; w.apply_settings(s)
```

| 量 | v1.1.2 实测 |
|---|---|
| 生成后首个 tick → 最终静止 | 下落 **0.504 m** |
| 收敛到「距最终值 1 cm 内」 | **68 tick = 3.4 s** |
| 停稳后 1 秒内 z 变化 | **0.000 m** |
| 停稳后 2 秒内 z 变化 | **0.025 m**（悬挂余振） |

> 旧文档写的 `dz_max = 0.003 m` 讲的是**行驶中**的抖动，却被写成「落地稳定」。
> 照上面的步骤量落地会得到 0.5 m 的下落量，容易误以为资产坏了。
> 两个量分开写清楚，数值以本表为准（2026-12-04 复测）。

### 4.5 六路相机（可选，但这是主用途）

```python
import time, carla
c = carla.Client('127.0.0.1', 2000); c.set_timeout(30)
w = c.get_world()
bp = w.get_blueprint_library().filter('vehicle.aie1903.campusbus')[0]
v = w.spawn_actor(bp, w.get_map().get_spawn_points()[0])

spec = {'front': (5.0, 0.0, 3.95, -19.0), 'rear': (-5.0, 0.0, 3.95, -15.0),
        'left_front': (4.2, -1.5, 3.95, -12.0), 'right_front': (4.2, 1.5, 3.95, -12.0),
        'left_rear': (-4.2, -1.5, 3.95, -12.0), 'right_rear': (-4.2, 1.5, 3.95, -12.0)}
frames = {}
acts = []
for name, (x, y, z, pitch) in spec.items():
    b = w.get_blueprint_library().find('sensor.camera.rgb')
    b.set_attribute('image_size_x', '640'); b.set_attribute('image_size_y', '360')
    b.set_attribute('fov', '110')
    a = w.spawn_actor(b, carla.Transform(carla.Location(x=x, y=y, z=z),
                                        carla.Rotation(pitch=pitch)), attach_to=v)
    frames[name] = []
    a.listen(lambda img, n=name: frames[n].append(img))
    acts.append(a)

time.sleep(3.0)
for name, a in zip(spec, acts):
    n = len(frames[name])
    print(name, 'frames=', n, 'size=', (frames[name][-1].width, frames[name][-1].height) if n else None)
    a.stop(); a.destroy()
v.destroy()
# 期望：六路都 frames >= 1，size = (640, 360)
```

2026-12-04 实测：六路各拿到 6–12 帧（3 秒），分辨率 640×360，
画面亮度均值 125–166（非黑屏）。

---

## 5. 已实测结果

| 项 | 结果 | 口径 / 日期 |
|---|---|---|
| 安装 | 96/96 文件与 release 逐字节一致 | `Get-FileHash` 逐文件比对，2026-12-04 |
| 车数 | 42 辆，含 `vehicle.aie1903.campusbus` | 下园图，2026-12-04 |
| 尺寸 | 12.0 × 3.15 × 3.59 m | `bounding_box.extent × 2`，2026-12-04 |
| 落地 | 3.4 s 收敛，停稳后 1 s 内 0.000 m | 同步模式 20 tick 采样，2026-12-04 |
| 六路相机 | 六路同时出图 640×360 | 每路 ≥6 帧，2026-12-04 |
| 四站线路 | 684.6 m，停靠误差 0.3 / 1.2 / 1.1 / 0.7 m | 2026-12-03 记录，**本次未重跑** |

---

## 6. 已知限制

1. **原版四站线路末段跑不了**：终点在 Road 10 反向车道，需要调头，12 米车做不到。
   我们把终点改到同向的 Road 11 才跑通。改线路，不改资产。
2. **路面凸起处有 3 次小冲量接触**（Road 16 s≈96，冲量 18–459）：同位置 Audi 和重卡都是 0 次，
   判断是只有长车触发的路面接缝。**不宣称零碰撞。**
3. **发动机扭矩曲线仍是 Audi A2 的**：12 吨车动力偏弱，建议用速度闭环控制油门。
4. **相机是运行时挂载的**，不是 Skeleton Socket（UE4 Python 写不了 socket）。
   挂载代码见仓库 `campus_vla/sim/mount.py` 与 `scripts/mount_cameras.py`。
5. **地图包不含在本 ZIP 里**：要跑校园路线得另装
   [下园地图包](https://github.com/AIE1903/campus-bus-carla/releases/tag/v1.0-undergarden-windows)（975 MB），
   它自带 `Install-Undergarden.ps1`。本包的验证四条**不需要**地图包。

   装地图包（本地磁盘上约 8 秒，实测）：

   ```powershell
   # 解压到任意目录，然后在该目录里执行。$carla 必须改成你自己的路径
   $carla = 'C:\carla'
   .\Install-Undergarden.ps1 -CarlaRoot $carla
   # 有画面地启动（跑路线要用这个，-SystemSettings=Undergarden 不能省）
   & "$carla\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe" -dx12 -windowed -quality-level=Epic -SystemSettings=Undergarden
   ```

   - 顺序无所谓：地图包和本包都只改自己的东西（地图包改 `GameDefaultMap`，本包只换 `VehicleFactory`），
     两个都装完是先地图后校巴还是反过来都一样。
   - 两个包的官方说明见
     [UNDERGARDEN_WINDOWS.md](https://github.com/AIE1903/campus-bus-carla/blob/main/docs/UNDERGARDEN_WINDOWS.md)。
   - 恢复原默认地图：把 `CarlaUE4/Config/DefaultEngine.ini.bak-undergarden` 改回 `DefaultEngine.ini`；
     地图文件留在 `Content/undergarden` 也不会被加载。


---

## 7. 恢复官方 VehicleFactory

```powershell
$vf = "C:\carla\CarlaUE4\Content\Carla\Blueprints\Vehicles"
dir $vf\VehicleFactory*     # 看大小：64945 = 官方，65551 = 带校巴
```

**推荐**用原始官方版（不依赖安装脚本留下的备份）：

```powershell
Copy-Item C:\carla\official-backup\VehicleFactory.uasset $vf\VehicleFactory.uasset -Force
Copy-Item C:\carla\official-backup\VehicleFactory.uexp   $vf\VehicleFactory.uexp   -Force
```

`official-backup` 是 0.9.16 官方原版，若这台机器上没有，就用
`VehicleFactory.bak-<时间戳>`（**先确认它的大小是 64945**）。

> 警告：连装两次的话，第二次的 `.bak` 备份到的是**上一次装进去的校巴版**，不是官方版。
> 靠时间戳猜不可靠，永远先看大小。

恢复后 `Content/CampusBus` 里的文件不用删——没有 VehicleFactory 引用它就不会被加载。
恢复后车数应回到 **41**（并确认 `vehicle.aie1903.campusbus` 不在列表里）。

---

## 8. 这份说明的来历

2026-12-04 做了一次「新人视角演练」：把打包版退回官方状态，
只照本文件从**下载→解压→安装→验证**走一遍，中途不看任何别的记录。改动都在本文里：

- 补了「用哪个版本」和下载/解压命令（原文直接从跑脚本开始）
- 补了 Python 客户端安装（原文没提前置，新人会卡在 `No module named carla`）
- 补了装完先数文件的两条命令
- 把「落地稳定 `dz_max=0.003 m`」拆成「落地收敛」与「停稳后漂移」两件事并写明口径
- 补了六路相机的可执行验证脚本（原文只在「实测」里提了一句）
- 恢复官方 VehicleFactory 改为指向 `official-backup`，并加了「看大小别看时间戳」的警告
- 补了地图包的安装命令与启动参数（原文只有一个链接）

地图包那一半也演练了：把 `Content/undergarden` 移走、`DefaultEngine.ini` 恢复成装地图前的版本，
再只照地图包自己的 `README.md` 装回来 —— 8.2 秒、4358 个文件、`GameDefaultMap` 重新指向
`undergarden_real`，装完再跑本文件第 4 条，仍是 `42 True`、尺寸不变。

---

## 9. 许可

校巴模型来自 [cuhk-sz-campus-3d-models](https://github.com/Josh-Zhangccc/cuhk-sz-campus-3d-models)（CC BY 4.0），
本项目做了骨骼重建、物理体、材质与轮子参数适配。
