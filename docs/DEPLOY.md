# 部署指南（人工 / Agent 都适用）

> 目标：在一台干净的 Windows 机器上，把 **CARLA 0.9.16 + LG600 校园地图**跑起来，
> 并确认感知-决策-控制闭环可以运行。
>
> 每一步都给了 **命令**、**验证方法** 和 **期望输出**。
> 验证没通过就不要往下走——后面的步骤会给出误导性的结果。

---

## 0. 前置条件

| 项 | 要求 | 检查命令 |
|---|---|---|
| 操作系统 | Windows 10 / 11 x64 | `[System.Environment]::OSVersion.Version` |
| 显卡 | NVIDIA，显存 ≥ 8 GB | `nvidia-smi` |
| 磁盘 | 至少 **30 GB** 空闲（CARLA 18 GB + 地图 0.2 GB + Python 环境 4 GB） | `Get-Volume C,D` |
| 内存 | 建议 ≥ 16 GB | `systeminfo | findstr /C:"物理内存"` |
| Python 3.12 | **必须**，官方 CARLA 客户端只提供 cp312 的 Windows 轮子 | `py -0` |
| Git | 用来 clone 本仓库 | `git --version` |

> ⚠️ **不要**用 Python 3.13 或 3.11 装 CARLA 客户端。Windows 版官方只发 cp312 轮子，
> 版本不对会报 `No matching distribution found`。

---

## 1. 下载 CARLA 0.9.16（官方打包版）

到 <https://github.com/carla-simulator/carla/releases/tag/0.9.16> 下载
`CARLA_0.9.16.zip` 和可选的地图包，解压到例如 `D:\CARLA_0.9.16`。

**验证**——这个目录下应该能看到：

```powershell
Test-Path "D:\CARLA_0.9.16\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe"
Test-Path "D:\CARLA_0.9.16\PythonAPI\carla\dist"   # 里面有 cp312 的 wheel
```

两个都应该是 `True`。

---

## 2. 获取本仓库

```powershell
git clone https://github.com/AIE1903/campus-bus-carla.git D:\projects\campus-bus-carla
cd D:\projects\campus-bus-carla
```

---

## 3. 下载校园地图并解压

地图是 cooked 资源（解压后 221 MB），从 Release 下载：

```powershell
$zip = "D:\carla\LG600_map_package.zip"
Invoke-WebRequest `
  -Uri "https://github.com/AIE1903/campus-bus-carla/releases/download/v1.0-campus-map/LG600_map_package.zip" `
  -OutFile $zip

Expand-Archive -Path $zip -DestinationPath "D:\carla\map_package_cooked" -Force
```

**验证**——解压后应该是这个结构：

```powershell
Test-Path "D:\carla\map_package_cooked\Maps\LG600\LG600.umap"                    # True
Test-Path "D:\carla\map_package_cooked\Maps\LG600\OpenDrive\LG600.xodr"          # True
Test-Path "D:\carla\map_package_cooked\Static\Terrain\LG600\LG600_node_102_Mesh3867_p50.uasset"  # True
```

> 如果你把 zip 解压到了别的路径，记得后面 `--source` 参数要跟着改。

---

## 4. 把地图装进 CARLA

```powershell
cd D:\projects\campus-bus-carla
python scripts\install_campus_map.py `
    --carla-root "D:\CARLA_0.9.16" `
    --source "D:\carla\map_package_cooked"
```

这个脚本做三件事（缺一不可）：

1. 把 cooked 的 `map_package/` 拷进 `<CARLA>\CarlaUE4\Content\`
2. 把 `LG600.xodr` 拷进 `.../map_package/Maps/LG600/OpenDrive/`
3. 把 `CarlaUE4\Config\DefaultEngine.ini` 里的 `GameDefaultMap` 等三个键改成校园图
   （原文件会备份成 `DefaultEngine.ini.bak-campus`）

**验证**——期望输出结尾是：

```
=== 校验 ===
  LG600.umap: OK
  LG600.xodr: OK
  共 699 个文件, 221 MB

启动：直接运行 CarlaUE4-Win64-Shipping.exe，起来就是校园图。
```

再单独确认 ini 被改对了：

```powershell
Select-String -Path "D:\CARLA_0.9.16\CarlaUE4\Config\DefaultEngine.ini" -Pattern "GameDefaultMap"
# 期望: GameDefaultMap=/Game/map_package/Maps/LG600/LG600.LG600
```

---

## 5. 建 Python 3.12 环境并装官方客户端

```powershell
py -3.12 -m venv D:\carla\env312

# 客户端必须用 CARLA 发行包里自带的那个 wheel
D:\carla\env312\Scripts\python.exe -m pip install `
    "D:\CARLA_0.9.16\PythonAPI\carla\dist\carla-0.9.16-cp312-cp312-win_amd64.whl"

D:\carla\env312\Scripts\python.exe -m pip install numpy pillow
```

**验证**：

```powershell
D:\carla\env312\Scripts\python.exe -c "import carla; print('carla ok')"
# 期望: carla ok
```

> 想跑完整闭环（YOLO + 规则）还需要 torch / ultralytics / opencv，
> 见第 8 步。只验证地图的话不需要。

---

## 6. 启动服务端

```powershell
D:\CARLA_0.9.16\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe `
    -carla-server -windowed -ResX=960 -ResY=540 -quality-level=Low -nosound
```

**验证**——等 30–90 秒（首次加载要编译着色器），然后：

```powershell
netstat -ano | Select-String ":2000\s"     # 应该有一行 LISTENING
```

窗口里看到的应该是一条**校园直道**（左侧建筑、路灯列、右侧栏杆），不是城市天际线。
如果看到的是城市（Town10HD），回到第 4 步检查 ini。

---

## 7. 验证地图可用（官方客户端）

另开一个终端：

```powershell
cd D:\projects\campus-bus-carla
D:\carla\env312\Scripts\python.exe scripts\verify_with_official_client.py
```

**期望输出**：

```
地图        : map_package/Maps/LG600/LG600
OpenDRIVE   : 1893 字节
出生点      : 2
可用地图含LG600: True
生成的车辆  : vehicle.audi.a2 @ Location(x=600.002014, y=-1.750000, z=0.500000)
车速        : 1.11 m/s
截图        : ...\runs\campus_map\official_client_check.png
结论：官方 0.9.16 客户端 + 官方服务端 + 校园地图 —— 加载、生成、出图均正常。
```

截图里应该是校园道路。**到这一步，地图就算部署成功了。**

> 本流程在**全新的官方 0.9.16** 上做过干净验证：先把官方包还原成刚下载的状态
> （ini 用原版、`Content` 下只有 `Carla/`），然后**只跑第 4 步那一条命令**，
> 启动后客户端读到 `map_package/Maps/LG600/LG600`，画面是校园。
> 证据：`runs/campus_map/cleanroom_install.png`。

---

## 7.5 切换地图 / 还原成官方原版

### 想跑官方自带的地图（Town01–Town10HD）

⚠️ **改了 `GameDefaultMap` 之后，命令行参数不再生效**（传
`/Game/Carla/Maps/Town05` 仍然进校园）。要用 API 切：

```powershell
D:\carla\env312\Scripts\python.exe -c `
  "import carla; c=carla.Client('127.0.0.1',2000); c.set_timeout(300); print(c.load_world('Town05').get_map().name)"
```

⚠️ **第一次切图可能很慢**（要加载资源 + 编译着色器），实测有一次超过 180 秒超时、
服务端因此退出。建议把 `set_timeout` 设到 300 秒；如果客户端报超时，先检查服务端
进程还在不在——不在就重启，不要反复重试。

切回校园图同理：`c.load_world('LG600')`。

### 还原成刚下载的官方版本

```powershell
# ini 有备份，直接覆盖回去
Copy-Item "D:\CARLA_0.9.16\CarlaUE4\Config\DefaultEngine.ini.bak-campus" `
          "D:\CARLA_0.9.16\CarlaUE4\Config\DefaultEngine.ini" -Force

# 删掉地图
Remove-Item "D:\CARLA_0.9.16\CarlaUE4\Content\map_package" -Recurse -Force
```

两个都做完，就是官方原版（默认图回到 Town10HD_Opt）。

---

## 8. （可选）跑完整闭环

> ⚠️ **这一步没在官方环境里完整验证过。**
> 第 7 步的地图/车辆/相机链路已经验证；但 YOLO 闭环需要 torch + ultralytics
> （约 3 GB），部署文档编写时因为网络卡住没装完。
> 下面给的期望值来自**我们自己打的包**上的实测，官方包上理论上一致（地图与传感器
> 已验通，YOLO 与地图无关），但请以你自己的实测为准。

需要额外依赖（约 3 GB）：

```powershell
D:\carla\env312\Scripts\python.exe -m pip install `
    torch torchvision --index-url https://download.pytorch.org/whl/cu128
D:\carla\env312\Scripts\python.exe -m pip install -r requirements.txt
```

> 下载慢或卡住时，可以加 `--no-cache-dir` 重试，或者分两次装（先 torch 再其余）。

跑一个场景（服务端要保持运行）：

```powershell
cd D:\projects\campus-bus-carla
D:\carla\env312\Scripts\python.exe scripts\run_demo.py `
    --scenario straight_static --adapter yolo_rule --duration 40
```

**期望**最后打印产物目录，例如 `runs\20261124_185516`。然后评估：

```powershell
D:\carla\env312\Scripts\python.exe scripts\run_eval.py runs\<run_id>
```

**参考值**（我们自己包上的实测，官方包未验证）：

```
停车间隔   约 2.1–2.2 m
制动响应   0.0 ms
误停次数   0
是否碰撞   否
漏检帧数   0
全部通过:  True
```

五个场景的当前状态（2026-11-26，源码版构建上实测）：

| 场景 | 结果 | 备注 |
|---|---|---|
| `free_drive` | ✅ | 120 m，0 次误停 |
| `straight_static` | ✅ | 停车间隔 2.2 m |
| `obstacle_off_lane` | ✅ | 正确忽略道外目标 |
| `dynamic_traffic` | ✅ | TM 驱动 12 辆背景车 |
| `pedestrian_crossing` | ✅ | 误停 0；但**未跑完全程**（87 m），见仓库 README 的「已知限制」 |

> `false_stop_count` 的口径在 2026-11-26 改过：判误停时会**回看停车前 5 秒**。
> 行人横穿时车从 4 m/s 刹停要约 4 秒，停稳那一刻行人已走出走廊，只看停车窗口会误判。
> 如果你用的是旧版本代码，`pedestrian_crossing` 会显示 1 次误停。

可选脚本：

| 脚本 | 用途 |
|---|---|
| `scripts/summarize_run.py runs/<id>` | 逐帧看速度/真值/感知/状态 |
| `scripts/annotate_run.py runs/<id>` | 在录好的图上画检测框，出报告配图 |
| `scripts/check_road_network.py` | 验路网（Opendrive/拓扑/出生点/TM）与几何对齐 |
| `scripts/camera_geometry.py` | 算相机的盲区和天空占比，调俯角用 |

---

## 9. 故障排查

按"症状 → 原因 → 处理"查。

| 症状 | 原因 | 处理 |
|---|---|---|
| 启动后是城市天际线（Town10HD），不是校园 | `GameDefaultMap` 没改成功 | 重跑第 4 步；检查 `DefaultEngine.ini` 里三个键 |
| 同上，且 ini 已改对 | `.xodr` 没装上 | 检查 `Content\map_package\Maps\LG600\OpenDrive\LG600.xodr` 是否存在 |
| `unable to parse the OpenDRIVE XML string` | 同上，缺 `.xodr` | 同上 |
| 命令行传 `/Game/map_package/...` 无效 | **打包版不认命令行指定的自定义地图**，会回退默认图 | 不要用命令行传；改 `GameDefaultMap`（第 4 步已自动做） |
| `No matching distribution found for carla` | 用了 `pip install carla==0.9.16` | Windows 上必须用发行包里的 cp312 wheel |
| `WARNING: Client API version = ... Simulator API version = ...` | 客户端和服务端版本不一致 | 用第 5 步那个 wheel；别用源码编译的客户端 |
| `time-out of 120000ms while waiting for the simulator` | 服务端没起来 / 还在加载 / 端口被占 | `netstat -ano \| Select-String ":2000"`；杀掉占用进程或换端口 |
| 服务端启动后自己退出 | 显存不足 / 被别的进程抢占 | `nvidia-smi` 看显存；关掉其他占显存的程序 |
| `C3859` / `C1076`（只在你自己编译 CARLA 时出现） | 并行编译打爆内存 | 限制 `MaxParallelActions=8`，见 README |

---

## 10. 给 Agent 的执行约定

如果你是被指派来执行这份文档的 agent，请遵守：

1. **按顺序执行，不要跳步**。每一步的"验证"必须通过再往下。
2. **不要用命令行参数给 CARLA 指定自定义地图** —— 会静默回退到默认图，
   看起来"启动成功"但其实是错的。判断当前地图的唯一可靠方法是
   `client.get_world().get_map().name`。
3. **判断成功的硬标准**（不要只看进程活着或端口通）：
   - `get_map().name == "map_package/Maps/LG600/LG600"`
   - `len(get_map().to_opendrive()) > 500`
   - `len(get_map().get_spawn_points()) >= 1`
4. **不要修改 `D:\CARLA_0.9.16\CarlaUE4\Content\Carla\` 下的官方资源**。
   只往 `Content\map_package\` 写。
5. **改 ini 前先备份**（`install_campus_map.py` 已经做了，手改的话自己备份）。
6. **报错就停下来报告**，不要靠"再试一次"绕过。上面第 9 节的表格覆盖了
   已知的失败模式，先对照表格。
7. 服务端进程要**脱离终端**启动（`Start-Process`），否则终端一关它就死。

---

## 11. 验收清单

复制这份清单逐项打勾：

- [ ] `D:\CARLA_0.9.16\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe` 存在
- [ ] `D:\carla\map_package_cooked\Maps\LG600\LG600.umap` 存在
- [ ] `...\Content\map_package\Maps\LG600\LG600.umap` 存在（脚本拷过去）
- [ ] `...\Content\map_package\Maps\LG600\OpenDrive\LG600.xodr` 存在
- [ ] `DefaultEngine.ini` 的 `GameDefaultMap` = `/Game/map_package/Maps/LG600/LG600.LG600`
- [ ] `D:\carla\env312\Scripts\python.exe -c "import carla"` 通过
- [ ] 端口 2000 处于 LISTENING
- [ ] `verify_with_official_client.py` 输出 `map_package/Maps/LG600/LG600`
- [ ] 截图 `runs/campus_map/official_client_check.png` 是校园道路
- [ ] （可选）`run_eval.py` 输出 `全部通过: True`

---

## 12. 已知限制

这些不是部署问题，但会影响你能做什么实验：

| 限制 | 影响 |
|---|---|
| 语义分割不可用 | 导入的 270 个网格全部归在 `Terrain` 一类，没打 `Roads`/`Buildings` 等标签 |
| 行人 AI 不可用 | 缺 `FBX2OBJ.exe`，`controller.ai.walker` 跑不了；`pedestrian_crossing` 用的是脚本木偶 |
| 只有一条 600 m 直道 | 没有路口、红绿灯、斑马线 |
| 决策层是手写规则 | `yolo_rule` 是"最近障碍 < 2.5 m 就刹车"，VLA 接口已留好但没接模型 |
| `dynamic_traffic` 收尾可能崩 | CARLA 的 Traffic Manager 客户端在解释器退出时原生崩溃（0xC0000409），工作已完成，只是退出时炸 |
