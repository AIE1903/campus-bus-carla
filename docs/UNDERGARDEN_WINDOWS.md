# 下园地图与四站试跑

地图包适用于 **CARLA 0.9.16 Windows 打包版**和 DirectX 12。它包含已 cook 的 UE4 地图资产、OpenDRIVE 路网、站点图、安装脚本和试跑脚本。已有官方打包版时，解压下园 ZIP 并运行安装脚本即可。

[下载下园地图包（约 976 MiB）](https://github.com/AIE1903/campus-bus-carla/releases/download/v1.0-undergarden-windows/Undergarden_CARLA_0.9.16_Windows.zip) · [官方 CARLA 0.9.16](https://github.com/carla-simulator/carla/releases/tag/0.9.16)

## 安装并查看地图

关掉正在运行的 CARLA，在解压后的下园地图包目录打开 PowerShell。将第一行改为你自己的 CARLA 安装目录。

```powershell
$carla = 'D:\CARLA_0.9.16'
.\Install-Undergarden.ps1 -CarlaRoot $carla
& "$carla\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe" -dx12 -windowed -quality-level=Epic -SystemSettings=Undergarden
```

安装脚本会把下园设为默认地图，并加入下园渲染配置。请保留启动命令中的 `-SystemSettings=Undergarden`，它会关闭导致背光处过暗的距离场环境光遮蔽（DFAO）。如果已经安装过旧版下园地图包，可以只运行 `.\Set-UndergardenLighting.ps1 -CarlaRoot $carla`，然后重新启动。

## 跑一遍四站线路

等下园画面出现后，保持 CARLA 窗口打开。在另一个 PowerShell 窗口进入下园地图包目录，并使用 Python 3.12 安装官方客户端。已有匹配的 Python 环境时，直接执行最后一行即可。

```powershell
$carla = 'D:\CARLA_0.9.16'
py -3.12 -m venv .venv
$wheel = Join-Path $carla 'PythonAPI\carla\dist\carla-0.9.16-cp312-cp312-win_amd64.whl'
.\.venv\Scripts\python.exe -m pip install $wheel numpy networkx
.\.venv\Scripts\python.exe -u .\run_undergarden_shuttle.py --carla-root $carla --follow
```

窗口会跟随车辆，终端会显示进度和停车结果。路线由 Road 16 发车，经过运动场旁、篮球场旁、主直道和 Road 10 的四个中途站，每站停稳 5 秒仿真时间，再到 Road 10 的临时终点。车辆使用重卡替代校巴。

官方 0.9.16 打包版和同版 Python 客户端实测跑完 **1,218.7 米，四站停稳，零碰撞**。全程试跑使用 `--no-render`，地图 RGB 出图另行验证。当前是单程演示，起终点设在道路内侧，返程和行人暂未加入。

## 用发布的地图跑进阶测试

安装地图包并启动官方 CARLA 0.9.16 Windows 版后，在**项目仓库根目录**运行下列命令。Python 环境需要安装项目依赖和官方 0.9.16 客户端。以下示例使用默认端口 2000，每次只启动一项测试，等它结束后再运行下一项。

```powershell
$carla = 'D:\CARLA_0.9.16'
python scripts/run_demo.py --scenario occluded_pedestrian_recovery --spawn-waypoint 11 -1 95 --adapter yolo_rule --duration 45 --run-id undergarden_crossing
python scripts/run_eval.py runs/undergarden_crossing --out runs/undergarden_crossing/eval.json
python scripts/run_demo.py --scenario lead_vehicle_stop_resume --spawn-waypoint 11 -1 95 --adapter yolo_rule --run-id undergarden_lead
python scripts/run_eval.py runs/undergarden_lead --out runs/undergarden_lead/eval.json
python scripts/run_undergarden_shuttle.py --carla-root $carla --follow --traffic-profile light --run-id undergarden_light
```

两项短测试都检查是否停稳、恢复巡航、跑完并全程无碰撞。综合测试跑完整条四站线路，双向交通和行人集中在 Road 11。自车根据脚本提供的位置让行，视觉避障由短测试单独检验。综合测试的站点、碰撞计数及仿真速度写入对应的 `runs` 目录。

轻量档有 2 台背景校巴（每方向 1 台）、2 台轿车、1 名行人。把 `light` 改为 `standard` 可增加到 4 台背景校巴（每方向 2 台）、4 台轿车、2 名行人。每次重复运行使用新的 `--run-id`。仅检查综合线路时也可以用 `--no-render` 代替 `--follow`。进阶场景和脚本来自仓库，地图继续使用已发布的包。

开画面跑综合测试时，可以在 CARLA 启动命令中使用 `-quality-level=Low -ResX=640 -ResY=360`，保留 `-dx12 -SystemSettings=Undergarden`。等地图加载完成后再启动测试脚本。

如果打包版提供注册了的 `vehicle.*campusbus*` 蓝图，四站脚本会优先使用该车型，也可通过 `--vehicle` 指定蓝图 ID。当前公开包使用欧洲重卡。新校巴的 FBX 位于 [校巴素材目录](../assets/vehicles/CampusBus_AIE1903/README.md)，还需要完成车辆蓝图、物理配置、注册和 Windows 资产打包。

## 恢复原默认地图

关闭 CARLA，将安装目录中 `CarlaUE4/Config/DefaultEngine.ini.bak-undergarden` 恢复为 `DefaultEngine.ini`。地图文件可以继续留在 Content 下。

## 素材署名

下园 3D 模型由原虚拟校园项目团队创作，经 Josh-Zhangccc 的 CUHK-Shenzhen Campus 3D Scene Assets 仓库发布。本地图包对模型做了法线和坐标处理，并加入 UE 材质、碰撞、RoadRunner 路网和校巴线路。[原仓库及署名信息](https://github.com/Josh-Zhangccc/cuhk-sz-campus-3d-models) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)
