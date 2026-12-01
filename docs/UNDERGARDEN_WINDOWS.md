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

仓库中的 [试跑脚本](../scripts/run_undergarden_shuttle.py) 和 [实机路网](../maps/undergarden_real.xodr) 与地图包内对应文件一致。

## 恢复原默认地图

关闭 CARLA，将安装目录中 `CarlaUE4/Config/DefaultEngine.ini.bak-undergarden` 恢复为 `DefaultEngine.ini`。地图文件可以继续留在 Content 下。

## 素材署名

下园 3D 模型由原虚拟校园项目团队创作，经 Josh-Zhangccc 的 CUHK-Shenzhen Campus 3D Scene Assets 仓库发布。本地图包对模型做了法线和坐标处理，并加入 UE 材质、碰撞、RoadRunner 路网和校巴线路。[原仓库及署名信息](https://github.com/Josh-Zhangccc/cuhk-sz-campus-3d-models) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)
