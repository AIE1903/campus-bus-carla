# 校巴 CampusBus_AIE1903 · CARLA 0.9.16 Windows

12 米校巴（`vehicle.aie1903.campusbus`）的 CARLA 资产包。装进官方 CARLA 0.9.16
Windows 打包版后，可以在场景里生成、驾驶、挂六路相机。

## 需要什么

- 官方 **CARLA 0.9.16 Windows** 打包版（`CarlaUE4/Binaries/Win64/CarlaUE4-Win64-Shipping.exe`）
- 想跑校园路线的话，再装 [下园地图包](https://github.com/AIE1903/campus-bus-carla/releases/tag/v1.0-undergarden-windows)

## 安装

```powershell
powershell -ExecutionPolicy Bypass -File .\Install-CampusBus.ps1 -CarlaRoot C:\carla
```

脚本会：

1. 备份官方的 `VehicleFactory`（`VehicleFactory.bak-<时间戳>.uasset/.uexp`）
2. 拷贝 `Content/CampusBus`、`Content/Carla/Blueprints/Vehicles/CampusBus`
3. 用带校巴的 `VehicleFactory` 替换官方版本

**不会改 `DefaultEngine.ini`**，所以和地图包可以按任意顺序装。

## 验证装好了

启动 CARLA（工作目录必须是 `Binaries\Win64`）：

```text
cd /d C:\carla\CarlaUE4\Binaries\Win64
CarlaUE4-Win64-Shipping.exe -carla-server -world-port=2000 -RenderOffScreen -windowed
```

然后用 Python 客户端：

```python
import carla
c = carla.Client('127.0.0.1', 2000); c.set_timeout(30)
lib = c.get_world().get_blueprint_library()
vehicles = [b.id for b in lib.filter('vehicle.*')]
print(len(vehicles), 'vehicle.aie1903.campusbus' in vehicles)
# 期望：42 True
```

生成一辆：

```python
import carla
c = carla.Client('127.0.0.1', 2000); c.set_timeout(30)
w = c.get_world()
bp = w.get_blueprint_library().filter('vehicle.aie1903.campusbus')[0]
v = w.spawn_actor(bp, w.get_map().get_spawn_points()[0])
print(v.bounding_box.extent)   # 期望 (6.00, 1.57, 1.79)，即 12.0 × 3.15 × 3.59 m
```

## 包内容

```text
Content/CampusBus/CampusBus_AIE1903.uasset                 12 m 骨骼网格
Content/CampusBus/CampusBus_AIE1903_PhysicsAsset.uasset    车身碰撞盒（550×140×120 cm，离地 110 cm）
Content/CampusBus/CampusBus_AIE1903_..._Skeleton.uasset    6 根骨骼（根 + 车身 + 四轮）
Content/Carla/Blueprints/Vehicles/CampusBus/BP_CampusBus.uasset
Content/Carla/Blueprints/Vehicles/CampusBus/BP_CampusBus_*.uasset   四个轮子
Content/Carla/Blueprints/Vehicles/VehicleFactory.uasset    42 辆（官方 41 + 校巴）
```

## 实测结果

在官方包里、下园地图上：

- 任意高度生成、落地稳定（`dz_max = 0.003 m`）
- 按路线行驶 **684.6 米**，四次停靠误差 0.3 / 1.2 / 1.1 / 0.7 米
- 六路 RGB 相机可同时挂载出图

## 已知限制

1. **原版四站线路末段跑不了**：终点在 Road 10 反向车道，需要调头，12 米车做不到。
   我们把终点改到同向的 Road 11 才跑通。
2. **路面凸起处有 3 次小冲量接触**（Road 16 s≈96，冲量 18–459）：同位置 Audi 和重卡都是 0 次，
   判断是只有长车触发的路面接缝，不影响行驶。
3. **发动机扭矩曲线仍是 Audi A2 的**：12 吨车动力偏弱，建议用速度闭环控制油门。
4. **相机是运行时挂载的**，不是 Skeleton Socket（UE4 Python 写不了 socket）。
   挂载代码见仓库 `campus_vla/sim/mount.py` 与 `scripts/mount_cameras.py`。

## 恢复官方 VehicleFactory

把 `VehicleFactory.bak-<时间戳>.uasset` / `.uexp` 改名回 `VehicleFactory.uasset` / `.uexp`。

## 许可

校巴模型来自 [cuhk-sz-campus-3d-models](https://github.com/Josh-Zhangccc/cuhk-sz-campus-3d-models)（CC BY 4.0），
本项目做了骨骼重建、物理体、材质与轮子参数适配。
