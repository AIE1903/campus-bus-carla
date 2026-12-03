# CampusBus_AIE1903 — UE4.26 资产导入记录

源文件：`vehicles/CampusBus_AIE1903/CampusBus_AIE1903.fbx`（用户 GitHub v1.3）

## 已导入

| 项 | 值 |
|---|---|
| UE 资产 | `Unreal/CarlaUE4/Content/CampusBus/CampusBus_AIE1903.uasset` |
| 大小 | 26,103,965 B |
| 网格 | 102,144 顶点 / 144,839 三角面 / 39 材质 |
| 骨骼 | `Vehicle_Base` + `Wheel_Front_Left/Right`、`Wheel_Rear_Left/Right` |
| 物理资产 | 导入时生成，位于同一 package 内 |
| 引擎 | UE4.26.2（CARLA fork，Windows x64） |

## 相机

CameraSpec v2 见 `camera_spec_v2.json`；安装面 `z=3.95`，侧向 `y=±1.50`。

UE 的 Skeleton `Sockets` 属性在 4.26 Python API 中是 protected，无法通过 commandlet 写入；
相机位先以 JSON/文档交付，装车后在编辑器里加 socket 或由 CARLA Python 按 transform 挂载。

## 未完成

- CARLA `Vehicle`/`VehicleWheel` 蓝图未生成：本机 CARLA 插件依赖（rpc/libcarla/StreetMap）未完整构建；
- 未在 CARLA 中 spawn 校巴，未做六路实拍；
- 资产仅覆盖 SkeletalMesh/骨骼/物理/材质，不含车辆蓝图。

## 验证

- UE4.26 Python commandlet 导入成功（`LogFbx: Bones digested - 6`）；
- 资产包可加载；`SkeletalMesh` 路径：
  `/Game/CampusBus/CampusBus_AIE1903.CampusBus_AIE1903_SM_MERGED_FbxScene_bus_C_0`

## 车辆蓝图

- `Unreal/CarlaUE4/Content/Carla/Blueprints/Vehicles/CampusBus/BP_CampusBus.uasset`
- 由 `BP_AudiA2` 复制，`VehicleMesh` 已指向校巴 SkeletalMesh；
- 车轮仍为 Audi 轮组件（未重建 12m 轮距）；
- 未在 CARLA 中 spawn。

## 车轮

- 新建 `BP_CampusBus_FLW/FRW/RLW/RRW`（由 Audi 轮复制）；
- `BP_CampusBus` 的 `WheelSetups` 已把四个轮类指向这四个新蓝图，骨骼名保持：
  `Wheel_Front_Left/Right`、`Wheel_Rear_Left/Right`；
- 轮半径属性在 VehicleWheel CDO 上不是可写 Python 属性，未改（仍为 Audi 默认半径）；
- 未做物理/驾驶测试。

## 物理碰撞修复（针对组员反馈）

`BP_CampusBus` 复制自 `BP_AudiA2` 后，继承的 `VehicleBounds` BoxComponent 仍是 Audi 尺寸：

- 旧：extent `185.9 × 83.8 × 76.8 cm`，中心 `z=78 cm`
- 新：extent `600.0 × 157.4 × 179.4 cm`，中心 `z=179.4 cm`

这与组员报告中“继承的 CustomCollision 仍引用模板几何”一致；该碰撞包围盒会导致 12m 校巴在默认出生检查时被拒绝，或在落地时产生异常穿透修正。  
未完成 cooked 后 spawn 验证。

## VehicleFactory 注册

已把校巴加入 `VehicleFactory` 的 `vehicles` 数组：

- make: `AIE1903`
- model: `CampusBus`
- class: `/Game/Carla/Blueprints/Vehicles/CampusBus/BP_CampusBus.BP_CampusBus_C`
- wheels: 4
- base_type: `Bus`

对应 ID：`vehicle.aie1903.campusbus`。

注意：仅在编辑器/CDO 中注册；要在打包版生效还需要重新 cook/打包 `VehicleFactory`。

## Spawn 验证（2026-12-03）

在编辑器服务端（Undergarden 地图，未 cook）中：

```text
WORLD_OK
COUNT 42
CAMPUS ['vehicle.aie1903.campusbus']
BP vehicle.aie1903.campusbus
SPAWN Actor(id=2, type=vehicle.aie1903.campusbus)
ACTOR vehicle.aie1903.campusbus Location(x=0, y=0, z=-27.013)
```

说明：

- `VehicleFactory` 已包含校巴定义（42 个车辆）
- `VehicleBounds` 修复后，校巴不再在默认出生检查中被拒绝
- 校巴可以 spawn，并落到地图地面

仍未完成：

- 四站线路驾驶验收
- 六路相机实拍
- 官方 cooked/打包版中的同样验证

## 六路相机测试

在带渲染的编辑器服务端上，按 `camera_spec_v2.json` 的六路位姿用 Python 挂载 RGB 相机并保存图像：

- `docs/camera_samples/front.png`
- `docs/camera_samples/rear.png`
- `docs/camera_samples/left_front.png`
- `docs/camera_samples/right_front.png`
- `docs/camera_samples/left_rear.png`
- `docs/camera_samples/right_rear.png`

结果：六路相机均成功挂载并输出图像。  
注意：当前是 Python 按 transform 挂载，不是 Skeleton socket；地图可见性仍受 xodr/场景渲染影响。
