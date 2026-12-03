# CampusBus_AIE1903 — UE4.26 资产导入记录

源文件：`vehicles/CampusBus_AIE1903/CampusBus_AIE1903.fbx`（用户 GitHub v1.3）

## 已导入

| 项 | 值 |
|---|---|
| UE 资产 | `Unreal/CarlaUE4/Content/CampusBus/CampusBus_AIE1903.uasset` |
| 大小 | 26,255,869 B |
| 网格 | 102,144 顶点 / 144,839 三角面 / 39 材质 |
| 骨骼 | `Vehicle_Base` + `Wheel_Front_Left/Right`、`Wheel_Rear_Left/Right` |
| 物理资产 | 独立资产 `CampusBus_AIE1903_PhysicsAsset`（手工盒体，见下文） |
| 材质 | 39 个 `3d66-VRayMtl-*` 材质实例，同目录 |
| Skeleton | `CampusBus_AIE1903_SM_MERGED_FbxScene_bus_C_0_Skeleton`（6 根骨骼） |
| 引擎 | UE4.26.2（CARLA fork，Windows x64） |

## 相机

CameraSpec v2 见 `camera_spec_v2.json`；安装面 `z=3.95`，侧向 `y=±1.50`。

UE 的 Skeleton `Sockets` 属性在 4.26 Python API 中是 protected，无法通过 commandlet 写入；
相机位先以 JSON/文档交付，装车后在编辑器里加 socket 或由 CARLA Python 按 transform 挂载。

> **状态（2026-12-03 更新）**：本文前半段的「未完成」条目是导入当时的记录，现已被后续工作覆盖。
> 当前状态：编辑器内已生成、CARLA 官方包内已 spawn、六路 RGB 已实拍、四站路线已跑通。
> 完整验证见 [`bus-validation.md`](bus-validation.md)。

## 验证

- UE4.26 Python commandlet 导入成功（`LogFbx: Bones digested - 6`）；
- 资产包可加载；`SkeletalMesh` 路径：
  `/Game/CampusBus/CampusBus_AIE1903.CampusBus_AIE1903_SM_MERGED_FbxScene_bus_C_0`

## 车辆蓝图

- `Unreal/CarlaUE4/Content/Carla/Blueprints/Vehicles/CampusBus/BP_CampusBus.uasset`
- 由 `BP_AudiA2` 复制，`VehicleMesh` 已指向校巴 SkeletalMesh；
- 四个轮子已改为独立蓝图，参数按 12 m 校巴实测重设（见「车轮」节）；
- 已在实际 CARLA 中生成并行驶。

## 车轮

- 新建 `BP_CampusBus_FLW/FRW/RLW/RRW`（由 Audi 轮复制）；
- `BP_CampusBus` 的 `WheelSetups` 已把四个轮类指向这四个新蓝图，骨骼名保持：
  `Wheel_Front_Left/Right`、`Wheel_Rear_Left/Right`；
- 轮半径属性名是 `ShapeRadius`（不是 `Radius`），可写；已按实测改为 54.4 cm，
  另改轮宽 30 cm、单轮 60 kg、悬挂 1.5 Hz、前轮转角 45°；
- 已做物理/驾驶测试，见 `bus-validation.md`。

## 物理碰撞修复（针对组员反馈）

`BP_CampusBus` 复制自 `BP_AudiA2` 后，继承的 `VehicleBounds` BoxComponent 仍是 Audi 尺寸：

- 旧：extent `185.9 × 83.8 × 76.8 cm`，中心 `z=78 cm`
- 新：extent `600.0 × 157.4 × 179.4 cm`，中心 `z=179.4 cm`

这与组员报告中“继承的 CustomCollision 仍引用模板几何”一致；该碰撞包围盒会导致 12m 校巴在默认出生检查时被拒绝，或在落地时产生异常穿透修正。  
已完成 cooked 后 spawn 验证（官方包，`dz_max=0.003 m`）。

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
