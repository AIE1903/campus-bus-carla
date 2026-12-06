# CampusBus_AIE1903 — 12 m 校巴资产（CARLA / UE4.26）

> 资产名 `CampusBus_AIE1903` · 版本 2026-12-02（v1.3）
> 来源：项目负责人提供的原始校巴模型；项目负责人确认拥有并允许再分发。缩放、拆轮、骨骼绑定、材质整理、验证与文档为本次新增工作。
> 参考流程：CARLA 官方教程 [Add a new vehicle](https://carla.readthedocs.io/en/latest/tuto_A_add_vehicle/)

## 0. 交付物

| 文件 | 说明 |
|---|---|
| `CampusBus_AIE1903.fbx` | 二进制 FBX，Skeletal Mesh + 蒙皮（含 5 根骨） |
| `previews/` | 前 3/4、侧、后 3/4 三张 800×600 Cycles 预览 |
| `verify.txt` | 重导入验证报告（尺寸、骨名、权重、轮子姿态冒烟） |
| `rig_real.py` / `render_real.py` / `verify_real.py` | 可复现的缩放/拆轮/绑定/渲染/验证脚本 |
| `prepare_unreal_fbx.py` / `import_unreal.py` | 为 UE4.26 生成导入副本，制作轮子、碰撞、动画和车辆蓝图 |
| `check_carla.py` | 在下园检查车型 ID、尺寸、轮子参数、起步、转向和停车 |

## 1. 尺寸与几何

| 项目 | 数值 | 备注 |
|---|---|---|
| 包围盒 | **12.000 × 3.1477 × 3.5875 m** | 长度已归一到 12.0 m；宽度/高度含后视镜与顶置空调 |
| 轴距 | **5.273 m** | 前轮 x=+2.851，后轮 x=−2.422 |
| 轮距 | 前 2.584 m / 后 2.220 m | 轮心 y=±1.292 / ±1.110 |
| 轮半径 | **0.544 m** | 由模型轮心与轮底推算，装车后可按轮胎规格微调 |
| 网格 | **102,144 顶点 / 144,839 三角面** | 单一 Skeletal Mesh |
| 材质 | **39 个** | 原模型材质，无内嵌贴图；UE 导入后可按需简化 |
| 原始模型 | 约 4.45 单位长 | 等比缩放 2.696× 到 12 m |

> 包围盒宽度含两侧后视镜臂；车身本体宽度小于 3.15 m。碰撞体建议按车身实际宽度（约 2.55 m）建，不要直接用包围盒。

## 2. 骨骼（5 根，与 CARLA 官方四轮骨架一致）

```
Vehicle_Base (root)
├── Wheel_Front_Left   (+2.851, −1.292, 0.544)
├── Wheel_Front_Right  (+2.851, +1.292, 0.544)
├── Wheel_Rear_Left    (−2.422, −1.110, 0.544)
└── Wheel_Rear_Right   (−2.422, +1.110, 0.544)
```

- 轮骨名称、层级与 CARLA 官方 `General4WheeledVehicleSkeleton` 一致；不要改名/加骨/改层级。
- 车身 100% 权重到 `Vehicle_Base`；四个轮子分别 100% 到对应轮骨。
- 轮骨在轮心；`verify.txt` 包含旋转轮骨 30° 的冒烟测试（轮子移动、车身不动）。

## 3. 六路相机安装位（提案，装车后必须实测）

ego 坐标：+x 前 / +y 右 / +z 上，单位 m / 度；z=3.95（车顶 3.5875 + 支架 0.36）。

| 名称 | x | y | z | yaw | pitch | FOV | 朝向 |
|---|---|---|---|---|---|---|---|
| `front` | 5.00 | 0.00 | 3.95 | 0 | −19 | 110 | 前 |
| `rear` | −5.00 | 0.00 | 3.95 | 180 | −15 | 110 | 后 |
| `left_front` | 4.20 | −1.50 | 3.95 | 180 | −12 | 110 | 后 |
| `right_front` | 4.20 | +1.50 | 3.95 | 180 | −12 | 110 | 后 |
| `left_rear` | −4.20 | −1.50 | 3.95 | 0 | −12 | 110 | 前 |
| `right_rear` | −4.20 | +1.50 | 3.95 | 0 | −12 | 110 | 前 |

- 侧前两路朝后、侧后两路朝前，满足 CARLA 六路契约的 `validate_rig()` 朝向检查。
- 这是**提案值**；装车后用 `verify_bev_rig.py` 实测方向/帧号/渲染开销，再换版本号（例如 `bus-measured-YYYY-MM-DD`），不要复用 `bus-proposed-v2`。

CARLA 侧挂载示例：

```python
CAMS = {
    "front":       ((5.0, 0.0, 3.95), (-19, 0, 110)),
    "rear":        ((-5.0, 0.0, 3.95), (-15, 180, 110)),
    "left_front":  ((4.2, -1.50, 3.95), (-12, 180, 110)),
    "right_front": ((4.2, 1.50, 3.95), (-12, 180, 110)),
    "left_rear":   ((-4.2, -1.50, 3.95), (-12, 0, 110)),
    "right_rear":  ((-4.2, 1.50, 3.95), (-12, 0, 110)),
}
```

## 4. 在 CARLA 0.9.16 制作车辆

在启用了 Python、Editor Scripting Utilities 和 CarlaTools 车辆制作接口的 CARLA 源码工程中，可以运行下列命令。第一条把 Blender 的骨架对象命名为 `Armature`。UE4.26 导入时会剥掉这一层，保留 `Vehicle_Base` 和四个轮骨。把示例中的路径换成本机绝对路径。

```powershell
& $blender -b --python-exit-code 1 --python "$assets/prepare_unreal_fbx.py" -- "$output/SK_CampusBus_AIE1903.fbx"
& $editorCmd $uproject -run=pythonscript "-script=`"$assets/import_unreal.py $output/SK_CampusBus_AIE1903.fbx`"" -unattended -nullrhi -nop4
```

资产位于 `/Game/Carla/Static/Bus/CampusBus_AIE1903`。脚本用车身网格生成凸包，并配置独立的轮子和动画蓝图。原型质量为 12,500 kg，前轮最大转向角为 33°，动力和悬架以模板为起点，尚待用实际校巴数据标定。需要注册时，备份工程的 `VehicleFactory.uasset`，然后将 `--register` 加到第二条命令的脚本参数内。车型 ID 为 `vehicle.aie1903.campusbus`，类型为 `bus`。

Windows 打包时需要包含校巴目录的资产和更新过的 `/Game/Carla/Blueprints/Vehicles/VehicleFactory`。在下园打开 CARLA 后，运行 `python check_carla.py --port 2000` 进行基础车辆验证。

当前本地原型已完成 Unreal 导入和 Windows 资产打包。官方 0.9.16 Windows 测试副本能枚举车型 ID，但生成车辆仍失败，起步、转向、停车和四站线路等待生成问题解决后验证。

交叉测试中，校巴 ID 指向重卡蓝图时能生成，原有 Mustang ID 指向校巴蓝图时生成失败。另以约 11.35 × 2.55 × 2.77 m 的单一车身碰撞盒替换自动凸包并重新打包，校巴仍无法生成。这两组结果将排查范围缩小到校巴蓝图或其打包后的依赖，具体原因待定位。

追加对照中，原样复制并重新打包的 Mustang 蓝图可正常生成。校巴仅绕过出生检查时可以实例化，读取到 12.0 m 车长、12,500 kg 质量和四个 54.4 cm 车轮，但试车高度异常上升 957.532 m，制动后速度仍有 91.364 m/s。该变体未通过测试，源码蓝图和注册表已恢复到测试前版本。

将四个轮骨刚体的碰撞设置为 `NoCollision` 并重新打包后，默认出生检查仍拒绝生成。绕过检查时，试车结果与前一轮相同。需要在具备 PhysX 调试信息的构建中检查车身刚体、轮心和悬架受力，才能区分是碰撞几何还是车辆物理配置引发的问题。

进一步检查发现四轮蓝图和安装项的附加偏移均为零。把继承的 `Wheel_Shape` 网格换成 PhysX 按轮径生成的球形碰撞后，Windows 0.9.16 打包副本在 Road 11 仍拒绝生成。本次保留默认出生检查，未进入驾驶测试。

### 手工导入参考

1. 在 `Content/Carla/Static/Vehicles/4Wheeled/` 下新建 `CampusBus_AIE1903/`。
2. 导入 `CampusBus_AIE1903.fbx`：
   - Import Content Type = **Geometry and Skinning Weights**
   - Skeletal Mesh = ✔，Import Animations = ✘
   - Normal Import Method = Import Normals
   - Material Import Method = Create New Materials
3. 打开生成的 Physics Asset：车身加盒体/凸包，四个轮骨各加一个 **Kinematic** 球体（半径 54.4 cm），启用 hit events。
4. 新建两个 `VehicleWheel` 蓝图：
   - `BP_CampusBus_Wheel_Front`：`Wheel_Front_Left` / `Wheel_Front_Right`，Radius 54.4、Width 31、Steer 35、Handbrake ✘
   - `BP_CampusBus_Wheel_Rear`：`Wheel_Rear_Left` / `Wheel_Rear_Right`，Radius 54.4、Width 31、Steer 0、Handbrake ✔
5. 新建 `BP_CampusBus_AIE1903`，父类 `BaseVehiclePawn`（CARLA）或 `WheeledVehicle`；按顺序填四个 `VehicleWheel`，骨名与上表一致。
6. 相机挂点按第 3 节；碰撞体按车身实际宽度建，不要用含后视镜的包围盒。

## 5. 已知限制

- 原模型是 **单一静态网格**，本资产通过几何分区拆出四轮并做刚性蒙皮；轮拱/挡泥板附近可能有少量顶点被分到轮组，装车后如发现异常可在 Blender 里微调 `rig_real.py` 的分区阈值。
- 原模型 **无内嵌贴图**，39 个材质以纯色为主；UE 里可能需要重新指定材质或做简化。
- 包围盒宽度/高度包含后视镜与顶置设备；碰撞与车道占用应按车身本体尺寸复核。
- 此原型保留固定车门。车灯、动态车门和六路相机标定需要单独配置和验证。

## 6. 来源与许可

- 原始校巴模型由项目负责人提供；项目负责人确认拥有该资产并允许再分发。
- 缩放归一、车轮拆分、骨架绑定、蒙皮、材质整理、验证与文档为本次新增工作。
- 本资产随仓库以 **CC BY 4.0** 发布；使用时请保留来源说明。
