# SchoolBus_AIE1903 — CARLA / UE4.26 校巴资产规格

> 项目：AIE1903 校巴 CARLA 仿真 · 资产名 `SchoolBus_AIE1903` · 版本 2026-12-02
> 参考流程：CARLA 官方教程 [Add a new vehicle](https://carla.readthedocs.io/en/latest/tuto_A_add_vehicle/)（本地快照 `ref/carla_tuto_A_add_vehicle.html`）

## 0. 交付物

| 文件 | 说明 |
|---|---|
| `SchoolBus_AIE1903.fbx` | 二进制 FBX 7.4（UE4.26 可直接导入），含骨骼 + 蒙皮，298,572 B |
| `SchoolBus_AIE1903.blend` | Blender 4.0.2 源文件（模型 + 骨架 + 蒙皮） |
| `render_setup.blend` | 预览渲染场景（Cycles 相机/灯光；可复现截图） |
| `previews/front_34.png` `previews/side.png` `previews/rear_34.png` | 800×600 Cycles CPU 预览，32 samples，无降噪 |
| `verify.txt` | FBX 重新导入验证报告（全部 PASS） |
| `busmodel.py` `render_previews.py` `verify_bus.py` | 可复现的建模 / 渲染 / 验证脚本 |
| `ref/` | 官方 `VehicleSkeleton.rar`（ASCII + binary FBX）与教程快照 |

![front 3/4](previews/front_34.png)

![side](previews/side.png)

![rear 3/4](previews/rear_34.png)

坐标约定：**ego 坐标 +x 前、+y 右、+z 上**，原点在车辆几何中心、地面（z = 0）。
Blender 源文件里 +x 前、+y **左**、+z 上（导出到 UE 后自动变为 +y 右，见 §2）。

## 1. 尺寸与几何（单位 m）

| 项目 | 数值 | 备注 |
|---|---|---|
| 总长 | **12.00** | x ∈ [-6.00, +6.00]，含前后保险杠 |
| 总宽 | **2.55** | y ∈ [-1.275, +1.275]，最宽处在窗带/立柱 |
| 总高 | **3.20** | 含轮胎；车身顶 3.02，顶置空调顶面 3.20 |
| 轴距 | **6.00** | 前轴 x = +3.00，后轴 x = −3.00 |
| 前/后悬 | 3.00 / 3.00 | 前后保险杠到对应车轴 |
| 轮距 | **2.10** | 轮心 y = ±1.05 |
| 轮胎半径 | **0.52** | 直径 1.04；轮胎橡胶宽 0.27，含轮毂/螺栓总宽 0.31 |
| 车轮定位 | (±3.00, ±1.05, 0.52) | 轮心即轮骨 head |
| 离地间隙 | 0.45（车身下沿）/ 0.30（底盘纵梁） | 轮胎接地面 z = 0 |
| 车身主体 | x −5.92…4.00，z 0.45…3.02 | 长头式（Type C）车身 + 前发动机罩 |
| 发动机罩 | x 4.00…5.90，z 0.50…1.62 | 前脸格栅/大灯/转向灯 |
| 窗带 | z 1.86…2.72，左右两侧 | 深色玻璃 + 10 根白色立柱 |
| 绿色/蓝色条带 | z 1.56…1.77 / 1.40…1.56 | 左右贯通 |
| 乘客门（右前） | x 1.42…2.28，z 0.45…2.72 | 双折门、下玻璃、踏步 |
| 后安全门 | x = −5.92，宽 1.00，z 0.95…2.62 | 含玻璃 + 门框 |
| 后视镜 | 前角 x 4.00…4.36，z 2.30…2.62 | 不超出 2.55 m 宽度包络 |
| 顶置设备 | x −0.70…1.30，y ±0.62，z 3.02…3.20 | 空调机组 + 通风口 |

网格规模：**8,720 顶点 / 11,028 三角面**（低模，单体 SkeletalMesh，四轮已包含在同一网格内）。
材质 11 个（见 §3），均为纯色 Principled 材质，无贴图。

## 2. 骨架与蒙皮

骨架名 `SchoolBus_AIE1903_Skeleton`，共 **5 根骨**，层级与 CARLA 官方
`General4WheeledVehicleSkeleton` 完全一致（未增加、未改名、未改层级）：

```
Vehicle_Base                (root)
├── Wheel_Front_Left
├── Wheel_Front_Right
├── Wheel_Rear_Left
└── Wheel_Rear_Right
```

骨骼位置（ego 坐标，m）：

| 骨骼 | x | y | z | 父级 |
|---|---|---|---|---|
| `Vehicle_Base` | 0.00 | 0.00 | 0.00 | — |
| `Wheel_Front_Left` | +3.00 | −1.05 | 0.52 | Vehicle_Base |
| `Wheel_Front_Right` | +3.00 | +1.05 | 0.52 | Vehicle_Base |
| `Wheel_Rear_Left` | −3.00 | −1.05 | 0.52 | Vehicle_Base |
| `Wheel_Rear_Right` | −3.00 | +1.05 | 0.52 | Vehicle_Base |

- 每根骨的骨轴（bone +Y）都沿轮轴横向，与官方参考骨架一致；四轮绕自身骨轴旋转即成滚动。
- 蒙皮：车身全部顶点 → `Vehicle_Base`（权重 1.0）；四个轮子（轮胎 + 轮毂 + 轮螺栓）
  → 各自轮骨（权重 1.0）。无未加权顶点、无混合权重。
- 轮骨 head 与轮子几何包围盒中心误差 **0.000 m**（见 `verify.txt`）。
- 官方参考骨架取用说明：已下载并解压 `VehicleSkeleton.rar`，导入 `VehicleSkeletonBinary.fbx`
  （FBX 7300）核对骨名/层级/朝向；其轮心是轿车尺度（轴距 2.886 m、轮半径 0.325 m），
  因此按教程允许的方式只**平移骨骼位置**到本车 12 m 校巴的轮心，骨名、层级、数量、朝向保持不变。

导出设置（`bpy.ops.export_scene.fbx`）：
`axis_forward='-Z'`、`axis_up='Y'`、`global_scale=1.0`、`apply_scale_options='FBX_SCALE_NONE'`、
`add_leaf_bones=False`、`bake_anim=False`、`path_mode='COPY'`、`embed_textures=True`、
`mesh_smooth_type='FACE'`、二进制 FBX 7.4。

> 单位：Blender 场景 1 unit = 1 m；FBX 按 Blender 标准写出（`UnitScaleFactor=1.0` + 节点 ×100），
> UE 导入时 **Import Uniform Scale = 1.0** 即得到 12.00 × 2.55 × 3.20 m（已重导入实测）。

## 3. 材质

| 材质 | 用途 | 基色 / 属性 |
|---|---|---|
| `M_Bodywork_SchoolBus` | 车身白色 | 0.82 白，rough 0.32 |
| `M_Stripe_Green_SchoolBus` | 绿色条带 | 深绿 |
| `M_Stripe_Blue_SchoolBus` | 蓝色条带 | 深蓝 |
| `M_Glass_Ext_SchoolBus` | 前后挡/侧窗/门玻璃 | 近黑，rough 0.06 |
| `M_Tire_SchoolBus` | 轮胎 | 近黑，rough 0.85 |
| `M_Rim_SchoolBus` | 轮毂 | 金属银 |
| `M_Chrome_SchoolBus` | 格栅条/灯圈/铭牌 | 镀铬 |
| `M_Trim_SchoolBus` | 保险杠/门框/底盘/字样 | 深灰黑 |
| `M_LightGlass_Ext_SchoolBus` | 前大灯 | 暖白自发光 |
| `M_TailLight_SchoolBus` | 尾灯 | 红色自发光 |
| `M_AmberLight_SchoolBus` | 转向灯/顶灯 | 琥珀色自发光 |

命名遵循 CARLA 的 `M_<part>_<car>` 习惯；UE 内可整体替换为项目 Master Material 的实例。
玻璃为不透明深色材质（低模外观件），如需车内可见请在 UE 中换成半透明材质。

## 4. 建议车辆参数

质量与制动（CARLA `BP_<vehicle>` / `VehicleMovementComponent`）：

| 参数 | 建议值 |
|---|---|
| 整备质量 / 仿真质量 | 11,500 kg / **12,000 kg** |
| 最大制动扭矩（前轮，每轮） | 12,000 Nm |
| 最大制动扭矩（后轮，每轮） | 9,000 Nm |
| 手刹扭矩（后轮，每轮） | 20,000 Nm |
| 迎风阻力系数 Drag Coefficient | 0.70（正面面积约 8 m²，按需微调） |
| 发动机峰值扭矩 | 1,100 Nm @ 1,200–1,800 rpm |
| 最高转速 / 怠速 | 2,400 rpm / 550 rpm |
| 变速箱 | 6 前向 + 1 倒挡；齿比 5.40 / 3.20 / 2.10 / 1.50 / 1.00 / 0.78 |
| 主减速比 / 倒挡比 | 4.10 / 4.80 |
| 离合 / 换挡时间 | 0.85 / 0.45 s |
| 差速器 | 4W，前桥扭矩分配 0.45 |
| 最高车速（建议限速） | ≈ 95 km/h |
| 转向角 | 低速 35°，80 km/h 时 8°（速度敏感曲线） |

车轮（`VehicleWheel` 蓝图，UE 单位 cm / kg）：

| 参数 | 前轮 | 后轮 |
|---|---|---|
| Wheel Radius | 52 | 52 |
| Wheel Width | 31 | 31 |
| Wheel Mass | 80 | 80 |
| Damping Rate | 0.35 | 0.35 |
| Steer Angle | 35 | 0 |
| Affected by Handbrake | false | true |
| Suspension Max Raise / Drop | 8 / 8 cm | 8 / 8 cm |
| Suspension Natural Frequency | 1.5 Hz | 1.5 Hz |
| Suspension Damping Ratio | 0.55 | 0.55 |
| Tire Config | `CommonTireConfig` | `CommonTireConfig` |
| Collision Mesh | `Wheel_Shape` | `Wheel_Shape` |

## 5. 六路相机安装位

> **以 `campus_vla/sim/camera_specs.py`（PR #10，`bus-proposed-v1`）为准。**
> 下表与之逐项对齐：侧前两路朝后（yaw 180）、侧后两路朝前（yaw 0），
> 才能通过 CARLA 六路契约的 `validate_rig()` 朝向检查；车身中段靠“对向安装”形成重叠，
> 而不是把 FOV 拉到严重畸变。

ego 坐标（+x 前 / +y 右 / +z 上，单位 m / 度），位置相对车辆原点（几何中心、地面）。
车顶 z=3.20，机位 z=3.30（支架 0.10 m）；front/rear 在车顶前/后缘，侧四路在车顶两侧。
yaw 正方向为向右（+x → +y），pitch 负值为俯视，FOV 为水平视场角。

| 名称 | x | y | z | yaw | pitch | FOV | 朝向 |
|---|---|---|---|---|---|---|---|
| `front` | 5.00 | 0.00 | 3.30 | 0 | −19 | 110 | 前 |
| `rear` | −5.00 | 0.00 | 3.30 | 180 | −15 | 110 | 后 |
| `left_front` | 4.20 | −1.18 | 3.30 | 180 | −12 | 110 | 后 |
| `right_front` | 4.20 | +1.18 | 3.30 | 180 | −12 | 110 | 后 |
| `left_rear` | −4.20 | −1.18 | 3.30 | 0 | −12 | 110 | 前 |
| `right_rear` | −4.20 | +1.18 | 3.30 | 0 | −12 | 110 | 前 |

说明：left = ego −y（车辆左侧），right = ego +y（右侧，乘客门所在侧）。前视机位在车顶前缘、
位于挡风玻璃正上方，视野下缘会带入一小段发动机罩，属正常车载视角。这些是**提案**安装点，
装车后必须用 `scripts/verify_bev_rig.py` 实测方向/帧号/渲染开销，再换版本号（例如
`bus-measured-2026-12-08`）；不要复用 `bus-proposed-v1`。

CARLA 侧挂载示例（transform 相对于车辆 actor 原点）：

```python
import carla

CAMS = {
    "front":      (( 3.90,  0.00, 3.06), ( -5,    0),  90),
    "rear":       ((-5.85,  0.00, 3.06), ( -5,  180),  90),
    "left_front": (( 3.55, -1.18, 3.05), ( -8,  -48), 100),
    "right_front":(( 3.55,  1.18, 3.05), ( -8,   48), 100),
    "left_rear":  ((-5.55, -1.18, 3.05), ( -8, -132), 100),
    "right_rear": ((-5.55,  1.18, 3.05), ( -8,  132), 100),
}

bp = world.get_blueprint_library().find("sensor.camera.rgb")
for name, ((x, y, z), (pitch, yaw), fov) in CAMS.items():
    bp.set_attribute("fov", str(fov))
    tr = carla.Transform(carla.Location(x=x, y=y, z=z),
                         carla.Rotation(pitch=pitch, yaw=yaw, roll=0))
    cam = world.spawn_actor(bp, tr, attach_to=vehicle)
```

## 6. UE4.26 导入步骤

### 6.1 导入 Skeletal Mesh

1. 在 `Content/Carla/Static/Vehicles/4Wheeled/` 下新建 `SchoolBus_AIE1903/`
   （或项目自己的 `Content/Vehicles/`）。
2. 右键 → Import → 选 `SchoolBus_AIE1903.fbx`，导入选项：
   - **Import Content Type = Geometry and Skinning Weights**（必须）
   - Skeletal Mesh = ✔，Import Animations = ✘（本资产不含动画）
   - Normal Import Method = **Import Normals**
   - Material Import Method = Create New Materials（或 Do not create materials）
   - Import Textures = ✘
   - Convert Scene = ✔，**Import Uniform Scale = 1.0**，Combine Meshes = ✔
3. 导入后得到 `<name>_SkeletalMesh`、`<name>_Skeleton`、`<name>_PhysicsAsset` 三个资产。
4. 打开 Skeleton 检查骨名与层级：`Vehicle_Base` 为根，四个 `Wheel_*` 为其直接子级，
   **不要重命名/增删/改父级**。

### 6.2 Physics Asset

1. 打开 `<name>_PhysicsAsset`：
   - `Vehicle_Base`：删除默认胶囊，添加 **Box** 作为车身碰撞体，
     尺寸约 11.9 × 2.5 × 2.6 m，中心约 (0, 0, 1.75)（按需包住车头/车身）。
     也可按官方流程 `Copy Collision from StaticMesh` 导入自制的 `SMC_<name>` 碰撞网格。
   - 四个轮骨：Primitive Type = **Sphere**，半径 **52 cm**，圆心与骨 head 重合；
     Physics Type = **Kinematic**，Linear Damping = **0**，勾选
     **Simulation Generates Hit Event**。
2. 点击 **Re-generate Bodies**，保存。
3. 若自制物理代理网格：命名必须是 `UCX_<vehicle_name>_<number>`，基座网格同名，
   导出为 `SMC_<vehicle_name>.fbx`（本包未提供，可选）。

### 6.3 两个 VehicleWheel 蓝图

在车辆蓝图目录建两个轮蓝图（前后各一，四个轮子复用；也可按 CARLA 原生做法复制成四个）：

| 蓝图 | 基类 | 指向骨 | 关键设置 |
|---|---|---|---|
| `BP_SchoolBus_AIE1903_Wheel_Front` | `VehicleWheel` | `Wheel_Front_Left` / `Wheel_Front_Right` | Radius 52、Width 31、Mass 80、Steer 35、Handbrake ✘ |
| `BP_SchoolBus_AIE1903_Wheel_Rear` | `VehicleWheel` | `Wheel_Rear_Left` / `Wheel_Rear_Right` | Radius 52、Width 31、Mass 80、Steer 0、Handbrake ✔ |

两个蓝图都要：Collision Mesh = `Wheel_Shape`（漏设会导致车轮陷地）、
Tire Config = `CommonTireConfig`、Damping Rate 0.35、悬挂 8/8 cm、1.5 Hz、0.55。

### 6.4 Vehicle 蓝图与动画

1. 新建 `BP_SchoolBus_AIE1903`，父类 `BaseVehiclePawn`（CARLA）或 `WheeledVehicle`。
2. Mesh (VehicleMesh) → Skeletal Mesh 选本资产；Anim Class 选下一条的 AnimBP。
3. Animation Blueprint：父类 `VehicleAnimInstance`，Target Skeleton 选本资产；
   从任一 CARLA 原生车的 AnimBP 复制 **Mesh Space Ref Pose → Wheel Handler → Component To Local**
   节点图并连到 Output Pose（Wheel Handler 负责用四根轮骨驱动车轮旋转/转向）。
4. VehicleMovement 组件里给四个轮位分别指定 Wheel Class：
   FL/FR → Front 轮蓝图，RL/RR → Rear 轮蓝图；mass 12,000 kg、扭矩曲线/齿比按 §4。
5. Collision：`VehicleMesh` 的 Collision Preset 设为 `Vehicle`（或项目自定义），
   确认 Physics Asset 已挂上；如需传感器射线更精确，可另做 `SM_sc_SchoolBus_AIE1903.fbx`
   并在 Custom Collision 组件引用（本包未提供）。
6. 若要接入 CARLA 蓝图库：在 `VehicleFactory` 的 Vehicles 数组里新增一项，
   Make/Model 填 `AIE1903` / `SchoolBus`，Class 指向 `BP_SchoolBus_AIE1903`。

### 6.5 导入后自检

- 尺寸应为 12.00 × 2.55 × 3.20 m（SkeletalMesh 包围盒）。
- 骨架 5 根骨、名称/层级正确；四个轮骨位于轮心（z = 0.52 m）。
- 车轮蓝图 Radius = 52，Collision Mesh 非空，否则会陷地。
- 车辆原点 = 几何中心地面，方便与 §5 相机坐标对齐。

## 7. 复现命令（Blender 4.0.2 headless）

```bash
cd /home/april/repo/wiki/tmp/aie1903-2026-12/bus

# 1) 程序化建模 + 保存 .blend + 导出二进制 FBX
/usr/bin/blender -b --factory-startup -noaudio --python busmodel.py

# 2) 渲染三张预览（Cycles CPU / 800x600 / 32 samples / use_denoising=False）
/usr/bin/blender -b -noaudio --python render_previews.py

# 3) 重新导入 FBX 验证并写出 verify.txt
/usr/bin/blender -b --factory-startup -noaudio --python verify_bus.py
```

## 8. 已知限制

- 低模（11k tris）；CARLA 官方建议 5–10 万 tris，本资产按任务要求做低模干净版，可按需细分/加 LOD。
- 无内饰、无 UV 展开（材质为纯色）、玻璃不透明；无 LOD 层级。
- 未包含物理代理网格（`SMC_`）与 raycast 网格（`SM_sc_`），按 §6.2 在 UE 内生成或后续补做。
- 预览为 32 samples 且关闭降噪（本机缺 OIDN），有轻微噪点属预期。
- 车轮为刚体蒙皮（每个轮子 100% 权重到对应轮骨），符合车辆骨骼动画用法。
