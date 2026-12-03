# 校巴轮子与悬挂参数对照表

> 2026-12-03 · 对应 PR #15 的「轮子参数」一项
> 结论：之前那次「已改轮子」是**假成功**，属性名写错导致四个轮子一直用 Audi A2 的值。

---

## 1. 之前为什么没生效

仓库里的 `wheels_bus.py` 日志：

```text
set radius fail: VehicleWheel: Failed to find property 'radius' on 'BP_CampusBus_FLW_C'
set width  fail: VehicleWheel: Failed to find property 'width'  on 'BP_CampusBus_FLW_C'
```

查 `Engine/Plugins/Runtime/PhysXVehicles/Source/PhysXVehicles/Public/VehicleWheel.h`：

```cpp
/** Radius of the wheel */
UPROPERTY(EditAnywhere, Category = Wheel, meta = (ClampMin = "0.01"))
float ShapeRadius;   // ← 不是 Radius

UPROPERTY(EditAnywhere, Category = Wheel, meta = (ClampMin = "0.01"))
float ShapeWidth;
```

**这个版本没有 `Radius`/`Width`，半径叫 `ShapeRadius`。** 脚本里 `except` 把异常吞了，日志里只有一行 fail，没人回头看。

---

## 2. 实测值从哪来

`assets/vehicles/CampusBus_AIE1903/verify.txt`（FBX 重导入校验）给出：

| 项 | 值 |
|---|---|
| 车长 | 12.000 m |
| 包围盒宽 | 3.1477 m（含后视镜；车身本体约 2.55） |
| 包围盒高 | 3.5875 m |
| 骨骼 | `Vehicle_Base` + 四个 `Wheel_*` |
| 前轮中心 | x = +2.851 m，y = ±1.292 m |
| 后轮中心 | x = −2.422 m，y = ±1.110 m |
| 轮心高度 | z = 0.544 m → 轮半径 ≈ 0.544 m |
| 轴距 | 5.273 m |

从骨骼位置反推：轮心离地 0.544 m，说明轮胎半径就是 0.544 m（接地时轮心高度 = 半径）。

---

## 3. 对照表（改前 → 改后）

四个轮子 BP 继承自 Audi A2 的对应轮子，所以改前全是 Audi 的值。

| 参数 | 改前（Audi A2） | 改后（校巴） | 依据 |
|---|---|---|---|
| `ShapeRadius` | 33.0 cm | **54.4 cm** | 轮心高度实测 0.544 m |
| `ShapeWidth` | 21.7 cm | **30.0 cm** | 295/80R22.5 级轮胎宽约 30 cm |
| 单轮 `Mass` | 20.0 kg | **60.0 kg** | 大车轮胎+轮毂 |
| `SuspensionNaturalFrequency` | 9.0 Hz | **1.5 Hz** | 乘用车 1–2 Hz，重车更低 |
| `SuspensionDampingRatio` | 0.8 | **0.40** | 重车常用 0.3–0.5 |
| `SuspensionMaxRaise` | 8.0 cm | **12.0 cm** | 行程按车重放大 |
| `SuspensionMaxDrop` | 8.0 cm | **12.0 cm** | 同上 |
| 前轮 `SteerAngle` | 70° | **45°** | 12 m 客车实际最大转角 |
| 后轮 `SteerAngle` | 0° | 0° | 不变 |

整车（`WheeledVehicleMovementComponent4W`）：

| 参数 | 改前（Audi A2） | 改后（校巴） | 依据 |
|---|---|---|---|
| `Mass` | **995 kg** | **12,000 kg** | 12 m 客车整备质量 |
| `ChassisWidth` | 180 cm | **315 cm** | 车身包围盒宽 |
| `ChassisHeight` | 140 cm | **180 cm** | 质心高度估计 |
| `DragCoefficient` | 0.30 | 0.30 | 暂不动 |

> 「12 米的车只有 995 公斤」——这一点本身就能解释为什么之前的驾驶测试结论都不可用。

---

## 4. 改完的状态

在编辑器 commandlet 里重新读取，确认已持久化：

```text
CHECK BP_CampusBus_FLW r=54.4 w=30.0 m=60.0 steer=45.0 freq=1.5 damp=0.4
CHECK BP_CampusBus_RLW r=54.4 w=30.0 m=60.0 steer=0.0  freq=1.5 damp=0.4
CHECK vehicle mass=12000.0 w=315.0 h=180.0
```

---

## 5. 没做成的一件事：扭矩曲线

`EngineSetup.TorqueCurve` 是 `RuntimeFloatCurve`，它的 `Keys` 和 `EditorCurveData` 都是 **protected**，Python 读不到也写不了：

```text
ECD_ERR RuntimeFloatCurve: Property 'EditorCurveData' ... is protected and cannot be read
```

所以发动机还是 Audi 的（6300 rpm、主减速比 3.93）。12 吨配 Audi 发动机大概率很肉。等车能真正开动之后，再用 C++ 或手工在编辑器里把扭矩曲线乘上去。

---

## 6. 但真正卡住的不是轮子

改完参数去官方包验证，车一生成就自由落体：

```text
DROP_Z [2000.03, 1998.65, 1996.36] ... [1651.92, 1626.89, 1600.9]
```

查下来：**校巴的 SkeletalMesh 没有 PhysicsAsset**，车身没有碰撞体。

```text
physics_asset = None
skeleton      = None   （但车轮骨骼是存在的：CARLA 能建出 4 个轮子）
```

`get_physics_control()` 的结果证明骨骼没问题：

```text
MASS 12000.0
WHEELS 4
```

所以轮子参数本身是「对」的，只是**没有车身碰撞，轮子再对也没用**。

下一步是用 C++ 调 `FPhysicsAssetUtils::CreateNewPhysicsAsset` 给这张网格补一个物理资产，再重新 cook 验证。在那之前，本表的所有参数都只是「写进去了」，还不能说「验过了」。

---

## 7. 后来发现：整份资产原本是坏的

验证落地时车一直自由落体、生成报碰撞。查到根因不在轮子，在**网格与骨骼的尺度错位**：

```text
原始 FBX（Blender 里量）  网格 12.0 m，骨骼 2.85 m   ← 一致
UE 导入后                 网格 12 cm，骨骼 2.9 cm    ← 一致但都小 100 倍
强行 uniform_scale=100    网格 12 m，骨骼 2.9 cm     ← 网格与骨骼差 100 倍
```

UE 的 FBX 导入器对**顶点**做单位换算、对**骨骼**不做，所以同一个文件里的网格和骨骼会被缩放成不同比例。
结果四个轮子挤在车身中心几厘米内，悬挂力把车往上弹，表现为「生成碰撞」「传送后被弹飞」。

修法：在 Blender 里把整个场景（网格 + 骨架）放大 100 倍，导出成厘米单位的 FBX，
再以 `import_uniform_scale = 0.01` 导入。这样两边都回到厘米：

```text
网格包围盒 600.00 × 157.38 × 179.37 cm   （12 m）
前轮骨 ±285.1 cm，后轮骨 −242.2 cm，轮心高 54.4 cm
```

同时补了两件事：

1. **Skeleton 与 PhysicsAsset**：原始资产 `BONES 0`，根本没有骨骼。重导后生成 6 根骨骼
   （根 + 车身 + 四轮）和物理资产。
2. **物理体**：`FPhysicsAssetUtils::CreateFromSkeletalMesh` 自动生成的是胶囊，会刮地；
   改用 commandlet 手工放一个盒体（半尺寸 550×140×120 cm，中心 z=230），底部离地 110 cm。

修复后：任意高度可生成、落地稳定（`dz_max = 0.003 m`）、能按路线行驶并停站。
详细的官方包验证记录见 `docs/bus-validation.md`。
