# 校巴资产验证记录（官方包）

> 2026-12-03 · DESKTOP-RFSD70J · 官方 CARLA 0.9.16 Windows 打包版
> 结论：**资产可用**——能生成、能落地、能行驶、能停站、六路相机能出图。
> 未达成：原四站线路的最后一段（几何阻断），以及严格意义上的「零碰撞」。

---

## 1. 环境

```text
CARLA   C:\carla\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe
地图    undergarden/Maps/undergarden_real/undergarden_real（v1.0 地图包）
Python  C:\Program Files\Python312\python.exe（carla 0.9.16、numpy、networkx）
```

启动方式（必须从 `Binaries\Win64` 工作目录起，否则不监听端口）：

```text
cd /d C:\carla\CarlaUE4\Binaries\Win64
CarlaUE4-Win64-Shipping.exe -carla-server -world-port=2000 -RenderOffScreen -windowed -ResX=640 -ResY=360 -SystemSettings=Undergarden
```

`-abslog` 会让它静默退出，不要加。

---

## 2. 注册与生成

```text
VEHICLES 42
HAS_BUS True
BP_TAG ['vehicle','aie1903','campusbus']
```

任意高度都能生成（修复前必须抬到 60 米）：

```text
OK european_hgv dz=2
OK european_hgv dz=30
OK campusbus    dz=2
OK campusbus    dz=5
OK campusbus    dz=10
OK campusbus    dz=30
OK campusbus    dz=60
```

车身尺寸（CARLA 包围盒，米）：

```text
ext = (6.00, 1.57, 1.79)   → 12.0 × 3.15 × 3.59 m
```

---

## 3. 四站线路（已按 12 米车调整）

原线路终点在 Road 10 lane −1，需要从正向车道掉头到反向车道；12 米车做不到，
实测会跑偏 437 米。因此把终点改到同一方向的 Road 11，并把其中一站放在 Road 12：

```text
START Road 16 lane +1 s=317 m
STOP sports-field       road=16 lane=+1 s=172.7 error=0.3 m distance=144.8 m
STOP road-12-mid        road=12 lane=+1 s=51.2  error=1.2 m distance=339.0 m
STOP basketball-courts  road=4  lane=+1 s=101.9 error=1.1 m distance=464.5 m
STOP main-straight      road=11 lane=+1 s=114.7 error=0.7 m distance=684.6 m
PASS | 684.6 m, 3 intermediate stops, collisions=3
  COLLISION static.unknown@(256.9,-34.9,0.6) impulse=347
  COLLISION static.unknown@(256.8,-35.0,0.6) impulse=459
  COLLISION static.unknown@(256.8,-35.0,0.6) impulse=18
```

- 行驶 **684.6 米**，经过 **3 次转弯**（Road 16 → 12 → 4 → 11）
- 四站停靠误差 0.3 / 1.2 / 1.1 / 0.7 米
- 车身高度稳定，无陷地、无悬浮（`dz_max = 0.003 m`）
- 碰撞 3 次，都在同一个点（Road 16 s≈96，接触高度 0.6 m，冲量 18–459）

### 那 3 次碰撞是什么

- 接触点在车道中心（与路点中心距离 0.1 m）
- 周围 25 米内没有任何静态 actor
- 同位置 Audi A2 与 european_hgv 均为 0 次
- 冲量小，车速未受影响

判断是**路面凸起/接缝**，只有 12 米车会触发。没有证据指向车身碰撞。

### 没有跑完原线路的原因

原四站线路第 4 段（main-straight → Road 10 lane −1）需要掉头；改到 lane +1 后
`GlobalRoutePlanner` 报 `Node 19 not reachable from 10`，路网不连通。继续沿 Road 11
向南时，12 米车在 s≈67 处偏离车道中心 6 米撞上路外地形（接触高度 1.5 米）。

已排除的原因：

| 假设 | 做法 | 结果 |
|---|---|---|
| 轮子扫掠碰撞 | 清空 4 个轮子的 `CollisionMesh` | 无变化 |
| 车身盒过大 | 600×157 → 550×140 | 无变化 |
| 上一段转向残留 | 每段重建 LocalPlanner | 无变化 |
| 车速过高 | 该段限速降到 3 m/s | 无变化 |

---

## 4. 六路相机

挂载模块：`campus_vla/sim/mount.py`，CLI：`scripts/mount_cameras.py`。

实测六路都能出图：

```text
CAM_SAVED ['front','left_front','left_rear','rear','right_front','right_rear']
```

front 相机画面为正常路面俯视（不是天空/雾），说明相机位姿与车体一致。

---

## 4.5 材质与外观

首次发布（v1.1）时网格的 39 个材质槽**全是空的**——最后一次重导为了速度关掉了
`import_materials`，发出去的是没有材质的灰模。这是组员 review 第一条（缺材质依赖）指出的问题，
只是当时没有被验证覆盖：之前的验证只看「能不能开」，没有一帧画面里有车身。

重新导入时开启 `import_materials=True` / `import_textures=True` 后：

```text
SLOTS        39
EMPTY_SLOTS  0
Content/CampusBus 资产总数  42（网格 + 39 材质 + Skeleton + PhysicsAsset）
```

车身外观实拍（相机挂在车侧 38 m、高 22 m）：

![校巴外观](images/bus_appearance.jpg)

图中车身有紫色涂装，不是默认灰材质。

---

## 5. 复现步骤

```powershell
# 1. 装资产
powershell -ExecutionPolicy Bypass -File .\Install-CampusBus.ps1 -CarlaRoot C:\carla

# 2. 起 server（见第 1 节）

# 3. 跑线路
python run_shuttle_bus.py --carla-root C:\carla --no-render
```

---

## 6. 已知限制

1. **原四站线路末段不可达**：需掉头，或 Road 11 南段对 12 米车余量不足。属路线/地图侧问题。
2. **路面凸起处有 3 次小冲量接触**：未定位到具体网格，不影响行驶。
3. **发动机扭矩曲线仍是 Audi A2 的**：`RuntimeFloatCurve` 在 Python 里是 protected，改不了；12 吨车动力偏弱，靠 `LocalPlanner` 限速控制。
4. **Skeleton Socket 未做**：UE4 Python 写不了 socket；相机靠运行时挂载，见 `docs/camera_mount.md`。
