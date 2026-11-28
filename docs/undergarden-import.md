# 下园（Undergarden）地图导入记录

> 2026-11-27 夜 · 目标：把整块下园校园换进 CARLA，沿用 LG600 那套流程
> 结果：**导入成功、能加载、能出图**；路网高程尚未对齐（见「已知问题」）

---

## 1. 数据来源

- 仓库：<https://github.com/Josh-Zhangccc/cuhk-sz-campus-3d-models>（**第三方**，CC-BY-4.0）
- 取的是 `undergarden.blend`（285.5 MB，Release 附件；文件是 zstd 压缩的 .blend）
- 原始场景规模：

| 项 | 值 |
|---|---|
| 对象总数 | 10,749（其中网格 5,625） |
| 顶点 / 三角面 | 15.2 M / **14.0 M** |
| 材质 / 贴图 | 656 / 415 |
| 包围盒 | **2392 × 2117 × 595 m** |

> ⚠️ 使用该资产需遵守 CC-BY-4.0：**报告与演示里要署名原作者团队**并注明我们做过修改。

## 2. 转换（Blender）

用 `D:\carla\_export_undergarden3.py`：

1. 把 Blender 里打包状态的 415 张贴图**解包成 PNG**（存 `campus_src/textures/`）
2. 把 image 的路径重新指回这些 PNG
3. **按材质合并**网格：5,625 → **579**
4. 导出 FBX（`global_scale=1.0`、`path_mode='COPY'`、`axis_forward=-Z`）

为什么必须按材质合并：逐个导入 5,625 个网格要几小时；合并后一次导入约 25 分钟。

导出产物：`undergarden_joined.fbx`（439 MB）+ 415 张 PNG（37 MB）。

## 3. 导入 CARLA

```powershell
# Import 目录里只留 undergarden.fbx + undergarden.xodr + textures/
D:\carla\_run_import_under.bat      # 内部：python Util\BuildTools\Import.py --package undergarden
```

四个 commandlet 依次跑完，**exit code 0**，耗时约 25 分钟：

| 产物 | 位置 |
|---|---|
| 静态网格 | `Content/undergarden/Static/Terrain/undergarden/` —— **579 个** |
| 贴图 | 425 个 |
| 地图 | `Content/undergarden/Maps/undergarden/undergarden.umap` |
| 路网 | `Content/undergarden/Maps/undergarden/OpenDrive/undergarden.xodr` |

> 踩坑：第一次导入失败，因为 `Import/map_package.json` 里还留着 LG600 的清单，
> Import.py 去导一个已经被挪走的文件。**换地图前必须清掉 Import 下的旧 json 和
> `Util/DockerUtils/dist/` 里的旧 obj。**

## 4. 建关卡与光照

`D:\carla\_build_level_under.py`：

- 探针确认网格顶点是**世界坐标烘焙**的（X 跨度 1143 m），所以全部放在原点
- 579 个网格逐个 spawn，加 PostProcessVolume（曝光钳 0.4–2.0）+ 平行光 + 天光
- 保存为 `undergarden.umap`

## 5. 路网（近似）

`scripts/make_xodr_undergarden.py` 用场景里 16 个 `path_*` 标记点生成：

- 主干道：14 个点（y > 1000），东西向约 1.7 km
- 支路：3 个点（向南）
- 带 `<elevation>`，高程取自标记点的 z

生成结果：2 条 road / 15 段 geometry / 6882 字节，CARLA 里给出 **6 个出生点**。

> 注意：CARLA 导入时把 OpenDRIVE 的 y **取负**（左右手系转换），
> 所以 Blender 里 y≈+1067 的路，在 CARLA 里是 y≈−1067。

## 6. 验证

| 项 | 结果 |
|---|---|
| 地图加载 | ✅ `undergarden/Maps/undergarden/undergarden` |
| 出生点 | ✅ 6 个 |
| 建筑渲染 | ✅ 教学楼、塔楼、连廊、铺装路面 |
| 车辆行驶 | ✅ 能生成、能开（速度 20.7 m/s） |
| 截图 | `runs/campus_map/undergarden_view.png`、`undergarden_vehicle_cam.jpg` |

启动命令：

```powershell
UE4Editor.exe D:\carla\Unreal\CarlaUE4\CarlaUE4.uproject ^
  /Game/undergarden/Maps/undergarden/undergarden ^
  -game -carla-server -windowed -ResX=960 -ResY=540 -quality-level=Low
```

首次加载要编 **6,860 个着色器**（约 15 分钟），之后有缓存。

---

## 已知问题（明天要处理）

### 1. 路网高程与地形不匹配（最要紧）

出生点 xodr 给 z=1.56，但车生成后**掉到 z=−17**——说明那一带的实际地形比路网低约 18 m。
原因是路网高程取自 `path_*` 标记点的 z，而那些标记点不在地面上。

**修法**：在 UE 里对地形做**射线检测**，取每个路面点的真实高度，再写回 xodr 的
`<elevation>`。或者先用 `H` 键在半空看，人工调一个整体偏移量。

### 2. 模型自带天空球

场景里包含一个 skydome 网格，导入后把整个关卡罩住，引擎会报
`YOUR SCENE CONTAINS A SKYDOME MESH WITH A SKY MATERIAL`。
它目前充当背景没挡住视线，但如果要在关卡里加自己的天空/大气，需要把它排除。

### 3. 贴图只部分生效

塔楼、路面有纹理，部分建筑是纯白。可能是：
- 合并时同一材质的 UV 有冲突；
- 或者原始 Unity 工程里就有未贴图的表面（README 说贴图是"旧工程最终状态"）。

需要抽样对比 Unity 里的样子确认。

### 4. 性能

14 M 三角面 + 579 个 draw call，在 8 GB 显存上跑 `-quality-level=Low` 可以出图，
但帧率不高。如果要做实时实验，考虑：
- 对远景做 LOD 或贴图烘焙；
- 或者只导入校园的一部分（比如主干道两侧）。

---

## 2026-11-28：地面修复

### 问题：地面看不见

俯视时校园里大片是蓝灰色（看到背景），像是"地面空的"。

### 原因：法线朝下被背面剔除

地面网格其实导进来了，而且很大：

```
Mesh4136: 1975 × 550 m   z = [-5.8, 14.9]
Mesh4137: 1972 × 547 m   z = [-5.5,  6.4]
Mesh4138: 1971 × 546 m   z = [-3.0, 13.8]
```

把这三个网格用的材质（`Material__2147483541`、`Material__2147483551`）
设成**双面渲染**后地面立刻出现，草坪、步道、湖都正常了。

> 只改这两个材质，不要全目录批量改：全量保存会崩在
> `Fatal Error: Material not found`（有网格引用了不存在的材质）。
> 另外批量保存会触发源码管理检出弹窗，必须加 `-NoSourceControl`。

### 顺带确认：OpenDRIVE 是**运行时读取**的

改完 xodr 直接重启服务端就生效，**不需要重新导入**：

```
改之前 spawn z = 1.56
改之后 spawn z = -3.39   ← 与实测地面高度一致
```

所以以后调路网只改 `Content/undergarden/Maps/undergarden/OpenDrive/undergarden.xodr` 即可。

### 地面高度怎么量

在候选点上方 15 m 投放一辆车，静置 3 秒，读它停稳后的 z。15 m 是关键：
- 用 80 m 时车会落在 35.75 m 的某个平面（疑似天空球）上，全是假值；
- 用 15 m 时落在地形上（实测 −14.8 ~ +13.2 m，符合地形起伏）。

结果存 `campus_src/marker_heights.json`，`scripts/make_xodr_undergarden.py` 会读它。

---

## 还没解决：路网不能用

这是当前最要紧的问题。用 16 个 `path_*` 标记点连成的直道，**不是道路中心线**：

| 现象 | 实测 |
|---|---|
| 沿 y=−1060 每 50 m 采样一次，34 个点 | **29 个下方没有地面**（车掉到 −83 m），只有 4 个实心 |
| 6 个出生点 | 东端 2 个**直接坠入虚空**；中段 4 个**生成即碰撞**（路面插进建筑/地面） |

结论：`path_*` 只是 Unity 里随手放的路径锚点，拿它连线必然穿楼、悬空。

**要真正能开，需要一份车道图**（OpenDRIVE 的 road/junction/lane），来源可以是：
1. 从场景里的大面积铺装网格（`Mesh442` 663×184 m、`Mesh193` 等）提取路面轮廓；
2. 或用 OpenStreetMap 的校园道路生成；
3. 或人工在中园/下园的主路上画几条。

> 会议第 7 项「整体的路径规划、车道图」已分给 wzw，这块交给它更合适。

---

## 下一步

1. **车道图**（上面那条，最要紧）
2. 把 `GameDefaultMap` 指到 `undergarden`，打一个和 LG600 一样的部署包
3. 抽样核对贴图（部分建筑纯白）
4. 处理模型自带的天空球
