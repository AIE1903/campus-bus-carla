# 下园地图制作配方（可复现）

> 2026-12-01 完成。记录"从 GitHub 模型到 CARLA 里能开"的完整步骤与踩坑，
> 后续换模型或重做时照此执行。

## 结果

| 项 | 结果 |
|---|---|
| 地图 | `/Game/undergarden/Maps/undergarden_real/undergarden_real` |
| 视觉 | 建筑有纹理、地面有铺装/草地/道路标线 |
| 路网 | 20 条路 / 522 waypoints / 26 出生点 |
| 车辆站立 | 12/12，最大掉落 0.33 m |
| 自动驾驶 | 40 秒 145 m，末速 28.6 km/h |
| 车道对齐 | 326 采样点，中位偏差 0.00 m |

## 关键前提

1. **模型是真实尺寸的 2 倍**。用 100 m 直道（量出 199.75）和足球场（209.57 / 105）
   两处独立验证，倍数 1.998 / 1.996。所有导入按 ×0.5 处理。
2. **地面网格法线朝下**。Blender 里逐面统计：Mesh1 / Mesh14 / Mesh1350 / Mesh1422
   是 100% 朝下，Mesh1384 是 99.9%，全场 1,422 / 5,625 个网格朝下。
   单面材质从上方看会被背面剔除 → 地面完全不可见。

## 五步流程

### 1. 翻转法线（Blender）

对"平均法线 z < −0.5"的网格执行 `bmesh.ops.reverse_faces`，再用
**原版导出参数**导出：

```python
bpy.ops.export_scene.fbx(
    apply_scale_options="FBX_SCALE_ALL",
    bake_space_transform=True,      # 关键：少了这个坐标系会偏
    axis_forward="-Z", axis_up="Y",
    embed_textures=False, path_mode="COPY",
)
```

### 2. 用 ImportAssets 导入（不要用原生 AssetImportTask）

```powershell
# importsetting 的 DestinationPath 改成 /Game/undergarden/Static/Terrain/undergarden
UE4Editor.exe <uproject> -run=ImportAssets ^
  -importSettings="D:\carla\importsetting_fix.json" -nosourcecontrol -replaceexisting
```

为什么不能用原生导入：
- 不换算单位（模型缩 100 倍）
- 材质不建，`get_used_textures` 返回空，表面全黑
- 坐标系和 Import.py 的结果不一致

### 3. 沿用已有关卡（不要 new_level）

用 `new_level` 建的关卡在 `-game` 模式下渲染全黑（资产、坐标、灯光都正常，
编辑器里能看到演员，但 game 模式什么都不显示）。**沿用已有 umap，资产同名替换即可。**

### 4. 关掉视觉网格的碰撞

`ImportAssets` 的 `bAutoGenerateCollision=1` 会给每个合并网格生成碰撞。
合并网格的包围盒横跨全校，结果整个校区变成实心，车辆无法生成。

```python
for a in static_mesh_actors:
    if "collision" in mesh_name: continue
    a.static_mesh_component.set_collision_profile_name("NoCollision")
    a.static_mesh_component.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
```

碰撞只靠独立制作的碰撞面（2 m 网格，11.6 万顶点，Complex-as-Simple，HiddenInGame）。

### 5. 高程

xodr 的 `<elevation>` 由 Blender 射线检测采地面高度生成（286 条记录，z 0.28–2.1 m）。
没有高程时 waypoint 全在 z=0，车会掉到 −40 m。

## 启动与验证

```powershell
UE4Editor.exe <uproject> /Game/undergarden/Maps/undergarden_real/undergarden_real ^
  -game -carla-server -windowed -ResX=960 -ResY=540 -quality-level=Low
```

```python
# 站立：应 12/12
python D:\carla\_test_full.py
# 自动驾驶：应 ~145 m
python D:\carla\_drive_test.py
```

## 排除掉的错误方向

- **"按材质合并破坏了模型"**：A（944 个独立对象）和 B（72 个按材质合并）
  顶点/三角面/UV 完全一致（6,578,189 / 8,985,397 / 全带 UV），合并无罪。
- **材质贴图丢失**：406 张贴图全部导入，零占位图。
- **曝光过冲**：调整曝光无变化。
- **z-fighting**：隐藏全部网格画面几乎不变，说明是"地面被剔除"而非重叠。
