"""在 Blender 里准备车道图绘制的环境。

用法（在 Blender 的 Scripting 标签页里运行，或命令行 --python）：

    blender "D:\\carla\\campus_src\\undergarden.blend" --python scripts/blender_setup_lanegraph.py

它会：
  1. 建一个 "RoadCurves" 集合，画的路都放这里（导出脚本只认这个集合）
  2. 把视图切到正上方正交（Top / Orthographic），方便对着校园俯视画线
  3. 打印下一步的操作提示
"""

import bpy

COLLECTION_NAME = "RoadCurves"

print("=" * 60)
print("[setup] Blender", bpy.app.version_string)

# 1) 集合
coll = bpy.data.collections.get(COLLECTION_NAME)
if coll is None:
    coll = bpy.data.collections.new(COLLECTION_NAME)
    bpy.context.scene.collection.children.link(coll)
    print(f"[setup] 已创建集合 {COLLECTION_NAME}")
else:
    print(f"[setup] 集合已存在 {COLLECTION_NAME}")

# 2) 视图切成顶视正交
for area in bpy.context.screen.areas if bpy.context.screen else []:
    if area.type == "VIEW_3D":
        for space in area.spaces:
            if space.type == "VIEW_3D":
                space.region_3d.view_perspective = "ORTHO"
                space.region_3d.view_rotation = (0.7071068, 0.7071068, 0.0, 0.0)  # 俯视四元数
                space.region_3d.view_location = (-665.0, 320.0, 0.0)
                space.region_3d.view_distance = 1400.0
                space.overlay.show_cursor = False
                print("[setup] 视图已设为俯视正交")

print("""
[setup] 下一步怎么画：

  1. 选中 RoadCurves 集合（Outliner 里点它），这样新建的曲线会自动放进去
  2. Shift+A → Curve → Path（或 Bezier），在顶视图里点几下画出路线
  3. Tab 进入编辑模式，拖动控制点修正；G 移动，Alt+A 取消选择
  4. 画完 Tab 退出编辑模式，回车确认
  5. 运行 scripts/blender_export_lanegraph.py 导出 JSON

  小技巧：
  - 想让某段是直线，用 Curve → Path 并把 spline type 设为 Poly
  - N 面板可以输入精确坐标
  - 别在意高度（Z），导出脚本会自动往下打射线贴到地面
  - 一条路画一条曲线，导出后就是一条 road
""")
