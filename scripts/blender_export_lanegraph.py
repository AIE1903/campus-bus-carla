"""把 Blender 里画的曲线导出成车道图锚点 JSON。

用法（在 Blender 的 Scripting 标签页里运行）：

    blender "D:\\carla\\campus_src\\undergarden.blend" --python scripts/blender_export_lanegraph.py

规则：
  - 只导出 "RoadCurves" 集合里的曲线对象（没有这个集合就退化为导出所有曲线）
  - 每条曲线 = 一条 road，名字取对象名
  - 控制点直接作为锚点（后续由 make_lanegraph.py 做 Catmull-Rom 平滑）
  - Z 不信任你画的：从高处向下打射线，贴到真实地面/路面上

输出：maps/review/manual_anchors.json
"""

import json
from pathlib import Path

import bpy

COLLECTION_NAME = "RoadCurves"
ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "maps" / "review" / "manual_anchors.json"

RAY_START_Z = 2000.0
RAY_DIR = (0.0, 0.0, -1.0)
GROUND_Z_OFFSET = 0.05          # 稍微抬一点，避免和地面 z-fighting


def get_curves():
    coll = bpy.data.collections.get(COLLECTION_NAME)
    if coll is not None:
        curves = [o for o in coll.objects if o.type == "CURVE"]
        if curves:
            return curves
    return [o for o in bpy.data.objects if o.type == "CURVE"]


def sample_curve(obj) -> list[tuple[float, float, float]]:
    """取出曲线的控制点（世界坐标）。"""
    pts = []
    mw = obj.matrix_world
    for spline in obj.data.splines:
        if spline.type == "BEZIER":
            for bp in spline.bezier_points:
                w = mw @ bp.co
                pts.append((w.x, w.y, w.z))
        else:  # POLY / NURBS
            for p in spline.points:
                w = mw @ p.co.to_3d()
                pts.append((w.x, w.y, w.z))
    return pts


def snap_to_ground(points):
    """向下打射线，把每个点贴到它下面第一个真实表面。

    轻量场景（lanegraph_edit.blend）里只有一张贴图平面，射线会打在它上面——
    那不是地形，所以跳过。打不到地面的点只保留 x/y，让 make_lanegraph.py
    用附近实测锚点的高度插值。
    """
    depsgraph = bpy.context.evaluated_depsgraph_get()
    scene = bpy.context.scene
    road_coll = bpy.data.collections.get(COLLECTION_NAME)
    road_names = {o.name for o in road_coll.objects} if road_coll else set()
    out, missed = [], 0
    for x, y, z in points:
        origin = (x, y, RAY_START_Z)
        hit, loc, _normal, _idx, hit_obj, _mat = scene.ray_cast(depsgraph, origin, RAY_DIR)
        # 排除"贴图平面"和"曲线自身"——它们不是地形
        usable = (hit and hit_obj is not None
                  and hit_obj.name != "TopViewRef"
                  and hit_obj.name not in road_names
                  and hit_obj.type == "MESH")
        if usable:
            out.append((x, y, round(loc.z + GROUND_Z_OFFSET, 2)))
        else:
            out.append((x, y, None))
            missed += 1
    return out, missed


curves = get_curves()
print(f"[export] curves: {len(curves)}")

roads = []
for obj in curves:
    pts = sample_curve(obj)
    if len(pts) < 2:
        print(f"[export] 跳过 {obj.name}（只有 {len(pts)} 个控制点）")
        continue
    snapped, missed = snap_to_ground(pts)
    good_z = [p[2] for p in snapped if p[2] is not None]
    roads.append({
        "name": obj.name,
        "points": [[round(p[0], 2), round(p[1], 2)] if p[2] is None
                   else [round(p[0], 2), round(p[1], 2), p[2]] for p in snapped],
    })
    zinfo = f"z {min(good_z):.2f}..{max(good_z):.2f}" if good_z else "无高程（交给插值）"
    print(f"[export] {obj.name}: {len(snapped)} 点, {zinfo}"
          + (f", {missed} 点未命中地形" if missed else ""))

if not roads:
    print("[export] 没有可导出的曲线。先按 shift+A → Curve 画一条。")
else:
    OUT.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "version": 1,
        "source": "blender",
        "coordinate_system": "model meters (x right, y up); CARLA negates y",
        "roads": roads,
    }
    OUT.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[export] -> {OUT}")
    print("[export] 接着在仓库里运行：")
    print(f'         python scripts\\make_lanegraph.py --anchors "{OUT}"')
