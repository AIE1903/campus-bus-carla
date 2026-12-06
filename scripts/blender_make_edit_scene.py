"""生成一个"只用来画线"的轻量 Blender 场景。

为什么单独做一个：
    完整的校园模型有 1400 万三角面，第一次用 Blender 的人会被卡顿和复杂的
    三维视角劝退。这个场景只有两样东西：
      - 一张贴了校园俯视图的平面（1 米/像素，和模型坐标严格对齐）
      - 从现有车道图简化出来的可拖动曲线
    打开快、操作简单，本质上就是"在图上连线"。

用法：
    blender --background --python scripts/blender_make_edit_scene.py

产物：
    D:\\carla\\campus_src\\lanegraph_edit.blend
"""

import json
import re
from pathlib import Path

import bpy

ROOT = Path(__file__).resolve().parents[1]
REVIEW = ROOT / "maps" / "review"
META = REVIEW / "view_meta.json"
TOP_IMAGE = Path(r"D:\carla\campus_src\review\top_textured.png")
XODR = ROOT / "maps" / "undergarden.xodr"
MANUAL = REVIEW / "manual_anchors.json"
OUT_BLEND = Path(r"D:\carla\campus_src\lanegraph_edit.blend")

COLLECTION_NAME = "RoadCurves"

meta = json.loads(META.read_text(encoding="utf-8"))
min_x, max_x = meta["min_x"], meta["max_x"]
min_y, max_y = meta["min_y"], meta["max_y"]
w, h = max_x - min_x, max_y - min_y
print(f"[scene] extent {w:.0f} x {h:.0f} m")

# ---------------------------------------------------------------- 清空场景
bpy.ops.wm.read_factory_settings(use_empty=True)

scene = bpy.context.scene
scene.render.engine = "BLENDER_EEVEE"

# ---------------------------------------------------------------- 俯视图平面
mesh = bpy.data.meshes.new("TopViewRefMesh")
verts = [(min_x, min_y, 0), (max_x, min_y, 0), (max_x, max_y, 0), (min_x, max_y, 0)]
faces = [(0, 1, 2, 3)]
uvs = [(0, 0), (1, 0), (1, 1), (0, 1)]
mesh.from_pydata(verts, [], faces)
mesh.update()

uv_layer = mesh.uv_layers.new(name="UVMap")
for loop_idx, loop in enumerate(mesh.loops):
    uv_layer.data[loop_idx].uv = uvs[loop.vertex_index]

plane = bpy.data.objects.new("TopViewRef", mesh)
scene.collection.objects.link(plane)

if TOP_IMAGE.is_file():
    img = bpy.data.images.load(str(TOP_IMAGE))
    mat = bpy.data.materials.new("TopViewMat")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    tex = nt.nodes.new("ShaderNodeTexImage")
    tex.image = img
    tex.interpolation = "Linear"
    emit = nt.nodes.new("ShaderNodeEmission")
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(tex.outputs["Color"], emit.inputs["Color"])
    nt.links.new(emit.outputs["Emission"], out.inputs["Surface"])
    mesh.materials.append(mat)
    print(f"[scene] 贴图已加载 {TOP_IMAGE.name} ({img.size[0]}x{img.size[1]})")
else:
    print(f"[scene] 警告：找不到 {TOP_IMAGE}")

# ---------------------------------------------------------------- 曲线
def simplify(points, tolerance=25.0):
    if len(points) <= 2:
        return points

    def rdp(pts, eps):
        if len(pts) < 3:
            return pts
        (x1, y1), (x2, y2) = (pts[0][0], pts[0][1]), (pts[-1][0], pts[-1][1])
        dx, dy = x2 - x1, y2 - y1
        norm = (dx * dx + dy * dy) ** 0.5 or 1e-9
        dmax, idx = -1.0, 0
        for i in range(1, len(pts) - 1):
            d = abs(dy * pts[i][0] - dx * pts[i][1] + x2 * y1 - y2 * x1) / norm
            if d > dmax:
                dmax, idx = d, i
        if dmax > eps:
            return rdp(pts[:idx + 1], eps)[:-1] + rdp(pts[idx:], eps)
        return [pts[0], pts[-1]]

    return rdp(points, tolerance)


def load_roads():
    if MANUAL.is_file():
        data = json.loads(MANUAL.read_text(encoding="utf-8"))
        return [(r["name"], [(float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 else 0.0)
                             for p in r["points"]]) for r in data["roads"]]
    text = XODR.read_text(encoding="utf-8")
    roads = []
    for m in re.finditer(r'<road name="([^"]+)".*?<planView>(.*?)</planView>', text, re.S):
        pts = [(float(g.group(1)), float(g.group(2)), 0.0)
               for g in re.finditer(r'x="([-\d.]+)" y="([-\d.]+)"', m.group(2))]
        if len(pts) >= 2:
            roads.append((m.group(1), pts))
    return roads


coll = bpy.data.collections.new(COLLECTION_NAME)
scene.collection.children.link(coll)

colors = {"undergarden_main": (0.0, 0.35, 1.0), "undergarden_south": (1.0, 0.45, 0.0)}

for name, pts in load_roads():
    simplified = simplify(pts, 25.0)
    curve = bpy.data.curves.new(name, type="CURVE")
    curve.dimensions = "3D"
    spline = curve.splines.new("POLY")
    spline.points.add(len(simplified) - 1)
    for i, (x, y, z) in enumerate(simplified):
        spline.points[i].co = (x, y, 2.0, 1.0)     # 抬高 2 m，压在贴图上面
    obj = bpy.data.objects.new(name, curve)
    coll.objects.link(obj)

    # 让曲线在实体视图里也看得到
    obj.data.bevel_depth = 3.0
    mat = bpy.data.materials.new(name + "_mat")
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = (*colors.get(name, (1, 0, 1)), 1.0)
    obj.data.materials.append(mat)

    print(f"[scene] {name}: {len(pts)} -> {len(simplified)} 个控制点")

# ---------------------------------------------------------------- 相机与视图
cam_data = bpy.data.cameras.new("EditCam")
cam_data.type = "ORTHO"
cam_data.ortho_scale = max(w, 700.0) * 1.02
cam_data.clip_start = 0.1
cam_data.clip_end = 5000
cam = bpy.data.objects.new("EditCam", cam_data)
scene.collection.objects.link(cam)
cam.location = ((min_x + max_x) / 2, 1120.0, 800)
cam.rotation_euler = (0, 0, 0)
scene.camera = cam

# 光照（EEVEE 里自发光材质不需要灯，但加了更方便看）
sun_data = bpy.data.lights.new("Sun", type="SUN")
sun_data.energy = 3.0
sun = bpy.data.objects.new("Sun", sun_data)
scene.collection.objects.link(sun)

# 把 3D 视图设成俯视正交，并聚焦到校园范围
for area in bpy.context.screen.areas if bpy.context.screen else []:
    if area.type == "VIEW_3D":
        for space in area.spaces:
            if space.type == "VIEW_3D":
                space.region_3d.view_perspective = "ORTHO"
                space.region_3d.view_rotation = (0.7071068, 0.7071068, 0.0, 0.0)
                space.region_3d.view_location = ((min_x + max_x) / 2, 1120.0, 0)
                space.region_3d.view_distance = max(w, 700.0) * 1.1
                space.shading.type = "SOLID"
                space.shading.color_type = "TEXTURE"   # 关键：实体模式下显示贴图
                space.overlay.show_floor = False
                space.overlay.show_axis_x = False
                space.overlay.show_axis_y = False

OUT_BLEND.parent.mkdir(parents=True, exist_ok=True)
bpy.ops.wm.save_as_mainfile(filepath=str(OUT_BLEND))
print(f"[scene] saved -> {OUT_BLEND}")
