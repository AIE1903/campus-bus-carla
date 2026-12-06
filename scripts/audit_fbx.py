"""Audit the exported undergarden FBX: re-import it and report real statistics.

Checks that matter for CARLA:
  - can it be imported at all (format/version)
  - mesh/vertex/triangle counts vs the source .blend
  - scale (bounding box) - catches the "100x too big" class of bug
  - materials and texture references - missing ones show as white buildings
  - meshes with no material or no faces - these crash UE with "Material not found"
"""

import sys
from pathlib import Path

import bpy
import mathutils

FBX = Path(r"D:\carla\campus_src\undergarden_joined.fbx")
TEX_DIR = Path(r"D:\carla\campus_src\textures")

print(f"[audit] blender {bpy.app.version_string}")
print(f"[audit] file {FBX} ({FBX.stat().st_size/1e6:.1f} MB)")

bpy.ops.wm.read_factory_settings(use_empty=True)
print("[audit] importing ...")
bpy.ops.import_scene.fbx(filepath=str(FBX), use_image_search=True)
print("[audit] import done")

meshes = [o for o in bpy.data.objects if o.type == "MESH"]
verts = tris = 0
no_mat = []
no_faces = []
tiny = []
mins = [1e18, 1e18, 1e18]
maxs = [-1e18, -1e18, -1e18]

for o in meshes:
    me = o.data
    verts += len(me.vertices)
    me.calc_loop_triangles()
    t = len(me.loop_triangles)
    tris += t
    if t == 0:
        no_faces.append(o.name)
    if not any(me.materials):
        no_mat.append(o.name)
    if t < 10:
        tiny.append((o.name, t))
    for c in o.bound_box:
        w = o.matrix_world @ mathutils.Vector(c)
        for i in range(3):
            mins[i] = min(mins[i], w[i])
            maxs[i] = max(maxs[i], w[i])

size = [maxs[i] - mins[i] for i in range(3)]
print(f"[audit] objects={len(meshes)} verts={verts:,} tris={tris:,}")
print(f"[audit] bbox x[{mins[0]:.1f},{maxs[0]:.1f}] y[{mins[1]:.1f},{maxs[1]:.1f}] z[{mins[2]:.1f},{maxs[2]:.1f}]")
print(f"[audit] size = {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} m")

mats = list(bpy.data.materials)
print(f"[audit] materials={len(mats)}")
no_img_node = 0
for m in mats:
    if not m.use_nodes:
        no_img_node += 1
        continue
    has_img = any(n.type == "TEX_IMAGE" and n.image for n in m.node_tree.nodes)
    if not has_img:
        no_img_node += 1
print(f"[audit] materials without an image texture: {no_img_node}")

images = list(bpy.data.images)
loaded = missing = 0
missing_names = []
for img in images:
    fp = img.filepath
    abs_path = bpy.path.abspath(fp) if fp else ""
    if fp and Path(abs_path).is_file():
        loaded += 1
    else:
        missing += 1
        if len(missing_names) < 10:
            missing_names.append(f"{img.name} -> {fp}")

print(f"[audit] images total={len(images)} found_on_disk={loaded} missing={missing}")
for n in missing_names:
    print(f"[audit]   missing: {n}")

print(f"[audit] meshes with no material: {len(no_mat)}")
for n in no_mat[:10]:
    print(f"[audit]   {n}")
print(f"[audit] meshes with no faces: {len(no_faces)}")
print(f"[audit] meshes with <10 tris: {len(tiny)}")

# 贴图目录里有多少文件没被引用
referenced = {Path(bpy.path.abspath(i.filepath)).name for i in images if i.filepath}
on_disk = {p.name for p in TEX_DIR.glob("*.png")}
unused = on_disk - referenced
print(f"[audit] png files on disk={len(on_disk)}, referenced by materials={len(referenced & on_disk)}, unused={len(unused)}")
