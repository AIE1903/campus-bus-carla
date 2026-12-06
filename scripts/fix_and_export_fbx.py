"""Fix the FBX defects using only the data API (no bpy.ops -> no context issues).

Fixes:
  1. relink the unpacked textures
  2. join by material (5,625 -> 579) - done with a context override so it also
     works in background mode
  3. apply transforms in-place via mesh.transform(matrix) - this is what stops
     the non-uniformly-scaled Cube.003 from being distorted on export
  4. flip normals on large flat downward-facing meshes (the ground/roads)
  5. export with bake_space_transform=False (transforms are already identity)
"""

import os
import sys

import bpy
import mathutils

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
OUT_FBX = argv[0] if argv else r"D:\carla\campus_src\undergarden_fixed.fbx"
TEX_DIR = argv[1] if len(argv) > 1 else r"D:\carla\campus_src\textures"

print("[fix2] blender", bpy.app.version_string, "args:", argv)

# ---------------------------------------------------------------- 1) 贴图重连
existing = {os.path.splitext(fn)[0]: os.path.join(TEX_DIR, fn)
            for fn in os.listdir(TEX_DIR) if fn.lower().endswith(".png")}
relinked = 0
for img in bpy.data.images:
    stem = os.path.splitext(os.path.basename(img.name))[0]
    path = existing.get(stem)
    if path:
        img.filepath_raw = path
        img.filepath = path
        img.source = "FILE"
        relinked += 1
print(f"[fix2] images relinked: {relinked}/{len(bpy.data.images)}")

# ---------------------------------------------------------------- 2) 按材质合并
groups = {}
for obj in bpy.data.objects:
    if obj.type != "MESH":
        continue
    key = tuple(sorted(m.name for m in obj.data.materials if m)) or ("__none__",)
    groups.setdefault(key, []).append(obj)
print(f"[fix2] material groups: {len(groups)}")

joined = 0
for _key, objs in groups.items():
    if len(objs) == 1:
        continue
    target = objs[0]
    try:
        for o in bpy.data.objects:
            o.select_set(False)
        for o in objs:
            o.select_set(True)
        bpy.context.view_layer.objects.active = target
        with bpy.context.temp_override(active_object=target, selected_objects=objs,
                                       selected_editable_objects=objs):
            bpy.ops.object.join()
        joined += 1
    except Exception as exc:  # noqa: BLE001
        print(f"[fix2] join failed: {exc}")

meshes = [o for o in bpy.data.objects if o.type == "MESH"]
print(f"[fix2] joined groups: {joined}, meshes now: {len(meshes)}")

# ---------------------------------------------------------------- 3) 应用变换
for o in meshes:
    mw = o.matrix_world.copy()
    if mw != mathutils.Matrix.Identity(4):
        o.data.transform(mw)
        o.matrix_world = mathutils.Matrix.Identity(4)
        o.data.update()
print("[fix2] transforms applied (data-level)")

# ---------------------------------------------------------------- 4) 翻转地面法线
flipped = 0
for o in meshes:
    me = o.data
    if not me.polygons:
        continue
    cs = [mathutils.Vector(c) for c in o.bound_box]
    xs = [c.x for c in cs]
    ys = [c.y for c in cs]
    zs = [c.z for c in cs]
    area = (max(xs) - min(xs)) * (max(ys) - min(ys))
    dz = max(zs) - min(zs)
    n = min(len(me.polygons), 2000)
    avg = sum(p.normal.z for p in me.polygons[:n]) / n
    if area > 500 and dz < 25 and avg < -0.5:
        me.flip_normals()
        me.update()
        flipped += 1
print(f"[fix2] ground meshes flipped: {flipped}")

# ---------------------------------------------------------------- 5) 导出
print("[fix2] exporting ...")
bpy.ops.export_scene.fbx(
    filepath=OUT_FBX,
    use_selection=False,
    apply_scale_options="FBX_SCALE_ALL",
    global_scale=1.0,
    axis_forward="-Z",
    axis_up="Y",
    object_types={"MESH"},
    embed_textures=False,
    path_mode="COPY",
    bake_space_transform=False,
    use_mesh_modifiers=True,
)
print(f"[fix2] fbx: {os.path.getsize(OUT_FBX)/1e6:.1f} MB -> {OUT_FBX}")
