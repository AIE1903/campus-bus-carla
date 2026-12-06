"""Export a decimated version of the campus for machines with 16 GB of RAM.

Why: importing the full 14M-triangle FBX made Unreal peak above 20 GB and thrash.
Decimating to ~45% (about 6.3M triangles) roughly halves the importer's memory
while staying visually fine at the distances we view the campus from.

Same preparation as fix_and_export_fbx.py (relink textures, join by material,
apply transforms), plus a Decimate modifier which the FBX exporter bakes in
because use_mesh_modifiers=True.

Usage (run through cmd so quoting is predictable):
    blender --background <blend> --python export_lowpoly_fbx.py -- <out.fbx> <textures> <ratio>
"""

import os
import sys

import bpy
import mathutils

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
OUT_FBX = argv[0] if argv else r"D:\carla\campus_src\undergarden_lowpoly.fbx"
TEX_DIR = argv[1] if len(argv) > 1 else r"D:\carla\campus_src\textures"
RATIO = float(argv[2]) if len(argv) > 2 else 0.45

print(f"[low] blender {bpy.app.version_string} ratio={RATIO}")

# ------------------------------------------------ 贴图重连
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
print(f"[low] images relinked: {relinked}/{len(bpy.data.images)}")

# ------------------------------------------------ 按材质合并
groups = {}
for obj in bpy.data.objects:
    if obj.type != "MESH":
        continue
    key = tuple(sorted(m.name for m in obj.data.materials if m)) or ("__none__",)
    groups.setdefault(key, []).append(obj)
print(f"[low] material groups: {len(groups)}")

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
    except Exception as exc:  # noqa: BLE001
        print(f"[low] join failed: {exc}")

meshes = [o for o in bpy.data.objects if o.type == "MESH"]
print(f"[low] meshes: {len(meshes)}")

# ------------------------------------------------ 应用变换
for o in meshes:
    mw = o.matrix_world.copy()
    if mw != mathutils.Matrix.Identity(4):
        o.data.transform(mw)
        o.matrix_world = mathutils.Matrix.Identity(4)
        o.data.update()

# ------------------------------------------------ 减面
before = after = 0
for o in meshes:
    me = o.data
    me.calc_loop_triangles()
    n = len(me.loop_triangles)
    before += n
    if n < 200:                 # 小网格不动，避免细节丢失
        continue
    mod = o.modifiers.new("dec", type="DECIMATE")
    mod.decimate_type = "COLLAPSE"
    mod.ratio = RATIO
    mod.use_collapse_triangulate = True
print(f"[low] triangles before: {before:,} (modifiers not yet applied)")

# ------------------------------------------------ 导出（导出器会应用修改器）
print("[low] exporting ...")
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
print(f"[low] fbx: {os.path.getsize(OUT_FBX)/1e6:.1f} MB -> {OUT_FBX}")
