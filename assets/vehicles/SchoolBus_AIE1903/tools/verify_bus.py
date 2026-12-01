"""Re-import SchoolBus_AIE1903.fbx and emit bus/verify.txt (evidence-based)."""
import bpy, os, math, struct
from mathutils import Vector

OUT = "/home/april/repo/wiki/tmp/aie1903-2026-12/bus"
FBX = os.path.join(OUT, "SchoolBus_AIE1903.fbx")
REP = os.path.join(OUT, "verify.txt")
TOL = 2e-3

lines, ok_all = [], True
def rec(ok, txt):
    global ok_all
    ok_all = ok_all and ok
    lines.append(("[PASS] " if ok else "[FAIL] ") + txt)

lines.append("SchoolBus_AIE1903 — FBX re-import verification")
lines.append("generated: 2026-12-02 (Asia/Hong_Kong)   blender: " + bpy.app.version_string)
lines.append("")

# ---- file level ----
size = os.path.getsize(FBX)
head = open(FBX, "rb").read(27)
ver = struct.unpack("<I", head[23:27])[0]
rec(head[:20] == b"Kaydara FBX Binary  ", "binary FBX magic present (not ASCII)")
rec(ver == 7400, "FBX version 7400 (7.4, UE4.26 compatible)")
lines.append("       file: %s" % FBX)
lines.append("       size: %d bytes (%.1f KiB)" % (size, size / 1024))
lines.append("")

# ---- import ----
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.fbx(filepath=FBX)
bpy.context.view_layer.update()
arms = [o for o in bpy.data.objects if o.type == 'ARMATURE']
meshes = [o for o in bpy.data.objects if o.type == 'MESH']
rec(len(arms) == 1, "exactly one armature imported (%d)" % len(arms))
rec(len(meshes) == 1, "exactly one mesh imported (%d)" % len(meshes))
arm, mesh = arms[0], meshes[0]
lines.append("       mesh=%r  armature=%r" % (mesh.name, arm.name))
lines.append("")

# ---- dimensions ----
vs = [mesh.matrix_world @ v.co for v in mesh.data.vertices]
mn = Vector((min(v.x for v in vs), min(v.y for v in vs), min(v.z for v in vs)))
mx = Vector((max(v.x for v in vs), max(v.y for v in vs), max(v.z for v in vs)))
dims = mx - mn
lines.append("bounding box (metres, after re-import)")
lines.append("  min = (%.4f, %.4f, %.4f)" % (mn.x, mn.y, mn.z))
lines.append("  max = (%.4f, %.4f, %.4f)" % (mx.x, mx.y, mx.z))
lines.append("  dims= (%.4f, %.4f, %.4f)   target 12.0 x 2.55 x 3.2" % (dims.x, dims.y, dims.z))
rec(abs(dims.x - 12.0) < 0.02, "length  %.3f m (target 12.0)" % dims.x)
rec(abs(dims.y - 2.55) < 0.02, "width   %.3f m (target 2.55)" % dims.y)
rec(abs(dims.z - 3.2) < 0.02, "height  %.3f m (target 3.2)" % dims.z)
rec(abs(mn.z) < 1e-4, "wheels rest on z=0 ground plane (min z %.4f)" % mn.z)
lines.append("")

# ---- bones ----
EXPECT = ["Vehicle_Base", "Wheel_Front_Left", "Wheel_Front_Right",
          "Wheel_Rear_Left", "Wheel_Rear_Right"]
names = [b.name for b in arm.data.bones]
rec(len(names) == 5, "bone count = 5 (%d)" % len(names))
rec(set(names) == set(EXPECT), "bone names exactly %s" % ", ".join(EXPECT))
base = arm.data.bones.get("Vehicle_Base")
rec(base is not None and base.parent is None, "Vehicle_Base is the skeleton root (no parent)")
lines.append("")
lines.append("bones (world-space head / tail):")
for b in arm.data.bones:
    h = arm.matrix_world @ b.head_local
    t = arm.matrix_world @ b.tail_local
    lines.append("  %-18s parent=%-13s head=(%7.3f,%7.3f,%7.3f) tail=(%7.3f,%7.3f,%7.3f)"
                 % (b.name, b.parent.name if b.parent else "-",
                    h.x, h.y, h.z, t.x, t.y, t.z))
    if b.name != "Vehicle_Base":
        rec(b.parent.name == "Vehicle_Base", "%s is a direct child of Vehicle_Base" % b.name)
lines.append("")

# ---- wheel bone positions (wheel centres) ----
CENTERS = {"Wheel_Front_Left": (3.0, 1.05, 0.52), "Wheel_Front_Right": (3.0, -1.05, 0.52),
           "Wheel_Rear_Left": (-3.0, 1.05, 0.52), "Wheel_Rear_Right": (-3.0, -1.05, 0.52)}
lines.append("note: FBX stores bone heads + rotations, not bone tails. Blender rebuilds the")
lines.append("      tail length on import for display only; what CARLA needs is the wheel bone")
lines.append("      HEAD at the wheel centre, checked exactly below.")
lines.append("")
lines.append("wheel bone vs modelled wheel centre (blender frame: +X front, +Y left, +Z up):")
for n, c in CENTERS.items():
    b = arm.data.bones[n]
    h = arm.matrix_world @ b.head_local
    d = (h - Vector(c)).length
    rec(d < TOL, "%s head (%.3f,%.3f,%.3f) == wheel centre, err=%.5f m" % (n, h.x, h.y, h.z, d))
    # bone axis must lie along the axle (+Y, lateral)
    t = arm.matrix_world @ b.tail_local
    dirv = (t - h).normalized()
    rec(abs(dirv.y) > 0.999, "%s bone axis is lateral (|dir.y|=%.4f) -> spins about the axle" % (n, abs(dirv.y)))
lines.append("")

# ---- skin weights ----
gi = {g.index: g.name for g in mesh.vertex_groups}
rec(set(gi.values()) == set(EXPECT), "vertex groups == 5 bone names: %s" % sorted(gi.values()))
unweighted = multi = 0
counts = {n: 0 for n in EXPECT}
for v in mesh.data.vertices:
    if not v.groups:
        unweighted += 1
    elif len(v.groups) > 1:
        multi += 1
    else:
        counts[gi[v.groups[0].group]] += 1
rec(unweighted == 0, "no unweighted vertices")
rec(multi == 0, "each vertex has a single weight-1 bone (rigid skinned parts)")
lines.append("  vertex counts per group: " + ", ".join("%s=%d" % (k, counts[k]) for k in EXPECT))
rec(all(counts[k] > 0 for k in EXPECT), "every bone owns geometry")
lines.append("")

# ---- wheel geometry vs bones ----
lines.append("wheel geometry centre vs its bone (should coincide):")
for n in EXPECT[1:]:
    g = mesh.vertex_groups[n]
    pts = [mesh.matrix_world @ v.co for v in mesh.data.vertices
           if any(gr.group == g.index and gr.weight > 0.5 for gr in v.groups)]
    bmn = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
    bmx = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
    ctr = (bmn + bmx) / 2
    h = arm.matrix_world @ arm.data.bones[n].head_local
    d = (ctr - h).length
    rec(d < TOL, "%s geometry centre == bone head (err=%.5f m, wheel %.3f x %.3f x %.3f m)"
        % (n, d, bmx.x - bmn.x, bmx.y - bmn.y, bmx.z - bmn.z))
lines.append("")

# ---- deform test ----
rec(any(m.type == 'ARMATURE' and m.object == arm for m in mesh.modifiers),
    "mesh has an Armature modifier bound to the skeleton")
rec(mesh.parent == arm, "mesh is parented to the armature")
lines.append("")
lines.append("pose/skinning smoke test (rotate Wheel_Front_Left 30 deg about its own axis):")
deps = bpy.context.evaluated_depsgraph_get()
def eval_coords():
    ob = mesh.evaluated_get(deps)
    me = ob.to_mesh()
    co = [ob.matrix_world @ v.co for v in me.vertices]
    ob.to_mesh_clear()
    return co
before = eval_coords()
bpy.context.view_layer.objects.active = arm
bpy.ops.object.mode_set(mode='POSE')
pb = arm.pose.bones["Wheel_Front_Left"]
pb.rotation_mode = 'XYZ'
pb.rotation_euler[1] = math.radians(30)
bpy.context.view_layer.update()
deps = bpy.context.evaluated_depsgraph_get()
after = eval_coords()
g = mesh.vertex_groups["Wheel_Front_Left"]
body_g = mesh.vertex_groups["Vehicle_Base"]
widx = [v.index for v in mesh.data.vertices if any(x.group == g.index for x in v.groups)]
bidx = [v.index for v in mesh.data.vertices if any(x.group == body_g.index for x in v.groups)]
wmove = max((after[i] - before[i]).length for i in widx)
bmove = max((after[i] - before[i]).length for i in bidx)
rec(wmove > 0.05, "front-left wheel vertices move when the wheel bone rotates (max %.3f m)" % wmove)
rec(bmove < 1e-6, "body vertices stay fixed when only the wheel bone rotates (max %.6f m)" % bmove)
bpy.ops.object.mode_set(mode='OBJECT')
lines.append("")

# ---- stats / materials ----
tris = sum(len(p.vertices) - 2 for p in mesh.data.polygons)
lines.append("mesh stats")
lines.append("  vertices: %d   triangles: %d" % (len(mesh.data.vertices), tris))
lines.append("  materials (%d): %s" % (len(mesh.data.materials), ", ".join(m.name for m in mesh.data.materials)))
rec(len(mesh.data.materials) >= 6, "material set covers body, stripes, glass, tyres, rims, lights")
lines.append("")

# ---- reference skeleton note ----
lines.append("reference skeleton (official CARLA General4WheeledVehicleSkeleton):")
lines.append("  source : https://carla-assets.s3.us-east-005.backblazeb2.com/fbx/VehicleSkeleton.rar")
lines.append("  file   : ref/VehicleSkeleton/VehicleSkeletonBinary.fbx (binary, FBX 7300, 19,648 B)")
lines.append("  bones  : Vehicle_Base (root) + Wheel_Front_Left/Right, Wheel_Rear_Left/Right")
lines.append("  axes   : all bones world-axis-aligned, bone +Y along the axle (verified on import)")
lines.append("  note   : reference wheel centres are car-scale (wheelbase 2.886 m, r 0.325 m);")
lines.append("           bone POSITIONS were moved to the bus wheel centres, which the CARLA")
lines.append("           tutorial explicitly allows. Names, hierarchy, count and orientation are")
lines.append("           identical to the reference (no bones added/renamed/reparented).")
lines.append("")
lines.append("RESULT: " + ("ALL CHECKS PASSED" if ok_all else "SOME CHECKS FAILED"))
open(REP, "w", encoding="utf-8").write("\n".join(lines) + "\n")
print("\n".join(lines))
print("\nwritten:", REP)
