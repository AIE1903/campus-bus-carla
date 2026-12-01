import bpy, math, os, sys
from mathutils import Vector

OUT = "/home/april/repo/wiki/tmp/aie1903-2026-12/bus"
D = math.radians

# ---------------- materials ----------------
def make_mat(name, color, rough=0.45, metal=0.0, emission=None, strength=3.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes.get("Principled BSDF")
    b.inputs["Base Color"].default_value = (*color, 1.0)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    if emission:
        b.inputs["Emission Color"].default_value = (*emission, 1.0)
        b.inputs["Emission Strength"].default_value = strength
    m.diffuse_color = (*color, 1.0)
    return m

MAT = {}
def init_mats():
    MAT["white"]  = make_mat("M_Bodywork_SchoolBus", (0.82, 0.83, 0.84), 0.32, 0.05)
    MAT["green"]  = make_mat("M_Stripe_Green_SchoolBus", (0.02, 0.30, 0.11), 0.40, 0.0)
    MAT["blue"]   = make_mat("M_Stripe_Blue_SchoolBus", (0.02, 0.12, 0.45), 0.40, 0.0)
    MAT["glass"]  = make_mat("M_Glass_Ext_SchoolBus", (0.010, 0.016, 0.022), 0.06, 0.0)
    MAT["tire"]   = make_mat("M_Tire_SchoolBus", (0.010, 0.010, 0.011), 0.85, 0.0)
    MAT["rim"]    = make_mat("M_Rim_SchoolBus", (0.55, 0.56, 0.58), 0.28, 1.0)
    MAT["dark"]   = make_mat("M_Trim_SchoolBus", (0.020, 0.021, 0.023), 0.55, 0.2)
    MAT["chrome"] = make_mat("M_Chrome_SchoolBus", (0.78, 0.79, 0.80), 0.18, 1.0)
    MAT["head"]   = make_mat("M_LightGlass_Ext_SchoolBus", (0.95, 0.93, 0.85), 0.10, 0.0, (1.0, 0.96, 0.85), 6.0)
    MAT["red"]    = make_mat("M_TailLight_SchoolBus", (0.45, 0.02, 0.02), 0.15, 0.0, (1.0, 0.03, 0.02), 4.0)
    MAT["amber"]  = make_mat("M_AmberLight_SchoolBus", (0.55, 0.22, 0.01), 0.15, 0.0, (1.0, 0.42, 0.02), 4.0)
    MAT["floor"]  = make_mat("M_Ground", (0.30, 0.31, 0.32), 0.85, 0.0)

# ---------------- mesh helpers ----------------
_obj_counter = [0]
def _new_obj(name, verts, faces, mat, bevel=0.0, segs=2):
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts, [], faces)
    me.validate()
    me.update()
    ob = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(ob)
    ob.data.materials.append(mat)
    if bevel > 0:
        bpy.context.view_layer.objects.active = ob
        md = ob.modifiers.new("bev", 'BEVEL')
        md.width = bevel; md.segments = segs; md.limit_method = 'ANGLE'; md.angle_limit = D(35)
        bpy.ops.object.modifier_apply(modifier=md.name)
    return ob

def box(name, x0, x1, y0, y1, z0, z1, mat, bevel=0.0, segs=2):
    if x0 > x1: x0, x1 = x1, x0
    if y0 > y1: y0, y1 = y1, y0
    if z0 > z1: z0, z1 = z1, z0
    v = [(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),
         (x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
    f = [(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]
    return _new_obj(name, v, f, mat, bevel, segs)

def frustum(name, x0, x1, yr, yf, zb0, zb1, zt0, zt1, mat, bevel=0.0):
    v = [(-yr, zb0, 0), (yr, zb0, 0), (yr, zt0, 0), (-yr, zt0, 0)]
    v = [(x0, a, c) for (a, c, _) in v]
    w = [(x1, -yf, zb1), (x1, yf, zb1), (x1, yf, zt1), (x1, -yf, zt1)]
    verts = v + w
    f = [(0,3,2,1),(4,5,6,7),(0,1,5,4),(3,7,6,2),(0,4,7,3),(1,2,6,5)]
    return _new_obj(name, verts, f, mat, bevel)

def cylinder(name, radius, depth, loc, axis='Y', verts=24, mat=None, rot_extra=0.0):
    bpy.ops.mesh.primitive_cylinder_add(vertices=verts, radius=radius, depth=depth, location=loc)
    ob = bpy.context.object
    ob.name = name
    if axis == 'Y': ob.rotation_euler = (math.pi/2, 0, rot_extra)
    elif axis == 'X': ob.rotation_euler = (0, math.pi/2, rot_extra)
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
    ob.data.materials.clear(); ob.data.materials.append(mat)
    return ob

def torus(name, major, minor, loc, majseg=24, minseg=8, mat=None):
    bpy.ops.mesh.primitive_torus_add(major_radius=major, minor_radius=minor,
                                     major_segments=majseg, minor_segments=minseg,
                                     location=loc, rotation=(math.pi/2, 0, 0))
    ob = bpy.context.object
    ob.name = name
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
    ob.data.materials.clear(); ob.data.materials.append(mat)
    return ob

def boolean_cut(target, cutter):
    bpy.context.view_layer.objects.active = target
    md = target.modifiers.new("bool", 'BOOLEAN')
    md.operation = 'DIFFERENCE'; md.object = cutter; md.solver = 'EXACT'
    bpy.ops.object.modifier_apply(modifier=md.name)
    bpy.data.objects.remove(cutter, do_unlink=True)

def set_group(ob, bone):
    vg = ob.vertex_groups.new(name=bone)
    vg.add(list(range(len(ob.data.vertices))), 1.0, 'REPLACE')

def join(objs, name):
    bpy.ops.object.select_all(action='DESELECT')
    for o in objs:
        o.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    bpy.ops.object.join()
    ob = bpy.context.object
    ob.name = name
    ob.data.name = name
    return ob

# ---------------- build ----------------
def build():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    init_mats()
    sc = bpy.context.scene
    sc.unit_settings.system = 'METRIC'
    sc.unit_settings.scale_length = 1.0

    body_parts = []
    wheel_parts = {k: [] for k in ["Wheel_Front_Left", "Wheel_Front_Right", "Wheel_Rear_Left", "Wheel_Rear_Right"]}

    # ---- main body with wheel-arch pockets ----
    body = box("Body", -5.92, 4.00, -1.25, 1.25, 0.45, 3.02, MAT["white"])
    for x in (3.0, -3.0):
        for y in (1.05, -1.05):
            cut = cylinder("archcut", 0.64, 0.62, (x, y, 0.52), 'Y', 24, MAT["white"])
            boolean_cut(body, cut)
    bpy.context.view_layer.objects.active = body
    md = body.modifiers.new("bev", 'BEVEL')
    md.width = 0.03; md.segments = 2; md.limit_method = 'ANGLE'; md.angle_limit = D(30)
    bpy.ops.object.modifier_apply(modifier=md.name)
    body_parts.append(body)

    # ---- hood (conventional school-bus nose) ----
    hood = frustum("Hood", 4.00, 5.90, 1.20, 1.10, 0.50, 0.55, 1.62, 1.42, MAT["white"], 0.03)
    body_parts.append(hood)

    # ---- bumpers ----
    body_parts.append(box("Bumper_F", 5.88, 6.00, -1.26, 1.26, 0.40, 0.86, MAT["dark"], 0.025))
    body_parts.append(box("Bumper_R", -6.00, -5.90, -1.26, 1.26, 0.40, 0.86, MAT["dark"], 0.025))

    # ---- windshield + frame ----
    body_parts.append(box("WindshieldFrame", 4.000, 4.008, -1.14, 1.14, 1.62, 2.92, MAT["dark"]))
    body_parts.append(box("Windshield", 4.008, 4.022, -1.10, 1.10, 1.66, 2.88, MAT["glass"]))
    body_parts.append(box("WindshieldDivider", 4.020, 4.030, -0.025, 0.025, 1.66, 2.88, MAT["dark"]))
    # front header lights (school bus marker lamps)
    for y in (-0.72, -0.36, 0.0, 0.36, 0.72):
        body_parts.append(box("Marker_%s" % y, 3.96, 4.00, y-0.045, y+0.045, 2.945, 3.005, MAT["amber"]))
    # wiper arms
    for y in (-0.45, 0.35):
        body_parts.append(box("Wiper", 4.022, 4.032, y-0.02, y+0.30, 1.70, 1.725, MAT["dark"]))

    # ---- grille / front details ----
    body_parts.append(box("Grille", 5.90, 5.915, -0.55, 0.55, 0.90, 1.30, MAT["dark"]))
    for i, z in enumerate((0.98, 1.10, 1.22)):
        body_parts.append(box("GrilleBar%d" % i, 5.915, 5.92, -0.53, 0.53, z-0.012, z+0.012, MAT["chrome"]))
    for y in (-0.84, 0.84):
        body_parts.append(cylinder("Headlight_%s" % y, 0.125, 0.045, (5.915, y, 1.10), 'X', 16, MAT["head"]))
        body_parts.append(box("HeadlightRing_%s" % y, 5.905, 5.918, y-0.145, y+0.145, 0.965, 1.235, MAT["chrome"]))
    for y in (-1.00, 1.00):
        body_parts.append(box("Indicator_%s" % y, 5.895, 5.915, y-0.07, y+0.07, 1.02, 1.16, MAT["amber"]))

    # ---- side windows band + pillars ----
    for side, y0, y1 in (("L", 1.240, 1.272), ("R", -1.272, -1.240)):
        body_parts.append(box("WindowBand_%s" % side, -5.62, 3.52, y0, y1, 1.86, 2.72, MAT["glass"]))
        ys = (1.240, 1.275) if side == "L" else (-1.275, -1.240)
        for i in range(10):
            px = -5.55 + i * (8.95 / 9.0)
            body_parts.append(box("Pillar_%s_%d" % (side, i), px-0.035, px+0.035, ys[0], ys[1], 1.83, 2.75, MAT["white"]))
        # top and bottom window rails
        body_parts.append(box("WindowRailT_%s" % side, -5.62, 3.52, ys[0], ys[1], 2.72, 2.78, MAT["white"]))
        body_parts.append(box("WindowRailB_%s" % side, -5.62, 3.52, ys[0], ys[1], 1.80, 1.86, MAT["white"]))

    # ---- stripes ----
    for side, y0, y1 in (("L", 1.240, 1.274), ("R", -1.274, -1.240)):
        body_parts.append(box("StripeGreen_%s" % side, -5.92, 4.00, y0, y1, 1.56, 1.77, MAT["green"]))
        body_parts.append(box("StripeBlue_%s" % side, -5.92, 4.00, y0, y1, 1.40, 1.56, MAT["blue"]))
        body_parts.append(box("RubRail_%s" % side, -5.92, 4.00, y0, y1, 0.98, 1.04, MAT["dark"]))

    # ---- passenger door (right side, -Y) ----
    dx0, dx1 = 1.42, 2.28
    body_parts.append(box("DoorPanel", dx0, dx1, -1.266, -1.240, 0.45, 1.86, MAT["white"]))
    body_parts.append(box("DoorFrameFront", dx0-0.07, dx0, -1.275, -1.240, 0.45, 2.74, MAT["dark"]))
    body_parts.append(box("DoorFrameRear", dx1, dx1+0.07, -1.275, -1.240, 0.45, 2.74, MAT["dark"]))
    body_parts.append(box("DoorFrameTop", dx0, dx1, -1.275, -1.240, 2.68, 2.74, MAT["dark"]))
    body_parts.append(box("DoorRail", dx0, dx1, -1.272, -1.240, 1.80, 1.86, MAT["dark"]))
    body_parts.append(box("DoorSplit", 1.835, 1.865, -1.275, -1.240, 0.45, 2.74, MAT["dark"]))
    body_parts.append(box("DoorLowerFrame", 1.48, 2.22, -1.268, -1.264, 0.96, 1.40, MAT["dark"]))
    body_parts.append(box("DoorLowerGlass", 1.51, 2.19, -1.270, -1.266, 0.99, 1.37, MAT["glass"]))
    body_parts.append(box("DoorHandle", dx1-0.16, dx1-0.06, -1.275, -1.262, 1.55, 1.59, MAT["dark"]))
    body_parts.append(box("DoorStep", 1.50, 2.24, -1.26, -0.95, 0.26, 0.45, MAT["dark"]))

    # ---- rear emergency door + rear window ----
    body_parts.append(box("RearDoor", -5.945, -5.920, -0.50, 0.50, 0.95, 2.62, MAT["white"]))
    body_parts.append(box("RearDoorGlass", -5.952, -5.945, -0.44, 0.44, 1.95, 2.52, MAT["glass"]))
    body_parts.append(box("RearDoorBar", -5.952, -5.940, -0.46, 0.46, 1.74, 1.78, MAT["dark"]))
    for (y0, y1, z0, z1) in ((-0.54, -0.46, 0.90, 2.66), (0.46, 0.54, 0.90, 2.66),
                             (-0.54, 0.54, 2.60, 2.67), (-0.54, 0.54, 0.89, 0.96)):
        body_parts.append(box("RearDoorFrame", -5.951, -5.940, y0, y1, z0, z1, MAT["dark"]))
    for y in (-0.86, 0.86):
        body_parts.append(box("RearWindow_%s" % y, -5.930, -5.920, y-0.16, y+0.16, 1.95, 2.58, MAT["glass"]))
    for y in (-0.94, 0.94):
        body_parts.append(box("Taillight_%s" % y, -5.945, -5.925, y-0.09, y+0.09, 1.02, 1.26, MAT["red"]))
    body_parts.append(box("RearPlate", -5.948, -5.940, -0.15, 0.15, 0.60, 0.74, MAT["chrome"]))
    body_parts.append(box("FrontPlate", 5.995, 6.00, -0.15, 0.15, 0.55, 0.69, MAT["chrome"]))

    # ---- mirrors ----
    for side, sy in (("L", 1.0), ("R", -1.0)):
        body_parts.append(box("MirrorArm_%s" % side, 4.00, 4.36, sy*1.17 - 0.018, sy*1.17 + 0.018, 2.50, 2.535, MAT["dark"]))
        body_parts.append(box("MirrorArm2_%s" % side, 4.30, 4.34, sy*1.17, sy*1.24, 2.42, 2.60, MAT["dark"]))
        body_parts.append(box("MirrorHead_%s" % side, 4.31, 4.345, sy*1.22 - 0.015, sy*1.25, 2.30, 2.62, MAT["dark"]))

    # ---- roof AC / equipment ----
    body_parts.append(box("RoofAC", -0.70, 1.30, -0.62, 0.62, 3.00, 3.20, MAT["white"], 0.02))
    body_parts.append(box("RoofACVent", -0.45, 1.05, -0.42, 0.42, 3.18, 3.20, MAT["dark"]))
    for x in (-0.35, 0.15, 0.65):
        body_parts.append(box("RoofACFin_%s" % x, x, x+0.10, -0.63, -0.60, 3.05, 3.15, MAT["dark"]))

    # ---- chassis ----
    body_parts.append(box("Chassis", -5.30, 5.30, -0.55, 0.55, 0.30, 0.46, MAT["dark"]))
    body_parts.append(cylinder("Axle_F", 0.07, 2.10, (3.0, 0.0, 0.52), 'Y', 12, MAT["dark"]))
    body_parts.append(cylinder("Axle_R", 0.07, 2.10, (-3.0, 0.0, 0.52), 'Y', 12, MAT["dark"]))

    # ---- text logos ----
    def add_text(txt, loc, rot, size=0.34):
        bpy.ops.object.text_add(location=loc)
        ob = bpy.context.object
        ob.data.body = txt
        ob.data.size = size
        ob.data.extrude = 0.010
        ob.data.align_x = 'CENTER'
        ob.data.align_y = 'CENTER'
        ob.rotation_euler = rot
        bpy.ops.object.convert(target='MESH')
        ob = bpy.context.object
        ob.data.materials.clear(); ob.data.materials.append(MAT["dark"])
        return ob
    try:
        for side, sy in (("L", 1.0), ("R", -1.0)):
            rot = (D(90), 0, 0) if sy < 0 else (D(90), 0, D(180))
            t = add_text("SCHOOL BUS", (-1.55, sy*1.258, 2.875), rot, 0.36)
            body_parts.append(t)
    except Exception as e:
        print("TEXT SKIPPED:", e)

    # ---- wheels ----
    def make_wheel(tag, x, y):
        parts = []
        parts.append(torus("Tire_%s" % tag, 0.385, 0.135, (x, y, 0.52), 24, 8, MAT["tire"]))
        parts.append(cylinder("Rim_%s" % tag, 0.265, 0.285, (x, y, 0.52), 'Y', 20, MAT["rim"]))
        parts.append(cylinder("Hub_%s" % tag, 0.105, 0.30, (x, y, 0.52), 'Y', 12, MAT["dark"]))
        for i in range(5):
            a = i * 2 * math.pi / 5
            parts.append(cylinder("Lug_%s_%d" % (tag, i), 0.026, 0.31,
                                  (x + 0.16*math.cos(a), y, 0.52 + 0.16*math.sin(a)), 'Y', 8, MAT["chrome"]))
        ob = join(parts, "WheelMesh_%s" % tag)
        return ob

    wheels = {
        "Wheel_Front_Left":  make_wheel("FL",  3.0,  1.05),
        "Wheel_Front_Right": make_wheel("FR",  3.0, -1.05),
        "Wheel_Rear_Left":   make_wheel("RL", -3.0,  1.05),
        "Wheel_Rear_Right":  make_wheel("RR", -3.0, -1.05),
    }

    # ---- vertex groups + join ----
    for o in body_parts:
        set_group(o, "Vehicle_Base")
    for bone, o in wheels.items():
        set_group(o, bone)

    allobjs = body_parts + list(wheels.values())
    bus = join(allobjs, "SchoolBus_AIE1903")
    bus.data.use_auto_smooth = True
    bus.data.auto_smooth_angle = D(30)
    bpy.ops.object.shade_smooth()

    # ---- armature ----
    arm_data = bpy.data.armatures.new("SchoolBus_AIE1903_Skeleton")
    arm = bpy.data.objects.new("SchoolBus_AIE1903_Skeleton", arm_data)
    bpy.context.collection.objects.link(arm)
    bpy.context.view_layer.objects.active = arm
    bpy.ops.object.mode_set(mode='EDIT')
    eb = arm_data.edit_bones
    base = eb.new("Vehicle_Base")
    base.head = (0, 0, 0); base.tail = (0, 1.675, 0)
    base.align_roll(Vector((0, 0, 1)))
    centers = {
        "Wheel_Front_Left":  (3.0,  1.05, 0.52),
        "Wheel_Front_Right": (3.0, -1.05, 0.52),
        "Wheel_Rear_Left":   (-3.0,  1.05, 0.52),
        "Wheel_Rear_Right":  (-3.0, -1.05, 0.52),
    }
    for name, c in centers.items():
        b = eb.new(name)
        b.head = c
        b.tail = (c[0], c[1] + 1.675, c[2])
        b.align_roll(Vector((0, 0, 1)))
        b.parent = base
        b.use_connect = False
    bpy.ops.object.mode_set(mode='OBJECT')

    bus.parent = arm
    bus.matrix_parent_inverse = arm.matrix_world.inverted()
    mod = bus.modifiers.new("Armature", 'ARMATURE')
    mod.object = arm

    bpy.context.view_layer.update()
    print("BUILD OK verts=%d tris=%d dims=%s" % (
        len(bus.data.vertices), sum(len(p.vertices)-2 for p in bus.data.polygons),
        tuple(round(v, 4) for v in bus.dimensions)))
    for b in arm_data.bones:
        print("BONE", b.name, "parent", b.parent.name if b.parent else None,
              "head", tuple(round(v, 3) for v in b.head_local))
    return bus, arm

if __name__ == "__main__":
    bus, arm = build()
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, "SchoolBus_AIE1903.blend"))
    bpy.ops.object.select_all(action='DESELECT')
    bus.select_set(True); arm.select_set(True)
    bpy.context.view_layer.objects.active = arm
    bpy.ops.export_scene.fbx(
        filepath=os.path.join(OUT, "SchoolBus_AIE1903.fbx"),
        use_selection=True, object_types={'ARMATURE', 'MESH'},
        apply_scale_options='FBX_SCALE_NONE', global_scale=1.0,
        axis_forward='-Z', axis_up='Y',
        mesh_smooth_type='FACE', use_mesh_modifiers=True,
        add_leaf_bones=False, bake_anim=False,
        path_mode='COPY', embed_textures=True,
        use_space_transform=True, primary_bone_axis='Y', secondary_bone_axis='Z',
    )
    print("EXPORTED", os.path.getsize(os.path.join(OUT, "SchoolBus_AIE1903.fbx")))
