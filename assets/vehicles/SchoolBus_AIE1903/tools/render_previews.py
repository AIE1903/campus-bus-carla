import bpy, math, os
from mathutils import Vector
D = math.radians
OUT = "/home/april/repo/wiki/tmp/aie1903-2026-12/bus"
bpy.ops.wm.open_mainfile(filepath=os.path.join(OUT, "SchoolBus_AIE1903.blend"))
# remove any previous render helpers so the script is idempotent
for ob in list(bpy.data.objects):
    if ob.type in {'LIGHT', 'CAMERA', 'EMPTY'} or ob.name.startswith("Ground"):
        bpy.data.objects.remove(ob, do_unlink=True)
for m in list(bpy.data.materials):
    if m.name.startswith("M_Ground"):
        bpy.data.materials.remove(m)
for w in list(bpy.data.worlds):
    bpy.data.worlds.remove(w)

sc = bpy.context.scene

# ---- world ----
w = bpy.data.worlds.new("World_Bus")
sc.world = w
w.use_nodes = True
bg = w.node_tree.nodes["Background"]
bg.inputs[0].default_value = (0.42, 0.58, 0.78, 1.0)
bg.inputs[1].default_value = 0.50

# ---- ground ----
mat = bpy.data.materials.new("M_Ground")
mat.use_nodes = True
b = mat.node_tree.nodes["Principled BSDF"]
b.inputs["Base Color"].default_value = (0.20, 0.21, 0.225, 1)
b.inputs["Roughness"].default_value = 0.9
bpy.ops.mesh.primitive_plane_add(size=300, location=(0, 0, 0))
ground = bpy.context.object
ground.name = "Ground"
ground.data.materials.append(mat)

# ---- sun ----
sl = bpy.data.lights.new("Sun", 'SUN')
sl.energy = 3.0
sl.angle = D(2.5)
sl.color = (1.0, 0.97, 0.92)
sun = bpy.data.objects.new("Sun", sl)
bpy.context.collection.objects.link(sun)
sun.rotation_euler = (D(54), 0, D(38))

# ---- fill area light ----
al = bpy.data.lights.new("Fill", 'AREA')
al.energy = 1700
al.size = 12
al.color = (0.85, 0.92, 1.0)
fill = bpy.data.objects.new("Fill", al)
bpy.context.collection.objects.link(fill)
fill.location = (-6, -12, 8)
fill.rotation_euler = (D(55), 0, D(-25))

# ---- target ----
tgt = bpy.data.objects.new("CamTarget", None)
bpy.context.collection.objects.link(tgt)
tgt.location = (0, 0, 1.55)

cam_data = bpy.data.cameras.new("Cam")
cam_data.lens = 35
cam_data.sensor_width = 36
cam = bpy.data.objects.new("Cam", cam_data)
bpy.context.collection.objects.link(cam)
sc.camera = cam
con = cam.constraints.new('TRACK_TO')
con.target = tgt
con.track_axis = 'TRACK_NEGATIVE_Z'
con.up_axis = 'UP_Y'

# ---- render settings ----
sc.render.engine = 'CYCLES'
sc.cycles.device = 'CPU'
sc.cycles.samples = 32
sc.cycles.use_denoising = False
sc.cycles.max_bounces = 6
sc.render.resolution_x = 800
sc.render.resolution_y = 600
sc.render.resolution_percentage = 100
sc.render.image_settings.file_format = 'PNG'
sc.render.film_transparent = False
try:
    sc.view_settings.look = 'AgX - Medium High Contrast'
except Exception as e:
    print("look skipped", e)

views = {
    "front_34":  (12.0, -10.2, 4.6),
    "side":      (0.0,  -17.2, 2.5),
    "rear_34":   (-12.0, -10.2, 4.6),
}
for name, loc in views.items():
    cam.location = loc
    sc.render.filepath = os.path.join(OUT, "previews", name + ".png")
    bpy.ops.render.render(write_still=True)
    print("RENDERED", name, sc.render.filepath)

bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, "render_setup.blend"))
