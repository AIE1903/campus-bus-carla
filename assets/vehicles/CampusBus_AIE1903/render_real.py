import bpy, math, os
from mathutils import Vector
base='/home/april/repo/wiki/tmp/aie1903-2026-12/bus_real'
bpy.ops.wm.open_mainfile(filepath=os.path.join(base,'CampusBus_AIE1903.blend'))
sc=bpy.context.scene
# world
w=bpy.data.worlds.get('World') or bpy.data.worlds.new('World')
sc.world=w; w.use_nodes=True
bg=w.node_tree.nodes.get('Background'); bg.inputs[0].default_value=(0.06,0.07,0.09,1); bg.inputs[1].default_value=1.0
# lights
bpy.ops.object.light_add(type='SUN', location=(8,-8,12)); sun=bpy.context.object; sun.data.energy=3.0; sun.rotation_euler=(0.6,0.2,0.5)
bpy.ops.object.light_add(type='AREA', location=(8,-10,8)); area=bpy.context.object; area.data.energy=1500; area.data.size=8; area.rotation_euler=(0.8,0,0.6)
# camera
bpy.ops.object.camera_add(); cam=bpy.context.object; sc.camera=cam; cam.data.lens=50; cam.data.clip_end=100
target=Vector((0,0,1.8))
views={
 'front_34': Vector((14,-12,8)),
 'side': Vector((0,-18,4.5)),
 'rear_34': Vector((-14,12,8)),
}
os.makedirs(os.path.join(base,'previews'),exist_ok=True)
for name,pos in views.items():
    cam.location=pos
    d=target-pos; cam.rotation_euler=d.to_track_quat('-Z','Y').to_euler()
    sc.render.engine='CYCLES'; sc.cycles.samples=24; sc.cycles.use_denoising=False
    sc.render.resolution_x=800; sc.render.resolution_y=600
    sc.render.filepath=os.path.join(base,'previews',name+'.png')
    bpy.ops.render.render(write_still=True)
    print('rendered',name)
