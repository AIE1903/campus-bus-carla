import bpy, bmesh, math, os
from mathutils import Vector
SRC='/home/april/repo/wiki/tmp/aie1903-2026-12/bus_real/bus_real.fbx'
OUT='/home/april/repo/wiki/tmp/aie1903-2026-12/bus_real'
TARGET_L=12.0
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.fbx(filepath=SRC)
mesh=[o for o in bpy.data.objects if o.type=='MESH'][0]
bpy.context.view_layer.objects.active=mesh; mesh.select_set(True)
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
# raw dims after apply (meters, model scale)
raw=mesh.dimensions.copy(); S=TARGET_L/raw.y
print('raw dims',tuple(round(v,4) for v in raw),'S',round(S,6))
# rotate -90 about Z so +Y -> +X; scale
mesh.rotation_euler[2]=math.pi/2
mesh.scale=(S,S,S)
bpy.context.view_layer.update()
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
# bbox and center/ground
vs=[v.co for v in mesh.data.vertices]
mn=Vector((min(v.x for v in vs),min(v.y for v in vs),min(v.z for v in vs)))
mx=Vector((max(v.x for v in vs),max(v.y for v in vs),max(v.z for v in vs)))
c=(mn+mx)/2
mesh.location=(-c.x,-c.y,-mn.z)
bpy.context.view_layer.update()
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
vs=[v.co for v in mesh.data.vertices]
mn=Vector((min(v.x for v in vs),min(v.y for v in vs),min(v.z for v in vs)))
mx=Vector((max(v.x for v in vs),max(v.y for v in vs),max(v.z for v in vs)))
print('final bbox',tuple(round(v,4) for v in mn),tuple(round(v,4) for v in mx),'size',tuple(round(mx[i]-mn[i],4) for i in range(3)))
# wheel centers derived from raw (after apply) model coords: front y=+0.8082, rear=-1.1476, x=+-0.435, z=-0.1815
# transform: rotate -90, scale S, then translate same as object (we applied transforms, need apply translation)
# recompute translation from bbox before/after is messy; use wheel candidate islands instead.
# Build islands
bm=bmesh.new(); bm.from_mesh(mesh.data); bm.verts.ensure_lookup_table()
seen=set(); islands=[]
for v in bm.verts:
    if v.index in seen: continue
    stack=[v]; seen.add(v.index); idx=[]
    while stack:
        vv=stack.pop(); idx.append(vv.index)
        for e in vv.link_edges:
            w=e.other_vert(vv)
            if w.index not in seen:
                seen.add(w.index); stack.append(w)
    islands.append(idx)
bm.free()
# wheel candidate islands: dimensions ~2R, center low, y side
# estimate wheel radius from bbox: 0.545; centers from tire islands
# use clusters: islands with dx between 0.6 and 1.4, dz between 0.6 and 1.4, dy<0.5, z center < 0.8
cands=[]
for idx in islands:
    pts=[vs[i] for i in idx]
    if len(pts)<30: continue
    imn=Vector((min(p.x for p in pts),min(p.y for p in pts),min(p.z for p in pts)))
    imx=Vector((max(p.x for p in pts),max(p.y for p in pts),max(p.z for p in pts)))
    ctr=(imn+imx)/2; d=imx-imn
    if 0.5<d.x<1.5 and 0.5<d.z<1.5 and d.y<0.6 and ctr.z<0.9 and abs(ctr.y)>0.8:
        cands.append((len(idx),ctr,d,idx))
cands.sort(key=lambda t:-t[0])
print('wheel candidates',len(cands))
for n,c,d,_ in cands[:12]: print('CAND',n,tuple(round(x,3) for x in c),tuple(round(x,3) for x in d))
# derive four centers from top candidate clusters by x sign and y sign
# pick largest island near each quadrant (front/rear x, left/right y)
quad={}
for n,c,d,idx in cands:
    key=(1 if c.x>0 else -1, 1 if c.y>0 else -1)
    if key not in quad or n>quad[key][0]: quad[key]=(n,c,d,idx)
centers=[]
for key,(n,c,d,idx) in quad.items():
    centers.append((key,c,d,idx))
print('quad centers',[(k,tuple(round(x,3) for x in c)) for k,c,d,i in centers])
# assign islands to nearest center if bbox fits
wheel_verts={i:[] for i in range(4)}
body=[]
centers=[(k,c,d,idx) for k,c,d,idx in centers]
# order centers: front-left etc based on x>0 front, y>0 left? after rotation y=+ is old -x (left)
# names: x>0 front, y>0 left (ego +y right? we will use +y right; after rotation old +x -> new -y; old +x was right -> y negative; so y>0 is left)
centers_sorted=sorted(centers,key=lambda t:(t[1].x,t[1].y))
# assign by nearest center with strict bbox
for idx in islands:
    pts=[vs[i] for i in idx]
    if len(pts)<10: continue
    imn=Vector((min(p.x for p in pts),min(p.y for p in pts),min(p.z for p in pts)))
    imx=Vector((max(p.x for p in pts),max(p.y for p in pts),max(p.z for p in pts)))
    ctr=(imn+imx)/2; d=imx-imn
    best=None;bd=1e9
    for wi,(k,wc,wd,widx) in enumerate(centers_sorted):
        if abs(ctr.x-wc.x)<0.65 and abs(ctr.z-wc.z)<0.65 and abs(ctr.y-wc.y)<0.5 and d.x<1.5 and d.z<1.5 and d.y<0.7:
            dist=(ctr-wc).length
            if dist<bd: bd=dist; best=wi
    if best is None: body.extend(idx)
    else: wheel_verts[best].extend(idx)
assigned=set()
for lst in wheel_verts.values(): assigned.update(lst)
body=[v.index for v in mesh.data.vertices if v.index not in assigned]
print('wheel verts',[len(v) for v in wheel_verts.values()],'body',len(body),'total',len(mesh.data.vertices))
# create armature
arm_data=bpy.data.armatures.new('CampusBus_Skeleton'); arm=bpy.data.objects.new('CampusBus_Skeleton',arm_data)
bpy.context.collection.objects.link(arm)
bpy.context.view_layer.objects.active=arm; arm.select_set(True)
bpy.ops.object.mode_set(mode='EDIT')
root=arm_data.edit_bones.new('Vehicle_Base'); root.head=(0,0,0); root.tail=(0,0.6,0)
names=[]
for wi,(k,wc,wd,widx) in enumerate(centers_sorted):
    x=wc.x; y=wc.y
    if x > 0:
        name = 'Wheel_Front_Right' if y > 0 else 'Wheel_Front_Left'
    else:
        name = 'Wheel_Rear_Right' if y > 0 else 'Wheel_Rear_Left'
    b=arm_data.edit_bones.new(name); b.head=(wc.x,wc.y,wc.z); b.tail=(wc.x,wc.y+0.4,wc.z); b.parent=root
    names.append(name)
bpy.ops.object.mode_set(mode='OBJECT')
# vertex groups
for n in ['Vehicle_Base']+names:
    mesh.vertex_groups.new(name=n)
mesh.vertex_groups['Vehicle_Base'].add(body,1.0,'REPLACE')
for wi,name in enumerate(names):
    if wheel_verts[wi]: mesh.vertex_groups[name].add(wheel_verts[wi],1.0,'REPLACE')
mod=mesh.modifiers.new('Armature','ARMATURE'); mod.object=arm
mesh.parent=arm
bpy.context.view_layer.objects.active=mesh
# save/export
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT,'CampusBus_AIE1903.blend'))
bpy.ops.object.select_all(action='DESELECT')
mesh.select_set(True); arm.select_set(True); bpy.context.view_layer.objects.active=arm
bpy.ops.export_scene.fbx(filepath=os.path.join(OUT,'CampusBus_AIE1903.fbx'), use_selection=True, object_types={'ARMATURE','MESH'},
    apply_scale_options='FBX_SCALE_NONE', global_scale=1.0, axis_forward='-Z', axis_up='Y',
    mesh_smooth_type='FACE', use_mesh_modifiers=True, add_leaf_bones=False, bake_anim=False)
print('bones', [b.name for b in arm.data.bones])
print('exported', os.path.getsize(os.path.join(OUT,'CampusBus_AIE1903.fbx')))
