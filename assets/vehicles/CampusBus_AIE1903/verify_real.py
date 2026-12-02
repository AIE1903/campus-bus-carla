import bpy, math, os
from mathutils import Vector
p='/home/april/repo/wiki/tmp/aie1903-2026-12/bus_real/CampusBus_AIE1903.fbx'
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.fbx(filepath=p)
meshes=[o for o in bpy.data.objects if o.type=='MESH']
arms=[o for o in bpy.data.objects if o.type=='ARMATURE']
lines=[]
def check(name,cond,detail=''):
    lines.append(('[PASS] ' if cond else '[FAIL] ')+name+('  '+detail if detail else ''))
check('one mesh',len(meshes)==1,str(len(meshes)))
check('one armature',len(arms)==1,str(len(arms)))
m=meshes[0]; a=arms[0]
vs=[m.matrix_world @ v.co for v in m.data.vertices]
mn=Vector((min(v.x for v in vs),min(v.y for v in vs),min(v.z for v in vs)))
mx=Vector((max(v.x for v in vs),max(v.y for v in vs),max(v.z for v in vs)))
size=mx-mn
check('length 12m',abs(size.x-12.0)<0.05,f'{size.x:.4f}')
check('width bbox',abs(size.y-3.1477)<0.1,f'{size.y:.4f}')
check('height bbox',abs(size.z-3.5875)<0.1,f'{size.z:.4f}')
bones=[b.name for b in a.data.bones]
for n in ['Vehicle_Base','Wheel_Front_Left','Wheel_Front_Right','Wheel_Rear_Left','Wheel_Rear_Right']:
    check('bone '+n,n in bones)
parents={b.name:(b.parent.name if b.parent else None) for b in a.data.bones}
for n in ['Wheel_Front_Left','Wheel_Front_Right','Wheel_Rear_Left','Wheel_Rear_Right']:
    check('parent '+n,parents.get(n)=='Vehicle_Base',str(parents.get(n)))
groups={g.name:g.index for g in m.vertex_groups}
counts={n:0 for n in bones}
unweighted=0
for v in m.data.vertices:
    if not v.groups: unweighted+=1
    for g in v.groups:
        for n,i in groups.items():
            if i==g.group: counts[n]+=1
check('all vertices weighted',unweighted==0,str(unweighted))
for n in bones:
    check('group '+n,counts.get(n,0)>0,str(counts.get(n)))
# pose smoke
bpy.context.view_layer.objects.active=a; a.select_set(True); bpy.ops.object.mode_set(mode='POSE')
pb=a.pose.bones['Wheel_Front_Left']; pb.rotation_mode='XYZ'; pb.rotation_euler[1]=math.radians(30)
bpy.context.view_layer.update()
deps=bpy.context.evaluated_depsgraph_get(); ev=m.evaluated_get(deps); em=ev.to_mesh()
# group vertex indices
wi=groups['Wheel_Front_Left']; bi=groups['Vehicle_Base']
wheel_idx=[v.index for v in m.data.vertices if any(g.group==wi for g in v.groups)]
body_idx=[v.index for v in m.data.vertices if any(g.group==bi for g in v.groups)]
dw=max((em.vertices[i].co-m.data.vertices[i].co).length for i in wheel_idx)
db=max((em.vertices[i].co-m.data.vertices[i].co).length for i in body_idx)
check('wheel bone moves wheel verts',dw>0.1,f'{dw:.4f}')
check('wheel bone leaves body',db<1e-6,f'{db:.8f}')
ev.to_mesh_clear()
print('\n'.join(lines))
print('RESULT', 'ALL PASSED' if all(l.startswith('[PASS]') for l in lines) else 'FAILURES')
print('dims',tuple(round(x,4) for x in size),'bones',bones,'counts',counts)
