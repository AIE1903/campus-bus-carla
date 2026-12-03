import bpy
import os
import sys

# 路径相对仓库根解析：tools/blender/ -> ../../assets/...
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
SRC = argv[0] if len(argv) > 0 else os.path.join(
    REPO, 'assets', 'vehicles', 'CampusBus_AIE1903', 'CampusBus_AIE1903.fbx')
OUT = argv[1] if len(argv) > 1 else '/tmp/CampusBus_AIE1903_cm2.fbx'

if not os.path.exists(SRC):
    raise SystemExit('源 FBX 不存在: %s' % SRC)
print('SRC', SRC, flush=True)
print('OUT', OUT, flush=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.fbx(filepath=SRC)
bpy.ops.object.select_all(action='SELECT')
bpy.ops.transform.resize(value=(100.0, 100.0, 100.0))
bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
mesh=[o for o in bpy.data.objects if o.type=='MESH'][0]
arm=[o for o in bpy.data.objects if o.type=='ARMATURE'][0]
print('DIMS', tuple(round(v,2) for v in mesh.dimensions), flush=True)
for b in arm.data.bones[:3]:
    print('BONE', b.name, tuple(round(v,2) for v in b.head_local), flush=True)
bpy.ops.object.select_all(action='SELECT')
bpy.ops.export_scene.fbx(
    filepath=OUT, use_selection=True, object_types={'ARMATURE','MESH'},
    apply_unit_scale=False, apply_scale_options='FBX_SCALE_NONE',
    axis_forward='-Z', axis_up='Y', add_leaf_bones=False,
    use_armature_deform_only=False, bake_anim=False, mesh_smooth_type='FACE',
)
print('EXPORTED', OUT, flush=True)
