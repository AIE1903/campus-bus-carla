"""Prepare an Unreal-compatible copy of the rigged bus FBX using Blender."""

import sys
from pathlib import Path

import bpy


destination = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
source = Path(__file__).with_name("CampusBus_AIE1903.fbx")
if destination == source.resolve():
    raise ValueError("Choose a separate output file for the Unreal import")

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.fbx(filepath=str(source))
armature, = [obj for obj in bpy.context.scene.objects if obj.type == "ARMATURE"]
mesh, = [obj for obj in bpy.context.scene.objects if obj.type == "MESH"]
# UE4 drops this exact Blender wrapper name instead of adding a sixth bone.
armature.name = "Armature"
mesh.name = "SK_CampusBus_AIE1903"
# The FBX conversion flips Blender Y. PhysX expects the left wheels at -Y.
for axle in ("Front", "Rear"):
    left, right = (f"Wheel_{axle}_{side}" for side in ("Left", "Right"))
    temporary = f"Wheel_{axle}_Temporary"
    for before, after in ((left, temporary), (right, left), (temporary, right)):
        armature.data.bones[before].name = after
        # Blender can rename the matching group automatically.
        if before in mesh.vertex_groups and after not in mesh.vertex_groups:
            mesh.vertex_groups[before].name = after
bpy.ops.export_scene.fbx(
    filepath=str(destination),
    object_types={"ARMATURE", "MESH"},
    axis_forward="-Z",
    axis_up="Y",
    add_leaf_bones=False,
    bake_anim=False,
)
