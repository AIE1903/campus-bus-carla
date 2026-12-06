"""Build the CampusBus vehicle in the CARLA 0.9.16 Unreal Editor."""

import sys
from pathlib import Path

import unreal


DESTINATION = "/Game/Carla/Static/Bus/CampusBus_AIE1903"
NAME = "SK_CampusBus_AIE1903"
BLUEPRINT = f"{DESTINATION}/BP_CampusBus_AIE1903"
FACTORY = "/Game/Carla/Blueprints/Vehicles/VehicleFactory"
TEMPLATE_FOLDER = "/Game/Carla/Blueprints/Vehicles/Mustang"
WHEEL_BONES = ("Wheel_Front_Left", "Wheel_Front_Right", "Wheel_Rear_Left", "Wheel_Rear_Right")


def require(value, description):
    if value is None or value is False:
        raise RuntimeError(description)
    return value


def import_mesh(fbx_path):
    target = f"{DESTINATION}/{NAME}"
    registry = unreal.AssetRegistryHelpers.get_asset_registry()
    registry.scan_paths_synchronous([DESTINATION], True)
    for record in registry.get_assets_by_package_name(target):
        mesh = record.get_asset()
        if isinstance(mesh, unreal.SkeletalMesh):
            return mesh
    options = unreal.FbxImportUI()
    options.set_editor_property("automated_import_should_detect_type", False)
    options.set_editor_property("mesh_type_to_import", unreal.FBXImportType.FBXIT_SKELETAL_MESH)
    options.set_editor_property("import_as_skeletal", True)
    options.set_editor_property("import_mesh", True)
    options.set_editor_property("import_animations", False)
    options.set_editor_property("import_materials", True)
    options.set_editor_property("import_textures", False)
    options.set_editor_property("create_physics_asset", False)
    mesh_options = options.get_editor_property("skeletal_mesh_import_data")
    mesh_options.set_editor_property("normal_import_method", unreal.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS)

    task = unreal.AssetImportTask()
    task.set_editor_property("filename", str(fbx_path))
    task.set_editor_property("destination_path", DESTINATION)
    task.set_editor_property("automated", True)
    task.set_editor_property("save", True)
    task.set_editor_property("options", options)
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    imported = task.get_editor_property("imported_object_paths")
    meshes = [obj for obj in map(unreal.load_asset, imported) if isinstance(obj, unreal.SkeletalMesh)]
    if len(meshes) != 1:
        raise RuntimeError(f"Expected one skeletal mesh. Imported {imported}")
    mesh = meshes[0]
    if mesh.get_path_name().split(".")[0] != target:
        require(unreal.EditorAssetLibrary.rename_asset(mesh.get_path_name(), target), "Could not name bus mesh")
    require(unreal.EditorAssetLibrary.save_directory(DESTINATION, False, True), "Could not save FBX assets")
    return mesh


def assemble_vehicle(mesh):
    authoring = unreal.VehicleAuthoringLibrary
    anim_path = f"{DESTINATION}/ABP_CampusBus_AIE1903"
    anim = unreal.load_asset(anim_path) if unreal.EditorAssetLibrary.does_asset_exist(anim_path) else None
    if anim is None:
        template_anim = "/Game/Carla/Static/Car/4Wheeled/Mustang/BP_Mustang66_Animation"
        anim = require(unreal.EditorAssetLibrary.duplicate_asset(template_anim, anim_path),
                       "Could not duplicate animation blueprint")
        # The donor anim graph is driven by PhysX wheel poses. Retargeting via
        # the editor's interactive tool opens a Content Browser tab.
        anim.set_editor_property("target_skeleton", mesh.get_editor_property("skeleton"))
        require(authoring.compile_and_save_blueprint(anim), "Could not compile bus animation blueprint")
    require(authoring.setup_vehicle_physics_asset(mesh, None, 54.4), "Could not configure bus Physics Asset")

    wheels = []
    for index, (name, donor) in enumerate(zip(("FL", "FR", "RL", "RR"), ("FLW", "FRW", "RW", "RRW"))):
        wheel_path = f"{DESTINATION}/BP_CampusBus_Wheel_{name}"
        if not unreal.EditorAssetLibrary.does_asset_exist(wheel_path):
            require(unreal.EditorAssetLibrary.duplicate_asset(f"{TEMPLATE_FOLDER}/BP_Mustang_{donor}", wheel_path),
                    f"Could not duplicate {name} wheel blueprint")
        wheel_class = require(unreal.EditorAssetLibrary.load_blueprint_class(wheel_path), f"Missing {name} wheel class")
        front = index < 2
        require(authoring.configure_wheel(wheel_class, 54.4, 31.0, 50.0, 33.0 if front else 0.0, not front, None),
                f"Could not configure {name} wheel")
        wheels.append(wheel_class)

    if not unreal.EditorAssetLibrary.does_asset_exist(BLUEPRINT):
        template = unreal.load_asset(f"{TEMPLATE_FOLDER}/BP_Mustang66")
        require(authoring.create_vehicle_blueprint(
            "BP_CampusBus_AIE1903", DESTINATION, template, mesh, anim, None, wheels, list(WHEEL_BONES)
        ), "Could not create bus blueprint")
    vehicle_class = require(unreal.EditorAssetLibrary.load_blueprint_class(BLUEPRINT), "Missing bus blueprint class")
    bus = unreal.get_default_object(vehicle_class)
    component = bus.get_editor_property("mesh")
    component.set_editor_property("skeletal_mesh", mesh)
    component.set_editor_property("override_materials", [])
    component.set_editor_property("physics_asset_override", None)
    movement = bus.get_editor_property("vehicle_movement")
    movement.set_editor_property("mass", 12500.0)
    require(unreal.EditorAssetLibrary.save_asset(BLUEPRINT, False), "Could not save bus blueprint")
    return vehicle_class


def register_vehicle(vehicle_class):
    factory_class = unreal.EditorAssetLibrary.load_blueprint_class(FACTORY)
    factory = unreal.get_default_object(factory_class)
    entries = list(factory.get_editor_property("vehicles"))
    entry = unreal.VehicleParameters()
    entry.make = "aie1903"
    entry.model = "campusbus"
    entry.class_ = vehicle_class
    entry.base_type = "bus"
    entry.generation = 2
    entry.number_of_wheels = 4
    entry.has_lights = False
    entry.has_dynamic_doors = False
    entries = [record for record in entries if (record.make, record.model) != (entry.make, entry.model)]
    entries.append(entry)
    factory.set_editor_property("vehicles", entries)
    require(unreal.EditorAssetLibrary.save_asset(FACTORY, False), "Could not save vehicle factory")
    unreal.log("CAMPUSBUS REGISTERED vehicle.aie1903.campusbus")


if __name__ == "__main__":
    mesh = import_mesh(Path(sys.argv[1]))
    bounds = mesh.get_imported_bounds().box_extent
    if abs(bounds.x - 600.0) > 2 or abs(bounds.y - 157.4) > 2 or abs(bounds.z - 179.4) > 2:
        raise RuntimeError(f"Unexpected bus size or orientation. Half extents in cm: {bounds}")
    unreal.log(f"CAMPUSBUS IMPORTED {mesh.get_path_name()}")
    if "--mesh-only" not in sys.argv:
        bus = assemble_vehicle(mesh)
        unreal.log(f"CAMPUSBUS ASSEMBLED {bus.get_path_name()}")
        if "--register" in sys.argv:
            register_vehicle(bus)
