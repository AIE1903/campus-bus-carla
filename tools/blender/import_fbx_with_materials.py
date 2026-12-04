import unreal, traceback
out=[]
def add(s): out.append(str(s))
try:
    task=unreal.AssetImportTask()
    task.set_editor_property('filename', r'C:\carla\CampusBus_AIE1903_cm2.fbx')
    task.set_editor_property('destination_path', '/Game/CampusBus')
    task.set_editor_property('destination_name', 'CampusBus_AIE1903')
    task.set_editor_property('replace_existing', True)
    task.set_editor_property('automated', True)
    task.set_editor_property('save', True)
    ui=unreal.FbxImportUI()
    ui.set_editor_property('import_mesh', True)
    ui.set_editor_property('import_as_skeletal', True)
    ui.set_editor_property('import_materials', True)
    ui.set_editor_property('import_textures', True)
    ui.set_editor_property('create_physics_asset', True)
    ui.set_editor_property('automated_import_should_detect_type', False)
    ui.set_editor_property('mesh_type_to_import', unreal.FBXImportType.FBXIT_SKELETAL_MESH)
    sm=ui.get_editor_property('skeletal_mesh_import_data')
    sm.set_editor_property('import_uniform_scale', 0.01)
    task.set_editor_property('options', ui)
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    add('IMPORTED %d objects' % len(task.get_editor_property('imported_object_paths')))
    ok=unreal.EditorAssetLibrary.save_directory('/Game/CampusBus', only_if_is_dirty=False, recursive=True)
    add('SAVE_DIR %s' % ok)
    m=unreal.load_object(None,'/Game/CampusBus/CampusBus_AIE1903.CampusBus_AIE1903_SM_MERGED_FbxScene_bus_C_0')
    if m:
        b=m.get_bounds(); add('BOUNDS ext=(%.2f,%.2f,%.2f)' % (b.box_extent.x,b.box_extent.y,b.box_extent.z))
        mats=m.get_editor_property('materials')
        add('SLOTS %d' % len(mats))
        missing=0
        for slot in mats:
            try: mi=slot.get_editor_property('material_interface')
            except Exception: mi=None
            if not mi: missing+=1
        add('EMPTY_SLOTS %d' % missing)
        if mats:
            try: add('FIRST %s' % mats[0].get_editor_property('material_interface').get_path_name())
            except Exception: pass
    assets=[str(a) for a in unreal.EditorAssetLibrary.list_assets('/Game/CampusBus', recursive=True)]
    add('ASSET_COUNT %d' % len(assets))
except Exception as e:
    add('FAIL %s' % e); add(traceback.format_exc())
open(r'C:\carla\tools\import_mats_out.txt','w',encoding='utf-8').write('\n'.join(out))
unreal.SystemLibrary.quit_editor()
