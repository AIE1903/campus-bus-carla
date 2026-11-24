"""在 Blender 里把 glb 转成 fbx —— CARLA 自定义地图要求的几何格式。

必须用 Blender 跑：
    blender --background --factory-startup --python scripts/glb_to_fbx.py -- <in.glb> <out.fbx>

三个关键点（都是踩过坑才确定的）：

1. **单位别乘 100**
   glTF 已经是米。CARLA 导入时 `bConvertSceneUnit=1` 会自己做米→厘米，
   导出时再乘 100 就大了一百倍（实测原点跑到 578 万 cm，整场景 58 km）。

2. **贴图必须解包到磁盘**
   glb 里的贴图是内嵌的，Blender 载入后处于「打包」状态，`embed_textures=True`
   导出的 FBX 里存的是 Blender 会话内的绝对路径，UE 端全是
   "Unable to find Texture file"。改成先存 PNG 到 `<输出目录>/textures/`，
   再 `path_mode='COPY'` 导出，UE 才能顺着相对路径找到。

3. **朝向**：glTF 是 Y-up，UE 是 Z-up，由 axis_forward/-Z、axis_up/Y 处理。
"""

import os
import sys

import bpy


def main() -> int:
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    if len(argv) < 2:
        print("用法: ... --python glb_to_fbx.py -- <输入.glb> <输出.fbx>")
        return 2
    src, dst = argv[0], argv[1]
    dst_dir = os.path.dirname(os.path.abspath(dst))
    os.makedirs(dst_dir, exist_ok=True)

    bpy.ops.wm.read_factory_settings(use_empty=True)

    print(f"[1/4] 导入 {src}")
    bpy.ops.import_scene.gltf(filepath=src)

    meshes = [o for o in bpy.context.scene.objects if o.type == "MESH"]
    print(f"      网格 {len(meshes)} 个")

    print("[2/4] 解包贴图到磁盘")
    tex_dir = os.path.join(dst_dir, "textures")
    os.makedirs(tex_dir, exist_ok=True)
    saved = 0
    for index, image in enumerate(bpy.data.images):
        try:
            name = image.name.replace("/", "_").replace("\\", "_")
            if not os.path.splitext(name)[1]:
                name += ".png"
            target = os.path.join(tex_dir, name)
            image.filepath_raw = target
            image.file_format = "PNG"
            image.save()
            saved += 1
        except Exception as exc:  # noqa: BLE001
            print(f"      跳过 {image.name}: {exc}")
    existing = os.listdir(tex_dir) if os.path.isdir(tex_dir) else []
    print(f"      保存 {saved} 张，目录内实际 {len(existing)} 个文件")

    print("[3/4] 导出 FBX（单位=米，贴图相对路径）")
    bpy.ops.export_scene.fbx(
        filepath=dst,
        use_selection=False,
        apply_scale_options="FBX_SCALE_ALL",
        global_scale=1.0,
        axis_forward="-Z",
        axis_up="Y",
        object_types={"MESH", "EMPTY"},
        embed_textures=False,
        path_mode="COPY",
        bake_space_transform=True,
        use_mesh_modifiers=True,
    )

    print("[4/4] 完成")
    print(f"      输出: {dst} ({os.path.getsize(dst) / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
