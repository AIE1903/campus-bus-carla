"""检查一个 .glb 的结构和尺寸，判断它能不能直接拿来当仿真场景。

    python scripts/inspect_glb.py "D:\\projects\\godot-campus\\godot\\assets\\LG600_environment.glb"

只读文件头 + JSON chunk，不加载几何数据，所以很快。
输出：节点/网格/材质/贴图数量、三角面数、包围盒尺寸（米）。
"""

from __future__ import annotations

import json
import struct
import sys
from pathlib import Path

JSON_CHUNK = 0x4E4F534A
BIN_CHUNK = 0x004E4942


def parse_glb(path: Path):
    data = path.read_bytes()
    magic, version, length = struct.unpack_from("<4sII", data, 0)
    if magic != b"glTF":
        raise ValueError(f"不是 GLB 文件，magic={magic!r}")

    offset = 12
    gltf = None
    bin_size = 0
    while offset < length:
        chunk_len, chunk_type = struct.unpack_from("<II", data, offset)
        offset += 8
        payload = data[offset: offset + chunk_len]
        offset += chunk_len
        if chunk_type == JSON_CHUNK:
            gltf = json.loads(payload.decode("utf-8"))
        elif chunk_type == BIN_CHUNK:
            bin_size = chunk_len

    if gltf is None:
        raise ValueError("GLB 里没有 JSON chunk")
    return gltf, bin_size


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    path = Path(sys.argv[1])
    gltf, bin_size = parse_glb(path)

    asset = gltf.get("asset", {})
    print(f"文件           : {path.name}  ({path.stat().st_size / 1e6:.1f} MB)")
    print(f"生成器         : {asset.get('generator')}  glTF {asset.get('version')}")
    print(f"BIN chunk      : {bin_size / 1e6:.1f} MB")

    scenes = gltf.get("scenes", [])
    nodes = gltf.get("nodes", [])
    meshes = gltf.get("meshes", [])
    materials = gltf.get("materials", [])
    images = gltf.get("images", [])
    textures = gltf.get("textures", [])
    accessors = gltf.get("accessors", [])

    print(f"\n场景 {len(scenes)} / 节点 {len(nodes)} / 网格 {len(meshes)} / "
          f"材质 {len(materials)} / 贴图 {len(textures)} / 图片 {len(images)}")

    primitives = [(mi, pi, prim) for mi, m in enumerate(meshes)
                  for pi, prim in enumerate(m.get("primitives", []))]
    print(f"图元（draw call）: {len(primitives)}")

    # 三角面数
    tris = 0
    for _, _, prim in primitives:
        idx = prim.get("indices")
        if idx is not None and idx < len(accessors):
            tris += accessors[idx]["count"] // 3
        else:
            pos = prim.get("attributes", {}).get("POSITION")
            if pos is not None and pos < len(accessors):
                tris += accessors[pos]["count"] // 3
    print(f"三角面数        : {tris:,}")

    # 包围盒：把所有 POSITION accessor 的 min/max 合起来（忽略节点变换）
    lo = [float("inf")] * 3
    hi = [float("-inf")] * 3
    for _, _, prim in primitives:
        pos = prim.get("attributes", {}).get("POSITION")
        if pos is None or pos >= len(accessors):
            continue
        acc = accessors[pos]
        amin, amax = acc.get("min"), acc.get("max")
        if not amin or not amax:
            continue
        for k in range(3):
            lo[k] = min(lo[k], amin[k])
            hi[k] = max(hi[k], amax[k])

    if lo[0] != float("inf"):
        size = [hi[k] - lo[k] for k in range(3)]
        print("\n包围盒（原始顶点坐标，未应用节点变换）:")
        print(f"  X: {lo[0]:9.2f} .. {hi[0]:9.2f}   跨度 {size[0]:8.2f}")
        print(f"  Y: {lo[1]:9.2f} .. {hi[1]:9.2f}   跨度 {size[1]:8.2f}")
        print(f"  Z: {lo[2]:9.2f} .. {hi[2]:9.2f}   跨度 {size[2]:8.2f}")
        print(f"  最大边 {max(size):.2f}（路线数据说这条道 600 m，可对照）")

    # 节点变换里有没有缩放
    scales = [n.get("scale") for n in nodes if n.get("scale")]
    print(f"\n带缩放的节点    : {len(scales)}" + (f"  例: {scales[:3]}" if scales else ""))

    # 贴图大小
    views = gltf.get("bufferViews", [])
    total_img = 0
    for img in images:
        bv = img.get("bufferView")
        if bv is not None and bv < len(views):
            total_img += views[bv].get("byteLength", 0)
    print(f"贴图数据        : {total_img / 1e6:.1f} MB"
          f"  平均 {total_img / max(len(images), 1) / 1e6:.2f} MB/张")

    # 根节点里的网格
    root_nodes = scenes[0].get("nodes", []) if scenes else []
    print(f"场景根节点数    : {len(root_nodes)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
