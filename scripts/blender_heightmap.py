"""Layered top-down surface map: distinguishes ground, roads under structures, roofs.

Why layered: a single downward ray only sees the first surface. On this campus
some roads run under bridges / building overhangs, and at least one place has
two levels. A single-hit map would mark those roads as "building" and the user
would be told not to draw exactly where a road exists.

So for every grid cell we keep shooting down past each hit and record every
layer:
    layer[i] = z of the i-th surface from the top

From that we derive:
    top_z          topmost surface
    bottom_z       lowest surface (the actual ground)
    clearance      top_z - bottom_z (headroom under the top structure)
    kind:
        void       nothing hit
        ground     only one layer, low          -> open ground
        tunnel     two+ layers, lowest layer is low, clearance >= 4.5 m
                   -> a road UNDER something (drivable, this is the case the
                      single-hit version got wrong)
        low_clear  two+ layers but clearance < 4.5 m -> not drivable by a bus
        roof       one layer, high              -> building

Colour map (heightmap.png): green=ground, blue=tunnel, yellow=low clearance,
red=roof, white=void.

Run:
    blender --background undergarden.blend --python scripts/blender_heightmap.py
"""

import json
from pathlib import Path

import bpy
import numpy as np

ROOT = Path(r"D:\carla\campus_src")
REVIEW = ROOT / "review"
OUT_PNG = REVIEW / "heightmap.png"
OUT_JSON = REVIEW / "heightmap.json"

X0, X1 = -1900.0, 600.0
Y0, Y1 = 880.0, 1400.0
STEP = 10.0                      # 10 m grid: 250 x 53 = 13k cells
GROUND_MAX_Z = 18.0              # 低于此高度视为地面层
BUS_CLEARANCE = 4.5              # 校巴净空要求（车高 3.5 m + 余量）
RAY_TOP = 3000.0
MAX_LAYERS = 6
EPS = 0.35                       # 穿透上一层后继续下探的偏移

nx = int((X1 - X0) / STEP) + 1
ny = int((Y1 - Y0) / STEP) + 1
print(f"[hm2] grid {nx} x {ny} = {nx * ny} cells, step {STEP} m")

depsgraph = bpy.context.evaluated_depsgraph_get()
scene = bpy.context.scene

skip = {"TopViewRef"}
coll = bpy.data.collections.get("RoadCurves")
if coll:
    skip |= {o.name for o in coll.objects}


def layers_at(x: float, y: float) -> list[float]:
    """从高空往下连续打射线，返回所有命中面的 z（从高到低）。"""
    z = RAY_TOP
    out = []
    for _ in range(MAX_LAYERS):
        hit, loc, _n, _idx, obj, _m = scene.ray_cast(depsgraph, (x, y, z), (0.0, 0.0, -1.0))
        if not hit or obj is None or obj.name in skip or obj.type != "MESH":
            break
        out.append(float(loc.z))
        z = loc.z - EPS
        if z < -50:
            break
    return out


kinds = np.zeros((ny, nx), dtype=np.uint8)      # 0 void 1 ground 2 tunnel 3 low 4 roof
clr = np.full((ny, nx), np.nan, dtype=np.float32)

for j in range(ny):
    y = Y0 + j * STEP
    for i in range(nx):
        x = X0 + i * STEP
        zs = layers_at(x, y)
        if not zs:
            continue
        top, bottom = zs[0], zs[-1]
        clearance = top - bottom
        clr[j, i] = clearance
        if len(zs) == 1:
            kinds[j, i] = 1 if top <= GROUND_MAX_Z else 4
        else:
            if bottom <= GROUND_MAX_Z and clearance >= BUS_CLEARANCE:
                kinds[j, i] = 2          # 桥下/屋檐下的路
            elif bottom <= GROUND_MAX_Z:
                kinds[j, i] = 3          # 有地但净空不够
            else:
                kinds[j, i] = 4
    if j % 10 == 0:
        print(f"[hm2] row {j}/{ny}")

colors = {
    0: (255, 255, 255),   # void
    1: (60, 180, 75),     # ground
    2: (40, 110, 230),    # tunnel (road under structure)
    3: (240, 200, 40),    # low clearance
    4: (215, 60, 60),     # roof
}
img = np.ones((ny, nx, 4), dtype=np.uint8) * 255
for k, c in colors.items():
    img[kinds == k, :3] = c
img = np.flipud(img)

bl_img = bpy.data.images.new("heightmap", nx, ny, alpha=True)
bl_img.pixels = (img.astype(np.float32) / 255.0).ravel().tolist()
bl_img.filepath_raw = str(OUT_PNG)
bl_img.file_format = "PNG"
bl_img.save()

counts = {name: int((kinds == k).sum()) for k, name in
          [(0, "void"), (1, "ground"), (2, "tunnel"), (3, "low_clearance"), (4, "roof")]}
print(f"[hm2] counts: {counts}")

# 保存分层高度，后面可以直接用来定路线高程
payload = {
    "grid": {"x0": X0, "x1": X1, "y0": Y0, "y1": Y1, "step": STEP, "nx": nx, "ny": ny},
    "legend": {"0": "void", "1": "ground", "2": "tunnel", "3": "low_clearance", "4": "roof"},
    "counts": counts,
    "bus_clearance_m": BUS_CLEARANCE,
}
(OUT_JSON).write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
print(f"[hm2] -> {OUT_PNG}")
