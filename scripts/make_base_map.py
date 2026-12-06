"""生成一个"就在图上点几下"的编辑器：干净的底图 + 空白道路。

底图裁到校园带（y 880–1400），这样点的时候不用缩放到很小。
"""

import json
from pathlib import Path

from PIL import Image, ImageDraw

REVIEW = Path(r"D:\projects\campus-bus-carla\maps\review")
SRC = Path(r"D:\carla\campus_src\review\top_textured.png")
META = REVIEW / "view_meta.json"

meta = json.loads(META.read_text(encoding="utf-8"))
min_x, max_x = meta["min_x"], meta["max_x"]
min_y, max_y = meta["min_y"], meta["max_y"]
res_x, res_y = meta["res_x"], meta["res_y"]

# 裁到校园带
X0, X1 = -1900.0, 600.0
Y0, Y1 = 880.0, 1400.0


def w2p(x, y):
    return ((x - min_x) / (max_x - min_x) * res_x,
            (max_y - y) / (max_y - min_y) * res_y)


px0, py0 = w2p(X0, Y1)
px1, py1 = w2p(X1, Y0)
left, right = int(px0), int(px1)
top, bottom = int(py0), int(py1)

img = Image.open(SRC).convert("RGB").crop((left, top, right, bottom)).copy()
draw = ImageDraw.Draw(img)

# 100 m 网格 + 坐标标注，方便读坐标
gx = int(X0 // 100 * 100)
while gx <= X1:
    cx = (gx - X0) / (X1 - X0) * img.width
    draw.line([(cx, 0), (cx, img.height)], fill=(255, 80, 80), width=1)
    if gx % 200 == 0:
        draw.text((cx + 2, 2), f"{gx}", fill=(200, 0, 0))
    gx += 100
gy = int(Y0 // 100 * 100)
while gy <= Y1:
    cy = (Y1 - gy) / (Y1 - Y0) * img.height
    draw.line([(0, cy), (img.width, cy)], fill=(255, 80, 80), width=1)
    if gy % 100 == 0:
        draw.text((2, cy + 1), f"{gy}", fill=(200, 0, 0))
    gy += 100

out = REVIEW / "base_map.png"
img.save(out)
print(f"base map -> {out} ({img.width}x{img.height})")

crop_meta = {
    "min_x": X0, "max_x": X1, "min_y": Y0, "max_y": Y1,
    "res_x": img.width, "res_y": img.height,
    "pixel_map": "px = (x - min_x)/(max_x-min_x)*res_x ; py = (max_y - y)/(max_y-min_y)*res_y",
}
(REVIEW / "base_meta.json").write_text(json.dumps(crop_meta, indent=2), encoding="utf-8")
print("meta -> base_meta.json")
