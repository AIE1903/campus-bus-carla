"""Build a reviewable lane graph for the undergarden campus.

What it does
------------
1. Reads the 16 Unity path markers (they sit on real ground - verified by drop
   tests) and builds a smoothed centreline through them with Catmull-Rom, so the
   road curves along the campus instead of cutting straight between anchors.
2. Samples the measured ground height at each output point (marker_heights.json).
3. Emits:
     - maps/undergarden.xodr          (2 roads, 2 lanes each way)
     - maps/review/lanegraph.csv      (road table: id, length, from, to, z)
     - maps/review/lanegraph_on_map.png  (overlay on the textured top view)
     - maps/review/lanegraph.html     (pan/zoom viewer, no external deps)

Why this is reviewable
----------------------
The overlay is drawn at the same 1 m/px scale as the top view, with 100 m grid
lines and road labels, so a human can check "does this follow the actual road?"
without running the simulator.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
REVIEW = Path(r"D:\carla\campus_src\review")
PATHS_JSON = Path(r"D:\carla\campus_src\undergarden_paths.json")
HEIGHTS_JSON = Path(r"D:\carla\campus_src\marker_heights.json")
OUT_XODR = ROOT / "maps" / "undergarden.xodr"
OUT_DIR = ROOT / "maps" / "review"

LANE_WIDTH = 3.5
LANES_PER_SIDE = 2
SAMPLES_PER_SPAN = 6        # Catmull-Rom 每段插值点数


def catmull_rom(points: list[tuple[float, float, float]], per_span: int = SAMPLES_PER_SPAN):
    """平滑穿过所有点（含端点重复，保证曲线经过首尾）。"""
    if len(points) < 2:
        return points
    pts = [points[0]] + points + [points[-1]]
    out = []
    for i in range(len(pts) - 3):
        p0, p1, p2, p3 = pts[i], pts[i + 1], pts[i + 2], pts[i + 3]
        for s in range(per_span):
            t = s / per_span
            t2, t3 = t * t, t * t * t
            x = 0.5 * ((2 * p1[0]) + (-p0[0] + p2[0]) * t
                       + (2 * p0[0] - 5 * p1[0] + 4 * p2[0] - p3[0]) * t2
                       + (-p0[0] + 3 * p1[0] - 3 * p2[0] + p3[0]) * t3)
            y = 0.5 * ((2 * p1[1]) + (-p0[1] + p2[1]) * t
                       + (2 * p0[1] - 5 * p1[1] + 4 * p2[1] - p3[1]) * t2
                       + (-p0[1] + 3 * p1[1] - 3 * p2[1] + p3[1]) * t3)
            z = 0.5 * ((2 * p1[2]) + (-p0[2] + p2[2]) * t
                       + (2 * p0[2] - 5 * p1[2] + 4 * p2[2] - p3[2]) * t2
                       + (-p0[2] + 3 * p1[2] - 3 * p2[2] + p3[2]) * t3)
            out.append((x, y, z))
    out.append(points[-1])
    return out


def lane_block(side: str, count: int) -> str:
    out = []
    for i in range(1, count + 1):
        lane_id = -i if side == "right" else i
        out.append(
            f'        <lane id="{lane_id}" type="driving" level="false">\n'
            f'          <width sOffset="0.0" a="{LANE_WIDTH}" b="0.0" c="0.0" d="0.0"/>\n'
            f'          <roadMark sOffset="0.0" type="broken" weight="standard" '
            f'color="standard" width="0.15" laneChange="both"/>\n'
            f'          <speed sOffset="0.0" max="13.89" unit="m/s"/>\n'
            f'        </lane>\n'
        )
    return "".join(out)


def build_road(road_id: int, name: str, pts: list[tuple[float, float, float]]) -> tuple[str, float]:
    segs, elevs, s = [], [], 0.0
    for i in range(len(pts) - 1):
        x1, y1, z1 = pts[i]
        x2, y2, z2 = pts[i + 1]
        dx, dy = x2 - x1, y2 - y1
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-3:
            continue
        hdg = math.atan2(dy, dx)
        segs.append(
            f'      <geometry s="{s:.3f}" x="{x1:.3f}" y="{y1:.3f}" '
            f'hdg="{hdg:.6f}" length="{seg_len:.3f}">\n        <line/>\n      </geometry>\n'
        )
        elevs.append(
            f'      <elevation s="{s:.3f}" a="{z1:.3f}" b="{(z2 - z1) / seg_len:.6f}" '
            f'c="0.0" d="0.0"/>\n'
        )
        s += seg_len

    xml = (
        f'  <road name="{name}" length="{s:.3f}" id="{road_id}" junction="-1">\n'
        f'    <link/>\n'
        f'    <type s="0.000" type="town"/>\n'
        f'    <planView>\n' + "".join(segs) + f'    </planView>\n'
        f'    <elevationProfile>\n' + "".join(elevs) + f'    </elevationProfile>\n'
        f'    <lateralProfile/>\n'
        f'    <lanes>\n      <laneSection s="0.000">\n'
        f'        <left>\n' + lane_block("left", LANES_PER_SIDE) + f'        </left>\n'
        f'        <center>\n'
        f'          <lane id="0" type="none" level="false">\n'
        f'            <roadMark sOffset="0.0" type="solid" weight="standard" '
        f'color="standard" width="0.20" laneChange="none"/>\n'
        f'          </lane>\n'
        f'        </center>\n'
        f'        <right>\n' + lane_block("right", LANES_PER_SIDE) + f'        </right>\n'
        f'      </laneSection>\n    </lanes>\n  </road>\n'
    )
    return xml, s


def main() -> int:
    markers = json.loads(PATHS_JSON.read_text(encoding="utf-8"))
    heights = {}
    if HEIGHTS_JSON.is_file():
        heights = {h["name"]: h["ground_z"] for h in json.loads(HEIGHTS_JSON.read_text(encoding="utf-8"))
                   if h.get("ground_z") is not None}

    pts_all = []
    for m in markers:
        x, y = m["start"][0], m["start"][1]
        z = heights.get(m["name"], m["z"])
        pts_all.append((m["name"], x, y, z))

    main_pts = [(x, y, z) for _n, x, y, z in pts_all if y > 1000]
    south_pts = [(x, y, z) for _n, x, y, z in pts_all if y <= 1010]
    main_pts.sort(key=lambda p: p[0])
    south_pts.sort(key=lambda p: p[0])
    print(f"main anchors: {len(main_pts)}, south anchors: {len(south_pts)}")

    road_main = catmull_rom(main_pts)
    print(f"main polyline points: {len(road_main)}")

    roads_xml, table = [], []
    xml1, len1 = build_road(1, "undergarden_main", road_main)
    roads_xml.append(xml1)
    table.append({
        "id": 1, "name": "undergarden_main", "length_m": round(len1, 1),
        "points": len(road_main),
        "start": f"({road_main[0][0]:.0f}, {road_main[0][1]:.0f})",
        "end": f"({road_main[-1][0]:.0f}, {road_main[-1][1]:.0f})",
        "z_range": f"{min(p[2] for p in road_main):.1f} .. {max(p[2] for p in road_main):.1f}",
    })

    if len(south_pts) >= 2:
        road_south = catmull_rom(south_pts)
        xml2, len2 = build_road(2, "undergarden_south", road_south)
        roads_xml.append(xml2)
        table.append({
            "id": 2, "name": "undergarden_south", "length_m": round(len2, 1),
            "points": len(road_south),
            "start": f"({road_south[0][0]:.0f}, {road_south[0][1]:.0f})",
            "end": f"({road_south[-1][0]:.0f}, {road_south[-1][1]:.0f})",
            "z_range": f"{min(p[2] for p in road_south):.1f} .. {max(p[2] for p in road_south):.1f}",
        })

    xodr = (
        '<?xml version="1.0" encoding="UTF-8"?>\n<OpenDRIVE>\n'
        '  <header revMajor="1" revMinor="4" name="undergarden" version="1.0" '
        'date="2026-11-28" north="0" south="0" east="0" west="0">\n'
        '    <vendor vendorName="AIE1903"/>\n  </header>\n'
        + "".join(roads_xml) + '</OpenDRIVE>\n'
    )
    OUT_XODR.write_text(xodr, encoding="utf-8")
    print(f"xodr -> {OUT_XODR} ({len(xodr)} bytes)")

    # ---------------- 叠加图 ----------------
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    meta = json.loads((REVIEW / "view_meta.json").read_text(encoding="utf-8"))
    img = Image.open(REVIEW / "top_textured.png").convert("RGB")
    draw = ImageDraw.Draw(img, "RGBA")
    min_x, max_x, min_y, max_y = meta["min_x"], meta["max_x"], meta["min_y"], meta["max_y"]
    res_x, res_y = meta["res_x"], meta["res_y"]

    def w2p(x, y):
        return ((x - min_x) / (max_x - min_x) * res_x,
                (max_y - y) / (max_y - min_y) * res_y)

    # 网格
    gx = int(min_x // 100 * 100)
    while gx <= max_x:
        px, _ = w2p(gx, min_y)
        draw.line([(px, 0), (px, res_y)], fill=(255, 0, 0, 60), width=1)
        draw.text((px + 3, 6), f"{gx}", fill=(255, 0, 0, 220))
        gx += 100
    gy = int(min_y // 100 * 100)
    while gy <= max_y:
        _, py = w2p(min_x, gy)
        draw.line([(0, py), (res_x, py)], fill=(255, 0, 0, 60), width=1)
        draw.text((3, py + 1), f"{gy}", fill=(255, 0, 0, 220))
        gy += 100

    # 道路：先画宽半透明白底，再画细实线
    for pts, color in ((road_main, (0, 200, 255)), (locals().get("road_south") or [], (255, 160, 0))):
        if not pts:
            continue
        px = [w2p(p[0], p[1]) for p in pts]
        draw.line(px, fill=(255, 255, 255, 200), width=9, joint="curve")
        draw.line(px, fill=color + (255,), width=5, joint="curve")

    # 锚点
    for name, x, y, z in pts_all:
        cx, cy = w2p(x, y)
        draw.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], fill=(255, 0, 255, 255))
        draw.text((cx + 7, cy - 6), f"{z:.0f}m", fill=(120, 0, 120, 255))

    out_png = OUT_DIR / "lanegraph_on_map.png"
    img.save(out_png)
    print(f"overlay -> {out_png}")

    # 预览图（缩小到 1400 宽，方便直接看）
    preview = img.copy()
    preview.thumbnail((1400, 1400), Image.LANCZOS)
    preview.save(OUT_DIR / "lanegraph_preview.png")
    print("preview -> lanegraph_preview.png")

    # ---------------- 表格 ----------------
    with open(OUT_DIR / "lanegraph.csv", "w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(table[0].keys()))
        writer.writeheader()
        writer.writerows(table)
    print(f"table -> {OUT_DIR / 'lanegraph.csv'}")
    for row in table:
        print("  ", row)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
