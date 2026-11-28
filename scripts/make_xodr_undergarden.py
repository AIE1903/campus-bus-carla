"""用 undergarden 的 path 标记点生成 OpenDRIVE。

为什么不用一条瞎拍的直道：
    这 16 个 `path_*` 是 Unity 场景里的路径标记，位置就是校园主轴的走线
    （x 从 -1790 到 -30，y 约 1050–1100），还带高程（z 从 0.9 到 13.2 m）。
    照着它们生成，路网至少落在真实道路上，而不是穿楼。

输出两条路：
    1 主干道：沿主轴的 13 个点（y > 1000）
    2 支路  ：向南的 3 个点（y < 1010），从主干道接出去

用法：
    python scripts/make_xodr_undergarden.py
"""

from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PATHS_JSON = Path(r"D:\carla\campus_src\undergarden_paths.json")
OUT = ROOT / "maps" / "undergarden.xodr"

LANES_PER_SIDE = 2
LANE_WIDTH = 3.5


def lane_block(side: int, count: int) -> str:
    """生成一侧的车道。side='right' 用负 id，'left' 用正 id。"""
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


def build_road(road_id: int, points: list[tuple[float, float, float]]) -> str:
    """把一串 (x, y, z) 点连成一条 road（每段一个 line geometry + 线性高程）。"""
    segments = []
    elevations = []
    s = 0.0
    for i in range(len(points) - 1):
        x1, y1, z1 = points[i]
        x2, y2, z2 = points[i + 1]
        dx, dy = x2 - x1, y2 - y1
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-3:
            continue
        hdg = math.atan2(dy, dx)
        segments.append(
            f'      <geometry s="{s:.3f}" x="{x1:.3f}" y="{y1:.3f}" '
            f'hdg="{hdg:.6f}" length="{seg_len:.3f}">\n'
            f'        <line/>\n'
            f'      </geometry>\n'
        )
        slope = (z2 - z1) / seg_len
        elevations.append(
            f'      <elevation s="{s:.3f}" a="{z1:.3f}" b="{slope:.6f}" c="0.0" d="0.0"/>\n'
        )
        s += seg_len

    total = s
    return (
        f'  <road name="undergarden_{road_id}" length="{total:.3f}" id="{road_id}" junction="-1">\n'
        f'    <link/>\n'
        f'    <type s="0.000" type="town"/>\n'
        f'    <planView>\n' + "".join(segments) + f'    </planView>\n'
        f'    <elevationProfile>\n' + "".join(elevations) + f'    </elevationProfile>\n'
        f'    <lateralProfile/>\n'
        f'    <lanes>\n'
        f'      <laneSection s="0.000">\n'
        f'        <left>\n' + lane_block("left", LANES_PER_SIDE) + f'        </left>\n'
        f'        <center>\n'
        f'          <lane id="0" type="none" level="false">\n'
        f'            <roadMark sOffset="0.0" type="solid" weight="standard" '
        f'color="standard" width="0.20" laneChange="none"/>\n'
        f'          </lane>\n'
        f'        </center>\n'
        f'        <right>\n' + lane_block("right", LANES_PER_SIDE) + f'        </right>\n'
        f'      </laneSection>\n'
        f'    </lanes>\n'
        f'  </road>\n'
    )


def main() -> int:
    data = json.loads(PATHS_JSON.read_text(encoding="utf-8"))
    pts = [(p["name"], p["start"][0], p["start"][1], p["z"]) for p in data]
    print(f"标记点: {len(pts)}")

    # 优先用「按标记点实测」的地面高度（marker_heights.json），
    # 它比 path 标记点自带的 z 准得多——标记点的 z 不在地面上。
    heights_path = Path(r"D:\carla\campus_src\marker_heights.json")
    legacy_path = Path(r"D:\carla\campus_src\ground_heights.json")
    if heights_path.is_file():
        by_name = {h["name"]: h["ground_z"] for h in json.loads(heights_path.read_text(encoding="utf-8"))
                   if h.get("ground_z") is not None}
        fixed = []
        for name, x, y, z0 in pts:
            z = by_name.get(name, z0)
            fixed.append((name, x, y, z))
            print(f"  {name}: z {z0:.2f} -> {z:.2f}")
        pts = fixed
    else:
        print("未找到 marker_heights.json，沿用标记点的 z（高度会偏）")

    # build_road 吃的是 (x, y, z) 三元组，这里把 name 去掉
    xy_z = [(x, y, z) for _name, x, y, z in pts]
    main_pts = sorted([p for p in xy_z if p[1] > 1000], key=lambda p: p[0])
    south_pts = sorted([p for p in xy_z if p[1] <= 1010], key=lambda p: p[0])
    print(f"主干道点: {len(main_pts)}   支路点: {len(south_pts)}")

    roads = build_road(1, main_pts)
    if len(south_pts) >= 2:
        roads += build_road(2, south_pts)

    xodr = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<OpenDRIVE>\n'
        '  <header revMajor="1" revMinor="4" name="undergarden" version="1.0" '
        'date="2026-11-27" north="0" south="0" east="0" west="0">\n'
        '    <vendor vendorName="AIE1903"/>\n'
        '  </header>\n'
        + roads
        + '</OpenDRIVE>\n'
    )
    OUT.write_text(xodr, encoding="utf-8")
    print(f"已写出 {OUT}（{len(xodr)} 字节）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
