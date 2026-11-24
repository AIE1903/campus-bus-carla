"""从 route.json 生成 CARLA 地图需要的 OpenDRIVE (.xodr) 路网文件。

CARLA 的「自定义地图」要求两样东西：
    - 几何：.fbx（由 LG600_environment.glb 转）
    - 路网：.xodr（本脚本生成）

没有 .xodr，CARLA 只认得一堆静态网格：Traffic Manager 不会开车、
车辆自动驾驶没路可循、"目标在不在车道内"也没法判。

LG-600 是一条 600 m 直线，所以这一步比一般项目简单得多：
整条路就是一段 <geometry><line/>，车道宽度和数量写死即可。

用法：
    python scripts/make_xodr.py --route "D:\\projects\\godot-campus\\godot\\assets\\route.json"
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path


TEMPLATE_HEADER = """<?xml version="1.0" standalone="yes"?>
<OpenDRIVE>
    <header revMajor="1" revMinor="4" name="{name}" version="1"
            date="{date}" north="0" south="0" east="0" west="0">
        <geoReference><![CDATA[+proj=tmerc +lat_0=0 +lon_0=0 +k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs]]></geoReference>
    </header>
"""


def _lane_block(lane_id: int, width: float) -> str:
    return (
        f'                <lane id="{lane_id}" type="driving" level="false">\n'
        f'                    <width sOffset="0" a="{width:.3f}" b="0" c="0" d="0"/>\n'
        f"                </lane>\n"
    )


def build_xodr(
    name: str,
    length_m: float,
    lanes_per_side: int = 2,
    lane_width_m: float = 3.5,
) -> str:
    """生成一份「一条直路」的 OpenDRIVE。"""
    date = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    left = "".join(
        _lane_block(i, lane_width_m) for i in range(lanes_per_side, 0, -1)
    )
    right = "".join(
        _lane_block(-i, lane_width_m) for i in range(1, lanes_per_side + 1)
    )

    return (
        TEMPLATE_HEADER.format(name=name, date=date)
        + f'    <road name="{name}" length="{length_m:.3f}" id="1" junction="-1">\n'
        "        <link/>\n"
        '        <type s="0" type="town"/>\n'
        "        <planView>\n"
        f'            <geometry s="0" x="0" y="0" hdg="0" length="{length_m:.3f}">\n'
        "                <line/>\n"
        "            </geometry>\n"
        "        </planView>\n"
        "        <elevationProfile>\n"
        '            <elevation s="0" a="0" b="0" c="0" d="0"/>\n'
        "        </elevationProfile>\n"
        "        <lateralProfile/>\n"
        "        <lanes>\n"
        '            <laneSection s="0">\n'
        "                <left>\n" + left + "                </left>\n"
        "                <center>\n"
        '                    <lane id="0" type="none" level="false">\n'
        '                        <roadMark sOffset="0" type="solid" weight="standard"'
        ' color="standard" material="standard" width="0.12" laneChange="none"/>\n'
        "                    </lane>\n"
        "                </center>\n"
        "                <right>\n" + right + "                </right>\n"
        "            </laneSection>\n"
        "        </lanes>\n"
        "    </road>\n"
        "</OpenDRIVE>\n"
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="从 route.json 生成 OpenDRIVE")
    parser.add_argument(
        "--route",
        default=r"D:\projects\godot-campus\godot\assets\route.json",
        help="route.json 路径",
    )
    parser.add_argument("--out", default="maps/LG600.xodr")
    parser.add_argument("--lanes-per-side", type=int, default=2)
    parser.add_argument("--lane-width", type=float, default=3.5)
    args = parser.parse_args()

    route = json.loads(Path(args.route).read_text(encoding="utf-8"))
    name = str(route.get("route_id") or "LG600")
    length = float(route.get("polyline_length_m") or 600.0)

    points = route.get("points") or []
    if points:
        zs = [p["local_gltf_m"][2] for p in points]
        lateral_span = max(zs) - min(zs)
        print(f"路线点       : {len(points)} 个")
        print(f"几何长度     : {length:.2f} m")
        print(f"横向偏差     : {lateral_span:.4f} m  → "
              f"{'直线，用 <line/> 即可' if lateral_span < 0.5 else '有弯曲，需要多段 geometry'}")

    xodr = build_xodr(name, length, args.lanes_per_side, args.lane_width)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(xodr, encoding="utf-8")

    print(f"\n已写出       : {out.resolve()}")
    print(f"车道         : 左右各 {args.lanes_per_side} 条，宽 {args.lane_width} m")
    print(f"文件大小     : {out.stat().st_size} 字节")
    print("\n注意：xodr 用**米**、原点在路线起点、朝 +X；")
    print("      而 Unreal 用**厘米**、Z 轴朝上。导入时要按 CARLA 的约定做换算。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
