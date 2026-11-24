"""确认每条行车道是否都在地图里（左右各两条）。

    python scripts/check_lanes.py
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def main() -> int:
    import carla

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(60.0)
    carla_map = client.get_world().get_map()

    print("=== 按 y 偏移探测车道 ===")
    found = {}
    for y in (-6.0, -5.2, -3.5, -1.8, 0.0, 1.8, 3.5, 5.2, 6.0):
        wp = carla_map.get_waypoint(carla.Location(x=300.0, y=y, z=0.0),
                                     project_to_road=True)
        if wp is None:
            print(f"  y={y:+.1f} -> 无 waypoint")
            continue
        loc = wp.transform.location
        found[wp.lane_id] = (wp.lane_width, loc.y)
        print(f"  y={y:+.1f} -> lane={wp.lane_id:+d} 宽={wp.lane_width:.2f} "
              f"中心 y={loc.y:+.2f} 类型={wp.lane_type}")

    print(f"\n能探测到的车道 id: {sorted(found)}")

    print("\n=== 拓扑里出现的车道 id ===")
    ids = sorted({(s.road_id, s.section_id, s.lane_id) for s, _ in carla_map.get_topology()})
    for item in ids:
        print(f"  road={item[0]} section={item[1]} lane={item[2]:+d}")
    print(f"拓扑段数: {len(carla_map.get_topology())}")

    print("\n=== 结论 ===")
    print(f"  xodr 里的行车道: 4 条（+1 +2 -1 -2）")
    print(f"  实际能探测到    : {len(found)} 条 {sorted(found)}")
    print(f"  拓扑收录        : {len(ids)} 条")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
