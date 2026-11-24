"""检查一张 CARLA 地图的「路网」是否完整。

CARLA 里的「路网」是四样东西，缺一样都会出问题：

    1. OpenDRIVE (.xodr)  道路几何与车道拓扑，`map.to_opendrive()` 能读出来
    2. Waypoint / 拓扑    `map.get_topology()` 给出的车道段连接关系
    3. TM 寻路二进制      `TM/<map>.bin`，Traffic Manager 用它做路径规划
    4. 出生点             `map.get_spawn_points()`，没有就无法生成车辆

另外还要验**几何与路网是否对齐**：车按 waypoint 放下去，应该正好贴在
路面网格上，而不是浮在空中或陷进地里。

    python scripts/check_road_network.py
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def main() -> int:
    import carla

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(60.0)
    world = client.get_world()
    carla_map = world.get_map()

    print(f"地图名            : {carla_map.name}")

    # ---- 1. OpenDRIVE ----
    xodr = carla_map.to_opendrive()
    print(f"[1] OpenDRIVE     : {len(xodr)} 字节  "
          f"{'OK' if len(xodr) > 500 else '!! 太小，路网可能是空的'}")
    print(f"    含 <road> 数  : {xodr.count('<road ')}")
    print(f"    含 <lane> 数  : {xodr.count('<lane ')}")

    # ---- 2. 车道拓扑 ----
    topology = carla_map.get_topology()
    print(f"[2] 车道拓扑      : {len(topology)} 段  "
          f"{'OK' if topology else '!! 为空'}")
    for start, end in topology[:4]:
        print(f"    road={start.road_id} section={start.section_id} "
              f"lane={start.lane_id:+d}  宽={start.lane_width:.2f} m  "
              f"起点=({start.transform.location.x:.0f}, {start.transform.location.y:.0f})  "
              f"连接→ road={end.road_id} lane={end.lane_id:+d}")

    # ---- 3. 出生点 ----
    spawn_points = carla_map.get_spawn_points()
    print(f"[3] 出生点        : {len(spawn_points)} 个  "
          f"{'OK' if spawn_points else '!! 没有出生点'}")
    for point in spawn_points[:4]:
        print(f"    ({point.location.x:.1f}, {point.location.y:.1f}, "
              f"{point.location.z:.1f})  yaw={point.rotation.yaw:.1f}")

    # ---- 4. TM 二进制 ----
    tm_candidates = [
        Path(r"D:\carla\Unreal\CarlaUE4\Content\map_package\Maps\LG600\TM\LG600.bin"),
    ]
    print("[4] TM 寻路二进制")
    for path in tm_candidates:
        print(f"    {path} : {'OK ' + str(path.stat().st_size) + ' 字节' if path.exists() else '!! 不存在'}")

    # ---- 5. 沿线采样：路网是否覆盖整条路 ----
    print("[5] 沿 X 轴采样（每 100 m 取一个 waypoint）")
    ok = 0
    for x in range(0, 601, 100):
        wp = carla_map.get_waypoint(carla.Location(x=float(x), y=0.0, z=0.0),
                                    project_to_road=True)
        if wp is None:
            print(f"    x={x:>4} : !! 找不到 waypoint")
            continue
        loc = wp.transform.location
        ok += 1
        print(f"    x={x:>4} : road={wp.road_id} lane={wp.lane_id:+d} "
              f"宽={wp.lane_width:.2f}  "
              f"映射到 ({loc.x:.1f}, {loc.y:.1f})  "
              f"路口={wp.is_junction}")
    print(f"    覆盖 {ok}/7 个采样点")

    # ---- 6. 几何与路网对齐：把车放到 waypoint 上，看它落在哪 ----
    print("[6] 几何对齐检查（车放到 waypoint 上，静置 20 帧后看高度）")
    bps = world.get_blueprint_library()
    vehicle_bp = bps.filter("vehicle.*")[0]
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)
    spawned = []
    try:
        for x in (100.0, 300.0, 500.0):
            wp = carla_map.get_waypoint(carla.Location(x=x, y=0.0, z=0.0), project_to_road=True)
            if wp is None:
                continue
            car = world.spawn_actor(vehicle_bp, wp.transform)
            spawned.append((x, car))
            for _ in range(20):
                world.tick()
            loc = car.get_transform().location
            dz = loc.z - wp.transform.location.z
            print(f"    x={x:>4}: waypoint z={wp.transform.location.z:+.2f}  "
                  f"车实际 z={loc.z:+.2f}  偏差 {dz:+.2f} m  "
                  f"{'贴地' if abs(dz) < 1.0 else '!! 悬空或陷入'}")
    finally:
        for _, car in spawned:
            car.destroy()
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)

    print("\n结论：以上四项都 OK 且对齐偏差 < 1 m，说明路网完整、几何可用。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
