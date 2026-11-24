"""量一量 CARLA 蓝图库里最大的几辆车，用于挑「校巴替身」和定相机位置。

CARLA 0.9.16 的自带蓝图里**没有 bus**，最接近的是重型卡车。
这个脚本把候选车逐个生成、量包围盒、销毁，输出真实尺寸。

    python scripts/list_bus_blueprints.py
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

CANDIDATES = (
    "vehicle.mitsubishi.fusorosa",
    "vehicle.carlamotors.carlacola",
    "vehicle.carlamotors.firetruck",
    "vehicle.tesla.cybertruck",
    "vehicle.volkswagen.t2",
    "vehicle.mercedes.sprinter",
)


def main() -> int:
    import carla

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(60.0)
    world = client.get_world()
    bps = world.get_blueprint_library()

    # 清掉上一次残留
    for actor in world.get_actors().filter("vehicle.*"):
        try:
            actor.destroy()
        except RuntimeError:
            pass
    world.tick()

    spawn_points = world.get_map().get_spawn_points()
    print(f"出生点 {len(spawn_points)} 个\n")
    print(f"{'蓝图 id':<36} {'长m':>6} {'宽m':>6} {'高m':>6} {'bbox.loc.z':>10}")
    print("-" * 72)

    for index, bp_id in enumerate(CANDIDATES):
        try:
            bp = bps.find(bp_id)
        except Exception:
            print(f"{bp_id:<36} 不存在")
            continue
        try:
            point = spawn_points[index % len(spawn_points)]
            actor = world.spawn_actor(bp, point)
            bbox = actor.bounding_box
            print(f"{bp_id:<36} {bbox.extent.x*2:6.2f} {bbox.extent.y*2:6.2f} "
                  f"{bbox.extent.z*2:6.2f} {bbox.location.z:10.2f}")
            actor.destroy()
            world.tick()
        except Exception as exc:  # noqa: BLE001
            print(f"{bp_id:<36} 失败: {exc}")

    print("\n=== 蓝图库里所有含 bus 的 ===")
    hits = [bp.id for bp in bps.filter("vehicle.*") if "bus" in bp.id.lower()]
    print(hits if hits else "  （没有）")

    print("\n=== 蓝图库里最长的 8 辆车 ===")
    sized = []
    for bp in bps.filter("vehicle.*"):
        try:
            actor = world.spawn_actor(bp, spawn_points[0])
            bbox = actor.bounding_box
            sized.append((bbox.extent.x * 2, bbox.extent.y * 2, bbox.extent.z * 2, bp.id))
            actor.destroy()
            world.tick()
        except Exception:
            continue
    for length, width, height, bp_id in sorted(sized, reverse=True)[:8]:
        print(f"  {bp_id:<36} 长{length:6.2f} 宽{width:5.2f} 高{height:5.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
