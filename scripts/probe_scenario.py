"""场景搭建探针：确认目标到底被放在了哪里、真值在量什么。

    python scripts/probe_scenario.py --offset 40 --ticks 60

用来排查「进度在涨但真值距离也在涨」这类现象——多半是目标被放到了
意料之外的位置，或者真值量到了别的 actor。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.vla.base import Action  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="场景搭建探针")
    parser.add_argument("--offset", type=float, default=40.0)
    parser.add_argument("--lateral", type=float, default=0.0)
    parser.add_argument("--kind", default="vehicle", choices=["vehicle", "pedestrian"])
    parser.add_argument("--ticks", type=int, default=60)
    args = parser.parse_args()

    if args.kind == "pedestrian":
        target_spec = {
            "kind": "pedestrian",
            "offset_m": args.offset,
            "lateral_m": args.lateral,
            "cross_to_lateral_m": -args.lateral,
            "trigger_time_s": 1.0,
            "speed_mps": 1.4,
        }
    else:
        target_spec = {
            "kind": "vehicle",
            "blueprint": "vehicle.audi.tt",
            "offset_m": args.offset,
            "lateral_m": args.lateral,
        }

    from campus_vla.sim.scenario import build
    from campus_vla.sim.world import CarlaEnv

    env = CarlaEnv(town=None)
    try:
        ego = env.ego
        bbox = ego.bounding_box
        tf = ego.get_transform()
        print("=== 自车 ===")
        print(f"type        : {ego.type_id}")
        print(f"location    : ({tf.location.x:.2f}, {tf.location.y:.2f}, {tf.location.z:.2f})")
        print(f"forward     : ({tf.rotation.yaw:.1f}° yaw)")
        print(f"bbox.loc    : ({bbox.location.x:.2f}, {bbox.location.y:.2f}, {bbox.location.z:.2f})")
        print(f"bbox.extent : ({bbox.extent.x:.2f}, {bbox.extent.y:.2f}, {bbox.extent.z:.2f})")
        bumper = env.bumper_location()
        print(f"保险杠中点  : ({bumper.x:.2f}, {bumper.y:.2f}, {bumper.z:.2f})")

        runtime = build(env, {
            "route_length_m": 0,
            "targets": [target_spec],
        })

        print("\n=== 目标 ===")
        for target in runtime.targets:
            ttf = target.get_transform()
            bb = target.bounding_box
            print(f"type        : {target.type_id}")
            print(f"location    : ({ttf.location.x:.2f}, {ttf.location.y:.2f}, {ttf.location.z:.2f})")
            print(f"bbox.loc    : ({bb.location.x:.2f}, {bb.location.y:.2f}, {bb.location.z:.2f})")
            print(f"bbox.extent : ({bb.extent.x:.2f}, {bb.extent.y:.2f}, {bb.extent.z:.2f})")
            dx = ttf.location.x - tf.location.x
            dy = ttf.location.y - tf.location.y
            print(f"相对自车距离: {math_hypot(dx, dy):.2f} m")

        print(f"\n初始真值    : {env.truth_distance_m()}")
        print(f"初始进度    : {env.progress_m:.2f} m")

        print("\n=== 推进 ===")
        for i in range(args.ticks):
            result = env.tick(Action(throttle=0.6))
            if i in (2, 5, 20, 40):
                print(f"\n--- 第 {i} 帧：候选目标（距离, 类型, 横向偏移, id）---")
                for row in env.nearest_candidates(limit=6):
                    print(f"    {row[0]:7.2f} m  {row[1]:<32} lat={row[2]:+7.2f}  id={row[3]}")
                print(f"    真值取: {result.truth_distance_m}")
                if i == 5 and runtime.targets:
                    target = runtime.targets[0]
                    tf_t = target.get_transform()
                    bb = target.bounding_box
                    bumper = env.bumper_location()
                    bx, by, bz = bumper.x, bumper.y, bumper.z
                    # 传副本：inverse_transform 会原地改写传入的 Location
                    local = tf_t.inverse_transform(env.carla.Location(x=bx, y=by, z=bz))
                    print("    --- 中间量 ---")
                    print(f"    目标世界坐标 : ({tf_t.location.x:.2f}, {tf_t.location.y:.2f}, {tf_t.location.z:.2f})")
                    print(f"    保险杠世界坐标: ({bx:.2f}, {by:.2f}, {bz:.2f})")
                    print(f"    直线距离      : {math_hypot(tf_t.location.x - bx, tf_t.location.y - by):.2f} m")
                    print(f"    目标本地坐标  : ({local.x:.2f}, {local.y:.2f}, {local.z:.2f})")
                    print(f"    目标 bbox     : loc=({bb.location.x:.2f},{bb.location.y:.2f},{bb.location.z:.2f}) "
                          f"ext=({bb.extent.x:.2f},{bb.extent.y:.2f},{bb.extent.z:.2f})")
            if i % 20 == 0:
                tf_now = env.ego.get_transform()
                print(
                    f"{i:>3} 位置=({tf_now.location.x:7.2f},{tf_now.location.y:7.2f}) "
                    f"进度={result.progress_m:6.2f} 真值={result.truth_distance_m} "
                    f"速度={result.speed_mps:5.2f}"
                )
    finally:
        env.close()
    return 0


def math_hypot(dx: float, dy: float) -> float:
    return (dx * dx + dy * dy) ** 0.5


if __name__ == "__main__":
    raise SystemExit(main())
