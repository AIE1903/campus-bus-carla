"""跑一次场景闭环：CARLA + 指定适配器 → runs/<run_id>/。

用法：
    python scripts/run_demo.py --scenario straight_static --adapter yolo_rule --duration 40
    python scripts/run_demo.py --scenario free_drive --adapter mock --duration 40
    python scripts/run_demo.py --scenario pedestrian_crossing --adapter yolo_rule --duration 45
    python scripts/run_demo.py --scenario obstacle_off_lane --adapter yolo_rule --duration 40
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla import scenarios  # noqa: E402
from campus_vla.agent.loop import AgentLoop  # noqa: E402
from campus_vla.config import CARLA_PORT  # noqa: E402
from campus_vla.recorder import Recorder  # noqa: E402
from campus_vla.vla.registry import available, build  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="CARLA 校巴视觉闭环")
    parser.add_argument("--scenario", default="straight_static")
    parser.add_argument("--adapter", default="mock",
                        help=f"适配器名，可选: {', '.join(available())}")
    parser.add_argument("--duration", type=float, default=40.0, help="最长仿真时长（秒）")
    parser.add_argument("--town", default=None, help="覆盖场景文件里的 town")
    parser.add_argument("--run-id", default=None, help="不给就用时间戳")
    parser.add_argument("--port", type=int, default=CARLA_PORT, help="CARLA RPC 端口")
    parser.add_argument("--spawn-waypoint", nargs=3, metavar=("ROAD", "LANE", "S"),
                        help="指定 OpenDRIVE 道路、车道及其沿道路的位置（米）")
    parser.add_argument("--no-render", action="store_true",
                        help="关渲染（集群 headless 批跑用；相机数据仍然出）")
    args = parser.parse_args()
    ego_waypoint = None
    if args.spawn_waypoint:
        road, lane, station = args.spawn_waypoint
        try:
            ego_waypoint = (int(road), int(lane), float(station))
            if not math.isfinite(ego_waypoint[2]) or ego_waypoint[2] < 0:
                raise ValueError
        except ValueError:
            parser.error("--spawn-waypoint 需要整数道路号、整数车道号和非负的有限距离")

    spec = scenarios.load(args.scenario)
    ego_cfg = spec.get("ego") or {}
    town = args.town or spec.get("town")

    # CARLA 延迟导入：没装也能看到 --help
    from campus_vla.sim.scenario import build as build_scenario  # noqa: E402
    from campus_vla.sim.world import CarlaEnv  # noqa: E402

    adapter = build(args.adapter)
    env = CarlaEnv(
        port=args.port,
        town=town,
        render=not args.no_render,
        ego_blueprint=ego_cfg.get("blueprint"),
        ego_waypoint=ego_waypoint,
    )

    runtime = None
    try:
        runtime = build_scenario(env, spec)

        meta = {
            "adapter": args.adapter,
            "town": town,
            "map": env.world.get_map().name,
            "route_length_m": runtime.route_length_m,
            "duration_s": args.duration,
            "carla_server_version": env.client.get_server_version(),
            "carla_client_version": env.client.get_client_version(),
        }
        if ego_waypoint is not None:
            meta["spawn_waypoint"] = dict(zip(("road_id", "lane_id", "s_m"), ego_waypoint))
        if runtime.traffic is not None:
            meta["traffic_actors_spawned"] = runtime.traffic.actor_count
        with Recorder(run_id=args.run_id, scenario=args.scenario, meta=meta) as recorder:
            loop = AgentLoop(env, adapter, recorder=recorder, on_tick=runtime.update)
            stats = loop.run(args.duration, stop_when=lambda: runtime.completed)

        stats.update({
            "scenario": args.scenario,
            "adapter": args.adapter,
            "town": town,
            "route_length_m": runtime.route_length_m,
            "completed": runtime.completed,
            "interaction": runtime.interaction_metrics,
        })
        (recorder.dir / "summary.json").write_text(
            json.dumps(stats, ensure_ascii=False, indent=2), encoding="utf-8"
        )

        print(json.dumps(stats, ensure_ascii=False, indent=2))
        print(f"\n产物目录: {recorder.dir}")
        print(f"下一步:   python scripts/run_eval.py {recorder.dir}")
        # 立刻刷出去：动态交通场景在 DLL 卸载阶段会原生崩溃（CARLA TM 的老问题），
        # 缓冲里的输出会跟着一起没掉。工作已经做完了，别让结果陪葬。
        sys.stdout.flush()
    finally:
        # 先收场景（含 Traffic Manager 的 NPC），再收 env 自己的 actor
        if runtime is not None:
            runtime.close()
        env.close()

    return 0


if __name__ == "__main__":
    code = main()
    # ★ CARLA 的 Traffic Manager 客户端对象在**解释器退出**时会原生崩溃
    #   （0xC0000409），跟我们的代码无关：所有工作都已经做完了，只是析构那一
    #   下炸掉，顺带把 stdout 缓冲里的结果也吞了。
    #   所以这里先手动 flush，再 os._exit 跳过解释器收尾。
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
