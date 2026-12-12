"""跑一次场景闭环：CARLA + 指定适配器 → runs/<run_id>/。

用法：
    python scripts/run_demo.py --scenario straight_static --adapter yolo_rule --duration 40
    python scripts/run_demo.py --scenario free_drive --adapter mock --duration 40
    python scripts/run_demo.py --scenario pedestrian_crossing --adapter yolo_rule --duration 45
    python scripts/run_demo.py --scenario straight_static --adapter yolo_rule --record-inference-images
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
from campus_vla.run_info import git_state  # noqa: E402
from campus_vla.vla.registry import available, build  # noqa: E402


def _adapter_config(adapter) -> object:
    """优先用 describe()：影响决策的构造参数必须进 meta，否则 run 无法复现。"""
    describe = getattr(adapter, "describe", None)
    if callable(describe):
        return describe()
    return getattr(adapter, "config", None)


def _build_adapter(args):
    """按名字造适配器；``unidrivevla`` 要在这里把真模型注进去。

    注册表里的 ``build(name, **kwargs)`` 支持传参，所以不需要给适配器加全局状态。
    模型权重只在构造期**不**加载 —— ``UniDriveVLAPlanner`` 第一次 ``plan()`` 才 import
    torch/mmcv，避免「--help 也要占 3 GB 显存」。
    """
    if args.adapter != "unidrivevla":
        return build(args.adapter)

    if not args.vla_repo:
        raise SystemExit(
            "--adapter unidrivevla 需要 --vla-repo（UniDriveVLA 仓库根，其下有 Bench2Drive/）"
        )
    if not args.vla_ckpt:
        raise SystemExit(
            "--adapter unidrivevla 需要 --vla-ckpt。"
            "没有权重时 planning head 会静默保持随机，跑出来的轨迹毫无意义。"
        )

    from campus_vla.sim.camera_specs import bus_camera_specs
    from campus_vla.vla.unidrivevla_model import UniDriveVLAPlanner

    planner = UniDriveVLAPlanner(
        repo=args.vla_repo,
        vlm=args.vla_vlm,
        ckpt=args.vla_ckpt,
        device=args.vla_device,
        height=args.vla_height,
        width=args.vla_width,
        # 六路安装参数必须和真正 spawn 出来的相机是同一份配置，否则
        # projection_mat 描述的相机与图像对不上，比给单位阵更容易误导。
        # 下面构造 env 时用的也是 bus_camera_specs()。
        camera_specs=bus_camera_specs(),
        # -1 是"不改"，None 才是真正关闭；这里显式转换，免得上游把 -1 当种子用。
        seed=None if int(args.vla_seed) < 0 else int(args.vla_seed),
    )
    kwargs = {"planner": planner, "plan_every_n": max(1, int(args.vla_plan_every_n))}
    if args.vla_latency_s is not None:
        kwargs["latency_hint_s"] = float(args.vla_latency_s)
    return build("unidrivevla", **kwargs)


def main() -> int:
    parser = argparse.ArgumentParser(description="CARLA 校巴视觉闭环")
    parser.add_argument("--scenario", default="straight_static")
    parser.add_argument("--adapter", default="mock",
                        help=f"适配器名，可选: {', '.join(available())}")
    parser.add_argument("--duration", type=float, default=40.0, help="最长仿真时长（秒）")
    parser.add_argument("--town", default=None, help="覆盖场景文件里的 town")
    parser.add_argument("--seed", type=int, default=None, help="覆盖场景交通 seed")
    parser.add_argument("--run-id", default=None, help="不给就用时间戳")
    parser.add_argument("--port", type=int, default=CARLA_PORT, help="CARLA RPC 端口")
    parser.add_argument("--fps", type=float, default=None,
                        help="控制频率（Hz），默认 20（FIXED_DELTA_S=0.05）。"
                             "相机是 5 Hz（sensor_tick=0.2），跑 20 Hz 等于同一个 tick "
                             "重复四次；VLA 闭环用 5 Hz 更省，且不会丢信息。")
    parser.add_argument("--carla-timeout", type=float, default=None,
                        help="CARLA RPC 超时（秒）。下园地图首次 get_world() 要序列化整张"
                             "地图，20 s 默认值不够，会报 time-out of 20000ms。")
    parser.add_argument("--spawn-waypoint", nargs=3, metavar=("ROAD", "LANE", "S"),
                        help="指定 OpenDRIVE 道路、车道及其沿道路的位置（米）")
    parser.add_argument("--no-render", action="store_true",
                        help="关渲染（集群 headless 批跑用；相机数据仍然出）")
    parser.add_argument("--max-inference-s", type=float, default=5.0,
                        help="单次在飞推理的墙钟超时，超时后制动并丢弃迟到结果")
    parser.add_argument("--max-observation-age-s", type=float, default=1.0,
                        help="实际动作及推理完成时允许的来源观测年龄（仿真秒）")
    parser.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                        help="覆盖场景字段，可重复；例：--set targets[1].trigger_ego_progress_m=25")
    parser.add_argument("--record-inference-images", action="store_true",
                        help="无损保存每次推理输入，供 scripts/replay_decisions.py 重放")
    # ---- 同步（世界暂停）模式 ----------------------------------------------
    parser.add_argument("--blocking", action="store_true",
                        help="每次 tick 前阻塞等推理完成：世界暂停到结果出来再推进物理。"
                             "CARLA 同步模式下代价是真实时间，不是仿真时间。")
    parser.add_argument("--blocking-timeout-s", type=float, default=600.0,
                        help="单次同步等待的上限（秒），超时按失败处理不静默降级")
    # ---- 真模型注入（--adapter unidrivevla 时必需）--------------------------
    parser.add_argument("--vla-repo", default=None,
                        help="UniDriveVLA 仓库根（其下有 Bench2Drive/）；"
                             "只有 --adapter unidrivevla 才需要")
    parser.add_argument("--vla-vlm", default="",
                        help="Qwen3-VL 权重目录，写进 VLM_PRETRAINED_PATH")
    parser.add_argument("--vla-ckpt", default=None,
                        help="Stage3 checkpoint（.pt）。不给则拒绝启动——随机权重不能开车")
    parser.add_argument("--vla-device", default="cuda", choices=["cuda", "cpu"])
    parser.add_argument("--vla-height", type=int, default=544)
    parser.add_argument("--vla-width", type=int, default=960)
    parser.add_argument("--vla-latency-s", type=float, default=None,
                        help="覆盖适配器的 latency_hint_s（仅记录进 meta，调度器不读它）")
    parser.add_argument("--vla-plan-every-n", type=int, default=1,
                        help="每 N 个控制步才真跑一次模型，中间沿用上一条世界系轨迹。"
                             "1 = 每步都调。模型输出是 3 s 前瞻，闭环里单帧 4 s，"
                             "调 20 相当于 1 s 决策周期，一趟 35 s 场景从 40 min 压到 2 min。")
    parser.add_argument("--vla-seed", type=int, default=0,
                        help="每次前向之前重设的随机种子。这个 checkpoint 在 eval 模式下"
                             "前向仍消费 RNG：不设种子时同一输入连跑 4 次，末点纵向坐标"
                             "极差 3.05 m；设 0 后降到 0.059 m。评测必须固定它，否则"
                             "任何改动的效果都被抖动淹没。传 -1 关闭（回到原始行为）。")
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

    spec = (scenarios.load_with_overrides(args.scenario, args.set)
            if args.set else scenarios.load(args.scenario))
    if args.seed is not None and spec.get("traffic") is not None:
        spec["traffic"]["seed"] = args.seed
    ego_cfg = spec.get("ego") or {}
    town = args.town or spec.get("town")

    from campus_vla.sim.scenario import build as build_scenario
    from campus_vla.sim.world import CarlaEnv

    adapter = _build_adapter(args)
    # UniDriveVLA 要六路图像，必须在这里就把 bev_rig 打开——相机是按 env
    # 构造参数 spawn 的，晚了就没有帧历史可用。其它 adapter 不开，省一份开销。
    needs_six_cam = args.adapter == "unidrivevla"
    env_kwargs = dict(
        port=args.port,
        town=town,
        render=not args.no_render,
        ego_blueprint=ego_cfg.get("blueprint"),
        ego_waypoint=ego_waypoint,
        ego_spawn=ego_cfg.get("spawn_xodr"),
    )
    if needs_six_cam:
        from campus_vla.sim.camera_specs import bus_camera_specs

        env_kwargs["bev_rig"] = True
        env_kwargs["bev_specs"] = bus_camera_specs()
    if args.carla_timeout is not None:
        env_kwargs["timeout_s"] = float(args.carla_timeout)
    if args.fps is not None:
        if args.fps <= 0:
            parser.error("--fps 必须为正数")
        env_kwargs["fps"] = float(args.fps)
    env = CarlaEnv(**env_kwargs)

    runtime = None
    try:
        runtime = build_scenario(env, spec)
        meta = {
            "adapter": args.adapter,
            "adapter_class": f"{type(adapter).__module__}.{type(adapter).__name__}",
            "adapter_config": _adapter_config(adapter),
            **git_state(),
            "python_version": sys.version.split()[0],
            "ego_spawn_xodr": ego_cfg.get("spawn_xodr"),
            "traffic_seed": (spec.get("traffic") or {}).get("seed"),
            "town": town,
            "map": env.world.get_map().name,
            "route_length_m": runtime.route_length_m,
            "duration_s": args.duration,
            "carla_server_version": env.client.get_server_version(),
            "carla_client_version": env.client.get_client_version(),
            "max_inference_s": args.max_inference_s,
            "max_observation_age_s": args.max_observation_age_s,
        }
        if ego_waypoint is not None:
            meta["spawn_waypoint"] = dict(zip(("road_id", "lane_id", "s_m"), ego_waypoint))
        if runtime.traffic is not None:
            meta["traffic_actors_spawned"] = runtime.traffic.actor_count
        with Recorder(
            run_id=args.run_id,
            scenario=args.scenario,
            meta=meta,
            record_inference_images=args.record_inference_images,
        ) as recorder:
            loop = AgentLoop(
                env,
                adapter,
                recorder=recorder,
                max_inference_s=args.max_inference_s,
                max_observation_age_s=args.max_observation_age_s,
                blocking=args.blocking,
                blocking_timeout_s=args.blocking_timeout_s,
                on_tick=runtime.update,
            )
            stats = loop.run(args.duration, stop_when=lambda: runtime.completed)

        stats.update({
            "scenario": args.scenario,
            "scenario_overrides": list(args.set),
            "adapter": args.adapter,
            "town": town,
            "route_length_m": runtime.route_length_m,
            "completed": runtime.completed,
            "interaction": runtime.interaction_metrics(),
            "scenario_metrics": runtime.collect_metrics,
            # 图像异步线程：丢图数量必须进 summary，否则“每次推理都有输入图”的重放前提会静默失效。
            "image_writer": recorder.image_stats,
        })
        (recorder.dir / "summary.json").write_text(
            json.dumps(stats, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        print(json.dumps(stats, ensure_ascii=False, indent=2))
        print(f"\n产物目录: {recorder.dir}")
        dropped = stats["image_writer"]["dropped"]
        if dropped:
            print(
                f"警告: {dropped} 张图像因写盘队列满被丢弃；"
                "本次记录的图像不完整，决策重放只能覆盖已落盘的部分"
            )
        print(f"下一步:   python scripts/run_eval.py {recorder.dir}")
        if args.record_inference_images:
            print(f"决策重放: python scripts/replay_decisions.py {recorder.dir}")
        sys.stdout.flush()
    finally:
        if runtime is not None:
            runtime.close()
        env.close()

    return 0


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
