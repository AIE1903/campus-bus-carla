"""校园验收预检：离线项 + （可选）CARLA 实机项，输出 JSON 供证据回传。

用法::

    # 只看本机文件与依赖
    python scripts/preflight_campus.py --routes <dir>/undergarden_routes.json `
        --stations <dir>/undergarden_stations.json `
        --required-plan missions/campus_min_stations.json `
        --model-path D:/models/Qwen2.5-VL-7B-Instruct --yolo-weights yolov8n.pt

    # 连上已启动的 Undergarden 服务端，顺带核对地图／蓝图／包围盒
    python scripts/preflight_campus.py ... --connect

退出码：0 全部通过；1 有失败项。失败项不影响证据留存，报告总会写出。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from campus_vla.mission import campus_preflight  # noqa: E402
from campus_vla.mission.campus_accept import (  # noqa: E402
    CAMPUS_MAP_BASENAME,
    CAMPUS_VEHICLE_BLUEPRINT,
    map_basename,
)

#: 校巴尺寸参考值（米）与容差：发布资料 12.0 × 3.15 × 3.59。
BUS_EXTENT_M = (12.0, 3.15, 3.59)
BUS_EXTENT_TOLERANCE_M = 0.35

#: 校园验收用到的场景文件。
CAMPUS_SCENARIOS = ("campus_route_open", "campus_route_blocked")


def carla_checks(args) -> list:
    """连 CARLA 核对地图、蓝图、包围盒与实际 spawn；不跑任务。"""
    import carla

    checks = []
    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    try:
        world = client.get_world()
    except (RuntimeError, OSError) as exc:
        return [{"name": "carla_connect", "ok": False, "detail": {"error": str(exc)}}]

    name = world.get_map().name
    checks.append({
        "name": "carla_map",
        "ok": map_basename(name) == CAMPUS_MAP_BASENAME,
        "detail": {"map": name, "expected_basename": CAMPUS_MAP_BASENAME},
    })

    library = world.get_blueprint_library()
    try:
        blueprint = library.find(CAMPUS_VEHICLE_BLUEPRINT)
        found = True
    except (KeyError, RuntimeError, IndexError):
        blueprint = None
        found = False
    checks.append({
        "name": "carla_vehicle_blueprint",
        "ok": found,
        "detail": {"blueprint": CAMPUS_VEHICLE_BLUEPRINT, "found": found},
    })
    if not found:
        return checks

    # 实际 spawn 一次：确认落地稳定、包围盒与发布资料一致，然后立刻销毁。
    scenario = args.scenario or "campus_route_open"
    import yaml

    spec = yaml.safe_load((ROOT / "scenarios" / f"{scenario}.yaml").read_text(encoding="utf-8"))
    spawn_cfg = ((spec or {}).get("ego") or {}).get("spawn_xodr") or {}
    world_map = world.get_map()
    try:
        waypoint = world_map.get_waypoint_xodr(
            int(spawn_cfg["road_id"]), int(spawn_cfg["lane_id"]), float(spawn_cfg["s"])
        )
        transform = waypoint.transform
        transform.location.z += float(spawn_cfg.get("height_m", 1.15))
        actor = world.spawn_actor(blueprint, transform)
    except (KeyError, TypeError, RuntimeError, ValueError) as exc:
        checks.append({
            "name": "carla_bus_spawn",
            "ok": False,
            "detail": {"spawn_xodr": spawn_cfg, "error": f"{type(exc).__name__}: {exc}"},
        })
        return checks

    try:
        box = actor.bounding_box
        dims = (box.extent.x * 2, box.extent.y * 2, box.extent.z * 2)
        deltas = [abs(a - b) for a, b in zip(dims, BUS_EXTENT_M)]
        checks.append({
            "name": "carla_bus_spawn",
            "ok": all(delta <= BUS_EXTENT_TOLERANCE_M for delta in deltas),
            "detail": {
                "spawn_xodr": spawn_cfg,
                "bounding_box_m": [round(value, 3) for value in dims],
                "reference_m": list(BUS_EXTENT_M),
                "max_delta_m": round(max(deltas), 3),
            },
        })
        location = actor.get_transform().location
        checks.append({
            "name": "carla_bus_grounded",
            "ok": abs(location.z - transform.location.z) <= 1.0,
            "detail": {
                "spawn_z": round(float(transform.location.z), 3),
                "settled_z": round(float(location.z), 3),
            },
        })
    finally:
        try:
            actor.destroy()
        except RuntimeError:
            pass
    return checks


def main() -> int:
    parser = argparse.ArgumentParser(description="校园验收预检")
    parser.add_argument("--routes", default=None, help="undergarden_routes.json")
    parser.add_argument("--stations", default=None, help="undergarden_stations.json")
    parser.add_argument("--required-plan", default=None, help="本次任务的必需计划 JSON")
    parser.add_argument("--model", default="Qwen/Qwen2.5-VL-7B-Instruct")
    parser.add_argument("--model-path", default=None, help="本地 Qwen 权重目录")
    parser.add_argument("--yolo-weights", default=None, help="YOLO 权重文件")
    parser.add_argument("--source-manifest", default=None, help="冻结源码 manifest.json")
    parser.add_argument("--out", default=None, help="预检报告 JSON")
    parser.add_argument("--connect", action="store_true", help="连接 CARLA 做地图／蓝图检查")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--scenario", default="campus_route_open")
    args = parser.parse_args()

    checks = [campus_preflight.check_dependencies()]
    if args.source_manifest:
        checks.append(campus_preflight.check_source_manifest(args.source_manifest))
    if args.routes and args.stations:
        checks.append(campus_preflight.check_registry_files(
            args.routes, args.stations, args.required_plan
        ))
    else:
        checks.append({
            "name": "route_station_libraries",
            "ok": False,
            "detail": {"reason": "必须同时给 --routes 与 --stations"},
        })
    checks.append(campus_preflight.check_model_cache(args.model_path, args.model))
    checks.append(campus_preflight.check_weight_file(args.yolo_weights, "yolo_weights"))
    checks.append(campus_preflight.check_screen_tool())
    checks.append(campus_preflight.check_scenario_files(CAMPUS_SCENARIOS, ROOT / "scenarios"))
    if args.connect:
        checks.extend(carla_checks(args))
    else:
        checks.append({
            "name": "carla_checks",
            "ok": True,
            "detail": {"skipped": "未加 --connect；真实地图／蓝图仍需在 GPU 机器上核对"},
        })

    ok = campus_preflight.run_all(checks)
    print(campus_preflight.format_checks(checks))
    print(f"\n预检结论: {'PASS' if ok else 'FAIL'}")
    if args.out:
        payload = {"ok": ok, "checks": checks, "model": args.model}
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(
            json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        print(f"REPORT {args.out}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
