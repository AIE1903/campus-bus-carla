"""挂六路相机并采几帧：一条命令复现，不用再抄 spawn 代码。

用法::

    # 只挂不采，打印挂载参数
    python scripts/mount_cameras.py --dry-run

    # 连正在跑的 CARLA，生成校巴、挂六路、采 10 帧存 PNG
    python scripts/mount_cameras.py --frames 10 --out runs/mount_check

    # 换车型 / 换分辨率
    python scripts/mount_cameras.py --blueprint vehicle.carlamotors.european_hgv \
        --width 1280 --height 720 --frames 5 --out runs/mount_hgv

退出码：0 成功；2 连不上或生成失败；3 采帧数不足。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from campus_vla.sim.mount import (  # noqa: E402
    attach_six_cameras,
    detach_cameras,
    mounts_from_specs,
)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--blueprint", default="vehicle.aie1903.campusbus", help="车型蓝图 id")
    parser.add_argument("--frames", type=int, default=0, help="采集帧数；0 只挂载不保存")
    parser.add_argument("--out", type=Path, default=Path("runs/mount_check"), help="PNG 输出目录")
    parser.add_argument("--width", type=int, default=None, help="覆盖图像宽度")
    parser.add_argument("--height", type=int, default=None, help="覆盖图像高度")
    parser.add_argument("--dt", type=float, default=0.05, help="同步模式固定步长（秒）")
    parser.add_argument("--dry-run", action="store_true", help="不连 CARLA，只打印挂载参数")
    return parser


def _mount_table() -> List[Dict[str, Any]]:
    return [
        {
            "camera_id": m.camera_id,
            "translation_m": [m.x_m, m.y_m, m.z_m],
            "rotation_deg": [m.roll_deg, m.pitch_deg, m.yaw_deg],
            "fov_deg": m.fov_deg,
            "image": [m.width, m.height],
            "config_version": m.config_version,
        }
        for m in mounts_from_specs()
    ]


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)

    if args.dry_run:
        print(json.dumps({"mounts": _mount_table()}, ensure_ascii=False, indent=2))
        return 0

    try:
        import carla  # 延迟导入：--dry-run 不需要 CARLA
    except ImportError:
        print("找不到 carla 模块。装法：pip install carla==0.9.16", file=sys.stderr)
        return 2

    client = carla.Client(args.host, args.port)
    client.set_timeout(float(args.timeout))
    try:
        world = client.get_world()
    except RuntimeError as error:
        print(f"连不上 CARLA {args.host}:{args.port}：{error}", file=sys.stderr)
        return 2

    blueprints = world.get_blueprint_library()
    vehicle_bps = blueprints.filter(args.blueprint)
    if not vehicle_bps:
        print(f"蓝图库里没有 {args.blueprint}（VehicleFactory 里没注册？）", file=sys.stderr)
        return 2
    vehicle_bp = vehicle_bps[0]

    original_settings = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = float(args.dt)
    world.apply_settings(settings)

    vehicle = None
    cameras: Dict[str, Any] = {}
    saved: List[str] = []
    received: Dict[str, int] = {}
    out_dir = Path(args.out)
    try:
        spawn_point = None
        try:
            points = world.get_map().get_spawn_points()
            spawn_point = points[0] if points else None
        except RuntimeError:
            spawn_point = None  # 地图没有 OpenDRIVE 时退回原点
        if spawn_point is None:
            spawn_point = carla.Transform(carla.Location(0.0, 0.0, 3.0))

        vehicle = world.spawn_actor(vehicle_bp, spawn_point)
        # 先静置几帧，等悬挂稳定，否则第一帧可能是下落的。
        for _ in range(5):
            vehicle.apply_control(carla.VehicleControl(brake=1.0))
            world.tick()

        image_size = None
        if args.width and args.height:
            image_size = (int(args.width), int(args.height))

        def on_image(camera_id: str, image: Any) -> None:
            received[camera_id] = received.get(camera_id, 0) + 1
            if args.frames > 0:
                out_dir.mkdir(parents=True, exist_ok=True)
                path = out_dir / f"{camera_id}_{image.frame:06d}.png"
                image.save_to_disk(str(path))
                saved.append(str(path))

        cameras = attach_six_cameras(
            world,
            vehicle,
            carla=carla,
            blueprints=blueprints,
            image_size=image_size,
            on_image=on_image,
        )

        for _ in range(max(int(args.frames), 1)):
            world.tick()
        time.sleep(0.3)  # 等最后一个回调落地
    finally:
        detach_cameras(cameras)
        if vehicle is not None:
            try:
                vehicle.destroy()
            except Exception:
                pass
        world.apply_settings(original_settings)

    summary = {
        "blueprint": args.blueprint,
        "mounts": _mount_table(),
        "frames_requested": int(args.frames),
        "frames_received": received,
        "saved": saved,
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if args.frames > 0 and any(count < args.frames for count in received.values()):
        print("有相机没采满帧数", file=sys.stderr)
        return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
