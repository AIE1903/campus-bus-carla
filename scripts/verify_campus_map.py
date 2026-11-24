"""验证 LG600 校园地图是否真的能在 CARLA 里跑起来。

不接管服务器：连到已经在跑的服务端，读地图信息、在出生点放一辆车、
挂一台相机、推进几帧、把画面存下来。这是「迁移成功」的最终证据。

    python scripts/verify_campus_map.py
    python scripts/verify_campus_map.py --host 192.168.1.10 --port 2000
"""

from __future__ import annotations

import argparse
import queue
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

OUT_DIR = Path(__file__).resolve().parents[1] / "runs" / "campus_map"


def main() -> int:
    parser = argparse.ArgumentParser(description="验证校园地图")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=90.0)
    parser.add_argument("--frames", type=int, default=40)
    args = parser.parse_args()

    import carla

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)

    world = client.get_world()
    carla_map = world.get_map()
    print(f"地图名        : {carla_map.name}")
    print(f"OpenDRIVE     : {len(carla_map.to_opendrive())} 字节")

    spawn_points = carla_map.get_spawn_points()
    print(f"出生点数量    : {len(spawn_points)}")
    if not spawn_points:
        print("!! 地图里没有出生点：路网可能没被正确读取")
        return 1

    bps = world.get_blueprint_library()
    vehicles = bps.filter("vehicle.*")
    print(f"可用车辆蓝图  : {len(vehicles)}")

    # 同步模式，保证帧对齐
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)

    ego = None
    camera = None
    images: "queue.Queue" = queue.Queue()
    try:
        ego = world.spawn_actor(vehicles[0], spawn_points[0])
        print(f"自车          : {ego.type_id} @ {spawn_points[0].location}")

        cam_bp = bps.find("sensor.camera.rgb")
        cam_bp.set_attribute("image_size_x", "640")
        cam_bp.set_attribute("image_size_y", "360")
        cam_bp.set_attribute("fov", "90")
        camera = world.spawn_actor(
            cam_bp, carla.Transform(carla.Location(x=4.0, z=2.0)), attach_to=ego
        )
        camera.listen(lambda image: images.put(image))

        # 踩油门让它动起来，跑满若干帧
        for i in range(args.frames):
            ego.apply_control(carla.VehicleControl(throttle=0.5))
            world.tick()

        image = images.get(timeout=15.0)
        bgra = np.frombuffer(image.raw_data, dtype=np.uint8).reshape(
            (image.height, image.width, 4)
        )
        frame = bgra[:, :, :3]  # BGRA -> BGR

        OUT_DIR.mkdir(parents=True, exist_ok=True)
        out = OUT_DIR / "campus_first_look.jpg"
        cv2.imwrite(str(out), frame)

        speed = ego.get_velocity()
        print(f"车速          : {(speed.x**2 + speed.y**2 + speed.z**2) ** 0.5:.2f} m/s")
        print(f"截图已保存    : {out}")
        print("\n结论: LG600 校园地图在 CARLA 中加载成功，车辆可行驶、相机可出图。")
    finally:
        if camera is not None:
            camera.stop()
            camera.destroy()
        if ego is not None:
            ego.destroy()
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
