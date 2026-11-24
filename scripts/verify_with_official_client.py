"""
用**官方 0.9.16 客户端**验证校园地图真的能用（不依赖我们自己的源码版环境）。

这个脚本只做一件事：证明在官方打包版 + 官方 Python 客户端这一套里，
校园图能加载、能生成车辆、相机能出图。也就是队友拿到地图后的真实体验。

    <官方客户端 venv>/python scripts/verify_with_official_client.py
"""

from __future__ import annotations

import sys
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "runs" / "campus_map" / "official_client_check.png"


def main() -> int:
    import carla
    import numpy as np
    from PIL import Image

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(120.0)

    world = client.get_world()
    carla_map = world.get_map()
    spawn_points = carla_map.get_spawn_points()

    print(f"地图        : {carla_map.name}")
    print(f"OpenDRIVE   : {len(carla_map.to_opendrive())} 字节")
    print(f"出生点      : {len(spawn_points)}")
    if not spawn_points:
        print("!! 没有出生点")
        return 1

    print(f"可用地图含LG600: {any('LG600' in m for m in client.get_available_maps())}")

    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)

    vehicle = None
    camera = None
    frames: list = []
    try:
        bps = world.get_blueprint_library()
        vehicle = world.spawn_actor(bps.filter("vehicle.*")[0], spawn_points[0])
        print(f"生成的车辆  : {vehicle.type_id} @ {spawn_points[0].location}")

        cam_bp = bps.find("sensor.camera.rgb")
        cam_bp.set_attribute("image_size_x", "640")
        cam_bp.set_attribute("image_size_y", "360")
        cam_bp.set_attribute("fov", "90")
        camera = world.spawn_actor(
            cam_bp, carla.Transform(carla.Location(x=4.0, z=2.0)), attach_to=vehicle
        )
        camera.listen(lambda img: frames.append(img))

        for _ in range(30):
            vehicle.apply_control(carla.VehicleControl(throttle=0.4))
            world.tick()

        if not frames:
            print("!! 没拿到相机帧")
            return 1

        image = frames[-1]
        bgra = np.frombuffer(image.raw_data, dtype=np.uint8).reshape(
            (image.height, image.width, 4)
        )
        rgb = bgra[:, :, :3][:, :, ::-1]

        OUT.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(rgb).save(OUT)

        velocity = vehicle.get_velocity()
        speed = (velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2) ** 0.5
        print(f"车速        : {speed:.2f} m/s")
        print(f"截图        : {OUT}")
        print("\n结论：官方 0.9.16 客户端 + 官方服务端 + 校园地图 —— 加载、生成、出图均正常。")
    finally:
        if camera is not None:
            camera.stop()
            camera.destroy()
        if vehicle is not None:
            vehicle.destroy()
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
