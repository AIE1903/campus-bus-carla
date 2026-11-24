"""缁?LG600 鏍″洯鍦板浘鎷嶄竴缁勫睍绀哄浘锛堥槾澶╀綆鐓у害锛岄伩鍏嶈繃鏇濓級銆?
    python scripts/shot_campus.py
"""

from __future__ import annotations

import queue
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
OUT = Path(__file__).resolve().parents[1] / "runs" / "campus_map"


def main() -> int:
    import carla

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(60.0)
    world = client.get_world()

    # 闃村ぉ + 浣庡お闃筹細鑷畾涔夊叧鍗℃病閰嶅悗澶勭悊锛屾櫞澶╀細杩囨洕
    world.set_weather(carla.WeatherParameters(
        cloudiness=55.0,
        precipitation=0.0,
        sun_altitude_angle=28.0,
        fog_density=0.0,
        scattering_intensity=1.0,
    ))

    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)

    bps = world.get_blueprint_library()
    cam_bp = bps.find("sensor.camera.rgb")
    cam_bp.set_attribute("image_size_x", "640")
    cam_bp.set_attribute("image_size_y", "360")
    cam_bp.set_attribute("fov", "90")

    views = [
        ("street", carla.Location(x=100.0, y=0.0, z=8.0), carla.Rotation(pitch=-8, yaw=0)),
        ("aerial", carla.Location(x=300.0, y=0.0, z=120.0), carla.Rotation(pitch=-45, yaw=0)),
        ("road_eye", carla.Location(x=200.0, y=0.0, z=3.0), carla.Rotation(pitch=0, yaw=0)),
    ]

    OUT.mkdir(parents=True, exist_ok=True)
    cams, queues = [], []
    try:
        for name, loc, rot in views:
            cam = world.spawn_actor(cam_bp, carla.Transform(loc, rot))
            q: "queue.Queue" = queue.Queue()
            cam.listen(lambda image, qq=q: qq.put(image))
            cams.append((name, cam))
            queues.append(q)

        for _ in range(20):
            world.tick()

        for (name, _), q in zip(cams, queues):
            image = q.get(timeout=15.0)
            arr = np.frombuffer(image.raw_data, dtype=np.uint8).reshape(
                (image.height, image.width, 4))[:, :, :3]
            cv2.imwrite(str(OUT / f"campus_{name}.jpg"), arr)
            print(f"{name}: 浜害 {arr.astype(float).mean():.1f} -> campus_{name}.jpg")
    finally:
        for _, cam in cams:
            cam.stop()
            cam.destroy()
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())


