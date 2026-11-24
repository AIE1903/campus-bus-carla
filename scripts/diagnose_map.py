"""诊断 LG600 地图里到底有什么 actor，并从多个视角拍照。

    python scripts/diagnose_map.py
"""

from __future__ import annotations

import argparse
import queue
import sys
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

OUT_DIR = Path(__file__).resolve().parents[1] / "runs" / "campus_map"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()

    import carla

    client = carla.Client(args.host, args.port)
    client.set_timeout(90.0)
    world = client.get_world()

    actors = list(world.get_actors())
    by_type = Counter(a.type_id.split(".")[0] for a in actors)
    print("=== actor 统计 ===")
    for k, v in by_type.most_common(15):
        print(f"  {k:<24} {v}")

    static_meshes = [a for a in actors if "static" in a.type_id or "StaticMesh" in type(a).__name__]
    print(f"\n静态网格类 actor: {len(static_meshes)}")

    # 关卡包围盒：遍历所有 actor 的位置
    locs = []
    for a in actors:
        try:
            if a.is_alive and a.type_id.startswith(("static", "vehicle")):
                locs.append(a.get_transform().location)
        except RuntimeError:
            continue
    if locs:
        xs = [l.x for l in locs]; ys = [l.y for l in locs]; zs = [l.z for l in locs]
        print(f"actor 空间范围: X [{min(xs):.0f}, {max(xs):.0f}] "
              f"Y [{min(ys):.0f}, {max(ys):.0f}] Z [{min(zs):.0f}, {max(zs):.0f}]")

    bps = world.get_blueprint_library()

    # 自定义关卡没有配光照，默认曝光会把画面打爆。压一下太阳强度和曝光。
    weather = carla.WeatherParameters(
        cloudiness=20.0,
        precipitation=0.0,
        sun_altitude_angle=45.0,
        sun_azimuth_angle=0.0,
        fog_density=0.0,
        scattering_intensity=0.5,
    )
    world.set_weather(weather)
    print("已设置天气参数")

    cam_bp = bps.find("sensor.camera.rgb")
    cam_bp.set_attribute("image_size_x", "640")
    cam_bp.set_attribute("image_size_y", "360")
    cam_bp.set_attribute("fov", "90")

    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    views = [
        ("road_start", carla.Location(x=0.0, y=0.0, z=25.0), carla.Rotation(pitch=-15, yaw=0)),
        ("road_mid", carla.Location(x=300.0, y=0.0, z=30.0), carla.Rotation(pitch=-20, yaw=0)),
        ("road_high", carla.Location(x=300.0, y=0.0, z=200.0), carla.Rotation(pitch=-89, yaw=0)),
    ]

    cams = []
    queues = []
    try:
        for name, loc, rot in views:
            cam = world.spawn_actor(cam_bp, carla.Transform(loc, rot))
            q: "queue.Queue" = queue.Queue()
            cam.listen(lambda image, qq=q: qq.put(image))
            cams.append((name, cam))
            queues.append(q)

        for _ in range(10):
            world.tick()

        for (name, _), q in zip(cams, queues):
            try:
                image = q.get(timeout=10.0)
            except queue.Empty:
                print(f"{name}: 没拿到图像")
                continue
            bgra = np.frombuffer(image.raw_data, dtype=np.uint8).reshape(
                (image.height, image.width, 4))
            out = OUT_DIR / f"view_{name}.jpg"
            cv2.imwrite(str(out), bgra[:, :, :3])
            arr = bgra[:, :, :3].astype(np.float32)
            print(f"{name}: 平均亮度 {arr.mean():.1f}  已存 {out.name}")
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
