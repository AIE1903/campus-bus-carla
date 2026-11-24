"""相机标定探针：查清楚「感知距离为什么会偏」。

做法：把自车停住，在已知距离放一辆车，跑 YOLO，然后把三样东西摆在一起比：

    1. 相机**真实**的外参（离地高度、俯仰角）——从 CARLA 直接读，不猜
    2. 检测框底边的像素位置
    3. 用地面假设算出的距离 vs 真值距离

地面假设公式 d = f*H/(v - v_horizon) 有两个隐含假设，这个脚本专门验它们：
    - 相机离地高度 H 是不是 config 里写的 1.6 m
    - 光轴是不是水平的（俯仰为 0，地平线在画面正中）

用法：
    python scripts/calibrate_camera.py --offset 25
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.config import CAMERA_FOV, CAMERA_HEIGHT, CAMERA_WIDTH, CAMERA_Z  # noqa: E402
from campus_vla.perception.camera import PinholeCamera  # noqa: E402
from campus_vla.perception.yolo import YoloDetector  # noqa: E402
from campus_vla.vla.base import Action  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="相机测距标定探针")
    parser.add_argument("--offset", type=float, default=25.0, help="障碍物距离（米）")
    parser.add_argument("--weights", default="yolo11n.pt")
    parser.add_argument("--settle", type=int, default=40, help="先空转多少帧让车落地")
    args = parser.parse_args()

    from campus_vla.sim.world import CarlaEnv

    model = PinholeCamera(
        width=CAMERA_WIDTH, height=CAMERA_HEIGHT, fov_deg=CAMERA_FOV, height_m=CAMERA_Z
    )
    print(f"假定的相机模型: f={model.focal_px:.1f}px  H={CAMERA_Z}m  地平线 v={model.horizon_v:.1f}")

    env = CarlaEnv(town=None, render=True)
    try:
        obstacle = env.spawn_obstacle(offset_m=args.offset, blueprint_id="vehicle.audi.tt")
        # 让自车和障碍物都落到地面、物理稳定下来
        for _ in range(args.settle):
            env.tick(Action())

        result = env.tick(Action())

        cam = env._camera.get_transform()
        waypoint = env.world.get_map().get_waypoint(cam.location, project_to_road=True)
        road_z = waypoint.transform.location.z
        ego_z = env.ego.get_transform().location.z

        print("\n=== 相机真实外参（CARLA 读数）===")
        print(f"相机世界坐标 z      : {cam.location.z:.3f} m")
        print(f"自车原点 z          : {ego_z:.3f} m")
        print(f"相机下方路面 z      : {road_z:.3f} m")
        print(f"相机真实离地高度 H  : {cam.location.z - road_z:.3f} m   <-> 假定 {CAMERA_Z}")
        print(f"相机俯仰 pitch      : {cam.rotation.pitch:.3f}°")
        print(f"相机横滚 roll       : {cam.rotation.roll:.3f}°")
        print(f"地平线偏移(理论)    : f*tan(pitch) = "
              f"{model.focal_px * __import__('math').tan(__import__('math').radians(cam.rotation.pitch)):.1f} px")

        truth = result.truth_distance_m
        print("\n=== 检测与测距 ===")
        print(f"真值距离（保险杠→目标表面）: {truth:.2f} m" if truth else "真值距离: None")

        # 用相机真实外参重建模型（高度和俯仰都对上），再和假定模型对比
        real_model = PinholeCamera(
            width=CAMERA_WIDTH, height=CAMERA_HEIGHT, fov_deg=CAMERA_FOV,
            height_m=cam.location.z - road_z,
            pitch_deg=cam.rotation.pitch,
        )
        print(f"真实模型: H={real_model.height_m:.2f} m "
              f"pitch={real_model.pitch_deg:.1f}° 地平线 v={real_model.horizon_v:.1f}")
        print(f"假定模型: H={model.height_m:.2f} m "
              f"pitch={model.pitch_deg:.1f}° 地平线 v={model.horizon_v:.1f}")

        detector = YoloDetector(weights=args.weights)
        detections = detector.detect(result.frame)
        print(f"检测到 {len(detections)} 个目标")
        for det in detections:
            estimate = model.distance_from_bottom(det.bottom)
            est_text = f"{estimate:.2f} m" if estimate else "None"
            print(f"  {det.class_name:<10} conf={det.confidence:.2f} "
                  f"bottom_v={det.bottom:6.1f}  推算距离={est_text}")

        if not detections:
            print("！没检测到任何目标——检查障碍物是否在视野内、或模型是否太小目标漏检")

        out = Path("runs") / "calibration" / f"offset_{args.offset:.0f}.jpg"
        out.parent.mkdir(parents=True, exist_ok=True)
        import cv2

        cv2.imwrite(str(out), result.frame[:, :, ::-1])
        print(f"\n原图已保存: {out}")
    finally:
        env.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
