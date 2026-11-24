"""算相机安装高度 / 视场角 / 俯角对「盲区」和「天空占比」的影响。

两个指标决定俯角选多少：

    天空占比 = 地平线所在行 / 画面高度
        太大说明相机抬得高，浪费像素在没用的天上
        目标 25%–30%（既能看远，又能把近处路面拉进画面）

    地面最近可见距离 = H / tan(垂直半角 + |俯角|)
        我们靠目标框**底边**（车轮触地点）做单目测距，
        底边进不了画面就量不出距离。停车线必须在它之外。

跑法：
    python scripts/camera_geometry.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.config import (  # noqa: E402
    CAMERA_FOV,
    CAMERA_HEIGHT,
    CAMERA_PITCH_DEG,
    CAMERA_ROOF_ABOVE_M,
    CAMERA_WIDTH,
)

#: european_hgv 的尺寸（实测）：长 7.94 宽 2.89 高 3.46，原点在地面
VEHICLE_HEIGHT_M = 3.46
CAMERA_HEIGHT_M = VEHICLE_HEIGHT_M + CAMERA_ROOF_ABOVE_M


def analyse(pitch: float) -> tuple[float, float]:
    """返回 (天空占比%, 地面最近可见距离 m)。"""
    f = (CAMERA_WIDTH / 2.0) / math.tan(math.radians(CAMERA_FOV) / 2.0)
    half_v = math.degrees(
        math.atan((CAMERA_HEIGHT / CAMERA_WIDTH) * math.tan(math.radians(CAMERA_FOV) / 2.0))
    )
    horizon = CAMERA_HEIGHT / 2.0 + f * math.tan(math.radians(pitch))
    sky = horizon / CAMERA_HEIGHT * 100.0
    near = CAMERA_HEIGHT_M / math.tan(math.radians(half_v + abs(pitch)))
    return sky, near


def main() -> int:
    f = (CAMERA_WIDTH / 2.0) / math.tan(math.radians(CAMERA_FOV) / 2.0)
    half_v = math.degrees(
        math.atan((CAMERA_HEIGHT / CAMERA_WIDTH) * math.tan(math.radians(CAMERA_FOV) / 2.0))
    )
    print(f"相机高度 {CAMERA_HEIGHT_M:.2f} m   FOV {CAMERA_FOV}°   "
          f"f={f:.1f}px   垂直半角 {half_v:.1f}°\n")
    print(f"{'俯角':>6} {'地平线v':>8} {'天空占比':>9} {'地面最近可见':>13}  判断")
    print("-" * 62)
    for pitch in (-6, -10, -14, -17, -19, -21, -23, -25):
        sky, near = analyse(pitch)
        mark = ""
        if 25.0 <= sky <= 30.0:
            mark = "← 天空在目标区间"
        print(f"{pitch:>5}° {CAMERA_HEIGHT/2 + f*math.tan(math.radians(pitch)):>8.1f} "
              f"{sky:>8.1f}% {near:>12.2f}m  {mark}")
    print(f"\n当前配置 pitch = {CAMERA_PITCH_DEG}°  → 天空 {analyse(CAMERA_PITCH_DEG)[0]:.1f}%"
          f"  近处 {analyse(CAMERA_PITCH_DEG)[1]:.2f} m")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
