"""针孔相机模型：从像素几何反推距离。

用的是**地面假设**测距，不是「已知物体高度」那套：

    d = f * H / (v_bottom - v_horizon)

    f          焦距（像素）
    H          相机离地高度（米）
    v_bottom   目标框底边（与地面接触的那条边）的像素行号
    v_horizon  地平线所在的像素行号

为什么不用 ``d = f * h_real / h_px``（按物体真实高度算）：
那需要给每个类别一个真实高度（人 1.75、轿车 1.5、卡车 3.0……），
而这些常数一旦估错，误差会原样变成距离误差。地面假设只用相机自己的
几何参数，对行人和卡车一视同仁。

代价：路面不平、或者目标悬空（比如挂着的东西）会偏。第一版地图是平地，
相机也没有俯仰角，可以接受。等以后装了俯仰角，把 horizon 偏移加进来即可。

精度特性：越远越不准，误差随距离**平方**增长。60 m 处底边只离地平线
8 px；5 m 处离 100 px。所以这套方法适合在 5–20 m 的决策区间用，
不适合测远距离。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class PinholeCamera:
    """一台水平朝前、无俯仰的针孔相机。"""

    width: int
    height: int
    fov_deg: float
    height_m: float
    #: 俯仰角（度），CARLA 约定：负 = 向下看。
    #: 向下低头会把地平线往上推，近处路面因此进入画面，盲区变小。
    pitch_deg: float = 0.0

    def __post_init__(self) -> None:
        if not (0.0 < self.fov_deg < 180.0):
            raise ValueError(f"fov 必须在 (0, 180) 内，得到 {self.fov_deg}")
        if self.height_m <= 0:
            raise ValueError(f"相机高度必须为正，得到 {self.height_m}")

    @property
    def focal_px(self) -> float:
        """焦距（像素）。CARLA 的 fov 是**水平**视场角。"""
        return (self.width / 2.0) / math.tan(math.radians(self.fov_deg) / 2.0)

    @property
    def horizon_v(self) -> float:
        """地平线的像素行号。

        无俯仰时在画面中心。相机低头 θ 度时，地平线在画面里上移
        f·tan(θ) 像素（v 变小）。公式里 pitch 用 CARLA 约定（负=低头）：

            v_horizon = H/2 + f·tan(pitch)
        """
        return self.height / 2.0 + self.focal_px * math.tan(math.radians(self.pitch_deg))

    def distance_from_bottom(
        self,
        v_bottom: float,
        min_px: float = 1.5,
        max_distance_m: float = 200.0,
    ) -> Optional[float]:
        """由目标框底边推算距离（米）。

        Args:
            v_bottom: 目标框底边像素行号（图像下缘为 0、向下递增的那种坐标系）。
            min_px: 底边至少要离地平线多少像素；否则距离太大、不可信，返回 None。
            max_distance_m: 超过这个距离直接判为不可用。

        Returns:
            距离（米），或 None（无法可靠估计）。
        """
        delta = float(v_bottom) - self.horizon_v
        if delta < min_px:
            return None
        distance = self.focal_px * self.height_m / delta
        if distance > max_distance_m:
            return None
        return distance

    def bottom_for_distance(self, distance_m: float) -> float:
        """``distance_from_bottom`` 的反函数。写测试和画调试图时用。"""
        if distance_m <= 0:
            raise ValueError("distance 必须为正")
        return self.horizon_v + self.focal_px * self.height_m / distance_m
