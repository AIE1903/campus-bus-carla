"""感知层：把一帧图像变成「障碍物 + 距离 + 是否在车道内」。

刻意不在这里做任何决策。决策在 vla/rules.py，
这样「换检测器」和「换决策规则」是两个互不影响的轴。
"""

from .camera import PinholeCamera
from .yolo import Detection, YoloDetector

__all__ = ["Detection", "PinholeCamera", "YoloDetector"]
