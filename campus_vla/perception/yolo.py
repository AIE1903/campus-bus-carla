"""YOLO 检测封装。

只做「图像 → 检测框列表」，不做任何决策。

几个容易踩的点：

1. **通道顺序**：我们的 env 给的是 RGB，而 ultralytics 的 numpy 输入按
   BGR 解析（跟 cv2.imread 一致）。这里统一转一次，别在别处再转。
2. **COCO 认不出货柜**：预训练模型只有 80 类，``static.prop.container``
   不在里面。所以场景里的障碍物要换成车或行人，否则检测器「看不见」。
3. **小目标**：60 m 外的轿车只有 10 px 宽，nano 模型大概率漏检。
   决策区间在 15 m 以内，那边够大，可以接受；要更高召回就换 yolo11s。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Iterable, List, Optional, Sequence

#: COCO 里所有「可能挡路」的类。其余 74 类（冰箱、键盘、斑马……）一概忽略。
OBSTACLE_CLASSES: tuple[str, ...] = (
    "person",
    "bicycle",
    "motorcycle",
    "car",
    "bus",
    "truck",
)


@dataclass(frozen=True)
class Detection:
    """一个检测框。坐标是原图像素，左上 (x1, y1)、右下 (x2, y2)。"""

    class_id: int
    class_name: str
    confidence: float
    x1: float
    y1: float
    x2: float
    y2: float

    @property
    def width(self) -> float:
        return self.x2 - self.x1

    @property
    def height(self) -> float:
        return self.y2 - self.y1

    @property
    def center_x(self) -> float:
        return (self.x1 + self.x2) / 2.0

    @property
    def bottom(self) -> float:
        """与地面接触的那条边。测距用的是它。"""
        return self.y2


class YoloDetector:
    """Ultralytics YOLO 的薄封装。"""

    def __init__(
        self,
        weights: str = "yolo11n.pt",
        conf: float = 0.25,
        iou: float = 0.45,
        device: Optional[str] = None,
        imgsz: int = 640,
        classes: Optional[Sequence[int]] = None,
        verbose: bool = False,
    ) -> None:
        from ultralytics import YOLO  # 延迟导入：没装 ultralytics 也能 import 本包

        self.weights = weights
        self.conf = conf
        self.iou = iou
        self.device = device or ("cuda:0" if self._cuda_ok() else "cpu")
        self.imgsz = imgsz
        self.verbose = verbose

        self._model = YOLO(weights)
        self._names = self._model.names  # {id: name}

        # classes=None 表示「全都要」，由调用方自己按名字过滤
        self._classes = list(classes) if classes is not None else None

    @staticmethod
    def _cuda_ok() -> bool:
        try:
            import torch

            return bool(torch.cuda.is_available())
        except Exception:  # noqa: BLE001
            return False

    def detect(self, frame_rgb: Any) -> List[Detection]:
        """对一帧 RGB 图像做检测，返回全部检测框（未过滤类别）。"""
        import numpy as np

        if frame_rgb is None or not isinstance(frame_rgb, np.ndarray):
            raise TypeError("frame_rgb 必须是 numpy 数组")
        if frame_rgb.ndim != 3 or frame_rgb.shape[2] != 3:
            raise ValueError(f"期望 (H, W, 3)，得到 {frame_rgb.shape}")

        # RGB → BGR：ultralytics 的 numpy 输入按 BGR 解析
        bgr = frame_rgb[:, :, ::-1]

        results = self._model.predict(
            bgr,
            conf=self.conf,
            iou=self.iou,
            imgsz=self.imgsz,
            device=self.device,
            classes=self._classes,
            verbose=self.verbose,
        )
        if not results:
            return []

        boxes = results[0].boxes
        if boxes is None or len(boxes) == 0:
            return []

        detections: List[Detection] = []
        for box in boxes:
            class_id = int(box.cls.item())
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
            detections.append(
                Detection(
                    class_id=class_id,
                    class_name=str(self._names.get(class_id, class_id)),
                    confidence=float(box.conf.item()),
                    x1=x1,
                    y1=y1,
                    x2=x2,
                    y2=y2,
                )
            )
        return detections

    @staticmethod
    def filter_classes(
        detections: Iterable[Detection],
        names: Sequence[str] = OBSTACLE_CLASSES,
    ) -> List[Detection]:
        """只保留指定类别的检测结果。"""
        allowed = set(names)
        return [d for d in detections if d.class_name in allowed]
