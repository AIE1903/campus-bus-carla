"""在录好的图像上重跑检测并画框，用于肉眼验收和报告配图。

    python scripts/annotate_run.py                 # 最新一次
    python scripts/annotate_run.py runs/xxxx --every 40

产物在 runs/<run_id>/annotated/，文件名带帧号。
图上标注：检测框 + 类别/置信度 + 感知距离；右上角给出真值距离和状态，
底部画车道 ROI 与地平线，方便一眼看出测距的几何假设。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from campus_vla.config import CAMERA_FOV, CAMERA_HEIGHT, CAMERA_WIDTH, CAMERA_Z, RUNS_DIR  # noqa: E402
from campus_vla.perception.camera import PinholeCamera  # noqa: E402
from campus_vla.perception.yolo import YoloDetector  # noqa: E402

GREEN = (0, 200, 0)
YELLOW = (0, 220, 220)
RED = (0, 0, 255)


def main() -> int:
    parser = argparse.ArgumentParser(description="给录制图像画检测框")
    parser.add_argument("run_dir", nargs="?", default=None)
    parser.add_argument("--every", type=int, default=40, help="每 N 帧画一张")
    parser.add_argument("--weights", default="yolo11n.pt")
    args = parser.parse_args()

    run_dir = Path(args.run_dir) if args.run_dir else sorted(
        p for p in RUNS_DIR.iterdir() if (p / "frames.jsonl").exists()
    )[-1]
    records = [
        json.loads(line)
        for line in (run_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]

    camera = PinholeCamera(CAMERA_WIDTH, CAMERA_HEIGHT, CAMERA_FOV, CAMERA_Z)
    detector = YoloDetector(weights=args.weights)
    out_dir = run_dir / "annotated"
    out_dir.mkdir(parents=True, exist_ok=True)

    drawn = 0
    for index, rec in enumerate(records):
        if index % args.every or not rec.get("image_file"):
            continue

        path = run_dir / rec["image_file"]
        image = cv2.imread(str(path))          # BGR
        if image is None:
            continue
        rgb = image[:, :, ::-1]                 # 检测器要 RGB
        detections = detector.detect(rgb)

        for det in detections:
            estimate = camera.distance_from_bottom(det.bottom)
            is_obstacle = det.class_name in ("person", "bicycle", "motorcycle", "car", "bus", "truck")
            color = GREEN if is_obstacle else YELLOW
            cv2.rectangle(image, (int(det.x1), int(det.y1)), (int(det.x2), int(det.y2)), color, 2)
            label = f"{det.class_name} {det.confidence:.2f}"
            if estimate:
                label += f" {estimate:.1f}m"
            cv2.putText(image, label, (int(det.x1), max(int(det.y1) - 6, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)

        # 车道 ROI（左右边界）与地平线
        for fx in (0.30, 0.70):
            x = int(CAMERA_WIDTH * fx)
            cv2.line(image, (x, 0), (x, CAMERA_HEIGHT), (120, 120, 120), 1)
        cv2.line(image, (0, int(camera.horizon_v)), (CAMERA_WIDTH, int(camera.horizon_v)), (160, 160, 160), 1)

        truth = rec.get("nearest_distance_m")
        header = (
            f"frame {index}  truth={truth:.1f}m" if truth is not None else f"frame {index}  truth=-"
        )
        header += f"  state={rec.get('state')}"
        cv2.putText(image, header, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, RED, 2, cv2.LINE_AA)

        cv2.imwrite(str(out_dir / f"{index:06d}.jpg"), image)
        drawn += 1

    print(f"画了 {drawn} 张 → {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
