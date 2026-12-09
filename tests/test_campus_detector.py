from types import SimpleNamespace

import numpy as np
import pytest

from campus_vla.perception.campus_detector import CampusDetector


class ResultRows(list):
    def detach(self):
        return self

    def cpu(self):
        return self

    def tolist(self):
        return list(self)


class BatchProbe:
    def __init__(self, scale):
        self.scale = scale
        self.calls = []

    def predict(self, images, **options):
        self.calls.append(options)
        full, crop = images
        # The crop interior should come from x=320..960 reference pixels.
        assert tuple(full[0, 0]) == (30, 20, 10)
        assert tuple(crop[crop.shape[0]//2, crop.shape[1]//2]) == (60, 50, 40)
        assert full.shape == crop.shape
        # The duplicate is contained in the full person, whereas the second small
        # person is only detected in the far view. The tall/edge and bus crops drop.
        whole = [[340, 111, 350, 141, .64, 0], [520, 110, 600, 200, .75, 5]]
        crops = [[20, 15, 30, 45, .8, 0], [45, 25, 56, 46, .5, 0],
                 [1, 20, 9, 35, .7, 0], [50, 25, 72, 90, .6, 0], [60, 25, 75, 48, .9, 5]]

        def result(rows, scale):
            values = ResultRows([[*(v * scale for v in row[:4]), *row[4:]] for row in rows])
            return SimpleNamespace(names={0: "person", 5: "bus"}, boxes=SimpleNamespace(data=values))

        return [result(whole, self.scale), result(crops, self.scale * 2)]


@pytest.mark.parametrize("width,height,imgsz", [(1280, 720, None), (1920, 1080, None), (1280, 720, 1920)])
def test_native_view_batch_and_merge(width, height, imgsz):
    detector = CampusDetector.__new__(CampusDetector)
    detector.device, detector.imgsz = "cpu", imgsz
    detector.model = BatchProbe(width / 1280)
    rgb = np.empty((height, width, 3), dtype=np.uint8)
    rgb[:] = [10, 20, 30]
    rgb[height//4:height//2, width//3:2*width//3] = [40, 50, 60]
    detections = detector.detect(rgb)
    assert [d["label"] for d in detections] == ["person", "bus", "person"]
    assert [d["score"] for d in detections] == [.64, .75, .5]
    np.testing.assert_allclose(detections[-1]["box"], np.array([365, 121, 376, 142]) * width / 1280)
    assert len(detector.model.calls) == 1
    assert detector.model.calls[0] == {
        "device": "cpu", "imgsz": imgsz or width, "conf": 0.25, "iou": 0.45,
        "rect": True, "half": False, "verbose": False,
    }


def test_weights_checked_before_loading_model(tmp_path):
    wrong = tmp_path / "yolo11n.pt"
    with pytest.raises(FileNotFoundError):
        CampusDetector(wrong)
    wrong.write_bytes(b"wrong checkpoint")
    with pytest.raises(ValueError, match="SHA256"):
        CampusDetector(wrong)
