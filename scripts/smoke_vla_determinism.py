"""定位前向的非确定性来源。

已知：eval 模式、98 个 dropout 全在 eval，同一输入连跑 6 次末点 y 从
14.06 漂到 18.92（极差 4.9 m）。这个量级比任何 conditioning 改动的效果
都大，所以必须先搞清楚是 RNG 还是 CUDA kernel。

三条线索依次排查：

1. 每次前向之前 ``torch.manual_seed(0)`` —— 能固定就说明是 RNG；
2. ``torch.use_deterministic_algorithms(True, warn_only=True)`` —— 会点名
   哪些算子没有确定性实现；
3. ``torch.backends.cudnn.deterministic = True`` + 关 benchmark。
"""

import sys
import warnings

import numpy as np

sys.path.insert(0, r"C:\vla\campus_repo")

from campus_vla.sim.camera_specs import bus_camera_specs
from campus_vla.vla.unidrivevla import DEFAULT_CAMERA_ORDER
from campus_vla.vla.unidrivevla_model import UniDriveVLAPlanner

REPO = r"C:\vla\unidrivevla"
VLM = r"C:\vla\models\Qwen3-VL-2B-Instruct"
CKPT = r"C:\vla\ckpt\UniDriveVLA_Stage3_Bench2drive_2B.pt"
EGO = [6.0, 0.8, -0.3, 0.0, 0.0, 0.05]
ROUNDS = 4


def _run(planner, frame, torch, *, seed):
    if seed is not None:
        torch.manual_seed(seed)
        torch.cuda.manual_seed_all(seed)
    return planner.plan([frame], instruction="", ego_status=EGO)


def _report(title, runs):
    ends = np.array([r[-1] for r in runs])
    spread = float(np.max(ends[:, 1]) - np.min(ends[:, 1]))
    print("%-28s last_y=%s spread=%.4f m"
          % (title, np.round(ends[:, 1], 3).tolist(), spread))
    return spread


def main() -> int:
    planner = UniDriveVLAPlanner(
        repo=REPO, vlm=VLM, ckpt=CKPT, device="cuda", height=544, width=960,
        camera_specs=bus_camera_specs(),
    )
    torch = None  # 懒加载，预热后才可用
    rng = np.random.default_rng(0)
    frame = {
        name: rng.integers(0, 255, (360, 640, 3), dtype=np.uint8)
        for name in DEFAULT_CAMERA_ORDER
    }
    # 预热，把首次 import/建图的开销排除在外（此时 planner._torch 还是 None）。
    _run(planner, frame, None, seed=None)
    # planner._torch 是懒加载的，预热之后才不是 None。
    torch = planner._torch

    print("=== 1) baseline (no intervention) ===")
    runs = [_run(planner, frame, torch, seed=None) for _ in range(ROUNDS)]
    _report("baseline", runs)

    print()
    print("=== 2) manual_seed(0) before every forward ===")
    runs = [_run(planner, frame, torch, seed=0) for _ in range(ROUNDS)]
    _report("seeded", runs)

    print()
    print("=== 3) deterministic algorithms (warn_only) ===")
    try:
        torch.use_deterministic_algorithms(True, warn_only=True)
    except Exception as exc:  # noqa: BLE001 - 老版本签名不同
        print("use_deterministic_algorithms 不可用:", exc)
    torch.backends.cudnn.deterministic = True
    torch.backends.cudnn.benchmark = False
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        runs = [_run(planner, frame, torch, seed=None) for _ in range(ROUNDS)]
    _report("deterministic", runs)
    seen = set()
    for item in caught:
        text = str(item.message)
        if "deterministic" in text.lower() or "non-deterministic" in text.lower():
            if text not in seen:
                seen.add(text)
                print("  [warn]", text[:220])
    if not seen:
        print("  no non-deterministic operator warning")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
