"""离线冒烟：不接 CARLA，验 conditioning 是否真的接进去了。

三类检查：

1. **不炸**：真实 ``projection_mat`` ``(1,6,4,4)`` + 6 维 fp32 ``ego_status``
   能走完一次前向，输出 ``(6,2)``、全有限。
2. **投影有影响**：同一帧图像下，把 ``projection_mat`` 从真实值换成单位阵，
   轨迹必须变。**如果一点都不变，说明模型压根没读这个输入**，那"接了投影"
   就只是接了个摆设。
3. **ego_status 有影响**：同上，把 6 维从真实值换成全 0。

随机图像对模型输出没有意义，所以这里**不评判轨迹好坏**，只看"输入变了、
输出跟着变"这个因果链通不通。真实质量要等实机跑批。
"""

import sys
import time

import numpy as np

# 必须在 import torch 之前设：PyTorch 要求它为 CuBLAS 选定确定性的 workspace，
# 否则即使固定了 RNG，同一输入仍会有 ~0.5 m 的抖动（残差来自 CuBLAS）。
import os

os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG", ":4096:8")

sys.path.insert(0, r"C:\vla\campus_repo")

from campus_vla.sim.camera_specs import bus_camera_specs
from campus_vla.vla.unidrivevla import DEFAULT_CAMERA_ORDER
from campus_vla.vla.unidrivevla_model import UniDriveVLAPlanner

REPO = r"C:\vla\unidrivevla"
VLM = r"C:\vla\models\Qwen3-VL-2B-Instruct"
CKPT = r"C:\vla\ckpt\UniDriveVLA_Stage3_Bench2drive_2B.pt"

#: 一辆 6 m/s 巡航、轻微减速、方向盘右偏的车。
EGO = [6.0, 0.8, -0.3, 0.0, 0.0, 0.05]


def _max_abs_diff(a, b):
    return float(np.max(np.abs(np.asarray(a) - np.asarray(b))))


def main() -> int:
    planner = UniDriveVLAPlanner(
        repo=REPO,
        vlm=VLM,
        ckpt=CKPT,
        device="cuda",
        height=544,
        width=960,
        camera_specs=bus_camera_specs(),
    )

    rng = np.random.default_rng(0)
    frame = {
        name: rng.integers(0, 255, (360, 640, 3), dtype=np.uint8)
        for name in DEFAULT_CAMERA_ORDER
    }

    t0 = time.time()
    base = planner.plan([frame], instruction="", ego_status=EGO)
    print("cold load+plan seconds:", round(time.time() - t0, 2))
    print("traj shape:", base.shape, "finite:", bool(np.all(np.isfinite(base))))
    print("load_report:", planner.load_report)

    # ---- 2) 投影矩阵从真实值换回单位阵 ----
    torch = planner._torch
    real_projection = planner._projection_cache
    identity = torch.from_numpy(
        np.broadcast_to(np.eye(4), (len(DEFAULT_CAMERA_ORDER), 4, 4)).copy()[None]
    ).to(planner._device, dtype=torch.float32)
    assert not torch.allclose(real_projection, identity), "两份投影不应该相同"

    planner._projection_cache = identity
    no_proj = planner.plan([frame], instruction="", ego_status=EGO)
    planner._projection_cache = real_projection

    print()
    print("=== projection_mat: 真实值 vs 单位阵 ===")
    print("identity traj:", np.round(no_proj, 3).tolist())
    print("max |delta| (m):", round(_max_abs_diff(base, no_proj), 4))

    # ---- 3) ego_status 从真实值换成全 0 ----
    zeros = planner.plan([frame], instruction="", ego_status=[0.0] * 6)
    print()
    print("=== ego_status: 真实值 vs 全 0 ===")
    print("zeros traj:", np.round(zeros, 3).tolist())
    print("max |delta| (m):", round(_max_abs_diff(base, zeros), 4))

    # ---- 复现性：同样的输入应该给同样的输出 ----
    again = planner.plan([frame], instruction="", ego_status=EGO)
    print()
    print("repeat max |delta| (m):", round(_max_abs_diff(base, again), 6))

    warm0 = time.time()
    planner.plan([frame], instruction="", ego_status=EGO)
    print("warm plan seconds:", round(time.time() - warm0, 2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
