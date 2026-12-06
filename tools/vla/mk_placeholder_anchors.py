#!/usr/bin/env python3
"""写**形状正确、数值随机**的占位锚点，只为一件事：让 `build_detector` 能建起来。

真正的锚点是从官方 checkpoint 里导出的（见 `mk_anchors.py`，那三个
`planning_head.unified_decoder.*.anchor` 键）。没有权重时，建模型只需要文件存在、
形状对得上 —— 数值对不对与 build 无关。

⚠️ **真实推理前必须换成真锚点**：锚点决定轨迹先验，用随机锚点出来的轨迹整体偏，
而且从结果上几乎看不出来（这正是 `docs/vla-step1.md` §7 强调过的）。

用法：
    python mk_placeholder_anchors.py --repo C:\\vla\\unidrivevla
    python mk_placeholder_anchors.py --repo /home/april/vla-cpu/udvla --force
"""
import argparse
import os
import sys

#: 与官方 config 里 anchor_paths / plan_anchor_types 对应。
SHAPES = {
    "b2d_det_900.npy": (900, 11),
    "b2d_map_100.npy": (100, 40),
    "b2d_motion_6.npy": (9, 6, 6, 2),
    "b2d_plan_spat_6x8_2m.npy": (48, 6, 2),
    "b2d_plan_spat_6x8_5m.npy": (48, 6, 2),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=os.environ.get("VLA_REPO", "/opt/vla/unidrivevla"))
    ap.add_argument("--force", action="store_true", help="覆盖已存在的文件")
    args = ap.parse_args()

    try:
        import numpy as np
    except ImportError:
        sys.exit("需要 numpy")

    out = os.path.join(args.repo, "Bench2Drive", "data", "kmeans")
    os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(0)
    wrote = 0
    for name, shape in SHAPES.items():
        path = os.path.join(out, name)
        if os.path.exists(path) and not args.force:
            print("  跳过（已存在）", name)
            continue
        np.save(path, rng.normal(0, 0.1, size=shape).astype(np.float32))
        print("  占位", name, shape)
        wrote += 1
    print("共写 %d 个占位锚点到 %s" % (wrote, out))
    print("提醒：真实推理前用 mk_anchors.py 从 checkpoint 导出真锚点覆盖它们。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
