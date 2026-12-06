#!/usr/bin/env python3
"""用**真实 checkpoint** 跑一次前向，报告权重加载情况与输出形状。

它与 `probe_build_windows.py` 的分工：那个只验「能不能建起来」，这个验「权重能不能载入、
载入后能不能出轨迹」。两者都不需要 CARLA。

关键点（都是踩过的）：
  * 官方 ckpt 是 DeepSpeed 格式，权重在 `ckpt["module"]` 下；也可能被包成
    `{"state_dict": ...}`。**两种都要解包**，否则 mmcv 只会打一行 missing keys 就继续，
    整个 planning head 静默保持随机 —— 模型照样出轨迹，但那些轨迹毫无意义。
  * 混合精度：VLM bf16、其余 fp32，必须 `torch.autocast`；`ego_status` 要留在 fp32，
    否则运动头报 `mat1 and mat2 must have the same dtype`。
  * 输出取 `out[0]["img_bbox"]["final_planning"]`，形状 (6, 2)，累计点，y 前向 / x 侧向。

用法：
    python probe_forward.py --repo /home/april/vla-cpu/udvla \\
        --vlm /home/april/vla-cpu/models/Qwen3-VL-2B-Instruct \\
        --ckpt /home/april/vla-cpu/models/UniDriveVLA_Stage3_Bench2drive_2B.pt \\
        --device cpu
"""
import argparse
import json
import os
import sys
import time
import traceback

#: 上次在 5090 上实测的输出，用来自检"形状是否还一样"
EXPECTED_SHAPE = [6, 2]


def unwrap_checkpoint(raw):
    """把各种包装拆成顶层 state_dict，并统一去掉 `module.` 前缀。"""
    if isinstance(raw, dict) and "state_dict" in raw:
        sd = raw["state_dict"]
    elif isinstance(raw, dict) and "module" in raw:
        sd = raw["module"]
    else:
        sd = raw
    if isinstance(sd, dict):
        sd = {k[len("module."):] if k.startswith("module.") else k: v for k, v in sd.items()}
    return sd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=os.environ.get("VLA_REPO", "/opt/vla/unidrivevla"))
    ap.add_argument("--vlm", default=os.environ.get("VLM_PRETRAINED_PATH", ""))
    ap.add_argument("--ckpt", default=None,
                    help="checkpoint 路径；省略则跳过权重加载（随机权重，只测形状/延迟/显存）")
    ap.add_argument("--device", default="cpu", choices=["cpu", "cuda"])
    ap.add_argument("--height", type=int, default=544)
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--steps", type=int, default=1)
    args = ap.parse_args()

    root = os.path.join(args.repo, "Bench2Drive")
    if not os.path.isdir(root):
        sys.exit("找不到 Bench2Drive：%s" % root)
    has_ckpt = bool(args.ckpt)
    if has_ckpt and not os.path.exists(args.ckpt):
        sys.exit("找不到 ckpt：%s" % args.ckpt)

    os.environ["VLM_PRETRAINED_PATH"] = args.vlm
    os.environ["PROJECT_DIR"] = root
    sys.path.insert(0, root)
    os.chdir(root)

    import numpy as np
    import torch
    from mmcv import Config
    from mmdet.models import build_detector

    print("== 1. 载入 checkpoint ==", flush=True)
    sd = None
    if has_ckpt:
        t0 = time.time()
        raw = torch.load(args.ckpt, map_location="cpu", mmap=True, weights_only=False)
        print("   ckpt 载入 %.1f s，顶层键：%s" % (time.time() - t0, list(raw)[:6] if isinstance(raw, dict) else type(raw)), flush=True)
        sd = unwrap_checkpoint(raw)
        print("   state_dict 张量数：%d" % len(sd), flush=True)
    else:
        print("   [跳过] 未给 --ckpt：用随机权重，只测形状/延迟/显存（这两个量与权重数值无关）", flush=True)

    print("== 2. 建模型（config 已置 use_deformable_func=False）==", flush=True)
    # 只导 models 子包：顶层 __init__ 会 `from .datasets import *`，那条链要 IPython、
    # nuscenes-devkit 等与建模无关的包。塞个假父包，让它有 __path__ 但不执行 __init__。
    import types

    projects_dir = os.path.join(root, "projects")
    if "projects" not in sys.modules:
        proj = types.ModuleType("projects")
        proj.__path__ = [projects_dir]
        sys.modules["projects"] = proj
    if "projects.mmdet3d_plugin" not in sys.modules:
        plugin = types.ModuleType("projects.mmdet3d_plugin")
        plugin.__path__ = [os.path.join(projects_dir, "mmdet3d_plugin")]
        sys.modules["projects.mmdet3d_plugin"] = plugin
    import projects.mmdet3d_plugin.models  # noqa: F401  触发注册

    cfg = Config.fromfile("projects/configs/unidrivevla_b2d_stage2_unified_2b.py")
    model = build_detector(cfg.model, train_cfg=None, test_cfg=cfg.get("test_cfg"))
    n = sum(p.numel() for p in model.parameters()) / 1e6
    print("   params = %.1f M" % n, flush=True)

    print("== 3. 加载权重 ==", flush=True)
    if sd is None:
        missing = unexpected = []
        print("   [跳过] 随机权重", flush=True)
    else:
        incompatible = model.load_state_dict(sd, strict=False)
        missing = list(incompatible.missing_keys)
        unexpected = list(incompatible.unexpected_keys)
        print("   missing=%d unexpected=%d" % (len(missing), len(unexpected)), flush=True)
    if missing[:5]:
        print("   缺的前几个：", missing[:5], flush=True)
    if unexpected[:5]:
        print("   多的前几个：", unexpected[:5], flush=True)
    # 硬门：缺失超过 100 个张量说明整块没载入（历史上 planning head 就是这么静默丢的）
    if len(missing) > 100:
        print("   [FAIL] 缺失张量过多，planning head 很可能没载入 —— 别信后面的轨迹", flush=True)
        return 1

    dev = args.device
    model = model.to(dev).eval()

    print("== 4. 构造输入并前向（device=%s, %dx%d）==" % (dev, args.width, args.height), flush=True)
    torch.manual_seed(0)
    C, H, W = 6, args.height, args.width
    inputs = dict(
        img=(torch.rand(1, C, 3, H, W) * 255.0).to(dev),
        img_metas=[{"ego_motion": np.eye(4), "T_global": np.eye(4), "T_global_inv": np.eye(4)}],
        projection_mat=torch.eye(4).repeat(1, C, 1, 1).to(dev),
        # ego_status 留在 fp32：转 bf16 会让运动头报 dtype 不匹配
        ego_status=torch.zeros(1, 6, dtype=torch.float32, device=dev),
        gt_ego_fut_cmd=torch.tensor([[1.0, 0, 0, 0, 0, 0]], device=dev),
        image_wh=torch.tensor([[[W, H]] * C], dtype=torch.float32, device=dev),
        timestamp=torch.zeros(1, device=dev),
        rescale=True,
        return_loss=False,
    )

    result = {"params_M": round(n, 1),
              # 跳过 ckpt 时这两项必须是 None，不能是 0 —— 0 会被读成"权重全载入"
              "missing": (len(missing) if sd is not None else None),
              "unexpected": (len(unexpected) if sd is not None else None),
              "weights": ("checkpoint" if sd is not None else "random"),
              "device": dev, "img_wh": [W, H]}

    def run():
        with torch.no_grad(), torch.autocast(dev, dtype=torch.bfloat16):
            return model(**inputs)

    try:
        t0 = time.time()
        out = run()
        if dev == "cuda":
            torch.cuda.synchronize()
        first = time.time() - t0
        print("   首次前向 %.1f s" % first, flush=True)
        result["first_forward_s"] = round(first, 1)

        lat = []
        for _ in range(max(args.steps - 1, 0)):
            t0 = time.time()
            out = run()
            if dev == "cuda":
                torch.cuda.synchronize()
            lat.append(round(time.time() - t0, 3))
        if lat:
            result["latency_s"] = lat
            result["latency_median_s"] = sorted(lat)[len(lat) // 2]
        if dev == "cuda":
            result["peak_vram_gb"] = round(torch.cuda.max_memory_allocated() / 1073741824, 2)

        head = out[0]["img_bbox"]
        traj = head["final_planning"]
        result["out_keys"] = list(head.keys())
        result["final_planning_shape"] = list(traj.shape)
        result["final_planning"] = traj.float().cpu().numpy().round(3).tolist()
        print("   输出 plan_keys =", result["out_keys"], flush=True)
        print("   final_planning shape =", result["final_planning_shape"], flush=True)
        print("   final_planning =", result["final_planning"], flush=True)
        print("   shape 与 5090 实测一致：" , result["final_planning_shape"] == EXPECTED_SHAPE, flush=True)
    except Exception:
        traceback.print_exc()
        return 1

    print("@@JSON@@" + json.dumps(result, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
