#!/usr/bin/env python3
"""验证纯 torch 的 `deformable_aggregation_forward` 与 CUDA 内核语义一致。

做法：写一份**逐行照抄 kernel 的朴素实现**（四重显式循环，慢但可读），和向量化实现对比。
不拿 CUDA 版当基准 —— 那套环境已经不可用；朴素实现照 `deformable_aggregation_cuda.cu`
的公式写，不依赖任何 kernel 技巧。

用法：
    python3 test_daf_fallback.py --repo /home/april/vla-cpu/udvla
    python3 test_daf_fallback.py --file /path/to/deformable_aggregation_ext.py
"""
import argparse
import importlib.util
import math
import os
import sys


def load_impl(path):
    spec = importlib.util.spec_from_file_location("daf_impl", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.deformable_aggregation_forward


def naive_forward(mc_ms_feat, spatial_shape, scale_start_index, sampling_location, weights):
    """逐行照抄 CUDA kernel 的三重循环版本。"""
    import torch

    B, num_feat, E = mc_ms_feat.shape
    C, S = int(spatial_shape.shape[0]), int(spatial_shape.shape[1])
    A, P = int(sampling_location.shape[1]), int(sampling_location.shape[2])
    G = int(weights.shape[-1])
    epg = E // G
    out = torch.zeros(B, A, E, dtype=mc_ms_feat.dtype)

    def sample(feat, h, w, h_im, w_im, base, ch):
        h_low = math.floor(h_im)
        w_low = math.floor(w_im)
        lh = h_im - h_low
        lw = w_im - w_low
        hh, hw = 1 - lh, 1 - lw
        v = 0.0
        for (hi, wi, wgt) in ((h_low, w_low, hh * hw), (h_low, w_low + 1, hh * lw),
                              (h_low + 1, w_low, lh * hw), (h_low + 1, w_low + 1, lh * lw)):
            if 0 <= hi <= h - 1 and 0 <= wi <= w - 1:
                v += wgt * float(feat[base + hi * w + wi, ch])
        return v

    for b in range(B):
        for a in range(A):
            for p in range(P):
                for cam in range(C):
                    loc_w = float(sampling_location[b, a, p, cam, 0])
                    loc_h = float(sampling_location[b, a, p, cam, 1])
                    if not (0 < loc_w < 1 and 0 < loc_h < 1):
                        continue
                    for s in range(S):
                        h = int(spatial_shape[cam, s, 0])
                        w = int(spatial_shape[cam, s, 1])
                        start = int(scale_start_index[cam, s])
                        h_im = loc_h * h - 0.5
                        w_im = loc_w * w - 0.5
                        for ch in range(E):
                            wt = float(weights[b, a, p, cam, s, ch // epg])
                            out[b, a, ch] += sample(mc_ms_feat[b], h, w, h_im, w_im, start, ch) * wt
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=os.environ.get("VLA_REPO", "/opt/vla/unidrivevla"))
    ap.add_argument("--file", default=None)
    args = ap.parse_args()

    path = args.file or os.path.join(
        args.repo, "Bench2Drive/projects/mmdet3d_plugin/ops/deformable_aggregation_ext.py")
    if not os.path.exists(path):
        sys.exit("找不到 %s" % path)

    try:
        import torch
    except ImportError:
        sys.exit("需要 torch")

    forward = load_impl(path)
    torch.manual_seed(0)

    cases = [
        # (B, cams, scales, H, W, A, P, E, G)
        ("最小单点", 1, 1, 1, 4, 4, 2, 1, 4, 2),
        ("多尺度", 1, 2, 3, 6, 8, 3, 4, 8, 2),
        ("多相机", 2, 3, 2, 5, 7, 4, 3, 6, 3),
    ]
    failures = []
    for label, B, C, S, H, W, A, P, E, G in cases:
        feat = torch.randn(B, C * S * H * W, E)
        spatial = torch.tensor([[[H, W]] * S] * C)
        # 每段起始下标依次排开
        starts = torch.arange(C * S).reshape(C, S) * (H * W)
        loc = torch.rand(B, A, P, C, 2) * 1.2 - 0.1      # 故意有一部分落在 [0,1] 之外
        wt = torch.randn(B, A, P, C, S, G)

        got = forward(feat, spatial, starts, loc, wt)
        want = naive_forward(feat, spatial, starts, loc, wt)
        diff = (got - want).abs().max().item()
        ok = diff < 2e-5
        print("  [%s] %-10s shape=%s max|Δ|=%.3e" % ("PASS" if ok else "FAIL", label, tuple(got.shape), diff))
        if not ok:
            failures.append(label)

    print()
    if failures:
        print("失败：%s" % ", ".join(failures))
        return 1
    print("结果：向量化实现与逐行照抄 kernel 的朴素实现一致")
    return 0


if __name__ == "__main__":
    sys.exit(main())
