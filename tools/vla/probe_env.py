#!/usr/bin/env python3
"""环境自检（Windows/Linux 通用，不需要权重）。

检查目标：换了机器之后，第一分钟就能知道「装没装上、CUDA 通不通、bfloat16 能不能算」。
不检查模型、不读权重 —— 那是 probe_build_windows.py 的事。
"""
import sys


def main():
    ok = True
    print("== Python ==")
    print("  ", sys.version.replace("\n", " "))

    print("== torch ==")
    try:
        import torch
        print("   version", torch.__version__)
        print("   cuda   ", torch.version.cuda)
        print("   avail  ", torch.cuda.is_available())
        if torch.cuda.is_available():
            print("   device ", torch.cuda.get_device_name(0))
            print("   cap    ", torch.cuda.get_device_capability(0))
            x = torch.randn(2048, 2048, device="cuda", dtype=torch.bfloat16)
            y = x @ x
            torch.cuda.synchronize()
            print("   bf16 matmul finite:", bool(torch.isfinite(y).all()))
            free, total = torch.cuda.mem_get_info()
            print("   vram free/total GB: %.1f / %.1f" % (free / 2**30, total / 2**30))
        else:
            print("   [注意] CUDA 不可用，只能跑 CPU")
            ok = False
        if not torch.version.cuda:
            print("   [FAIL] 这是 CPU-only 的 torch（version.cuda 为空）")
            ok = False
    except Exception as exc:
        print("   [FAIL]", repr(exc))
        return 1

    print("== 其它依赖 ==")
    for name in ("torchvision", "mmcv", "mmdet", "transformers", "peft", "deepspeed", "einops"):
        try:
            mod = __import__(name)
            print("   %-13s %s" % (name, getattr(mod, "__version__", "?")))
        except Exception as exc:
            print("   %-13s [缺失] %r" % (name, exc))
            ok = False
    try:
        import flash_attn  # noqa: F401
        print("   flash_attn    已装（本方案不需要，SDPA 补丁会优先走）")
    except ImportError:
        print("   flash_attn    未装（预期）")

    print()
    print("结论：", "全部就绪" if ok else "有项目未通过，见上方 [FAIL]/[缺失]")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
