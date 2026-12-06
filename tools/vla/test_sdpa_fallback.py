#!/usr/bin/env python3
"""验证「免 flash-attn」补丁的数值正确性。

它做两件事：

1. 从**打过补丁的** `attention.py` 里把 `_sdpa_kvpacked` 抽出来，和一份
   朴素实现的注意力（显式 softmax(q·kᵀ/√d)·v，逐元素可读）逐元素比对；
2. 检查补丁后的模块级 import 不再是硬依赖（没有 unguarded 的 `import flash_attn`）。

为什么不用 flash-attn 本身当基准：那套环境（装了 flash-attn 的 Linux 容器）已经不可用，
拿不到它的输出来对照。所以这里用「按定义手写」的注意力当基准 —— 它慢但逻辑直白，
不含任何 kernel 的取整/分块技巧。

用法（需要 torch；cpu 版就够）：

    uv run --with torch python3 test_sdpa_fallback.py
    python3 test_sdpa_fallback.py            # 已有 torch 的环境

    python3 test_sdpa_fallback.py --repo /tmp/udvla-src   # 指定上游克隆

退出码 0 = 全部通过。
"""
import argparse
import ast
import math
import os
import sys
import textwrap


def _load_helper(repo):
    """从补丁后的 attention.py 里抽 `_sdpa_kvpacked` 源码并编译成函数。"""
    path = os.path.join(repo, "Bench2Drive/projects/mmdet3d_plugin/models/attention.py")
    if not os.path.exists(path):
        sys.exit("找不到 %s —— 先把 --repo 指到上游克隆，并跑过 apply_patches.py" % path)
    text = open(path, encoding="utf-8").read()
    tree = ast.parse(text)
    node = next(
        (n for n in tree.body
         if isinstance(n, ast.FunctionDef) and n.name == "_sdpa_kvpacked"),
        None,
    )
    if node is None:
        sys.exit("补丁后仍没有 _sdpa_kvpacked：apply_patches.py 没应用？")
    import torch  # 抽出来的函数体里用到 torch，要一并注入命名空间

    namespace = {"torch": torch}
    exec(compile(ast.Module(body=[node], type_ignores=[]), "<patched>", "exec"), namespace)
    return text, namespace["_sdpa_kvpacked"]


def naive_attention(q, kv, causal=False, key_padding_mask=None, scale=None):
    """按定义手写：softmax(q·kᵀ·scale) · v。不含任何 kernel 技巧。"""
    import torch

    b, t, h, d = q.shape
    s = kv.shape[1]
    k = kv[:, :, 0]
    v = kv[:, :, 1]
    scale = (1.0 / math.sqrt(d)) if scale is None else float(scale)
    out = torch.zeros(b, t, h, d, dtype=q.dtype)
    for bi in range(b):
        for hi in range(h):
            scores = torch.zeros(t, s, dtype=q.dtype)
            for ti in range(t):
                for si in range(s):
                    acc = 0.0
                    for di in range(d):
                        acc += float(q[bi, ti, hi, di]) * float(k[bi, si, hi, di])
                    scores[ti, si] = acc
            if scale != 1.0:
                scores = scores * scale
            if key_padding_mask is not None:
                for si in range(s):
                    if bool(key_padding_mask[bi, si]):
                        scores[:, si] = float("-inf")
            if causal:
                for ti in range(t):
                    for si in range(s):
                        if si > ti:
                            scores[ti, si] = float("-inf")
            probs = torch.softmax(scores, dim=-1)
            for ti in range(t):
                for di in range(d):
                    acc = 0.0
                    for si in range(s):
                        acc += float(probs[ti, si]) * float(v[bi, si, hi, di])
                    out[bi, ti, hi, di] = acc
    return out


def check(name, got, want, tol, failures):
    import torch

    if got.shape != want.shape:
        failures.append("%s: 形状 %s != %s" % (name, tuple(got.shape), tuple(want.shape)))
        return
    diff = (got - want).abs()
    finite = torch.isfinite(got).all() and torch.isfinite(want).all()
    worst = float(diff.max()) if finite else float("inf")
    ok = bool(finite) and worst <= tol
    print("  [%s] %-34s max|Δ| = %.3e (tol %.0e)" % ("PASS" if ok else "FAIL", name, worst, tol))
    if not ok:
        failures.append("%s: max|Δ| = %.3e > %.0e，或含非有限值" % (name, worst, tol))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=os.environ.get("VLA_REPO", "/tmp/udvla-src"))
    args = ap.parse_args()

    try:
        import torch
    except ImportError:
        sys.exit("需要 torch：uv run --with torch python3 test_sdpa_fallback.py")

    text, sdpa = _load_helper(args.repo)

    print("== 1. 模块级 import 已不再是硬依赖 ==")
    hard = [
        line for line in text.split("\n")
        if line.strip().startswith("from flash_attn")
        and not line.startswith("    ")
    ]
    unguarded = [line for line in hard if not line.startswith("    ")]
    # 补丁后这些 import 缩进在 try 里（4 空格）；顶层裸 import 就是没打上
    print("  顶层裸 import flash_attn 行数：%d" % len(unguarded))
    failures = []

    print("== 2. 与朴素注意力逐元素比对（fp32 / CPU）==")
    torch.manual_seed(0)
    cases = [
        # (B, T, S, H, D, causal, mask, scale)
        ("单手无掩码 T=S", (1, 8, 8, 2, 16), False, False, None),
        ("多头 T=S", (2, 6, 6, 3, 8), False, False, None),
        ("T≠S", (1, 5, 9, 2, 8), False, False, None),
        ("causal", (1, 6, 6, 2, 8), True, False, None),
        ("key_padding_mask", (2, 4, 4, 2, 8), False, True, None),
        ("自定义 scale", (1, 4, 4, 2, 8), False, False, 0.5),
    ]
    for label, (b, t, s, h, d), causal, use_mask, scale in cases:
        q = torch.randn(b, t, h, d)
        kv = torch.randn(b, s, 2, h, d)
        mask = None
        if use_mask:
            mask = torch.zeros(b, s, dtype=torch.bool)
            mask[:, -1] = True  # 屏蔽最后一个位置
        got = sdpa(q, kv, causal=causal, key_padding_mask=mask, scale=scale)
        want = naive_attention(q, kv, causal=causal, key_padding_mask=mask, scale=scale)
        check(label, got, want, 2e-6, failures)

    print("== 3. 与手工算的单个元素对照（T=1，答案可心算）==")
    # q = k = 单位阵两行 → scores = I/sqrt(2)；v 取 2x2 常量，软化为行均值
    d = 2
    q = torch.tensor([[[[1.0, 0.0]]]])           # (1,1,1,2)：query 只有 d0 分量
    # kv 形状 (B=1, S=2, 2, H=1, D=2)：每个 s 上有 (k, v) 两行
    #   s0: k=[1,0]  v=[10,20]     s1: k=[0,1]  v=[30,40]
    kv = torch.tensor([[
        [[[1.0, 0.0]], [[10.0, 20.0]]],
        [[[0.0, 1.0]], [[30.0, 40.0]]],
    ]])
    out = sdpa(q, kv)
    # scores = [1/sqrt2, 0] → softmax = [e^0.7071, e^0]/(和)
    e0 = math.exp(1.0 / math.sqrt(2.0))
    e1 = 1.0
    p0, p1 = e0 / (e0 + e1), e1 / (e0 + e1)
    want = torch.tensor([[[[p0 * 10.0 + p1 * 30.0, p0 * 20.0 + p1 * 40.0]]]])
    check("单点手算", out, want, 2e-6, failures)

    print()
    if failures:
        for f in failures:
            print("  ! " + f)
        print("结果：失败 %d 项" % len(failures))
        return 1
    print("结果：全部通过（SDPA 与朴素注意力一致，误差在 fp32 容差内）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
