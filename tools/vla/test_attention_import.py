#!/usr/bin/env python3
"""验证「免 flash-attn」补丁之后，`attention.py` 能不能在**没有 flash-attn** 的
CPU 环境里 import 并实例化 `MultiheadFlashAttention`。

这个脚本存在的理由：`tests/test_sdpa_fallback.py` 只验了 SDPA 的**数值**，
但真正会在 Windows 上第一个炸的地方是**模块级 import**（上游硬 import flash_attn）
和 `MultiheadFlashAttention.__init__` 里写死的 `device='cuda'`。两处都必须实测。

为了让注意力模块能单独加载，这里用最小桩替掉 mmcv 的五个符号
（`BaseModule` / `auto_fp16` / `deprecated_api_warning` / `build_dropout` / `ATTENTION`）。
桩只提供签名语义，**不参与任何数值计算**。

用法：
    uv run --with torch --with einops python3 test_attention_import.py
    python3 test_attention_import.py --repo /tmp/udvla-src

退出码 0 = 通过。
"""
import argparse
import importlib.util
import os
import sys
import types


def _stub_mmcv():
    """最小 mmcv 桩：只满足 attention.py 的 import 与装饰器语义。"""
    registry = {}

    class Registry(dict):
        def register_module(self, name=None, force=False, module=None):
            def _deco(cls):
                registry[cls.__name__] = cls
                return cls

            if module is not None:
                return _deco(module)
            return _deco

    import torch.nn as nn

    class BaseModule(nn.Module):
        """真实 mmcv 的 BaseModule 就是 nn.Module 的子类，桩必须照此继承，
        否则 .eval()/.parameters()/.to() 全都没有。"""

        def __init__(self, init_cfg=None):
            super().__init__()
            self.init_cfg = init_cfg

        def init_weights(self):
            return None

    def deprecated_api_warning(*args, **kwargs):
        def _deco(fn):
            return fn

        return _deco

    def auto_fp16(*args, **kwargs):
        def _deco(fn):
            return fn

        return _deco

    def build_dropout(cfg):
        import torch.nn as nn

        if isinstance(cfg, dict) and cfg.get("type") == "Dropout":
            return nn.Dropout(cfg.get("drop_prob", 0.0))
        return nn.Identity()

    mods = {
        "mmcv": types.ModuleType("mmcv"),
        "mmcv.utils": types.ModuleType("mmcv.utils"),
        "mmcv.runner": types.ModuleType("mmcv.runner"),
        "mmcv.runner.base_module": types.ModuleType("mmcv.runner.base_module"),
        "mmcv.cnn": types.ModuleType("mmcv.cnn"),
        "mmcv.cnn.bricks": types.ModuleType("mmcv.cnn.bricks"),
        "mmcv.cnn.bricks.drop": types.ModuleType("mmcv.cnn.bricks.drop"),
        "mmcv.cnn.bricks.registry": types.ModuleType("mmcv.cnn.bricks.registry"),
    }
    mods["mmcv.utils"].deprecated_api_warning = deprecated_api_warning
    mods["mmcv.runner"].auto_fp16 = auto_fp16
    mods["mmcv.runner.base_module"].BaseModule = BaseModule
    mods["mmcv.cnn.bricks.drop"].build_dropout = build_dropout
    mods["mmcv.cnn.bricks.registry"].ATTENTION = Registry()
    for name, mod in mods.items():
        sys.modules[name] = mod
    for parent, child in [
        ("mmcv", "utils"), ("mmcv", "runner"), ("mmcv", "cnn"),
        ("mmcv.runner", "base_module"), ("mmcv.cnn", "bricks"),
        ("mmcv.cnn.bricks", "drop"), ("mmcv.cnn.bricks", "registry"),
    ]:
        setattr(sys.modules[parent], child, sys.modules["%s.%s" % (parent, child)])
    return registry


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=os.environ.get("VLA_REPO", "/tmp/udvla-src"))
    args = ap.parse_args()

    path = os.path.join(args.repo, "Bench2Drive/projects/mmdet3d_plugin/models/attention.py")
    if not os.path.exists(path):
        sys.exit("找不到 %s" % path)

    try:
        import torch
        import einops  # noqa: F401  attention.py 依赖它
    except ImportError as exc:
        sys.exit("依赖缺失：%s（uv run --with torch --with einops 即可）" % exc)

    registry = _stub_mmcv()
    spec = importlib.util.spec_from_file_location("patched_attention", path)
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
    except ImportError as exc:
        if "flash_attn" in str(exc):
            print("[FAIL] 仍然硬依赖 flash_attn：%s" % exc)
            return 1
        raise

    failures = []
    if getattr(module, "FLASH_ATTN_AVAILABLE", None) is not False:
        failures.append("FLASH_ATTN_AVAILABLE 应为 False（本机没装 flash-attn）")
    print("  [ok] 模块 import 成功，FLASH_ATTN_AVAILABLE=%r" % module.FLASH_ATTN_AVAILABLE)

    attn_cls = getattr(module, "MultiheadFlashAttention", None)
    if attn_cls is None:
        failures.append("没有 MultiheadFlashAttention")
    else:
        torch.manual_seed(0)
        net = attn_cls(embed_dims=32, num_heads=4)
        net.eval()
        x = torch.randn(2, 6, 32)
        with torch.no_grad():
            out = net(x, identity=torch.zeros_like(x))
            out2 = net(x, identity=torch.zeros_like(x))
        ok = (
            tuple(out.shape) == (2, 6, 32)
            and bool(torch.isfinite(out).all())
            and torch.allclose(out, out2)
            and not next(net.parameters()).is_cuda
        )
        print("  [%s] CPU 上可构造并前向：shape=%s finite=%s 两次一致=%s 参数在 CPU=%s"
              % ("ok" if ok else "FAIL", tuple(out.shape),
                 bool(torch.isfinite(out).all()), torch.allclose(out, out2),
                 not next(net.parameters()).is_cuda))
        if not ok:
            failures.append("CPU 前向结果不符合预期")
        if "MultiheadFlashAttention" not in registry:
            failures.append("没有注册到 ATTENTION registry")
        else:
            print("  [ok] 已注册到 ATTENTION registry")

    print()
    if failures:
        for f in failures:
            print("  ! " + f)
        return 1
    print("结果：通过 —— 无 flash-attn 的 CPU 环境可 import、可实例化、可前向")
    return 0


if __name__ == "__main__":
    sys.exit(main())
