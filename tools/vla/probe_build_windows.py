#!/usr/bin/env python3
"""建模型探针：**不需要权重**就能验证整条 import 链在 Windows 上通不通。

为什么能不要权重：上游是 `Qwen3VLForConditionalGeneration(config=...)` 构造之后
`load_state_dict(state_dict, strict=False)`。`*.safetensors` 用 glob 找，找不到就是空 dict，
空 dict + `strict=False` = **保持随机初始化**，不会报错。所以只要目录里有
tokenizer / preprocessor 那几个 json，`AutoProcessor.from_pretrained` 就能过。

这一步验的是（按失败概率从高到低）：
  1. mmcv（无 ops 版）能不能被 `projects.mmdet3d_plugin` 正常 import；
  2. 没有 flash_attn 时 `attention.py` 的 SDPA 补丁是否生效；
  3. config 里 `use_deformable_func` 是否已置 False（否则会去 import CUDA 扩展）；
  4. transformers 的 qwenvl3 替换件是否覆盖到位；
  5. 整个 detector 能不能 build 出来、参数量对不对。

用法（在库根跑，VLA_REPO / VLM_PRETRAINED_PATH 可用环境变量覆盖）：

    python probe_build_windows.py --repo C:\\vla\\unidrivevla --vlm C:\\vla\\models\\Qwen3-VL-2B-Instruct
    python probe_build_windows.py --config projects/configs/unidrivevla_b2d_stage2_unified_2b.py
"""
import argparse
import os
import sys
import traceback


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=os.environ.get("VLA_REPO", r"C:\vla\unidrivevla"))
    ap.add_argument("--vlm", default=os.environ.get("VLM_PRETRAINED_PATH",
                                                    r"C:\vla\models\Qwen3-VL-2B-Instruct"))
    ap.add_argument("--config", default="projects/configs/unidrivevla_b2d_stage2_unified_2b.py")
    args = ap.parse_args()

    root = os.path.join(args.repo, "Bench2Drive")
    if not os.path.isdir(root):
        sys.exit("找不到 Bench2Drive：%s" % root)

    os.environ["VLM_PRETRAINED_PATH"] = args.vlm
    os.environ["PROJECT_DIR"] = root
    sys.path.insert(0, root)
    os.chdir(root)

    print("== 0. 依赖探针 ==")
    try:
        import torch
        print("  torch", torch.__version__, "cuda", torch.version.cuda,
              "avail", torch.cuda.is_available())
    except Exception as exc:
        sys.exit("  torch 导入失败：%r" % (exc,))
    for name in ("mmcv", "mmdet", "transformers"):
        try:
            mod = __import__(name)
            print("  %-12s %s" % (name, getattr(mod, "__version__", "?")))
        except Exception as exc:
            sys.exit("  %s 导入失败：%r" % (name, exc))
    try:
        import flash_attn  # noqa: F401
        print("  flash_attn 已安装（本机不需要它，补丁会优先走 SDPA）")
    except ImportError:
        print("  flash_attn 未安装（预期）")

    print("== 1. config ==")
    from mmcv import Config
    cfg = Config.fromfile(args.config)
    flag = cfg.get("use_deformable_func")
    print("  use_deformable_func =", flag)
    if flag is not False:
        print("  [FAIL] 应为 False（config-torch-deform-attn 补丁没打上？"
              "否则会去 import deformable_aggregation 的 CUDA 扩展）")
        return 1

    print("== 2. 插件注册（只导 models 子包，绕开 datasets）==")
    # 为什么绕：projects.mmdet3d_plugin/__init__.py 会 `from .datasets import *`，
    # 那条链要 IPython、nuscenes-devkit、laszip 等**与建模型无关**的包，
    # 其中 laszip 在 py3.10 没有轮子。建模只需要 models/__init__.py 里的注册。
    # 做法：先塞一个假的父包进 sys.modules，让它有 __path__ 但**不执行**真正的 __init__。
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
    try:
        import projects.mmdet3d_plugin.models  # noqa: F401
    except Exception:
        print("  [FAIL] models 子包 import 失败：")
        traceback.print_exc()
        return 1
    from projects.mmdet3d_plugin.models import attention as attn_mod  # noqa: E402
    print("  FLASH_ATTN_AVAILABLE =", getattr(attn_mod, "FLASH_ATTN_AVAILABLE", "缺失"))
    if not hasattr(attn_mod, "_sdpa_kvpacked"):
        print("  [FAIL] 没有 _sdpa_kvpacked，SDPA 补丁没生效")
        return 1

    print("== 3. build_detector（随机权重，不读 ckpt）==")
    from mmdet.models import build_detector
    try:
        model = build_detector(cfg.model, train_cfg=None, test_cfg=cfg.get("test_cfg"))
    except Exception:
        print("  [FAIL] 构建失败：")
        traceback.print_exc()
        return 1
    n = sum(p.numel() for p in model.parameters()) / 1e6
    print("  BUILD OK  params = %.1f M" % n)
    print("  dtype =", next(model.parameters()).dtype)

    print("== 4. 结论 ==")
    print("  import 链通。下一步才是下权重（Qwen3-VL-2B 约 4 GB + stage3 ckpt 约 5.9 GB）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
