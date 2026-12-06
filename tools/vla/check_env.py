#!/usr/bin/env python3
"""一条命令自检 VLA 推理环境。

用法：
    python check_env.py            # 人读的表格
    python check_env.py --json     # 机器读

约定（和 tools/vla/setup_env.sh 一致）：
    WORK=/opt/vla
    ENV=$WORK/env39          （python 3.9 + torch cu128 + 全套扩展）
    REPO=$WORK/unidrivevla   （上游 xiaomi-research/unidrivevla）
    MODELS=$WORK/models      （官方权重 + Qwen3-VL-2B 底座）
    CARLA=$WORK/carla-0.9.15 （闭环用，可选）

退出码：0 = 关键项全过；1 = 有关键项失败。
"""
import argparse
import json
import os
import sys

WORK = os.environ.get("VLA_WORK", "/opt/vla")
ENV_PY = os.path.join(WORK, "env39", "bin", "python")
REPO = os.path.join(WORK, "unidrivevla")
B2D = os.path.join(REPO, "Bench2Drive")
MODELS = os.path.join(WORK, "models")
CARLA = os.path.join(WORK, "carla-0.9.15")

results = []


def record(name, ok, detail="", critical=True):
    results.append({"name": name, "ok": bool(ok), "detail": str(detail), "critical": critical})
    return ok


def check_paths():
    record("repo 在", os.path.isdir(B2D), B2D)
    weights = {
        "Stage3 权重（顶层 state_dict，mmcv 才吃得下）":
            os.path.join(MODELS, "unidrivevla_b2d_stage3_plain.pth"),
        "Qwen3-VL-2B 底座": os.path.join(MODELS, "Qwen3-VL-2B-Instruct", "config.json"),
    }
    for label, p in weights.items():
        ok = os.path.exists(p)
        size = f"{os.path.getsize(p)/1073741824:.2f} GB" if ok else "缺失"
        record(label, ok, f"{p} ({size})")

    kmeans = os.path.join(B2D, "data", "kmeans")
    anchors = ["b2d_det_900.npy", "b2d_map_100.npy", "b2d_motion_6.npy"]
    for a in anchors:
        p = os.path.join(kmeans, a)
        record(f"锚点 {a}", os.path.exists(p), p)

    record("CARLA 0.9.15（闭环才需要）", os.path.isdir(CARLA), CARLA, critical=False)


def check_runtime():
    """在子进程里验，避免把当前解释器的环境混进来。"""
    import subprocess
    if not os.path.exists(ENV_PY):
        record("推理环境 python", False, ENV_PY)
        return
    code = r'''
import json, sys
out = {}
out["python"] = sys.version.split()[0]
try:
    import torch
    out["torch"] = torch.__version__
    out["cuda"] = torch.version.cuda
    out["cuda_available"] = bool(torch.cuda.is_available())
    if torch.cuda.is_available():
        out["gpu"] = torch.cuda.get_device_name(0)
        out["capability"] = list(torch.cuda.get_device_capability(0))
        x = torch.randn(1024, 1024, device="cuda", dtype=torch.bfloat16)
        y = x @ x
        torch.cuda.synchronize()
        out["matmul"] = bool(torch.isfinite(y).all())
except Exception as e:
    out["torch_error"] = repr(e)
try:
    import mmcv, mmdet, mmdet3d
    out["mmcv"] = mmcv.__version__
    out["mmdet"] = mmdet.__version__
    out["mmdet3d"] = mmdet3d.__version__
    from mmcv.ops import nms
    out["mmcv_ops"] = True
except Exception as e:
    out["mmcv_error"] = repr(e)
try:
    import flash_attn
    from flash_attn import flash_attn_varlen_kvpacked_func
    out["flash_attn"] = flash_attn.__version__
except Exception as e:
    out["flash_attn_error"] = repr(e)
try:
    import transformers
    out["transformers"] = transformers.__version__
except Exception as e:
    out["transformers_error"] = repr(e)
print("@@JSON@@" + json.dumps(out))
'''
    p = subprocess.run([ENV_PY, "-c", code], capture_output=True, text=True)
    line = [l for l in p.stdout.splitlines() if l.startswith("@@JSON@@")]
    if not line:
        record("推理环境可执行", False, (p.stderr or p.stdout)[-300:])
        return
    d = json.loads(line[0][len("@@JSON@@"):])
    record("python", True, d.get("python"))
    record("torch", "torch" in d, f"{d.get('torch')} / cu{d.get('cuda')}")
    record("CUDA 可用", d.get("cuda_available"), d.get("gpu", ""))
    record("compute capability = (12, 0)（sm_120）", d.get("capability") == [12, 0], d.get("capability"))
    record("bf16 matmul", d.get("matmul"), "")
    record("mmcv", "mmcv" in d, f"{d.get('mmcv')} / mmdet {d.get('mmdet')} / mmdet3d {d.get('mmdet3d')}")
    record("mmcv.ops 可用", d.get("mmcv_ops"), d.get("mmcv_error", ""))
    record("flash-attn", "flash_attn" in d, d.get("flash_attn") or d.get("flash_attn_error", ""))
    record("transformers", "transformers" in d, d.get("transformers") or d.get("transformers_error", ""))


def check_op_and_model():
    """自定义算子 + 模型能否建起来（最贵的一步，用 --quick 可跳过）。"""
    import subprocess
    code = r'''
import sys, json
sys.path.insert(0, "%s")
out = {}
try:
    import torch
    import deformable_aggregation_ext as ext
    B, C, H, W, ncam = 1, 32, 50, 100, 6
    feat = torch.randn(B, ncam * H * W, C, device="cuda")
    ss = torch.tensor([[H, W]] * ncam, device="cuda", dtype=torch.int32).unsqueeze(0)
    step = torch.tensor([[H * W]] * ncam, device="cuda", dtype=torch.int32).unsqueeze(0)
    ssi = torch.cat([torch.zeros_like(step[:, :1]), step[:, :-1]], 1).cumsum(1).int()
    loc = torch.rand(B, 64, 4, 1, ncam, 2, device="cuda"); loc[..., 0] *= W; loc[..., 1] *= H
    w = torch.randn(B, 64, 4, 1, ncam, C, device="cuda")
    o = ext.deformable_aggregation_forward(feat, ss, ssi, loc, w)
    torch.cuda.synchronize()
    out["op"] = list(o.shape)
    out["op_ok"] = bool(torch.isfinite(o).all())
except Exception as e:
    out["op_error"] = repr(e)
print("@@JSON@@" + json.dumps(out))
''' % os.path.join(B2D, "projects", "mmdet3d_plugin", "ops")
    p = subprocess.run([ENV_PY, "-c", code], capture_output=True, text=True)
    line = [l for l in p.stdout.splitlines() if l.startswith("@@JSON@@")]
    if not line:
        record("自定义算子", False, (p.stderr or p.stdout)[-300:])
        return
    d = json.loads(line[0][len("@@JSON@@"):])
    record("deformable_aggregation（sm_120）", d.get("op_ok"), d.get("op") or d.get("op_error", ""))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--quick", action="store_true", help="跳过自定义算子实测")
    args = ap.parse_args()

    check_paths()
    check_runtime()
    if not args.quick:
        check_op_and_model()

    failed = [r for r in results if r["critical"] and not r["ok"]]
    if args.json:
        print(json.dumps({"ok": not failed, "results": results}, ensure_ascii=False, indent=2))
    else:
        width = max(len(r["name"]) for r in results)
        for r in results:
            flag = "PASS" if r["ok"] else ("FAIL" if r["critical"] else "warn")
            print(f"  [{flag}] {r['name']:<{width}}  {r['detail']}")
        print()
        print("全部通过" if not failed else f"有 {len(failed)} 项失败")
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
