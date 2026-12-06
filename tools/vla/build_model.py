import os, sys, traceback
os.environ["VLM_PRETRAINED_PATH"] = "/opt/vla/models/Qwen3-VL-2B-Instruct"
os.environ["PROJECT_DIR"] = "/opt/vla/unidrivevla/Bench2Drive"
root = "/opt/vla/unidrivevla/Bench2Drive"
sys.path.insert(0, root)
os.chdir(root)

import torch
from mmcv import Config
import projects.mmdet3d_plugin  # 注册插件
from mmdet.models import build_detector

cfg = Config.fromfile("projects/configs/unidrivevla_b2d_stage2_unified_2b.py")
print("config loaded; model type =", cfg.model.get("type"))
try:
    model = build_detector(cfg.model, train_cfg=None, test_cfg=cfg.get("test_cfg"))
    n = sum(p.numel() for p in model.parameters()) / 1e6
    print("BUILD OK params_M =", round(n, 1))
except Exception as e:
    print("BUILD FAILED:", type(e).__name__)
    tb = traceback.format_exc().splitlines()
    for line in tb[-14:]:
        print("  ", line)
