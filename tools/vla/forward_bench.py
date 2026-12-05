import os, sys, time, json, statistics
os.environ["VLM_PRETRAINED_PATH"] = "/opt/vla/models/Qwen3-VL-2B-Instruct"
os.environ["PROJECT_DIR"] = "/opt/vla/unidrivevla/Bench2Drive"
root = "/opt/vla/unidrivevla/Bench2Drive"
sys.path.insert(0, root); os.chdir(root)

import torch, numpy as np
from mmcv import Config
import projects.mmdet3d_plugin  # noqa
from mmdet.models import build_detector

ck = torch.load("/opt/vla/models/UniDriveVLA_B2D_Base_Stage3/UniDriveVLA_Stage3_Bench2drive_2B.pt",
                map_location="cpu", mmap=True, weights_only=False)
cfg = Config.fromfile("projects/configs/unidrivevla_b2d_stage2_unified_2b.py")
model = build_detector(cfg.model, train_cfg=None, test_cfg=cfg.get("test_cfg"))
model.load_state_dict(ck["module"], strict=False)
model = model.cuda().eval()

N, H, W = 6, 544, 960
torch.manual_seed(0)
args = dict(
    img=torch.rand(1, N, 3, H, W, device="cuda") * 255.0,
    img_metas=[{"ego_motion": np.eye(4), "T_global": np.eye(4), "T_global_inv": np.eye(4)}],
    projection_mat=torch.eye(4, device="cuda").repeat(1, N, 1, 1),
    ego_status=torch.zeros(1, 6, device="cuda"),
    gt_ego_fut_cmd=torch.tensor([[1., 0, 0, 0, 0, 0]], device="cuda"),
    image_wh=torch.tensor([[[W, H]] * N], dtype=torch.float32, device="cuda"),
    timestamp=torch.zeros(1, device="cuda"),
    rescale=True, return_loss=False,
)

def run():
    with torch.no_grad(), torch.autocast("cuda", dtype=torch.bfloat16):
        return model(**args)

out = run(); torch.cuda.synchronize()          # warmup 1
lat = []
for _ in range(5):
    torch.cuda.synchronize(); t0 = time.time()
    out = run(); torch.cuda.synchronize()
    lat.append(time.time() - t0)

traj = out[0]["img_bbox"]["final_planning"]
res = {
    "latency_s": [round(x, 3) for x in lat],
    "latency_median_s": round(statistics.median(lat), 3),
    "peak_vram_gb": round(torch.cuda.max_memory_allocated() / 1073741824, 2),
    "out_keys": list(out[0]["img_bbox"].keys()),
    "final_planning_shape": list(traj.shape),
    "final_planning": traj.float().cpu().numpy().round(3).tolist(),
}
print("@@JSON@@" + json.dumps(res))
