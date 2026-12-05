import os, numpy as np, torch
ck = torch.load("/opt/vla/models/UniDriveVLA_B2D_Base_Stage3/UniDriveVLA_Stage3_Bench2drive_2B.pt",
                map_location="cpu", mmap=True, weights_only=False)
m = ck["module"]
d = "/opt/vla/unidrivevla/Bench2Drive/data/kmeans"
os.makedirs(d, exist_ok=True)
pairs = [
    ("planning_head.unified_decoder.det_instance_bank.anchor", "b2d_det_900.npy"),
    ("planning_head.unified_decoder.map_instance_bank.anchor", "b2d_map_100.npy"),
    ("planning_head.unified_decoder.motion_anchor",            "b2d_motion_6.npy"),
]
for key, name in pairs:
    a = m[key].float().cpu().numpy()
    np.save(os.path.join(d, name), a)
    print("SAVED", name, a.shape, a.dtype)
