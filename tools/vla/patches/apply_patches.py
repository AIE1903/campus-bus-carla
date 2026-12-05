#!/usr/bin/env python3
"""把 VLA 推理侧对上游的全部本地改动，做成幂等可应用的补丁。

为什么要这个文件：这套环境在一个临时容器里搭起来时，有 5 处改动是「必须但不写在
上游文档里」的，其中 checkpoint 那一处**会静默失效**（模型照样跑，但跑的是随机初始化的
planning head），踩了整整几轮。把这些改动收在这里，换机器时一次应用，且能 --revert 回到
干净的上游代码，方便对比。

用法：
    python3 apply_patches.py --repo /opt/vla/unidrivevla           # 应用全部
    python3 apply_patches.py --repo /opt/vla/unidrivevla --list    # 只看有哪些
    python3 apply_patches.py --repo /opt/vla/unidrivevla --revert  # 全部撤销

每一处补丁都带 `NOTE(vla-patch)` 标记，重复执行会跳过已应用的部分。
"""
import argparse
import os
import sys

AGENT = "Bench2Drive/bench2drive/leaderboard/team_code/unidrivevla_b2d_agent.py"
ROUTE_PARSERS = [
    "Bench2Drive/bench2drive/leaderboard/leaderboard/utils/route_parser.py",
    "Bench2Drive/bench2drive/scenario_runner/srunner/tools/route_parser.py",
    "Bench2Drive/bench2drive/scenario_runner/srunner/tools/scenario_parser.py",
]

# ---------------------------------------------------------------- 补丁定义
PATCHES = []


def patch(name, file, original, patched, why):
    """marker 用来判「是否已应用」：只看 patched 整体是否还在会被上下文变化骗到，
    所以从 patched 里抽一小段独一无二的标记串。"""
    idx = patched.find("NOTE(vla-patch):")
    marker = patched[idx:idx + 45] if idx >= 0 else patched[:45]
    PATCHES.append(dict(name=name, file=file, original=original,
                        patched=patched, why=why, marker=marker))


# 1. py3.9 兼容：Element.getchildren() 在 3.9 被移除，官方代码里还有 3 处
for f in ROUTE_PARSERS:
    patch(
        "py39-getchildren",
        f,
        "                for elem in scenario.getchildren():",
        "                for elem in list(scenario):  # NOTE(vla-patch): py3.9 移除了 getchildren()",
        "Bench2Drive 的 leaderboard/scenario_runner 按 py3.8 写的，py3.9 起 Element 没有 getchildren()。",
    )

# 2. 关键：checkpoint 解包。包装过的 ckpt 会让 mmcv 静默跳过整个 planning head
patch(
    "agent-load-checkpoint",
    AGENT,
    """        if self.ckpt_path is not None:
            checkpoint = load_checkpoint(self.model, self.ckpt_path, map_location='cpu')
""",
    """        if self.ckpt_path is not None:
            # NOTE(vla-patch): 官方 released ckpt 是 DeepSpeed 格式（权重在 module 下），
            # 也可能被外面包成 {"state_dict": ...}。这两种交给 mmcv 的 load_checkpoint 都只
            # 会打一行 missing keys 就继续，整个 planning head 保持随机初始化 —— 模型照样出
            # 轨迹，但那些轨迹毫无意义。这里统一解包、显式报告 missing/unexpected 并硬失败。
            _raw = torch.load(self.ckpt_path, map_location="cpu", weights_only=False)
            if isinstance(_raw, dict) and "state_dict" in _raw:
                _sd = _raw["state_dict"]
            elif isinstance(_raw, dict) and "module" in _raw:
                _sd = _raw["module"]
            else:
                _sd = _raw
            if isinstance(_sd, dict):
                _sd = {k[len("module."):] if k.startswith("module.") else k: v for k, v in _sd.items()}
            _missing, _unexpected = self.model.load_state_dict(_sd, strict=False)
            print("[vla-patch] checkpoint: %d 个张量, missing=%d, unexpected=%d"
                  % (len(_sd), len(_missing), len(_unexpected)))
            if len(_missing) > 100:
                raise RuntimeError(
                    "[vla-patch] checkpoint 疑似没加载上（missing=%d）—— 拒绝用随机权重跑评测"
                    % len(_missing))
""",
    "这是最贵的一处：不修的话模型会以随机 head 跑完全程，结果看起来像'模型很笨'。",
)

# 3. 混合精度：模型 VLM 是 bf16、其余 fp32，agent 调用时没有 autocast
patch(
    "agent-bf16-autocast",
    AGENT,
    """        # Run model - UniDriveVLA uses the same interface
        outputs = self.model(
            img=inputs['img'],
            img_metas=inputs['img_metas'],
            projection_mat=inputs['projection_mat'],
            ego_status=inputs.get('ego_status'),
            gt_ego_fut_cmd=inputs['gt_ego_fut_cmd'],
            image_wh=inputs['image_wh'],
            timestamp=inputs['timestamp'],
            rescale=True,
            return_loss=False,
        )
""",
    """        # Run model - UniDriveVLA uses the same interface
        # NOTE(vla-patch): 模型是混合精度（VLM bf16 + 其余 fp32），官方训练用 deepspeed bf16。
        # 推理侧不套 autocast 会在 motion head 报 mat1/mat2 dtype 不匹配。
        with torch.autocast("cuda", dtype=torch.bfloat16, enabled=torch.cuda.is_available()):
            outputs = self.model(
                img=inputs['img'],
                img_metas=inputs['img_metas'],
                projection_mat=inputs['projection_mat'],
                ego_status=inputs.get('ego_status'),
                gt_ego_fut_cmd=inputs['gt_ego_fut_cmd'],
                image_wh=inputs['image_wh'],
                timestamp=inputs['timestamp'],
                rescale=True,
                return_loss=False,
            )
""",
    "dtype 不匹配会在第一个 tick 直接崩，好排查；但如果被 try/except 吞掉就会变成'车不动'。",
)

# 4. 一次性种子：规划头是 flow-matching 随机采样
patch(
    "agent-seed",
    AGENT,
    """    def setup(self, path_to_conf_file):
        self.device = "cuda"
""",
    """    def setup(self, path_to_conf_file):
        self.device = "cuda"
        # NOTE(vla-patch): 规划头是 flow-matching 采样（num_sample_steps=10），每次调用重抽噪声。
        # 只在初始化种一次，保持帧间自然采样 —— 实测「每 tick 都种同一个 seed」反而更差：
        # 同一份噪声被逐帧重放，一个错误偏置会被反复执行，车会一路顶墙。
        torch.manual_seed(0)
""",
    "可复现性用。注意别改成每 tick 固定 seed。",
)

# 5a. 诊断钩子：dump 首帧输入（必须在模型调用之前）
patch(
    "agent-instrument-dump",
    AGENT,
    """        # Run model - UniDriveVLA uses the same interface
""",
    """        # NOTE(vla-patch): AGENT_DUMP=<dir> 时把第 0 帧的模型输入存下来，供离线复现
        try:
            import os as _os, numpy as _np
            if _os.environ.get('AGENT_DUMP') and int(self.step) == 0:
                _d = _os.environ['AGENT_DUMP']
                _os.makedirs(_d, exist_ok=True)
                _np.save(_os.path.join(_d, 'img.npy'),
                         _np.stack([x.detach().cpu().numpy() if hasattr(x, 'detach') else _np.asarray(x)
                                    for x in inputs['img']]))
                for _k in ('projection_mat', 'ego_status', 'gt_ego_fut_cmd', 'image_wh', 'timestamp'):
                    _v = inputs.get(_k)
                    if _v is None:
                        continue
                    if hasattr(_v, 'detach'):
                        _v = _v.detach().cpu().numpy()
                    _np.save(_os.path.join(_d, _k + '.npy'), _np.asarray(_v))
                try:
                    import pickle as _pk
                    _mets = inputs.get('img_metas')
                    if hasattr(_mets, 'data'):
                        _mets = _mets.data
                    with open(_os.path.join(_d, 'img_metas.pkl'), 'wb') as _pf:
                        _pk.dump(_mets, _pf)
                except Exception as _e2:
                    open(_os.path.join(_d, 'metas_err.txt'), 'w').write(repr(_e2))
                with open(_os.path.join(_d, 'meta.txt'), 'w') as _f:
                    _f.write('step=%s command=%s' % (self.step, command))
        except Exception:
            pass

        # Run model - UniDriveVLA uses the same interface
""",
    "诊断用，默认不生效（不设 AGENT_DUMP 就跳过）。漂移复现靠它。",
)

# 5b. 诊断钩子：逐步 trace（必须在控制量算完之后）
patch(
    "agent-instrument-trace",
    AGENT,
    """        metric_info = self.get_metric_info()
        self.metric_info[self.step] = metric_info
""",
    """        # NOTE(vla-patch): AGENT_TRACE=<file> 时逐步记录控制量与模型预测，用来看车为什么不动
        try:
            import os as _os2
            _trace = _os2.environ.get('AGENT_TRACE')
            if _trace:
                _rec = {'step': int(self.step), 'speed': float(ego_speed),
                        'command': int(command), 'steer': float(control.steer),
                        'throttle': float(control.throttle), 'brake': float(control.brake),
                        'plan_last': (pred_temp_traj[-1].tolist()
                                      if hasattr(pred_temp_traj, '__getitem__') else None)}
                with open(_trace, 'a') as _f2:
                    _f2.write(json.dumps(_rec) + chr(10))
        except Exception:
            pass

        metric_info = self.get_metric_info()
        self.metric_info[self.step] = metric_info
""",
    "诊断用，默认不生效。放这里是因为要用到已经算好的 control / pred_temp_traj。",
)


# ---------------------------------------------------------------- 执行
def apply_one(repo, p, revert=False):
    path = os.path.join(repo, p["file"])
    if not os.path.exists(path):
        return "MISSING", path
    with open(path, encoding="utf-8") as f:
        text = f.read()
    if revert:
        if p["marker"] not in text:
            return "ALREADY", path
        if p["patched"] not in text:
            return "NOANCHOR", path
        with open(path, "w", encoding="utf-8") as f:
            f.write(text.replace(p["patched"], p["original"], 1))
        return "REVERTED", path

    if p["marker"] in text:
        return "ALREADY", path
    if p["original"] not in text:
        return "NOANCHOR", path
    with open(path, "w", encoding="utf-8") as f:
        f.write(text.replace(p["original"], p["patched"], 1))
    return "APPLIED", path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=os.environ.get("VLA_REPO", "/opt/vla/unidrivevla"))
    ap.add_argument("--revert", action="store_true")
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()

    if args.list:
        for p in PATCHES:
            print(f"{p['name']:28s} {p['file']}")
            print(f"    {p['why']}")
        return 0

    counts = {}
    for p in PATCHES:
        status, path = apply_one(args.repo, p, args.revert)
        counts[status] = counts.get(status, 0) + 1
        flag = {"APPLIED": "+", "ALREADY": "=", "REVERTED": "-", "NOANCHOR": "?", "MISSING": "!"}[status]
        print(f"  [{flag}] {p['name']:28s} {os.path.relpath(path, args.repo)}")

    print()
    print("  ".join(f"{k}={v}" for k, v in sorted(counts.items())))
    if counts.get("NOANCHOR") or counts.get("MISSING"):
        print("有补丁找不到锚点：上游版本可能变了，请对照 patches/upstream-2026-12-04.diff 手工确认。")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
