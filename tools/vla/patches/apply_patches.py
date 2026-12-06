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

#: mmcv 补丁用的前缀。mmcv 有两种来源：仓库里的 `third_party/mmcv-1.7.2`（editable 安装，
#: Linux 常用），或 `pip install mmcv==1.7.2` 装进 site-packages（Windows 上更省事）。
#: 用 `--mmcv-dir` 指定后者时，下面所有以该前缀开头的补丁会改到那个目录去。
MMCV_PREFIX = "third_party/mmcv-1.7.2/"

# ---------------------------------------------------------------- 补丁定义
PATCHES = []

#: 需要**新建**的文件（不是替换既有文本）。同样幂等：已存在且内容一致就跳过。
NEW_FILES = []


def new_file(name, file, content, why):
    NEW_FILES.append(dict(name=name, file=file, content=content, why=why))


def patch(name, file, original, patched, why, replace_all=False):
    """marker 用来判「是否已应用」：只看 patched 整体是否还在会被上下文变化骗到，
    所以从 patched 里抽一小段独一无二的标记串。"""
    idx = patched.find("NOTE(vla-patch):")
    marker = patched[idx:idx + 45] if idx >= 0 else patched[:45]
    PATCHES.append(dict(name=name, file=file, original=original,
                        patched=patched, why=why, marker=marker,
                        replace_all=replace_all))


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


# ---------------------------------------------------------------- 免 flash-attn
# 背景（2026-12-06 查上游源码后定）：这台机器要迁到没有 nvcc 的 Windows，
# 而 attention.py 在**模块级**硬 import flash_attn —— 没装它连 import 都过不去，
# det_vla_head / map_vla_head 又都从它取 MultiheadFlashAttention。
# 推理只需要前向，所以用 PyTorch SDPA 顶掉，不动任何数值逻辑。
#
# 同一个问题上另一处依赖（自定义算子 deformable_aggregation）**不用改代码**：
# 上游自带纯 torch 分支，把 config 里的 `use_deformable_func` 置 False 即走
# `feature_sampling` + `multi_view_level_fusion`（见 blocks.py）。这条写在 README。
ATTENTION_PY = "Bench2Drive/projects/mmdet3d_plugin/models/attention.py"

patch(
    "attention-sdpa-import",
    ATTENTION_PY,
    """from einops import rearrange
try:
    from flash_attn.flash_attn_interface import flash_attn_unpadded_kvpacked_func
    print('Use flash_attn_unpadded_kvpacked_func')
except:
    from flash_attn.flash_attn_interface import  flash_attn_varlen_kvpacked_func as flash_attn_unpadded_kvpacked_func
    print('Use flash_attn_varlen_kvpacked_func')
from flash_attn.bert_padding import unpad_input, pad_input, index_first_axis
""",
    """from einops import rearrange
# NOTE(vla-patch): flash-attn 改成可选依赖，缺它时整模块仍可 import。
try:
    from flash_attn.flash_attn_interface import flash_attn_unpadded_kvpacked_func
    from flash_attn.bert_padding import unpad_input, pad_input, index_first_axis
    FLASH_ATTN_AVAILABLE = True
except ImportError:
    flash_attn_unpadded_kvpacked_func = None
    FLASH_ATTN_AVAILABLE = False

    def unpad_input(*a, **k):
        raise RuntimeError("flash-attn 未安装：unpad_input 只在 flash 分支里用到")

    pad_input = index_first_axis = unpad_input


def _sdpa_kvpacked(q, kv, causal=False, key_padding_mask=None,
                   scale=None, dropout_p=0.0):
    \"\"\"flash_attn ``*_kvpacked_func`` 的纯 torch 等价前向。

    ``q``: (B, T, H, D)；``kv``: (B, S, 2, H, D)（k/v 在 dim=2 打包）。
    只做前向：离线推理用不到 backward。
    \"\"\"
    qh = q.transpose(1, 2)
    k = kv[:, :, 0].transpose(1, 2)
    v = kv[:, :, 1].transpose(1, 2)
    attn_mask = None
    if key_padding_mask is not None:
        # key_padding_mask: (B, S)，True = 该位置屏蔽
        attn_mask = torch.zeros(
            key_padding_mask.shape[0], 1, 1, key_padding_mask.shape[1],
            dtype=q.dtype, device=q.device,
        ).masked_fill(key_padding_mask[:, None, None, :], float("-inf"))
    out = torch.nn.functional.scaled_dot_product_attention(
        qh, k, v, attn_mask=attn_mask,
        dropout_p=dropout_p, is_causal=causal, scale=scale,
    )
    return out.transpose(1, 2).contiguous()
""",
    "attention.py 在模块级硬 import flash-attn，没装它连 import 都过不去；改为可选并带 SDPA 等价前向。",
)

patch(
    "attention-sdpa-forward",
    ATTENTION_PY,
    """        assert q.dtype in [torch.float16, torch.bfloat16] and kv.dtype in [torch.float16, torch.bfloat16]
        assert q.is_cuda and kv.is_cuda
""",
    """        # NOTE(vla-patch): 无 flash-attn 或非 CUDA 时走 SDPA；这两条断言只对 flash 分支成立。
        if not FLASH_ATTN_AVAILABLE or not q.is_cuda:
            return _sdpa_kvpacked(
                q, kv, causal=causal, key_padding_mask=key_padding_mask,
                scale=self.softmax_scale,
                dropout_p=self.dropout_p if self.training else 0.0,
            ), None
        assert q.dtype in [torch.float16, torch.bfloat16] and kv.dtype in [torch.float16, torch.bfloat16]
        assert q.is_cuda and kv.is_cuda
""",
    "FlashAttention.forward 里 fp16+is_cuda 的硬断言，CPU 或 fp32 直接崩；加 SDPA 分支绕开。",
)

patch(
    "attention-sdpa-device",
    ATTENTION_PY,
    """            attention_dropout=attn_drop, 
            dtype=torch.float16, 
            device='cuda',
""",
    """            attention_dropout=attn_drop, 
            # NOTE(vla-patch): 原来写死 fp16 + cuda，CPU 上一构造就崩；交给外面控制。
""",
    "MultiheadFlashAttention 构造 FlashMHA 时写死 device='cuda'，非 CUDA 环境无法实例化。",
)

# VLM 主干用 `attn_implementation='flex'`（torch flex_attention）。它要求设备支持，
# 在不支持的设备上会退到 transformers 的 flash-attention 路径并报
# 「Could not find the currently requested flash attention implementation」。
# 改成 sdpa：CPU/CUDA 都能跑，且与本项目「不需要 flash-attn」的取向一致。
patch(
    "config-attn-sdpa",
    "Bench2Drive/projects/configs/unidrivevla_b2d_stage2_unified_2b.py",
    "        attn_implementation='flex',",
    "        # NOTE(vla-patch): flex_attention 在部分设备不可用；改用 sdpa（等价 attention）\n"
    "        attn_implementation='sdpa',",
    "VLM 主干 attn_implementation='flex' 在不支持的设备上会要求 flash-attn；改 sdpa。",
)

# ops/__init__.py 无条件调 torch.cuda.get_device_name(0) 来选 A800 分支；
# 在 CPU-only 的 torch 上直接 AssertionError。加个保护，CPU 上走通用实现。
patch(
    "ops-cuda-guard",
    "Bench2Drive/projects/mmdet3d_plugin/ops/__init__.py",
    "    device_name = torch.cuda.get_device_name(0)",
    "    # NOTE(vla-patch): CPU 上没有 cuda，别在这里崩\n"
    "    try:\n"
    "        device_name = torch.cuda.get_device_name(0) if torch.cuda.is_available() else \"\"\n"
    "    except Exception:\n"
    "        device_name = \"\"",
    "ops/__init__.py 无条件访问 cuda 设备名；CPU-only 环境会崩。",
)

# 视觉塔与语言模型在推理路径上被**写死**成 flash_attention_2（不是配置项）。
# 没有 flash-attn 时 transformers 会在 lazy import 处直接抛错。改成 sdpa。
patch(
    "vlm-attn-sdpa-visual",
    "Bench2Drive/projects/mmdet3d_plugin/models/vla/qwenvl3_vla_planning_head.py",
    '        self.qwen3_vl_with_expert.qwen3_vl.visual.config._attn_implementation = "flash_attention_2"',
    '        # NOTE(vla-patch): 无 flash-attn 时用 sdpa\n'
    '        self.qwen3_vl_with_expert.qwen3_vl.visual.config._attn_implementation = "sdpa"',
    "视觉塔写死 flash_attention_2；没有 flash-attn 会抛错，改 sdpa。",
    replace_all=True,
)

patch(
    "vlm-attn-sdpa-language",
    "Bench2Drive/projects/mmdet3d_plugin/models/vla/qwenvl3_vla_planning_head.py",
    '        self.qwen3_vl_with_expert.qwen3_vl.language_model.config._attn_implementation = "flash_attention_2"',
    '        # NOTE(vla-patch): 同上\n'
    '        self.qwen3_vl_with_expert.qwen3_vl.language_model.config._attn_implementation = "sdpa"',
    "语言模型写死 flash_attention_2；同上看，改 sdpa。",
    replace_all=True,
)

# deformable_aggregation：**config 保持 True**。
# 原本打算置 False 走上游自带的纯 torch 分支，实测发现那条路是死代码：
# `prepare_for_deformable_aggregation()` 把特征整理成 DAF 布局后传下去，而
# `feature_sampling` 期待 5D 逐层特征，两者形状不兼容（实测 grid_sample 直接报 batch 不匹配）。
# 所以改为：保持 True，由 `daf-ext-stub` 提供**纯 torch 的 forward 实现**（见 patches/files/）。

# ---------------------------------------------------------------- 免编译：两处空壳
# 上游有两个「导入期就要编译产物」的地方，与用不用算子无关：
#   1) mmcv.ops —— mmdet 的 core/bbox/samplers 会 `from mmcv.ops import nms_match`，
#      mmcv.ops 在 import 期 load_ext('_ext', [...]) 并 assert 符号存在；
#   2) projects/mmdet3d_plugin/ops —— ops/__init__.py 导入期就拉 deformable_aggregation_ext，
#      而 models/ego/instance_bank.py 要 `from ...ops import feature_maps_format`。
# 两个空壳都只做一件事：让导入通过，真被调用时抛错指名道姓。
# 内容放在 patches/files/ 下单独存放，避免在 Python 源码里嵌长字符串（引号会被玩坏）。
FILES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "files")


def _stub(name):
    with open(os.path.join(FILES_DIR, name), encoding="utf-8") as f:
        return f.read()


new_file(
    "mmcv-ext-stub",
    "third_party/mmcv-1.7.2/mmcv/_ext.py",
    _stub("mmcv_ext_stub.py"),
    "没有 CUDA 扩展时 mmcv.ops 无法 import（mmdet 会连带失败）；给个只报错的空壳。",
)

# mmcv.parallel 在**导入期**硬 import deepspeed（两个模块）。deepspeed 在 Windows 上
# 要编译，且推理完全用不到 —— 改成可选，缺它时给个占位类，别让 import 炸掉。
patch(
    "mmcv-deepspeed-optional",
    "third_party/mmcv-1.7.2/mmcv/parallel/__init__.py",
    """from .deepspeed_parallel import MMDeepSpeedEngine
from .deepspeed_inference import MMDeepSpeedInferenceEngine
""",
    """# NOTE(vla-patch): deepspeed 改成可选依赖。mmcv.parallel 在导入期就 import 它，
# 而 Windows 上装 deepspeed 要编译；推理路径根本用不到这两种 engine。
try:
    from .deepspeed_parallel import MMDeepSpeedEngine
    from .deepspeed_inference import MMDeepSpeedInferenceEngine
except ImportError:  # pragma: no cover - 只在没装 deepspeed 时走到
    class _UnavailableEngine:
        def __init__(self, *args, **kwargs):
            raise RuntimeError("未安装 deepspeed：本项目的推理路径不需要它")

    MMDeepSpeedEngine = MMDeepSpeedInferenceEngine = _UnavailableEngine
""",
    "mmcv.parallel 导入期硬依赖 deepspeed；Windows 上装不了，推理也用不到，改成可选。",
)

# mmcv 还有三处在模块级 import deepspeed（都在训练路径上，推理用不到）。
# Windows 装 deepspeed 要编译，所以统一改成可选；缺它时给 None，用到才报错。
patch(
    "mmcv-deepspeed-opt-checkpoint",
    "third_party/mmcv-1.7.2/mmcv/runner/checkpoint.py",
    """from typing import Callable, Dict, List, Optional, Tuple, Union
import deepspeed
""",
    """from typing import Callable, Dict, List, Optional, Tuple, Union
# NOTE(vla-patch): deepspeed 可选（只在 deepspeed checkpoint 相关路径用到）
try:
    import deepspeed
except ImportError:  # pragma: no cover
    deepspeed = None
""",
    "checkpoint.py 模块级 import deepspeed；训练才用得到，推理不需要。",
)

patch(
    "mmcv-deepspeed-opt-baserunner",
    "third_party/mmcv-1.7.2/mmcv/runner/base_runner.py",
    """import deepspeed
from deepspeed.runtime.zero.stage_1_and_2 import DeepSpeedZeroOptimizer as ZeROOptimizer
from deepspeed.runtime.zero.stage3 import DeepSpeedZeroOptimizer_Stage3 as ZeROOptimizerStage3
""",
    """# NOTE(vla-patch): 同上，deepspeed 改可选；下面的 ZeRO 优化器只在训练时用
try:
    import deepspeed
    from deepspeed.runtime.zero.stage_1_and_2 import (
        DeepSpeedZeroOptimizer as ZeROOptimizer,
    )
    from deepspeed.runtime.zero.stage3 import (
        DeepSpeedZeroOptimizer_Stage3 as ZeROOptimizerStage3,
    )
except ImportError:  # pragma: no cover
    deepspeed = None
    ZeROOptimizer = ZeROOptimizerStage3 = None
""",
    "base_runner.py 模块级 import deepspeed 及其 ZeRO 优化器；训练才用得到。",
)

patch(
    "mmcv-deepspeed-opt-optimizer-hook",
    "third_party/mmcv-1.7.2/mmcv/runner/hooks/optimizer.py",
    """from torch.nn.utils import clip_grad
import deepspeed
""",
    """from torch.nn.utils import clip_grad
# NOTE(vla-patch): 同 deepspeed 可选
try:
    import deepspeed
except ImportError:  # pragma: no cover
    deepspeed = None
""",
    "hooks/optimizer.py 模块级 import deepspeed；训练才用得到。",
)

new_file(
    "daf-ext-stub",
    "Bench2Drive/projects/mmdet3d_plugin/ops/deformable_aggregation_ext.py",
    _stub("daf_ext_stub.py"),
    "ops 包导入期就要编译扩展；空壳保证 import 通过、真调用时报错。",
)


# ---------------------------------------------------------------- 执行
#: `--mmcv-dir` 指定的 mmcv 安装目录（含 mmcv 这个包的父目录）；None 表示用仓库内的源码。
MMCV_DIR = None


def resolve_path(repo, rel):
    """把补丁里的相对路径解析成实际路径；mmcv 前缀可按 --mmcv-dir 重定向。"""
    if MMCV_DIR and rel.startswith(MMCV_PREFIX):
        return os.path.join(MMCV_DIR, rel[len(MMCV_PREFIX):])
    return os.path.join(repo, rel)


def apply_one(repo, p, revert=False):
    path = resolve_path(repo, p["file"])
    if not os.path.exists(path):
        return "MISSING", path
    with open(path, encoding="utf-8") as f:
        text = f.read()
    if revert:
        if p["marker"] not in text:
            return "ALREADY", path
        if p["patched"] not in text:
            return "NOANCHOR", path
        # str.replace 的 count 传 -1 才是"全部"；传 0 是"一个都不换"
        cnt = -1 if p.get("replace_all") else 1
        with open(path, "w", encoding="utf-8") as f:
            f.write(text.replace(p["patched"], p["original"], cnt))
        return "REVERTED", path

    if p["marker"] in text:
        return "ALREADY", path
    if p["original"] not in text:
        return "NOANCHOR", path
    cnt = -1 if p.get("replace_all") else 1
    with open(path, "w", encoding="utf-8") as f:
        f.write(text.replace(p["original"], p["patched"], cnt))
    return "APPLIED", path


def apply_new_file(repo, item, revert=False):
    path = resolve_path(repo, item["file"])
    if revert:
        if os.path.exists(path):
            os.remove(path)
            return "REVERTED", path
        return "ALREADY", path
    if os.path.exists(path):
        # 内容变了就更新（便于迭代实现），一致才算 ALREADY
        with open(path, encoding="utf-8") as f:
            if f.read() == item["content"]:
                return "ALREADY", path
        with open(path, "w", encoding="utf-8") as f:
            f.write(item["content"])
        return "UPDATED", path
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(item["content"])
    return "APPLIED", path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=os.environ.get("VLA_REPO", "/opt/vla/unidrivevla"))
    ap.add_argument("--revert", action="store_true")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--mmcv-dir", default=None,
                    help="mmcv 装在别处时（如 pip 安装的 site-packages）指定其父目录")
    args = ap.parse_args()

    global MMCV_DIR
    MMCV_DIR = args.mmcv_dir

    if args.list:
        for p in PATCHES:
            print(f"{p['name']:28s} {p['file']}")
            print(f"    {p['why']}")
        for item in NEW_FILES:
            print(f"{item['name']:28s} {item['file']}  [新建]")
            print(f"    {item['why']}")
        return 0

    counts = {}
    for item in NEW_FILES:
        status, path = apply_new_file(args.repo, item, args.revert)
        counts[status] = counts.get(status, 0) + 1
        flag = {"APPLIED": "+", "UPDATED": "~", "ALREADY": "=", "REVERTED": "-", "NOANCHOR": "?", "MISSING": "!"}[status]
        try:
            shown = os.path.relpath(path, args.repo)
        except ValueError:  # Windows 上跨盘符
            shown = path
        print(f"  [{flag}] {item['name']:28s} {shown}")
    for p in PATCHES:
        status, path = apply_one(args.repo, p, args.revert)
        counts[status] = counts.get(status, 0) + 1
        flag = {"APPLIED": "+", "UPDATED": "~", "ALREADY": "=", "REVERTED": "-", "NOANCHOR": "?", "MISSING": "!"}[status]
        try:
            shown = os.path.relpath(path, args.repo)
        except ValueError:  # Windows 上跨盘符
            shown = path
        print(f"  [{flag}] {p['name']:28s} {shown}")

    print()
    print("  ".join(f"{k}={v}" for k, v in sorted(counts.items())))
    if counts.get("NOANCHOR") or counts.get("MISSING"):
        print("有补丁找不到锚点：上游版本可能变了，请对照 patches/upstream-2026-12-04.diff 手工确认。")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
