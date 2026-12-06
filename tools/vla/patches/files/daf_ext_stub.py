"""NOTE(vla-patch): deformable_aggregation 的**纯 torch 前向**，替代编译好的 CUDA 扩展。

为什么需要真实现（而不是空壳）：`ops/__init__.py` 在导入期就拉本模块，但更要紧的是
`prepare_for_deformable_aggregation()` 把特征整理成 **DAF 布局**
`(col_feats, spatial_shape, scale_start_index)` 后传给 `det_deformable`。也就是说不论
`use_deformable_func` 是 True 还是 False，送进来的都是 DAF 布局；而 `blocks.py` 的
`feature_sampling` 期待的是 5D 的逐层特征 —— 两条路**输入形状不兼容**，纯 torch 分支
在这个模型里是死代码。所以只能把这个 kernel 自己实现一遍。

语义逐行对照 `ops/src/deformable_aggregation_cuda.cu`：

    for (b, a, p, cam, scale, ch):
        w = weights[b, a, p, cam, scale, ch // (E/G)]
        loc = sampling_location[b, a, p, cam]           # (loc_w, loc_h)，归一化到 [0,1]
        if not (0 < loc_w < 1 and 0 < loc_h < 1): 跳过   # ★ 注意：是先判 loc，再算像素
        h_im = loc_h * h - 0.5 ; w_im = loc_w * w - 0.5
        out[b, a, ch] += bilinear(feat[b, scale_start+...], h_im, w_im) * w

双线性用**显式角落累加**而不是 `grid_sample`：CUDA 版本对越界角落取 0、且上面那条
`0 < loc < 1` 的提前返回比"四角越界即为 0"更严格，用 `grid_sample` 对不齐。
"""

import torch


def _bilinear_4corners(feat, h_im, w_im, h, w, mask):
    """feat: (B, h*w, E)；h_im/w_im/mask: (B, N)。返回 (B, N, E)。"""
    h_low = torch.floor(h_im)
    w_low = torch.floor(w_im)
    lh = h_im - h_low
    lw = w_im - w_low
    hh = 1.0 - lh
    hw = 1.0 - lw
    h_high = h_low + 1.0
    w_high = w_low + 1.0

    feat = feat.contiguous()

    def corner(hi, wi, weight):
        inb = (hi >= 0) & (hi <= h - 1) & (wi >= 0) & (wi <= w - 1)
        keep = (inb & mask).to(feat.dtype)
        idx = (hi.clamp(0, h - 1).long() * w + wi.clamp(0, w - 1).long())
        idx = idx.unsqueeze(-1).expand(-1, -1, feat.shape[-1])
        return torch.gather(feat, 1, idx) * (keep * weight).unsqueeze(-1)

    return (
        corner(h_low, w_low, hh * hw)
        + corner(h_low, w_high, hh * lw)
        + corner(h_high, w_low, lh * hw)
        + corner(h_high, w_high, lh * lw)
    )


def deformable_aggregation_forward(
    mc_ms_feat, spatial_shape, scale_start_index, sampling_location, weights
):
    """返回 (B, num_anchors, num_embeds)。

    mc_ms_feat:        (B, num_feat, E)         多尺度特征按尺度拼在 num_feat 维
    spatial_shape:     (num_cams, num_scale, 2) (h, w)
    scale_start_index: (num_cams, num_scale)    每段在 num_feat 里的起始下标
    sampling_location: (B, A, P, num_cams, 2)   最后一维是 (loc_w, loc_h)
    weights:           (B, A, P, num_cams, num_scale, num_groups)
    """
    B, num_feat, E = mc_ms_feat.shape
    C, S = int(spatial_shape.shape[0]), int(spatial_shape.shape[1])
    A, P, C2 = int(sampling_location.shape[1]), int(sampling_location.shape[2]), int(sampling_location.shape[3])
    if C2 != C:
        raise ValueError("sampling_location 的相机维 %d 与 spatial_shape 的 %d 不一致" % (C2, C))
    G = int(weights.shape[-1])
    if E % G:
        raise ValueError("num_embeds %d 不能被 num_groups %d 整除" % (E, G))
    embeds_per_group = E // G

    loc_w = sampling_location[..., 0]
    loc_h = sampling_location[..., 1]
    valid = (loc_w > 0) & (loc_w < 1) & (loc_h > 0) & (loc_h < 1)

    out = mc_ms_feat.new_zeros((B, A, E))
    for cam in range(C):
        for scale in range(S):
            h = int(spatial_shape[cam, scale, 0])
            w = int(spatial_shape[cam, scale, 1])
            start = int(scale_start_index[cam, scale])
            feat = mc_ms_feat[:, start:start + h * w, :].reshape(B, h * w, E)

            lw = loc_w[:, :, :, cam].reshape(B, A * P)
            lh = loc_h[:, :, :, cam].reshape(B, A * P)
            mask = valid[:, :, :, cam].reshape(B, A * P)

            val = _bilinear_4corners(feat, lh * h - 0.5, lw * w - 0.5, h, w, mask)
            val = val.reshape(B, A, P, E)

            wt = weights[:, :, :, cam, scale, :]                 # (B, A, P, G)
            if embeds_per_group > 1:
                wt = wt.repeat_interleave(embeds_per_group, dim=-1)  # (B, A, P, E)
            out = out + (val * wt).sum(dim=2)
    return out


def deformable_aggregation_backward(*args, **kwargs):
    """只做推理，不实现反向。真被调用说明在做训练 —— 那需要真正的 CUDA 扩展。"""
    raise RuntimeError(
        "deformable_aggregation_backward 未实现：本环境只有纯 torch 的前向替代实现。"
        "训练请用编译好的 deformable_aggregation CUDA 扩展。"
    )


def __getattr__(name):
    """兜底：其它符号（如果有）一律报"没编译"，避免静默拿到 None。"""

    def _missing(*args, **kwargs):
        raise RuntimeError(
            "deformable_aggregation_ext.%s 未实现（本环境只有 deformable_aggregation_forward）。" % name
        )

    _missing.__name__ = name
    return _missing
