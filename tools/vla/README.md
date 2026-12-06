# VLA 推理/闭环环境工具

这套脚本是把「在 RTX 5090（sm_120）上把 UniDriveVLA 跑起来」这件事固化下来。
背景、坑和实测数字都在 `docs/vla-step1.md`。

## 三个入口

| 脚本 | 用途 |
|---|---|
| `check_env.py` | **一条命令自检**：版本 / capability / mmcv ops / flash-attn / 自定义算子 / 权重 / 锚点。全过退出码 0 |
| `setup_env.sh` | 从零搭环境（约 2–3 小时，含两个源码编译）。`--with-carla` 连 CARLA 一起装 |
| `run_closed_loop.sh` | 单卡跑一条官方路线（含 Xvfb、端口清理、前置检查），跑完自动打印评测结果 |

## 三个辅助脚本

| 脚本 | 用途 |
|---|---|
| `mk_anchors.py` | 从官方 checkpoint 里导出 det/map/motion 三个 k-means 锚点（**推理只需要这三个，不用数据集**） |
| `forward_bench.py` | 合成输入跑一次前向，打印轨迹/延迟/显存（约 1 分钟，不用起 CARLA） |
| `analyze_trace.py` | 分析 `AGENT_TRACE` 产出的逐步轨迹，看车为什么不动 |

## 补丁

`patches/apply_patches.py` 把对上游的 12 处改动做成幂等补丁（`--revert` 可还原）：

```bash
python3 patches/apply_patches.py --repo /opt/vla/unidrivevla        # 应用
python3 patches/apply_patches.py --repo /opt/vla/unidrivevla --list # 看有哪些
python3 patches/apply_patches.py --repo /opt/vla/unidrivevla --revert
```

其中**最关键的一处**是 `agent-load-checkpoint`：官方 checkpoint 是 DeepSpeed 格式，
交给 mmcv `load_checkpoint` 会只打一行 `missing keys` 就继续，**整个 planning head 保持随机初始化**——
模型照样出轨迹，但那些轨迹毫无意义。这个补丁统一解包两种格式，并在 missing 过多时**硬失败**，
不让"看起来在跑其实没加载"再次发生。

`patches/upstream-2026-12-04.diff` 是当时的手改 diff，留作对照。

## 免 flash-attn / 免 CUDA 扩展（2026-12-06 追加）

起因：算力要从「有 nvcc 的 Linux 容器」换到「没有 nvcc 的 Windows」，而两个编译依赖挡在路上。
查上游源码后发现**只有一个真需要改**：

| 依赖 | 结论 | 做法 |
|---|---|---|
| `mmcv.ops` | 整个 `Bench2Drive/projects/` **零调用** | mmcv 1.7.2 的 setup.py 默认就是 `MMCV_WITH_OPS=0`（纯 Python，装成 `mmcv` 不是 `mmcv-full`）。**当初那 28 分钟编译是白干的** |
| `mmdet3d` | `models/` 里**一次都没 import**（只有 `datasets/builder.py:156` 的函数内局部 import，推理不走） | 不用装 |
| `flash_attn` | `models/attention.py` 模块级硬 import，`det_vla_head` / `map_vla_head` 都在用 | **改**：见 `attention-sdpa-*` 三条补丁，用 PyTorch SDPA 做等价前向 |
| `deformable_aggregation` | 318 行 CUDA 扩展，`models/blocks.py` 在用 | **不改代码**：上游自带纯 torch 分支，`config-torch-deform-attn` 把 config 开关置 False 即走 `feature_sampling` + `multi_view_level_fusion` |

⚠️ 口径：走非算子路径后**与官方 CUDA kernel 不逐位一致**（`grid_sample` 的边界语义略有差别），
结果必须标成「非算子路径」，不要与官方 ADE/DS 直接比。

两个验证脚本（纯 CPU，不需要 GPU）：

```bash
uv run --with torch --with einops python3 test_sdpa_fallback.py --repo /tmp/udvla-src
uv run --with torch --with einops python3 test_attention_import.py --repo /tmp/udvla-src
```

- `test_sdpa_fallback.py`：从**打补丁后**的文件里抽出 `_sdpa_kvpacked`，与按定义手写的注意力
  逐元素比（fp32 误差 ~1e-7），外加一个可心算的单点用例；
- `test_attention_import.py`：用最小 mmcv 桩，在**没装 flash-attn 的 CPU 环境**里 import 该模块、
  实例化 `MultiheadFlashAttention` 并前向 —— 这是 Windows 上最先会炸的两处，必须实测。

2026-12-06 实测：补丁 12 处，应用/幂等/撤销都干净；两个脚本全过（手算用例误差 0）。

## 2026-12-04 实测

```text
环境    Py 3.9.25 / torch 2.8.0+cu128 / nvcc 12.8.93 / mmcv 1.7.2 / mmdet3d 1.0.0rc6 / flash-attn 2.8.3
模型    2960.7 M 参数，权重 missing 0 / unexpected 0
推理    输出 final_planning (6,2)，延迟 0.905 s，峰值显存 8.38 GB
闭环    Town12 route 2086 Completed，score_route=100；两次跑分 80.0 与 60.0（采样随机，单次不代表性）
```
