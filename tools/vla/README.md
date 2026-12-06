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

`patches/apply_patches.py` 把对上游的 8 处改动做成幂等补丁（`--revert` 可还原）：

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

## 2026-12-04 实测

```text
环境    Py 3.9.25 / torch 2.8.0+cu128 / nvcc 12.8.93 / mmcv 1.7.2 / mmdet3d 1.0.0rc6 / flash-attn 2.8.3
模型    2960.7 M 参数，权重 missing 0 / unexpected 0
推理    输出 final_planning (6,2)，延迟 0.905 s，峰值显存 8.38 GB
闭环    Town12 route 2086 Completed，score_route=100；两次跑分 80.0 与 60.0（采样随机，单次不代表性）
```
