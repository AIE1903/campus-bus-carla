#!/bin/bash
# 从零搭 VLA 推理环境（RTX 5090 / sm_120 / 容器 Ubuntu 20.04）。
#
# 这不是"理想安装流程"，是**实际跑通的那一串命令**，包括踩过的坑。照着跑大约 2–3 小时，
# 大头是两个源码编译（mmcv 28 分钟、flash-attn 40 分钟）。
#
# 前置：能上网的容器，root 权限，≥30 GB 磁盘（权重 10 GB + CARLA 28 GB 另算）。
# 用法：VLA_WORK=/opt/vla bash setup_env.sh [--with-carla]
#
# 每一步都可以单独重跑；已经装好的会跳过或重装（重装是幂等的）。

set -uo pipefail
WORK=${VLA_WORK:-/opt/vla}
REPO=$WORK/unidrivevla
ENV=$WORK/env39
ENV_PY=$ENV/bin/python
WITH_CARLA=0
[ "${1:-}" = "--with-carla" ] && WITH_CARLA=1

say() { printf '\n\033[36m== %s ==\033[0m\n' "$*"; }
need() { command -v "$1" >/dev/null 2>&1; }

# ---------------------------------------------------------------- 0. 目录与网络
say "0/11 目录与网络"
mkdir -p "$WORK"/{models,carla-dl,artifacts}
cd "$WORK" || exit 1

# 这台机器 DNS 会抽，先把几个关键域名钉进 /etc/hosts（IP 可能变，不通时自己换）
if ! grep -q "huggingface.co" /etc/hosts 2>/dev/null; then
    cp /etc/hosts /etc/hosts.bak-vla 2>/dev/null
    cat >> /etc/hosts <<'EOF'
# VLA 环境：这几个域名在容器里经常解析不到
18.65.14.100      huggingface.co
104.250.143.19    hf-mirror.com
39.99.133.195     modelscope.cn www.modelscope.cn
23.220.75.176     developer.download.nvidia.com developer.nvidia.com
EOF
fi
echo "  ok（原 /etc/hosts 备份在 /etc/hosts.bak-vla）"

# ---------------------------------------------------------------- 1. uv + python
say "1/11 uv 与 Python 3.9"
# 上游 docs/installation.md 钉的是 Python 3.9；不要用系统自带的 3.8（torch 新版本没有 3.8 轮子）
if ! need uv; then
    pip3 install -q -i https://pypi.org/simple --upgrade uv
fi
export PATH="$HOME/.local/bin:/usr/local/bin:$PATH"
uv python install 3.9
[ -x "$ENV_PY" ] || uv venv --python 3.9 "$ENV"
echo "  $("$ENV_PY" -V)"

# ---------------------------------------------------------------- 2. torch
say "2/11 torch（cu128，sm_120 必需）"
# 坑①：官方 index（download.pytorch.org）会跳转到 download-r2.pytorch.org，在受限网络里超时。
#      直接用 pypi 的 torch 轮子，它自带 cu128。
# 坑②：官方钉 torch 2.5.1+cu121，**没有 sm_120 kernel**，5090 上会 no kernel image。
uv pip install --python "$ENV_PY" --index-url https://pypi.org/simple \
    "torch==2.8.0" "torchvision==0.23.0"
"$ENV_PY" - <<'PY'
import torch
print("  torch", torch.__version__, "cuda", torch.version.cuda, "cap", torch.cuda.get_device_capability(0))
x = torch.randn(2048, 2048, device="cuda", dtype=torch.bfloat16); (x @ x); torch.cuda.synchronize()
print("  bf16 matmul ok")
PY

# ---------------------------------------------------------------- 3. CUDA 工具链
say "3/11 nvcc 12.8 + CUDA dev 头"
# 需要 nvcc 才能编 mmcv / 自定义算子 / flash-attn。容器自带的可能是 11.4，编不了 sm_120。
if [ ! -x /usr/local/cuda-12.8/bin/nvcc ]; then
    echo "deb [trusted=yes] https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2004/x86_64/ /" \
        > /etc/apt/sources.list.d/cuda-vla.list
    apt-get update -o Dir::Etc::sourcelist=/etc/apt/sources.list.d/cuda-vla.list \
        -o Dir::Etc::sourceparts=/dev/null -o Acquire::Retries=3
    # 坑③：别带上 libnccl-dev —— 它依赖 cuda12.9 的 nccl，会和镜像里的 nccl 11.4 打架，
    #      整个 apt 事务回滚，一个包都装不上。
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        cuda-nvcc-12-8 cuda-cudart-dev-12-8 cuda-crt-12-8 \
        libcusparse-dev-12-8 libcublas-dev-12-8 libcusolver-dev-12-8 \
        libcurand-dev-12-8 libcufft-dev-12-8 libnvjitlink-dev-12-8
fi
# 坑④：编 mmcv 时缺 cusparse.h / cusolverDn.h，报错只说 nvcc failed，真因藏在上面几行。
export CUDA_HOME=/usr/local/cuda-12.8
export PATH="$CUDA_HOME/bin:$PATH"
export TORCH_CUDA_ARCH_LIST=12.0
"$CUDA_HOME/bin/nvcc" --version | tail -2

# 运行期还需要这些系统库（opencv / glib 依赖），否则 import 报 libGL.so.1
DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    libgl1 libglib2.0-0 libsm6 libxext6 libxrender1 libxfixes3 xvfb x11-utils 2>/dev/null

# ---------------------------------------------------------------- 4. 上游代码
say "4/11 上游 unidrivevla"
if [ ! -d "$REPO/.git" ]; then
    git clone --depth 50 https://github.com/xiaomi-research/unidrivevla "$REPO"
fi
cd "$REPO" && git log --oneline -1

# ---------------------------------------------------------------- 5. 依赖
say "5/11 requirements_b2d"
# 坑⑤：setuptools 82 删了 pkg_resources，而 vendored mmcv 的 setup.py 还在用
uv pip install --python "$ENV_PY" --index-url https://pypi.org/simple -q "setuptools==69.5.1" wheel
uv pip install --python "$ENV_PY" --index-url https://pypi.org/simple -r requirements/requirements_b2d.txt
# 坑⑥：opencv-python 要系统 GL，换成 headless 版最省事
uv pip uninstall --python "$ENV_PY" -q opencv-python
uv pip install --python "$ENV_PY" --index-url https://pypi.org/simple -q "opencv-python-headless==4.8.1.78"

# ---------------------------------------------------------------- 6. mmcv
say "6/11 mmcv-full 1.7.2（源码编，约 28 分钟）"
# 坑⑦：uv 建的 venv 里没有 pip，别用 `python -m pip`；统一走 uv pip。
MMCV_WITH_OPS=1 FORCE_CUDA=1 MMCV_NO_Compiler_CHECK=1 MAX_JOBS=24 \
    uv pip install --python "$ENV_PY" --index-url https://pypi.org/simple \
    --no-build-isolation -e third_party/mmcv-1.7.2

# ---------------------------------------------------------------- 7. 自定义算子
say "7/11 deformable_aggregation（use_deformable_func=True 必需）"
uv pip install --python "$ENV_PY" --index-url https://pypi.org/simple \
    --no-build-isolation -e Bench2Drive/projects/mmdet3d_plugin/ops

say "8/11 mmdet3d 1.0.0rc6"
uv pip install --python "$ENV_PY" --index-url https://pypi.org/simple \
    --no-build-isolation -e third_party/mmdetection3d-1.0.0rc6

# ---------------------------------------------------------------- 9. transformers
say "9/11 transformers 4.57.1 + qwenvl3 替换件"
uv pip install --python "$ENV_PY" --index-url https://pypi.org/simple -q \
    "transformers==4.57.1" "peft==0.13.2" "deepspeed==0.14.4" timm accelerate
TFDIR=$("$ENV_PY" -c "from pathlib import Path; import transformers; print(Path(transformers.__file__).parent)")
cp -R qwenvl3/transformers_replace/models/. "$TFDIR/models/"
echo "  替换件已覆盖到 $TFDIR/models"

# ---------------------------------------------------------------- 10. flash-attn
say "10/11 flash-attn 2.8.3（源码编，约 40 分钟）"
# attention.py 在模块级硬 import flash_attn，没有它连插件都 import 不了。
# 坑⑧：官方预编译轮子要 GLIBC 2.32，Ubuntu 20.04 是 2.31，装不上。
# 坑⑨：默认 FLASH_ATTN_CUDA_ARCHS="80;90;100;120" 会编 4 个架构；只需要 120，能省 3/4 时间。
# 坑⑩：这台机器 32 GB 内存且容器禁止 swap（swapon 报 Operation not permitted），
#      -j3 会被 OOM killer 杀掉（ninja exit 137），只能 -j1/-j2。
"$ENV_PY" -c "import flash_attn" 2>/dev/null || \
    FLASH_ATTN_CUDA_ARCHS=120 MAX_JOBS=1 \
    uv pip install --python "$ENV_PY" --index-url https://pypi.org/simple \
        --no-build-isolation "flash-attn==2.8.3"

# ---------------------------------------------------------------- 11. 权重
say "11/11 权重"
if [ ! -f "$WORK/models/unidrivevla_b2d_stage3_plain.pth" ]; then
    uv pip install --python "$ENV_PY" --index-url https://pypi.org/simple -q modelscope huggingface_hub hf_transfer
    # Qwen3-VL-2B 走 ModelScope（国内快，实测 13–18 MB/s）
    [ -d "$WORK/models/Qwen3-VL-2B-Instruct" ] || "$ENV_PY" - <<'PY'
from modelscope import snapshot_download
print(snapshot_download("Qwen/Qwen3-VL-2B-Instruct", local_dir="/opt/vla/models/Qwen3-VL-2B-Instruct"))
PY
    # UniDriveVLA 权重走 HF 直连 + curl 断点续传（HF CDN 会断，别用 snapshot_download 硬扛）
    mkdir -p "$WORK/models/UniDriveVLA_B2D_Base_Stage3"
    cd "$WORK/models/UniDriveVLA_B2D_Base_Stage3"
    [ -f UniDriveVLA_Stage3_Bench2drive_2B.pt ] || \
        curl -sSL -C - --retry 30 --retry-delay 5 -o UniDriveVLA_Stage3_Bench2drive_2B.pt \
        "https://huggingface.co/owl10/UniDriveVLA_B2D_Base_Stage3/resolve/main/UniDriveVLA_Stage3_Bench2drive_2B.pt"
    # 关键：转成**顶层** state_dict。见 patches/apply_patches.py 里 agent-load-checkpoint 的说明。
    "$ENV_PY" - <<'PY'
import torch
src = "/opt/vla/models/UniDriveVLA_B2D_Base_Stage3/UniDriveVLA_Stage3_Bench2drive_2B.pt"
dst = "/opt/vla/models/unidrivevla_b2d_stage3_plain.pth"
ck = torch.load(src, map_location="cpu", mmap=True, weights_only=False)
sd = ck.get("module", ck.get("state_dict", ck))
torch.save(sd, dst)
print("saved", dst, len(sd), "tensors")
PY
fi

# 锚点（推理只要这三个，直接从 checkpoint 里来，不用数据集）
"$ENV_PY" "$WORK/tools/mk_anchors.py" 2>/dev/null || echo "  提示：把 tools/vla/mk_anchors.py 放到 $WORK/tools/ 后重跑，或见 docs/vla-step1.md"

# ---------------------------------------------------------------- CARLA（可选）
if [ "$WITH_CARLA" = "1" ]; then
    say "可选：CARLA 0.9.15 + AdditionalMaps（约 16 GB，闭环才需要）"
    cd "$WORK/carla-dl"
    for f in CARLA_0.9.15.tar.gz AdditionalMaps_0.9.15.tar.gz; do
        [ -f "$f" ] || curl -sSL -C - --retry 40 --retry-delay 5 \
            -o "$f" "https://carla-releases.s3.us-east-005.backblazeb2.com/Linux/$f"
    done
    [ -d "$WORK/carla-0.9.15" ] || mkdir -p "$WORK/carla-0.9.15" && \
        tar -xzf CARLA_0.9.15.tar.gz -C "$WORK/carla-0.9.15"
    # Town12 在 AdditionalMaps 里；ImportAssets.sh 裸跑会空转，直接合并拷贝
    mkdir -p "$WORK/carla-0.9.15/Import"
    tar -xzf AdditionalMaps_0.9.15.tar.gz -C "$WORK/carla-0.9.15/Import"
    cd "$WORK/carla-0.9.15"
    cp -a Import/CarlaUE4/. CarlaUE4/ && cp -a Import/Engine/. Engine/
fi

say "完成，自检"
uv pip install --python "$ENV_PY" -q -i https://pypi.org/simple "carla==0.9.15" 2>/dev/null
"$ENV_PY" "$WORK/tools/check_env.py" || true
echo
echo "接下来："
echo "  1) 打补丁  python3 $WORK/tools/apply_patches.py --repo $REPO"
echo "  2) 跑闭环  bash $WORK/tools/run_closed_loop.sh"
