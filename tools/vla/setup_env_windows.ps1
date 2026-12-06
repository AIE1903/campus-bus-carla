﻿# setup_env_windows.ps1 —— 在 Windows + NVIDIA 单卡上搭 UniDriveVLA 推理环境（免编译版）
#
# 与 setup_env.sh（Linux）的区别：**不需要 nvcc / CUDA Toolkit / MSVC，不需要任何源码编译**。
# 依据：2026-12-06 查上游源码 —— mmcv.ops 在推理路径零调用、mmdet3d 无 import、
# deformable_aggregation 有上游自带纯 torch 分支、只有 flash_attn 需要换成 SDPA（已做成补丁）。
#
# 幂等：每一步都先查是否已完成；重复执行不会重复下载。
#
# 用法（普通 PowerShell，不需要管理员）：
#   powershell -ExecutionPolicy Bypass -File setup_env_windows.ps1
#   powershell -ExecutionPolicy Bypass -File setup_env_windows.ps1 -WorkDir D:\vla
#
# 状态：2026-12-06 起随第 2 步边跑边写。**下面标 [已验] 的步骤是实际跑过的；
# 标 [未验] 的还没整体跑通一次，别当成已验证。**

param(
    [string]$WorkDir = "C:\vla",
    [string]$PythonVersion = "3.10",
    [string]$TorchVersion = "2.8.0",
    [string]$TorchWheelUrl = "https://mirrors.aliyun.com/pytorch-wheels/cu128/torch-2.8.0%2Bcu128-cp310-cp310-win_amd64.whl",
    [string]$IndexUrl = "https://pypi.tuna.tsinghua.edu.cn/simple"
)

$ErrorActionPreference = 'Stop'
$EnvDir = Join-Path $WorkDir "env310"
$PyExe  = Join-Path $EnvDir "Scripts\python.exe"
$Repo   = Join-Path $WorkDir "unidrivevla"

function Say($msg) { Write-Host ""; Write-Host "== $msg" -ForegroundColor Cyan }

# ---------------------------------------------------------------- 0. 前置
Say "0/8 检查 uv 与 GPU"
$uv = (Get-Command uv -ErrorAction SilentlyContinue)
if (-not $uv) { throw "没有 uv。先装：https://docs.astral.sh/uv/getting-started/installation/" }
Write-Host ("  uv " + (& uv --version))
& nvidia-smi --query-gpu=name,memory.total,memory.free,compute_cap --format=csv,noheader
Write-Host "  提示：显存被别的服务占着（例如 ollama 的 llama-server.exe）时先停掉再跑推理。"

# ---------------------------------------------------------------- 1. Python
# [已验] uv 能直接装 CPython，不污染系统 Python（机器上已有 3.12 / CARLA 自带 3.8）
Say "1/8 Python $PythonVersion"
& uv python install $PythonVersion
if (-not (Test-Path $PyExe)) {
    & uv venv --python $PythonVersion $EnvDir
}
& $PyExe -V

# ---------------------------------------------------------------- 2. torch
# [已验] 坑①：机器上若设了 UV_DEFAULT_INDEX / PIP_INDEX_URL（常见是清华镜像），
#        `uv pip install --index-url ...` **会被无视**，结果装成 +cpu 版。
#        所以这里不走索引解析，直接下 wheel 再 --no-deps 装。
# [已验] 坑②：pytorch 官方 CDN 在国内链路上实测 ~300 KB/s（3.2 GB 要 3 小时且会断）；
#        阿里云 pytorch-wheels 镜像实测 2.5 MB/s。清华没有 cu128 目录（404）。
# [已验] 版本要钉：不钉会解析到更新的纯 CPU 轮子。
Say "2/8 torch $TorchVersion+cu128"
$haveCuda = $false
if (Test-Path $PyExe) {
    $probe = & $PyExe -c "import torch;print(torch.version.cuda or '')" 2>$null
    if ($LASTEXITCODE -eq 0 -and $probe) { $haveCuda = $true }
}
if (-not $haveCuda) {
    $whl = Join-Path $WorkDir ("torch-" + $TorchVersion + "-cu128.whl")
    if (-not (Test-Path $whl)) {
        Write-Host "  下载 $TorchWheelUrl"
        & curl.exe -L --retry 3 --retry-delay 5 -o $whl $TorchWheelUrl
    }
    Write-Host ("  wheel " + [math]::Round((Get-Item $whl).Length/1MB) + " MB")
    & uv pip install --python $PyExe --no-deps $whl
}
& $PyExe -c "import torch;print('  torch', torch.__version__, 'cuda', torch.version.cuda, 'avail', torch.cuda.is_available())"
$cudaVer = (& $PyExe -c "import torch;print(torch.version.cuda or '')").Trim()
if (-not $cudaVer) {
    throw "torch 仍是 CPU 版：检查 UV_DEFAULT_INDEX / PIP_INDEX_URL 是否把索引覆盖了"
}

# ---------------------------------------------------------------- 3. 源码
# [已验] GitHub 在部分链路上很慢（首页 14 s、clone 超时）。这里允许用预先拷好的 tarball。
Say "3/8 上游源码"
if (-not (Test-Path (Join-Path $Repo "Bench2Drive"))) {
    $tgz = Join-Path $WorkDir "udvla-clean.tgz"
    if (Test-Path $tgz) {
        New-Item -ItemType Directory -Force -Path $Repo | Out-Null
        & tar.exe -xzf $tgz -C $Repo
    } else {
        & git clone --depth 1 https://github.com/xiaomi-research/unidrivevla.git $Repo
    }
}
Write-Host ("  repo " + $Repo)

# ---------------------------------------------------------------- 4. 基础包
# [未验] 在 Windows 上还没整体跑过；Linux 上这套清单是验过的（requirements_b2d.txt）
Say "4/8 Python 包（清单是 2026-12-06 在 Linux CPU + py3.10 + torch2.8 上逐个试出来的）"
# torchvision 必须与 torch 同版本，否则 `import torchvision` 报
# "operator torchvision::nms does not exist"。torch 2.8.0 ↔ torchvision 0.23.0。
& $uv pip install --python $PyExe --index-url https://download.pytorch.org/whl/cpu --no-deps "torchvision==0.23.0"
& $uv pip install --python $PyExe --index-url $IndexUrl "setuptools==69.5.1" wheel
& $uv pip install --python $PyExe --index-url $IndexUrl "numpy<2" "einops==0.8.1" "opencv-python-headless==4.8.1.78" packaging pyyaml addict yapf pillow
& $uv pip install --python $PyExe --index-url $IndexUrl "transformers==4.57.1" "peft==0.13.2" "qwen-vl-utils==0.0.14" accelerate timm
& $uv pip install --python $PyExe --index-url $IndexUrl "mmdet==2.28.2"
# mmcv.parallel 在 import 期硬拉 deepspeed；DS_BUILD_OPS=0 让它纯 Python 安装（不编算子）
$env:DS_BUILD_OPS = "0"
& $uv pip install --python $PyExe --index-url $IndexUrl "deepspeed==0.14.4"
# 下面这堆是「导入 models 子包」时被逐个撞出来的：datasets 那条链虽然用不到，
# 但 models/sparse_head.py 会 import datasets.evaluation，于是被连带拖进来。
& $uv pip install --python $PyExe --index-url $IndexUrl IPython prettytable py-trees psutil xmlschema tabulate six dictor transforms3d networkx laspy motmetrics tensorboard scikit-learn pandas tqdm pyquaternion plyfile nuscenes-devkit shapely matplotlib scikit-image

# ---------------------------------------------------------------- 5. mmcv（纯 Python）
# [未验] 关键：MMCV_WITH_OPS 默认就是 0，装出来包名是 `mmcv` 而不是 `mmcv-full`，**不编 CUDA**。
#        必须 --no-build-isolation：mmcv 的 setup.py 在构建期要 import torch。
Say "5/8 mmcv 1.7.2（无 ops，不编译）"
$env:MMCV_WITH_OPS = "0"
& uv pip install --python $PyExe --index-url $IndexUrl --no-build-isolation -e (Join-Path $Repo "third_party\mmcv-1.7.2")
& $PyExe -c "import mmcv;print('  mmcv', mmcv.__version__)"

# ---------------------------------------------------------------- 6. transformers 替换件
# [未验] qwenvl3 自带一份 models 目录替换件，覆盖到已安装 transformers 里（与 Linux 同做法）
Say "6/8 qwenvl3 替换件"
$tfd = (& $PyExe -c "from pathlib import Path; import transformers; print(Path(transformers.__file__).parent)")
$src = Join-Path $Repo "qwenvl3\transformers_replace\models"
if (Test-Path $src) {
    Copy-Item -Recurse -Force (Join-Path $src "*") (Join-Path $tfd "models")
    Write-Host "  已覆盖到 $tfd\models"
} else {
    Write-Host "  [跳过] 没有替换件目录"
}

# ---------------------------------------------------------------- 7. 补丁
Say "7/8 给上游打补丁（幂等，可 --revert）"
$patcher = Join-Path $PSScriptRoot "patches\apply_patches.py"
if (-not (Test-Path $patcher)) { throw "找不到补丁脚本：$patcher" }
& $PyExe $patcher --repo $Repo

# ---------------------------------------------------------------- 7.5 占位锚点
# 建模型需要 data/kmeans/*.npy（正常从 checkpoint 导出，见 mk_anchors.py）。
# 这里先写**形状正确、数值随机**的占位文件，只为让 build 通过；真实推理前必须换成
# 从 checkpoint 导出的真锚点，否则轨迹先验是错的。
Say "7.5/8 占位锚点（仅为让 build 通过，真实推理前必须替换）"
& $PyExe (Join-Path $PSScriptRoot "mk_placeholder_anchors.py") --repo $Repo

# ---------------------------------------------------------------- 8. 自检
Say "8/8 快速自检（不需要权重）"
$probe = Join-Path $WorkDir "probe_env.py"
@'
import torch
print('  torch', torch.__version__, 'cuda', torch.version.cuda)
if torch.cuda.is_available():
    print('  cap', torch.cuda.get_device_capability(0), torch.cuda.get_device_name(0))
    x = torch.randn(1024, 1024, device='cuda', dtype=torch.bfloat16)
    y = x @ x
    torch.cuda.synchronize()
    print('  bf16 matmul finite', bool(torch.isfinite(y).all()))
try:
    import flash_attn
    print('  flash_attn', flash_attn.__version__)
except ImportError:
    print('  flash_attn 未安装（预期：用 SDPA 补丁替代）')
'@ | Set-Content -Encoding UTF8 $probe
& $PyExe $probe

Write-Host ""
Write-Host "完成。下一步：先用随机权重建模型验证 import 链（不需要权重），" -ForegroundColor Green
Write-Host "再下权重（Qwen3-VL-2B + stage3 ckpt，约 10 GB）。" -ForegroundColor Green
