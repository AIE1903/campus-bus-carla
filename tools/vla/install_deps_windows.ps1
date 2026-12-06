# 装齐「免编译」路径需要的 Python 包（torch 已单独装好）。
# 清单是 2026-12-06 在 Linux CPU + py3.10 + torch 2.8.0 上逐个试出来的。
$ErrorActionPreference = 'Continue'
$Py = "C:\vla\env310\Scripts\python.exe"
$Idx = "https://pypi.tuna.tsinghua.edu.cn/simple"
$Log = "C:\vla\deps.log"
function Log($m) { $l = "[{0}] {1}" -f (Get-Date -Format 'HH:mm:ss'), $m; Write-Host $l; Add-Content $Log $l -Encoding UTF8 }

Log "start"
$groups = @(
  @("torchvision==0.23.0"),
  @("setuptools==69.5.1", "wheel"),
  @("numpy<2", "einops==0.8.1", "opencv-python-headless==4.8.1.78", "packaging", "pyyaml", "addict", "yapf", "pillow"),
  @("transformers==4.57.1", "peft==0.13.2", "qwen-vl-utils==0.0.14", "accelerate", "timm"),
  @("mmdet==2.28.2"),
  @("deepspeed==0.14.4"),
  @("IPython", "prettytable", "py-trees", "psutil", "xmlschema", "tabulate", "six", "dictor", "transforms3d", "networkx", "laspy", "motmetrics", "tensorboard", "scikit-learn", "pandas", "tqdm", "pyquaternion", "plyfile", "nuscenes-devkit", "shapely", "matplotlib", "scikit-image")
)
$i = 0
foreach ($g in $groups) {
  $i++
  Log ("group {0}: {1}" -f $i, ($g -join ' '))
  if ($g[0] -eq "torchvision==0.23.0") {
    $env:DS_BUILD_OPS = "0"
    & uv pip install --python $Py --index-url https://download.pytorch.org/whl/cpu --no-deps $g[0] 2>&1 | Select-Object -Last 1 | ForEach-Object { Log $_ }
  } elseif ($g[0] -eq "deepspeed==0.14.4") {
    $env:DS_BUILD_OPS = "0"
    & uv pip install --python $Py --index-url $Idx $g 2>&1 | Select-Object -Last 1 | ForEach-Object { Log $_ }
  } else {
    & uv pip install --python $Py --index-url $Idx @g 2>&1 | Select-Object -Last 1 | ForEach-Object { Log $_ }
  }
}
Log "verify"
& $Py C:\vla\probe_env.py 2>&1 | ForEach-Object { Log $_ }
Log "DONE"
