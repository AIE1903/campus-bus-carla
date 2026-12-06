# 在 Windows 上把「建模型」这条路走通：解包 → mmcv(PyPI 纯 Python) → 占位锚点 →
# 打补丁(含 mmcv 本体) → 拉 VLM processor 文件 → 建模型探针。
$ErrorActionPreference = 'Continue'
$PY  = "C:\vla\env310\Scripts\python.exe"
$Log = "C:\vla\build.log"
$Idx = "https://pypi.tuna.tsinghua.edu.cn/simple"
$Repo = "C:\vla\unidrivevla"
$Vlm = "C:\vla\models\Qwen3-VL-2B-Instruct"
function Log($m) { $l = "[{0}] {1}" -f (Get-Date -Format 'HH:mm:ss'), $m; Write-Host $l; Add-Content $Log $l -Encoding UTF8 }

Log "1/6 解包插件源码"
if (-not (Test-Path "$Repo\Bench2Drive\projects")) {
    New-Item -ItemType Directory -Force -Path $Repo | Out-Null
    & tar.exe -xzf C:\vla\udvla-plugin.tgz -C $Repo
}
Log ("   plugins exists: " + (Test-Path "$Repo\Bench2Drive\projects"))

Log "2/6 mmcv 1.7.2（PyPI 纯 Python 构建，MMCV_WITH_OPS=0）"
$env:MMCV_WITH_OPS = "0"
& uv pip install --python $PY --index-url $Idx --no-build-isolation "mmcv==1.7.2" 2>&1 | Select-Object -Last 2 | ForEach-Object { Log $_ }
$sp = (& $PY -c "import mmcv,os;print(os.path.dirname(os.path.dirname(mmcv.__file__)))").Trim()
Log ("  site-packages = " + $sp)
Log ("  mmcv cuda ext?  " + (& $PY -c "import os,mmcv;p=os.path.join(os.path.dirname(mmcv.__file__),'_ext.cpython-310-x86_64-linux-gnu.so');print(os.path.exists(p))").Trim())

Log "3/6 占位锚点"
& $PY C:\vla\mk_placeholder_anchors.py --repo $Repo 2>&1 | ForEach-Object { Log $_ }

Log "4/6 补丁（插件 + 已安装的 mmcv）"
& $PY C:\vla\apply_patches.py --repo $Repo --mmcv-dir $sp 2>&1 | ForEach-Object { Log $_ }

Log "5/6 VLM processor 文件（走 hf-mirror）"
$env:HF_ENDPOINT = "https://hf-mirror.com"
& $PY -c "from huggingface_hub import snapshot_download; snapshot_download('Qwen/Qwen3-VL-2B-Instruct', local_dir=r'$Vlm', allow_patterns=['*.json','*.txt','*.model']); print('processor ok')" 2>&1 | Select-Object -Last 3 | ForEach-Object { Log $_ }

Log "6/6 建模型探针"
& $PY C:\vla\probe_build_windows.py --repo $Repo --vlm $Vlm 2>&1 | ForEach-Object { Log $_ }
Log "DONE"
