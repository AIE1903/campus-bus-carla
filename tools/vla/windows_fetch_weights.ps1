# 在 Windows 本机下载权重（走 hf-mirror，国内快；断点续传由 huggingface_hub 负责）
$ErrorActionPreference = 'Continue'
$PY  = "C:\vla\env310\Scripts\python.exe"
$Log = "C:\vla\weights.log"
function Log($m) { $l = "[{0}] {1}" -f (Get-Date -Format 'HH:mm:ss'), $m; Write-Host $l; Add-Content $Log $l -Encoding UTF8 }

$env:HF_ENDPOINT = "https://hf-mirror.com"
Log "start (HF_ENDPOINT=$env:HF_ENDPOINT)"

Log "1/2 Qwen3-VL-2B-Instruct（约 4 GB）"
& $PY -c "from huggingface_hub import snapshot_download; p=snapshot_download('Qwen/Qwen3-VL-2B-Instruct', local_dir=r'C:\vla\models\Qwen3-VL-2B-Instruct'); print('vlm ok', p)" 2>&1 | Select-Object -Last 3 | ForEach-Object { Log $_ }

Log "2/2 UniDriveVLA Stage3 ckpt（约 5.9 GB）"
& $PY -c "from huggingface_hub import hf_hub_download; p=hf_hub_download('owl10/UniDriveVLA_B2D_Base_Stage3','UniDriveVLA_Stage3_Bench2drive_2B.pt',local_dir=r'C:\vla\models'); print('ckpt ok', p)" 2>&1 | Select-Object -Last 3 | ForEach-Object { Log $_ }

Log "sizes:"
Get-ChildItem C:\vla\models -Recurse -File -ErrorAction SilentlyContinue |
  Where-Object { $_.Length -gt 10MB } |
  ForEach-Object { Log ("  " + $_.FullName + " = " + [math]::Round($_.Length/1MB) + " MB") }
Log "DONE"
