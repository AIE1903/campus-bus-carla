# fetch_and_install_torch.ps1 —— 在 Windows 本机分块下载 torch cu128 并安装
#
# 为什么要在本机跑而不是从 april-linux 逐块 ssh 推：
#   1) 这条链路上 SSH 会断（实测中途三次超时），逐块 ssh 一旦断就整轮作废；
#   2) 单连接整文件传输被限速到 ~250 KB/s，而 `curl -r` 分块能跑 3 MB/s；
#   3) 本机跑 → 用 Start-Process 脱离 SSH 会话，**SSH 断了下载继续**。
#
# 幂等可续传：每块先查已有大小，对了就跳过；失败重试 5 次。
#
# 用法：
#   powershell -ExecutionPolicy Bypass -File fetch_and_install_torch.ps1
# 脱离会话后台跑（推荐）：
#   Start-Process powershell -ArgumentList '-ExecutionPolicy','Bypass','-File','C:\vla\fetch_and_install_torch.ps1' -WindowStyle Hidden
# 看进度：Get-Content C:\vla\fetch.log -Tail 20

param(
    [string]$WorkDir = "C:\vla",
    [string]$Url = "https://mirrors.aliyun.com/pytorch-wheels/cu128/torch-2.8.0%2Bcu128-cp310-cp310-win_amd64.whl",
    [long]$Total = 3461427674,
    [int]$ChunkMB = 256,
    [string]$EnvDir = "C:\vla\env310"
)

$ErrorActionPreference = 'Continue'
$Chunk = [long]$ChunkMB * 1MB
$PartsDir = Join-Path $WorkDir "parts"
$Wheel = Join-Path $WorkDir "torch.whl"
$Log = Join-Path $WorkDir "fetch.log"
$Marker = Join-Path $WorkDir "torch_ready.txt"
$PyExe = Join-Path $EnvDir "Scripts\python.exe"

New-Item -ItemType Directory -Force -Path $PartsDir | Out-Null
Remove-Item $Marker -ErrorAction SilentlyContinue

function Log($msg) {
    $line = "[{0}] {1}" -f (Get-Date -Format 'HH:mm:ss'), $msg
    Write-Host $line
    Add-Content -Path $Log -Value $line -Encoding UTF8
}

Log "开始：total=$Total chunk=$Chunk"

$n = [int][math]::Ceiling($Total / $Chunk)
for ($i = 0; $i -lt $n; $i++) {
    $st = [long]$i * $Chunk
    $en = [math]::Min($st + $Chunk - 1, $Total - 1)
    $want = $en - $st + 1
    $name = Join-Path $PartsDir ("p{0:D2}" -f $i)

    $have = 0
    if (Test-Path $name) { $have = (Get-Item $name).Length }
    if ($have -eq $want) { Log ("p{0:D2} 已有，跳过 ({1})" -f $i, $have); continue }

    $ok = $false
    for ($attempt = 1; $attempt -le 5; $attempt++) {
        Log ("p{0:D2} 下载 {1}-{2} (第 {3} 次)" -f $i, $st, $en, $attempt)
        & curl.exe -s --max-time 600 -r "$st-$en" -o $name $Url
        $have = 0
        if (Test-Path $name) { $have = (Get-Item $name).Length }
        if ($have -eq $want) { $ok = $true; Log ("p{0:D2} 完成 ({1} 字节)" -f $i, $have); break }
        Log ("p{0:D2} 不完整 {1}/{2}" -f $i, $have, $want)
        Start-Sleep -Seconds 5
    }
    if (-not $ok) { Log ("失败：p{0:D2}" -f $i); exit 1 }
}

Log "全部块就绪，开始拼接"
$files = Get-ChildItem $PartsDir -Filter "p*" | Sort-Object Name
$names = $files | ForEach-Object { $_.FullName }
$src = ($names -join ' ')
& cmd.exe /c "copy /b $src `"$Wheel`" > NUL"
if (-not (Test-Path $Wheel)) { Log "拼接失败"; exit 1 }
$got = (Get-Item $Wheel).Length
Log ("wheel 大小 {0} / 期望 {1}" -f $got, $Total)
if ($got -ne $Total) { Log "大小不符，停止"; exit 1 }

Log "安装 torch（--no-deps，依赖在前一步已装）"
$uvOut = & uv pip install --python $PyExe --no-deps $Wheel 2>&1
$uvOut | Select-Object -Last 3 | ForEach-Object { Log $_ }

Log "验证"
$ver = & $PyExe -c "import torch;print(torch.__version__, torch.version.cuda, torch.cuda.is_available())" 2>&1
Log ("VERIFY " + ($ver -join ' '))
if (($ver -join ' ') -match '\+cu') {
    "torch_ready $(Get-Date -Format o)" | Set-Content -Path $Marker -Encoding UTF8
    Log "DONE"
} else {
    Log "torch 不是 CUDA 版，检查 UV_DEFAULT_INDEX 是否覆盖了索引"
    exit 1
}
