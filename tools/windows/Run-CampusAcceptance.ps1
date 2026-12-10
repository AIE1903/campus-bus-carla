# 校园一元验收：预检 → 窗口启动 → 跟随 → 录屏 → 跑批次 → 打包证据
#
# 拿到 GPU 后的一条命令（PowerShell，工作目录不限）：
#
#   powershell -ExecutionPolicy Bypass -File .\tools\windows\Run-CampusAcceptance.ps1 `
#     -Tag agentfix0754 -SourceManifest frozen\agentfix0754\manifest.json `
#     -RoutesDir D:\campus-registry -CarlaRoot D:\CARLA_0.9.16 -LaunchCarla
#
# 设计原则（对应 docs/campus-acceptance.md）：
#   * 预检不过就停，不产生「看起来像验收」的 run；
#   * 车厢窗口必须人工确认是下园、看得到校巴，脚本不替人判断画面；
#   * 录屏只有确认存在 ffmpeg 才自动开，否则明确提示人工开始，绝不写「录屏完成」；
#   * 任何一步失败都继续收证据，不删除失败 run；
#   * 不提交、不推送任何 git 内容。
#
# 注意：本脚本只在本机做过语法检查，真实 CARLA 运行需在 GPU 机器上复核。

[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)][string]$Tag,
    [string]$SourceManifest = "",
    [Parameter(Mandatory = $true)][string]$RoutesDir,
    [string]$CarlaRoot = "D:\CARLA_0.9.16",
    [int]$CarlaPort = 2000,
    [string]$Python = "python",
    [string]$Model = "Qwen/Qwen2.5-VL-7B-Instruct",
    [string]$ModelPath = "",
    [string]$YoloWeights = "",
    [ValidateSet("campus-integrated", "campus-safety", "campus-temporal", "all")]
    [string]$Suite = "campus-integrated",
    [switch]$LaunchCarla,
    [switch]$SkipVisualConfirmation,
    [switch]$NoVideo,
    [double]$MaxPlanS = 240,
    [double]$Duration = 0,
    [string]$EvidenceDir = "evidence"
)

$ErrorActionPreference = "Stop"
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$Stamp = Get-Date -Format "yyyyMMdd_HHmmss"
$EvidenceRoot = Join-Path $RepoRoot $EvidenceDir
$RunDir = Join-Path $EvidenceRoot "$Tag-$Stamp"
New-Item -ItemType Directory -Force -Path $RunDir | Out-Null

$Routes = Join-Path $RoutesDir "undergarden_routes.json"
$Stations = Join-Path $RoutesDir "undergarden_stations.json"
$RequiredPlan = Join-Path $RepoRoot "missions\campus_min_stations.json"
$Failures = New-Object System.Collections.Generic.List[string]
$VideoFile = $null
$VideoProcess = $null
$CarlaProcess = $null

function Write-Step([string]$Text) {
    Write-Host ""
    Write-Host "=== $Text ===" -ForegroundColor Cyan
}

function Add-Failure([string]$Text) {
    $Failures.Add($Text) | Out-Null
    Write-Host "[FAIL] $Text" -ForegroundColor Red
}

function Invoke-Python([string[]]$Arguments) {
    # 直接写主机流：否则子进程 stdout 会一起成为函数返回值，$code 变成一堆日志行。
    & $Python @Arguments 2>&1 | ForEach-Object { Write-Host $_ }
    return $LASTEXITCODE
}

function Test-CarlaPort([int]$Port) {
    # 不用 Test-NetConnection：Windows PowerShell 5.1 与 PowerShell 7 的参数集不同。
    $client = $null
    try {
        $client = New-Object System.Net.Sockets.TcpClient
        $task = $client.ConnectAsync("127.0.0.1", $Port)
        return ($task.Wait(2000) -and $client.Connected)
    } catch {
        return $false
    } finally {
        if ($client) { $client.Close() }
    }
}

function Save-Screenshot([string]$Name) {
    try {
        Add-Type -AssemblyName System.Windows.Forms, System.Drawing
        $bounds = [System.Windows.Forms.SystemInformation]::VirtualScreen
        $bitmap = New-Object System.Drawing.Bitmap $bounds.Width, $bounds.Height
        $graphics = [System.Drawing.Graphics]::FromImage($bitmap)
        $graphics.CopyFromScreen($bounds.Location, [System.Drawing.Point]::Empty, $bounds.Size)
        $path = Join-Path $RunDir "$Name.png"
        $bitmap.Save($path, [System.Drawing.Imaging.ImageFormat]::Png)
        $graphics.Dispose()
        $bitmap.Dispose()
        Write-Host "截图: $path"
    } catch {
        Add-Failure "截图失败（$Name）: $($_.Exception.Message)"
    }
}

Push-Location $RepoRoot
try {
    # ---------------------------------------------------------------- 1) 源码
    Write-Step "1/8 源码快照校验"
    if ($SourceManifest) {
        if (-not (Test-Path $SourceManifest)) {
            Add-Failure "源码清单不存在: $SourceManifest"
        } else {
            $code = Invoke-Python @("scripts\check_source_manifest.py", "--manifest", $SourceManifest,
                                    "--json", (Join-Path $RunDir "source_check.json"))
            if ($code -ne 0) { Add-Failure "源码清单与工作树不一致（云端请重新同步，不要就地修改）" }
        }
    } else {
        Write-Host "未提供 -SourceManifest：本轮不能声称「按冻结源码运行」"
        Add-Failure "缺少 -SourceManifest"
    }

    # ---------------------------------------------------------------- 2) 预检
    Write-Step "2/8 资产与依赖预检"
    $preflight = Join-Path $RunDir "preflight.json"
    $preflightArgs = @("scripts\preflight_campus.py",
        "--routes", $Routes, "--stations", $Stations,
        "--required-plan", $RequiredPlan,
        "--model", $Model, "--out", $preflight)
    if ($ModelPath) { $preflightArgs += @("--model-path", $ModelPath) }
    if ($YoloWeights) { $preflightArgs += @("--yolo-weights", $YoloWeights) }
    if ($SourceManifest) { $preflightArgs += @("--source-manifest", $SourceManifest) }
    $code = Invoke-Python $preflightArgs
    if ($code -ne 0) { Add-Failure "离线预检未通过（看 $preflight）" }

    # ---------------------------------------------------------------- 3) 启动
    Write-Step "3/8 CARLA 窗口"
    $shipping = Join-Path $CarlaRoot "CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe"
    if ($LaunchCarla) {
        if (-not (Test-Path $shipping)) {
            Add-Failure "找不到 $shipping"
        } else {
            Write-Host "启动: $shipping -carla-server -world-port=$CarlaPort -dx12 -windowed -quality-level=Epic -SystemSettings=Undergarden"
            $CarlaProcess = Start-Process -FilePath $shipping -WorkingDirectory (Split-Path $shipping) `
                -ArgumentList @("-carla-server", "-world-port=$CarlaPort", "-dx12", "-windowed",
                               "-quality-level=Epic", "-SystemSettings=Undergarden") -PassThru
            $deadline = (Get-Date).AddMinutes(6)
            do {
                Start-Sleep -Seconds 5
                $open = Test-CarlaPort $CarlaPort
            } while (-not $open -and (Get-Date) -lt $deadline)
            if (-not $open) { Add-Failure "端口 $CarlaPort 6 分钟内没有起来" }
        }
    } else {
        Write-Host "使用已在运行的服务端（-LaunchCarla 未开）"
    }

    # ---------------------------------------------------------------- 4) 实机检查
    Write-Step "4/8 实机地图／车辆／包围盒"
    $carlaCheck = Join-Path $RunDir "carla_check.json"
    $carlaArgs = @("scripts\preflight_campus.py",
        "--routes", $Routes, "--stations", $Stations,
        "--required-plan", $RequiredPlan,
        "--model", $Model, "--out", $carlaCheck, "--connect", "--port", "$CarlaPort")
    if ($ModelPath) { $carlaArgs += @("--model-path", $ModelPath) }
    if ($YoloWeights) { $carlaArgs += @("--yolo-weights", $YoloWeights) }
    $code = Invoke-Python $carlaArgs
    if ($code -ne 0) { Add-Failure "实机预检未通过（看 $carlaCheck）" }

    # ---------------------------------------------------------------- 5) 人工确认
    Write-Step "5/8 人工确认画面"
    Save-Screenshot "before_human_confirm"
    if (-not $SkipVisualConfirmation) {
        $answer = Read-Host "请在 CARLA 窗口确认：是下园地图、看得到 12 米校巴。输入 ok 继续"
        if ($answer -ne "ok") {
            throw "人工未确认画面：停止后续自动驾驶测试（截图与预检已保留）"
        }
    } else {
        Write-Host "已跳过人工确认（-SkipVisualConfirmation）；本次结论不能写成「人工确认过画面」" -ForegroundColor Yellow
    }

    # ---------------------------------------------------------------- 6) 录屏
    Write-Step "6/8 录屏"
    $ffmpeg = Get-Command ffmpeg -ErrorAction SilentlyContinue
    if ($NoVideo) {
        Write-Host "按要求不录屏；证据里会写「无录屏」"
    } elseif ($ffmpeg) {
        $VideoFile = Join-Path $RunDir "screen.mkv"   # mkv 容忍强制结束
        Write-Host "开始录屏: $VideoFile"
        $VideoProcess = Start-Process -FilePath $ffmpeg.Source -PassThru -WindowStyle Hidden -ArgumentList @(
            "-y", "-f", "gdigrab", "-framerate", "30", "-i", "desktop",
            "-c:v", "libx264", "-preset", "ultrafast", "-flush_packets", "1", $VideoFile)
    } else {
        Write-Host "没有 ffmpeg：请人工开始录屏，并在回传里标明「录屏由人工完成」" -ForegroundColor Yellow
        Write-Host "不得在没有视频的情况下写成「录屏完成」"
    }

    # ---------------------------------------------------------------- 7) 批次
    Write-Step "7/8 运行验收批次"
    $suites = if ($Suite -eq "all") { @("campus-integrated", "campus-safety") } else { @($Suite) }
    foreach ($item in $suites) {
        $batchArgs = @("scripts\run_validation_matrix.py", "--suite", $item,
            "--routes", $Routes, "--stations", $Stations,
            "--model", $Model, "--max-plan-s", "$MaxPlanS")
        if ($Duration -gt 0) { $batchArgs += @("--duration", "$Duration") }
        if ($item -ne "campus-temporal") { $batchArgs += @("--record-inference-images") }
        $code = Invoke-Python $batchArgs
        Save-Screenshot "after_$item"
        if ($code -ne 0) { Add-Failure "批次 $item 有失败用例（见 manifest.json；证据照常保留）" }
    }

    # ---------------------------------------------------------------- 8) 证据
    Write-Step "8/8 证据打包"
    if ($VideoProcess -and -not $VideoProcess.HasExited) {
        Stop-Process -Id $VideoProcess.Id -Force
        Start-Sleep -Seconds 2
    }
    $packArgs = @("scripts\pack_campus_evidence.py", "--out", $EvidenceDir,
        "--tag", "$Tag-$Stamp", "--preflight", (Join-Path $RunDir "preflight.json"),
        "--screenshots", $RunDir, "--notes", "suite=$Suite port=$CarlaPort")
    if ($SourceManifest) { $packArgs += @("--source-manifest", $SourceManifest) }
    if ($VideoFile -and (Test-Path $VideoFile)) { $packArgs += @("--video", $VideoFile) }
    # 每个批次的 run 都在 runs/batches 下；按最新两个批次取证，找不到就整体跳过。
    $batches = Get-ChildItem (Join-Path $RepoRoot "runs\batches") -Directory -ErrorAction SilentlyContinue |
        Sort-Object LastWriteTime -Descending | Select-Object -First $suites.Count
    foreach ($batch in $batches) {
        $packArgs += @("--batch-id", $batch.Name)
    }
    $code = Invoke-Python $packArgs
    if ($code -ne 0) { Add-Failure "证据打包失败（run 目录仍在，可手工打包）" }
}
catch {
    Add-Failure $_.Exception.Message
}
finally {
    if ($VideoProcess -and -not $VideoProcess.HasExited) {
        Stop-Process -Id $VideoProcess.Id -Force -ErrorAction SilentlyContinue
    }
    Pop-Location
}

Write-Host ""
if ($Failures.Count -eq 0) {
    Write-Host "结论: PASS（这只说明脚本各步成功；验收结论以证据 ZIP 里的 manifest 与校园断言为准）" -ForegroundColor Green
} else {
    Write-Host "结论: FAIL / 未完成（$($Failures.Count) 项）" -ForegroundColor Red
    foreach ($item in $Failures) { Write-Host "  - $item" }
}
Write-Host "证据目录: $RunDir"
exit ($(if ($Failures.Count -eq 0) { 0 } else { 1 }))
