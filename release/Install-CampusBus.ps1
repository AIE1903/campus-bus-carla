param(
    [Parameter(Mandatory)][string]$CarlaRoot
)

# 把校巴资产装进官方 CARLA 0.9.16 Windows 包。
#
# 只做三件事：
#   1. 备份官方的 VehicleFactory（不覆盖就装不了校巴）
#   2. 拷贝 Content/CampusBus 与 Content/Carla/Blueprints/Vehicles/CampusBus
#   3. 替换 VehicleFactory
#
# **不改 DefaultEngine.ini**。地图设置属于下园地图包的事，校巴包不碰它，
# 这样两个包可以按任意顺序安装。

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath $CarlaRoot).Path
$project = Join-Path $root 'CarlaUE4'
$shipping = Join-Path $project 'Binaries/Win64/CarlaUE4-Win64-Shipping.exe'
$content = Join-Path $project 'Content'
$assets = Join-Path $PSScriptRoot 'Content'

if (!(Test-Path -LiteralPath $shipping -PathType Leaf)) {
    throw 'CarlaRoot 要指向解压后的 CARLA 0.9.16 Windows 目录（里面有 CarlaUE4/Binaries/Win64/CarlaUE4-Win64-Shipping.exe）。'
}
if (!(Test-Path -LiteralPath $assets -PathType Container)) {
    throw '压缩包不完整：找不到 Content 目录。请完整解压后再运行。'
}

# 1. 备份官方 VehicleFactory
$factoryDir = Join-Path $content 'Carla/Blueprints/Vehicles'
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$backup = Join-Path $factoryDir "VehicleFactory.bak-$stamp"
foreach ($ext in @('uasset', 'uexp')) {
    $src = Join-Path $factoryDir "VehicleFactory.$ext"
    if (Test-Path -LiteralPath $src) {
        Copy-Item -LiteralPath $src -Destination "$backup.$ext"
    }
}
Write-Host "已备份 VehicleFactory 到 VehicleFactory.bak-$stamp.*"

# 2. 拷贝资产（保持相对路径）
$files = Get-ChildItem -LiteralPath $assets -Recurse -File
foreach ($file in $files) {
    $relative = $file.FullName.Substring($assets.Length + 1)
    $target = Join-Path $content $relative
    $parent = Split-Path -Parent $target
    if (!(Test-Path -LiteralPath $parent)) {
        New-Item -ItemType Directory -Path $parent -Force | Out-Null
    }
    Copy-Item -LiteralPath $file.FullName -Destination $target -Force
}
Write-Host "已拷贝 $($files.Count) 个资产文件"

# 3. 校验
$mesh = Join-Path $content 'CampusBus/CampusBus_AIE1903.uasset'
$bp = Join-Path $content 'Carla/Blueprints/Vehicles/CampusBus/BP_CampusBus.uasset'
$factory = Join-Path $factoryDir 'VehicleFactory.uasset'
foreach ($path in @($mesh, $bp, $factory)) {
    if (!(Test-Path -LiteralPath $path -PathType Leaf)) {
        throw "安装后缺少文件：$path"
    }
}
Write-Host ''
Write-Host '校巴已安装。'
Write-Host ''
Write-Host '确认方式（把下面四行存成 check.py 后执行）：'
Write-Host '  import carla'
Write-Host '  c = carla.Client("127.0.0.1", 2000); c.set_timeout(60)'
Write-Host '  ids = [b.id for b in c.get_world().get_blueprint_library().filter("vehicle.*")]'
Write-Host '  print(len(ids), "vehicle.aie1903.campusbus" in ids)'
Write-Host ''
Write-Host '期望输出：42 True'
Write-Host ''
Write-Host '要恢复官方 VehicleFactory：把 VehicleFactory.bak-*.uasset/.uexp 改回 VehicleFactory.uasset/.uexp。'
