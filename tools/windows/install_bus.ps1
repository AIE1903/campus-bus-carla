$src='C:\carla\build\carla\Unreal\CarlaUE4\Saved\Cooked\WindowsNoEditor\CarlaUE4\Content'
$dst='C:\carla\CarlaUE4\Content'
$stamp=Get-Date -Format 'yyyyMMdd-HHmmss'
$bk="C:\carla\official-backup\$stamp"
New-Item -ItemType Directory -Force -Path $bk | Out-Null
Copy-Item "$dst\Carla\Blueprints\Vehicles\VehicleFactory.uasset" "$bk\VehicleFactory.uasset" -Force
Copy-Item "$dst\Carla\Blueprints\Vehicles\VehicleFactory.uexp" "$bk\VehicleFactory.uexp" -Force
"BACKUP $bk"
New-Item -ItemType Directory -Force -Path "$dst\CampusBus" | Out-Null
Copy-Item "$src\CampusBus\*" "$dst\CampusBus\" -Force
New-Item -ItemType Directory -Force -Path "$dst\Carla\Blueprints\Vehicles\CampusBus" | Out-Null
Copy-Item "$src\Carla\Blueprints\Vehicles\CampusBus\*" "$dst\Carla\Blueprints\Vehicles\CampusBus\" -Force
Copy-Item "$src\Carla\Blueprints\Vehicles\VehicleFactory.uasset" "$dst\Carla\Blueprints\Vehicles\" -Force
Copy-Item "$src\Carla\Blueprints\Vehicles\VehicleFactory.uexp" "$dst\Carla\Blueprints\Vehicles\" -Force
"COPIED"
Get-ChildItem "$dst\CampusBus" | ForEach-Object { "  $($_.Name) $($_.Length)" }
Get-ChildItem "$dst\Carla\Blueprints\Vehicles\CampusBus" | ForEach-Object { "  $($_.Name) $($_.Length)" }
Get-ChildItem "$dst\Carla\Blueprints\Vehicles\VehicleFactory.*" | ForEach-Object { "  $($_.Name) $($_.Length)" }
