Get-Process UE4Editor-Cmd,UE4Editor,CarlaUE4 -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue
Start-Sleep -Seconds 2
if (Test-Path 'C:\carla\cook-out') { Remove-Item 'C:\carla\cook-out' -Recurse -Force -ErrorAction SilentlyContinue }
$eng='C:\carla\build\UE4\Engine\Binaries\Win64\UE4Editor-Cmd.exe'
$proj='C:\carla\build\carla\Unreal\CarlaUE4\CarlaUE4.uproject'
$log='C:\carla\cook-bus.log'
Remove-Item $log -ErrorAction SilentlyContinue
$p=Start-Process -FilePath $eng -ArgumentList $proj,'-run=cook','-map=/Game/Carla/Maps/Town01','-cookdir=C:\carla\cook-out','-TargetPlatform=WindowsNoEditor','-unattended','-nosplash','-IgnoreCookErrors','-stdout' -WorkingDirectory 'C:\carla\build\carla\Unreal\CarlaUE4' -RedirectStandardOutput $log -RedirectStandardError 'C:\carla\cook-bus-err.log' -PassThru
"STARTED pid=$($p.Id)"
$p.WaitForExit()
"EXITED code=$($p.ExitCode)"
