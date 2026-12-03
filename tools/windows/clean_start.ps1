Get-Process UE4Editor,UE4Editor-Cmd,CarlaUE4,CarlaUE4-Win64-Shipping -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue
Start-Sleep -Seconds 5
$c=Get-NetTCPConnection -LocalPort 2000 -ErrorAction SilentlyContinue
if ($c) { "PORT_STILL_OPEN $($c.OwningProcess)" } else { 'PORT_FREE' }
$dir='C:\carla\CarlaUE4\Binaries\Win64'
$p=Start-Process -FilePath "$dir\CarlaUE4-Win64-Shipping.exe" -ArgumentList '-carla-server','-world-port=2000','-RenderOffScreen','-windowed','-ResX=320','-ResY=180','-SystemSettings=Undergarden' -WorkingDirectory $dir -PassThru
"STARTED pid=$($p.Id)"
for ($i=1; $i -le 40; $i++) { Start-Sleep -Seconds 3; if (Get-NetTCPConnection -LocalPort 2000 -ErrorAction SilentlyContinue) { "PORT_OPEN after $($i*3)s"; break } }
