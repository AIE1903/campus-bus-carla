for ($n=1; $n -le 3; $n++) {
  Get-Process CarlaUE4-Win64-Shipping -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue
  Start-Sleep -Seconds 2
  $dir='C:\carla\CarlaUE4\Binaries\Win64'
  $p=Start-Process -FilePath "$dir\CarlaUE4-Win64-Shipping.exe" -ArgumentList '-carla-server','-world-port=2000','-RenderOffScreen','-windowed','-ResX=640','-ResY=360','-SystemSettings=Undergarden' -WorkingDirectory $dir -PassThru
  for ($i=1; $i -le 60; $i++) { Start-Sleep -Seconds 3; if (Get-NetTCPConnection -LocalPort 2000 -ErrorAction SilentlyContinue) { break } }
  $py=Start-Process -FilePath 'C:\Program Files\Python312\python.exe' -ArgumentList 'C:\carla\tools\run_shuttle_bus.py','--carla-root','C:\carla','--no-render' -Wait -PassThru -RedirectStandardOutput "C:\carla\shuttle_run$n.txt" -RedirectStandardError "C:\carla\shuttle_run${n}_err.txt"
  "RUN$n EXIT=$($py.ExitCode)"
  if (-not $p.HasExited) { Stop-Process -Id $p.Id -Force }
}
