@echo off
call "C:\carla\build\UE4\Engine\Build\BatchFiles\Build.bat" CarlaUE4Editor Win64 Development -Project="C:\carla\build\carla\Unreal\CarlaUE4\CarlaUE4.uproject" -WaitMutex > C:\carla\build_cmdlet.log 2>&1
echo EXITCODE=%ERRORLEVEL%
