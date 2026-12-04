@echo off
"C:\carla\build\UE4\Engine\Binaries\Win64\UE4Editor-Cmd.exe" "C:\carla\build\carla\Unreal\CarlaUE4\CarlaUE4.uproject" -run=CreatePhysicsAsset -mesh="/Game/CampusBus/CampusBus_AIE1903.CampusBus_AIE1903_SM_MERGED_FbxScene_bus_C_0" -skeleton=/Game/CampusBus/CampusBus_AIE1903_SM_MERGED_FbxScene_bus_C_0_Skeleton -out=/Game/CampusBus/CampusBus_AIE1903_PhysicsAsset -box -unattended -nosplash -nullrhi -stdout > C:\carla\create_pa6.log 2>&1
echo EXITCODE=%ERRORLEVEL%
