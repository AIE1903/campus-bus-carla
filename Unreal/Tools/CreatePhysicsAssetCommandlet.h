// 给 SkeletalMesh 补一个 PhysicsAsset（引擎里「Create Physics Asset」那一步）。
// 用法：
//   UE4Editor-Cmd.exe <project> -run=CreatePhysicsAsset \
//       -mesh=/Game/CampusBus/CampusBus_AIE1903 \
//       -out=/Game/CampusBus/CampusBus_AIE1903_PhysicsAsset

#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"
#include "CreatePhysicsAssetCommandlet.generated.h"

UCLASS()
class UCreatePhysicsAssetCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	virtual int32 Main(const FString& Params) override;
};
