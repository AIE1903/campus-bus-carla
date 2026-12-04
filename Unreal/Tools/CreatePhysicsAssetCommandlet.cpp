#include "CreatePhysicsAssetCommandlet.h"

#include "Engine/SkeletalMesh.h"
#include "PhysicsEngine/PhysicsAsset.h"
#include "PhysicsAssetUtils.h"
#include "PhysicsEngine/BodySetup.h"
#include "PhysicsEngine/BoxElem.h"
#include "PhysicsEngine/AggregateGeom.h"
#include "AssetRegistryModule.h"
#include "FileHelpers.h"
#include "Misc/PackageName.h"
#include "UObject/Package.h"
#include "UObject/UObjectGlobals.h"

DEFINE_LOG_CATEGORY_STATIC(LogCreatePhysicsAsset, Log, All);

int32 UCreatePhysicsAssetCommandlet::Main(const FString& Params)
{
	TArray<FString> Tokens;
	TArray<FString> Switches;
	TMap<FString, FString> Map;
	ParseCommandLine(*Params, Tokens, Switches, Map);

	const FString* MeshPathPtr = Map.Find(TEXT("mesh"));
	const FString* OutPathPtr = Map.Find(TEXT("out"));
	FString MeshPath = MeshPathPtr ? *MeshPathPtr : FString();
	FString OutPath = OutPathPtr ? *OutPathPtr : FString();

	if (MeshPath.IsEmpty())
	{
		UE_LOG(LogCreatePhysicsAsset, Error, TEXT("缺少 -mesh=<SkeletalMesh 路径>"));
		return 1;
	}
	if (OutPath.IsEmpty())
	{
		OutPath = MeshPath + TEXT("_PhysicsAsset");
	}

	const FString* SkeletonPathPtr = Map.Find(TEXT("skeleton"));
	const FString SkeletonPath = SkeletonPathPtr ? *SkeletonPathPtr : FString();

	UE_LOG(LogCreatePhysicsAsset, Display, TEXT("MESH %s"), *MeshPath);
	UE_LOG(LogCreatePhysicsAsset, Display, TEXT("OUT  %s"), *OutPath);
	UE_LOG(LogCreatePhysicsAsset, Display, TEXT("SKEL_PATH %s"), SkeletonPath.IsEmpty() ? TEXT("(none)") : *SkeletonPath);

	USkeletalMesh* Mesh = LoadObject<USkeletalMesh>(nullptr, *MeshPath);
	if (Mesh == nullptr)
	{
		UE_LOG(LogCreatePhysicsAsset, Error, TEXT("加载 SkeletalMesh 失败：%s"), *MeshPath);
		return 2;
	}

	if (Mesh->Skeleton == nullptr && !SkeletonPath.IsEmpty())
	{
		USkeleton* FoundSkeleton = LoadObject<USkeleton>(nullptr, *SkeletonPath);
		if (FoundSkeleton != nullptr)
		{
			Mesh->Skeleton = FoundSkeleton;
			Mesh->MarkPackageDirty();
			UE_LOG(LogCreatePhysicsAsset, Display, TEXT("SKELETON_ASSIGNED %s"), *FoundSkeleton->GetPathName());
		}
		else
		{
			UE_LOG(LogCreatePhysicsAsset, Error, TEXT("加载 Skeleton 失败：%s"), *SkeletonPath);
		}
	}

	const USkeleton* Skeleton = Mesh->Skeleton;
	UE_LOG(LogCreatePhysicsAsset, Display, TEXT("SKELETON %s"), Skeleton ? *Skeleton->GetPathName() : TEXT("None"));
	UE_LOG(LogCreatePhysicsAsset, Display, TEXT("REFBONES %d"), Mesh->RefSkeleton.GetNum());
	if (Skeleton)
	{
		UE_LOG(LogCreatePhysicsAsset, Display, TEXT("SKEL_BONES %d"), Skeleton->GetReferenceSkeleton().GetNum());
	}
	for (int32 BoneIndex = 0; BoneIndex < Mesh->RefSkeleton.GetNum(); ++BoneIndex)
	{
		UE_LOG(LogCreatePhysicsAsset, Display, TEXT("  BONE %d %s"), BoneIndex, *Mesh->RefSkeleton.GetBoneName(BoneIndex).ToString());
	}

	const bool bUseBox = true;  // 默认就用盒子（自动生成的是胶囊，会刮地）
	UPhysicsAsset* PhysicsAsset = LoadObject<UPhysicsAsset>(nullptr, *OutPath);
	if (PhysicsAsset == nullptr)
	{
		const FString AssetName = FPackageName::GetShortName(OutPath);
		UPackage* Package = CreatePackage(nullptr, *OutPath);
		PhysicsAsset = NewObject<UPhysicsAsset>(Package, *AssetName, RF_Public | RF_Standalone | RF_Transactional);

		if (bUseBox)
		{
			// 手工放一个车身盒：中心 (0,0,180) cm，半尺寸 (600,157,140) cm。
			// 盒子底部在 40 cm，高于轮底，避免车身壳刮地。
			USkeletalBodySetup* Body = NewObject<USkeletalBodySetup>(PhysicsAsset, NAME_None, RF_Transactional);
			Body->BoneName = TEXT("Vehicle_Base");
			FKBoxElem Box;
			Box.X = 550.0f;
			Box.Y = 140.0f;
			Box.Z = 120.0f;
			Box.Center = FVector(0.0f, 0.0f, 230.0f);
			Box.Rotation = FRotator::ZeroRotator;
			Body->AggGeom.BoxElems.Add(Box);
			PhysicsAsset->SkeletalBodySetups.Add(Body);
			PhysicsAsset->UpdateBodySetupIndexMap();
			PhysicsAsset->UpdateBoundsBodiesArray();
			Mesh->PhysicsAsset = PhysicsAsset;
			Mesh->MarkPackageDirty();
			UE_LOG(LogCreatePhysicsAsset, Display, TEXT("BOX_BODY added on Vehicle_Base"));
		}
		else
		{
			FPhysAssetCreateParams CreateParams;
			FText ErrorMessage;
			const bool bCreated = FPhysicsAssetUtils::CreateFromSkeletalMesh(PhysicsAsset, Mesh, CreateParams, ErrorMessage, true);
			if (!bCreated)
			{
				UE_LOG(LogCreatePhysicsAsset, Error, TEXT("CreateFromSkeletalMesh 失败：%s"), *ErrorMessage.ToString());
				return 3;
			}
		}
	}

	FAssetRegistryModule::AssetCreated(PhysicsAsset);
	PhysicsAsset->MarkPackageDirty();
	Mesh->MarkPackageDirty();

	TArray<UPackage*> Packages;
	Packages.Add(PhysicsAsset->GetOutermost());
	Packages.Add(Mesh->GetOutermost());
	const bool bSaved = UEditorLoadingAndSavingUtils::SavePackages(Packages, true);

	UE_LOG(LogCreatePhysicsAsset, Display, TEXT("PHYSICS_ASSET %s"), *PhysicsAsset->GetPathName());
	UE_LOG(LogCreatePhysicsAsset, Display, TEXT("BODIES %d"), PhysicsAsset->SkeletalBodySetups.Num());
	for (int32 BodyIndex = 0; BodyIndex < PhysicsAsset->SkeletalBodySetups.Num(); ++BodyIndex)
	{
		USkeletalBodySetup* Body = PhysicsAsset->SkeletalBodySetups[BodyIndex];
		UE_LOG(LogCreatePhysicsAsset, Display, TEXT("BODY %d bone=%s boxes=%d spheres=%d capsules=%d convex=%d"),
			BodyIndex, *Body->BoneName.ToString(), Body->AggGeom.BoxElems.Num(), Body->AggGeom.SphereElems.Num(),
			Body->AggGeom.SphylElems.Num(), Body->AggGeom.ConvexElems.Num());
		for (const FKBoxElem& Elem : Body->AggGeom.BoxElems)
		{
			UE_LOG(LogCreatePhysicsAsset, Display, TEXT("  BOXELEM x=%.1f y=%.1f z=%.1f center=(%.1f,%.1f,%.1f)"),
				Elem.X, Elem.Y, Elem.Z, Elem.Center.X, Elem.Center.Y, Elem.Center.Z);
		}
	}
	const TArray<FTransform>& RefPoses = Mesh->RefSkeleton.GetRefBonePose();
	for (int32 BoneIndex = 0; BoneIndex < RefPoses.Num(); ++BoneIndex)
	{
		const FVector Loc = RefPoses[BoneIndex].GetLocation();
		const FRotator Rot = RefPoses[BoneIndex].Rotator();
		UE_LOG(LogCreatePhysicsAsset, Display, TEXT("  REFPOSE %d %s loc=(%.1f,%.1f,%.1f) rot=(%.1f,%.1f,%.1f)"), BoneIndex,
			*Mesh->RefSkeleton.GetBoneName(BoneIndex).ToString(), Loc.X, Loc.Y, Loc.Z,
			Rot.Pitch, Rot.Yaw, Rot.Roll);
	}
	UE_LOG(LogCreatePhysicsAsset, Display, TEXT("SAVED %s"), bSaved ? TEXT("true") : TEXT("false"));
	return bSaved ? 0 : 4;
}
