#pragma once
#include "road_graph.h"
#include <array>
#include <atomic>
#include <cstdint>
#include <string>

namespace ai {

struct DuroDiffLockInfo;
struct VehicleCapabilityProfile;

struct FLinearColor {
    float R, G, B, A;
};

struct FStringView {
    const wchar_t* Data;
    int32_t Num;
    int32_t Max;
};

struct UEOffsets {
    // Classes
    uintptr_t cDrivingAI = 0;
    uintptr_t cVehicle = 0;
    uintptr_t cVehicleAIController = 0;
    uintptr_t cPoliceAIController = 0;
    uintptr_t cPlayerController = 0;
    uintptr_t cMTPlayerController = 0;
    uintptr_t cMTCharacter = 0;
    uintptr_t cMTCharMoveComp = 0;
    uintptr_t cPoliceSystem = 0;
    uintptr_t cPawn = 0;
    uintptr_t cActor = 0;
    uintptr_t cSceneComponent = 0;
    uintptr_t cHUD = 0;
    uintptr_t cInGameHUD = 0;
    uintptr_t cCanvas = 0;
    uintptr_t cWorld = 0;
    uintptr_t cGameState = 0;
    uintptr_t cNavigation = 0;
    uintptr_t cEngineComp = 0;
    uintptr_t cTransmissionComp = 0;
    uintptr_t cAudioComp = 0;
    uintptr_t cKismetSystemCDO = 0;
    uintptr_t cGameplayStaticsCDO = 0;
    uintptr_t cAISpawnSystem = 0;
    uintptr_t cActorComp = 0;
    uintptr_t cFXSystemComp = 0;
    uintptr_t cMTSpikePad = 0;
    uintptr_t cWheelComp = 0;
    uintptr_t cRoad = 0;
    uintptr_t cGameInstance = 0;
    uintptr_t cMTGameInstance = 0;
    uintptr_t cMTGameResource = 0;
    uintptr_t cDataTable = 0;
    uintptr_t cMaterialInstanceDynamic = 0;
    uintptr_t cDifferentialComp = 0;
    uintptr_t cTirePhysicsAsset = 0;
    uintptr_t cEngineDataAsset = 0;
    uintptr_t cLSDDataAsset = 0;
    uintptr_t cPrimitiveComp = 0;
    uintptr_t cMeshComp = 0;
    uintptr_t cKismetTextCDO = 0;
    uintptr_t cKismetStringCDO = 0;
    uintptr_t cTowingComp = 0;
    uintptr_t cStrapComp = 0;
    uintptr_t cCargoSpaceComp = 0;
    uintptr_t cMapTileManifest = 0;
    uintptr_t cMapTileCache = 0;
    uintptr_t cMTBreakable = 0;

    // Property offsets (resolved dynamically via api->field_offset)
    int drivingAI_Vehicle = -1;       // UMotorTownDrivingAI::Vehicle (+0x28)
    int actor_RootComp = -1;          // AActor::RootComponent (+0x1C0)
    int scene_RelLoc = -1;            // USceneComponent::RelativeLocation (+0x178)
    int scene_RelRot = -1;            // USceneComponent::RelativeRotation (+0x190)
    int scene_Velocity = -1;          // USceneComponent::ComponentVelocity (+0x1C0)
    int pawn_Controller = -1;         // APawn::Controller (+0x2E0)
    int pawn_AIControllerClass = -1;  // APawn::AIControllerClass
    int pc_AcknowledgedPawn = -1;     // APlayerController::AcknowledgedPawn (+0x358)
    int mtpc_DrivingChar = -1;        // AMotorTownPlayerController::Net_MyDrivingCharacter (+0xF80)
    int mtChar_AbilityComp = -1;      // AMTCharacter::AbilityComponent (+0x758)
    int police_NetSuspects = -1;      // AMTPolice::Net_Suspects (+0x2B8)
    int policeCtrl_SuspectTags = -1;  // AMTPoliceVehicleAIController::SuspectGameplayTags (+0x710)
    int policeCtrl_ChaseTarget = -1;  // AMTPoliceVehicleAIController::ChaseTargetActor (+0x758)
    int policeCtrl_LastSuspect = -1;  // AMTPoliceVehicleAIController::LastSuspect (+0x760)
    int vehicle_PoliceComp = -1;      // AMTVehicle::PoliceComponent (+0xC40)
    int vehicle_EngineComp = -1;      // AMTVehicle::EngineComponent (+0x788)
    int vehicle_SirenAudio = -1;      // AMTVehicle::SirenAudioComponent (+0x7D8)
    int vehicle_TransComp = -1;       // AMTVehicle::TransmissionComponent (+0x8C8)
    int vehicle_Throttle = -1;        // AMTVehicle::Throttle (+0xF64)
    int vehicle_Brake = -1;           // AMTVehicle::Brake (+0xF68)
    int vehicle_Steer = -1;           // AMTVehicle::Steer (+0xF6C)
    int vehicle_HandBrake = -1;       // AMTVehicle::HandBrake (+0xF88)
    int vehicle_Clutch = -1;          // AMTVehicle::Clutch (+0xF8C)
    int vehicle_ColdState = -1;       // AMTVehicle::NetLC_ColdState (+0x1540)
    int vehicle_Customization = -1;   // AMTVehicle::Customization (+0x1D28)
    int vehicle_CurrentRoad = -1;     // AMTVehicle::CurrentRoad (+0x2C40)
    int vehicle_WaterBodies = -1;     // AMTVehicle::WaterBodies (+0x3278)
    int vehicle_bDrivable = -1;
    int vehicle_bEngineFrontDamage = -1;
    int vehicle_bRadiatorFrontDamage = -1;
    int vehicle_NetVehicleFlags = -1;
    int vehicle_VehicleState = -1;
    int vehicle_NetEngineHotState = -1;
    int vehicle_NetEngineColdState = -1;
    int vehicle_EngineWriterSnapshot = -1;
    int vehicle_NetParts = -1;
    int vehicle_Wheels = -1;
    int vehicle_MovementOwnerPC = -1;
    int vehicle_ActiveSirenSound = -1;
    int vehicle_SirenSounds = -1;
    int vehicle_NetHooks = -1;
    int vehicle_NetTractor = -1;
    int vehicle_TowingComp = -1;
    int vehicle_CargoSpaces = -1;
    int vehicle_CarCarrierSpace = -1;
    int hook_Stride = 0xC0;
    int hook_Tractor = -1;
    int hook_Trailer = -1;
    int towing_Strap = -1;
    int strap_TowedVehicle = -1;
    int cargoSpace_NetCargos = -1;
    int cargoSpace_NetCarryingVehicles = -1;
    int actor_bCanBeDamaged = -1;
    int actor_bActorIsBeingDestroyed = -1;
    uint8_t bCanBeDamagedMask = 0x04;
    uint8_t bActorIsBeingDestroyedMask = 0x01;
    int char_CharacterMovement = -1;
    int charMove_SwimmingVolume = -1;
    int mapManifest_WorldMin = -1;
    int mapManifest_WorldMax = -1;
    int mapManifest_MapId = -1;
    int mapTileCache_ResidentManifest = -1;
    int vehCtrl_bIsSpeeding = -1;
    int policeCtrl_PullOverSpeed = -1;
    int policeCtrl_PullOverDist = -1;
    float defaultPullOverSpeed = 50.0f;
    float defaultPullOverDist = 1500.0f;
    int engine_OverheatSmoke = -1;
    int engine_CoolantRadiator = -1;
    int engine_ExhaustWhiteSmokes = -1;
    int engine_ExhaustBlackSmokes = -1;
    int engHot_CoolantTemp = -1;
    int wheel_BrakeSmoke = -1;
    // Dynamic UScriptStruct member offsets
    int vehicleState_Condition = -1;
    float vehicleStateHealthy = 1.0f;
    int coldState_ToggleFunctions = -1;
    int coldState_SirenIndex = -1;
    int coldState_RemovedWheels = -1;
    int coldState_bIsAIDriving = -1;
    int coldState_bStoppedInParkingSpace = -1;
    int netEngHot_CoolantTemp = -1;
    int engCold_bOverHeated = -1;
    int engCold_bDisabled = -1;
    int engWriter_CoolantTemp = -1;
    int engWriter_ColdState = -1;
    int part_Stride = 0x78;
    int part_Slot = -1;
    int part_Damage = -1;
    int radiator_CoolingPower = -1;
    int radiator_CoolantWater = -1;
    int engine_HotState = -1;         // UMTEngineComponent::NetLC_EngineHotState (+0x2EC)
    int trans_Prop = -1;              // UMHTransmissionComponent::TransmissionProperty (+0xF0)
    int trans_CurrentGear = -1;       // UMHTransmissionComponent::CurrentGear (+0x1E8)
    int transProp_AutoShiftGas = -1;  // FMHTransmissionProperty::AutoShiftComportRPM_Gasoline
    int transProp_AutoShiftDiesel = -1; // FMHTransmissionProperty::AutoShiftComportRPM_Diesel
    int engineData_MaxRPM = -1;       // UMHEngineDataAsset::MaxRPM
    int hud_PlayerOwner = -1;         // AHUD::PlayerOwner (+0x2B0)
    int hud_Canvas = -1;              // AHUD::Canvas (+0x300)
    int hud_VoiceFont = -1;           // AMotorTownInGameHUD::Client_VoiceIndicatorFont (+0x5F0)
    int canvas_SizeX = -1;            // UCanvas::SizeX (+0x40)
    int canvas_SizeY = -1;            // UCanvas::SizeY (+0x44)
    int world_AuthorityGameMode = -1; // UWorld::AuthorityGameMode (+0x158)
    int world_GameState = -1;         // UWorld::GameState (+0x160)
    int gs_AISpawnSystem = -1;        // AMotorTownGameState::AIVehicleSpawnSystem (+0x448)
    int gs_Navigation = -1;           // AMotorTownGameState::Navigation (+0x450)
    int gs_NetPolice = -1;            // AMotorTownGameState::Net_Police (+0x3F8)
    int gs_Vehicles = -1;             // AMotorTownGameState::Vehicles (+0x458)
    int aiSpawn_Settings = -1;        // AMTAIVehicleSpawnSystem::SpawnSettings (+0x2B8)
    int nav_GraphData = -1;           // AMotorTownNavigation::GraphData (+0x2F0)
    int road_LaneWidth = -1;
    int road_NumFwdLanes = -1;
    int road_NumBwdLanes = -1;
    int road_Flags = -1;
    int road_SpeedLimitKPH = -1;

    // M3: GameInstance -> GameResource -> VehicleParts DataTable, Undercover, Pretuning, Duro DiffLock & Chassis Specs
    int world_OwningGameInstance = -1;
    int gi_GameResource = -1;
    int gr_VehicleParts = -1;
    int dt_RowStruct = -1;
    int dt_RowMap = -1;

    int vehicle_Mesh = -1;
    int vehicle_BodyMaterials = -1;
    int vehicle_BodyMaterialList = -1;
    int vehicle_NetDecal = -1;
    int vehicle_InternalWindowMaterials = -1;
    int vehicle_DiffLockings = -1;
    int vehicle_Differentials = -1;
    int vehicle_AntiRollBars = -1;
    int vehicle_WheelAxles = -1;
    int vehicle_OptimalSlip = -1;
    int vehicle_MaxSteer = -1;
    int vehicle_LimitSteerByLatG = -1;
    int vehicle_RedistMassLoc = -1;
    int vehicle_AeroLift = -1;
    int vehicle_AeroLiftFront = -1;
    int vehicle_AeroLiftRear = -1;

    int wheel_TirePhysicsData = -1;
    int wheel_BrushTirePhysics = -1;
    int wheel_SpringK = -1;
    int wheel_SpringBoundDamp = -1;
    int wheel_SpringReboundDamp = -1;
    int wheel_CasterDeg = -1;
    int wheel_MaxSteerDeg = -1;
    int engine_EngineData = -1;
    int engine_Turbocharger = -1;
    int diff_DataAsset = -1;
    int tireAsset_Params = -1;
    int tireParams_OffroadFriction = -1;
    int tireParams_StaticMu = -1;
    int tireParams_SlidingMu = -1;

    int coldState_DiffLockIndex = -1;
    int decal_DecalLayers = -1;
    int cust_BodyMaterialIndex = -1;
    int cust_BodyColors = -1;
    int custColor_Stride = 0x14;
    int bodyMat_Material = -1;
    int bodyMat_Stride = 0x60;

    int diffLock_Stride = 0xB8;
    int diffLock_Name = -1;
    int diffLock_Differentials = -1;
    int diffLock_GearRatio = -1;
    int diffLock_DifferentialsCache = -1;

    int arb_Stride = 0x30;
    int arb_SpringK = -1;
    int arb_SpringD = -1;
    int axle_Stride = 0x20;
    int axle_LocationX = -1;

    int part_ID = -1;
    int part_Key = -1;
    int part_FloatValues = -1;
    int part_Int64Values = -1;
    int part_StringValues = -1;
    int part_VectorValues = -1;
    int part_ItemInventory = -1;

    int partRow_Stride = 0x5F8;
    int partRow_Name = -1;
    int partRow_PartType = -1;
    int partRow_VehicleKeys = -1;
    int partRow_OverrideKeys = -1;
    int partRow_Slots = -1;
    int partRow_EngineAsset = -1;
    int partRow_LSDAsset = -1;
    int partRow_CoolantRadiator = -1;
    int partRow_Turbocharger = -1;
    int partRow_Tire = -1;
    int partRow_Spring = -1;
    int partRow_Damper = -1;
    int partRow_AntiRollBar = -1;
    int partArb_Mult = -1;
    int partSpring_Mult = -1;
    int partDamper_BoundMult = -1;
    int partDamper_ReboundMult = -1;
    int partTire_Asset = -1;
    int turbo_bIsValid = -1;

    // UFunctions for AHUD Canvas drawing
    uintptr_t fnDrawRect = 0;
    int offRect_Color = -1, offRect_X = -1, offRect_Y = -1, offRect_W = -1, offRect_H = -1;

    uintptr_t fnDrawText = 0;
    int offText_Text = -1, offText_Color = -1, offText_X = -1, offText_Y = -1;
    int offText_Font = -1, offText_Scale = -1, offText_ScalePos = -1;

    uintptr_t fnDrawLine = 0;
    int offLine_StartX = -1, offLine_StartY = -1, offLine_EndX = -1, offLine_EndY = -1;
    int offLine_Color = -1, offLine_Thickness = -1;

    uintptr_t fnProject = 0;
    int offProj_Loc = -1, offProj_Clamp = -1, offProj_Ret = -1;

    // UFunctions for Vehicle / Physics
    uintptr_t fnGetVelocity = 0;      // AActor::GetVelocity() -> FVector ReturnValue
    int offGetVel_Ret = -1;
    uintptr_t fnSetStarterOn = 0;     // UMTEngineComponent::SetStarterOn(bool bOn)
    int offStarter_bOn = -1;
    uintptr_t fnAudioStop = 0;        // UAudioComponent::Stop()
    uintptr_t fnAudioSetSound = 0;    // UAudioComponent::SetSound(USoundBase*)
    int offAudioSet_Sound = -1;
    uintptr_t fnAudioPlay = 0;        // UAudioComponent::Play(float StartTime)
    int offAudioPlay_Start = -1;
    uintptr_t fnAudioIsPlaying = 0;   // UAudioComponent::IsPlaying()
    int offAudioPlaying_Ret = -1;

    // R1 / R10 / R11 UFunctions & Syncs
    uintptr_t fnOnRepParts = 0;
    uintptr_t fnOnRepColdState = 0;
    uintptr_t fnOnRepVehicleState = 0;
    uintptr_t fnOnRepDrivable = 0;
    uintptr_t fnOnRepVehicleFlags = 0;
    uintptr_t fnFXDeactivate = 0;
    uintptr_t fnCompSetActive = 0;
    int offCSA_NewActive = -1;
    int offCSA_Reset = -1;
    uintptr_t fnServerPenaltyResp = 0;
    int offSPR_Char = -1, offSPR_WarnOnly = -1;

    // Watched UFunction parameter offsets
    uintptr_t fnSrvSetPartDmg = 0, fnMultiSetPartDmg = 0, fnCliConfirmPartDmg = 0, fnSrvSetVehPartDmg = 0;
    int offPD_NewDamage = -1, offVPD_Vehicle = -1, offVPD_NewDamage = -1;
    uintptr_t fnMultiSetCond = 0;
    int offMC_Condition = -1;
    uintptr_t fnSrvSetParts = 0;
    int offSSP_NewParts = -1;
    uintptr_t fnCliSetVehState = 0;
    uintptr_t fnBeginOverlap = 0;
    int offBO_OtherActor = -1;
    uintptr_t fnRecvAnyDmg = 0, fnRecvPointDmg = 0, fnRecvRadialDmg = 0;
    uintptr_t fnCliPullOverPenalty = 0, fnSrvSurrender = 0;

    uintptr_t fnLineTraceSingle = 0;  // UKismetSystemLibrary::LineTraceSingle
    int offLT_WorldCtx = -1, offLT_Start = -1, offLT_End = -1, offLT_Channel = -1;
    int offLT_Complex = -1, offLT_Ignore = -1, offLT_Debug = -1, offLT_OutHit = -1;
    int offLT_IgnoreSelf = -1, offLT_Color = -1, offLT_HitColor = -1, offLT_DrawTime = -1;
    int offLT_Ret = -1;

    uintptr_t fnBreakHitResult = 0;   // UGameplayStatics::BreakHitResult
    uintptr_t breakHitCDO = 0;
    int offBHR_Hit = -1, offBHR_HitActor = -1;
    int hitResult_Size = 0x100;
    int hitResult_Distance = 0x08;
    int hitResult_ImpactPoint = 0x28;
    int hitResult_ImpactNormal = 0x58;
    int hitResult_bBlockingHit = 0xAD;

    uintptr_t fnExecConsole = 0;      // UKismetSystemLibrary::ExecuteConsoleCommand
    int offCmd_WorldCtx = -1, offCmd_Command = -1, offCmd_Player = -1;

    uintptr_t fnAddForce = 0;         // UPrimitiveComponent::AddForce(Force, BoneName, bAccelChange)
    int offForce_Vec = -1, offForce_Bone = -1, offForce_Accel = -1;

    uintptr_t fnPayFine = 0;          // AMotorTownPlayerController::ClientPayFineInternal
    int offFine_Money = -1, offFine_Ns = -1, offFine_Key = -1;

    uintptr_t fnDispatchVoice = 0;    // AMTPolice::MulticastPlayDispatchVoice(EMTVoiceLineType)
    int offVoice_Type = -1;

    // UFunctions for Vehicle Painting & Heavy Rhino Spawning
    uintptr_t fnOnRepCustomization = 0; // AMTVehicle::OnRep_Customization()
    uintptr_t fnOnRepDecal = 0;         // AMTVehicle::OnRep_Decal()
    uintptr_t fnDestroyActor = 0;       // AActor::K2_DestroyActor()
    uintptr_t fnSpawnDefaultCtrl = 0;   // APawn::SpawnDefaultController()
    uintptr_t fnBreakableHandleBroken = 0; // AMTBreakable::HandleConstraintBroken(int32)
    int offBreakable_ConstraintIdx = -1;
    uintptr_t fnBreakableIsBroken = 0;     // AMTBreakable::IsBroken()
    int offBreakable_IsBrokenRet = -1;
    uintptr_t fnSetActorEnableCollision = 0; // AActor::SetActorEnableCollision(bool)
    int offSetCol_NewEnable = -1;

    uintptr_t fnGetNumMaterials = 0;
    int offGetNumMat_Ret = -1;
    uintptr_t fnGetMaterial = 0;
    int offGetMat_Idx = -1, offGetMat_Ret = -1;
    uintptr_t fnGetMaterialIndex = 0;
    int offGetMatIdx_Name = -1, offGetMatIdx_Ret = -1;
    uintptr_t fnSetMaterial = 0;
    int offSetMat_Idx = -1, offSetMat_Mat = -1;
    uintptr_t fnCreateAndSetMIDFromMat = 0;
    int offCSMID_Idx = -1, offCSMID_Parent = -1, offCSMID_Ret = -1;
    uintptr_t fnMIDSetVector = 0;
    int offMIDVec_Name = -1, offMIDVec_Val = -1;
    uintptr_t fnMIDSetScalar = 0;
    int offMIDSca_Name = -1, offMIDSca_Val = -1;
    uintptr_t fnConvTextToString = 0;
    int offCTT_In = -1, offCTT_Ret = -1;
    uintptr_t fnConvStringToName = 0;
    int offCSN_In = -1, offCSN_Ret = -1;
    uintptr_t fnLoadAssetBlocking = 0;
    int offLAB_Asset = -1, offLAB_Ret = -1;

    uintptr_t fnBeginDeferredSpawn = 0; // UGameplayStatics::BeginDeferredActorSpawnFromClass
    int offBDS_WorldCtx = -1, offBDS_Class = -1, offBDS_Transform = -1;
    int offBDS_Collision = -1, offBDS_Owner = -1, offBDS_ScaleMethod = -1, offBDS_Ret = -1;

    uintptr_t fnFinishSpawning = 0;     // UGameplayStatics::FinishSpawningActor
    int offFS_Actor = -1, offFS_Transform = -1, offFS_ScaleMethod = -1, offFS_Ret = -1;

    uintptr_t fnMakeSoftClassPath = 0;  // UKismetSystemLibrary::MakeSoftClassPath
    int offMSCP_PathStr = -1, offMSCP_Ret = -1;

    uintptr_t fnConvSoftClassRef = 0;   // UKismetSystemLibrary::Conv_SoftClassPathToSoftClassRef
    int offCSCR_Path = -1, offCSCR_Ret = -1;

    uintptr_t fnLoadClassBlocking = 0;  // UKismetSystemLibrary::LoadClassAsset_Blocking
    int offLCB_AssetClass = -1, offLCB_Ret = -1;

    // UFunctions for Clean Road-Recovery Teleport + Chaos Velocity Reset
    uintptr_t fnTeleportTo = 0;         // AActor::K2_TeleportTo(DestLocation, DestRotation)
    int offTP_Loc = -1, offTP_Rot = -1, offTP_Ret = -1;

    uintptr_t fnSetActorLocRot = 0;     // AActor::K2_SetActorLocationAndRotation
    int offSALR_Loc = -1, offSALR_Rot = -1, offSALR_Sweep = -1, offSALR_Teleport = -1, offSALR_Ret = -1;

    uintptr_t fnSetAllLinVel = 0;       // UPrimitiveComponent::SetAllPhysicsLinearVelocity
    int offSLV_Vel = -1, offSLV_Add = -1;

    uintptr_t fnSetAllAngVel = 0;       // UPrimitiveComponent::SetAllPhysicsAngularVelocityInDegrees
    int offSAV_Vel = -1, offSAV_Add = -1;

    // UFunctions for Vanilla Wanted Sync (GE_PoliceSuspect + HandlePerceptionUpdated) & Distant Vehicle Wake
    uintptr_t fnMakeEffectContext = 0;  // UAbilitySystemComponent::MakeEffectContext
    int offMEC_Ret = -1;

    uintptr_t fnApplyGEToSelf = 0;      // UAbilitySystemComponent::BP_ApplyGameplayEffectToSelf
    int offAGE_Class = -1, offAGE_Level = -1, offAGE_Ctx = -1;

    uintptr_t fnRemoveGEBySource = 0;   // UAbilitySystemComponent::RemoveActiveGameplayEffectBySourceEffect
    int offRGE_Class = -1, offRGE_Instigator = -1, offRGE_Stacks = -1;

    uintptr_t fnHandlePerception = 0;   // AMTPoliceVehicleAIController::HandlePerceptionUpdated
    int offHP_Actors = -1;

    uintptr_t fnSetSimPhysics = 0;      // UPrimitiveComponent::SetSimulatePhysics
    int offSSP_Sim = -1;
    uintptr_t fnWakeRigidBodies = 0;    // UPrimitiveComponent::WakeAllRigidBodies
    uintptr_t fnSetCompTick = 0;        // UActorComponent::SetComponentTickEnabled
    int offSCT_Enabled = -1;

    // Native signature-resolved UMHTransmissionComponent::SetGear(this, int32 Gear, bool bForce)
    uintptr_t nativeSetGearAddr = 0;

    // Native signature-resolved AMTPolice::AddSuspect(this, AMTCharacter*, const FGameplayTagContainer*, const FGameplayTagContainer*)
    uintptr_t nativeAddSuspectAddr = 0;

    bool coreReady = false;
    bool hudReady = false;
    bool traceReady = false;
    bool spawnReady = false;
};

struct VehicleInputSnapshot {
    float throttle = 0.0f;
    float brake = 0.0f;
    float steer = 0.0f;
    float handBrake = 0.0f;
    float clutch = 0.0f;
    bool onRoad = false;
};

struct ActorPose {
    Vec3 pos{};
    Vec3 vel{};
    float yawDeg = 0.0f;
    float upZ = 1.0f;          // M1/R7: cos(pitchRad) * cos(rollRad)
    float fwdX = 1.0f, fwdY = 0.0f;
    float rightX = 0.0f, rightY = 1.0f;
    float speedCmS = 0.0f;
    float fwdSpeedCmS = 0.0f;
    float latSpeedCmS = 0.0f;
    bool valid = false;
};

struct VehicleTelemetry {
    ActorPose pose{};
    int32_t gear = 2;          // raw UMHTransmissionComponent::CurrentGear
    int32_t neutralGear = 1;   // index of Neutral (count of negative ratios; 0=R, 1=N, 2=1st for standard cars)
    float rpm = 1000.0f;
    bool ignitionOn = true;
    bool starterOn = false;
    bool onRoad = false;
    bool isOnBridge = false;
    int32_t waterBodiesCount = 0;
    uint32_t roadId = 0;
    uintptr_t chaseTarget = 0;
    uintptr_t lastSuspect = 0;
    float curThrottle = 0.0f;
    float curBrake = 0.0f;
    float curSteer = 0.0f;
    float curHandBrake = 0.0f;
};

struct WorldPointers {
    uintptr_t world = 0;
    uintptr_t gameState = 0;
    uintptr_t navActor = 0;
    uintptr_t policeSystem = 0;
    uintptr_t localPC = 0;
    uintptr_t playerPawn = 0;
};

struct VanillaSuspectState {
    bool isSuspect = false;
    bool outOfSight = false;
    Vec3 lastSeenPos{};
};

struct WorldMapBounds {
    bool valid = false;
    double minX = 0.0;
    double minY = 0.0;
    double maxX = 0.0;
    double maxY = 0.0;
    char mapId[64]{};
};

enum class PoliceSpawnKind : uint8_t {
    MuhanRhino = 0,
    DuroRhino,
    PoliceSedan,
    NukeGT,
    ZydroPolice,
    PoliceInterceptor
};
const char* PoliceSpawnKindName(PoliceSpawnKind kind);

class UEBridge {
public:
    static constexpr const char* kSetGearSig =
        "48 89 5C 24 20 55 56 57 48 81 EC 20 01 00 00 41 0F B6 E8 8B FA 48 8B D9 45 84 C0 74 42";
    static constexpr const char* kAddSuspectSig =
        "48 85 C9 0F 84 83 04 00 00 48 8B C4 4C 89 40 18 55 56 57 41 55 41 56 48 8D 68 B8 48 81 EC";

    static UEBridge& Get();

    bool ResolveCore();
    bool ResolveHUD();

    const UEOffsets& Offsets() const { return m_off; }

    // Called from AHUD::DrawHUD (3 pointer reads, ZERO GUObjectArray scans!)
    void UpdateWorldFromHUD(uintptr_t hud);
    WorldPointers GetWorldPointers() const;
    bool HasWorldAuthority() const { return m_isAuthority.load(std::memory_order_relaxed); }

    // Safe actor / vehicle reads & writes (SEH-guarded via MtApi)
    bool ReadActorPose(uintptr_t actor, ActorPose& out) const;
    bool ReadVehicleInputs(uintptr_t vehicle, VehicleInputSnapshot& out) const;
    bool ReadVehicleTelemetry(uintptr_t vehicle, uintptr_t ctrl, VehicleTelemetry& out) const;

    bool WriteVehicleInputs(uintptr_t vehicle, float throttle, float brake, float steer, float handBrake, float clutch = 0.0f) const;
    int CollectSuspectIgnoreActors(uintptr_t playerPawn, uintptr_t* outActors, int maxActors) const;
    int CollectNearbyTrafficVehicles(Vec3 refPos, float maxRadiusCm,
                                     const uintptr_t* excludeActors, int excludeCount,
                                     NearbyVehicleSample* outSamples, int maxSamples) const;
    uintptr_t BreakHitResultActor(const void* hitResultPtr) const;
    void ResolveVehicleCapability(uintptr_t vehicle, VehicleCapabilityProfile& out) const;
    bool ClearParkingBrake(uintptr_t vehicle) const;
    void SetTransmissionGear(uintptr_t vehicle, int32_t targetGear, bool force = false) const;
    void SetPursuitSportShift(uintptr_t vehicle, bool active) const;
    float ReadVehicleMaxRPM(uintptr_t vehicle) const;
    void SetEngineStarter(uintptr_t vehicle, bool on) const;
    void SetSirenState(uintptr_t vehicle, bool on) const;

    // R1 Damage Immunity & R10/R11 Control Helpers (game thread only)
    bool ResolveDamageHooks();
    bool IsActivePoliceAI(uintptr_t actor) const;
    void EnforcePoliceDamageImmunity(uintptr_t vehicle, bool fullSweep);
    void RestoreDamageOnPlayerVehicle(uintptr_t playerPawn);
    void SetPoliceSpeedingFlag(uintptr_t ctrl, bool speeding) const;
    void SuppressVanillaPullOverOnController(uintptr_t ctrl, bool suppress) const;
    void SetModPursuitActive(bool active);
    bool ConsumeSurrenderRequested();
    bool TriggerVanillaFineOrFallback(int64_t fallbackMoney);
    int HandleWatchedFunction(uintptr_t obj, uintptr_t func, void* parms);
    void SetApplyingPretune(bool applying) { m_applyingPretune = applying; }
    bool IsApplyingPretune() const { return m_applyingPretune; }
    void SetDamageImmunityEnabled(bool enabled) { m_damageImmunityEnabled.store(enabled, std::memory_order_relaxed); }
    bool IsDamageImmunityEnabled() const { return m_damageImmunityEnabled.load(std::memory_order_relaxed); }
    void SetPretuneEnabled(bool enabled) { m_pretuneEnabled.store(enabled, std::memory_order_relaxed); }
    bool IsPretuneEnabled() const { return m_pretuneEnabled.load(std::memory_order_relaxed); }
    uint64_t DamageBlockedCount() const { return m_damageBlockedCount.load(std::memory_order_relaxed); }

    // Bumper-clear single line trace (game thread only!). Returns true if blocking hit at distance > 40 cm.
    bool LineTraceBumperClear(uintptr_t ignoreVehicle, Vec3 start, Vec3 end, float& outDistanceCm,
                              uintptr_t ignoreActor2 = 0) const;
    bool LineTraceBumperClear(uintptr_t ignoreVehicle, Vec3 start, Vec3 end, float& outDistanceCm,
                              const uintptr_t* extraIgnoreActors, int extraIgnoreCount,
                              float minBlockingNormalZ = 0.55f, uintptr_t* outHitActor = nullptr) const;
    bool LineTraceGroundInfo(uintptr_t ignoreVehicle, Vec3 start, Vec3 end,
                             float& outImpactZ, float& outNormalZ) const;

    // Clear line-of-sight check between two actors (e.g. cop roof -> suspect roof). Game thread only.
    bool HasLineOfSight(uintptr_t fromActor, uintptr_t toActor, Vec3 fromPos, Vec3 toPos) const;

    // Vanilla Police Suspect sync (reads AMTPolice::Net_Suspects for local player character)
    bool ReadVanillaSuspectState(VanillaSuspectState& out) const;
    bool GrantVanillaWanted(const uintptr_t* policeCtrls, int ctrlCount) const;
    void ClearVanillaWanted(const uintptr_t* policeCtrls = nullptr, int ctrlCount = 0) const;

    // Bitfield-safe actor destruction check, underwater player check, playable-world guard, & map bounds
    bool IsActorBeingDestroyed(uintptr_t actor) const;
    bool IsBreakableActor(uintptr_t actor) const;
    bool BreakOrDisableBreakable(uintptr_t actor) const;
    bool IsPlayerInWater(uintptr_t playerPawn) const;
    bool IsPlayableWorld(int roadNodeCount) const;
    bool ReadWorldMapBounds(WorldMapBounds& out) const;

    // Wakes sleeping Chaos physics & Engine/Trans component ticks on distant pursuing vehicles (<= 550 m)
    void WakeDistantVehicle(uintptr_t vehicle) const;

    // Teleports stuck/offroad Police AI cleanly upright onto the nearest road with zeroed physics velocity
    bool TeleportVehicleToRoad(uintptr_t vehicle, Vec3 roadLoc, float yawDeg,
                               Vec3 initialVelCmS = Vec3{ 0.0f, 0.0f, 0.0f }) const;

    // Phase 3-5 Engine helpers (game thread only!)
    void ExecuteConsoleCommand(const wchar_t* cmd) const;
    void AddVehicleAccelForce(uintptr_t vehicle, Vec3 accelCmS2) const;
    void PayFine(int64_t money, const wchar_t* reasonKey = L"Speeding") const;
    void PlayDispatchVoice(uint8_t voiceLineType) const; // 8 = Police_InPursuit, 9 = Police_SuspectInCustody

    // Black Muhan_Police & Duro Heavy Rhino paint, pretuning, diff-lock & spawning (game thread only!)
    bool PaintVehicleBlack(uintptr_t vehicle) const;
    uintptr_t LoadBlueprintClassByPath(const wchar_t* fullAssetPath, const char* shortName, const char* pkgPath) const;
    uintptr_t ResolveMuhanPoliceClass() const;
    uintptr_t ResolveMuhanCivClass() const;
    uintptr_t ResolveDuroClass() const;
    uintptr_t ResolvePoliceControllerBPClass() const;
    uintptr_t ResolvePoliceSuspectGEClass() const;
    uintptr_t ResolvePoliceVehicleClass(PoliceSpawnKind kind) const;
    uintptr_t SpawnBlackMuhanRhino(Vec3 loc, float yawDeg) const;
    uintptr_t SpawnGroundSnappedPoliceVehicle(bool isDuro, Vec3 rawRoadLoc, float yawDeg, float& outGroundZ) const;
    uintptr_t SpawnGroundSnappedPoliceVehicleKind(PoliceSpawnKind kind, Vec3 rawRoadLoc, float yawDeg,
                                                  float& outGroundZ, Vec3 initialVelCmS = Vec3{ 0.0f, 0.0f, 0.0f }) const;
    bool ApplyUndercoverLook(uintptr_t vehicle, bool isDuro) const;
    bool ApplyChassisPretuning(uintptr_t vehicle);
    bool IsVehiclePretuned(uintptr_t vehicle) const;
    void DumpPoliceChassisSpecs() const;
    bool DiscoverDuroDiffLockIndices(uintptr_t vehicle, DuroDiffLockInfo& outInfo) const;
    bool SetDuroDiffLockIndex(uintptr_t vehicle, int8_t targetIdx) const;
    bool DestroySpawnedPoliceActor(uintptr_t vehicle) const;
    void InvalidateWorldCaches();

    // Native AHUD Canvas drawing wrappers (game thread inside AHUD::DrawHUD only!)
    void DrawHudRect(uintptr_t hud, FLinearColor color, float x, float y, float w, float h) const;
    void DrawHudText(uintptr_t hud, const wchar_t* text, FLinearColor color, float x, float y,
                     float scale = 1.0f, uintptr_t font = 0) const;
    void DrawHudLine(uintptr_t hud, float x1, float y1, float x2, float y2,
                     FLinearColor color, float thickness = 1.0f) const;
    bool ProjectWorldToScreen(uintptr_t hud, Vec3 worldPos, float& outX, float& outY) const;

    uintptr_t GetHUDFont(uintptr_t hud) const;

private:
    UEOffsets m_off{};
    std::atomic<uintptr_t> m_world{0};
    std::atomic<uintptr_t> m_gameState{0};
    std::atomic<uintptr_t> m_navActor{0};
    std::atomic<uintptr_t> m_policeSystem{0};
    std::atomic<uintptr_t> m_localPC{0};
    std::atomic<uintptr_t> m_playerPawn{0};
    mutable std::atomic<uintptr_t> m_muhanPoliceClass{0};
    mutable std::atomic<uintptr_t> m_muhanCivClass{0};
    mutable std::atomic<uintptr_t> m_duroClass{0};
    mutable std::atomic<uintptr_t> m_policeSedanClass{0};
    mutable std::atomic<uintptr_t> m_nukePoliceClass{0};
    mutable std::atomic<uintptr_t> m_zydroPoliceClass{0};
    mutable std::atomic<uintptr_t> m_interceptorClass{0};
    mutable std::atomic<uintptr_t> m_policeCtrlBPClass{0};
    mutable std::atomic<uintptr_t> m_policeSuspectGEClass{0};
    mutable uintptr_t m_cachedPoliceSirenSound = 0;

    static constexpr size_t kMaxImmuneVehicles = 32;
    std::array<uintptr_t, kMaxImmuneVehicles> m_immuneVehicles{};
    static constexpr size_t kMaxPretunedVehicles = 64;
    std::array<uintptr_t, kMaxPretunedVehicles> m_pretunedVehicles{};
    mutable std::atomic<bool> m_loggedWindowParamDiscovery{false};
    std::atomic<bool> m_firstWatchHitLogged{false};
    mutable bool m_duroDiffLockCached = false;
    mutable bool m_cachedDuroDiffValid = false;
    mutable int8_t m_cachedDuroIdx2H = -1;
    mutable int8_t m_cachedDuroIdx4H = -1;
    bool m_damageHooksInstalled = false;
    bool m_applyingPretune = false;
    std::atomic<bool> m_modPursuitActive{false};
    std::atomic<bool> m_surrenderRequested{false};
    std::atomic<bool> m_triggeringModBust{false};
    std::atomic<bool> m_isAuthority{true};
    std::atomic<bool> m_damageImmunityEnabled{true};
    std::atomic<bool> m_pretuneEnabled{true};
    std::atomic<uint64_t> m_damageBlockedCount{0};

    struct PartCatalogCache {
        bool scanned = false;
        uint64_t arb150Key = 0;
        uint64_t spring200Key = 0;
        uint64_t damper200Key = 0;
        uint64_t largeRadKey = 0;
        float largeRadCoolingPower = 0.0f;
        uint64_t v8EngineKey = 0;
        uint64_t turboStage1Key = 0;
        uint64_t km2TireKey = 0;
        uint64_t lsd15WayKey = 0;
        uint64_t lsd2WayKey = 0;
        uint64_t lsd1WayKey = 0;
        uint64_t muhanBullbarKey = 0;
        uint64_t duroBullbarKey = 0;
        uintptr_t v8EngineAsset = 0;
        uintptr_t perfTireAsset = 0;
        uintptr_t lsd15WayAsset = 0;
        uintptr_t lsd2WayAsset = 0;
        uintptr_t lsd1WayAsset = 0;
        bool hasTurboStruct = false;
        unsigned char turboStructBytes[64]{};
    };
    PartCatalogCache m_partCatalog{};
    void EnsurePartCatalogScanned();
    uint64_t MakeFName(const wchar_t* nameStr) const;
    uintptr_t LoadSoftAssetBlocking(const void* softObjPtrBytes) const;
};

} // namespace ai
