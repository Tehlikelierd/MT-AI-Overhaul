#include "ue_bridge.h"
#include "driving_hook.h"
#include "police_driver.h"
#include "pursuit_director.h"
#include "trace_logger.h"
#ifdef AI_DEV_STRESS_TESTER
#include "driving_debugger.h"
#endif
#include "../include/mt_plugin.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <cwchar>

namespace ai {

static constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;

UEBridge& UEBridge::Get() {
    static UEBridge instance;
    return instance;
}

static int ResolveField(uintptr_t cls, const char* name, int fallback) {
    if (!cls) return fallback;
    int off = mt::off(cls, name);
    return (off >= 0) ? off : fallback;
}

static int32_t ReadStructSize(uintptr_t ss, int32_t fallback) {
    if (!ss) return fallback;
    int32_t psize = mt::get<int32_t>(ss + mt::L().struct_child_props + sizeof(uintptr_t), fallback);
    return (psize > 0 && psize <= 0x2000) ? psize : fallback;
}

static std::string ToLowerAscii(std::string s) {
    for (char& c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}

struct RawTMapHeader {
    uintptr_t data;          // +0x00 FScriptArray.Data
    int32_t   arrayNum;      // +0x08 FScriptArray.ArrayNum (max index + 1)
    int32_t   arrayMax;      // +0x0C FScriptArray.ArrayMax
    uint32_t  inlineBits[4]; // +0x10 TBitArray InlineData[4] (128 bits)
    uintptr_t secondaryBits; // +0x20 TBitArray SecondaryData
    int32_t   numBits;       // +0x28 TBitArray NumBits
    int32_t   maxBits;       // +0x2C TBitArray MaxBits
};

template <typename Fn>
static bool WalkTMap(uintptr_t mapAddr, int32_t elemStride, int32_t maxSanityCount, Fn&& callback) {
    if (!mapAddr || elemStride <= 0) return false;
    RawTMapHeader hdr{};
    if (!mt::rd(mapAddr, &hdr, sizeof(hdr))) return false;
    if (hdr.arrayNum == 0 || !hdr.data) return true;
    if (hdr.arrayNum < 0 || hdr.arrayNum > maxSanityCount) return false;
    if (hdr.numBits != hdr.arrayNum || hdr.maxBits < hdr.numBits) return false;

    bool useInline = (hdr.maxBits <= 128 && hdr.secondaryBits == 0);
    if (!useInline && !hdr.secondaryBits) return false;

    uint32_t cachedWordIdx = UINT32_MAX;
    uint32_t cachedWord = 0;

    for (int32_t i = 0; i < hdr.arrayNum; ++i) {
        uint32_t wIdx = (uint32_t)i >> 5;
        if (wIdx != cachedWordIdx) {
            cachedWordIdx = wIdx;
            if (useInline) {
                cachedWord = (wIdx < 4) ? hdr.inlineBits[wIdx] : 0u;
            } else {
                cachedWord = mt::get<uint32_t>(hdr.secondaryBits + (uintptr_t)wIdx * sizeof(uint32_t), 0u);
            }
        }
        if (((cachedWord >> ((uint32_t)i & 31u)) & 1u) == 0u) continue;
        uintptr_t elemAddr = hdr.data + (uintptr_t)i * (uintptr_t)elemStride;
        if (!callback(elemAddr)) break;
    }
    return true;
}

bool UEBridge::ResolveCore() {
    if (!mt::api) return false;

    m_off.cDrivingAI = mt::api->find_object("Class", "MotorTownDrivingAI", "/Script/MotorTown");
    m_off.cVehicle = mt::api->find_object("Class", "MTVehicle", "/Script/MotorTown");
    m_off.cVehicleAIController = mt::api->find_object("Class", "MTVehicleAIController", "/Script/MotorTown");
    m_off.cPoliceAIController = mt::api->find_object("Class", "MTPoliceVehicleAIController", "/Script/MotorTown");
    m_off.cPlayerController = mt::api->find_object("Class", "PlayerController", "/Script/Engine");
    m_off.cMTPlayerController = mt::api->find_object("Class", "MotorTownPlayerController", "/Script/MotorTown");
    m_off.cMTCharacter = mt::api->find_object("Class", "MTCharacter", "/Script/MotorTown");
    m_off.cMTCharMoveComp = mt::api->find_object("Class", "MTCharacterMovementComponent", "/Script/MotorTown");
    m_off.cPoliceSystem = mt::api->find_object("Class", "MTPolice", "/Script/MotorTown");
    m_off.cPawn = mt::api->find_object("Class", "Pawn", "/Script/Engine");
    m_off.cActor = mt::api->find_object("Class", "Actor", "/Script/Engine");
    m_off.cSceneComponent = mt::api->find_object("Class", "SceneComponent", "/Script/Engine");
    m_off.cHUD = mt::api->find_object("Class", "HUD", "/Script/Engine");
    m_off.cInGameHUD = mt::api->find_object("Class", "MotorTownInGameHUD", "/Script/MotorTown");
    m_off.cCanvas = mt::api->find_object("Class", "Canvas", "/Script/Engine");
    m_off.cWorld = mt::api->find_object("Class", "World", "/Script/Engine");
    m_off.cGameState = mt::api->find_object("Class", "MotorTownGameState", "/Script/MotorTown");
    m_off.cNavigation = mt::api->find_object("Class", "MotorTownNavigation", "/Script/MotorTown");
    m_off.cEngineComp = mt::api->find_object("Class", "MTEngineComponent", "/Script/MotorTown");
    m_off.cTransmissionComp = mt::api->find_object("Class", "MHTransmissionComponent", "/Script/MotorTown");
    m_off.cAudioComp = mt::api->find_object("Class", "AudioComponent", "/Script/Engine");
    m_off.cKismetSystemCDO = mt::api->find_object("KismetSystemLibrary", "Default__KismetSystemLibrary", "/Script/Engine");
    m_off.cGameplayStaticsCDO = mt::api->find_object("GameplayStatics", "Default__GameplayStatics", "/Script/Engine");
    m_off.cAISpawnSystem = mt::api->find_object("Class", "MTAIVehicleSpawnSystem", "/Script/MotorTown");
    m_off.cActorComp = mt::api->find_object("Class", "ActorComponent", "/Script/Engine");
    m_off.cFXSystemComp = mt::api->find_object("Class", "FXSystemComponent", "/Script/Engine");
    m_off.cMTSpikePad = mt::api->find_object("Class", "MTSpikePad", "/Script/MotorTown");
    m_off.cWheelComp = mt::api->find_object("Class", "MHWheelComponent", "/Script/MotorTown");
    m_off.cRoad = mt::api->find_object("Class", "MotorTownRoad", "/Script/MotorTown");
    m_off.cGameInstance = mt::api->find_object("Class", "GameInstance", "/Script/Engine");
    m_off.cMTGameInstance = mt::api->find_object("Class", "MotorTownGameInstance", "/Script/MotorTown");
    if (!m_off.cMTGameInstance) {
        m_off.cMTGameInstance = mt::api->find_object("Class", "MTGameInstance", "/Script/MotorTown");
    }
    m_off.cMTGameResource = mt::api->find_object("Class", "MTGameResource", "/Script/MotorTown");
    m_off.cDataTable = mt::api->find_object("Class", "DataTable", "/Script/Engine");
    m_off.cMaterialInstanceDynamic = mt::api->find_object("Class", "MaterialInstanceDynamic", "/Script/Engine");
    m_off.cDifferentialComp = mt::api->find_object("Class", "MTDifferentialComponent", "/Script/MotorTown");
    m_off.cTirePhysicsAsset = mt::api->find_object("Class", "MTTirePhysicsDataAsset", "/Script/MotorTown");
    m_off.cEngineDataAsset = mt::api->find_object("Class", "MHEngineDataAsset", "/Script/MotorTown");
    m_off.cLSDDataAsset = mt::api->find_object("Class", "MTLSDDataAsset", "/Script/MotorTown");
    m_off.cPrimitiveComp = mt::api->find_object("Class", "PrimitiveComponent", "/Script/Engine");
    m_off.cMeshComp = mt::api->find_object("Class", "MeshComponent", "/Script/Engine");
    m_off.cKismetTextCDO = mt::api->find_object("KismetTextLibrary", "Default__KismetTextLibrary", "/Script/Engine");
    m_off.cKismetStringCDO = mt::api->find_object("KismetStringLibrary", "Default__KismetStringLibrary", "/Script/Engine");
    m_off.cTowingComp = mt::api->find_object("Class", "MTTowingComponent", "/Script/MotorTown");
    m_off.cStrapComp = mt::api->find_object("Class", "MTStrapComponent", "/Script/MotorTown");
    m_off.cCargoSpaceComp = mt::api->find_object("Class", "MTVehicleCargoSpaceComponent", "/Script/MotorTown");
    m_off.cMapTileManifest = mt::api->find_object("Class", "MTMapTileManifest", "/Script/MotorTown");
    m_off.cMapTileCache = mt::api->find_object("Class", "MTMapTileCache", "/Script/MotorTown");
    m_off.cMTBreakable = mt::api->find_object("Class", "MTBreakable", "/Script/MotorTown");

    m_off.drivingAI_Vehicle = ResolveField(m_off.cDrivingAI, "Vehicle", -1);
    m_off.actor_RootComp = ResolveField(m_off.cActor, "RootComponent", -1);
    m_off.scene_RelLoc = ResolveField(m_off.cSceneComponent, "RelativeLocation", -1);
    m_off.scene_RelRot = ResolveField(m_off.cSceneComponent, "RelativeRotation", -1);
    m_off.scene_Velocity = ResolveField(m_off.cSceneComponent, "ComponentVelocity", -1);
    m_off.pawn_Controller = ResolveField(m_off.cPawn, "Controller", -1);
    m_off.pawn_AIControllerClass = ResolveField(m_off.cPawn, "AIControllerClass", -1);
    m_off.pc_AcknowledgedPawn = ResolveField(m_off.cPlayerController, "AcknowledgedPawn", -1);
    m_off.mtpc_DrivingChar = ResolveField(m_off.cMTPlayerController, "Net_MyDrivingCharacter", -1);
    m_off.mtChar_AbilityComp = ResolveField(m_off.cMTCharacter, "AbilityComponent", -1);
    m_off.char_CharacterMovement = ResolveField(m_off.cMTCharacter, "CharacterMovement", -1);
    m_off.charMove_SwimmingVolume = ResolveField(m_off.cMTCharMoveComp, "SwimmingPhysicsVolume", -1);
    m_off.mapManifest_WorldMin = ResolveField(m_off.cMapTileManifest, "WorldMin", 0x58);
    m_off.mapManifest_WorldMax = ResolveField(m_off.cMapTileManifest, "WorldMax", 0x68);
    m_off.mapManifest_MapId = ResolveField(m_off.cMapTileManifest, "MapId", 0x30);
    m_off.mapTileCache_ResidentManifest = ResolveField(m_off.cMapTileCache, "ResidentManifest", 0x110);
    m_off.police_NetSuspects = ResolveField(m_off.cPoliceSystem, "Net_Suspects", -1);
    m_off.policeCtrl_SuspectTags = ResolveField(m_off.cPoliceAIController, "SuspectGameplayTags", -1);
    m_off.policeCtrl_ChaseTarget = ResolveField(m_off.cPoliceAIController, "ChaseTargetActor", -1);
    m_off.policeCtrl_LastSuspect = ResolveField(m_off.cPoliceAIController, "LastSuspect", -1);
    m_off.vehicle_PoliceComp = ResolveField(m_off.cVehicle, "PoliceComponent", -1);
    m_off.vehicle_EngineComp = ResolveField(m_off.cVehicle, "EngineComponent", -1);
    m_off.vehicle_SirenAudio = ResolveField(m_off.cVehicle, "SirenAudioComponent", -1);
    m_off.vehicle_TransComp = ResolveField(m_off.cVehicle, "TransmissionComponent", -1);
    m_off.vehicle_Throttle = ResolveField(m_off.cVehicle, "Throttle", -1);
    m_off.vehicle_Brake = ResolveField(m_off.cVehicle, "Brake", -1);
    m_off.vehicle_Steer = ResolveField(m_off.cVehicle, "Steer", -1);
    m_off.vehicle_HandBrake = ResolveField(m_off.cVehicle, "HandBrake", -1);
    m_off.vehicle_Clutch = ResolveField(m_off.cVehicle, "Clutch", -1);
    m_off.vehicle_ColdState = ResolveField(m_off.cVehicle, "NetLC_ColdState", -1);
    m_off.vehicle_Customization = ResolveField(m_off.cVehicle, "Customization", -1);
    m_off.vehicle_CurrentRoad = ResolveField(m_off.cVehicle, "CurrentRoad", -1);
    m_off.vehicle_WaterBodies = ResolveField(m_off.cVehicle, "WaterBodies", -1);
    m_off.vehicle_bDrivable = ResolveField(m_off.cVehicle, "bDrivable", -1);
    m_off.vehicle_bEngineFrontDamage = ResolveField(m_off.cVehicle, "bEngineFrontDamage", -1);
    m_off.vehicle_bRadiatorFrontDamage = ResolveField(m_off.cVehicle, "bRadiatorFrontDamage", -1);
    m_off.vehicle_NetVehicleFlags = ResolveField(m_off.cVehicle, "Net_VehicleFlags", -1);
    m_off.vehicle_VehicleState = ResolveField(m_off.cVehicle, "NetLC_VehicleState", -1);
    m_off.vehicle_NetEngineHotState = ResolveField(m_off.cVehicle, "NetLC_EngineHotState", -1);
    m_off.vehicle_NetEngineColdState = ResolveField(m_off.cVehicle, "NetLC_EngineColdState", -1);
    m_off.vehicle_EngineWriterSnapshot = ResolveField(m_off.cVehicle, "Net_EngineWriterSnapshot", -1);
    m_off.vehicle_NetParts = ResolveField(m_off.cVehicle, "Net_Parts", -1);
    m_off.vehicle_Wheels = ResolveField(m_off.cVehicle, "Wheels", -1);
    m_off.vehicle_MovementOwnerPC = ResolveField(m_off.cVehicle, "Net_MovementOwnerPC", -1);
    m_off.vehicle_ActiveSirenSound = ResolveField(m_off.cVehicle, "ActiveSirenSound", -1);
    m_off.vehicle_SirenSounds = ResolveField(m_off.cVehicle, "SirenSounds", -1);
    m_off.vehicle_NetHooks = ResolveField(m_off.cVehicle, "Net_Hooks", -1);
    m_off.vehicle_NetTractor = ResolveField(m_off.cVehicle, "Net_Tractor", -1);
    m_off.vehicle_TowingComp = ResolveField(m_off.cVehicle, "TowingComponent", -1);
    m_off.vehicle_CargoSpaces = ResolveField(m_off.cVehicle, "CargoSpaces", -1);
    m_off.vehicle_CarCarrierSpace = ResolveField(m_off.cVehicle, "Net_CarCarrierCargoSpace", -1);
    m_off.towing_Strap = ResolveField(m_off.cTowingComp, "Strap", -1);
    m_off.strap_TowedVehicle = ResolveField(m_off.cStrapComp, "Net_TowedVehicle", -1);
    m_off.cargoSpace_NetCargos = ResolveField(m_off.cCargoSpaceComp, "Net_Cargos", -1);
    m_off.cargoSpace_NetCarryingVehicles = ResolveField(m_off.cCargoSpaceComp, "Net_CarryingVehicles", -1);
    m_off.actor_bCanBeDamaged = ResolveField(m_off.cActor, "bCanBeDamaged", -1);
    m_off.actor_bActorIsBeingDestroyed = ResolveField(m_off.cActor, "bActorIsBeingDestroyed", -1);
    m_off.vehCtrl_bIsSpeeding = ResolveField(m_off.cVehicleAIController, "bIsSpeeding", -1);
    m_off.policeCtrl_PullOverSpeed = ResolveField(m_off.cPoliceAIController, "PullOverStopSpeed", -1);
    m_off.policeCtrl_PullOverDist = ResolveField(m_off.cPoliceAIController, "PullOverStopDistance", -1);
    m_off.engine_OverheatSmoke = ResolveField(m_off.cEngineComp, "OverheatSmokeEffect", -1);
    m_off.engine_CoolantRadiator = ResolveField(m_off.cEngineComp, "CoolantRadiator", -1);
    m_off.engine_ExhaustWhiteSmokes = ResolveField(m_off.cEngineComp, "ExhaustWhiteSmokes", -1);
    m_off.engine_ExhaustBlackSmokes = ResolveField(m_off.cEngineComp, "ExhaustBlackSmokes", -1);
    m_off.wheel_BrakeSmoke = ResolveField(m_off.cWheelComp, "BrakeSmokeEffect", -1);

    // Dynamic UScriptStruct member offsets
    if (uintptr_t ssVehState = mt::api->find_object("ScriptStruct", "MTVehicleState", "/Script/MotorTown")) {
        m_off.vehicleState_Condition = mt::off(ssVehState, "Condition");
    }
    if (uintptr_t ssColdState = mt::api->find_object("ScriptStruct", "MTVehicleColdState", "/Script/MotorTown")) {
        m_off.coldState_ToggleFunctions = mt::off(ssColdState, "ToggleFunctions");
        m_off.coldState_SirenIndex = mt::off(ssColdState, "SirenIndex");
        m_off.coldState_RemovedWheels = mt::off(ssColdState, "RemovedWheels");
        m_off.coldState_bIsAIDriving = mt::off(ssColdState, "bIsAIDriving");
        m_off.coldState_bStoppedInParkingSpace = mt::off(ssColdState, "bStoppedInParkingSpace");
        m_off.coldState_DiffLockIndex = mt::off(ssColdState, "DiffLockIndex");
    }
    if (m_off.coldState_ToggleFunctions < 0) {
        m_off.coldState_ToggleFunctions = 0x08;
        MT_LOG("UEBridge::ResolveCore WARN: MTVehicleColdState::ToggleFunctions missing, fallback +0x08");
    }
    if (m_off.coldState_bIsAIDriving < 0) {
        m_off.coldState_bIsAIDriving = 0x20;
        MT_LOG("UEBridge::ResolveCore WARN: MTVehicleColdState::bIsAIDriving missing, fallback +0x20");
    }
    if (m_off.coldState_bStoppedInParkingSpace < 0) {
        m_off.coldState_bStoppedInParkingSpace = 0x21;
        MT_LOG("UEBridge::ResolveCore WARN: MTVehicleColdState::bStoppedInParkingSpace missing, fallback +0x21");
    }
    if (uintptr_t ssNetEngHot = mt::api->find_object("ScriptStruct", "MTNetEngineHotState", "/Script/MotorTown")) {
        m_off.netEngHot_CoolantTemp = mt::off(ssNetEngHot, "CoolantTemp");
    }
    if (uintptr_t ssEngCold = mt::api->find_object("ScriptStruct", "MTEngineColdState", "/Script/MotorTown")) {
        m_off.engCold_bOverHeated = mt::off(ssEngCold, "bOverHeated");
        m_off.engCold_bDisabled = mt::off(ssEngCold, "bDisabled");
    }
    if (uintptr_t ssEngWriter = mt::api->find_object("ScriptStruct", "MTEngineWriterSnapshot", "/Script/MotorTown")) {
        m_off.engWriter_CoolantTemp = mt::off(ssEngWriter, "CoolantTemp");
        m_off.engWriter_ColdState = mt::off(ssEngWriter, "ColdState");
    }
    if (uintptr_t ssPart = mt::api->find_object("ScriptStruct", "MTVehiclePart", "/Script/MotorTown")) {
        m_off.part_Slot = mt::off(ssPart, "Slot");
        m_off.part_Damage = mt::off(ssPart, "Damage");
        // Verify PropertiesSize if layout provides it, else 0x78
        int32_t psize = mt::get<int32_t>(ssPart + mt::L().struct_child_props + sizeof(uintptr_t), 0x78);
        if (psize >= 0x40 && psize <= 0x200) m_off.part_Stride = psize;
    }
    if (uintptr_t ssEngHot = mt::api->find_object("ScriptStruct", "MTEngineHotState", "/Script/MotorTown")) {
        m_off.engHot_CoolantTemp = mt::off(ssEngHot, "CoolantTemp");
    }
    if (uintptr_t ssRad = mt::api->find_object("ScriptStruct", "MTVehiclePartCoolantRadiator", "/Script/MotorTown")) {
        m_off.radiator_CoolingPower = mt::off(ssRad, "CoolingPower");
        m_off.radiator_CoolantWater = mt::off(ssRad, "CoolantWaterInLiter");
    }

    // Verify bCanBeDamaged (0x04) & bActorIsBeingDestroyed (0x01, shares +0x65 with bAsyncPhysicsTickEnabled!)
    if (m_off.actor_bCanBeDamaged >= 0 || m_off.actor_bActorIsBeingDestroyed >= 0) {
        uintptr_t cdoActor = mt::api->find_object("Actor", "Default__Actor", "/Script/Engine");
        if (cdoActor) {
            if (m_off.actor_bCanBeDamaged >= 0) {
                uint8_t byteVal = mt::get<uint8_t>(cdoActor + m_off.actor_bCanBeDamaged, 0);
                if ((byteVal & 0x04) != 0) m_off.bCanBeDamagedMask = 0x04;
                else if (byteVal != 0) m_off.bCanBeDamagedMask = byteVal;
            }
            if (m_off.actor_bActorIsBeingDestroyed >= 0) {
                m_off.bActorIsBeingDestroyedMask = 0x01; // UE 5.5 AActor::bActorIsBeingDestroyed bit 0 at +0x0065
                uint8_t destByte = mt::get<uint8_t>(cdoActor + m_off.actor_bActorIsBeingDestroyed, 0);
                MT_LOG("UEBridge::ResolveCore bActorIsBeingDestroyed off=+0x%X mask=0x%02X cdoByte=0x%02X",
                       m_off.actor_bActorIsBeingDestroyed, (unsigned)m_off.bActorIsBeingDestroyedMask, (unsigned)destByte);
            }
        }
    }
    if (m_off.vehicle_VehicleState >= 0 && m_off.vehicleState_Condition >= 0) {
        uintptr_t cdoVeh = mt::api->find_object("MTVehicle", "Default__MTVehicle", "/Script/MotorTown");
        if (cdoVeh) {
            float cdoCond = mt::get<float>(cdoVeh + m_off.vehicle_VehicleState + m_off.vehicleState_Condition, 1.0f);
            m_off.vehicleStateHealthy = (cdoCond > 10.0f) ? 100.0f : 1.0f;
        }
    }
    if (m_off.policeCtrl_PullOverSpeed >= 0 && m_off.policeCtrl_PullOverDist >= 0) {
        uintptr_t cdoPolCtrl = mt::api->find_object("MTPoliceVehicleAIController", "Default__MTPoliceVehicleAIController", "/Script/MotorTown");
        if (cdoPolCtrl) {
            float spd = mt::get<float>(cdoPolCtrl + m_off.policeCtrl_PullOverSpeed, 50.0f);
            float dst = mt::get<float>(cdoPolCtrl + m_off.policeCtrl_PullOverDist, 1500.0f);
            if (spd > 0.0f) m_off.defaultPullOverSpeed = spd;
            if (dst > 0.0f) m_off.defaultPullOverDist = dst;
        }
    }
    m_off.engine_HotState = ResolveField(m_off.cEngineComp, "NetLC_EngineHotState", -1);
    m_off.trans_Prop = ResolveField(m_off.cTransmissionComp, "TransmissionProperty", -1);
    m_off.trans_CurrentGear = ResolveField(m_off.cTransmissionComp, "CurrentGear", -1);
    {
        uintptr_t ssTransProp = mt::api->find_object("ScriptStruct", "MHTransmissionProperty", "/Script/MotorTown");
        if (!ssTransProp) ssTransProp = mt::api->find_object("ScriptStruct", "MTTransmissionProperty", "/Script/MotorTown");
        if (ssTransProp) {
            m_off.transProp_AutoShiftGas = mt::off(ssTransProp, "AutoShiftComportRPM_Gasoline");
            if (m_off.transProp_AutoShiftGas < 0) m_off.transProp_AutoShiftGas = mt::off(ssTransProp, "AutoShiftComfortRPM_Gasoline");
            m_off.transProp_AutoShiftDiesel = mt::off(ssTransProp, "AutoShiftComportRPM_Diesel");
            if (m_off.transProp_AutoShiftDiesel < 0) m_off.transProp_AutoShiftDiesel = mt::off(ssTransProp, "AutoShiftComfortRPM_Diesel");
        }
        m_off.engineData_MaxRPM = ResolveField(m_off.cEngineDataAsset, "MaxRPM", -1);
    }
    m_off.hud_PlayerOwner = ResolveField(m_off.cHUD, "PlayerOwner", -1);
    m_off.hud_Canvas = ResolveField(m_off.cHUD, "Canvas", -1);
    m_off.hud_VoiceFont = ResolveField(m_off.cInGameHUD, "Client_VoiceIndicatorFont", -1);
    m_off.canvas_SizeX = m_off.cCanvas ? mt::off(m_off.cCanvas, "SizeX") : -1;
    if (m_off.canvas_SizeX < 0) {
        m_off.canvas_SizeX = 0x40;
        MT_LOG("UEBridge::ResolveCore WARN: UCanvas::SizeX missing, fallback +0x40");
    }
    m_off.canvas_SizeY = m_off.cCanvas ? mt::off(m_off.cCanvas, "SizeY") : -1;
    if (m_off.canvas_SizeY < 0) {
        m_off.canvas_SizeY = 0x44;
        MT_LOG("UEBridge::ResolveCore WARN: UCanvas::SizeY missing, fallback +0x44");
    }
    m_off.world_AuthorityGameMode = ResolveField(m_off.cWorld, "AuthorityGameMode", -1);
    m_off.world_GameState = ResolveField(m_off.cWorld, "GameState", -1);
    m_off.gs_AISpawnSystem = ResolveField(m_off.cGameState, "AIVehicleSpawnSystem", -1);
    m_off.gs_Navigation = ResolveField(m_off.cGameState, "Navigation", -1);
    m_off.gs_NetPolice = ResolveField(m_off.cGameState, "Net_Police", -1);
    m_off.gs_Vehicles = ResolveField(m_off.cGameState, "Vehicles", -1);
    m_off.aiSpawn_Settings = ResolveField(m_off.cAISpawnSystem, "SpawnSettings", -1);
    m_off.nav_GraphData = ResolveField(m_off.cNavigation, "GraphData", -1);
    m_off.road_LaneWidth = ResolveField(m_off.cRoad, "LaneWidth", -1);
    m_off.road_NumFwdLanes = ResolveField(m_off.cRoad, "NumForwardLanes", -1);
    m_off.road_NumBwdLanes = ResolveField(m_off.cRoad, "NumBackwardLanes", -1);
    m_off.road_Flags = ResolveField(m_off.cRoad, "RoadFlags", -1);
    m_off.road_SpeedLimitKPH = ResolveField(m_off.cRoad, "SpeedLimitKPH", -1);

    // M3: GameInstance -> GameResource -> VehicleParts DataTable, Undercover, Pretuning, Duro DiffLock & Chassis Specs
    m_off.world_OwningGameInstance = ResolveField(m_off.cWorld, "OwningGameInstance", -1);
    m_off.gi_GameResource = ResolveField(m_off.cMTGameInstance, "GameResource", -1);
    m_off.gr_VehicleParts = ResolveField(m_off.cMTGameResource, "VehicleParts", -1);
    m_off.dt_RowStruct = ResolveField(m_off.cDataTable, "RowStruct", -1);
    if (m_off.dt_RowStruct >= 0) {
        int offStrip = ResolveField(m_off.cDataTable, "bStripFromClientBuilds", -1);
        if (offStrip < 0 || offStrip == m_off.dt_RowStruct + 8 + 0x50) {
            m_off.dt_RowMap = m_off.dt_RowStruct + 8;
        }
    }

    m_off.vehicle_Mesh = ResolveField(m_off.cVehicle, "Mesh", -1);
    m_off.vehicle_BodyMaterials = ResolveField(m_off.cVehicle, "BodyMaterials", -1);
    m_off.vehicle_BodyMaterialList = ResolveField(m_off.cVehicle, "BodyMaterialList", -1);
    m_off.vehicle_NetDecal = ResolveField(m_off.cVehicle, "Net_Decal", -1);
    m_off.vehicle_InternalWindowMaterials = ResolveField(m_off.cVehicle, "InternalWindowMaterials", -1);
    m_off.vehicle_DiffLockings = ResolveField(m_off.cVehicle, "DiffLockings", -1);
    m_off.vehicle_Differentials = ResolveField(m_off.cVehicle, "Differentials", -1);
    m_off.vehicle_AntiRollBars = ResolveField(m_off.cVehicle, "AntiRollBars", -1);
    m_off.vehicle_WheelAxles = ResolveField(m_off.cVehicle, "WheelAxles", -1);
    m_off.vehicle_OptimalSlip = ResolveField(m_off.cVehicle, "OptimalSlipAngleDegree", -1);
    m_off.vehicle_MaxSteer = ResolveField(m_off.cVehicle, "MaxSteeringAngleDegree", -1);
    m_off.vehicle_LimitSteerByLatG = ResolveField(m_off.cVehicle, "LimitSteeringByLateralG", -1);
    m_off.vehicle_RedistMassLoc = ResolveField(m_off.cVehicle, "RedistributedMassSourceLocationInMesh", -1);
    m_off.vehicle_AeroLift = ResolveField(m_off.cVehicle, "AeroLiftCoeff", -1);
    m_off.vehicle_AeroLiftFront = ResolveField(m_off.cVehicle, "AeroLiftCoeff_Front", -1);
    m_off.vehicle_AeroLiftRear = ResolveField(m_off.cVehicle, "AeroLiftCoeff_Rear", -1);

    m_off.wheel_TirePhysicsData = ResolveField(m_off.cWheelComp, "TirePhysicsData", -1);
    m_off.wheel_BrushTirePhysics = ResolveField(m_off.cWheelComp, "BrushTirePhysics", -1);
    m_off.wheel_SpringK = ResolveField(m_off.cWheelComp, "SpringK", -1);
    m_off.wheel_SpringBoundDamp = ResolveField(m_off.cWheelComp, "SpringBoundDamping", -1);
    m_off.wheel_SpringReboundDamp = ResolveField(m_off.cWheelComp, "SpringReboundDamping", -1);
    m_off.wheel_CasterDeg = ResolveField(m_off.cWheelComp, "CasterDegree", -1);
    m_off.wheel_MaxSteerDeg = ResolveField(m_off.cWheelComp, "MaxSteeringAngleDegree", -1);

    m_off.engine_EngineData = ResolveField(m_off.cEngineComp, "EngineData", -1);
    m_off.engine_Turbocharger = ResolveField(m_off.cEngineComp, "Turbocharger", -1);
    m_off.diff_DataAsset = ResolveField(m_off.cDifferentialComp, "DataAsset", -1);
    m_off.tireAsset_Params = ResolveField(m_off.cTirePhysicsAsset, "TirePhysicsParams", -1);

    if (uintptr_t ssTireParams = mt::api->find_object("ScriptStruct", "MTTirePhysicsParams", "/Script/MotorTown")) {
        m_off.tireParams_OffroadFriction = mt::off(ssTireParams, "OffroadFriction");
        m_off.tireParams_StaticMu = mt::off(ssTireParams, "StaticMu");
        m_off.tireParams_SlidingMu = mt::off(ssTireParams, "SlidingMu");
    }
    if (uintptr_t ssDecal = mt::api->find_object("ScriptStruct", "MTVehicleDecal", "/Script/MotorTown")) {
        m_off.decal_DecalLayers = mt::off(ssDecal, "DecalLayers");
    }
    if (uintptr_t ssCust = mt::api->find_object("ScriptStruct", "MTVehicleCustomization", "/Script/MotorTown")) {
        m_off.cust_BodyMaterialIndex = mt::off(ssCust, "BodyMaterialIndex");
        m_off.cust_BodyColors = mt::off(ssCust, "BodyColors");
    }
    if (uintptr_t ssCustColor = mt::api->find_object("ScriptStruct", "MTVehicleCustomizationColor", "/Script/MotorTown")) {
        m_off.custColor_Stride = ReadStructSize(ssCustColor, 0x14);
    }
    if (uintptr_t ssBodyMat = mt::api->find_object("ScriptStruct", "MTVehicleBodyMaterial", "/Script/MotorTown")) {
        m_off.bodyMat_Material = mt::off(ssBodyMat, "Material");
        m_off.bodyMat_Stride = ReadStructSize(ssBodyMat, 0x60);
    }
    if (uintptr_t ssDiffLock = mt::api->find_object("ScriptStruct", "MTVehicleDiffLockingState", "/Script/MotorTown")) {
        m_off.diffLock_Stride = ReadStructSize(ssDiffLock, 0xB8);
        m_off.diffLock_Name = mt::off(ssDiffLock, "Name");
        m_off.diffLock_Differentials = mt::off(ssDiffLock, "Differentials");
        m_off.diffLock_GearRatio = mt::off(ssDiffLock, "GearRatio");
        m_off.diffLock_DifferentialsCache = mt::off(ssDiffLock, "DifferentialsCache");
    }
    if (uintptr_t ssArb = mt::api->find_object("ScriptStruct", "MTAntiRollBarParams", "/Script/MotorTown")) {
        m_off.arb_Stride = ReadStructSize(ssArb, 0x30);
        m_off.arb_SpringK = mt::off(ssArb, "SpringK");
        m_off.arb_SpringD = mt::off(ssArb, "SpringD");
    }
    if (uintptr_t ssAxle = mt::api->find_object("ScriptStruct", "MTVehicleWheelAxle", "/Script/MotorTown")) {
        m_off.axle_Stride = ReadStructSize(ssAxle, 0x20);
        m_off.axle_LocationX = mt::off(ssAxle, "LocationX");
    }
    if (uintptr_t ssVehHook = mt::api->find_object("ScriptStruct", "MTVehicleHook", "/Script/MotorTown")) {
        m_off.hook_Stride = ReadStructSize(ssVehHook, 0xC0);
        m_off.hook_Tractor = mt::off(ssVehHook, "Tractor");
        m_off.hook_Trailer = mt::off(ssVehHook, "Trailer");
    }
    if (uintptr_t ssHitRes = mt::api->find_object("ScriptStruct", "HitResult", "/Script/Engine")) {
        m_off.hitResult_Size = ReadStructSize(ssHitRes, 0x100);
        m_off.hitResult_Distance = ResolveField(ssHitRes, "Distance", 0x08);
        m_off.hitResult_ImpactPoint = ResolveField(ssHitRes, "ImpactPoint", 0x28);
        m_off.hitResult_ImpactNormal = ResolveField(ssHitRes, "ImpactNormal", 0x58);
        m_off.hitResult_bBlockingHit = ResolveField(ssHitRes, "bBlockingHit", 0xAD);
    }
    if (uintptr_t ssPart = mt::api->find_object("ScriptStruct", "MTVehiclePart", "/Script/MotorTown")) {
        m_off.part_ID = mt::off(ssPart, "ID");
        m_off.part_Key = mt::off(ssPart, "Key");
        m_off.part_FloatValues = mt::off(ssPart, "FloatValues");
        m_off.part_Int64Values = mt::off(ssPart, "Int64Values");
        m_off.part_StringValues = mt::off(ssPart, "StringValues");
        m_off.part_VectorValues = mt::off(ssPart, "VectorValues");
        m_off.part_ItemInventory = mt::off(ssPart, "ItemInventory");
    }
    if (uintptr_t ssPartRow = mt::api->find_object("ScriptStruct", "VehiclePartRow", "/Script/MotorTown")) {
        m_off.partRow_Stride = ReadStructSize(ssPartRow, 0x5F8);
        m_off.partRow_Name = mt::off(ssPartRow, "Name");
        m_off.partRow_PartType = mt::off(ssPartRow, "PartType");
        m_off.partRow_VehicleKeys = mt::off(ssPartRow, "VehicleKeys");
        m_off.partRow_OverrideKeys = mt::off(ssPartRow, "OverrideAllowedVehicleKeys");
        m_off.partRow_Slots = mt::off(ssPartRow, "Slots");
        m_off.partRow_EngineAsset = mt::off(ssPartRow, "EngineAsset");
        m_off.partRow_LSDAsset = mt::off(ssPartRow, "LSDAsset");
        m_off.partRow_CoolantRadiator = mt::off(ssPartRow, "CoolantRadiator");
        m_off.partRow_Turbocharger = mt::off(ssPartRow, "Turbocharger");
        m_off.partRow_Tire = mt::off(ssPartRow, "Tire");
        m_off.partRow_Spring = mt::off(ssPartRow, "SuspensionSpring");
        m_off.partRow_Damper = mt::off(ssPartRow, "SuspensionDamper");
        m_off.partRow_AntiRollBar = mt::off(ssPartRow, "AntiRollBar");
    }
    if (uintptr_t ssPartArb = mt::api->find_object("ScriptStruct", "MTVehiclePartAntiRollBar", "/Script/MotorTown")) {
        m_off.partArb_Mult = mt::off(ssPartArb, "AntiRollBarRateMultiplier");
    }
    if (uintptr_t ssPartSpr = mt::api->find_object("ScriptStruct", "MTVehiclePartSuspensionSpring", "/Script/MotorTown")) {
        m_off.partSpring_Mult = mt::off(ssPartSpr, "SpringRateMultiplier");
    }
    if (uintptr_t ssPartDmp = mt::api->find_object("ScriptStruct", "MTVehiclePartSuspensionDamper", "/Script/MotorTown")) {
        m_off.partDamper_BoundMult = mt::off(ssPartDmp, "BoundDampingRateMultiplier");
        m_off.partDamper_ReboundMult = mt::off(ssPartDmp, "ReboundDampingRateMultiplier");
    }
    if (uintptr_t ssPartTire = mt::api->find_object("ScriptStruct", "MTVehiclePartTire", "/Script/MotorTown")) {
        m_off.partTire_Asset = mt::off(ssPartTire, "TirePhysicsDataAsset");
    }
    if (uintptr_t ssTurbo = mt::api->find_object("ScriptStruct", "MTVehiclePartTurbocharger", "/Script/MotorTown")) {
        m_off.turbo_bIsValid = mt::off(ssTurbo, "bIsValid");
    }

    // UFunctions for velocity, starter, siren audio, and LineTraceSingle
    m_off.fnGetVelocity = mt::api->find_object("Function", "GetVelocity", "Actor");
    if (m_off.fnGetVelocity) m_off.offGetVel_Ret = mt::off(m_off.fnGetVelocity, "ReturnValue");

    m_off.fnSetStarterOn = mt::api->find_object("Function", "SetStarterOn", "MTEngineComponent");
    if (m_off.fnSetStarterOn) m_off.offStarter_bOn = mt::off(m_off.fnSetStarterOn, "bOn");

    m_off.fnAudioStop = mt::api->find_object("Function", "Stop", "AudioComponent");
    m_off.fnAudioSetSound = mt::api->find_object("Function", "SetSound", "AudioComponent");
    if (m_off.fnAudioSetSound) m_off.offAudioSet_Sound = mt::off(m_off.fnAudioSetSound, "NewSound");
    m_off.fnAudioPlay = mt::api->find_object("Function", "Play", "AudioComponent");
    if (m_off.fnAudioPlay) m_off.offAudioPlay_Start = mt::off(m_off.fnAudioPlay, "StartTime");
    m_off.fnAudioIsPlaying = mt::api->find_object("Function", "IsPlaying", "AudioComponent");
    if (m_off.fnAudioIsPlaying) m_off.offAudioPlaying_Ret = mt::off(m_off.fnAudioIsPlaying, "ReturnValue");

    m_off.fnOnRepParts = mt::api->find_object("Function", "OnRep_Parts", "MTVehicle");
    m_off.fnOnRepColdState = mt::api->find_object("Function", "OnRep_ColdState", "MTVehicle");
    m_off.fnOnRepVehicleState = mt::api->find_object("Function", "OnRep_VehicleState", "MTVehicle");
    m_off.fnOnRepDrivable = mt::api->find_object("Function", "OnRep_Drivable", "MTVehicle");
    m_off.fnOnRepVehicleFlags = mt::api->find_object("Function", "OnRep_VehicleFlags", "MTVehicle");
    m_off.fnFXDeactivate = mt::api->find_object("Function", "Deactivate", "FXSystemComponent");
    m_off.fnCompSetActive = mt::api->find_object("Function", "SetActive", "ActorComponent");
    if (m_off.fnCompSetActive) {
        m_off.offCSA_NewActive = mt::off(m_off.fnCompSetActive, "bNewActive");
        m_off.offCSA_Reset = mt::off(m_off.fnCompSetActive, "bReset");
    }
    m_off.fnServerPenaltyResp = mt::api->find_object("Function", "ServerSelectPolicePullOverPenaltyResponse", "MotorTownPlayerController");
    if (m_off.fnServerPenaltyResp) {
        m_off.offSPR_Char = mt::off(m_off.fnServerPenaltyResp, "SuspectCharacter");
        m_off.offSPR_WarnOnly = mt::off(m_off.fnServerPenaltyResp, "bWarningOnly");
    }

    m_off.fnSrvSetPartDmg = mt::api->find_object("Function", "ServerSetPartDamage", "MTVehicle");
    m_off.fnMultiSetPartDmg = mt::api->find_object("Function", "MulticastSetPartDamage", "MTVehicle");
    m_off.fnCliConfirmPartDmg = mt::api->find_object("Function", "ClientConfirmPartDamage", "MTVehicle");
    if (m_off.fnSrvSetPartDmg) m_off.offPD_NewDamage = mt::off(m_off.fnSrvSetPartDmg, "NewDamage");
    m_off.fnSrvSetVehPartDmg = mt::api->find_object("Function", "ServerSetVehiclePartDamage", "MotorTownPlayerController");
    if (m_off.fnSrvSetVehPartDmg) {
        m_off.offVPD_Vehicle = mt::off(m_off.fnSrvSetVehPartDmg, "Vehicle");
        m_off.offVPD_NewDamage = mt::off(m_off.fnSrvSetVehPartDmg, "NewDamage");
    }
    m_off.fnMultiSetCond = mt::api->find_object("Function", "MulticastSetCondition", "MTVehicle");
    if (m_off.fnMultiSetCond) m_off.offMC_Condition = mt::off(m_off.fnMultiSetCond, "Condition");
    m_off.fnSrvSetParts = mt::api->find_object("Function", "ServerSetParts", "MTVehicle");
    if (m_off.fnSrvSetParts) m_off.offSSP_NewParts = mt::off(m_off.fnSrvSetParts, "NewParts");
    m_off.fnCliSetVehState = mt::api->find_object("Function", "ClientSetVehicleState", "MTVehicle");
    m_off.fnBeginOverlap = mt::api->find_object("Function", "ReceiveActorBeginOverlap", "Actor");
    if (m_off.fnBeginOverlap) m_off.offBO_OtherActor = mt::off(m_off.fnBeginOverlap, "OtherActor");
    m_off.fnRecvAnyDmg = mt::api->find_object("Function", "ReceiveAnyDamage", "Actor");
    m_off.fnRecvPointDmg = mt::api->find_object("Function", "ReceivePointDamage", "Actor");
    m_off.fnRecvRadialDmg = mt::api->find_object("Function", "ReceiveRadialDamage", "Actor");
    m_off.fnCliPullOverPenalty = mt::api->find_object("Function", "ClientSelectPolicePullOverPenalty", "MotorTownPlayerController");
    m_off.fnSrvSurrender = mt::api->find_object("Function", "ServerSurrender", "MotorTownPlayerController");

    m_off.fnLineTraceSingle = mt::api->find_object("Function", "LineTraceSingle", "KismetSystemLibrary");
    if (m_off.fnLineTraceSingle && m_off.cKismetSystemCDO) {
        m_off.offLT_WorldCtx = mt::off(m_off.fnLineTraceSingle, "WorldContextObject");
        m_off.offLT_Start = mt::off(m_off.fnLineTraceSingle, "Start");
        m_off.offLT_End = mt::off(m_off.fnLineTraceSingle, "End");
        m_off.offLT_Channel = mt::off(m_off.fnLineTraceSingle, "TraceChannel");
        m_off.offLT_Complex = mt::off(m_off.fnLineTraceSingle, "bTraceComplex");
        m_off.offLT_Ignore = mt::off(m_off.fnLineTraceSingle, "ActorsToIgnore");
        m_off.offLT_Debug = mt::off(m_off.fnLineTraceSingle, "DrawDebugType");
        m_off.offLT_OutHit = mt::off(m_off.fnLineTraceSingle, "OutHit");
        m_off.offLT_IgnoreSelf = mt::off(m_off.fnLineTraceSingle, "bIgnoreSelf");
        m_off.offLT_Color = mt::off(m_off.fnLineTraceSingle, "TraceColor");
        m_off.offLT_HitColor = mt::off(m_off.fnLineTraceSingle, "TraceHitColor");
        m_off.offLT_DrawTime = mt::off(m_off.fnLineTraceSingle, "DrawTime");
        m_off.offLT_Ret = mt::off(m_off.fnLineTraceSingle, "ReturnValue");
        m_off.traceReady = (m_off.offLT_WorldCtx >= 0 && m_off.offLT_Start >= 0 && m_off.offLT_End >= 0 &&
                            m_off.offLT_Ignore >= 0 && m_off.offLT_OutHit >= 0 && m_off.offLT_Ret >= 0);
    }

    m_off.fnBreakHitResult = mt::api->find_object("Function", "BreakHitResult", "GameplayStatics");
    m_off.breakHitCDO = m_off.cGameplayStaticsCDO;
    if (!m_off.fnBreakHitResult) {
        m_off.fnBreakHitResult = mt::api->find_object("Function", "BreakHitResult", "KismetSystemLibrary");
        m_off.breakHitCDO = m_off.cKismetSystemCDO;
    }
    if (m_off.fnBreakHitResult && m_off.breakHitCDO) {
        m_off.offBHR_Hit = mt::off(m_off.fnBreakHitResult, "Hit");
        m_off.offBHR_HitActor = mt::off(m_off.fnBreakHitResult, "HitActor");
    }

    m_off.fnExecConsole = mt::api->find_object("Function", "ExecuteConsoleCommand", "KismetSystemLibrary");
    if (m_off.fnExecConsole) {
        m_off.offCmd_WorldCtx = mt::off(m_off.fnExecConsole, "WorldContextObject");
        m_off.offCmd_Command = mt::off(m_off.fnExecConsole, "Command");
        m_off.offCmd_Player = mt::off(m_off.fnExecConsole, "SpecificPlayer");
    }

    m_off.fnAddForce = mt::api->find_object("Function", "AddForce", "PrimitiveComponent");
    if (m_off.fnAddForce) {
        m_off.offForce_Vec = mt::off(m_off.fnAddForce, "Force");
        m_off.offForce_Bone = mt::off(m_off.fnAddForce, "BoneName");
        m_off.offForce_Accel = mt::off(m_off.fnAddForce, "bAccelChange");
    }

    m_off.fnPayFine = mt::api->find_object("Function", "ClientPayFineInternal", "MotorTownPlayerController");
    if (m_off.fnPayFine) {
        m_off.offFine_Money = mt::off(m_off.fnPayFine, "Money");
        m_off.offFine_Ns = mt::off(m_off.fnPayFine, "ViolationTextNamespace");
        m_off.offFine_Key = mt::off(m_off.fnPayFine, "ViolationTextKey");
    }

    m_off.fnDispatchVoice = mt::api->find_object("Function", "MulticastPlayDispatchVoice", "MTPolice");
    if (m_off.fnDispatchVoice) {
        m_off.offVoice_Type = mt::off(m_off.fnDispatchVoice, "VoiceLineType");
    }

    // Vehicle customization paint, decal, materials, destroy, text/string & Heavy Rhino spawning UFunctions
    m_off.fnOnRepCustomization = mt::api->find_object("Function", "OnRep_Customization", "MTVehicle");
    m_off.fnOnRepDecal = mt::api->find_object("Function", "OnRep_Decal", "MTVehicle");
    m_off.fnDestroyActor = mt::api->find_object("Function", "K2_DestroyActor", "Actor");
    m_off.fnSpawnDefaultCtrl = mt::api->find_object("Function", "SpawnDefaultController", "Pawn");
    m_off.fnBreakableHandleBroken = mt::api->find_object("Function", "HandleConstraintBroken", "MTBreakable");
    if (m_off.fnBreakableHandleBroken) {
        m_off.offBreakable_ConstraintIdx = mt::off(m_off.fnBreakableHandleBroken, "ConstraintIndex");
    }
    m_off.fnBreakableIsBroken = mt::api->find_object("Function", "IsBroken", "MTBreakable");
    if (m_off.fnBreakableIsBroken) {
        m_off.offBreakable_IsBrokenRet = mt::off(m_off.fnBreakableIsBroken, "ReturnValue");
    }
    m_off.fnSetActorEnableCollision = mt::api->find_object("Function", "SetActorEnableCollision", "Actor");
    if (m_off.fnSetActorEnableCollision) {
        m_off.offSetCol_NewEnable = mt::off(m_off.fnSetActorEnableCollision, "bNewActorEnableCollision");
    }

    m_off.fnGetNumMaterials = mt::api->find_object("Function", "GetNumMaterials", "PrimitiveComponent");
    if (m_off.fnGetNumMaterials) m_off.offGetNumMat_Ret = mt::off(m_off.fnGetNumMaterials, "ReturnValue");

    m_off.fnGetMaterial = mt::api->find_object("Function", "GetMaterial", "PrimitiveComponent");
    if (m_off.fnGetMaterial) {
        m_off.offGetMat_Idx = mt::off(m_off.fnGetMaterial, "ElementIndex");
        m_off.offGetMat_Ret = mt::off(m_off.fnGetMaterial, "ReturnValue");
    }
    m_off.fnGetMaterialIndex = mt::api->find_object("Function", "GetMaterialIndex", "PrimitiveComponent");
    if (m_off.fnGetMaterialIndex) {
        m_off.offGetMatIdx_Name = mt::off(m_off.fnGetMaterialIndex, "MaterialSlotName");
        m_off.offGetMatIdx_Ret = mt::off(m_off.fnGetMaterialIndex, "ReturnValue");
    }
    m_off.fnSetMaterial = mt::api->find_object("Function", "SetMaterial", "PrimitiveComponent");
    if (m_off.fnSetMaterial) {
        m_off.offSetMat_Idx = mt::off(m_off.fnSetMaterial, "ElementIndex");
        m_off.offSetMat_Mat = mt::off(m_off.fnSetMaterial, "Material");
    }
    m_off.fnCreateAndSetMIDFromMat = mt::api->find_object("Function", "CreateAndSetMaterialInstanceDynamicFromMaterial", "PrimitiveComponent");
    if (m_off.fnCreateAndSetMIDFromMat) {
        m_off.offCSMID_Idx = mt::off(m_off.fnCreateAndSetMIDFromMat, "ElementIndex");
        m_off.offCSMID_Parent = mt::off(m_off.fnCreateAndSetMIDFromMat, "Parent");
        m_off.offCSMID_Ret = mt::off(m_off.fnCreateAndSetMIDFromMat, "ReturnValue");
    }
    m_off.fnMIDSetVector = mt::api->find_object("Function", "SetVectorParameterValue", "MaterialInstanceDynamic");
    if (m_off.fnMIDSetVector) {
        m_off.offMIDVec_Name = mt::off(m_off.fnMIDSetVector, "ParameterName");
        m_off.offMIDVec_Val = mt::off(m_off.fnMIDSetVector, "Value");
    }
    m_off.fnMIDSetScalar = mt::api->find_object("Function", "SetScalarParameterValue", "MaterialInstanceDynamic");
    if (m_off.fnMIDSetScalar) {
        m_off.offMIDSca_Name = mt::off(m_off.fnMIDSetScalar, "ParameterName");
        m_off.offMIDSca_Val = mt::off(m_off.fnMIDSetScalar, "Value");
    }
    m_off.fnConvTextToString = mt::api->find_object("Function", "Conv_TextToString", "KismetTextLibrary");
    if (m_off.fnConvTextToString) {
        m_off.offCTT_In = mt::off(m_off.fnConvTextToString, "InText");
        m_off.offCTT_Ret = mt::off(m_off.fnConvTextToString, "ReturnValue");
    }
    m_off.fnConvStringToName = mt::api->find_object("Function", "Conv_StringToName", "KismetStringLibrary");
    if (m_off.fnConvStringToName) {
        m_off.offCSN_In = mt::off(m_off.fnConvStringToName, "InString");
        m_off.offCSN_Ret = mt::off(m_off.fnConvStringToName, "ReturnValue");
    }
    m_off.fnLoadAssetBlocking = mt::api->find_object("Function", "LoadAsset_Blocking", "KismetSystemLibrary");
    if (m_off.fnLoadAssetBlocking) {
        m_off.offLAB_Asset = mt::off(m_off.fnLoadAssetBlocking, "Asset");
        m_off.offLAB_Ret = mt::off(m_off.fnLoadAssetBlocking, "ReturnValue");
    }

    m_off.fnBeginDeferredSpawn = mt::api->find_object("Function", "BeginDeferredActorSpawnFromClass", "GameplayStatics");
    if (m_off.fnBeginDeferredSpawn) {
        m_off.offBDS_WorldCtx = mt::off(m_off.fnBeginDeferredSpawn, "WorldContextObject");
        m_off.offBDS_Class = mt::off(m_off.fnBeginDeferredSpawn, "ActorClass");
        m_off.offBDS_Transform = mt::off(m_off.fnBeginDeferredSpawn, "SpawnTransform");
        m_off.offBDS_Collision = mt::off(m_off.fnBeginDeferredSpawn, "CollisionHandlingOverride");
        m_off.offBDS_Owner = mt::off(m_off.fnBeginDeferredSpawn, "Owner");
        m_off.offBDS_ScaleMethod = mt::off(m_off.fnBeginDeferredSpawn, "TransformScaleMethod");
        m_off.offBDS_Ret = mt::off(m_off.fnBeginDeferredSpawn, "ReturnValue");
    }

    m_off.fnFinishSpawning = mt::api->find_object("Function", "FinishSpawningActor", "GameplayStatics");
    if (m_off.fnFinishSpawning) {
        m_off.offFS_Actor = mt::off(m_off.fnFinishSpawning, "Actor");
        m_off.offFS_Transform = mt::off(m_off.fnFinishSpawning, "SpawnTransform");
        m_off.offFS_ScaleMethod = mt::off(m_off.fnFinishSpawning, "TransformScaleMethod");
        m_off.offFS_Ret = mt::off(m_off.fnFinishSpawning, "ReturnValue");
    }

    m_off.fnMakeSoftClassPath = mt::api->find_object("Function", "MakeSoftClassPath", "KismetSystemLibrary");
    if (m_off.fnMakeSoftClassPath) {
        m_off.offMSCP_PathStr = mt::off(m_off.fnMakeSoftClassPath, "PathString");
        m_off.offMSCP_Ret = mt::off(m_off.fnMakeSoftClassPath, "ReturnValue");
    }

    m_off.fnConvSoftClassRef = mt::api->find_object("Function", "Conv_SoftClassPathToSoftClassRef", "KismetSystemLibrary");
    if (m_off.fnConvSoftClassRef) {
        m_off.offCSCR_Path = mt::off(m_off.fnConvSoftClassRef, "SoftClassPath");
        m_off.offCSCR_Ret = mt::off(m_off.fnConvSoftClassRef, "ReturnValue");
    }

    m_off.fnLoadClassBlocking = mt::api->find_object("Function", "LoadClassAsset_Blocking", "KismetSystemLibrary");
    if (m_off.fnLoadClassBlocking) {
        m_off.offLCB_AssetClass = mt::off(m_off.fnLoadClassBlocking, "AssetClass");
        m_off.offLCB_Ret = mt::off(m_off.fnLoadClassBlocking, "ReturnValue");
    }

    // Road-recovery teleport & Chaos velocity zeroing UFunctions
    m_off.fnTeleportTo = mt::api->find_object("Function", "K2_TeleportTo", "Actor");
    if (m_off.fnTeleportTo) {
        m_off.offTP_Loc = mt::off(m_off.fnTeleportTo, "DestLocation");
        m_off.offTP_Rot = mt::off(m_off.fnTeleportTo, "DestRotation");
        m_off.offTP_Ret = mt::off(m_off.fnTeleportTo, "ReturnValue");
    }

    m_off.fnSetActorLocRot = mt::api->find_object("Function", "K2_SetActorLocationAndRotation", "Actor");
    if (m_off.fnSetActorLocRot) {
        m_off.offSALR_Loc = mt::off(m_off.fnSetActorLocRot, "NewLocation");
        m_off.offSALR_Rot = mt::off(m_off.fnSetActorLocRot, "NewRotation");
        m_off.offSALR_Sweep = mt::off(m_off.fnSetActorLocRot, "bSweep");
        m_off.offSALR_Teleport = mt::off(m_off.fnSetActorLocRot, "bTeleport");
        m_off.offSALR_Ret = mt::off(m_off.fnSetActorLocRot, "ReturnValue");
    }

    m_off.fnSetAllLinVel = mt::api->find_object("Function", "SetAllPhysicsLinearVelocity", "PrimitiveComponent");
    if (m_off.fnSetAllLinVel) {
        m_off.offSLV_Vel = mt::off(m_off.fnSetAllLinVel, "NewVel");
        m_off.offSLV_Add = mt::off(m_off.fnSetAllLinVel, "bAddToCurrent");
    }

    m_off.fnSetAllAngVel = mt::api->find_object("Function", "SetAllPhysicsAngularVelocityInDegrees", "PrimitiveComponent");
    if (m_off.fnSetAllAngVel) {
        m_off.offSAV_Vel = mt::off(m_off.fnSetAllAngVel, "NewAngVel");
        m_off.offSAV_Add = mt::off(m_off.fnSetAllAngVel, "bAddToCurrent");
    }

    // Vanilla Wanted Sync (GAS GE_PoliceSuspect + HandlePerceptionUpdated) & Distant Vehicle Wake
    m_off.fnMakeEffectContext = mt::api->find_object("Function", "MakeEffectContext", "AbilitySystemComponent");
    if (m_off.fnMakeEffectContext) {
        m_off.offMEC_Ret = mt::off(m_off.fnMakeEffectContext, "ReturnValue");
    }

    m_off.fnApplyGEToSelf = mt::api->find_object("Function", "BP_ApplyGameplayEffectToSelf", "AbilitySystemComponent");
    if (m_off.fnApplyGEToSelf) {
        m_off.offAGE_Class = mt::off(m_off.fnApplyGEToSelf, "GameplayEffectClass");
        m_off.offAGE_Level = mt::off(m_off.fnApplyGEToSelf, "Level");
        m_off.offAGE_Ctx = mt::off(m_off.fnApplyGEToSelf, "EffectContext");
    }

    m_off.fnRemoveGEBySource = mt::api->find_object("Function", "RemoveActiveGameplayEffectBySourceEffect", "AbilitySystemComponent");
    if (m_off.fnRemoveGEBySource) {
        m_off.offRGE_Class = mt::off(m_off.fnRemoveGEBySource, "GameplayEffect");
        m_off.offRGE_Instigator = mt::off(m_off.fnRemoveGEBySource, "InstigatorAbilitySystemComponent");
        m_off.offRGE_Stacks = mt::off(m_off.fnRemoveGEBySource, "StacksToRemove");
    }

    m_off.fnHandlePerception = mt::api->find_object("Function", "HandlePerceptionUpdated", "MTPoliceVehicleAIController");
    if (m_off.fnHandlePerception) {
        m_off.offHP_Actors = mt::off(m_off.fnHandlePerception, "UpdatedActors");
    }

    m_off.fnSetSimPhysics = mt::api->find_object("Function", "SetSimulatePhysics", "PrimitiveComponent");
    if (m_off.fnSetSimPhysics) m_off.offSSP_Sim = mt::off(m_off.fnSetSimPhysics, "bSimulate");
    m_off.fnWakeRigidBodies = mt::api->find_object("Function", "WakeAllRigidBodies", "PrimitiveComponent");
    m_off.fnSetCompTick = mt::api->find_object("Function", "SetComponentTickEnabled", "ActorComponent");
    if (m_off.fnSetCompTick) m_off.offSCT_Enabled = mt::off(m_off.fnSetCompTick, "bEnabled");

    m_off.spawnReady = (m_off.cGameplayStaticsCDO != 0 &&
                        m_off.fnBeginDeferredSpawn != 0 && m_off.offBDS_WorldCtx >= 0 &&
                        m_off.offBDS_Class >= 0 && m_off.offBDS_Transform >= 0 && m_off.offBDS_Ret >= 0 &&
                        m_off.fnFinishSpawning != 0 && m_off.offFS_Actor >= 0 && m_off.offFS_Transform >= 0);

    // Resolve native UMHTransmissionComponent::SetGear via 1/1 signature
    auto setGearMatches = mt::find_sig(kSetGearSig);
    if (setGearMatches.size() == 1) {
        m_off.nativeSetGearAddr = setGearMatches[0];
    }

    // Resolve native AMTPolice::AddSuspect via 1/1 signature (enables real vanilla Wanted + Surrender!)
    auto addSuspectMatches = mt::find_sig(kAddSuspectSig);
    if (addSuspectMatches.size() == 1) {
        m_off.nativeAddSuspectAddr = addSuspectMatches[0];
    }

    m_off.coreReady = (m_off.cDrivingAI != 0 &&
                       m_off.cVehicle != 0 &&
                       m_off.cPoliceAIController != 0 &&
                       m_off.drivingAI_Vehicle >= 0 &&
                       m_off.actor_RootComp >= 0 &&
                       m_off.scene_RelLoc >= 0 &&
                       m_off.scene_RelRot >= 0 &&
                       m_off.scene_Velocity >= 0 &&
                       m_off.pawn_Controller >= 0 &&
                       m_off.vehicle_Throttle >= 0 &&
                       m_off.vehicle_Brake >= 0 &&
                       m_off.vehicle_Steer >= 0 &&
                       m_off.vehicle_HandBrake >= 0);

    MT_LOG("UEBridge::ResolveCore ready=%d traceReady=%d spawnReady=%d Custom=+0x%X GetVel=%p SetGear=%p AddSusp=%p Nav=+0x%X",
           (int)m_off.coreReady, (int)m_off.traceReady, (int)m_off.spawnReady, m_off.vehicle_Customization,
           (void*)m_off.fnGetVelocity, (void*)m_off.nativeSetGearAddr, (void*)m_off.nativeAddSuspectAddr, m_off.gs_Navigation);

    if (m_off.coreReady) {
        ResolveDamageHooks();
    }

    return m_off.coreReady;
}

bool UEBridge::ResolveHUD() {
    if (!mt::api) return false;
    if (m_off.hudReady) return true;

    m_off.fnDrawRect = mt::api->find_object("Function", "DrawRect", "HUD");
    m_off.fnDrawText = mt::api->find_object("Function", "DrawText", "HUD");
    m_off.fnDrawLine = mt::api->find_object("Function", "DrawLine", "HUD");

    if (m_off.fnDrawRect) {
        m_off.offRect_Color = mt::off(m_off.fnDrawRect, "RectColor");
        m_off.offRect_X = mt::off(m_off.fnDrawRect, "ScreenX");
        m_off.offRect_Y = mt::off(m_off.fnDrawRect, "ScreenY");
        m_off.offRect_W = mt::off(m_off.fnDrawRect, "ScreenW");
        m_off.offRect_H = mt::off(m_off.fnDrawRect, "ScreenH");
    }

    if (m_off.fnDrawText) {
        m_off.offText_Text = mt::off(m_off.fnDrawText, "Text");
        m_off.offText_Color = mt::off(m_off.fnDrawText, "TextColor");
        m_off.offText_X = mt::off(m_off.fnDrawText, "ScreenX");
        m_off.offText_Y = mt::off(m_off.fnDrawText, "ScreenY");
        m_off.offText_Font = mt::off(m_off.fnDrawText, "Font");
        m_off.offText_Scale = mt::off(m_off.fnDrawText, "Scale");
        m_off.offText_ScalePos = mt::off(m_off.fnDrawText, "bScalePosition");
    }

    if (m_off.fnDrawLine) {
        m_off.offLine_StartX = mt::off(m_off.fnDrawLine, "StartScreenX");
        m_off.offLine_StartY = mt::off(m_off.fnDrawLine, "StartScreenY");
        m_off.offLine_EndX = mt::off(m_off.fnDrawLine, "EndScreenX");
        m_off.offLine_EndY = mt::off(m_off.fnDrawLine, "EndScreenY");
        m_off.offLine_Color = mt::off(m_off.fnDrawLine, "LineColor");
        m_off.offLine_Thickness = mt::off(m_off.fnDrawLine, "LineThickness");
    }

    m_off.fnProject = mt::api->find_object("Function", "Project", "HUD");
    if (m_off.fnProject) {
        m_off.offProj_Loc = mt::off(m_off.fnProject, "Location");
        m_off.offProj_Clamp = mt::off(m_off.fnProject, "bClampToZeroPlane");
        m_off.offProj_Ret = mt::off(m_off.fnProject, "ReturnValue");
    }

    bool rectOk = (m_off.fnDrawRect != 0 && m_off.offRect_Color >= 0 && m_off.offRect_X >= 0 &&
                   m_off.offRect_Y >= 0 && m_off.offRect_W >= 0 && m_off.offRect_H >= 0);
    bool textOk = (m_off.fnDrawText != 0 && m_off.offText_Text >= 0 && m_off.offText_Color >= 0 &&
                   m_off.offText_X >= 0 && m_off.offText_Y >= 0 && m_off.offText_Font >= 0 &&
                   m_off.offText_Scale >= 0 && m_off.offText_ScalePos >= 0);

    m_off.hudReady = (rectOk && textOk);
    MT_LOG("UEBridge::ResolveHUD ready=%d DrawRect=%p(%d) DrawText=%p(%d) DrawLine=%p Project=%p(%d,%d,%d)",
           (int)m_off.hudReady, (void*)m_off.fnDrawRect, (int)rectOk,
           (void*)m_off.fnDrawText, (int)textOk, (void*)m_off.fnDrawLine,
           (void*)m_off.fnProject, m_off.offProj_Loc, m_off.offProj_Clamp, m_off.offProj_Ret);
    return m_off.hudReady;
}

void UEBridge::UpdateWorldFromHUD(uintptr_t hud) {
    if (!hud || !m_off.coreReady) return;

    uintptr_t pc = (m_off.hud_PlayerOwner >= 0) ? mt::get<uintptr_t>(hud + m_off.hud_PlayerOwner, 0) : 0;
    uintptr_t pawn = (pc && m_off.pc_AcknowledgedPawn >= 0)
                         ? mt::get<uintptr_t>(pc + m_off.pc_AcknowledgedPawn, 0)
                         : 0;

    // AHUD -> Outer (ULevel) -> Outer (UWorld) -> GameState -> Navigation / Net_Police
    uintptr_t level = mt::outerOf(hud);
    uintptr_t world = level ? mt::outerOf(level) : 0;
    if (world && m_off.cWorld && !mt::api->is_a(mt::classOf(world), m_off.cWorld)) {
        world = 0;
    }

    uintptr_t gs = (world && m_off.world_GameState >= 0)
                       ? mt::get<uintptr_t>(world + m_off.world_GameState, 0)
                       : 0;
    if (gs && m_off.cGameState && !mt::api->is_a(mt::classOf(gs), m_off.cGameState)) {
        gs = 0;
    }

    uintptr_t nav = (gs && m_off.gs_Navigation >= 0) ? mt::get<uintptr_t>(gs + m_off.gs_Navigation, 0) : 0;
    uintptr_t pol = (gs && m_off.gs_NetPolice >= 0) ? mt::get<uintptr_t>(gs + m_off.gs_NetPolice, 0) : 0;

    uintptr_t gm = (world && m_off.world_AuthorityGameMode >= 0)
                       ? mt::get<uintptr_t>(world + m_off.world_AuthorityGameMode, 0)
                       : 0;
    m_isAuthority.store(world != 0 && (m_off.world_AuthorityGameMode < 0 || gm != 0),
                        std::memory_order_relaxed);

    m_localPC.store(pc, std::memory_order_relaxed);
    m_playerPawn.store(pawn, std::memory_order_relaxed);
    m_world.store(world, std::memory_order_relaxed);
    m_gameState.store(gs, std::memory_order_relaxed);
    m_navActor.store(nav, std::memory_order_relaxed);
    m_policeSystem.store(pol, std::memory_order_relaxed);
}

WorldPointers UEBridge::GetWorldPointers() const {
    WorldPointers wp{};
    wp.world = m_world.load(std::memory_order_relaxed);
    wp.gameState = m_gameState.load(std::memory_order_relaxed);
    wp.navActor = m_navActor.load(std::memory_order_relaxed);
    wp.policeSystem = m_policeSystem.load(std::memory_order_relaxed);
    wp.localPC = m_localPC.load(std::memory_order_relaxed);
    wp.playerPawn = m_playerPawn.load(std::memory_order_relaxed);
    return wp;
}

bool UEBridge::ReadActorPose(uintptr_t actor, ActorPose& out) const {
    out.valid = false;
    if (!actor || !m_off.coreReady) return false;
    uintptr_t root = mt::get<uintptr_t>(actor + m_off.actor_RootComp, 0);
    if (!root) return false;

    double loc[3]{}, rot[3]{}, vel[3]{};
    if (!mt::rd(root + m_off.scene_RelLoc, loc, sizeof(loc))) return false;
    if (!mt::rd(root + m_off.scene_RelRot, rot, sizeof(rot))) return false;

    // Read live Chaos rigid-body velocity via AActor::GetVelocity() (ComponentVelocity is 0 on Chaos physics pawns!)
    if (m_off.fnGetVelocity && m_off.offGetVel_Ret >= 0) {
        alignas(16) unsigned char vparms[0x30] = {};
        mt::api->process_event(actor, m_off.fnGetVelocity, vparms);
        std::memcpy(vel, vparms + m_off.offGetVel_Ret, sizeof(vel));
    } else {
        mt::rd(root + m_off.scene_Velocity, vel, sizeof(vel));
    }

    out.pos = Vec3{ (float)loc[0], (float)loc[1], (float)loc[2] };
    out.vel = Vec3{ (float)vel[0], (float)vel[1], (float)vel[2] };
    out.yawDeg = (float)rot[1]; // FRotator: Pitch, Yaw, Roll
    float pitchRad = (float)rot[0] * kDegToRad;
    float rollRad = (float)rot[2] * kDegToRad;
    out.upZ = std::cos(pitchRad) * std::cos(rollRad);
    float rad = out.yawDeg * kDegToRad;
    out.fwdX = std::cos(rad);
    out.fwdY = std::sin(rad);
    out.rightX = -out.fwdY;
    out.rightY = out.fwdX;
    out.speedCmS = std::sqrt(out.vel.x * out.vel.x + out.vel.y * out.vel.y);
    out.fwdSpeedCmS = out.vel.x * out.fwdX + out.vel.y * out.fwdY;
    out.latSpeedCmS = out.vel.x * out.rightX + out.vel.y * out.rightY;
    out.valid = true;
    return true;
}

bool UEBridge::ReadVehicleInputs(uintptr_t vehicle, VehicleInputSnapshot& out) const {
    if (!vehicle || !m_off.coreReady) return false;
    out.throttle = mt::get<float>(vehicle + m_off.vehicle_Throttle, 0.0f);
    out.brake = mt::get<float>(vehicle + m_off.vehicle_Brake, 0.0f);
    out.steer = mt::get<float>(vehicle + m_off.vehicle_Steer, 0.0f);
    out.handBrake = mt::get<float>(vehicle + m_off.vehicle_HandBrake, 0.0f);
    if (m_off.vehicle_Clutch >= 0) out.clutch = mt::get<float>(vehicle + m_off.vehicle_Clutch, 0.0f);
    if (m_off.vehicle_CurrentRoad >= 0) {
        out.onRoad = (mt::get<uintptr_t>(vehicle + m_off.vehicle_CurrentRoad, 0) != 0);
    }
    return true;
}

bool UEBridge::ReadVehicleTelemetry(uintptr_t vehicle, uintptr_t ctrl, VehicleTelemetry& out) const {
    if (!vehicle || !m_off.coreReady) return false;
    if (!ReadActorPose(vehicle, out.pose)) return false;

    out.curThrottle = mt::get<float>(vehicle + m_off.vehicle_Throttle, 0.0f);
    out.curBrake = mt::get<float>(vehicle + m_off.vehicle_Brake, 0.0f);
    out.curSteer = mt::get<float>(vehicle + m_off.vehicle_Steer, 0.0f);
    out.curHandBrake = mt::get<float>(vehicle + m_off.vehicle_HandBrake, 0.0f);
    uintptr_t curRoadActor = (m_off.vehicle_CurrentRoad >= 0)
                                 ? mt::get<uintptr_t>(vehicle + m_off.vehicle_CurrentRoad, 0)
                                 : 0;
    bool vehicleOnRoad = (curRoadActor != 0);
    if (m_off.vehicle_WaterBodies >= 0) {
        out.waterBodiesCount = mt::get<int32_t>(vehicle + m_off.vehicle_WaterBodies + 0x08, 0);
    }
    auto& g = RoadGraph::Get();
    out.isOnBridge = (!vehicleOnRoad && out.waterBodiesCount == 0 && g.IsLoaded() && g.IsOnRoadDeck(out.pose.pos));
    out.onRoad = vehicleOnRoad || out.isOnBridge;
    if (curRoadActor && g.IsLoaded()) {
        out.roadId = g.FindRoadIdByActor(curRoadActor);
    }
    if (out.roadId == 0 && g.IsLoaded()) {
        int32_t nearNode = g.FindNearestNode(out.pose.pos, 3500.0f);
        out.roadId = (nearNode >= 0) ? g.Node(nearNode).roadId : 0;
    }

    if (m_off.vehicle_TransComp >= 0 && m_off.trans_CurrentGear >= 0) {
        uintptr_t trans = mt::get<uintptr_t>(vehicle + m_off.vehicle_TransComp, 0);
        if (trans) {
            out.gear = mt::get<int32_t>(trans + m_off.trans_CurrentGear, 2);
            // Compute exact Neutral gear index (same logic as UMHTransmissionComponent::GetNeutralGearIndex @ 0x145D98E40):
            // count leading negative gear ratios in TransmissionProperty.Gears (+0x08, stride 0x18)
            int32_t neutral = 1;
            if (m_off.trans_Prop >= 0) {
                uintptr_t gearsBase = trans + m_off.trans_Prop + 0x08;
                uintptr_t gearsData = mt::get<uintptr_t>(gearsBase, 0);
                int32_t gearsNum = mt::get<int32_t>(gearsBase + 0x08, 0);
                if (gearsData && gearsNum > 0 && gearsNum <= 32) {
                    int32_t revCount = 0;
                    for (int32_t gi = 0; gi < gearsNum; ++gi) {
                        float ratio = mt::get<float>(gearsData + (uintptr_t)gi * 0x18, 0.0f);
                        if (ratio < 0.0f) ++revCount;
                        else break;
                    }
                    if (revCount >= 1) neutral = revCount;
                }
            }
            out.neutralGear = neutral;
        }
    }

    if (m_off.vehicle_EngineComp >= 0 && m_off.engine_HotState >= 0) {
        uintptr_t eng = mt::get<uintptr_t>(vehicle + m_off.vehicle_EngineComp, 0);
        if (eng) {
            // FMTEngineHotState: +0x00 bStarterOn, +0x01 bIgnitionOn, +0x08 CurrentRPM
            out.starterOn = (mt::get<uint8_t>(eng + m_off.engine_HotState + 0x00, 0) != 0);
            out.ignitionOn = (mt::get<uint8_t>(eng + m_off.engine_HotState + 0x01, 1) != 0);
            out.rpm = mt::get<float>(eng + m_off.engine_HotState + 0x08, 1000.0f);
        }
    }

    if (ctrl && m_off.cPoliceAIController && mt::api->is_a(mt::classOf(ctrl), m_off.cPoliceAIController)) {
        if (m_off.policeCtrl_ChaseTarget >= 0) {
            out.chaseTarget = mt::get<uintptr_t>(ctrl + m_off.policeCtrl_ChaseTarget, 0);
        }
        if (m_off.policeCtrl_LastSuspect >= 0) {
            out.lastSuspect = mt::get<uintptr_t>(ctrl + m_off.policeCtrl_LastSuspect, 0);
        }
    }
    return true;
}

bool UEBridge::WriteVehicleInputs(uintptr_t vehicle, float throttle, float brake, float steer, float handBrake, float clutch) const {
    if (!vehicle || !m_off.coreReady) return false;
    float t = (std::max)(0.0f, (std::min)(1.0f, throttle));
    float b = (std::max)(0.0f, (std::min)(1.0f, brake));
    float s = (std::max)(-1.0f, (std::min)(1.0f, steer));
    float hb = (std::max)(0.0f, (std::min)(1.0f, handBrake));
    float cl = (std::max)(0.0f, (std::min)(1.0f, clutch));
    bool ok = true;
    ok = mt::wr(vehicle + m_off.vehicle_Throttle, &t, sizeof(float)) && ok;
    ok = mt::wr(vehicle + m_off.vehicle_Brake, &b, sizeof(float)) && ok;
    ok = mt::wr(vehicle + m_off.vehicle_Steer, &s, sizeof(float)) && ok;
    ok = mt::wr(vehicle + m_off.vehicle_HandBrake, &hb, sizeof(float)) && ok;
    if (m_off.vehicle_Clutch >= 0) {
        mt::wr(vehicle + m_off.vehicle_Clutch, &cl, sizeof(float));
    }
    return ok;
}

int UEBridge::CollectSuspectIgnoreActors(uintptr_t playerPawn, uintptr_t* outActors, int maxActors) const {
    if (!playerPawn || !outActors || maxActors <= 0 || !m_off.coreReady || !m_off.cActor) return 0;
    const int cap = (maxActors < 12) ? maxActors : 12;
    int count = 0;

    std::array<uintptr_t, 12> vehQueue{};
    int qHead = 0;
    int qTail = 0;

    auto addActor = [&](uintptr_t a) -> bool {
        if (!a || count >= cap) return false;
        uintptr_t cls = mt::classOf(a);
        if (!cls || !mt::api->is_a(cls, m_off.cActor)) return false;
        if (IsActorBeingDestroyed(a)) {
            return false;
        }
        for (int i = 0; i < count; ++i) {
            if (outActors[i] == a) return true;
        }
        outActors[count++] = a;
        return true;
    };

    auto enqueueVehicle = [&](uintptr_t v) {
        if (!addActor(v)) return;
        if (!m_off.cVehicle) return;
        uintptr_t cls = mt::classOf(v);
        if (!cls || !mt::api->is_a(cls, m_off.cVehicle)) return;
        for (int i = 0; i < qTail; ++i) {
            if (vehQueue[(size_t)i] == v) return;
        }
        if (qTail < 12) {
            vehQueue[(size_t)qTail++] = v;
        }
    };

    auto collectCargoSpace = [&](uintptr_t cs) {
        if (!cs || count >= cap) return;
        uintptr_t csCls = mt::classOf(cs);
        if (!csCls || (m_off.cCargoSpaceComp && !mt::api->is_a(csCls, m_off.cCargoSpaceComp))) return;

        if (m_off.cargoSpace_NetCargos >= 0) {
            uintptr_t cData = mt::get<uintptr_t>(cs + m_off.cargoSpace_NetCargos + 0x00, 0);
            int32_t cNum = mt::get<int32_t>(cs + m_off.cargoSpace_NetCargos + 0x08, 0);
            if (cData && cNum > 0 && cNum <= 32) {
                for (int32_t i = 0; i < cNum && count < cap; ++i) {
                    uintptr_t cargo = mt::get<uintptr_t>(cData + (uintptr_t)i * sizeof(uintptr_t), 0);
                    if (cargo) addActor(cargo);
                }
            }
        }
        if (m_off.cargoSpace_NetCarryingVehicles >= 0) {
            uintptr_t vData = mt::get<uintptr_t>(cs + m_off.cargoSpace_NetCarryingVehicles + 0x00, 0);
            int32_t vNum = mt::get<int32_t>(cs + m_off.cargoSpace_NetCarryingVehicles + 0x08, 0);
            if (vData && vNum > 0 && vNum <= 32) {
                for (int32_t i = 0; i < vNum && count < cap; ++i) {
                    uintptr_t cv = mt::get<uintptr_t>(vData + (uintptr_t)i * sizeof(uintptr_t), 0);
                    if (cv) enqueueVehicle(cv);
                }
            }
        }
    };

    enqueueVehicle(playerPawn);

    while (qHead < qTail && count < cap) {
        uintptr_t v = vehQueue[(size_t)qHead++];

        if (m_off.vehicle_NetTractor >= 0) {
            uintptr_t tractor = mt::get<uintptr_t>(v + m_off.vehicle_NetTractor, 0);
            if (tractor) enqueueVehicle(tractor);
        }

        if (m_off.vehicle_NetHooks >= 0 && m_off.hook_Stride > 0) {
            uintptr_t hData = mt::get<uintptr_t>(v + m_off.vehicle_NetHooks + 0x00, 0);
            int32_t hNum = mt::get<int32_t>(v + m_off.vehicle_NetHooks + 0x08, 0);
            if (hData && hNum > 0 && hNum <= 16) {
                for (int32_t i = 0; i < hNum && count < cap; ++i) {
                    uintptr_t elem = hData + (uintptr_t)i * (uintptr_t)m_off.hook_Stride;
                    if (m_off.hook_Tractor >= 0) {
                        uintptr_t tr = mt::get<uintptr_t>(elem + m_off.hook_Tractor, 0);
                        if (tr) enqueueVehicle(tr);
                    }
                    if (m_off.hook_Trailer >= 0) {
                        uintptr_t tl = mt::get<uintptr_t>(elem + m_off.hook_Trailer, 0);
                        if (tl) enqueueVehicle(tl);
                    }
                }
            }
        }

        if (m_off.vehicle_TowingComp >= 0 && m_off.towing_Strap >= 0 && m_off.strap_TowedVehicle >= 0) {
            uintptr_t towComp = mt::get<uintptr_t>(v + m_off.vehicle_TowingComp, 0);
            if (towComp) {
                uintptr_t tcCls = mt::classOf(towComp);
                if (tcCls && (!m_off.cTowingComp || mt::api->is_a(tcCls, m_off.cTowingComp))) {
                    uintptr_t strap = mt::get<uintptr_t>(towComp + m_off.towing_Strap, 0);
                    if (strap) {
                        uintptr_t stCls = mt::classOf(strap);
                        if (stCls && (!m_off.cStrapComp || mt::api->is_a(stCls, m_off.cStrapComp))) {
                            uintptr_t towed = mt::get<uintptr_t>(strap + m_off.strap_TowedVehicle, 0);
                            if (towed) enqueueVehicle(towed);
                        }
                    }
                }
            }
        }

        if (m_off.vehicle_CargoSpaces >= 0) {
            uintptr_t csData = mt::get<uintptr_t>(v + m_off.vehicle_CargoSpaces + 0x00, 0);
            int32_t csNum = mt::get<int32_t>(v + m_off.vehicle_CargoSpaces + 0x08, 0);
            if (csData && csNum > 0 && csNum <= 16) {
                for (int32_t i = 0; i < csNum && count < cap; ++i) {
                    uintptr_t cs = mt::get<uintptr_t>(csData + (uintptr_t)i * sizeof(uintptr_t), 0);
                    if (cs) collectCargoSpace(cs);
                }
            }
        }

        if (m_off.vehicle_CarCarrierSpace >= 0) {
            uintptr_t carrierCs = mt::get<uintptr_t>(v + m_off.vehicle_CarCarrierSpace, 0);
            if (carrierCs) collectCargoSpace(carrierCs);
        }
    }

    return count;
}

int UEBridge::CollectNearbyTrafficVehicles(Vec3 refPos, float maxRadiusCm,
                                           const uintptr_t* excludeActors, int excludeCount,
                                           NearbyVehicleSample* outSamples, int maxSamples) const {
    if (!outSamples || maxSamples <= 0 || !m_off.coreReady || !m_off.cVehicle ||
        m_off.gs_Vehicles < 0 || m_off.actor_RootComp < 0 || m_off.scene_RelLoc < 0) {
        return 0;
    }
    uintptr_t gs = m_gameState.load(std::memory_order_relaxed);
    if (!gs) return 0;

    uintptr_t vData = mt::get<uintptr_t>(gs + m_off.gs_Vehicles + 0x00, 0);
    int32_t vNum = mt::get<int32_t>(gs + m_off.gs_Vehicles + 0x08, 0);
    if (!vData || vNum <= 0 || vNum > 512) return 0;

    const int cap = (maxSamples < 64) ? maxSamples : 64;
    const float maxR2 = (maxRadiusCm > 0.0f) ? (maxRadiusCm * maxRadiusCm) : 0.0f;

    struct Cand {
        uintptr_t actor = 0;
        float dist2 = 0.0f;
    };
    std::array<Cand, 64> cands{};
    int candCount = 0;
    int worstIdx = 0;

    auto considerCand = [&](uintptr_t v) {
        if (!v) return;
        if (excludeActors && excludeCount > 0) {
            for (int e = 0; e < excludeCount; ++e) {
                if (excludeActors[e] == v) return;
            }
        }
        for (int k = 0; k < candCount; ++k) {
            if (cands[(size_t)k].actor == v) return;
        }

        uintptr_t cls = mt::classOf(v);
        if (!cls || !mt::api->is_a(cls, m_off.cVehicle)) return;
        if (IsActorBeingDestroyed(v)) return;
        if (IsActivePoliceAI(v)) return;

        uintptr_t root = mt::get<uintptr_t>(v + m_off.actor_RootComp, 0);
        if (!root) return;
        double loc[3]{};
        if (!mt::rd(root + m_off.scene_RelLoc, loc, sizeof(loc))) return;

        float dx = (float)loc[0] - refPos.x;
        float dy = (float)loc[1] - refPos.y;
        float dz = (float)loc[2] - refPos.z;
        if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) return;

        float d2 = dx * dx + dy * dy + dz * dz;
        if (d2 > maxR2) return;

        if (candCount < cap) {
            cands[(size_t)candCount] = Cand{ v, d2 };
            if (candCount == 0 || d2 > cands[(size_t)worstIdx].dist2) {
                worstIdx = candCount;
            }
            ++candCount;
        } else if (d2 < cands[(size_t)worstIdx].dist2) {
            cands[(size_t)worstIdx] = Cand{ v, d2 };
            worstIdx = 0;
            for (int k = 1; k < candCount; ++k) {
                if (cands[(size_t)k].dist2 > cands[(size_t)worstIdx].dist2) {
                    worstIdx = k;
                }
            }
        }
    };

    // Pass 1: GameState::Vehicles
    for (int32_t i = 0; i < vNum; ++i) {
        uintptr_t v = mt::get<uintptr_t>(vData + (uintptr_t)i * sizeof(uintptr_t), 0);
        considerCand(v);
    }

    // Pass 1b: Merge active civilian vehicles tracked by DrivingHook
    {
        uintptr_t hookCivs[128]{};
        int hCnt = DrivingHook::Get().CopyActiveCivVehicles(hookCivs, 128, GetTickCount64());
        for (int i = 0; i < hCnt; ++i) {
            considerCand(hookCivs[i]);
        }
    }

    if (candCount <= 0) return 0;
    std::sort(cands.begin(), cands.begin() + candCount,
              [](const Cand& a, const Cand& b) { return a.dist2 < b.dist2; });

    // Pass 2: ReadActorPose only on the <= maxSamples kept candidates
    int written = 0;
    for (int i = 0; i < candCount; ++i) {
        ActorPose pose{};
        if (!ReadActorPose(cands[(size_t)i].actor, pose)) continue;
        NearbyVehicleSample s{};
        s.actor = cands[(size_t)i].actor;
        s.pos = pose.pos;
        s.vel = pose.vel;
        s.fwdX = pose.fwdX;
        s.fwdY = pose.fwdY;
        s.halfWidthCm = 115.0f;
        s.halfLengthCm = 240.0f;
        outSamples[written++] = s;
    }
    return written;
}

uintptr_t UEBridge::BreakHitResultActor(const void* hitResultPtr) const {
    if (!hitResultPtr || !m_off.fnBreakHitResult || !m_off.breakHitCDO ||
        m_off.offBHR_Hit < 0 || m_off.offBHR_HitActor < 0) {
        return 0;
    }
    const int hitSize = (m_off.hitResult_Size >= 0x80 && m_off.hitResult_Size <= 0x180)
                            ? m_off.hitResult_Size
                            : 0x100;
    alignas(16) unsigned char parms[0x240] = {};
    if (m_off.offBHR_Hit + hitSize > (int)sizeof(parms) ||
        m_off.offBHR_HitActor + (int)sizeof(uintptr_t) > (int)sizeof(parms)) {
        return 0;
    }
    std::memcpy(parms + m_off.offBHR_Hit, hitResultPtr, (size_t)hitSize);
    mt::api->process_event(m_off.breakHitCDO, m_off.fnBreakHitResult, parms);
    uintptr_t hitActor = 0;
    std::memcpy(&hitActor, parms + m_off.offBHR_HitActor, sizeof(uintptr_t));
    if (hitActor && (!m_off.cActor || !mt::classOf(hitActor) || !mt::api->is_a(mt::classOf(hitActor), m_off.cActor))) {
        return 0;
    }
    return hitActor;
}

void UEBridge::ResolveVehicleCapability(uintptr_t vehicle, VehicleCapabilityProfile& out) const {
    out = VehicleCapabilityProfile{};
    if (!vehicle || !m_off.coreReady) return;

    uintptr_t cls = mt::classOf(vehicle);
    std::string clsName = cls ? mt::objName(cls) : std::string();

    int diffCount = 1;
    if (m_off.vehicle_Differentials >= 0) {
        int32_t dn = mt::get<int32_t>(vehicle + m_off.vehicle_Differentials + 0x08, 1);
        if (dn >= 1 && dn <= 8) diffCount = dn;
    }

    float offroadFriction = 0.5f;
    if (m_off.vehicle_Wheels >= 0 && m_off.wheel_TirePhysicsData >= 0 &&
        m_off.tireAsset_Params >= 0 && m_off.tireParams_OffroadFriction >= 0) {
        uintptr_t wData = mt::get<uintptr_t>(vehicle + m_off.vehicle_Wheels + 0x00, 0);
        int32_t wNum = mt::get<int32_t>(vehicle + m_off.vehicle_Wheels + 0x08, 0);
        if (wData && wNum > 0 && wNum <= 24) {
            uintptr_t w0 = mt::get<uintptr_t>(wData, 0);
            if (w0) {
                uintptr_t tireAsset = mt::get<uintptr_t>(w0 + m_off.wheel_TirePhysicsData, 0);
                if (tireAsset) {
                    float f = mt::get<float>(tireAsset + m_off.tireAsset_Params + m_off.tireParams_OffroadFriction, 0.5f);
                    if (std::isfinite(f) && f > 0.0f && f <= 5.0f) {
                        offroadFriction = f;
                    }
                }
            }
        }
    }

    out = ClassifyVehicleCapability(clsName.c_str(), diffCount, offroadFriction);

    if (m_off.vehicle_OptimalSlip >= 0) {
        float optSlip = mt::get<float>(vehicle + m_off.vehicle_OptimalSlip, out.optimalSlipDeg);
        if (std::isfinite(optSlip) && optSlip >= 1.0f && optSlip <= 45.0f) {
            out.optimalSlipDeg = (std::max)(5.0f, (std::min)(14.0f, optSlip));
        }
    }
    if (m_off.vehicle_MaxSteer >= 0) {
        float maxStr = mt::get<float>(vehicle + m_off.vehicle_MaxSteer, out.maxSteerAngleDeg);
        if (std::isfinite(maxStr) && maxStr >= 5.0f && maxStr <= 80.0f) {
            out.maxSteerAngleDeg = (std::max)(22.0f, (std::min)(50.0f, maxStr));
        }
    }

    bool gotWheelbase = false;
    if (m_off.vehicle_WheelAxles >= 0 && m_off.axle_Stride > 0 && m_off.axle_LocationX >= 0) {
        uintptr_t aData = mt::get<uintptr_t>(vehicle + m_off.vehicle_WheelAxles + 0x00, 0);
        int32_t aNum = mt::get<int32_t>(vehicle + m_off.vehicle_WheelAxles + 0x08, 0);
        if (aData && aNum >= 2 && aNum <= 12) {
            float minX = 1e9f, maxX = -1e9f;
            int validCnt = 0;
            for (int32_t i = 0; i < aNum; ++i) {
                float lx = mt::get<float>(aData + (uintptr_t)i * (uintptr_t)m_off.axle_Stride + (uintptr_t)m_off.axle_LocationX, 0.0f);
                if (std::isfinite(lx)) {
                    if (lx < minX) minX = lx;
                    if (lx > maxX) maxX = lx;
                    ++validCnt;
                }
            }
            if (validCnt >= 2 && (maxX - minX) >= 100.0f) {
                out.wheelbaseCm = (std::max)(190.0f, (std::min)(420.0f, maxX - minX));
                gotWheelbase = true;
            }
        }
    }
    if (!gotWheelbase && m_off.vehicle_Wheels >= 0 && m_off.scene_RelLoc >= 0) {
        uintptr_t wData = mt::get<uintptr_t>(vehicle + m_off.vehicle_Wheels + 0x00, 0);
        int32_t wNum = mt::get<int32_t>(vehicle + m_off.vehicle_Wheels + 0x08, 0);
        if (wData && wNum >= 2 && wNum <= 24) {
            float minX = 1e9f, maxX = -1e9f;
            int validCnt = 0;
            for (int32_t i = 0; i < wNum; ++i) {
                uintptr_t w = mt::get<uintptr_t>(wData + (uintptr_t)i * sizeof(uintptr_t), 0);
                if (!w) continue;
                double wx = 0.0;
                if (mt::rd(w + m_off.scene_RelLoc, &wx, sizeof(double)) && std::isfinite(wx)) {
                    float fx = (float)wx;
                    if (fx < minX) minX = fx;
                    if (fx > maxX) maxX = fx;
                    ++validCnt;
                }
            }
            if (validCnt >= 2 && (maxX - minX) >= 100.0f) {
                out.wheelbaseCm = (std::max)(190.0f, (std::min)(420.0f, maxX - minX));
            }
        }
    }
}

bool UEBridge::ClearParkingBrake(uintptr_t vehicle) const {
    if (!vehicle || m_off.vehicle_HandBrake < 0) return false;
    float zero = 0.0f;
    return mt::wr(vehicle + m_off.vehicle_HandBrake, &zero, sizeof(float));
}

void UEBridge::SetTransmissionGear(uintptr_t vehicle, int32_t targetGear, bool force) const {
    if (!vehicle || !m_off.nativeSetGearAddr || m_off.vehicle_TransComp < 0) return;
    uintptr_t trans = mt::get<uintptr_t>(vehicle + m_off.vehicle_TransComp, 0);
    if (!trans) return;
    using SetGearFn = void(__fastcall*)(uintptr_t transComp, int32_t gear, uint8_t bForce);
    auto fn = reinterpret_cast<SetGearFn>(m_off.nativeSetGearAddr);
    fn(trans, targetGear, force ? 1 : 0);
}

float UEBridge::ReadVehicleMaxRPM(uintptr_t vehicle) const {
    float maxRpm = 6500.0f;
    if (!vehicle || m_off.vehicle_EngineComp < 0 || m_off.engine_EngineData < 0 || m_off.engineData_MaxRPM < 0) {
        return maxRpm;
    }
    uintptr_t eng = mt::get<uintptr_t>(vehicle + m_off.vehicle_EngineComp, 0);
    if (!eng) return maxRpm;
    uintptr_t engData = mt::get<uintptr_t>(eng + m_off.engine_EngineData, 0);
    if (!engData) return maxRpm;
    float r = mt::get<float>(engData + m_off.engineData_MaxRPM, 6500.0f);
    if (std::isfinite(r) && r >= 3500.0f && r <= 12000.0f) {
        maxRpm = r;
    }
    return maxRpm;
}

void UEBridge::SetPursuitSportShift(uintptr_t vehicle, bool active) const {
    if (!vehicle || !m_off.coreReady || m_off.vehicle_TransComp < 0 || m_off.trans_Prop < 0) return;
    if (m_off.transProp_AutoShiftGas < 0 && m_off.transProp_AutoShiftDiesel < 0) return;
    uintptr_t trans = mt::get<uintptr_t>(vehicle + m_off.vehicle_TransComp, 0);
    if (!trans) return;
    float maxRpm = ReadVehicleMaxRPM(vehicle);
    // Raise per-instance comfort auto-shift RPM to ~82% MaxRPM during pursuit; restore ~42% on patrol.
    float targetGas = active ? (std::max)(4400.0f, (std::min)(8200.0f, maxRpm * 0.82f))
                             : (std::max)(2200.0f, (std::min)(3600.0f, maxRpm * 0.42f));
    float targetDiesel = active ? (std::max)(3400.0f, (std::min)(5200.0f, maxRpm * 0.80f))
                                : (std::max)(1800.0f, (std::min)(2800.0f, maxRpm * 0.42f));
    uintptr_t propBase = trans + m_off.trans_Prop;
    if (m_off.transProp_AutoShiftGas >= 0) {
        float cur = mt::get<float>(propBase + m_off.transProp_AutoShiftGas, 0.0f);
        if (std::fabs(cur - targetGas) > 100.0f) {
            mt::wr(propBase + m_off.transProp_AutoShiftGas, &targetGas, sizeof(float));
        }
    }
    if (m_off.transProp_AutoShiftDiesel >= 0) {
        float cur = mt::get<float>(propBase + m_off.transProp_AutoShiftDiesel, 0.0f);
        if (std::fabs(cur - targetDiesel) > 100.0f) {
            mt::wr(propBase + m_off.transProp_AutoShiftDiesel, &targetDiesel, sizeof(float));
        }
    }
}

void UEBridge::SetEngineStarter(uintptr_t vehicle, bool on) const {
    if (!vehicle || !m_off.fnSetStarterOn || m_off.offStarter_bOn < 0 || m_off.vehicle_EngineComp < 0) return;
    uintptr_t eng = mt::get<uintptr_t>(vehicle + m_off.vehicle_EngineComp, 0);
    if (!eng) return;
    unsigned char parms[0x10] = {};
    parms[m_off.offStarter_bOn] = on ? 1 : 0;
    mt::api->process_event(eng, m_off.fnSetStarterOn, parms);
}

void UEBridge::SetSirenState(uintptr_t vehicle, bool on) const {
    if (!vehicle || !m_off.coreReady) return;
    bool stateDirty = false;
    // NetLC_ColdState.ToggleFunctions (dynamically resolved offset)
    if (m_off.vehicle_ColdState >= 0) {
        if (m_off.coldState_ToggleFunctions >= 0) {
            uintptr_t toggleBase = vehicle + m_off.vehicle_ColdState + m_off.coldState_ToggleFunctions;
            uintptr_t arrData = mt::get<uintptr_t>(toggleBase, 0);
            int32_t arrNum = mt::get<int32_t>(toggleBase + 0x08, 0);
            if (arrData && arrNum > 1 && arrNum <= 32) {
                uint8_t val = on ? 1 : 0;
                uint8_t cur = mt::get<uint8_t>(arrData + 1, 0);
                if (cur != val) {
                    mt::wr(arrData + 1, &val, 1);
                    stateDirty = true;
                }
            }
        }
        if (on && m_off.coldState_SirenIndex >= 0) {
            int32_t sIdx = mt::get<int32_t>(vehicle + m_off.vehicle_ColdState + m_off.coldState_SirenIndex, 0);
            if (sIdx < 0) {
                int32_t zero = 0;
                mt::wr(vehicle + m_off.vehicle_ColdState + m_off.coldState_SirenIndex, &zero, sizeof(int32_t));
                stateDirty = true;
            }
        }
    }

    if (stateDirty && m_off.fnOnRepColdState) {
        unsigned char empty[8] = {};
        mt::api->process_event(vehicle, m_off.fnOnRepColdState, empty);
    }

    if (m_off.vehicle_SirenAudio >= 0) {
        uintptr_t sirenAc = mt::get<uintptr_t>(vehicle + m_off.vehicle_SirenAudio, 0);
        if (sirenAc) {
            if (on) {
                bool isPlaying = false;
                if (m_off.fnAudioIsPlaying && m_off.offAudioPlaying_Ret >= 0) {
                    unsigned char p[0x10] = {};
                    mt::api->process_event(sirenAc, m_off.fnAudioIsPlaying, p);
                    isPlaying = (p[m_off.offAudioPlaying_Ret] != 0);
                }
                if (!isPlaying) {
                    uintptr_t snd = 0;
                    if (m_off.vehicle_ActiveSirenSound >= 0) {
                        snd = mt::get<uintptr_t>(vehicle + m_off.vehicle_ActiveSirenSound, 0);
                    }
                    if (!snd && m_off.vehicle_SirenSounds >= 0) {
                        uintptr_t sData = mt::get<uintptr_t>(vehicle + m_off.vehicle_SirenSounds + 0x00, 0);
                        int32_t sNum = mt::get<int32_t>(vehicle + m_off.vehicle_SirenSounds + 0x08, 0);
                        if (sData && sNum > 0 && sNum <= 32) {
                            snd = mt::get<uintptr_t>(sData, 0);
                        }
                    }
                    if (snd && !m_cachedPoliceSirenSound) {
                        m_cachedPoliceSirenSound = snd;
                    }
                    if (!snd && !m_cachedPoliceSirenSound) {
                        uintptr_t cdoPol = mt::api->find_object("Muhan_Police_C", "Default__Muhan_Police_C", "/Game/Cars/Models/Muhan/Muhan_Police");
                        if (!cdoPol) cdoPol = mt::api->find_object("Police_C", "Default__Police_C", "/Game/Cars/Models/Police/Police");
                        if (cdoPol) {
                            if (m_off.vehicle_ActiveSirenSound >= 0) {
                                m_cachedPoliceSirenSound = mt::get<uintptr_t>(cdoPol + m_off.vehicle_ActiveSirenSound, 0);
                            }
                            if (!m_cachedPoliceSirenSound && m_off.vehicle_SirenSounds >= 0) {
                                uintptr_t sData = mt::get<uintptr_t>(cdoPol + m_off.vehicle_SirenSounds + 0x00, 0);
                                int32_t sNum = mt::get<int32_t>(cdoPol + m_off.vehicle_SirenSounds + 0x08, 0);
                                if (sData && sNum > 0 && sNum <= 32) {
                                    m_cachedPoliceSirenSound = mt::get<uintptr_t>(sData, 0);
                                }
                            }
                        }
                    }
                    if (!snd) snd = m_cachedPoliceSirenSound;
                    if (snd && m_off.fnAudioSetSound && m_off.offAudioSet_Sound >= 0) {
                        unsigned char sp[0x10] = {};
                        std::memcpy(sp + m_off.offAudioSet_Sound, &snd, sizeof(uintptr_t));
                        mt::api->process_event(sirenAc, m_off.fnAudioSetSound, sp);
                    }
                    if (m_off.fnAudioPlay) {
                        unsigned char pp[0x10] = {};
                        mt::api->process_event(sirenAc, m_off.fnAudioPlay, pp);
                    }
                }
            } else if (m_off.fnAudioStop) {
                unsigned char empty[8] = {};
                mt::api->process_event(sirenAc, m_off.fnAudioStop, empty);
            }
        }
    }
}

bool UEBridge::IsActivePoliceAI(uintptr_t actor) const {
    if (!actor || !m_off.coreReady || !m_off.cVehicle) return false;
    uintptr_t cls = mt::classOf(actor);
    if (!cls || !mt::api->is_a(cls, m_off.cVehicle)) return false;

    ClassificationInput in{};
    in.hasVehicle = true;
    uintptr_t ctrl = (m_off.pawn_Controller >= 0) ? mt::get<uintptr_t>(actor + m_off.pawn_Controller, 0) : 0;
    if (ctrl) {
        uintptr_t ctrlCls = mt::classOf(ctrl);
        if (ctrlCls) {
            if (m_off.cPlayerController && mt::api->is_a(ctrlCls, m_off.cPlayerController))
                in.isPlayerController = true;
            else if (m_off.cPoliceAIController && mt::api->is_a(ctrlCls, m_off.cPoliceAIController))
                in.isPoliceAIController = true;
            else if (m_off.cVehicleAIController && mt::api->is_a(ctrlCls, m_off.cVehicleAIController))
                in.isVehicleAIController = true;
        }
    }
    if (m_off.vehicle_MovementOwnerPC >= 0) {
        uintptr_t movPC = mt::get<uintptr_t>(actor + m_off.vehicle_MovementOwnerPC, 0);
        if (movPC && m_off.cPlayerController && mt::api->is_a(mt::classOf(movPC), m_off.cPlayerController)) {
            return false;
        }
    }
    if (m_off.vehicle_PoliceComp >= 0) {
        in.hasPoliceComponent = (mt::get<uintptr_t>(actor + m_off.vehicle_PoliceComp, 0) != 0);
    }
    if (!in.isPlayerController && PursuitDirector::Get().IsTrackedRhino(actor)) {
        in.isPoliceAIController = true;
    }
    return ClassifyVehicleFlags(in) == VehicleCategory::PoliceAI;
}

void UEBridge::EnforcePoliceDamageImmunity(uintptr_t vehicle, bool fullSweep) {
    if (!vehicle || !m_off.coreReady) return;
    if (!IsActivePoliceAI(vehicle)) return;

    // Register in fixed-size immune tracker
    bool tracked = false;
    size_t emptyIdx = kMaxImmuneVehicles;
    for (size_t i = 0; i < kMaxImmuneVehicles; ++i) {
        if (m_immuneVehicles[i] == vehicle) { tracked = true; break; }
        if (m_immuneVehicles[i] == 0 && emptyIdx == kMaxImmuneVehicles) emptyIdx = i;
    }
    if (!tracked && emptyIdx < kMaxImmuneVehicles) {
        m_immuneVehicles[emptyIdx] = vehicle;
    }

    if (m_off.actor_bCanBeDamaged >= 0) {
        uint8_t b = mt::get<uint8_t>(vehicle + m_off.actor_bCanBeDamaged, 0);
        if ((b & m_off.bCanBeDamagedMask) != 0) {
            b &= (uint8_t)~m_off.bCanBeDamagedMask;
            mt::wr(vehicle + m_off.actor_bCanBeDamaged, &b, 1);
        }
    }

    bool flagsDirty = false;
    bool drivableDirty = false;
    bool stateDirty = false;

    if (m_off.vehicle_NetVehicleFlags >= 0) {
        uint32_t vf = mt::get<uint32_t>(vehicle + m_off.vehicle_NetVehicleFlags, 0);
        if ((vf & 32u) != 0) { // NVF_OnFire = 32
            vf &= ~32u;
            mt::wr(vehicle + m_off.vehicle_NetVehicleFlags, &vf, sizeof(uint32_t));
            flagsDirty = true;
        }
    }
    if (m_off.vehicle_bDrivable >= 0) {
        uint8_t dr = mt::get<uint8_t>(vehicle + m_off.vehicle_bDrivable, 1);
        if (!dr) {
            uint8_t one = 1;
            mt::wr(vehicle + m_off.vehicle_bDrivable, &one, 1);
            drivableDirty = true;
        }
    }
    if (m_off.vehicle_bEngineFrontDamage >= 0) {
        uint8_t v = mt::get<uint8_t>(vehicle + m_off.vehicle_bEngineFrontDamage, 0);
        if (v) { uint8_t z = 0; mt::wr(vehicle + m_off.vehicle_bEngineFrontDamage, &z, 1); }
    }
    if (m_off.vehicle_bRadiatorFrontDamage >= 0) {
        uint8_t v = mt::get<uint8_t>(vehicle + m_off.vehicle_bRadiatorFrontDamage, 0);
        if (v) { uint8_t z = 0; mt::wr(vehicle + m_off.vehicle_bRadiatorFrontDamage, &z, 1); }
    }
    if (m_off.vehicle_VehicleState >= 0 && m_off.vehicleState_Condition >= 0) {
        uintptr_t condAddr = vehicle + m_off.vehicle_VehicleState + m_off.vehicleState_Condition;
        float cond = mt::get<float>(condAddr, m_off.vehicleStateHealthy);
        if (cond < m_off.vehicleStateHealthy - 0.01f) {
            mt::wr(condAddr, &m_off.vehicleStateHealthy, sizeof(float));
            stateDirty = true;
        }
    }
    if (m_off.vehicle_NetEngineColdState >= 0) {
        if (m_off.engCold_bOverHeated >= 0) {
            uint8_t oh = mt::get<uint8_t>(vehicle + m_off.vehicle_NetEngineColdState + m_off.engCold_bOverHeated, 0);
            if (oh) { uint8_t z = 0; mt::wr(vehicle + m_off.vehicle_NetEngineColdState + m_off.engCold_bOverHeated, &z, 1); }
        }
        if (m_off.engCold_bDisabled >= 0) {
            uint8_t dis = mt::get<uint8_t>(vehicle + m_off.vehicle_NetEngineColdState + m_off.engCold_bDisabled, 0);
            if (dis) { uint8_t z = 0; mt::wr(vehicle + m_off.vehicle_NetEngineColdState + m_off.engCold_bDisabled, &z, 1); }
        }
    }
    if (m_off.vehicle_NetEngineHotState >= 0 && m_off.netEngHot_CoolantTemp >= 0) {
        uint8_t ct = mt::get<uint8_t>(vehicle + m_off.vehicle_NetEngineHotState + m_off.netEngHot_CoolantTemp, 85);
        if (ct > 90) { uint8_t safe = 85; mt::wr(vehicle + m_off.vehicle_NetEngineHotState + m_off.netEngHot_CoolantTemp, &safe, 1); }
    }
    if (m_off.vehicle_EngineWriterSnapshot >= 0 && m_off.engWriter_CoolantTemp >= 0) {
        float ct = mt::get<float>(vehicle + m_off.vehicle_EngineWriterSnapshot + m_off.engWriter_CoolantTemp, 85.0f);
        if (ct > 90.0f) { float safe = 85.0f; mt::wr(vehicle + m_off.vehicle_EngineWriterSnapshot + m_off.engWriter_CoolantTemp, &safe, sizeof(float)); }
    }

    uintptr_t eng = (m_off.vehicle_EngineComp >= 0) ? mt::get<uintptr_t>(vehicle + m_off.vehicle_EngineComp, 0) : 0;
    if (eng && m_off.engine_HotState >= 0 && m_off.engHot_CoolantTemp >= 0) {
        float ct = mt::get<float>(eng + m_off.engine_HotState + m_off.engHot_CoolantTemp, 85.0f);
        if (ct > 90.0f) { float safe = 85.0f; mt::wr(eng + m_off.engine_HotState + m_off.engHot_CoolantTemp, &safe, sizeof(float)); }
    }

    unsigned char empty[8] = {};
    if (flagsDirty && m_off.fnOnRepVehicleFlags) mt::api->process_event(vehicle, m_off.fnOnRepVehicleFlags, empty);
    if (drivableDirty && m_off.fnOnRepDrivable) mt::api->process_event(vehicle, m_off.fnOnRepDrivable, empty);
    if (stateDirty && m_off.fnOnRepVehicleState) mt::api->process_event(vehicle, m_off.fnOnRepVehicleState, empty);

    if (!fullSweep) return;

    bool partsDirty = false;
    if (m_off.vehicle_NetParts >= 0 && m_off.part_Damage >= 0 && m_off.part_Stride > 0) {
        uintptr_t pData = mt::get<uintptr_t>(vehicle + m_off.vehicle_NetParts + 0x00, 0);
        int32_t pNum = mt::get<int32_t>(vehicle + m_off.vehicle_NetParts + 0x08, 0);
        if (pData && pNum > 0 && pNum <= 256) {
            for (int32_t i = 0; i < pNum; ++i) {
                uintptr_t dmgAddr = pData + (uintptr_t)i * (uintptr_t)m_off.part_Stride + (uintptr_t)m_off.part_Damage;
                float d = mt::get<float>(dmgAddr, 0.0f);
                if (d > 0.0f) {
                    float zero = 0.0f;
                    mt::wr(dmgAddr, &zero, sizeof(float));
                    partsDirty = true;
                }
            }
        }
    }
    if (partsDirty && m_off.fnOnRepParts) {
        mt::api->process_event(vehicle, m_off.fnOnRepParts, empty);
    }

    if (m_off.vehicle_ColdState >= 0 && m_off.coldState_RemovedWheels >= 0) {
        uintptr_t rwAddr = vehicle + m_off.vehicle_ColdState + m_off.coldState_RemovedWheels;
        int32_t rwNum = mt::get<int32_t>(rwAddr + 0x08, 0);
        if (rwNum > 0) {
            int32_t zero = 0;
            mt::wr(rwAddr + 0x08, &zero, sizeof(int32_t));
            if (m_off.fnOnRepColdState) mt::api->process_event(vehicle, m_off.fnOnRepColdState, empty);
        }
    }

    auto deactivateFX = [&](uintptr_t fxComp) {
        if (!fxComp) return;
        if (m_off.fnFXDeactivate && m_off.cFXSystemComp && mt::api->is_a(mt::classOf(fxComp), m_off.cFXSystemComp)) {
            mt::api->process_event(fxComp, m_off.fnFXDeactivate, empty);
        } else if (m_off.fnCompSetActive && m_off.offCSA_NewActive >= 0) {
            unsigned char p[0x10] = {};
            p[m_off.offCSA_NewActive] = 0;
            if (m_off.offCSA_Reset >= 0) p[m_off.offCSA_Reset] = 1;
            mt::api->process_event(fxComp, m_off.fnCompSetActive, p);
        }
    };

    if (eng) {
        if (m_off.engine_CoolantRadiator >= 0 && m_off.radiator_CoolantWater >= 0) {
            uintptr_t cwAddr = eng + m_off.engine_CoolantRadiator + m_off.radiator_CoolantWater;
            float cw = mt::get<float>(cwAddr, 10.0f);
            if (cw < 8.0f) { float full = 12.0f; mt::wr(cwAddr, &full, sizeof(float)); }
        }
        if (m_off.engine_OverheatSmoke >= 0) {
            deactivateFX(mt::get<uintptr_t>(eng + m_off.engine_OverheatSmoke, 0));
        }
    }

    if (m_off.vehicle_Wheels >= 0 && m_off.wheel_BrakeSmoke >= 0) {
        uintptr_t wData = mt::get<uintptr_t>(vehicle + m_off.vehicle_Wheels + 0x00, 0);
        int32_t wNum = mt::get<int32_t>(vehicle + m_off.vehicle_Wheels + 0x08, 0);
        if (wData && wNum > 0 && wNum <= 24) {
            for (int32_t i = 0; i < wNum; ++i) {
                uintptr_t w = mt::get<uintptr_t>(wData + (uintptr_t)i * sizeof(uintptr_t), 0);
                if (w) deactivateFX(mt::get<uintptr_t>(w + m_off.wheel_BrakeSmoke, 0));
            }
        }
    }

    if (flagsDirty || drivableDirty || stateDirty || partsDirty) {
        TraceLogger::Get().Logf("DMG_CLEARED veh=%p flags=%d drivable=%d state=%d parts=%d",
                                (void*)vehicle, (int)flagsDirty, (int)drivableDirty, (int)stateDirty, (int)partsDirty);
#ifdef AI_DEV_STRESS_TESTER
        char ev[96];
        std::snprintf(ev, sizeof(ev), "veh=%p flags=%d drv=%d st=%d parts=%d",
                      (void*)vehicle, (int)flagsDirty, (int)drivableDirty, (int)stateDirty, (int)partsDirty);
        DrivingDebugger::Get().LogEvent("DMG_CLEARED", ev);
#endif
    }
}

void UEBridge::RestoreDamageOnPlayerVehicle(uintptr_t playerPawn) {
    if (!playerPawn || !m_off.coreReady || m_off.actor_bCanBeDamaged < 0) return;
    for (size_t i = 0; i < kMaxImmuneVehicles; ++i) {
        if (m_immuneVehicles[i] == playerPawn) {
            m_immuneVehicles[i] = 0;
            uint8_t b = mt::get<uint8_t>(playerPawn + m_off.actor_bCanBeDamaged, 0);
            if ((b & m_off.bCanBeDamagedMask) == 0) {
                b |= m_off.bCanBeDamagedMask;
                mt::wr(playerPawn + m_off.actor_bCanBeDamaged, &b, 1);
            }
            MT_LOG("UEBridge::RestoreDamageOnPlayerVehicle restored bCanBeDamaged for %p", (void*)playerPawn);
            return;
        }
    }
}

void UEBridge::SetPoliceSpeedingFlag(uintptr_t ctrl, bool speeding) const {
    if (!ctrl || m_off.vehCtrl_bIsSpeeding < 0) return;
    uint8_t want = speeding ? 1 : 0;
    uint8_t cur = mt::get<uint8_t>(ctrl + m_off.vehCtrl_bIsSpeeding, 0);
    if (cur != want) mt::wr(ctrl + m_off.vehCtrl_bIsSpeeding, &want, 1);
}

void UEBridge::SuppressVanillaPullOverOnController(uintptr_t ctrl, bool suppress) const {
    if (!ctrl || !m_off.cPoliceAIController || !mt::api->is_a(mt::classOf(ctrl), m_off.cPoliceAIController)) return;
    float targetSpd = suppress ? -1.0f : m_off.defaultPullOverSpeed;
    float targetDst = suppress ? -1.0f : m_off.defaultPullOverDist;
    if (m_off.policeCtrl_PullOverSpeed >= 0) {
        float cur = mt::get<float>(ctrl + m_off.policeCtrl_PullOverSpeed, 0.0f);
        if (std::fabs(cur - targetSpd) > 0.1f) {
            mt::wr(ctrl + m_off.policeCtrl_PullOverSpeed, &targetSpd, sizeof(float));
        }
    }
    if (m_off.policeCtrl_PullOverDist >= 0) {
        float cur = mt::get<float>(ctrl + m_off.policeCtrl_PullOverDist, 0.0f);
        if (std::fabs(cur - targetDst) > 0.1f) {
            mt::wr(ctrl + m_off.policeCtrl_PullOverDist, &targetDst, sizeof(float));
        }
    }
}

void UEBridge::SetModPursuitActive(bool active) {
    bool prev = m_modPursuitActive.exchange(active, std::memory_order_relaxed);
    if (!active && prev) {
        m_surrenderRequested.store(false, std::memory_order_relaxed);
        m_triggeringModBust.store(false, std::memory_order_relaxed);
    }
}

bool UEBridge::ConsumeSurrenderRequested() {
    return m_surrenderRequested.exchange(false, std::memory_order_relaxed);
}

bool UEBridge::TriggerVanillaFineOrFallback(int64_t fallbackMoney) {
    uintptr_t pc = m_localPC.load(std::memory_order_relaxed);
    uintptr_t pawn = m_playerPawn.load(std::memory_order_relaxed);
    if (!pc && !pawn) return false;

    m_triggeringModBust.store(true, std::memory_order_relaxed);
    bool paidNative = false;
    if (pc && m_off.fnServerPenaltyResp && m_off.offSPR_Char >= 0) {
        uintptr_t localChar = 0;
        if (m_off.mtpc_DrivingChar >= 0 && m_off.cMTPlayerController &&
            mt::api->is_a(mt::classOf(pc), m_off.cMTPlayerController)) {
            localChar = mt::get<uintptr_t>(pc + m_off.mtpc_DrivingChar, 0);
        }
        if (!localChar && pawn && m_off.cMTCharacter && mt::api->is_a(mt::classOf(pawn), m_off.cMTCharacter)) {
            localChar = pawn;
        }
        if (localChar) {
            unsigned char parms[0x20] = {};
            std::memcpy(parms + m_off.offSPR_Char, &localChar, sizeof(uintptr_t));
            if (m_off.offSPR_WarnOnly >= 0) parms[m_off.offSPR_WarnOnly] = 0;
            mt::api->process_event(pc, m_off.fnServerPenaltyResp, parms);
            paidNative = true;
        }
    }
    if (!paidNative) {
        PayFine(fallbackMoney, L"Pursuit");
        ClearVanillaWanted();
    }
    m_triggeringModBust.store(false, std::memory_order_relaxed);
    return true;
}

static int __cdecl DamageAndPullOverWatchCallback(uintptr_t obj, uintptr_t func, void* parms, void* ctx) {
    if (!mt::api || mt::api->stopping() || !obj || !func) return 0;
    auto* bridge = reinterpret_cast<UEBridge*>(ctx);
    if (!bridge) return 0;
    const auto& off = bridge->Offsets();

    // R11: Suppress automatic 0 kph vanilla pullover popup while keeping manual ServerSurrender working!
    if (func == off.fnCliPullOverPenalty) {
        if (bridge->IsActivePoliceAI(obj)) return 0;
        // Read flags atomically via public methods or friend-like check — use IsApplyingPretune? No, use a helper!
        // We'll delegate to a member handler below.
    }
    return bridge->HandleWatchedFunction(obj, func, parms);
}

int UEBridge::HandleWatchedFunction(uintptr_t obj, uintptr_t func, void* parms) {
    if (!mt::api || mt::api->stopping() || !obj || !func) return 0;
    if (!HasWorldAuthority()) return 0;

    if (!m_firstWatchHitLogged.exchange(true, std::memory_order_relaxed)) {
        MT_LOG("UEBridge::watch_functions first hit: obj=%p func=%s",
               (void*)obj, mt::objName(func).c_str());
    }

    if (func == m_off.fnSrvSurrender) {
        m_surrenderRequested.store(true, std::memory_order_relaxed);
        return 0;
    }
    if (func == m_off.fnCliPullOverPenalty) {
        if (m_modPursuitActive.load(std::memory_order_relaxed) &&
            !m_surrenderRequested.load(std::memory_order_relaxed) &&
            !m_triggeringModBust.load(std::memory_order_relaxed)) {
            return 1; // block automatic 0 kph pullover popup during active mod pursuit
        }
        return 0;
    }
    if (!IsDamageImmunityEnabled()) return 0;

    uintptr_t targetVehicle = obj;
    DamageRpcBlockInput in{};
    in.applyingPretune = m_applyingPretune;
    in.healthyConditionThreshold = m_off.vehicleStateHealthy - 0.01f;

    if (func == m_off.fnSrvSetVehPartDmg && parms && m_off.offVPD_Vehicle >= 0 && m_off.offVPD_NewDamage >= 0) {
        std::memcpy(&targetVehicle, (const unsigned char*)parms + m_off.offVPD_Vehicle, sizeof(uintptr_t));
        std::memcpy(&in.newDamage, (const unsigned char*)parms + m_off.offVPD_NewDamage, sizeof(float));
        in.kind = DamageRpcKind::PartDamage;
    } else if (func == m_off.fnSrvSetPartDmg || func == m_off.fnMultiSetPartDmg || func == m_off.fnCliConfirmPartDmg) {
        in.kind = DamageRpcKind::PartDamage;
        if (parms && m_off.offPD_NewDamage >= 0) {
            std::memcpy(&in.newDamage, (const unsigned char*)parms + m_off.offPD_NewDamage, sizeof(float));
        }
    } else if (func == m_off.fnMultiSetCond) {
        in.kind = DamageRpcKind::MulticastCondition;
        if (parms && m_off.offMC_Condition >= 0) {
            std::memcpy(&in.condition, (const unsigned char*)parms + m_off.offMC_Condition, sizeof(float));
        }
    } else if (func == m_off.fnSrvSetParts) {
        in.kind = DamageRpcKind::ServerSetParts;
        if (!m_applyingPretune && IsActivePoliceAI(targetVehicle) && parms && m_off.offSSP_NewParts >= 0 &&
            m_off.part_Damage >= 0 && m_off.part_Stride > 0) {
            uintptr_t arrBase = (uintptr_t)parms + (uintptr_t)m_off.offSSP_NewParts;
            uintptr_t pData = mt::get<uintptr_t>(arrBase + 0x00, 0);
            int32_t pNum = mt::get<int32_t>(arrBase + 0x08, 0);
            bool zeroedAny = false;
            if (pData && pNum > 0 && pNum <= 256) {
                for (int32_t i = 0; i < pNum; ++i) {
                    uintptr_t dAddr = pData + (uintptr_t)i * (uintptr_t)m_off.part_Stride + (uintptr_t)m_off.part_Damage;
                    float curDmg = mt::get<float>(dAddr, 0.0f);
                    if (curDmg > 0.0f) {
                        float zero = 0.0f;
                        mt::wr(dAddr, &zero, sizeof(float));
                        zeroedAny = true;
                    }
                }
            }
            if (zeroedAny) {
                m_damageBlockedCount.fetch_add(1, std::memory_order_relaxed);
                TraceLogger::Get().Logf("DMG_BLOCKED kind=%d veh=%p", (int)in.kind, (void*)targetVehicle);
#ifdef AI_DEV_STRESS_TESTER
                char ev[64];
                std::snprintf(ev, sizeof(ev), "kind=%d veh=%p", (int)in.kind, (void*)targetVehicle);
                DrivingDebugger::Get().LogEvent("DMG_BLOCKED", ev);
#endif
            }
        }
        return 0; // allow ServerSetParts with zeroed damage
    } else if (func == m_off.fnCliSetVehState) {
        in.kind = DamageRpcKind::ClientSetState;
    } else if (func == m_off.fnBeginOverlap) {
        in.kind = DamageRpcKind::SpikePadOverlap;
        if (parms && m_off.offBO_OtherActor >= 0 && m_off.cMTSpikePad) {
            uintptr_t other = 0;
            std::memcpy(&other, (const unsigned char*)parms + m_off.offBO_OtherActor, sizeof(uintptr_t));
            if (other) {
                uintptr_t otherCls = mt::classOf(other);
                in.otherIsSpikePad = (otherCls && mt::api->is_a(otherCls, m_off.cMTSpikePad) != 0);
            }
        }
    } else if (func == m_off.fnRecvAnyDmg || func == m_off.fnRecvPointDmg || func == m_off.fnRecvRadialDmg) {
        in.kind = DamageRpcKind::GenericDamage;
    } else {
        return 0;
    }

    in.category = IsActivePoliceAI(targetVehicle) ? VehicleCategory::PoliceAI : VehicleCategory::Unknown;
    if (EvaluateDamageRpcBlock(in)) {
        m_damageBlockedCount.fetch_add(1, std::memory_order_relaxed);
        TraceLogger::Get().Logf("DMG_BLOCKED kind=%d veh=%p", (int)in.kind, (void*)targetVehicle);
#ifdef AI_DEV_STRESS_TESTER
        char ev[64];
        std::snprintf(ev, sizeof(ev), "kind=%d veh=%p", (int)in.kind, (void*)targetVehicle);
        DrivingDebugger::Get().LogEvent("DMG_BLOCKED", ev);
#endif
        return 1;
    }
    return 0;
}

bool UEBridge::ResolveDamageHooks() {
    if (m_damageHooksInstalled || !mt::api || !mt::api->watch_functions) return m_damageHooksInstalled;
    static const char* const kWatchNames[] = {
        "ServerSetPartDamage",
        "MulticastSetPartDamage",
        "ClientConfirmPartDamage",
        "MulticastSetCondition",
        "ServerSetParts",
        "ClientSetVehicleState",
        "ServerSetVehiclePartDamage",
        "ReceiveActorBeginOverlap",
        "ReceiveAnyDamage",
        "ReceivePointDamage",
        "ReceiveRadialDamage",
        "ClientSelectPolicePullOverPenalty",
        "ServerSurrender"
    };
    int ok = mt::api->watch_functions(kWatchNames, (int)(sizeof(kWatchNames) / sizeof(kWatchNames[0])),
                                      &DamageAndPullOverWatchCallback, this);
    m_damageHooksInstalled = (ok != 0);
    MT_LOG("UEBridge::ResolveDamageHooks watch_functions=%d", ok);
    return m_damageHooksInstalled;
}

bool UEBridge::LineTraceBumperClear(uintptr_t ignoreVehicle, Vec3 start, Vec3 end, float& outDistanceCm,
                                   uintptr_t ignoreActor2) const {
    uintptr_t extra[1] = { ignoreActor2 };
    return LineTraceBumperClear(ignoreVehicle, start, end, outDistanceCm,
                                ignoreActor2 ? extra : nullptr, ignoreActor2 ? 1 : 0,
                                0.55f, nullptr);
}

bool UEBridge::LineTraceBumperClear(uintptr_t ignoreVehicle, Vec3 start, Vec3 end, float& outDistanceCm,
                                   const uintptr_t* extraIgnoreActors, int extraIgnoreCount,
                                   float minBlockingNormalZ, uintptr_t* outHitActor) const {
    outDistanceCm = 0.0f;
    if (outHitActor) *outHitActor = 0;
    if (!m_off.traceReady || !ignoreVehicle || !m_off.cKismetSystemCDO || !m_off.fnLineTraceSingle) return false;
    uintptr_t world = m_world.load(std::memory_order_relaxed);
    if (!world) return false;

    alignas(16) unsigned char parms[0x240] = {};

    double sVec[3] = { (double)start.x, (double)start.y, (double)start.z };
    double eVec[3] = { (double)end.x, (double)end.y, (double)end.z };
    uint8_t channel = 0;   // TraceTypeQuery1 (Visibility)
    uint8_t complex = 0;
    uint8_t drawDbg = 0;   // EDrawDebugTrace::None
    uint8_t ignSelf = 1;

    uintptr_t ignoreElems[16]{};
    int32_t ignCount = 0;
    ignoreElems[ignCount++] = ignoreVehicle;
    if (extraIgnoreActors && extraIgnoreCount > 0) {
        for (int i = 0; i < extraIgnoreCount && ignCount < 16; ++i) {
            uintptr_t a = extraIgnoreActors[i];
            if (a && a != ignoreVehicle) ignoreElems[ignCount++] = a;
        }
    }
    struct { uintptr_t* data; int32_t num; int32_t max; } ignoreArr{ ignoreElems, ignCount, ignCount };

    std::memcpy(parms + m_off.offLT_WorldCtx, &world, sizeof(uintptr_t));
    std::memcpy(parms + m_off.offLT_Start, sVec, sizeof(sVec));
    std::memcpy(parms + m_off.offLT_End, eVec, sizeof(eVec));
    if (m_off.offLT_Channel >= 0) parms[m_off.offLT_Channel] = channel;
    if (m_off.offLT_Complex >= 0) parms[m_off.offLT_Complex] = complex;
    std::memcpy(parms + m_off.offLT_Ignore, &ignoreArr, sizeof(ignoreArr));
    if (m_off.offLT_Debug >= 0) parms[m_off.offLT_Debug] = drawDbg;
    if (m_off.offLT_IgnoreSelf >= 0) parms[m_off.offLT_IgnoreSelf] = ignSelf;

    mt::api->process_event(m_off.cKismetSystemCDO, m_off.fnLineTraceSingle, parms);

    uint8_t retHit = parms[m_off.offLT_Ret];
    if (!retHit) return false;

    const unsigned char* hit = parms + m_off.offLT_OutHit;
    const int offBlocking = (m_off.hitResult_bBlockingHit >= 0) ? m_off.hitResult_bBlockingHit : 0xAD;
    const int offDist = (m_off.hitResult_Distance >= 0) ? m_off.hitResult_Distance : 0x08;
    const int offImpNorm = (m_off.hitResult_ImpactNormal >= 0) ? m_off.hitResult_ImpactNormal : 0x58;

    uint8_t bBlocking = hit[offBlocking] & 0x01;
    float dist = 0.0f;
    double normalZ = 0.0;
    std::memcpy(&dist, hit + offDist, sizeof(float));
    std::memcpy(&normalZ, hit + offImpNorm + 0x10, sizeof(double));

    if (!bBlocking || !std::isfinite(dist) || !std::isfinite(normalZ) ||
        dist <= 40.0f || normalZ > (double)minBlockingNormalZ) {
        return false;
    }
    outDistanceCm = dist;
    if (outHitActor) *outHitActor = BreakHitResultActor(hit);
    return true;
}

bool UEBridge::LineTraceGroundInfo(uintptr_t ignoreVehicle, Vec3 start, Vec3 end,
                                   float& outImpactZ, float& outNormalZ) const {
    outImpactZ = 0.0f;
    outNormalZ = 0.0f;
    if (!m_off.traceReady || !m_off.cKismetSystemCDO || !m_off.fnLineTraceSingle) return false;
    uintptr_t world = m_world.load(std::memory_order_relaxed);
    if (!world) return false;

    alignas(16) unsigned char parms[0x240] = {};
    double sVec[3] = { (double)start.x, (double)start.y, (double)start.z };
    double eVec[3] = { (double)end.x, (double)end.y, (double)end.z };
    uintptr_t ignoreElems[1] = { ignoreVehicle };
    int32_t ignCount = ignoreVehicle ? 1 : 0;
    struct { uintptr_t* data; int32_t num; int32_t max; } ignoreArr{ ignoreElems, ignCount, ignCount };

    std::memcpy(parms + m_off.offLT_WorldCtx, &world, sizeof(uintptr_t));
    std::memcpy(parms + m_off.offLT_Start, sVec, sizeof(sVec));
    std::memcpy(parms + m_off.offLT_End, eVec, sizeof(eVec));
    if (m_off.offLT_Channel >= 0) parms[m_off.offLT_Channel] = 0;
    if (m_off.offLT_Complex >= 0) parms[m_off.offLT_Complex] = 0;
    std::memcpy(parms + m_off.offLT_Ignore, &ignoreArr, sizeof(ignoreArr));
    if (m_off.offLT_Debug >= 0) parms[m_off.offLT_Debug] = 0;
    if (m_off.offLT_IgnoreSelf >= 0) parms[m_off.offLT_IgnoreSelf] = ignoreVehicle ? 1 : 0;

    mt::api->process_event(m_off.cKismetSystemCDO, m_off.fnLineTraceSingle, parms);
    if (!parms[m_off.offLT_Ret]) return false;

    const unsigned char* hit = parms + m_off.offLT_OutHit;
    const int offBlocking = (m_off.hitResult_bBlockingHit >= 0) ? m_off.hitResult_bBlockingHit : 0xAD;
    const int offImpPt = (m_off.hitResult_ImpactPoint >= 0) ? m_off.hitResult_ImpactPoint : 0x28;
    const int offImpNorm = (m_off.hitResult_ImpactNormal >= 0) ? m_off.hitResult_ImpactNormal : 0x58;

    uint8_t bBlocking = hit[offBlocking] & 0x01;
    if (!bBlocking) return false;

    double impactZ = 0.0;
    double normalZ = 0.0;
    // FHitResult: ImpactPoint at +0x28 (Z at +0x38), ImpactNormal at +0x58 (Z at +0x68)
    std::memcpy(&impactZ, hit + offImpPt + 0x10, sizeof(double));
    std::memcpy(&normalZ, hit + offImpNorm + 0x10, sizeof(double));
    if (!std::isfinite(impactZ) || !std::isfinite(normalZ)) return false;

    float fImpZ = (float)impactZ;
    float fNormZ = (float)normalZ;
    if (!std::isfinite(fImpZ) || !std::isfinite(fNormZ)) return false;

    outImpactZ = fImpZ;
    outNormalZ = fNormZ;
    return true;
}

bool UEBridge::HasLineOfSight(uintptr_t fromActor, uintptr_t toActor, Vec3 fromPos, Vec3 toPos) const {
    if (!m_off.traceReady || !fromActor || !toActor || !m_off.cKismetSystemCDO || !m_off.fnLineTraceSingle)
        return true; // conservative fallback
    uintptr_t world = m_world.load(std::memory_order_relaxed);
    if (!world) return true;

    alignas(16) unsigned char parms[0x240] = {};
    double sVec[3] = { (double)fromPos.x, (double)fromPos.y, (double)fromPos.z + 155.0 };
    double eVec[3] = { (double)toPos.x,   (double)toPos.y,   (double)toPos.z + 145.0 };
    uintptr_t ignoreElems[2] = { fromActor, toActor };
    struct { uintptr_t* data; int32_t num; int32_t max; } ignoreArr{ ignoreElems, 2, 2 };

    std::memcpy(parms + m_off.offLT_WorldCtx, &world, sizeof(uintptr_t));
    std::memcpy(parms + m_off.offLT_Start, sVec, sizeof(sVec));
    std::memcpy(parms + m_off.offLT_End, eVec, sizeof(eVec));
    if (m_off.offLT_Channel >= 0) parms[m_off.offLT_Channel] = 0;
    if (m_off.offLT_Complex >= 0) parms[m_off.offLT_Complex] = 0;
    std::memcpy(parms + m_off.offLT_Ignore, &ignoreArr, sizeof(ignoreArr));
    if (m_off.offLT_Debug >= 0) parms[m_off.offLT_Debug] = 0;
    if (m_off.offLT_IgnoreSelf >= 0) parms[m_off.offLT_IgnoreSelf] = 1;

    mt::api->process_event(m_off.cKismetSystemCDO, m_off.fnLineTraceSingle, parms);
    return parms[m_off.offLT_Ret] == 0; // no blocking world geometry between cop and suspect
}

bool UEBridge::ReadVanillaSuspectState(VanillaSuspectState& out) const {
    out = VanillaSuspectState{};
    if (!m_off.coreReady || m_off.police_NetSuspects < 0) return false;

    uintptr_t pol = m_policeSystem.load(std::memory_order_relaxed);
    uintptr_t pc = m_localPC.load(std::memory_order_relaxed);
    uintptr_t pawn = m_playerPawn.load(std::memory_order_relaxed);
    if (!pol || (!pc && !pawn)) return false;

    // Resolve local player's AMTCharacter (Net_MyDrivingCharacter when driving, or PlayerPawn on foot)
    uintptr_t localChar = 0;
    if (pc && m_off.mtpc_DrivingChar >= 0 && m_off.cMTPlayerController &&
        mt::api->is_a(mt::classOf(pc), m_off.cMTPlayerController)) {
        localChar = mt::get<uintptr_t>(pc + m_off.mtpc_DrivingChar, 0);
    }
    if (!localChar && pawn && m_off.cMTCharacter && mt::api->is_a(mt::classOf(pawn), m_off.cMTCharacter)) {
        localChar = pawn;
    }
    if (!localChar) return false;

    // Scan AMTPolice::Net_Suspects (TArray<FMTPoliceSuspect>, element stride = 0x80)
    //   +0x00 AMTCharacter* Character
    //   +0x30 FVector LastSeenLocation (3 doubles)
    //   +0x48 bool bOutOfSight
    uintptr_t arrBase = pol + m_off.police_NetSuspects;
    uintptr_t arrData = mt::get<uintptr_t>(arrBase + 0x00, 0);
    int32_t arrNum = mt::get<int32_t>(arrBase + 0x08, 0);
    if (!arrData || arrNum <= 0 || arrNum > 64) return true; // valid read, not wanted

    for (int32_t i = 0; i < arrNum; ++i) {
        uintptr_t entry = arrData + (uintptr_t)i * 0x80;
        uintptr_t ch = mt::get<uintptr_t>(entry + 0x00, 0);
        if (ch == localChar) {
            out.isSuspect = true;
            double ls[3]{};
            if (mt::rd(entry + 0x30, ls, sizeof(ls))) {
                out.lastSeenPos = Vec3{ (float)ls[0], (float)ls[1], (float)ls[2] };
            }
            out.outOfSight = (mt::get<uint8_t>(entry + 0x48, 0) != 0);
            return true;
        }
    }
    return true;
}

bool UEBridge::GrantVanillaWanted(const uintptr_t* policeCtrls, int ctrlCount) const {
    if (!m_off.coreReady) return false;
    uintptr_t pol = m_policeSystem.load(std::memory_order_relaxed);
    uintptr_t pc = m_localPC.load(std::memory_order_relaxed);
    uintptr_t pawn = m_playerPawn.load(std::memory_order_relaxed);
    if (!pc && !pawn) return false;

    uintptr_t localChar = 0;
    if (pc && m_off.mtpc_DrivingChar >= 0 && m_off.cMTPlayerController &&
        mt::api->is_a(mt::classOf(pc), m_off.cMTPlayerController)) {
        localChar = mt::get<uintptr_t>(pc + m_off.mtpc_DrivingChar, 0);
    }
    if (!localChar && pawn && m_off.cMTCharacter && mt::api->is_a(mt::classOf(pawn), m_off.cMTCharacter)) {
        localChar = pawn;
    }

    // 1. PRIMARY: Call native AMTPolice::AddSuspect(Net_Police, localChar, &emptyTags, &singleViolationTag)!
    //    This natively registers the player in AMTPolice::Net_Suspects, applies GE_PoliceSuspect,
    //    creates the SuspectMarker, activates vanilla Wanted UI, AND makes in-game SURRENDER work 100%!
    bool addedNative = false;
    if (pol && localChar && m_off.nativeAddSuspectAddr) {
        struct alignas(8) FTagArrayView { uintptr_t data; int32_t num; int32_t max; };
        struct alignas(8) FTagContainerView { FTagArrayView tags; FTagArrayView parents; };
        FTagContainerView emptyContainer{};
        FTagContainerView violationContainer{};
        uint64_t singleTagName = 0;

        // Grab a single real violation FGameplayTag (e.g. Vehicle.Speeding) from any live police controller
        // (or AC_PoliceVehicle_C CDO) so Surrender calculates a real vanilla fine!
        if (m_off.policeCtrl_SuspectTags >= 0) {
            uintptr_t tagSource = 0;
            if (policeCtrls && ctrlCount > 0) {
                for (int i = 0; i < ctrlCount; ++i) {
                    if (policeCtrls[i]) { tagSource = policeCtrls[i]; break; }
                }
            }
            if (!tagSource) {
                tagSource = mt::api->find_object("AC_PoliceVehicle_C", "Default__AC_PoliceVehicle_C",
                                                 "/Game/AI/PoliceVehicle/AC_PoliceVehicle");
            }
            if (tagSource) {
                uintptr_t tData = mt::get<uintptr_t>(tagSource + m_off.policeCtrl_SuspectTags + 0x00, 0);
                int32_t tNum = mt::get<int32_t>(tagSource + m_off.policeCtrl_SuspectTags + 0x08, 0);
                if (tData && tNum > 0 && tNum <= 64) {
                    singleTagName = mt::get<uint64_t>(tData, 0);
                    if (singleTagName != 0) {
                        violationContainer.tags = FTagArrayView{ (uintptr_t)&singleTagName, 1, 1 };
                    }
                }
            }
        }

        using AddSuspectFn = void(__fastcall*)(uintptr_t, uintptr_t, const void*, const void*);
        auto fn = reinterpret_cast<AddSuspectFn>(m_off.nativeAddSuspectAddr);
        fn(pol, localChar, &emptyContainer, &violationContainer);
        addedNative = true;
    }

    // 2. Fallback: apply GE_PoliceSuspect directly if native AddSuspect wasn't available
    bool appliedGE = false;
    if (!addedNative && localChar && m_off.mtChar_AbilityComp >= 0 &&
        m_off.fnMakeEffectContext && m_off.offMEC_Ret >= 0 &&
        m_off.fnApplyGEToSelf && m_off.offAGE_Class >= 0 && m_off.offAGE_Ctx >= 0) {
        uintptr_t asc = mt::get<uintptr_t>(localChar + m_off.mtChar_AbilityComp, 0);
        uintptr_t geCls = ResolvePoliceSuspectGEClass();
        if (asc && geCls) {
            alignas(16) unsigned char ctxParms[0x40] = {};
            mt::api->process_event(asc, m_off.fnMakeEffectContext, ctxParms);

            alignas(16) unsigned char applyParms[0x60] = {};
            float level = 1.0f;
            std::memcpy(applyParms + m_off.offAGE_Class, &geCls, sizeof(uintptr_t));
            if (m_off.offAGE_Level >= 0) std::memcpy(applyParms + m_off.offAGE_Level, &level, sizeof(float));
            std::memcpy(applyParms + m_off.offAGE_Ctx, ctxParms + m_off.offMEC_Ret, 0x18);
            mt::api->process_event(asc, m_off.fnApplyGEToSelf, applyParms);
            appliedGE = true;
        }
    }

    // Notify live Police AI controllers via HandlePerceptionUpdated({ playerPawn, localChar })
    int notified = 0;
    if (m_off.fnHandlePerception && m_off.offHP_Actors >= 0 && policeCtrls && ctrlCount > 0 && (pawn || localChar)) {
        uintptr_t actors[2]{};
        int32_t aCnt = 0;
        if (pawn) actors[aCnt++] = pawn;
        if (localChar && localChar != pawn) actors[aCnt++] = localChar;
        struct { uintptr_t* data; int32_t num; int32_t max; } arr{ actors, aCnt, aCnt };
        alignas(16) unsigned char hpParms[0x30] = {};
        std::memcpy(hpParms + m_off.offHP_Actors, &arr, sizeof(arr));

        for (int i = 0; i < ctrlCount; ++i) {
            uintptr_t c = policeCtrls[i];
            if (c && m_off.cPoliceAIController && mt::api->is_a(mt::classOf(c), m_off.cPoliceAIController)) {
                mt::api->process_event(c, m_off.fnHandlePerception, hpParms);
                ++notified;
            }
        }
    }

    MT_LOG("UEBridge::GrantVanillaWanted addedNative=%d appliedGE=%d notifiedCtrls=%d char=%p pawn=%p",
           (int)addedNative, (int)appliedGE, notified, (void*)localChar, (void*)pawn);
    return addedNative || appliedGE || (notified > 0);
}

bool UEBridge::IsActorBeingDestroyed(uintptr_t actor) const {
    if (!actor || m_off.actor_bActorIsBeingDestroyed < 0) return false;
    uint8_t b = mt::get<uint8_t>(actor + m_off.actor_bActorIsBeingDestroyed, 0);
    return (b & m_off.bActorIsBeingDestroyedMask) != 0;
}

bool UEBridge::IsBreakableActor(uintptr_t actor) const {
    if (!actor || !m_off.cMTBreakable || !mt::api || IsActorBeingDestroyed(actor)) return false;
    uintptr_t cls = mt::classOf(actor);
    return cls && mt::api->is_a(cls, m_off.cMTBreakable);
}

bool UEBridge::BreakOrDisableBreakable(uintptr_t actor) const {
    if (!IsBreakableActor(actor)) return false;

    auto checkBroken = [&]() -> bool {
        if (!m_off.fnBreakableIsBroken || m_off.offBreakable_IsBrokenRet < 0) return false;
        alignas(16) unsigned char parms[32] = {};
        mt::api->process_event(actor, m_off.fnBreakableIsBroken, parms);
        return (parms[m_off.offBreakable_IsBrokenRet] & 0x01) != 0;
    };

    if (checkBroken()) return true;

    if (m_off.fnBreakableHandleBroken) {
        alignas(16) unsigned char parms[32] = {};
        if (m_off.offBreakable_ConstraintIdx >= 0) {
            int32_t idx = 0;
            std::memcpy(parms + m_off.offBreakable_ConstraintIdx, &idx, sizeof(idx));
        }
        mt::api->process_event(actor, m_off.fnBreakableHandleBroken, parms);
        if (checkBroken()) return true;
    }

    if (m_off.fnSetActorEnableCollision && m_off.offSetCol_NewEnable >= 0) {
        alignas(16) unsigned char parms[32] = {};
        parms[m_off.offSetCol_NewEnable] = 0;
        mt::api->process_event(actor, m_off.fnSetActorEnableCollision, parms);
        return true;
    }
    return false;
}

bool UEBridge::IsPlayerInWater(uintptr_t playerPawn) const {
    if (!m_off.coreReady) return false;
    uintptr_t pawn = playerPawn ? playerPawn : m_playerPawn.load(std::memory_order_relaxed);
    if (!pawn) return false;
    uintptr_t cls = mt::classOf(pawn);
    if (cls && m_off.cVehicle && mt::api->is_a(cls, m_off.cVehicle) && m_off.vehicle_WaterBodies >= 0) {
        int32_t wNum = mt::get<int32_t>(pawn + m_off.vehicle_WaterBodies + 0x08, 0);
        if (wNum > 0 && wNum <= 64) return true;
    }
    uintptr_t pc = m_localPC.load(std::memory_order_relaxed);
    uintptr_t localChar = 0;
    if (pc && m_off.mtpc_DrivingChar >= 0 && m_off.cMTPlayerController &&
        mt::api->is_a(mt::classOf(pc), m_off.cMTPlayerController)) {
        localChar = mt::get<uintptr_t>(pc + m_off.mtpc_DrivingChar, 0);
    }
    if (!localChar && cls && m_off.cMTCharacter && mt::api->is_a(cls, m_off.cMTCharacter)) {
        localChar = pawn;
    }
    if (localChar && m_off.char_CharacterMovement >= 0 && m_off.charMove_SwimmingVolume >= 0) {
        uintptr_t moveComp = mt::get<uintptr_t>(localChar + m_off.char_CharacterMovement, 0);
        if (moveComp && (!m_off.cMTCharMoveComp || mt::api->is_a(mt::classOf(moveComp), m_off.cMTCharMoveComp))) {
            uintptr_t swimVol = mt::get<uintptr_t>(moveComp + m_off.charMove_SwimmingVolume, 0);
            if (swimVol != 0) return true;
        }
    }
    return false;
}

bool UEBridge::IsPlayableWorld(int roadNodeCount) const {
    if (!m_off.coreReady) return false;
    if (!m_world.load(std::memory_order_relaxed)) return false;
    if (!m_playerPawn.load(std::memory_order_relaxed)) return false;
    return roadNodeCount >= 1000;
}

bool UEBridge::ReadWorldMapBounds(WorldMapBounds& out) const {
    out = WorldMapBounds{};
    if (!m_off.coreReady || !mt::api || !m_off.cMapTileManifest ||
        m_off.mapManifest_WorldMin < 0 || m_off.mapManifest_WorldMax < 0) {
        return false;
    }
    uintptr_t manifest = 0;
    const int nObj = mt::api->num_objects();
    for (int i = 0; i < nObj; ++i) {
        uintptr_t obj = mt::api->object(i);
        if (!obj) continue;
        uintptr_t cls = mt::classOf(obj);
        if (!cls) continue;
        if (mt::api->is_a(cls, m_off.cMapTileManifest)) {
            std::string nm = mt::objName(obj);
            if (nm.find("Default__") != std::string::npos) continue;
            manifest = obj;
            break;
        }
        if (m_off.cMapTileCache && m_off.mapTileCache_ResidentManifest >= 0 &&
            mt::api->is_a(cls, m_off.cMapTileCache)) {
            uintptr_t rm = mt::get<uintptr_t>(obj + m_off.mapTileCache_ResidentManifest, 0);
            if (rm) { manifest = rm; break; }
        }
    }
    if (!manifest) return false;

    double wmin[2]{}, wmax[2]{};
    if (!mt::rd(manifest + m_off.mapManifest_WorldMin, wmin, sizeof(wmin))) return false;
    if (!mt::rd(manifest + m_off.mapManifest_WorldMax, wmax, sizeof(wmax))) return false;
    if (!std::isfinite(wmin[0]) || !std::isfinite(wmin[1]) ||
        !std::isfinite(wmax[0]) || !std::isfinite(wmax[1]) ||
        wmax[0] <= wmin[0] + 10000.0 || wmax[1] <= wmin[1] + 10000.0) {
        return false;
    }
    out.minX = wmin[0];
    out.minY = wmin[1];
    out.maxX = wmax[0];
    out.maxY = wmax[1];
    if (m_off.mapManifest_MapId >= 0) {
        char idBuf[64]{};
        if (mt::api->fname(manifest + m_off.mapManifest_MapId, idBuf, (int)sizeof(idBuf)) > 0) {
            std::snprintf(out.mapId, sizeof(out.mapId), "%s", idBuf);
        }
    }
    if (out.mapId[0] == '\0') std::snprintf(out.mapId, sizeof(out.mapId), "Jeju");
    out.valid = true;
    return true;
}

void UEBridge::ClearVanillaWanted(const uintptr_t* policeCtrls, int ctrlCount) const {
    if (!m_off.coreReady) return;
    uintptr_t pc = m_localPC.load(std::memory_order_relaxed);
    uintptr_t pawn = m_playerPawn.load(std::memory_order_relaxed);

    uintptr_t localChar = 0;
    if (pc && m_off.mtpc_DrivingChar >= 0 && m_off.cMTPlayerController &&
        mt::api->is_a(mt::classOf(pc), m_off.cMTPlayerController)) {
        localChar = mt::get<uintptr_t>(pc + m_off.mtpc_DrivingChar, 0);
    }
    if (!localChar && pawn && m_off.cMTCharacter && mt::api->is_a(mt::classOf(pawn), m_off.cMTCharacter)) {
        localChar = pawn;
    }

    // 1. Remove GE_PoliceSuspect from player ASC
    if (localChar && m_off.mtChar_AbilityComp >= 0 && m_off.fnRemoveGEBySource && m_off.offRGE_Class >= 0) {
        uintptr_t asc = mt::get<uintptr_t>(localChar + m_off.mtChar_AbilityComp, 0);
        uintptr_t geCls = ResolvePoliceSuspectGEClass();
        if (asc && geCls) {
            alignas(16) unsigned char parms[0x30] = {};
            uintptr_t nullInst = 0;
            int32_t stacks = -1;
            std::memcpy(parms + m_off.offRGE_Class, &geCls, sizeof(uintptr_t));
            if (m_off.offRGE_Instigator >= 0) std::memcpy(parms + m_off.offRGE_Instigator, &nullInst, sizeof(uintptr_t));
            if (m_off.offRGE_Stacks >= 0) std::memcpy(parms + m_off.offRGE_Stacks, &stacks, sizeof(int32_t));
            mt::api->process_event(asc, m_off.fnRemoveGEBySource, parms);
        }
    }

    // 2. Zero ChaseTargetActor & LastSuspect on tracked police AI controllers
    if (policeCtrls && ctrlCount > 0) {
        uintptr_t nullPtr = 0;
        for (int i = 0; i < ctrlCount; ++i) {
            uintptr_t c = policeCtrls[i];
            if (!c || !m_off.cPoliceAIController) continue;
            uintptr_t cCls = mt::classOf(c);
            if (!cCls || !mt::api->is_a(cCls, m_off.cPoliceAIController)) continue;
            if (m_off.policeCtrl_ChaseTarget >= 0) mt::wr(c + m_off.policeCtrl_ChaseTarget, &nullPtr, sizeof(uintptr_t));
            if (m_off.policeCtrl_LastSuspect >= 0) mt::wr(c + m_off.policeCtrl_LastSuspect, &nullPtr, sizeof(uintptr_t));
        }
    }

    // 3. Try warning-only penalty response (clears AMTPolice::Net_Suspects + SuspectMarkers cleanly with $0 fine)
    if (pc && localChar && m_off.fnServerPenaltyResp && m_off.offSPR_Char >= 0) {
        alignas(16) unsigned char parms[0x30] = {};
        std::memcpy(parms + m_off.offSPR_Char, &localChar, sizeof(uintptr_t));
        if (m_off.offSPR_WarnOnly >= 0) parms[m_off.offSPR_WarnOnly] = 1;
        mt::api->process_event(pc, m_off.fnServerPenaltyResp, parms);
    }

    // 4. Verify AMTPolice::Net_Suspects cleared; if localChar entry remains, clear its Character pointer
    uintptr_t pol = m_policeSystem.load(std::memory_order_relaxed);
    if (pol && localChar && m_off.police_NetSuspects >= 0) {
        uintptr_t arrBase = pol + m_off.police_NetSuspects;
        uintptr_t arrData = mt::get<uintptr_t>(arrBase + 0x00, 0);
        int32_t arrNum = mt::get<int32_t>(arrBase + 0x08, 0);
        if (arrData && arrNum > 0 && arrNum <= 64) {
            for (int32_t i = 0; i < arrNum; ++i) {
                uintptr_t entry = arrData + (uintptr_t)i * 0x80;
                uintptr_t ch = mt::get<uintptr_t>(entry + 0x00, 0);
                if (ch == localChar) {
                    uintptr_t zeroCh = 0;
                    mt::wr(entry + 0x00, &zeroCh, sizeof(uintptr_t));
                    if (i == arrNum - 1) {
                        int32_t newNum = arrNum - 1;
                        mt::wr(arrBase + 0x08, &newNum, sizeof(int32_t));
                    }
                    break;
                }
            }
        }
    }
}

void UEBridge::WakeDistantVehicle(uintptr_t vehicle) const {
    if (!vehicle || !m_off.coreReady) return;
    if (m_off.actor_RootComp >= 0) {
        uintptr_t root = mt::get<uintptr_t>(vehicle + m_off.actor_RootComp, 0);
        if (root) {
            if (m_off.fnSetSimPhysics && m_off.offSSP_Sim >= 0) {
                unsigned char p[0x10] = {};
                p[m_off.offSSP_Sim] = 1;
                mt::api->process_event(root, m_off.fnSetSimPhysics, p);
            }
            if (m_off.fnWakeRigidBodies) {
                unsigned char empty[8] = {};
                mt::api->process_event(root, m_off.fnWakeRigidBodies, empty);
            }
        }
    }
    if (m_off.fnSetCompTick && m_off.offSCT_Enabled >= 0) {
        unsigned char p[0x10] = {};
        p[m_off.offSCT_Enabled] = 1;
        if (m_off.vehicle_EngineComp >= 0) {
            uintptr_t eng = mt::get<uintptr_t>(vehicle + m_off.vehicle_EngineComp, 0);
            if (eng) mt::api->process_event(eng, m_off.fnSetCompTick, p);
        }
        if (m_off.vehicle_TransComp >= 0) {
            uintptr_t tr = mt::get<uintptr_t>(vehicle + m_off.vehicle_TransComp, 0);
            if (tr) mt::api->process_event(tr, m_off.fnSetCompTick, p);
        }
    }
    // V7: Starter cranking is managed exclusively by PolicePursuitDriver's pulse+cooldown state machine.
}

bool UEBridge::TeleportVehicleToRoad(uintptr_t vehicle, Vec3 roadLoc, float yawDeg, Vec3 initialVelCmS) const {
    if (!vehicle || !m_off.coreReady) return false;

    double destZ = (double)roadLoc.z + 115.0;
    float groundZ = 0.0f, groundNormalZ = 0.0f;
    if (LineTraceGroundInfo(vehicle,
                            Vec3{ roadLoc.x, roadLoc.y, roadLoc.z + 600.0f },
                            Vec3{ roadLoc.x, roadLoc.y, roadLoc.z - 1500.0f },
                            groundZ, groundNormalZ) &&
        ValidateGroundSnapZ(groundZ, roadLoc.z, groundNormalZ, 0.70f, 1000.0f)) {
        destZ = (double)groundZ + 28.0;
    }

    double destLoc[3] = { (double)roadLoc.x, (double)roadLoc.y, destZ };
    double destRot[3] = { 0.0, (double)yawDeg, 0.0 }; // FRotator: Pitch, Yaw, Roll
    bool moved = false;

    if (m_off.fnTeleportTo && m_off.offTP_Loc >= 0 && m_off.offTP_Rot >= 0) {
        alignas(16) unsigned char parms[0x50] = {};
        std::memcpy(parms + m_off.offTP_Loc, destLoc, sizeof(destLoc));
        std::memcpy(parms + m_off.offTP_Rot, destRot, sizeof(destRot));
        mt::api->process_event(vehicle, m_off.fnTeleportTo, parms);
        if (m_off.offTP_Ret >= 0) moved = (parms[m_off.offTP_Ret] != 0);
        else moved = true;
    }

    if (!moved && m_off.fnSetActorLocRot && m_off.offSALR_Loc >= 0 && m_off.offSALR_Rot >= 0) {
        // Large param block to safely accommodate FHitResult (0x100) + args
        alignas(16) unsigned char parms[0x200] = {};
        std::memcpy(parms + m_off.offSALR_Loc, destLoc, sizeof(destLoc));
        std::memcpy(parms + m_off.offSALR_Rot, destRot, sizeof(destRot));
        if (m_off.offSALR_Sweep >= 0) parms[m_off.offSALR_Sweep] = 0;    // bSweep = false
        if (m_off.offSALR_Teleport >= 0) parms[m_off.offSALR_Teleport] = 1; // bTeleport = true
        mt::api->process_event(vehicle, m_off.fnSetActorLocRot, parms);
        moved = (m_off.offSALR_Ret >= 0) ? (parms[m_off.offSALR_Ret] != 0) : true;
    }

    if (moved) {
        // Zero Chaos linear & angular velocity so vehicle settles upright cleanly on the road
        uintptr_t root = (m_off.actor_RootComp >= 0) ? mt::get<uintptr_t>(vehicle + m_off.actor_RootComp, 0) : 0;
        if (root) {
            double initVel[3] = { (double)initialVelCmS.x, (double)initialVelCmS.y, (double)initialVelCmS.z };
            double zeroVel[3] = { 0.0, 0.0, 0.0 };
            if (m_off.fnSetAllLinVel && m_off.offSLV_Vel >= 0) {
                alignas(16) unsigned char vp[0x30] = {};
                std::memcpy(vp + m_off.offSLV_Vel, initVel, sizeof(initVel));
                if (m_off.offSLV_Add >= 0) vp[m_off.offSLV_Add] = 0;
                mt::api->process_event(root, m_off.fnSetAllLinVel, vp);
            }
            if (m_off.fnSetAllAngVel && m_off.offSAV_Vel >= 0) {
                alignas(16) unsigned char ap[0x30] = {};
                std::memcpy(ap + m_off.offSAV_Vel, zeroVel, sizeof(zeroVel));
                if (m_off.offSAV_Add >= 0) ap[m_off.offSAV_Add] = 0;
                mt::api->process_event(root, m_off.fnSetAllAngVel, ap);
            }
        }
        WriteVehicleInputs(vehicle, 0.25f, 0.0f, 0.0f, 0.0f);
    }
    return moved;
}

void UEBridge::ExecuteConsoleCommand(const wchar_t* cmd) const {
    if (!cmd || !*cmd || !m_off.cKismetSystemCDO || !m_off.fnExecConsole ||
        m_off.offCmd_WorldCtx < 0 || m_off.offCmd_Command < 0) return;
    uintptr_t world = m_world.load(std::memory_order_relaxed);
    uintptr_t pc = m_localPC.load(std::memory_order_relaxed);
    if (!world) return;

    alignas(16) unsigned char parms[0x40] = {};
    int32_t len = (int32_t)std::wcslen(cmd) + 1;
    FStringView fstr{ cmd, len, len };
    std::memcpy(parms + m_off.offCmd_WorldCtx, &world, sizeof(uintptr_t));
    std::memcpy(parms + m_off.offCmd_Command, &fstr, sizeof(FStringView));
    if (m_off.offCmd_Player >= 0) std::memcpy(parms + m_off.offCmd_Player, &pc, sizeof(uintptr_t));
    mt::api->process_event(m_off.cKismetSystemCDO, m_off.fnExecConsole, parms);
}

void UEBridge::AddVehicleAccelForce(uintptr_t vehicle, Vec3 accelCmS2) const {
    if (!vehicle || !m_off.fnAddForce || m_off.offForce_Vec < 0 || m_off.actor_RootComp < 0) return;
    uintptr_t root = mt::get<uintptr_t>(vehicle + m_off.actor_RootComp, 0);
    if (!root) return;

    alignas(16) unsigned char parms[0x40] = {};
    double fVec[3] = { (double)accelCmS2.x, (double)accelCmS2.y, (double)accelCmS2.z };
    std::memcpy(parms + m_off.offForce_Vec, fVec, sizeof(fVec));
    if (m_off.offForce_Accel >= 0) parms[m_off.offForce_Accel] = 1; // bAccelChange = true (mass-independent)
    mt::api->process_event(root, m_off.fnAddForce, parms);
}

void UEBridge::PayFine(int64_t money, const wchar_t* reasonKey) const {
    uintptr_t pc = m_localPC.load(std::memory_order_relaxed);
    if (!pc || !m_off.fnPayFine || m_off.offFine_Money < 0) return;

    alignas(16) unsigned char parms[0x50] = {};
    std::memcpy(parms + m_off.offFine_Money, &money, sizeof(int64_t));
    const wchar_t* ns = L"";
    const wchar_t* key = reasonKey ? reasonKey : L"Pursuit";
    int32_t keyLen = (int32_t)std::wcslen(key) + 1;
    FStringView nsStr{ ns, 0, 0 };
    FStringView keyStr{ key, keyLen, keyLen };
    if (m_off.offFine_Ns >= 0) std::memcpy(parms + m_off.offFine_Ns, &nsStr, sizeof(FStringView));
    if (m_off.offFine_Key >= 0) std::memcpy(parms + m_off.offFine_Key, &keyStr, sizeof(FStringView));
    mt::api->process_event(pc, m_off.fnPayFine, parms);
}

void UEBridge::PlayDispatchVoice(uint8_t voiceLineType) const {
    uintptr_t pol = m_policeSystem.load(std::memory_order_relaxed);
    if (!pol || !m_off.fnDispatchVoice || m_off.offVoice_Type < 0) return;
    unsigned char parms[0x10] = {};
    parms[m_off.offVoice_Type] = voiceLineType;
    mt::api->process_event(pol, m_off.fnDispatchVoice, parms);
}

bool UEBridge::PaintVehicleBlack(uintptr_t vehicle) const {
    if (!vehicle || !m_off.coreReady || m_off.vehicle_Customization < 0) return false;
    int offBodyColors = (m_off.cust_BodyColors >= 0) ? m_off.cust_BodyColors : 0x08;
    int stride = (m_off.custColor_Stride >= 0x14) ? m_off.custColor_Stride : 0x14;
    uintptr_t bodyColorsArr = vehicle + m_off.vehicle_Customization + offBodyColors;
    uintptr_t data = mt::get<uintptr_t>(bodyColorsArr + 0x00, 0);
    int32_t num = mt::get<int32_t>(bodyColorsArr + 0x08, 0);
    if (!data || num <= 0 || num > 16) {
        return false;
    }

    const uint8_t obsidianBGRA[4] = { 12, 12, 14, 255 };
    const float metallic = 0.25f;
    const float roughness = 0.22f;
    for (int32_t i = 0; i < num; ++i) {
        uintptr_t entry = data + (uintptr_t)i * (uintptr_t)stride;
        mt::wr(entry + 0x08, obsidianBGRA, 4);
        mt::wr(entry + 0x0C, &metallic, sizeof(float));
        mt::wr(entry + 0x10, &roughness, sizeof(float));
    }

    if (m_off.fnOnRepCustomization) {
        unsigned char empty[8] = {};
        mt::api->process_event(vehicle, m_off.fnOnRepCustomization, empty);
    }
    return true;
}

uint64_t UEBridge::MakeFName(const wchar_t* nameStr) const {
    if (!nameStr || !*nameStr || !m_off.cKismetStringCDO || !m_off.fnConvStringToName ||
        m_off.offCSN_In < 0 || m_off.offCSN_Ret < 0) {
        return 0;
    }
    int32_t len = (int32_t)std::wcslen(nameStr) + 1;
    FStringView fstr{ nameStr, len, len };
    alignas(16) unsigned char parms[0x30] = {};
    std::memcpy(parms + m_off.offCSN_In, &fstr, sizeof(FStringView));
    mt::api->process_event(m_off.cKismetStringCDO, m_off.fnConvStringToName, parms);
    uint64_t outName = 0;
    std::memcpy(&outName, parms + m_off.offCSN_Ret, sizeof(uint64_t));
    return outName;
}

uintptr_t UEBridge::LoadSoftAssetBlocking(const void* softObjPtrBytes) const {
    if (!softObjPtrBytes || !m_off.cKismetSystemCDO || !m_off.fnLoadAssetBlocking ||
        m_off.offLAB_Asset < 0 || m_off.offLAB_Ret < 0) {
        return 0;
    }
    alignas(16) unsigned char parms[0x50] = {};
    std::memcpy(parms + m_off.offLAB_Asset, softObjPtrBytes, 0x28);
    mt::api->process_event(m_off.cKismetSystemCDO, m_off.fnLoadAssetBlocking, parms);
    uintptr_t asset = 0;
    std::memcpy(&asset, parms + m_off.offLAB_Ret, sizeof(uintptr_t));
    if (asset) mt::rooted(asset);
    return asset;
}

bool UEBridge::ApplyUndercoverLook(uintptr_t vehicle, bool isDuro) const {
    if (!vehicle || !m_off.coreReady || !m_off.cVehicle || !mt::api->is_a(mt::classOf(vehicle), m_off.cVehicle)) {
        return false;
    }

    // 1. Clear Net_Decal.DecalLayers + OnRep_Decal()
    if (m_off.vehicle_NetDecal >= 0 && m_off.decal_DecalLayers >= 0) {
        uintptr_t layersArr = vehicle + m_off.vehicle_NetDecal + m_off.decal_DecalLayers;
        int32_t numLayers = mt::get<int32_t>(layersArr + 0x08, 0);
        if (numLayers > 0 && numLayers <= 128) {
            int32_t zero = 0;
            mt::wr(layersArr + 0x08, &zero, sizeof(int32_t));
            if (m_off.fnOnRepDecal) {
                unsigned char empty[8] = {};
                mt::api->process_event(vehicle, m_off.fnOnRepDecal, empty);
            }
        }
    }

    // 2. Strip Muhan_Police livery by swapping M_Muhan_Police -> civilian Muhan_C's clean M_Body
    uintptr_t mesh = (m_off.vehicle_Mesh >= 0) ? mt::get<uintptr_t>(vehicle + m_off.vehicle_Mesh, 0) : 0;
    if (!isDuro) {
        if (m_off.vehicle_Customization >= 0 && m_off.cust_BodyMaterialIndex >= 0) {
            int32_t zeroIdx = 0;
            mt::wr(vehicle + m_off.vehicle_Customization + m_off.cust_BodyMaterialIndex, &zeroIdx, sizeof(int32_t));
        }

        uintptr_t cleanMat = 0;
        ResolveMuhanCivClass();
        uintptr_t cdoMuhanCiv = mt::api->find_object("Muhan_C", "Default__Muhan_C", "/Game/Cars/Models/Muhan/Muhan");
        if (!cdoMuhanCiv) cdoMuhanCiv = mt::api->find_object("Muhan_C", "Default__Muhan_C", nullptr);
        if (cdoMuhanCiv) {
            if (m_off.vehicle_BodyMaterials >= 0) {
                uintptr_t d = mt::get<uintptr_t>(cdoMuhanCiv + m_off.vehicle_BodyMaterials + 0x00, 0);
                int32_t n = mt::get<int32_t>(cdoMuhanCiv + m_off.vehicle_BodyMaterials + 0x08, 0);
                if (d && n > 0 && n <= 32) cleanMat = mt::get<uintptr_t>(d, 0);
            }
            if (!cleanMat && m_off.vehicle_BodyMaterialList >= 0 && m_off.bodyMat_Material >= 0) {
                uintptr_t d = mt::get<uintptr_t>(cdoMuhanCiv + m_off.vehicle_BodyMaterialList + 0x00, 0);
                int32_t n = mt::get<int32_t>(cdoMuhanCiv + m_off.vehicle_BodyMaterialList + 0x08, 0);
                if (d && n > 0 && n <= 32) cleanMat = mt::get<uintptr_t>(d + m_off.bodyMat_Material, 0);
            }
            if (!cleanMat && m_off.vehicle_Mesh >= 0 && m_off.fnGetMaterial && m_off.offGetMat_Idx >= 0 && m_off.offGetMat_Ret >= 0) {
                uintptr_t civMesh = mt::get<uintptr_t>(cdoMuhanCiv + m_off.vehicle_Mesh, 0);
                if (civMesh) {
                    alignas(16) unsigned char gm[0x20] = {};
                    int32_t idx0 = 0;
                    std::memcpy(gm + m_off.offGetMat_Idx, &idx0, sizeof(int32_t));
                    mt::api->process_event(civMesh, m_off.fnGetMaterial, gm);
                    std::memcpy(&cleanMat, gm + m_off.offGetMat_Ret, sizeof(uintptr_t));
                }
            }
        }
        if (!cleanMat) cleanMat = mt::api->find_object("Material", "M_Body", nullptr);

        if (mesh && cleanMat && m_off.fnGetNumMaterials && m_off.offGetNumMat_Ret >= 0 &&
            m_off.fnGetMaterial && m_off.offGetMat_Idx >= 0 && m_off.offGetMat_Ret >= 0 &&
            m_off.fnSetMaterial && m_off.offSetMat_Idx >= 0 && m_off.offSetMat_Mat >= 0) {
            alignas(16) unsigned char nm[0x10] = {};
            mt::api->process_event(mesh, m_off.fnGetNumMaterials, nm);
            int32_t matCnt = 0;
            std::memcpy(&matCnt, nm + m_off.offGetNumMat_Ret, sizeof(int32_t));
            int32_t scanCnt = (matCnt > 16) ? 16 : matCnt;
            for (int32_t i = 0; i < scanCnt; ++i) {
                alignas(16) unsigned char gm[0x20] = {};
                std::memcpy(gm + m_off.offGetMat_Idx, &i, sizeof(int32_t));
                mt::api->process_event(mesh, m_off.fnGetMaterial, gm);
                uintptr_t curMat = 0;
                std::memcpy(&curMat, gm + m_off.offGetMat_Ret, sizeof(uintptr_t));
                if (!curMat) continue;
                std::string mName = ToLowerAscii(mt::objName(curMat));
                if (mName.find("muhan_police") != std::string::npos || mName.find("m_police") != std::string::npos) {
                    alignas(16) unsigned char sm[0x20] = {};
                    std::memcpy(sm + m_off.offSetMat_Idx, &i, sizeof(int32_t));
                    std::memcpy(sm + m_off.offSetMat_Mat, &cleanMat, sizeof(uintptr_t));
                    mt::api->process_event(mesh, m_off.fnSetMaterial, sm);
                }
            }
        }
    }

    // 3. Paint body obsidian black
    bool painted = PaintVehicleBlack(vehicle);

    // 4. Black tinted windows (InternalWindowMaterials + Mesh Window/Glass slots)
    const uint64_t fnColor = MakeFName(L"Color");
    const uint64_t fnBaseColor = MakeFName(L"BaseColor");
    const uint64_t fnTint = MakeFName(L"Tint");
    const uint64_t fnOpacity = MakeFName(L"Opacity");
    const uint64_t fnAlpha = MakeFName(L"Alpha");

    auto tintMID = [&](uintptr_t mid) {
        if (!mid || !m_off.cMaterialInstanceDynamic || !mt::api->is_a(mt::classOf(mid), m_off.cMaterialInstanceDynamic)) {
            return false;
        }
        const FLinearColor darkTint{ 0.02f, 0.02f, 0.02f, 0.96f };
        if (m_off.fnMIDSetVector && m_off.offMIDVec_Name >= 0 && m_off.offMIDVec_Val >= 0) {
            const uint64_t vecNames[3] = { fnColor, fnBaseColor, fnTint };
            for (uint64_t n : vecNames) {
                if (!n) continue;
                alignas(16) unsigned char vp[0x30] = {};
                std::memcpy(vp + m_off.offMIDVec_Name, &n, sizeof(uint64_t));
                std::memcpy(vp + m_off.offMIDVec_Val, &darkTint, sizeof(FLinearColor));
                mt::api->process_event(mid, m_off.fnMIDSetVector, vp);
            }
        }
        if (m_off.fnMIDSetScalar && m_off.offMIDSca_Name >= 0 && m_off.offMIDSca_Val >= 0) {
            const float darkAlpha = 0.94f;
            const uint64_t scaNames[3] = { fnOpacity, fnAlpha, fnTint };
            for (uint64_t n : scaNames) {
                if (!n) continue;
                alignas(16) unsigned char sp[0x20] = {};
                std::memcpy(sp + m_off.offMIDSca_Name, &n, sizeof(uint64_t));
                std::memcpy(sp + m_off.offMIDSca_Val, &darkAlpha, sizeof(float));
                mt::api->process_event(mid, m_off.fnMIDSetScalar, sp);
            }
        }
        return true;
    };

    int tintedCount = 0;
    if (m_off.vehicle_InternalWindowMaterials >= 0) {
        uintptr_t wData = mt::get<uintptr_t>(vehicle + m_off.vehicle_InternalWindowMaterials + 0x00, 0);
        int32_t wNum = mt::get<int32_t>(vehicle + m_off.vehicle_InternalWindowMaterials + 0x08, 0);
        if (wData && wNum > 0 && wNum <= 32) {
            for (int32_t i = 0; i < wNum; ++i) {
                uintptr_t mid = mt::get<uintptr_t>(wData + (uintptr_t)i * sizeof(uintptr_t), 0);
                if (tintMID(mid)) ++tintedCount;
            }
        }
    }

    if (mesh && m_off.fnGetNumMaterials && m_off.offGetNumMat_Ret >= 0 &&
        m_off.fnGetMaterial && m_off.offGetMat_Idx >= 0 && m_off.offGetMat_Ret >= 0) {
        int32_t winSlotIdx = -1, winIntSlotIdx = -1;
        if (m_off.fnGetMaterialIndex && m_off.offGetMatIdx_Name >= 0 && m_off.offGetMatIdx_Ret >= 0) {
            uint64_t nWin = MakeFName(L"Window");
            uint64_t nWinInt = MakeFName(L"Window_Internal");
            if (nWin) {
                alignas(16) unsigned char gp[0x18] = {};
                std::memcpy(gp + m_off.offGetMatIdx_Name, &nWin, sizeof(uint64_t));
                mt::api->process_event(mesh, m_off.fnGetMaterialIndex, gp);
                std::memcpy(&winSlotIdx, gp + m_off.offGetMatIdx_Ret, sizeof(int32_t));
            }
            if (nWinInt) {
                alignas(16) unsigned char gp[0x18] = {};
                std::memcpy(gp + m_off.offGetMatIdx_Name, &nWinInt, sizeof(uint64_t));
                mt::api->process_event(mesh, m_off.fnGetMaterialIndex, gp);
                std::memcpy(&winIntSlotIdx, gp + m_off.offGetMatIdx_Ret, sizeof(int32_t));
            }
        }

        alignas(16) unsigned char nm[0x10] = {};
        mt::api->process_event(mesh, m_off.fnGetNumMaterials, nm);
        int32_t matCnt = 0;
        std::memcpy(&matCnt, nm + m_off.offGetNumMat_Ret, sizeof(int32_t));
        int32_t scanCnt = (matCnt > 16) ? 16 : matCnt;
        for (int32_t i = 0; i < scanCnt; ++i) {
            alignas(16) unsigned char gm[0x20] = {};
            std::memcpy(gm + m_off.offGetMat_Idx, &i, sizeof(int32_t));
            mt::api->process_event(mesh, m_off.fnGetMaterial, gm);
            uintptr_t curMat = 0;
            std::memcpy(&curMat, gm + m_off.offGetMat_Ret, sizeof(uintptr_t));
            if (!curMat) continue;

            std::string mName = ToLowerAscii(mt::objName(curMat));
            bool isWin = (i == winSlotIdx || i == winIntSlotIdx ||
                          mName.find("glass") != std::string::npos ||
                          mName.find("window") != std::string::npos);
            if (!isWin) continue;

            if (m_off.cMaterialInstanceDynamic && mt::api->is_a(mt::classOf(curMat), m_off.cMaterialInstanceDynamic)) {
                if (tintMID(curMat)) ++tintedCount;
            } else if (m_off.fnCreateAndSetMIDFromMat && m_off.offCSMID_Idx >= 0 &&
                       m_off.offCSMID_Parent >= 0 && m_off.offCSMID_Ret >= 0) {
                alignas(16) unsigned char cm[0x28] = {};
                std::memcpy(cm + m_off.offCSMID_Idx, &i, sizeof(int32_t));
                std::memcpy(cm + m_off.offCSMID_Parent, &curMat, sizeof(uintptr_t));
                mt::api->process_event(mesh, m_off.fnCreateAndSetMIDFromMat, cm);
                uintptr_t newMid = 0;
                std::memcpy(&newMid, cm + m_off.offCSMID_Ret, sizeof(uintptr_t));
                if (tintMID(newMid)) ++tintedCount;
            }
        }
    }

    if (!m_loggedWindowParamDiscovery.exchange(true, std::memory_order_relaxed)) {
        MT_LOG("UEBridge::ApplyUndercoverLook first run: veh=%p isDuro=%d painted=%d tintedWindows=%d",
               (void*)vehicle, (int)isDuro, (int)painted, tintedCount);
    }
    return painted;
}

void UEBridge::EnsurePartCatalogScanned() {
    if (m_partCatalog.scanned) return;
    if (!m_off.coreReady || m_off.world_OwningGameInstance < 0 || m_off.gi_GameResource < 0 ||
        m_off.gr_VehicleParts < 0 || m_off.dt_RowMap < 0 || m_off.partRow_PartType < 0) {
        return;
    }

    uintptr_t world = m_world.load(std::memory_order_relaxed);
    if (!world) return;
    uintptr_t gi = mt::get<uintptr_t>(world + m_off.world_OwningGameInstance, 0);
    if (!gi || !m_off.cMTGameInstance || !mt::api->is_a(mt::classOf(gi), m_off.cMTGameInstance)) return;
    uintptr_t gr = mt::get<uintptr_t>(gi + m_off.gi_GameResource, 0);
    if (!gr) return;
    uintptr_t dt = mt::get<uintptr_t>(gr + m_off.gr_VehicleParts, 0);
    if (!dt) return;

    int rowCount = 0;
    WalkTMap(dt + m_off.dt_RowMap, 0x18, 8192, [&](uintptr_t elemAddr) -> bool {
        uint64_t rowKey = mt::get<uint64_t>(elemAddr + 0x00, 0);
        uintptr_t rowPtr = mt::get<uintptr_t>(elemAddr + 0x08, 0);
        if (!rowKey || !rowPtr) return true;
        uint8_t partType = 0;
        if (!mt::rd(rowPtr + m_off.partRow_PartType, &partType, 1)) return true;
        ++rowCount;

        std::string keyLow = ToLowerAscii(mt::fname(elemAddr));

        switch (partType) {
            case 13: { // AntiRollBar
                if (m_off.partRow_AntiRollBar >= 0 && m_off.partArb_Mult >= 0) {
                    float mult = mt::get<float>(rowPtr + m_off.partRow_AntiRollBar + m_off.partArb_Mult, 1.0f);
                    if (mult >= 1.45f && mult <= 1.55f && !m_partCatalog.arb150Key) {
                        m_partCatalog.arb150Key = rowKey;
                    }
                } else if (keyLow.find("150") != std::string::npos && !m_partCatalog.arb150Key) {
                    m_partCatalog.arb150Key = rowKey;
                }
                break;
            }
            case 10: { // Suspension_Spring
                float mult = (m_off.partRow_Spring >= 0 && m_off.partSpring_Mult >= 0)
                                 ? mt::get<float>(rowPtr + m_off.partRow_Spring + m_off.partSpring_Mult, 1.0f)
                                 : 1.0f;
                if (((mult >= 1.95f && mult <= 2.10f) || keyLow.find("200") != std::string::npos) &&
                    !m_partCatalog.spring200Key) {
                    m_partCatalog.spring200Key = rowKey;
                }
                break;
            }
            case 11: { // Suspension_Damper
                float bMult = (m_off.partRow_Damper >= 0 && m_off.partDamper_BoundMult >= 0)
                                  ? mt::get<float>(rowPtr + m_off.partRow_Damper + m_off.partDamper_BoundMult, 1.0f)
                                  : 1.0f;
                if (((bMult >= 1.95f && bMult <= 2.10f) || keyLow.find("200") != std::string::npos) &&
                    !m_partCatalog.damper200Key) {
                    m_partCatalog.damper200Key = rowKey;
                }
                break;
            }
            case 7: { // CoolantRadiator
                if (m_off.partRow_CoolantRadiator >= 0 && m_off.radiator_CoolingPower >= 0) {
                    float cp = mt::get<float>(rowPtr + m_off.partRow_CoolantRadiator + m_off.radiator_CoolingPower, 0.0f);
                    if (cp > m_partCatalog.largeRadCoolingPower) {
                        m_partCatalog.largeRadCoolingPower = cp;
                        m_partCatalog.largeRadKey = rowKey;
                    }
                } else if (keyLow.find("large") != std::string::npos && !m_partCatalog.largeRadKey) {
                    m_partCatalog.largeRadKey = rowKey;
                }
                break;
            }
            case 2: { // Engine
                bool match = (keyLow.find("320hp") != std::string::npos ||
                              keyLow.find("fordsmalblock302_v8_5l_320") != std::string::npos ||
                              (keyLow.find("v8") != std::string::npos && keyLow.find("320") != std::string::npos));
                if (!match && m_off.partRow_EngineAsset >= 0) {
                    std::string assetPkg = ToLowerAscii(mt::fname(rowPtr + m_off.partRow_EngineAsset + 0x08));
                    if (assetPkg.find("320hp") != std::string::npos) match = true;
                }
                if (match && !m_partCatalog.v8EngineKey) {
                    m_partCatalog.v8EngineKey = rowKey;
                    if (m_off.partRow_EngineAsset >= 0) {
                        m_partCatalog.v8EngineAsset = LoadSoftAssetBlocking((const void*)(rowPtr + m_off.partRow_EngineAsset));
                    }
                }
                break;
            }
            case 8: { // Turbocharger
                if (m_off.partRow_Turbocharger >= 0) {
                    uint8_t valid = (m_off.turbo_bIsValid >= 0)
                                        ? mt::get<uint8_t>(rowPtr + m_off.partRow_Turbocharger + m_off.turbo_bIsValid, 0)
                                        : 1;
                    if (valid) {
                        bool isStg1 = (keyLow.find("stage1") != std::string::npos ||
                                       keyLow.find("stage_1") != std::string::npos ||
                                       keyLow.find("turbo_1") != std::string::npos);
                        if (isStg1 || !m_partCatalog.turboStage1Key) {
                            m_partCatalog.turboStage1Key = rowKey;
                            mt::rd(rowPtr + m_off.partRow_Turbocharger, m_partCatalog.turboStructBytes, 0x3C);
                            m_partCatalog.hasTurboStruct = true;
                        }
                    }
                }
                break;
            }
            case 9: { // Tire
                bool isKm2 = (keyLow.find("km-2") != std::string::npos || keyLow.find("km2") != std::string::npos);
                bool isPerf = (keyLow.find("performance") != std::string::npos);
                if (isKm2 || (isPerf && !m_partCatalog.km2TireKey)) {
                    m_partCatalog.km2TireKey = rowKey;
                    if (m_off.partRow_Tire >= 0 && m_off.partTire_Asset >= 0) {
                        m_partCatalog.perfTireAsset = LoadSoftAssetBlocking(
                            (const void*)(rowPtr + m_off.partRow_Tire + m_off.partTire_Asset));
                    }
                }
                break;
            }
            case 4: { // LSD
                bool is15 = (keyLow.find("1-5way") != std::string::npos || keyLow.find("1.5") != std::string::npos ||
                             keyLow.find("50_30") != std::string::npos);
                bool is2  = (keyLow.find("2way") != std::string::npos || keyLow.find("100") != std::string::npos);
                bool is1  = (!is15 && !is2 && (keyLow.find("1way") != std::string::npos || keyLow.find("50") != std::string::npos));
                if (is15 && !m_partCatalog.lsd15WayKey) {
                    m_partCatalog.lsd15WayKey = rowKey;
                    if (m_off.partRow_LSDAsset >= 0) {
                        m_partCatalog.lsd15WayAsset = LoadSoftAssetBlocking((const void*)(rowPtr + m_off.partRow_LSDAsset));
                    }
                } else if (is2 && !m_partCatalog.lsd2WayKey) {
                    m_partCatalog.lsd2WayKey = rowKey;
                    if (m_off.partRow_LSDAsset >= 0) {
                        m_partCatalog.lsd2WayAsset = LoadSoftAssetBlocking((const void*)(rowPtr + m_off.partRow_LSDAsset));
                    }
                } else if (is1 && !m_partCatalog.lsd1WayKey) {
                    m_partCatalog.lsd1WayKey = rowKey;
                    if (m_off.partRow_LSDAsset >= 0) {
                        m_partCatalog.lsd1WayAsset = LoadSoftAssetBlocking((const void*)(rowPtr + m_off.partRow_LSDAsset));
                    }
                }
                break;
            }
            case 43: { // Bullbar
                bool forMuhan = (keyLow.find("muhan") != std::string::npos);
                bool forDuro  = (keyLow.find("duro") != std::string::npos);
                if (!forMuhan && !forDuro && m_off.partRow_VehicleKeys >= 0) {
                    uintptr_t vkData = mt::get<uintptr_t>(rowPtr + m_off.partRow_VehicleKeys + 0x00, 0);
                    int32_t vkNum = mt::get<int32_t>(rowPtr + m_off.partRow_VehicleKeys + 0x08, 0);
                    if (vkData && vkNum > 0 && vkNum <= 32) {
                        for (int32_t vi = 0; vi < vkNum; ++vi) {
                            std::string vk = ToLowerAscii(mt::fname(vkData + (uintptr_t)vi * 8));
                            if (vk.find("muhan") != std::string::npos) forMuhan = true;
                            if (vk.find("duro") != std::string::npos) forDuro = true;
                        }
                    }
                }
                if (forMuhan && !m_partCatalog.muhanBullbarKey) m_partCatalog.muhanBullbarKey = rowKey;
                if (forDuro && !m_partCatalog.duroBullbarKey) m_partCatalog.duroBullbarKey = rowKey;
                break;
            }
            default:
                break;
        }
        return true;
    });

    if (rowCount > 0) {
        m_partCatalog.scanned = true;
        if (!m_partCatalog.v8EngineAsset) {
            m_partCatalog.v8EngineAsset = mt::api->find_object(
                "MHEngineDataAsset", "FordSmalBlock302_V8_5L_320HP", "/Game/Cars/Parts/Engine/FordSmalBlock302_V8_5L_320HP");
        }
        if (!m_partCatalog.perfTireAsset) {
            m_partCatalog.perfTireAsset = mt::api->find_object(
                "MTTirePhysicsDataAsset", "PerformanceTire_45", "/Game/Cars/Parts/Tire/PerformanceTire_45");
        }
        if (!m_partCatalog.lsd15WayAsset) {
            m_partCatalog.lsd15WayAsset = mt::api->find_object(
                "MTLSDDataAsset", "1-5WayClutchPackLSD_50_30", "/Game/Cars/Parts/LSD/1-5WayClutchPackLSD_50_30");
        }
        if (!m_partCatalog.lsd2WayAsset) {
            m_partCatalog.lsd2WayAsset = mt::api->find_object(
                "MTLSDDataAsset", "2WayClutchPackLSD_100", "/Game/Cars/Parts/LSD/2WayClutchPackLSD_100");
        }
        if (!m_partCatalog.lsd1WayAsset) {
            m_partCatalog.lsd1WayAsset = mt::api->find_object(
                "MTLSDDataAsset", "1WayClutchPackLSD_50", "/Game/Cars/Parts/LSD/1WayClutchPackLSD_50");
        }
        MT_LOG("UEBridge::VehicleParts scanned (%d rows): ARB=%llX Spr=%llX Dmp=%llX Rad=%llX Eng=%llX Trb=%llX Tire=%llX LSD15=%llX LSD2=%llX LSD1=%llX BullM=%llX BullD=%llX",
               rowCount,
               (unsigned long long)m_partCatalog.arb150Key,
               (unsigned long long)m_partCatalog.spring200Key,
               (unsigned long long)m_partCatalog.damper200Key,
               (unsigned long long)m_partCatalog.largeRadKey,
               (unsigned long long)m_partCatalog.v8EngineKey,
               (unsigned long long)m_partCatalog.turboStage1Key,
               (unsigned long long)m_partCatalog.km2TireKey,
               (unsigned long long)m_partCatalog.lsd15WayKey,
               (unsigned long long)m_partCatalog.lsd2WayKey,
               (unsigned long long)m_partCatalog.lsd1WayKey,
               (unsigned long long)m_partCatalog.muhanBullbarKey,
               (unsigned long long)m_partCatalog.duroBullbarKey);
    }
}

bool UEBridge::IsVehiclePretuned(uintptr_t vehicle) const {
    if (!vehicle) return false;
    for (uintptr_t v : m_pretunedVehicles) {
        if (v == vehicle) return true;
    }
    return false;
}

bool UEBridge::ApplyChassisPretuning(uintptr_t vehicle) {
    if (!vehicle || !m_off.coreReady || !m_off.cVehicle || !mt::api->is_a(mt::classOf(vehicle), m_off.cVehicle)) {
        return false;
    }
    if (IsVehiclePretuned(vehicle)) return true;

    EnsurePartCatalogScanned();
    if (!m_partCatalog.scanned) return false;

    // Register in fixed-size pretuned tracker (pruning stale/destroyed entries if full)
    size_t emptyIdx = kMaxPretunedVehicles;
    for (size_t i = 0; i < kMaxPretunedVehicles; ++i) {
        if (m_pretunedVehicles[i] == 0 && emptyIdx == kMaxPretunedVehicles) {
            emptyIdx = i;
        } else if (m_pretunedVehicles[i] != 0) {
            uintptr_t c = mt::classOf(m_pretunedVehicles[i]);
            bool dead = (!c || IsActorBeingDestroyed(m_pretunedVehicles[i]));
            if (dead) {
                m_pretunedVehicles[i] = 0;
                if (emptyIdx == kMaxPretunedVehicles) emptyIdx = i;
            }
        }
    }
    if (emptyIdx < kMaxPretunedVehicles) m_pretunedVehicles[emptyIdx] = vehicle;
    else m_pretunedVehicles[0] = vehicle;

    std::string clsLow = ToLowerAscii(mt::objName(mt::classOf(vehicle)));
    bool isZydro = (clsLow.find("zydro") != std::string::npos);
    bool isNuke  = (clsLow.find("nuke") != std::string::npos);
    bool isMuhan = (clsLow.find("muhan") != std::string::npos);
    bool isDuro  = (clsLow.find("duro") != std::string::npos);

    int32_t wheelCnt = 4;
    if (m_off.vehicle_Wheels >= 0) {
        int32_t wn = mt::get<int32_t>(vehicle + m_off.vehicle_Wheels + 0x08, 4);
        if (wn >= 2 && wn <= 12) wheelCnt = wn;
    }
    int32_t diffCnt = 1;
    if (m_off.vehicle_Differentials >= 0) {
        int32_t dn = mt::get<int32_t>(vehicle + m_off.vehicle_Differentials + 0x08, 1);
        if (dn >= 1 && dn <= 4) diffCnt = dn;
    }

    struct SlotKeyTarget { uint16_t slot; uint64_t key; };
    std::vector<SlotKeyTarget> targets;
    targets.reserve(20);

    if (m_partCatalog.arb150Key) targets.push_back({ 167, m_partCatalog.arb150Key }); // AntiRollBar0
    if (m_partCatalog.largeRadKey) targets.push_back({ 6, m_partCatalog.largeRadKey }); // CoolantRadiator
    if (!isZydro) {
        if (m_partCatalog.v8EngineKey) targets.push_back({ 2, m_partCatalog.v8EngineKey }); // Engine
        if (m_partCatalog.turboStage1Key) targets.push_back({ 7, m_partCatalog.turboStage1Key }); // Turbocharger
    }
    for (int32_t i = 0; i < wheelCnt && i < 4; ++i) {
        if (m_partCatalog.spring200Key) targets.push_back({ (uint16_t)(104 + i), m_partCatalog.spring200Key });
        if (m_partCatalog.damper200Key) targets.push_back({ (uint16_t)(125 + i), m_partCatalog.damper200Key });
        if (m_partCatalog.km2TireKey)   targets.push_back({ (uint16_t)(19 + i),  m_partCatalog.km2TireKey });
    }
    if (isMuhan) {
        if (m_partCatalog.lsd2WayKey) targets.push_back({ 8, m_partCatalog.lsd2WayKey }); // LSD0 (Center)
        if (m_partCatalog.lsd1WayKey && diffCnt >= 2) targets.push_back({ 9, m_partCatalog.lsd1WayKey });
        if (m_partCatalog.lsd1WayKey && diffCnt >= 3) targets.push_back({ 10, m_partCatalog.lsd1WayKey });
        if (m_partCatalog.muhanBullbarKey) targets.push_back({ 216, m_partCatalog.muhanBullbarKey }); // Bullbar
    } else if (isDuro) {
        for (int32_t i = 0; i < diffCnt && i < 2; ++i) {
            if (m_partCatalog.lsd15WayKey) targets.push_back({ (uint16_t)(8 + i), m_partCatalog.lsd15WayKey });
        }
        if (m_partCatalog.duroBullbarKey) targets.push_back({ 216, m_partCatalog.duroBullbarKey }); // Bullbar
    } else {
        if (m_partCatalog.lsd15WayKey) targets.push_back({ 8, m_partCatalog.lsd15WayKey });
    }

    // Skip fake-TArray ServerSetParts RPC (passing a std::vector buffer as a UE TArray risks heap corruption
    // and strips custom part FloatValues/Int64Values). Apply safe direct per-component tuning below instead.
    int appliedServerCount = 0;
    (void)targets;

    auto hasSlotKeyInNetParts = [&](uint16_t slot, uint64_t key) -> bool {
        if (!key || m_off.vehicle_NetParts < 0 || m_off.part_Slot < 0 || m_off.part_Key < 0) return false;
        uintptr_t pData = mt::get<uintptr_t>(vehicle + m_off.vehicle_NetParts + 0x00, 0);
        int32_t pNum = mt::get<int32_t>(vehicle + m_off.vehicle_NetParts + 0x08, 0);
        if (!pData || pNum <= 0 || pNum > 256) return false;
        for (int32_t i = 0; i < pNum; ++i) {
            uintptr_t e = pData + (uintptr_t)i * (uintptr_t)m_off.part_Stride;
            if (mt::get<uint16_t>(e + m_off.part_Slot, 0) == slot &&
                mt::get<uint64_t>(e + m_off.part_Key, 0) == key) {
                return true;
            }
        }
        return false;
    };

    bool arbLanded = hasSlotKeyInNetParts(167, m_partCatalog.arb150Key);
    bool sprLanded = hasSlotKeyInNetParts(104, m_partCatalog.spring200Key);
    bool dmpLanded = hasSlotKeyInNetParts(125, m_partCatalog.damper200Key);
    bool radLanded = hasSlotKeyInNetParts(6, m_partCatalog.largeRadKey);
    bool engLanded = isZydro || hasSlotKeyInNetParts(2, m_partCatalog.v8EngineKey);
    bool trbLanded = isZydro || hasSlotKeyInNetParts(7, m_partCatalog.turboStage1Key);
    bool tirLanded = hasSlotKeyInNetParts(19, m_partCatalog.km2TireKey);
    bool lsdLanded = hasSlotKeyInNetParts(8, isMuhan ? m_partCatalog.lsd2WayKey : m_partCatalog.lsd15WayKey);
    for (bool b : { arbLanded, sprLanded, dmpLanded, radLanded, engLanded, trbLanded, tirLanded, lsdLanded }) {
        if (b) ++appliedServerCount;
    }

    int fallbackCount = 0;
    // Safe one-time component tuning across all Anti-Roll Bars (front + rear, slight rear bias for crisp turn-in)
    if (!arbLanded && m_off.vehicle_AntiRollBars >= 0 && m_off.arb_SpringK >= 0 && m_off.arb_SpringD >= 0 && m_off.arb_Stride > 0) {
        uintptr_t aData = mt::get<uintptr_t>(vehicle + m_off.vehicle_AntiRollBars + 0x00, 0);
        int32_t aNum = mt::get<int32_t>(vehicle + m_off.vehicle_AntiRollBars + 0x08, 0);
        if (aData && aNum > 0 && aNum <= 8) {
            for (int32_t i = 0; i < aNum; ++i) {
                uintptr_t elem = aData + (uintptr_t)i * (uintptr_t)m_off.arb_Stride;
                float mult = (i == 0) ? 1.45f : 1.60f;
                float sk = mt::get<float>(elem + m_off.arb_SpringK, 0.0f) * mult;
                float sd = mt::get<float>(elem + m_off.arb_SpringD, 0.0f) * mult;
                if (sk > 0.0f) mt::wr(elem + m_off.arb_SpringK, &sk, sizeof(float));
                if (sd > 0.0f) mt::wr(elem + m_off.arb_SpringD, &sd, sizeof(float));
            }
            ++fallbackCount;
        }
    }

    if ((!sprLanded || !dmpLanded || !tirLanded) && m_off.vehicle_Wheels >= 0) {
        uintptr_t wData = mt::get<uintptr_t>(vehicle + m_off.vehicle_Wheels + 0x00, 0);
        int32_t wNum = mt::get<int32_t>(vehicle + m_off.vehicle_Wheels + 0x08, 0);
        if (wData && wNum > 0 && wNum <= 20) {
            for (int32_t i = 0; i < wNum; ++i) {
                uintptr_t w = mt::get<uintptr_t>(wData + (uintptr_t)i * sizeof(uintptr_t), 0);
                if (!w) continue;
                if (!sprLanded && m_off.wheel_SpringK >= 0) {
                    float k = mt::get<float>(w + m_off.wheel_SpringK, 0.0f) * 2.0f;
                    if (k > 0.0f) mt::wr(w + m_off.wheel_SpringK, &k, sizeof(float));
                }
                if (!dmpLanded && m_off.wheel_SpringBoundDamp >= 0 && m_off.wheel_SpringReboundDamp >= 0) {
                    float bd = mt::get<float>(w + m_off.wheel_SpringBoundDamp, 0.0f) * 2.0f;
                    float rd = mt::get<float>(w + m_off.wheel_SpringReboundDamp, 0.0f) * 2.0f;
                    if (bd > 0.0f) mt::wr(w + m_off.wheel_SpringBoundDamp, &bd, sizeof(float));
                    if (rd > 0.0f) mt::wr(w + m_off.wheel_SpringReboundDamp, &rd, sizeof(float));
                }
                if (!tirLanded && m_off.wheel_TirePhysicsData >= 0 && m_partCatalog.perfTireAsset) {
                    mt::wr(w + m_off.wheel_TirePhysicsData, &m_partCatalog.perfTireAsset, sizeof(uintptr_t));
                }
            }
            ++fallbackCount;
        }
    }

    uintptr_t eng = (m_off.vehicle_EngineComp >= 0) ? mt::get<uintptr_t>(vehicle + m_off.vehicle_EngineComp, 0) : 0;
    if (eng) {
        if (!radLanded && m_off.engine_CoolantRadiator >= 0 && m_off.radiator_CoolingPower >= 0) {
            uintptr_t radAddr = eng + m_off.engine_CoolantRadiator;
            float cp = mt::get<float>(radAddr + m_off.radiator_CoolingPower, 1.0f);
            float boosted = (std::max)(cp * 1.65f, 3.0f);
            mt::wr(radAddr + m_off.radiator_CoolingPower, &boosted, sizeof(float));
            if (m_off.radiator_CoolantWater >= 0) {
                float full = 14.0f;
                mt::wr(radAddr + m_off.radiator_CoolantWater, &full, sizeof(float));
            }
            ++fallbackCount;
        }
        // V7: Keep Nuke GT's stock high-revving engine intact; swap 5.0L V8 into standard sedans/SUVs
        if (!engLanded && !isZydro && !isNuke && m_off.engine_EngineData >= 0 && m_partCatalog.v8EngineAsset) {
            mt::wr(eng + m_off.engine_EngineData, &m_partCatalog.v8EngineAsset, sizeof(uintptr_t));
            ++fallbackCount;
        }
        if (!trbLanded && !isZydro && m_off.engine_Turbocharger >= 0 && m_partCatalog.hasTurboStruct) {
            uint8_t curValid = (m_off.turbo_bIsValid >= 0)
                                   ? mt::get<uint8_t>(eng + m_off.engine_Turbocharger + m_off.turbo_bIsValid, 0)
                                   : 0;
            if (!curValid) {
                mt::wr(eng + m_off.engine_Turbocharger, m_partCatalog.turboStructBytes, 0x3C);
                ++fallbackCount;
            }
        }
    }

    if (!lsdLanded && m_off.vehicle_Differentials >= 0 && m_off.diff_DataAsset >= 0) {
        uintptr_t dData = mt::get<uintptr_t>(vehicle + m_off.vehicle_Differentials + 0x00, 0);
        int32_t dNum = mt::get<int32_t>(vehicle + m_off.vehicle_Differentials + 0x08, 0);
        if (dData && dNum > 0 && dNum <= 8) {
            for (int32_t i = 0; i < dNum; ++i) {
                uintptr_t diff = mt::get<uintptr_t>(dData + (uintptr_t)i * sizeof(uintptr_t), 0);
                if (!diff) continue;
                uintptr_t targetLSD = m_partCatalog.lsd15WayAsset;
                if (isMuhan) {
                    std::string dName = ToLowerAscii(mt::objName(diff));
                    bool isCenter = (dName.find("center") != std::string::npos || dName.find("mid") != std::string::npos) &&
                                    (dName.find("front") == std::string::npos && dName.find("rear") == std::string::npos);
                    if (!isCenter && dNum >= 3 && i == 0 &&
                        dName.find("front") == std::string::npos && dName.find("rear") == std::string::npos) {
                        isCenter = true;
                    }
                    targetLSD = isCenter ? m_partCatalog.lsd2WayAsset : m_partCatalog.lsd1WayAsset;
                }
                if (targetLSD) mt::wr(diff + m_off.diff_DataAsset, &targetLSD, sizeof(uintptr_t));
            }
            ++fallbackCount;
        }
    }

    MT_LOG("UEBridge::ApplyChassisPretuning veh=%p (%s) srv=%d/8 fallback=%d zydro=%d",
           (void*)vehicle, clsLow.c_str(), appliedServerCount, fallbackCount, (int)isZydro);
    return true;
}

void UEBridge::DumpPoliceChassisSpecs() const {
    if (!m_off.coreReady) return;
    struct SpecTarget {
        const char* clsName;
        const char* cdoName;
        const char* pkgPath;
    };
    static const SpecTarget kTargets[] = {
        { "Zydro_Police_C",       "Default__Zydro_Police_C",       "/Game/Cars/Models/Zydro/Zydro_Police" },
        { "Police_C",             "Default__Police_C",             "/Game/Cars/Models/Police/Police" },
        { "Elisa_Police_C",       "Default__Elisa_Police_C",       "/Game/Cars/Models/Elisa/Elisa_Police" },
        { "PoliceInterceptor1_C", "Default__PoliceInterceptor1_C", "/Game/Cars/Models/PoliceInterceptor1/PoliceInterceptor1" },
        { "Muhan_Police_C",       "Default__Muhan_Police_C",       "/Game/Cars/Models/Muhan/Muhan_Police" },
        { "Duro_C",               "Default__Duro_C",               "/Game/Cars/Models/Duro/Duro" }
    };

    for (const auto& t : kTargets) {
        uintptr_t cdo = mt::api->find_object(t.clsName, t.cdoName, t.pkgPath);
        if (!cdo) cdo = mt::api->find_object(t.clsName, t.cdoName, nullptr);
        if (!cdo) {
            MT_LOG("CHASSIS_SPEC %s: not loaded in memory yet", t.clsName);
            continue;
        }

        float optSlip = (m_off.vehicle_OptimalSlip >= 0) ? mt::get<float>(cdo + m_off.vehicle_OptimalSlip, 0.0f) : -1.0f;
        float limLatG = (m_off.vehicle_LimitSteerByLatG >= 0) ? mt::get<float>(cdo + m_off.vehicle_LimitSteerByLatG, 0.0f) : -1.0f;
        float maxSteer = (m_off.vehicle_MaxSteer >= 0) ? mt::get<float>(cdo + m_off.vehicle_MaxSteer, 0.0f) : -1.0f;
        double com[3]{};
        if (m_off.vehicle_RedistMassLoc >= 0) mt::rd(cdo + m_off.vehicle_RedistMassLoc, com, sizeof(com));
        double liftXY[2]{};
        if (m_off.vehicle_AeroLift >= 0) mt::rd(cdo + m_off.vehicle_AeroLift, liftXY, sizeof(liftXY));
        float liftF = (m_off.vehicle_AeroLiftFront >= 0) ? mt::get<float>(cdo + m_off.vehicle_AeroLiftFront, 0.0f) : 0.0f;
        float liftR = (m_off.vehicle_AeroLiftRear >= 0) ? mt::get<float>(cdo + m_off.vehicle_AeroLiftRear, 0.0f) : 0.0f;

        float arbK = 0.0f, arbD = 0.0f;
        if (m_off.vehicle_AntiRollBars >= 0 && m_off.arb_SpringK >= 0 && m_off.arb_SpringD >= 0) {
            uintptr_t aData = mt::get<uintptr_t>(cdo + m_off.vehicle_AntiRollBars + 0x00, 0);
            int32_t aNum = mt::get<int32_t>(cdo + m_off.vehicle_AntiRollBars + 0x08, 0);
            if (aData && aNum > 0) {
                arbK = mt::get<float>(aData + m_off.arb_SpringK, 0.0f);
                arbD = mt::get<float>(aData + m_off.arb_SpringD, 0.0f);
            }
        }

        MT_LOG("CHASSIS_SPEC %-20s OptSlip=%.2f LimLatG=%.2f MaxStr=%.1f COM=(%.0f,%.0f,%.0f) Lift=(%.0f,%.0f F=%.0f R=%.0f) ARB0=(K=%.0f D=%.0f)",
               t.clsName, optSlip, limLatG, maxSteer, com[0], com[1], com[2],
               liftXY[0], liftXY[1], liftF, liftR, arbK, arbD);
    }
}

bool UEBridge::DiscoverDuroDiffLockIndices(uintptr_t vehicle, DuroDiffLockInfo& outInfo) const {
    outInfo = DuroDiffLockInfo{};
    if (!vehicle || !m_off.coreReady) return false;

    if (m_duroDiffLockCached) {
        outInfo.valid = m_cachedDuroDiffValid;
        outInfo.idx2H = m_cachedDuroIdx2H;
        outInfo.idx4H = m_cachedDuroIdx4H;
        if (m_off.vehicle_ColdState >= 0 && m_off.coldState_DiffLockIndex >= 0) {
            outInfo.activeIdx = mt::get<int8_t>(vehicle + m_off.vehicle_ColdState + m_off.coldState_DiffLockIndex, -1);
        }
        return outInfo.valid;
    }

    if (m_off.vehicle_DiffLockings < 0 ||
        m_off.diffLock_Stride <= 0 || m_off.diffLock_GearRatio < 0) {
        return false;
    }

    uintptr_t arrData = mt::get<uintptr_t>(vehicle + m_off.vehicle_DiffLockings + 0x00, 0);
    int32_t arrNum = mt::get<int32_t>(vehicle + m_off.vehicle_DiffLockings + 0x08, 0);
    if (!arrData || arrNum <= 1 || arrNum > 16) return false;

    auto readFTextLower = [&](uintptr_t ftextAddr) -> std::string {
        if (!m_off.cKismetTextCDO || !m_off.fnConvTextToString || m_off.offCTT_In < 0 || m_off.offCTT_Ret < 0) {
            return {};
        }
        alignas(16) unsigned char parms[0x30] = {};
        if (!mt::rd(ftextAddr, parms + m_off.offCTT_In, 0x10)) return {};
        mt::api->process_event(m_off.cKismetTextCDO, m_off.fnConvTextToString, parms);
        FStringView fstr{};
        std::memcpy(&fstr, parms + m_off.offCTT_Ret, sizeof(FStringView));
        if (!fstr.Data || fstr.Num <= 1 || fstr.Num > 128) return {};
        std::string out;
        out.reserve((size_t)fstr.Num);
        for (int32_t i = 0; i < fstr.Num - 1; ++i) {
            wchar_t wc = mt::get<wchar_t>((uintptr_t)fstr.Data + (uintptr_t)i * sizeof(wchar_t), 0);
            if (!wc) break;
            out.push_back((char)std::tolower((unsigned char)(wc & 0x7F)));
        }
        return out;
    };

    for (int32_t idx = 0; idx < arrNum; ++idx) {
        uintptr_t elem = arrData + (uintptr_t)idx * (uintptr_t)m_off.diffLock_Stride;
        float gearRatio = mt::get<float>(elem + m_off.diffLock_GearRatio, 1.0f);
        std::string nameStr = (m_off.diffLock_Name >= 0) ? readFTextLower(elem + m_off.diffLock_Name) : std::string();

        bool hasDisconnect = false;
        bool hasAnyDiffEntry = false;
        bool allConnected = true;

        if (m_off.diffLock_DifferentialsCache >= 0) {
            WalkTMap(elem + m_off.diffLock_DifferentialsCache, 0x18, 32, [&](uintptr_t mapElem) -> bool {
                uintptr_t diffPtr = mt::get<uintptr_t>(mapElem + 0x00, 0);
                uint8_t state = mt::get<uint8_t>(mapElem + 0x08, 1);
                if (diffPtr) {
                    hasAnyDiffEntry = true;
                    if (state == 0) { hasDisconnect = true; allConnected = false; }
                }
                return true;
            });
        }
        if (!hasAnyDiffEntry && m_off.diffLock_Differentials >= 0) {
            WalkTMap(elem + m_off.diffLock_Differentials, 0x14, 32, [&](uintptr_t mapElem) -> bool {
                uint64_t fnameRaw = mt::get<uint64_t>(mapElem + 0x00, 0);
                uint8_t state = mt::get<uint8_t>(mapElem + 0x08, 1);
                if (fnameRaw) {
                    hasAnyDiffEntry = true;
                    if (state == 0) { hasDisconnect = true; allConnected = false; }
                }
                return true;
            });
        }

        bool is4L = (nameStr.find("4l") != std::string::npos || gearRatio > 1.20f);
        if (is4L) continue;

        bool is2H = (nameStr.find("2h") != std::string::npos) || hasDisconnect;
        bool is4H = !is2H && ((nameStr.find("4h") != std::string::npos) ||
                              (hasAnyDiffEntry && allConnected && gearRatio <= 1.20f));
        if (is2H && outInfo.idx2H < 0) outInfo.idx2H = (int8_t)idx;
        if (is4H && outInfo.idx4H < 0) outInfo.idx4H = (int8_t)idx;
    }

    if (m_off.vehicle_ColdState >= 0 && m_off.coldState_DiffLockIndex >= 0) {
        outInfo.activeIdx = mt::get<int8_t>(vehicle + m_off.vehicle_ColdState + m_off.coldState_DiffLockIndex, -1);
    }
    outInfo.valid = (outInfo.idx2H >= 0 && outInfo.idx4H >= 0 && outInfo.idx2H != outInfo.idx4H);
    m_cachedDuroDiffValid = outInfo.valid;
    m_cachedDuroIdx2H = outInfo.idx2H;
    m_cachedDuroIdx4H = outInfo.idx4H;
    m_duroDiffLockCached = true;
    MT_LOG("UEBridge::DiscoverDuroDiffLockIndices veh=%p valid=%d 2H=%d 4H=%d active=%d (count=%d)",
           (void*)vehicle, (int)outInfo.valid, (int)outInfo.idx2H, (int)outInfo.idx4H, (int)outInfo.activeIdx, arrNum);
    return outInfo.valid;
}

bool UEBridge::SetDuroDiffLockIndex(uintptr_t vehicle, int8_t targetIdx) const {
    if (!vehicle || !m_off.coreReady || targetIdx < 0 ||
        m_off.vehicle_ColdState < 0 || m_off.coldState_DiffLockIndex < 0) {
        return false;
    }
    uintptr_t addr = vehicle + m_off.vehicle_ColdState + m_off.coldState_DiffLockIndex;
    int8_t curIdx = mt::get<int8_t>(addr, -1);
    if (curIdx == targetIdx) return true;
    if (!mt::wr(addr, &targetIdx, sizeof(int8_t))) return false;
    if (m_off.fnOnRepColdState) {
        unsigned char empty[8] = {};
        mt::api->process_event(vehicle, m_off.fnOnRepColdState, empty);
    }
    return true;
}

uintptr_t UEBridge::LoadBlueprintClassByPath(const wchar_t* fullAssetPath, const char* shortName, const char* pkgPath) const {
    uintptr_t cls = mt::api->find_object("BlueprintGeneratedClass", shortName, pkgPath);
    if (!cls) cls = mt::api->find_object("BlueprintGeneratedClass", shortName, nullptr);
    if (cls) return cls;

    if (m_off.cKismetSystemCDO &&
        m_off.fnMakeSoftClassPath && m_off.offMSCP_PathStr >= 0 && m_off.offMSCP_Ret >= 0 &&
        m_off.fnConvSoftClassRef && m_off.offCSCR_Path >= 0 && m_off.offCSCR_Ret >= 0 &&
        m_off.fnLoadClassBlocking && m_off.offLCB_AssetClass >= 0 && m_off.offLCB_Ret >= 0) {
        int32_t len = (int32_t)std::wcslen(fullAssetPath) + 1;
        FStringView fstr{ fullAssetPath, len, len };

        alignas(16) unsigned char p1[0x60] = {};
        std::memcpy(p1 + m_off.offMSCP_PathStr, &fstr, sizeof(FStringView));
        mt::api->process_event(m_off.cKismetSystemCDO, m_off.fnMakeSoftClassPath, p1);

        alignas(16) unsigned char p2[0x80] = {};
        std::memcpy(p2 + m_off.offCSCR_Path, p1 + m_off.offMSCP_Ret, 0x20);
        mt::api->process_event(m_off.cKismetSystemCDO, m_off.fnConvSoftClassRef, p2);

        alignas(16) unsigned char p3[0x60] = {};
        std::memcpy(p3 + m_off.offLCB_AssetClass, p2 + m_off.offCSCR_Ret, 0x28);
        mt::api->process_event(m_off.cKismetSystemCDO, m_off.fnLoadClassBlocking, p3);
        std::memcpy(&cls, p3 + m_off.offLCB_Ret, sizeof(uintptr_t));
    }
    return cls;
}

uintptr_t UEBridge::ResolveMuhanPoliceClass() const {
    uintptr_t cached = m_muhanPoliceClass.load(std::memory_order_relaxed);
    if (cached && mt::classOf(cached) != 0) return cached;

    uintptr_t cls = mt::api->find_object("BlueprintGeneratedClass", "Muhan_Police_C", "/Game/Cars/Models/Muhan/Muhan_Police");
    if (!cls) cls = mt::api->find_object("BlueprintGeneratedClass", "Muhan_Police_C", nullptr);

    if (!cls && m_off.gs_AISpawnSystem >= 0 && m_off.aiSpawn_Settings >= 0) {
        uintptr_t gs = m_gameState.load(std::memory_order_relaxed);
        uintptr_t spawnSys = gs ? mt::get<uintptr_t>(gs + m_off.gs_AISpawnSystem, 0) : 0;
        if (spawnSys) {
            uintptr_t arrBase = spawnSys + m_off.aiSpawn_Settings;
            uintptr_t arrData = mt::get<uintptr_t>(arrBase + 0x00, 0);
            int32_t arrNum = mt::get<int32_t>(arrBase + 0x08, 0);
            if (arrData && arrNum > 0 && arrNum <= 128) {
                for (int32_t i = 0; i < arrNum; ++i) {
                    uintptr_t vCls = mt::get<uintptr_t>(arrData + (uintptr_t)i * 0x120 + 0x10, 0);
                    if (!vCls) continue;
                    if (mt::objName(vCls).find("Muhan_Police") != std::string::npos) {
                        cls = vCls;
                        break;
                    }
                }
            }
        }
    }

    if (!cls) {
        cls = LoadBlueprintClassByPath(L"/Game/Cars/Models/Muhan/Muhan_Police.Muhan_Police_C",
                                       "Muhan_Police_C", "/Game/Cars/Models/Muhan/Muhan_Police");
    }

    if (cls) {
        m_muhanPoliceClass.store(cls, std::memory_order_relaxed);
        MT_LOG("UEBridge::ResolveMuhanPoliceClass OK: %p (%s)", (void*)cls, mt::objName(cls).c_str());
    }
    return cls;
}

uintptr_t UEBridge::ResolveMuhanCivClass() const {
    uintptr_t cached = m_muhanCivClass.load(std::memory_order_relaxed);
    if (cached && mt::classOf(cached) != 0) return cached;

    uintptr_t cls = LoadBlueprintClassByPath(L"/Game/Cars/Models/Muhan/Muhan.Muhan_C",
                                             "Muhan_C", "/Game/Cars/Models/Muhan/Muhan");
    if (cls) {
        m_muhanCivClass.store(cls, std::memory_order_relaxed);
        MT_LOG("UEBridge::ResolveMuhanCivClass OK: %p (%s)", (void*)cls, mt::objName(cls).c_str());
    }
    return cls;
}

uintptr_t UEBridge::ResolveDuroClass() const {
    uintptr_t cached = m_duroClass.load(std::memory_order_relaxed);
    if (cached && mt::classOf(cached) != 0) return cached;

    uintptr_t cls = LoadBlueprintClassByPath(L"/Game/Cars/Models/Duro/Duro.Duro_C",
                                             "Duro_C", "/Game/Cars/Models/Duro/Duro");
    if (cls) {
        m_duroClass.store(cls, std::memory_order_relaxed);
        MT_LOG("UEBridge::ResolveDuroClass OK: %p (%s)", (void*)cls, mt::objName(cls).c_str());
    }
    return cls;
}

uintptr_t UEBridge::ResolvePoliceControllerBPClass() const {
    uintptr_t cached = m_policeCtrlBPClass.load(std::memory_order_relaxed);
    if (cached && mt::classOf(cached) != 0) return cached;

    uintptr_t cls = LoadBlueprintClassByPath(L"/Game/AI/PoliceVehicle/AC_PoliceVehicle.AC_PoliceVehicle_C",
                                             "AC_PoliceVehicle_C", "/Game/AI/PoliceVehicle/AC_PoliceVehicle");
    if (cls) {
        m_policeCtrlBPClass.store(cls, std::memory_order_relaxed);
        MT_LOG("UEBridge::ResolvePoliceControllerBPClass OK: %p (%s)", (void*)cls, mt::objName(cls).c_str());
    }
    return cls;
}

uintptr_t UEBridge::ResolvePoliceSuspectGEClass() const {
    uintptr_t cached = m_policeSuspectGEClass.load(std::memory_order_relaxed);
    if (cached && mt::classOf(cached) != 0) return cached;

    uintptr_t cls = LoadBlueprintClassByPath(L"/Game/DataAsset/GameplayAbility/GE_PoliceSuspect.GE_PoliceSuspect_C",
                                             "GE_PoliceSuspect_C", "/Game/DataAsset/GameplayAbility/GE_PoliceSuspect");
    if (cls) {
        m_policeSuspectGEClass.store(cls, std::memory_order_relaxed);
        MT_LOG("UEBridge::ResolvePoliceSuspectGEClass OK: %p (%s)", (void*)cls, mt::objName(cls).c_str());
    }
    return cls;
}

const char* PoliceSpawnKindName(PoliceSpawnKind kind) {
    switch (kind) {
        case PoliceSpawnKind::MuhanRhino:        return "Muhan_Police_C";
        case PoliceSpawnKind::DuroRhino:         return "Duro_C";
        case PoliceSpawnKind::PoliceSedan:       return "Police_C";
        case PoliceSpawnKind::NukeGT:            return "NukePolice_C";
        case PoliceSpawnKind::ZydroPolice:       return "Zydro_Police_C";
        case PoliceSpawnKind::PoliceInterceptor: return "PoliceInterceptor1_C";
        default:                                 return "Police_C";
    }
}

uintptr_t UEBridge::ResolvePoliceVehicleClass(PoliceSpawnKind kind) const {
    if (kind == PoliceSpawnKind::MuhanRhino) return ResolveMuhanPoliceClass();
    if (kind == PoliceSpawnKind::DuroRhino)  return ResolveDuroClass();

    std::atomic<uintptr_t>* cacheSlot = nullptr;
    const char* shortName = nullptr;
    const char* spawnMatch = nullptr;
    const char* pkgPath1 = nullptr;
    const wchar_t* assetPath1 = nullptr;
    const char* pkgPath2 = nullptr;
    const wchar_t* assetPath2 = nullptr;

    switch (kind) {
        case PoliceSpawnKind::PoliceSedan:
            cacheSlot = &m_policeSedanClass;
            shortName = "Police_C";
            spawnMatch = "Police_C";
            pkgPath1 = "/Game/Cars/Models/Police/Police";
            assetPath1 = L"/Game/Cars/Models/Police/Police.Police_C";
            break;
        case PoliceSpawnKind::NukeGT:
            cacheSlot = &m_nukePoliceClass;
            shortName = "NukePolice_C";
            spawnMatch = "NukePolice";
            pkgPath1 = "/Game/Cars/Models/Nuke/NukePolice";
            assetPath1 = L"/Game/Cars/Models/Nuke/NukePolice.NukePolice_C";
            pkgPath2 = "/Game/Cars/Models/NukePolice/NukePolice";
            assetPath2 = L"/Game/Cars/Models/NukePolice/NukePolice.NukePolice_C";
            break;
        case PoliceSpawnKind::ZydroPolice:
            cacheSlot = &m_zydroPoliceClass;
            shortName = "Zydro_Police_C";
            spawnMatch = "Zydro_Police";
            pkgPath1 = "/Game/Cars/Models/Zydro/Zydro_Police";
            assetPath1 = L"/Game/Cars/Models/Zydro/Zydro_Police.Zydro_Police_C";
            break;
        case PoliceSpawnKind::PoliceInterceptor:
            cacheSlot = &m_interceptorClass;
            shortName = "PoliceInterceptor1_C";
            spawnMatch = "PoliceInterceptor1";
            pkgPath1 = "/Game/Cars/Models/PoliceInterceptor1/PoliceInterceptor1";
            assetPath1 = L"/Game/Cars/Models/PoliceInterceptor1/PoliceInterceptor1.PoliceInterceptor1_C";
            break;
        default:
            return 0;
    }

    uintptr_t cached = cacheSlot->load(std::memory_order_relaxed);
    if (cached && mt::classOf(cached) != 0) return cached;

    uintptr_t cls = mt::api->find_object("BlueprintGeneratedClass", shortName, pkgPath1);
    if (!cls) cls = mt::api->find_object("BlueprintGeneratedClass", shortName, nullptr);

    if (!cls && m_off.gs_AISpawnSystem >= 0 && m_off.aiSpawn_Settings >= 0) {
        uintptr_t gs = m_gameState.load(std::memory_order_relaxed);
        uintptr_t spawnSys = gs ? mt::get<uintptr_t>(gs + m_off.gs_AISpawnSystem, 0) : 0;
        if (spawnSys) {
            uintptr_t arrBase = spawnSys + m_off.aiSpawn_Settings;
            uintptr_t arrData = mt::get<uintptr_t>(arrBase + 0x00, 0);
            int32_t arrNum = mt::get<int32_t>(arrBase + 0x08, 0);
            if (arrData && arrNum > 0 && arrNum <= 128) {
                for (int32_t i = 0; i < arrNum; ++i) {
                    uintptr_t vCls = mt::get<uintptr_t>(arrData + (uintptr_t)i * 0x120 + 0x10, 0);
                    if (!vCls) continue;
                    std::string vNm = mt::objName(vCls);
                    if (kind == PoliceSpawnKind::PoliceSedan) {
                        if (vNm == "Police_C") { cls = vCls; break; }
                    } else if (vNm.find(spawnMatch) != std::string::npos) {
                        cls = vCls;
                        break;
                    }
                }
            }
        }
    }

    if (!cls && assetPath1) {
        cls = LoadBlueprintClassByPath(assetPath1, shortName, pkgPath1);
    }
    if (!cls && assetPath2) {
        cls = LoadBlueprintClassByPath(assetPath2, shortName, pkgPath2);
    }

    if (cls) {
        cacheSlot->store(cls, std::memory_order_relaxed);
        MT_LOG("UEBridge::ResolvePoliceVehicleClass(%s) OK: %p (%s)",
               shortName, (void*)cls, mt::objName(cls).c_str());
    }
    return cls;
}

uintptr_t UEBridge::SpawnGroundSnappedPoliceVehicle(bool isDuro, Vec3 rawRoadLoc, float yawDeg, float& outGroundZ) const {
    return SpawnGroundSnappedPoliceVehicleKind(
        isDuro ? PoliceSpawnKind::DuroRhino : PoliceSpawnKind::MuhanRhino,
        rawRoadLoc, yawDeg, outGroundZ, Vec3{ 0.0f, 0.0f, 0.0f });
}

uintptr_t UEBridge::SpawnGroundSnappedPoliceVehicleKind(PoliceSpawnKind kind, Vec3 rawRoadLoc, float yawDeg,
                                                        float& outGroundZ, Vec3 initialVelCmS) const {
    outGroundZ = rawRoadLoc.z;
    if (!m_off.spawnReady || !m_off.coreReady) return 0;
    uintptr_t world = m_world.load(std::memory_order_relaxed);
    if (!world) return 0;

    // R12: Ground-snap before FinishSpawningActor (require ImpactNormal.Z >= 0.80f and Z within 1000 cm of road node)
    float hitZ = rawRoadLoc.z;
    float normalZ = 0.0f;
    if (!LineTraceGroundInfo(0,
                             Vec3{ rawRoadLoc.x, rawRoadLoc.y, rawRoadLoc.z + 600.0f },
                             Vec3{ rawRoadLoc.x, rawRoadLoc.y, rawRoadLoc.z - 1500.0f },
                             hitZ, normalZ) ||
        !ValidateGroundSnapZ(hitZ, rawRoadLoc.z, normalZ, 0.80f, 1000.0f)) {
        MT_LOG("UEBridge::SpawnGroundSnappedPoliceVehicleKind(%s) rejected node (%.0f,%.0f,%.0f): hit=%.0f normZ=%.2f",
               PoliceSpawnKindName(kind), rawRoadLoc.x, rawRoadLoc.y, rawRoadLoc.z, hitZ, normalZ);
        return 0;
    }
    outGroundZ = hitZ;

    uintptr_t vehClass = ResolvePoliceVehicleClass(kind);
    if (!vehClass) {
        MT_LOG("UEBridge::SpawnGroundSnappedPoliceVehicleKind: %s class unavailable", PoliceSpawnKindName(kind));
        return 0;
    }
    bool isRhinoKind = (kind == PoliceSpawnKind::MuhanRhino || kind == PoliceSpawnKind::DuroRhino);
    bool isDuro = (kind == PoliceSpawnKind::DuroRhino);

    // UE 5.5 LWC FTransform (0x60 bytes): FQuat (4 doubles @ +0x00), FVector Translation (+0x20), FVector Scale3D (+0x40)
    struct alignas(16) FTransformLWC {
        double qx, qy, qz, qw;
        double tx, ty, tz, padT;
        double sx, sy, sz, padS;
    };
    double halfRad = (double)yawDeg * 0.5 * (double)kDegToRad;
    FTransformLWC xf{};
    xf.qx = 0.0; xf.qy = 0.0; xf.qz = std::sin(halfRad); xf.qw = std::cos(halfRad);
    xf.tx = (double)rawRoadLoc.x; xf.ty = (double)rawRoadLoc.y; xf.tz = (double)hitZ + 18.0;
    xf.sx = 1.0; xf.sy = 1.0; xf.sz = 1.0;

    // 1. BeginDeferredActorSpawnFromClass (Collision = 2 AdjustIfPossibleButAlwaysSpawn, Scale = 1 MultiplyWithRoot)
    alignas(16) unsigned char bdsParms[0xE0] = {};
    uintptr_t owner = 0;
    uint8_t collision = 2; // AdjustIfPossibleButAlwaysSpawn (caller verified >= 8 m clearance)
    uint8_t scaleMethod = 1; // MultiplyWithRoot
    std::memcpy(bdsParms + m_off.offBDS_WorldCtx, &world, sizeof(uintptr_t));
    std::memcpy(bdsParms + m_off.offBDS_Class, &vehClass, sizeof(uintptr_t));
    std::memcpy(bdsParms + m_off.offBDS_Transform, &xf, sizeof(FTransformLWC));
    if (m_off.offBDS_Collision >= 0) bdsParms[m_off.offBDS_Collision] = collision;
    if (m_off.offBDS_Owner >= 0) std::memcpy(bdsParms + m_off.offBDS_Owner, &owner, sizeof(uintptr_t));
    if (m_off.offBDS_ScaleMethod >= 0) bdsParms[m_off.offBDS_ScaleMethod] = scaleMethod;

    mt::api->process_event(m_off.cGameplayStaticsCDO, m_off.fnBeginDeferredSpawn, bdsParms);
    uintptr_t actor = 0;
    std::memcpy(&actor, bdsParms + m_off.offBDS_Ret, sizeof(uintptr_t));
    if (!actor) return 0;

    // Assign Motor Town's REAL Police AIController Blueprint (/Game/AI/PoliceVehicle/AC_PoliceVehicle.AC_PoliceVehicle_C)
    if (m_off.pawn_AIControllerClass >= 0) {
        uintptr_t realPoliceCtrlBP = ResolvePoliceControllerBPClass();
        uintptr_t desiredCtrlCls = realPoliceCtrlBP ? realPoliceCtrlBP : m_off.cPoliceAIController;
        if (desiredCtrlCls) {
            mt::wr(actor + m_off.pawn_AIControllerClass, &desiredCtrlCls, sizeof(uintptr_t));
        }
    }

    // Mark NetLC_ColdState.bIsAIDriving = true & bStoppedInParkingSpace = false (dynamically resolved)
    if (m_off.vehicle_ColdState >= 0) {
        uint8_t aiDrive = 1, notParked = 0;
        if (m_off.coldState_bIsAIDriving >= 0) {
            mt::wr(actor + m_off.vehicle_ColdState + m_off.coldState_bIsAIDriving, &aiDrive, 1);
        }
        if (m_off.coldState_bStoppedInParkingSpace >= 0) {
            mt::wr(actor + m_off.vehicle_ColdState + m_off.coldState_bStoppedInParkingSpace, &notParked, 1);
        }
    }

    // 2. FinishSpawningActor
    alignas(16) unsigned char fsParms[0xC0] = {};
    std::memcpy(fsParms + m_off.offFS_Actor, &actor, sizeof(uintptr_t));
    std::memcpy(fsParms + m_off.offFS_Transform, &xf, sizeof(FTransformLWC));
    if (m_off.offFS_ScaleMethod >= 0) fsParms[m_off.offFS_ScaleMethod] = scaleMethod;
    mt::api->process_event(m_off.cGameplayStaticsCDO, m_off.fnFinishSpawning, fsParms);

    // 3. Ensure real AC_PoliceVehicle_C controller is spawned & possesses the Rhino
    if (m_off.pawn_Controller >= 0 && m_off.fnSpawnDefaultCtrl) {
        uintptr_t ctrl = mt::get<uintptr_t>(actor + m_off.pawn_Controller, 0);
        if (!ctrl) {
            unsigned char empty[8] = {};
            mt::api->process_event(actor, m_off.fnSpawnDefaultCtrl, empty);
        }
        ctrl = mt::get<uintptr_t>(actor + m_off.pawn_Controller, 0);
        if (ctrl) {
            GrantVanillaWanted(&ctrl, 1);
        }
    }

    // 4. Set initial velocity (zero or rolling chase), wake Chaos physics, apply undercover look (Rhinos), pretuning & sirens
    uintptr_t root = (m_off.actor_RootComp >= 0) ? mt::get<uintptr_t>(actor + m_off.actor_RootComp, 0) : 0;
    if (root) {
        double initVel[3] = { (double)initialVelCmS.x, (double)initialVelCmS.y, (double)initialVelCmS.z };
        double zeroVel[3] = { 0.0, 0.0, 0.0 };
        if (m_off.fnSetAllLinVel && m_off.offSLV_Vel >= 0) {
            alignas(16) unsigned char vp[0x30] = {};
            std::memcpy(vp + m_off.offSLV_Vel, initVel, sizeof(initVel));
            mt::api->process_event(root, m_off.fnSetAllLinVel, vp);
        }
        if (m_off.fnSetAllAngVel && m_off.offSAV_Vel >= 0) {
            alignas(16) unsigned char ap[0x30] = {};
            std::memcpy(ap + m_off.offSAV_Vel, zeroVel, sizeof(zeroVel));
            mt::api->process_event(root, m_off.fnSetAllAngVel, ap);
        }
    }
    WakeDistantVehicle(actor);
    bool undercover = isRhinoKind ? ApplyUndercoverLook(actor, isDuro) : false;
    const_cast<UEBridge*>(this)->ApplyChassisPretuning(actor);
    WakeDistantVehicle(actor);
    if (std::hypot(initialVelCmS.x, initialVelCmS.y) > 400.0f && kind != PoliceSpawnKind::ZydroPolice) {
        SetTransmissionGear(actor, 3, true); // 2nd gear for rolling start
    }
    SetSirenState(actor, true);
    MT_LOG("UEBridge::SpawnGroundSnappedPoliceVehicleKind OK: %s actor=%p undercover=%d gz=%.0f normZ=%.2f yaw=%.1f",
           PoliceSpawnKindName(kind), (void*)actor, (int)undercover, hitZ, normalZ, yawDeg);
    return actor;
}

uintptr_t UEBridge::SpawnBlackMuhanRhino(Vec3 loc, float yawDeg) const {
    float gz = loc.z;
    return SpawnGroundSnappedPoliceVehicle(false, loc, yawDeg, gz);
}

bool UEBridge::DestroySpawnedPoliceActor(uintptr_t vehicle) const {
    if (!vehicle || !m_off.coreReady || !m_off.fnDestroyActor) return false;
    uintptr_t cls = mt::classOf(vehicle);
    if (!cls || !m_off.cActor || !mt::api->is_a(cls, m_off.cActor)) return false;

    uintptr_t ctrl = (m_off.pawn_Controller >= 0) ? mt::get<uintptr_t>(vehicle + m_off.pawn_Controller, 0) : 0;
    unsigned char empty[8] = {};
    mt::api->process_event(vehicle, m_off.fnDestroyActor, empty);
    if (ctrl && m_off.cVehicleAIController && mt::api->is_a(mt::classOf(ctrl), m_off.cVehicleAIController)) {
        mt::api->process_event(ctrl, m_off.fnDestroyActor, empty);
    }
    return true;
}

void UEBridge::InvalidateWorldCaches() {
    m_immuneVehicles.fill(0);
    m_pretunedVehicles.fill(0);
    m_cachedPoliceSirenSound = 0;
    m_muhanPoliceClass.store(0, std::memory_order_relaxed);
    m_muhanCivClass.store(0, std::memory_order_relaxed);
    m_duroClass.store(0, std::memory_order_relaxed);
    m_policeSedanClass.store(0, std::memory_order_relaxed);
    m_nukePoliceClass.store(0, std::memory_order_relaxed);
    m_zydroPoliceClass.store(0, std::memory_order_relaxed);
    m_interceptorClass.store(0, std::memory_order_relaxed);
    m_policeCtrlBPClass.store(0, std::memory_order_relaxed);
    m_policeSuspectGEClass.store(0, std::memory_order_relaxed);
    m_modPursuitActive.store(false, std::memory_order_relaxed);
    m_surrenderRequested.store(false, std::memory_order_relaxed);
    m_triggeringModBust.store(false, std::memory_order_relaxed);
    m_isAuthority.store(true, std::memory_order_relaxed);
    m_duroDiffLockCached = false;
    m_cachedDuroDiffValid = false;
    m_cachedDuroIdx2H = -1;
    m_cachedDuroIdx4H = -1;
    m_firstWatchHitLogged.store(false, std::memory_order_relaxed);
}

uintptr_t UEBridge::GetHUDFont(uintptr_t hud) const {
    if (!hud || m_off.hud_VoiceFont < 0) return 0;
    if (m_off.cInGameHUD && !mt::api->is_a(mt::classOf(hud), m_off.cInGameHUD)) return 0;
    return mt::get<uintptr_t>(hud + m_off.hud_VoiceFont, 0);
}

void UEBridge::DrawHudRect(uintptr_t hud, FLinearColor color, float x, float y, float w, float h) const {
    if (!hud || !m_off.hudReady || !m_off.fnDrawRect) return;
    alignas(16) unsigned char parms[0x40] = {};
    std::memcpy(parms + m_off.offRect_Color, &color, sizeof(FLinearColor));
    std::memcpy(parms + m_off.offRect_X, &x, sizeof(float));
    std::memcpy(parms + m_off.offRect_Y, &y, sizeof(float));
    std::memcpy(parms + m_off.offRect_W, &w, sizeof(float));
    std::memcpy(parms + m_off.offRect_H, &h, sizeof(float));
    mt::api->process_event(hud, m_off.fnDrawRect, parms);
}

void UEBridge::DrawHudText(uintptr_t hud, const wchar_t* text, FLinearColor color, float x, float y,
                           float scale, uintptr_t font) const {
    if (!hud || !text || !*text || !m_off.hudReady || !m_off.fnDrawText) return;
    alignas(16) unsigned char parms[0x60] = {};
    int32_t len = (int32_t)std::wcslen(text) + 1;
    FStringView fstr{ text, len, len };
    uint8_t scalePos = 0;
    std::memcpy(parms + m_off.offText_Text, &fstr, sizeof(FStringView));
    std::memcpy(parms + m_off.offText_Color, &color, sizeof(FLinearColor));
    std::memcpy(parms + m_off.offText_X, &x, sizeof(float));
    std::memcpy(parms + m_off.offText_Y, &y, sizeof(float));
    std::memcpy(parms + m_off.offText_Font, &font, sizeof(uintptr_t));
    std::memcpy(parms + m_off.offText_Scale, &scale, sizeof(float));
    std::memcpy(parms + m_off.offText_ScalePos, &scalePos, sizeof(uint8_t));
    mt::api->process_event(hud, m_off.fnDrawText, parms);
}

void UEBridge::DrawHudLine(uintptr_t hud, float x1, float y1, float x2, float y2,
                           FLinearColor color, float thickness) const {
    if (!hud || !m_off.fnDrawLine || m_off.offLine_StartX < 0 || m_off.offLine_Color < 0) return;
    alignas(16) unsigned char parms[0x40] = {};
    std::memcpy(parms + m_off.offLine_StartX, &x1, sizeof(float));
    std::memcpy(parms + m_off.offLine_StartY, &y1, sizeof(float));
    std::memcpy(parms + m_off.offLine_EndX, &x2, sizeof(float));
    std::memcpy(parms + m_off.offLine_EndY, &y2, sizeof(float));
    std::memcpy(parms + m_off.offLine_Color, &color, sizeof(FLinearColor));
    std::memcpy(parms + m_off.offLine_Thickness, &thickness, sizeof(float));
    mt::api->process_event(hud, m_off.fnDrawLine, parms);
}

bool UEBridge::ProjectWorldToScreen(uintptr_t hud, Vec3 worldPos, float& outX, float& outY) const {
    outX = 0.0f;
    outY = 0.0f;
    if (!hud || !m_off.hudReady || !m_off.fnProject ||
        m_off.offProj_Loc < 0 || m_off.offProj_Ret < 0) {
        return false;
    }
    alignas(16) unsigned char parms[0x60] = {};
    double loc[3] = { (double)worldPos.x, (double)worldPos.y, (double)worldPos.z };
    std::memcpy(parms + m_off.offProj_Loc, loc, sizeof(loc));
    if (m_off.offProj_Clamp >= 0) {
        parms[m_off.offProj_Clamp] = 0;
    }
    mt::api->process_event(hud, m_off.fnProject, parms);
    double ret[3]{};
    std::memcpy(ret, parms + m_off.offProj_Ret, sizeof(ret));
    if (!std::isfinite(ret[0]) || !std::isfinite(ret[1]) || !std::isfinite(ret[2]) || ret[2] <= 0.0) {
        return false;
    }
    outX = (float)ret[0];
    outY = (float)ret[1];
    return true;
}

} // namespace ai
