#pragma once
#include "road_graph.h"
#include "suspect_learner.h"
#include "ue_bridge.h"
#include <array>
#include <atomic>
#include <cstdint>

namespace ai {

enum class PackRole : uint8_t {
    Patrol = 0,
    LeadTailPIT,
    Interceptor,
    HeavyRhino,
    OffroadHunter,
    FlankerLeft,
    FlankerRight,
    JukeSweeper
};

const char* PackRoleName(PackRole r);

enum class PoliceDriveMode : uint8_t {
    Patrol = 0,
    PursuitRoad,
    PursuitTrail,
    PursuitDirect,
    OffroadRecovery,
    UTurnReverse,
    UTurnHandbrake,
    BoxFront,
    BoxRear,
    BoxLeft,
    BoxRight,
    SwarmFront,
    SwarmLeft,
    SwarmRight,
    SwarmRear
};

const char* PoliceDriveModeName(PoliceDriveMode m);

enum class SwarmStage : uint8_t {
    None = 0,
    Forming,
    BrakeSlam,
    FullStopHold,
    Done
};

const char* SwarmStageName(SwarmStage s);

enum class BoxSlot : uint8_t {
    None = 0,
    Front,
    Rear,
    Left,
    Right
};

const char* BoxSlotName(BoxSlot s);

enum class SwarmSlot : uint8_t {
    None = 0,
    Front,
    Left,
    Right,
    Rear
};

const char* SwarmSlotName(SwarmSlot s);

// Pure testable R11 0.5x Heat escalation rate helper
float ComputeHeatEscalationRate(int heat, float playerSpeedKph, float aggressionScale);

// Pure testable R9 Allied Cop Ahead query helper
struct AlliedCopCandidate {
    uintptr_t vehicle = 0;
    Vec3 pos{};
    float fwdSpeedCmS = 0.0f;
    bool valid = false;
};

bool FindAheadAlliedCop(uintptr_t selfVehicle, const ActorPose& selfPose,
                        const AlliedCopCandidate* units, int unitCount,
                        Vec3& outPos, float& outFwdSpeedCmS,
                        float desiredSpeedCmS = -1.0f);

// Pure testable R14 Low-Speed Boxing Coordinator
struct BoxingUnitInput {
    uintptr_t vehicle = 0;
    Vec3 pos{};
    float distToPlayerCm = 1e9f;
    bool offroadCapable = false;
};

struct BoxingCoordInput {
    int heat = 0;
    bool swarmActive = false;
    bool playerOffroad = false;
    bool playerDeepOffroad = false;
    Vec3 playerPos{};
    float playerFwdX = 1.0f;
    float playerFwdY = 0.0f;
    float playerRightX = 0.0f;
    float playerRightY = 1.0f;
    float playerSpeedKph = 0.0f;
    float playerLatSpeedCmS = 0.0f;
    float corridorMinLeftCm = -260.0f;
    float corridorMaxRightCm = 260.0f;
    float dt = 0.0167f;
    float bustProgress = 0.0f;
};

struct BoxingAssignment {
    uintptr_t vehicle = 0;
    BoxSlot slot = BoxSlot::None;
    bool boxingOffroadAllowed = false;
};

struct BoxingState {
    static constexpr int kMinLowSpeedBoxCops = 2;
    bool active = false;
    bool boxingOffroadAllowed = false;
    float reassignTimerSec = 0.0f;
    float offroadCapableReturnSec = 0.0f;
    float pavedReturnSec = 0.0f;
    float escapeSec = 0.0f;
    uintptr_t frontUnit = 0;
    uintptr_t rearUnit = 0;
    uintptr_t leftUnit = 0;
    uintptr_t rightUnit = 0;
    std::array<BoxingAssignment, 16> assignments{};
    int assignmentCount = 0;
};

void UpdateBoxingCoordinator(BoxingState& st, const BoxingCoordInput& in,
                             const BoxingUnitInput* units, int unitCount);

// Pure testable R14 High-Speed Swarm Coordinator
struct SwarmUnitInput {
    uintptr_t vehicle = 0;
    Vec3 pos{};
    float distToPlayerCm = 1e9f;
    bool hasLOS = false;
    float longLeadCm = 0.0f;
    float latErrCm = 0.0f;
    float upcomingCurvatureRadPerM = 0.0f;
};

struct SwarmCoordInput {
    bool enabled = true;
    int heat = 0;
    bool lowSpeedBoxActive = false;
    bool playerOffroad = false;
    bool playerDeepOffroad = false;
    float playerSpeedKph = 0.0f;
    float dt = 0.0167f;
    float cooldownOverrideSec = -1.0f; // < 0 => random [90, 120] via std::mt19937
};

struct SwarmAssignment {
    uintptr_t vehicle = 0;
    SwarmSlot slot = SwarmSlot::None;
};

struct SwarmState {
    SwarmStage stage = SwarmStage::None;
    float stageTimer = 0.0f;
    float swarmElapsed = 0.0f;
    float cooldownSec = 0.0f;
    bool swarmOffroadAllowed = false;
    bool hasRearBlocker = false;
    uintptr_t frontUnit = 0;
    uintptr_t leftUnit = 0;
    uintptr_t rightUnit = 0;
    uintptr_t rearUnit = 0;
    std::array<SwarmAssignment, 4> assignments{};
    int assignmentCount = 0;
    uint32_t rngSeed = 0x13572468u;
};

void UpdateSwarmCoordinator(SwarmState& st, const SwarmCoordInput& in,
                            const SwarmUnitInput* units, int unitCount);

// Pure testable NFS-style Bust Meter state machine
struct BustMeterState {
    float progress = 0.0f; // 0.0 .. 1.0
    bool triggered = false;
};

bool UpdateBustMeter(BustMeterState& st, float playerSpeedKph, int closeCopsWithin12m,
                     float bustSeconds, float dt);

// Pure testable Pursuit Cooldown + Vanilla Wanted Sync state machine
struct CooldownSyncState {
    float timeSinceLOS = 0.0f;
    float progress = 0.0f;      // 0..1
    bool syncedWithVanilla = false;
};

struct CooldownSyncInput {
    int heat = 1;
    bool hasLOS = false;
    bool vanillaSuspect = false;
    bool vanillaOutOfSight = true;
    float dt = 0.0167f;
};

// Returns true when pursuit has fully evaded (ready to clear Heat -> 0).
bool UpdatePursuitCooldown(CooldownSyncState& st, const CooldownSyncInput& in);

enum class PerfPreset : uint8_t {
    Stock = 0,
    Enhanced,
    Chaos
};

const char* PerfPresetName(PerfPreset p);

struct DirectorConfig {
    bool enableBrakeCheck = true; // gates High-Speed Swarm (R14) for .ini compatibility
    bool rubberbanding = true;
    bool dynamicTrafficScaling = true;
    float bustSeconds = 4.5f;
    float aggressionScale = 1.0f;
    int maxPoliceByHeat[6] = { 2, 4, 5, 7, 9, 10 };
    float baseTrafficDensity = 1.0f;
    float pursuitTrafficScale = 0.55f;
    int trafficTickPerFrame = 20;
    bool asyncSweep = true;
    bool multithreadTire = true;
    int pavedGripBoostPct = 0;

    // [Features] per-feature kill switches
    bool enableR1DamageImmunity = true;
    bool enableR8OncomingBlock = true;
    bool enableR13Pretune = true;
    bool enableR13DuroDiffLock = true;
    bool enableR14Swarm = true;
    bool enableR14Box = true;
    bool enableR14UTurn = true;
    bool enableBreadcrumbs = false;
    float waterPursuitDurationSec = 20.0f;
    int maxWaterHunters = 2;
};

struct DirectorSnapshot {
    int heat = 0;
    float heatProgress = 0.0f;      // 0..1 toward next heat level
    bool hasLOS = false;
    float cooldownProgress = 0.0f;  // 0..1 evading bar
    float bustProgress = 0.0f;      // 0..1 busted bar
    int activePolice = 0;
    int maxPoliceBudget = 2;
    int closeCops12m = 0;
    float appliedTrafficDensity = 1.0f;
    bool swarmActive = false;
    SwarmStage swarmStage = SwarmStage::None;
    bool boxActive = false;
    bool rhinoActive = false;
    int activeRhinoCount = 0;
    int frontRespawnCount = 0;
    float frontRespawnCooldownSec = 0.0f;
    bool bannerEvaded = false;
    bool bannerBusted = false;
    PerfPreset preset = PerfPreset::Enhanced;
    Vec3 lastSeenPos{};
    bool hasLastSeen = false;
    bool playerOffroad = false;
    bool playerDeepOffroad = false;
    bool clearGraceActive = false;
    bool playerInWater = false;
    uintptr_t waterHunterVeh[2]{ 0, 0 };
    uint64_t damageBlockedCount = 0;
    uint64_t slotEvictions = 0;
    uint64_t mistakeCount = 0;
    uint32_t lastDirectorUs = 0;
    uint32_t lastDriverUs = 0;
    uint32_t lastHudUs = 0;
    uint32_t lastTotalUs = 0;
    bool overBudgetThrottle = false;
};

enum class RhinoPruneReason : uint8_t {
    None = 0,
    Distance450m,
    Unticked15s,
    MissedPass
};

RhinoPruneReason EvaluateRhinoPrune(float distToPlayerCm, uint64_t untickedMs);

// V7 Pure testable Rhino missed-pass despawn timer:
// Once a Rhino closes < 120 m, if it ends up behind the player (dot < -0.35) and > 25 m away,
// despawn immediately if > 220 m behind or after 12 s without re-closing.
bool UpdateRhinoMissedPassTimer(bool& engagedClose, float& missedPassSec,
                                float distToPlayerCm, float dotPlayerFwdToRhino, float dt);

// V7 Pure testable small-pursuer roster selector by Heat & rotation index
PoliceSpawnKind SelectSmallPursuerKind(int heat, uint32_t rotationIdx);

// Pure testable world-authority, GC-destroy, SEH fault governor & subsystem budget helpers
bool EvaluateWorldAuthority(uintptr_t worldPtr, uintptr_t authorityGameModePtr);
bool ShouldDestroyOnDistanceGC(bool isModSpawnedRhino);

enum class ModSubsystem : uint8_t { Director = 0, Driver = 1, Hud = 2, Count = 3 };
struct SubsystemFaultGovernor {
    static constexpr int kMaxFaults = 5;
    std::array<int, (size_t)ModSubsystem::Count> counts{};
    std::array<bool, (size_t)ModSubsystem::Count> disabled{};
    bool RecordFault(ModSubsystem s);
    bool IsDisabled(ModSubsystem s) const;
    void Reset();
};

bool ShouldThrottleSubsystems(uint32_t lastFrameUs, uint32_t budgetUs = 2500);

// Pure testable R12 > 250 m Garbage Collection / 150 m Front-Respawn state machine
struct DistanceGCState {
    int frontRespawnCount = 0;
    float frontRespawnCooldownSec = 0.0f;
};

enum class DistanceGCAction : uint8_t {
    None = 0,
    RelocateAhead,
    DespawnCooldown,
    DespawnOverBudget
};

DistanceGCAction EvaluateDistanceGC(DistanceGCState& st, float& farGt250Sec,
                                    bool inPursuit, bool holdingAmbush,
                                    bool overBudget, float distCm, float dt);

class PursuitDirector {
public:
    static constexpr size_t kMaxUnits = 32;
    static constexpr size_t kMaxTeleportSpots = 16;
    static constexpr size_t kMaxActiveRhinos = 4;
    static constexpr size_t kMaxSpawnedPursuers = 8;

    static PursuitDirector& Get();

    void Configure(const DirectorConfig& cfg);
    const DirectorConfig& Config() const { return m_cfg; }

    // Called once per frame on game thread (from CanvasHUD::Render)
    void TickFrame(float dt);

    // Cross-milestone timing, fault governor, vanilla-release & cached traffic API
    void BeginDriverFrame();
    void AddDriverUs(uint32_t us);
    void SetLastHudUs(uint32_t us);
    bool IsOverBudgetThrottled() const;
    SubsystemFaultGovernor& FaultGovernor() { return m_faultGovernor; }
    bool IsUnitReleasedToVanilla(uintptr_t vehicle) const;
    void GetCachedTraffic(const NearbyVehicleSample*& outSamples, int& outCount) const;

    // Called by active Police units during DrivingHook tick to report live status & LOS
    void ReportUnit(uintptr_t vehicle, uintptr_t ctrl, Vec3 pos, float distToPlayerCm,
                    bool hasLOS, bool isHeavyRhino, bool offroadCapable = false,
                    PoliceDriveMode mode = PoliceDriveMode::Patrol,
                    int32_t currentNode = -1, uint32_t roadId = 0,
                    float fwdX = 1.0f, float fwdY = 0.0f, float fwdSpeedCmS = 0.0f);

    // 10-second Teleport & Spawn spot reservation registry (prevents two cops merging onto the same road node!)
    int CollectOtherUnitPositions(uintptr_t excludeVehicle, Vec3* outPos, int maxOut) const;
    int CollectOtherPoliceSamples(uintptr_t excludeVehicle, NearbyVehicleSample* outSamples, int maxOut) const;
    int CopyRecentTeleportSpots(TeleportReservation* outSpots, int maxOut) const;
    void ReserveTeleportSpot(Vec3 pos, uint64_t nowMs);

    // Queries for PolicePursuitDriver & DrivingHook
    PackRole GetAssignedRole(uintptr_t vehicle) const;
    bool IsUnitOverBudget(uintptr_t vehicle) const;
    bool IsTrackedRhino(uintptr_t vehicle) const;
    bool IsTrackedSmallPursuer(uintptr_t vehicle) const;
    bool HasActiveRhinoType(bool isDuro) const;
    int ActiveRhinoCount() const;
    void RegisterSpawnedRhino(uintptr_t vehicle, bool isDuro, float groundZ);

    BoxSlot GetBoxSlot(uintptr_t vehicle, bool& outBoxingOffroadAllowed) const;
    SwarmSlot GetSwarmSlot(uintptr_t vehicle, SwarmStage& outStage,
                           bool& outHasRearBlocker, bool& outSwarmOffroadAllowed) const;
    bool QueryAheadAlliedCop(uintptr_t selfVehicle, const ActorPose& selfPose,
                             Vec3& outPos, float& outFwdSpeedCmS,
                             float desiredSpeedCmS = -1.0f) const;
    bool GetCachedPlayerFrame(ActorPose& outPose, RoadCorridorBounds& outCorridor,
                              const uintptr_t*& outTrailers, int& outTrailerCount) const;

    // Test helpers (usable in AI_UNIT_TEST_BUILD without UEBridge)
    void ReassignPackRolesForTest(int heat, bool playerOffroad) {
        m_heat = heat;
        m_playerOffroad = playerOffroad;
        m_playerDeepOffroad = playerOffroad;
        ReassignPackRoles();
    }
    void ClearUnitsForTest() {
        m_units.fill(UnitRecord{});
        m_activeCount = 0;
        m_closeCops12m = 0;
        m_rhinoActive = false;
    }
    void ClearRhinosForTest() {
        m_activeRhinos.fill(ActiveRhinoSlot{});
        m_rhinoActive = false;
    }
    void SetRhinoTimesForTest(uintptr_t vehicle, uint64_t spawnMs, uint64_t lastTickedMs);
    int PruneRhinosForTest(uint64_t nowMs, const uintptr_t* vehs, const float* distsCm, int count,
                           uintptr_t* outPruned = nullptr, int maxOut = 0);
    void SetCachedPlayerFrameForTest(uintptr_t playerPawn, const ActorPose& pose,
                                     const RoadCorridorBounds& corridor,
                                     const uintptr_t* trailers, int trailerCount);

    // Direct controls (Heat trigger / Clear / Presets / Rhino Spawn / Profile save)
    void SetHeatLevel(int heat, bool triggerVoice = true);
    void ClearPursuit(bool triggerEvadedBanner = false);
    void SetPerfPreset(PerfPreset p);
    void CyclePerfPreset();
    void ApplyEngineCVarsNow();
    bool TrySpawnRhinoAhead(float aheadDistCm = 29000.0f, bool forceDuro = false);
    bool TrySpawnSmallPursuerAhead(float aheadDistCm = 28000.0f);

    DirectorSnapshot Snapshot() const;

    void SetProfilePath(const std::wstring& path) { m_profilePath = path; }
    void SaveProfileNow();
    void LoadProfileNow();

private:
    struct UnitRecord {
        uintptr_t vehicle = 0;
        uintptr_t ctrl = 0;
        Vec3 pos{};
        float distCm = 1e9f;
        uint64_t lastSeenMs = 0;
        bool hasLOS = false;
        bool isRhino = false;
        bool offroadCapable = false;
        PoliceDriveMode mode = PoliceDriveMode::Patrol;
        int32_t currentNode = -1;
        uint32_t roadId = 0;
        float fwdX = 1.0f;
        float fwdY = 0.0f;
        float fwdSpeedCmS = 0.0f;
        PackRole role = PackRole::Patrol;
        bool overBudget = false;
        bool releasedToVanilla = false;
        float farGt250Sec = 0.0f;
    };

    struct ActiveRhinoSlot {
        uintptr_t actor = 0;
        bool isDuro = false;
        uint64_t spawnMs = 0;
        uint64_t lastTickedMs = 0;
        int undercoverAttempts = 0;
        bool undercoverDone = false;
        uint64_t lastRetryMs = 0;
        bool groundChecked = false;
        float expectedGroundZ = 0.0f;
        bool engagedClose = false;
        float missedPassSec = 0.0f;
    };

    void TickFrameImpl(float dt);
    static void InvokeTickFrameSEH(PursuitDirector* self, float dt, bool* outFaulted);
    int EffectivePackCap() const;
    void ReassignPackRoles();
    void UpdateTrafficDensityForHeat();
    void TriggerBusted();
    void TriggerEvaded();
    void RemoveActiveRhino(uintptr_t vehicle);
    void RemoveTrackedSmallPursuer(uintptr_t vehicle);
    void RegisterSpawnedSmallPursuer(uintptr_t vehicle);

    DirectorConfig m_cfg{};
    PerfPreset m_preset = PerfPreset::Enhanced;

    int m_heat = 0;
    float m_heatProgress = 0.0f;
    bool m_hasLOS = false;
    CooldownSyncState m_cooldown{};
    BustMeterState m_bust{};

    float m_bannerEvadedTimer = 0.0f;
    float m_bannerBustedTimer = 0.0f;

    Vec3 m_lastSeenPos{};
    bool m_hasLastSeen = false;
    bool m_playerOffroad = false;
    float m_playerSpeedKph = 0.0f;
    float m_prevPlayerYawDeg = 0.0f;
    bool m_hasPrevPlayerYaw = false;
    float m_profileSaveTimer = 0.0f;
    float m_rhinoSpawnCooldown = 0.0f;
    float m_muhanCooldownSec = 0.0f;
    float m_duroCooldownSec = 0.0f;
    float m_smallPursuerCooldownSec = 0.0f;
    uint32_t m_smallPursuerRot = 0;
    float m_vanillaGrantRetryTimer = 0.0f;
    float m_clearGraceTimer = 0.0f;
    bool m_playerInWater = false;
    float m_playerOutOfWaterSec = 0.0f;
    float m_playerDeepOffroadSec = 0.0f;
    bool m_playerDeepOffroad = false;
    uintptr_t m_waterHunterVeh[2]{ 0, 0 };
    Vec3 m_lastRhinoSpawnPos{};
    uint64_t m_lastRhinoSpawnMs = 0;
    Vec3 m_muhanLastSpawnPos{};
    uint64_t m_muhanLastSpawnMs = 0;
    Vec3 m_duroLastSpawnPos{};
    uint64_t m_duroLastSpawnMs = 0;
    float m_appliedTrafficDensity = -1.0f;
    int m_lastLodPursuitState = -1;
    bool m_cvarsApplied = false;
    bool m_chassisSpecsDumped = false;
    uintptr_t m_lastWorld = 0;
    uint64_t m_lastFrameMs = 0;
    std::wstring m_profilePath;

    // R14 Low-Speed Boxing & High-Speed Swarm
    BoxingState m_boxState{};
    SwarmState m_swarmState{};

    // P6 Per-frame player pose / corridor / trailer cache
    ActorPose m_cachedPlayerPose{};
    RoadCorridorBounds m_cachedPlayerCorridor{};
    std::array<uintptr_t, 12> m_cachedPlayerTrailers{};
    int m_cachedPlayerTrailerCount = 0;
    uintptr_t m_cachedPlayerPawn = 0;
    uint64_t m_cachedPlayerFrameId = 0;
    uint64_t m_frameId = 0;

    DistanceGCState m_gcState{};
    std::array<UnitRecord, kMaxUnits> m_units{};
    std::array<ActiveRhinoSlot, kMaxActiveRhinos> m_activeRhinos{};
    std::array<uintptr_t, kMaxSpawnedPursuers> m_spawnedPursuers{};
    std::array<TeleportReservation, kMaxTeleportSpots> m_recentTeleports{};
    std::array<NearbyVehicleSample, 32> m_cachedTraffic{};
    int m_cachedTrafficCount = 0;
    int m_recentTpCursor = 0;
    int m_activeCount = 0;
    int m_closeCops12m = 0;
    bool m_rhinoActive = false;

    SubsystemFaultGovernor m_faultGovernor{};
    std::atomic<uint32_t> m_accumDriverUs{0};
    std::atomic<uint32_t> m_lastDirectorUs{0};
    std::atomic<uint32_t> m_lastDriverUs{0};
    std::atomic<uint32_t> m_lastHudUs{0};
    std::atomic<uint32_t> m_lastTotalUs{0};
    std::atomic<bool> m_overBudgetThrottle{false};
#ifdef AI_DEV_STRESS_TESTER
    uint64_t m_lastPlayerDebugLogMs = 0;
    bool m_prevSwarmActiveDbg = false;
    bool m_prevBoxActiveDbg = false;
#endif
};

} // namespace ai
