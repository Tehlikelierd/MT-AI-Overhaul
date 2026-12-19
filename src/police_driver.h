#pragma once
#include "road_graph.h"
#include "offroad_nav.h"
#include "pursuit_director.h"
#include <array>
#include <atomic>
#include <cstdint>

namespace ai {

// PoliceDriveMode and PoliceDriveModeName are defined in pursuit_director.h

// R3/R13 Per-vehicle physical capability & drivetrain profile
struct VehicleCapabilityProfile {
    bool offroadCapable = false;
    bool isHeavyRhino = false;
    bool isBikeOrATV = false;
    bool isDuro = false;
    bool isMuhan = false;
    bool isZydro = false;
    int differentialsCount = 1;
    bool is4WDChassis = false;         // differentialsCount >= 2
    float aLatMaxMs2 = 7.40f;
    float aBrakeMaxMs2 = 6.20f;
    float optimalSlipDeg = 8.5f;
    float maxSteerAngleDeg = 36.0f;
    float wheelbaseCm = 275.0f;
    float maxPursuitSpeedCmS = 4800.0f;
};

struct DuroDiffLockInfo {
    bool valid = false;
    int8_t idx2H = -1;
    int8_t idx4H = -1;
    int8_t activeIdx = -1;
};

// Pure testable R3/R13 vehicle capability, non-stacking grip multiplier, and Duro diff-lock selector
VehicleCapabilityProfile ClassifyVehicleCapability(const char* className, int differentialsCount = 1,
                                                   float offroadFriction = 0.5f);
float ComputeEffectiveGripMultiplier(const VehicleCapabilityProfile& cap, bool onRoad, int pavedGripBoostPct);
int8_t SelectDuroDiffLockTarget(const DuroDiffLockInfo& info, bool isOffroadHunter, bool onRoad,
                                PoliceDriveMode mode, float& offroadSec, float& pavedSec, float dt);

// Pure testable Stanley + Pure Pursuit + yaw-rate PD + slip-angle counter-steer inputs
struct SteerBreakdown {
    float ppAngle = 0.0f;
    float stanleyHeadingErr = 0.0f;
    float stanleyCteTerm = 0.0f;
    float yawDampTerm = 0.0f;
    float counterSteerTerm = 0.0f;
    float whiskerBiasCm = 0.0f;
    float trafficBiasCm = 0.0f;
    float overtakeBiasCm = 0.0f;
    float corridorMinLeftCm = -260.0f;
    float corridorMaxRightCm = 260.0f;
    float rawSteer = 0.0f;
    float clampedSteer = 0.0f;
    float rateLimitedSteer = 0.0f;
    float finalSteer = 0.0f;
    Vec3 aimPoint{};
};

struct SpeedLimiterBreakdown {
    float requestedTargetKph = 0.0f;
    float roadLimitCapKph = 999.0f;
    float lookaheadBrakeCapKph = 999.0f;
    float junctionCapKph = 999.0f;
    float slipCapKph = 999.0f;
    float trafficTTCCapKph = 999.0f;
    float whiskerCapKph = 999.0f;
    char winningLimiter[24] = "NONE";
    float throttle = 0.0f;
    float brake = 0.0f;
    float handBrake = 0.0f;
    float clutch = 0.0f;
    float downforceZ = 0.0f;
    float offroadAssistZ = 0.0f;
    float rubberbandAccel = 0.0f;
};

struct SteerInput {
    Vec3 pos{};
    float fwdX = 1.0f, fwdY = 0.0f;
    float rightX = 0.0f, rightY = 1.0f;
    float speedCmS = 0.0f;
    float fwdSpeedCmS = 0.0f;  // signed forward velocity along nose (for slip-angle beta)
    float latSpeedCmS = 0.0f;  // signed lateral slide velocity (+ = sliding right)
    float yawRateRadS = 0.0f;
    Vec3 aimPoint{};
    float roadTangentX = 1.0f, roadTangentY = 0.0f;
    bool hasRoadTangent = false;
    float crossTrackErrCm = 0.0f; // positive = vehicle is to the right of road center
    float prevSteer = 0.0f;
    float dt = 0.0167f;
    bool reversing = false;
    float desiredYawRateRadS = 0.0f;
    float optimalSlipDeg = 8.5f;
    float maxSteerAngleDeg = 36.0f;
    float signedCurvatureRadPerM = 0.0f;
    float wheelbaseCm = 275.0f;
    bool enableRoadFrameCBF = false;
    float cbfMinLeftCm = -260.0f;
    float cbfMaxRightCm = 260.0f;
    float cbfRoadLatVelCmS = 0.0f;
};

float ComputeStanleyPurePursuitSteer(const SteerInput& in, SteerBreakdown* outBreakdown = nullptr);

// Pure testable Frenet-frame (s, d) hard road-corridor lateral clamps:
// 1) Asymmetric multi-lane corridor [minLeftCm, maxRightCm] for 1/2/3/4-lane roads
float ClampLateralOffsetToCorridor(float desiredLatCm, float minLeftCm, float maxRightCm, bool offroadAllowed);
// 2) Legacy symmetric single-lane fallback
float ClampLateralOffsetToCorridor(float desiredLatCm, float roadClearanceCm, bool offroadAllowed);

// Pure testable +30% Offroad Grip Boost physics assist for ANY Police AI when offroad:
// Adds -0.30*g normal load downforce (+30% brush-tire peak friction) + lateral slide damping + mud/slope pull.
struct OffroadGripInput {
    bool onRoad = true;
    bool reversing = false;
    float fwdX = 1.0f, fwdY = 0.0f;
    float rightX = 0.0f, rightY = 1.0f;
    float fwdSpeedCmS = 0.0f;
    float latSpeedCmS = 0.0f;
    float velZCmS = 0.0f;
    float throttle = 0.0f;
    float brake = 0.0f;
};
Vec3 ComputeOffroadGripAssist(const OffroadGripInput& in);

// Pure testable artificial cornering downforce for sharp turns during pursuit:
// Speed- and corner-demand-scaled downward normal load (up to -0.80 g) + subtle lateral slip damping.
struct CornerDownforceInput {
    bool inPursuit = false;
    bool onRoad = true;
    bool reversing = false;
    float rightX = 0.0f, rightY = 1.0f;
    float speedCmS = 0.0f;
    float latSpeedCmS = 0.0f;
    float velZCmS = 0.0f;
    float absSteer = 0.0f;
    float roadCurvatureRadPerM = 0.0f;
};
Vec3 ComputeCornerDownforce(const CornerDownforceInput& in);

// Pure testable 10s offroad / stalled + 5s upside-down / 0-kph rescue auto-teleport recovery state machine
enum class RoadTeleportReason : uint8_t {
    None = 0,
    Offroad10s,
    Stalled10s,
    FlippedOrZeroKph5s
};

struct RoadTeleportState {
    float offroadSec = 0.0f;
    float slowSec = 0.0f;
    float cooldownSec = 0.0f;
    float rescueSec = 0.0f;
};

RoadTeleportReason UpdateRoadTeleportTimers(RoadTeleportState& st, bool inPursuit, bool onRoad,
                                            float speedKph, bool pinningStoppedPlayer, float dt,
                                            bool playerOffroad = false, float distToPlayerCm = 1e6f,
                                            float upZ = 1.0f,
                                            bool holdingStationaryBox = false,
                                            bool boxingOffroadAllowed = false,
                                            bool isOnBridge = false, int32_t waterBodiesCount = 0,
                                            bool waterHunterExempt = false);

// Pure testable Dynamic Tire-Grip & Slip-Limit Awareness System:
// Continuously observes slip angle (beta) & lateral accel to learn each vehicle's true grip ceiling
// and predict the exact speed at which its tires will slip and lose control!
struct TireGripAwareness {
    float perceivedMaxLatMs2 = 7.65f; // adapts per vehicle (sedan ~7.6-8.5, heavy Rhino ~5.8-6.8)
    float perceivedMaxBrakeMs2 = 6.20f; // adapts online from observed firm braking
    float prevFwdSpeedMs = 0.0f;
    bool hasPrevBrakeSample = false;
    float slipRisk = 0.0f;            // 0..1 live tire slip urgency
    bool initialized = false;
};

void UpdateTireGripAwareness(TireGripAwareness& st, bool isHeavyRhino, bool onRoad,
                             float fwdSpeedCmS, float latSpeedCmS, float yawRateRadS,
                             float absSteer, float dt, float optimalSlipDeg = 8.5f);

void UpdateBrakeGripAwareness(TireGripAwareness& st, bool isHeavyRhino, bool onRoad,
                              float fwdSpeedCmS, float latSpeedCmS, float brakeCmd, float dt);

float ComputeSlipAwareSpeedLimitCmS(const TireGripAwareness& st, float roadCurvatureRadPerM,
                                    float absSteer, bool onRoad, float curSpeedCmS = 2000.0f);

// Pure testable Strict Oncoming-Lane Quick U-Turn Direction Selector
struct UTurnDirectionResult {
    bool allowHandbrakeUTurn = false;
    float turnSign = 0.0f; // -1 = left, +1 = right
    float chosenCorridorCm = 0.0f;
};

UTurnDirectionResult SelectOncomingLaneUTurnDirection(
    bool onRoad, float minLeftCm, float maxRightCm,
    float leftWhiskerCm, float rightWhiskerCm,
    float playerLocalRightCm,
    bool offroadAllowed = false, float terrainSafety = 1.0f,
    float leftTerrainSafety = -1.0f, float rightTerrainSafety = -1.0f);

enum class UTurnTriggerAction : uint8_t {
    None = 0,
    HighSpeedHandbrake,
    BrakeToReverse,
    LowSpeedReverse
};

UTurnTriggerAction EvaluateUTurnTriggerAction(bool needUTurn, bool enableR14UTurn, bool onRoad,
                                              float corridorWidthCm, float speedCmS, bool isOnBridge);

// Pure testable suppression rule: cancels allied-cop TTC avoidance when grouping/close-in tactics initiate
bool ShouldSuppressAlliedAvoidance(bool inPursuit, BoxSlot bxSlot, SwarmSlot swSlot,
                                   float distToPlayerCm, bool isHeavyRhino);

// Pure testable road-edge fear bias: pushes paved-only units away from road shoulders (110 cm band, up to 220 cm + 35% speed cut).
float ComputeRoadEdgeFearBias(float minLeftCm, float maxRightCm, bool offroadAllowed, float& outSpeedScale);

// Pure testable Predictive Road-Edge Control Barrier Function (CBF) shield:
// overrides outward steering inside 130 cm edge band (0.55 s lateral lookahead) and triggers stabilizing brake if crossing < 30 cm.
struct RoadEdgeBarrierInput {
    float rawSteer = 0.0f;
    float minLeftCm = -260.0f;
    float maxRightCm = 260.0f;
    float roadLatVelCmS = 0.0f;
    float speedCmS = 0.0f;
    bool offroadAllowed = false;
    bool onRoad = true;
    bool corridorValid = true;
    bool reversing = false;
};
struct RoadEdgeBarrierOutput {
    float steer = 0.0f;
    float emergencyBrake = 0.0f;
    bool active = false;
};
RoadEdgeBarrierOutput ApplyRoadEdgeBarrierShield(const RoadEdgeBarrierInput& in);

// Pure testable 1-pass Laplacian polyline corner smoother (pins endpoints, zero heap allocs)
void SmoothPolyline1Pass(Vec3* pts, int count);

// Pure testable physics braking-distance look-ahead corner speed cap:
// scans upcoming polyline vertices and returns max safe speed (cm/s) right now so the cop
// brakes in a straight line BEFORE corners (dBrake = (v^2 - vCorner^2) / (2 * aBrake)).
float ComputeLookaheadBrakeTargetSpeed(const Vec3* pts, int count, Vec3 copPos,
                                       float aLatMaxMs2, float aBrakeMs2,
                                       const uint8_t* junctionFlags = nullptr,
                                       float* outJunctionCapCmS = nullptr);

// Pure testable heading-prepended polyline builder (immune to multi-lane lateral offset kinks)
int BuildHeadingPrependedPolyline(Vec3 copPos, float copFwdX, float copFwdY,
                                  const Vec3* aheadPts, int aheadCount,
                                  Vec3* outPts, int maxOutPts,
                                  const uint8_t* aheadJunctions = nullptr,
                                  uint8_t* outJunctions = nullptr);

// Pure testable unified pursuit speed precedence helper
float ComputeEffectivePursuitSpeedCap(float roadSpeedLimitCmS,
                                      bool hasContactAction, float contactTargetSpeedCmS,
                                      float heatMaxSpdCmS, float profileMaxSpdCmS,
                                      float brakeCapCmS, float slipSafeSpdCmS,
                                      bool inRamPush, float trafficMaxSpdCmS = 1e6f);

// Pure testable zero-raycast kinematic civilian TTC avoidance
struct TrafficAvoidanceInput {
    Vec3 copPos{};
    float copFwdX = 1.0f, copFwdY = 0.0f;
    float copRightX = 0.0f, copRightY = 1.0f;
    Vec3 copVel{};
    float copSpeedCmS = 0.0f;
    float corridorMinLeftCm = -260.0f;
    float corridorMaxRightCm = 260.0f;
    bool offroadAllowed = false;
    bool onRoad = true;
    int preferredSide = 0;
};

struct TrafficAvoidanceOutput {
    bool threatFound = false;
    bool mustBrake = false;
    float minTtcSec = 99.0f;
    float closestAheadCm = 1e6f;
    float lateralBiasCm = 0.0f;
    float maxSafeSpeedCmS = 1e6f;
    int chosenSide = 0;
    uintptr_t threatActor = 0;
};

TrafficAvoidanceOutput EvaluateKinematicTrafficAvoidance(
    const TrafficAvoidanceInput& in,
    const NearbyVehicleSample* traffic, int trafficCount);

// Pure testable shift-friendly longitudinal controller inputs/outputs
struct LongiInput {
    float speedCmS = 0.0f;
    float fwdSpeedCmS = 0.0f;
    float latSpeedCmS = 0.0f;
    float targetSpeedCmS = 1666.0f;
    float roadCurvatureRadPerM = 0.0f; // >= 0
    float absSteer = 0.0f;
    int32_t gear = 2;               // Motor Town raw CurrentGear (0=R, 1=N, 2=1st for neutralGear=1)
    int32_t neutralGear = 1;        // count of negative-ratio Reverse gears
    float neutralPersistSec = 0.0f; // how long vehicle has stayed in Neutral
    bool onRoad = true;
    bool pursuit = false;
    bool reversing = false;
    float obstacleDistCm = 1e6f;    // center whisker hit distance (1e6 = clear)
    bool canBypassObstacle = false;
    float aLatMaxMs2 = 8.2f;
    bool inRamPush = false;
    float yawRateRadS = 0.0f;
    float aBrakeMaxMs2 = 6.2f;
    float* ioSpeedIntegral = nullptr;
    float dt = 0.0167f;
    bool isElectric = false;
    float aeroDragScale = 1.0f;
};

struct LongiOutput {
    float throttle = 0.0f;
    float brake = 0.0f;
    float handBrake = 0.0f;
    int32_t desiredGear = -1; // -1 = let auto-transmission shift naturally; >= 0 = explicit raw SetGear index
    float effectiveTargetSpeedCmS = 0.0f;
};

LongiOutput ComputeLongitudinalControl(const LongiInput& in, SpeedLimiterBreakdown* outBreakdown = nullptr);

// Pure testable 5-ray whisker lateral avoidance solver
struct WhiskerState {
    std::array<float, 5> distCm{ 1e6f, 1e6f, 1e6f, 1e6f, 1e6f };
    float maxRangeCm = 2000.0f;
    int preferredSide = 0; // -1 = left, +1 = right, 0 = none
};

struct AvoidanceResult {
    float lateralBiasCm = 0.0f;
    float centerObstacleCm = 1e6f;
    bool canBypass = false;
    int newPreferredSide = 0;
    int hitCount = 0;
};

AvoidanceResult SolveWhiskerAvoidance(const WhiskerState& w);

// Pure testable validator: rejects degenerate 1-node or instant-backward replans
bool IsReplanPathUsable(const RoadGraph& g, const RoadPath& candidate,
                        Vec3 copPos, float fwdX, float fwdY, float speedCmS);

// Pure testable R4 Aggressive Contact (CloseIn / Ram / PIT / Pin)
enum class PursuitContactAction : uint8_t {
    None = 0,
    CloseIn,
    Ram,
    PIT,
    Pin
};

struct PursuitContactInput {
    bool inPursuit = false;
    bool isHeavyRhino = false;
    int heat = 1;
    PackRole role = PackRole::LeadTailPIT;
    uint32_t unitPhase = 0;
    float distToPlayerCm = 1e6f;
    float dotToPlayer = 0.0f;
    float playerSpeedCmS = 0.0f;
    float maxPursuitSpeedCmS = 4650.0f;
    float corridorMinLeftCm = -260.0f;
    float corridorMaxRightCm = 260.0f;
    bool offroadAllowed = false;
    bool hasNonSuspectObstacle5m = false;
    bool hasLOS = false;
    float longLeadCm = 0.0f;
    float playerLatSpeedCmS = 0.0f;
};

struct PursuitContactOutput {
    PursuitContactAction action = PursuitContactAction::None;
    float longOffsetCm = 0.0f;
    float latOffsetCm = 0.0f;
    float leadSec = 0.25f;
    float targetSpeedCmS = 0.0f;
    bool inRamPush = false;
    bool pinStopDirectBypass = false;
    bool pinningStoppedPlayer = false;
};

PursuitContactOutput EvaluatePursuitContactTactic(const PursuitContactInput& in);

// Pure testable R14 Low-Speed Boxing Tactic
struct LowSpeedBoxInput {
    BoxSlot slot = BoxSlot::None;
    Vec3 copPos{};
    Vec3 playerPos{};
    float playerFwdX = 1.0f, playerFwdY = 0.0f;
    float playerRightX = 0.0f, playerRightY = 1.0f;
    float playerFwdSpeedCmS = 0.0f;
    float playerLatSpeedCmS = 0.0f;
    float maxPursuitSpeedCmS = 4000.0f;
    float corridorMinLeftCm = -260.0f;
    float corridorMaxRightCm = 260.0f;
    bool offroadAllowed = false;
    bool frontRearEngaged = false;
};

struct LowSpeedBoxOutput {
    PoliceDriveMode driveMode = PoliceDriveMode::PursuitDirect;
    Vec3 aimPoint{};
    float targetSpeedCmS = 1800.0f;
    bool holdFullBrake = false;
    bool reverseToBlock = false;
    bool pinForward = false;
    bool holdingStationaryBox = false;
};

LowSpeedBoxOutput EvaluateLowSpeedBoxTactic(const LowSpeedBoxInput& in);

// Pure testable R14 High-Speed (> 40 kph) U-Turn FSM (Path A: 2WD/Duro-2H Handbrake; Path B: 4WD Trail-Brake + Clutch-Drop)
enum class HighSpeedUTurnPhase : uint8_t {
    Inactive = 0,
    PreScrub,
    Initiate,
    CounterFlick,
    TrailBrake,
    ClutchDrop,
    CounterSteerCatch,
    FallbackReverse,
    Done
};

struct HighSpeedUTurnState {
    HighSpeedUTurnPhase phase = HighSpeedUTurnPhase::Inactive;
    float phaseTimer = 0.0f;
    float totalTimer = 0.0f;
    float turnSign = 1.0f;
};

struct HighSpeedUTurnInput {
    bool active = false;
    bool is4WDActive = false;
    float speedCmS = 0.0f;
    float fwdSpeedCmS = 0.0f;
    float latSpeedCmS = 0.0f;
    float yawRateRadS = 0.0f;
    float headingErrRad = 0.0f;
    float dotToPlayer = -1.0f;
    float preferredTurnSign = 1.0f;
    float oppSideClearCm = 300.0f;
    float prevSteer = 0.0f;
    float dt = 0.0167f;
    int32_t gear = 3;
    int32_t neutralGear = 1;
};

struct HighSpeedUTurnOutput {
    HighSpeedUTurnPhase phase = HighSpeedUTurnPhase::Inactive;
    float throttle = 0.0f;
    float brake = 0.0f;
    float steer = 0.0f;
    float handBrake = 0.0f;
    float clutch = 0.0f;
    int32_t desiredGear = -1;
    bool finished = false;
    bool fallbackToReverse = false;
};

HighSpeedUTurnOutput EvaluateHighSpeedUTurn(HighSpeedUTurnState& st, const HighSpeedUTurnInput& in);

// V7 Pure testable Engine Starter pulse + cooldown state machine
struct StarterPulseState {
    float activeTimer = 0.0f;
    float cooldownTimer = 0.0f;
    bool starterEngaged = false;
};
bool UpdateStarterPulse(StarterPulseState& st, bool ignitionOn, bool isElectric,
                        float rpm, float speedCmS, float dt,
                        bool& outCallSetStarter, bool& outStarterOn);

// V7 Pure testable Same-Direction Lead-Chase U-Turn suppression guard
bool ShouldSuppressSameDirectionUTurn(float dotToPlayer, float copFwdX, float copFwdY,
                                      float playerFwdX, float playerFwdY, float playerFwdSpeedCmS);

// V7 Pure testable 3-Stage J-Turn Reverse U-Turn & Stuck Escape state machine
struct JTurnReverseState {
    float inGearSec = 0.0f;
    float totalSec = 0.0f;
    float targetInGearSec = 2.8f;
};
struct JTurnReverseInput {
    bool isStuckEscape = false;
    int32_t gear = 2;
    int32_t neutralGear = 1;
    float fwdSpeedCmS = 0.0f;
    float dotToPlayer = -1.0f;
    float reverseSteerSign = 1.0f;
    float dt = 0.0167f;
};
struct JTurnReverseOutput {
    float throttle = 0.0f;
    float brake = 0.0f;
    float steer = 0.0f;
    int32_t desiredGear = -1;
    bool finished = false;
};
JTurnReverseOutput EvaluateJTurnReverse(JTurnReverseState& st, const JTurnReverseInput& in);

struct NearestPoliceSummary {
    bool valid = false;
    PackRole role = PackRole::Patrol;
    PoliceDriveMode mode = PoliceDriveMode::Patrol;
    SwarmStage swarmStage = SwarmStage::None;
    BoxSlot boxSlot = BoxSlot::None;
    float distToPlayerM = 0.0f;
    float speedKph = 0.0f;
    int32_t gear = 0;
    float rpm = 0.0f;
    float throttle = 0.0f;
    float brake = 0.0f;
    float steer = 0.0f;
    bool onRoad = false;
    int pathNodes = 0;
    int whiskerHits = 0;
    bool nativeActive = true;
    bool offroadCapable = false;
    bool isOnBridge = false;
    uint8_t contactAction = 0;
    int8_t diffLockMode = 0; // 4 = 4H, 2 = 2H, 0 = N/A
};

class PolicePursuitDriver {
public:
    static constexpr size_t kMaxPoliceUnits = 32;

    static PolicePursuitDriver& Get();

    bool TickUnit(uintptr_t drivingAI, uintptr_t vehicle, uintptr_t ctrl, float dt);

    void SetNativeOverrideEnabled(bool enabled) { m_nativeEnabled.store(enabled, std::memory_order_relaxed); }
    bool IsNativeOverrideEnabled() const { return m_nativeEnabled.load(std::memory_order_relaxed); }

    void ClearAllUnits(bool resetSirens = true);
    void OnWorldChanged();
    void ReleaseUnit(uintptr_t vehicle);
    void ReleaseUnitSlot(uintptr_t vehicle);
    void ResetSlotPath(uintptr_t vehicle);
    NearestPoliceSummary SnapshotNearestSummary() const;
    void BeginFrame();

    uint64_t RamContactCount() const { return m_ramContactCount.load(std::memory_order_relaxed); }
    uint64_t BrakeFightCount() const { return m_brakeFightCount.load(std::memory_order_relaxed); }
    uint64_t StallCount() const { return m_stallCount.load(std::memory_order_relaxed); }
    uint64_t ShiftLoopCount() const { return m_shiftLoopCount.load(std::memory_order_relaxed); }
    uint64_t SlotEvictionCount() const { return m_slotEvictions.load(std::memory_order_relaxed); }

    // Test helpers (usable in AI_UNIT_TEST_BUILD without UEBridge)
    void ClearSlotsForTest();
    bool AllocSlotForTest(uintptr_t vehicle, uint64_t nowMs);
    void ResetSlotEvictionsForTest() { m_slotEvictions.store(0, std::memory_order_relaxed); }

private:
    struct UnitSlot {
        uintptr_t vehicle = 0;
        uint64_t lastSeenMs = 0;
        uint64_t lastControlMs = 0;
        uint64_t lastWhiskerMs = 0;
        uint64_t lastLosMs = 0;
        uint64_t lastReplanMs = 0;
        uint64_t lastTraceMs = 0;
        uint64_t lastGearCmdMs = 0;
        uint64_t lastTpTickMs = 0;
        uint64_t lastWakeMs = 0;
        uint64_t lastSirenKeepaliveMs = 0;
        uint64_t lastDebugLogMs = 0;
        Vec3 lastDispPos{};
        bool hasLastDispPos = false;
        float dispSpeedKph = 0.0f;

        PoliceDriveMode mode = PoliceDriveMode::Patrol;
        VehicleCapabilityProfile cap{};
        bool checkedCap = false;
        char vehClassName[32]{};
        DuroDiffLockInfo diffLock{};
        bool diffLockChecked = false;
        float duroOffroadSec = 0.0f;
        float duroPavedSec = 0.0f;

        TireGripAwareness gripAware{};
        OffroadNavState offroadNav{};
        RoadPath path{};
        int32_t patrolNode = -1;
        uint32_t unitSeed = 1;
        bool isHeavyRhino = false;
        bool checkedRhinoClass = false;
        bool paintedBlackOk = false;
        int blackPaintAttempts = 0;
        uint64_t lastPaintTryMs = 0;
        bool lastLOS = false;

        RoadTeleportState tpState{};
        HighSpeedUTurnState uturnState{};
        float uturnPreferredSign = 1.0f;
        float uturnChosenCorridorCm = 320.0f;

        float prevYawDeg = 0.0f;
        bool hasPrevYaw = false;
        float yawRateRadS = 0.0f;
        float prevSteer = 0.0f;
        float stuckTimer = 0.0f;
        float reverseTimer = 0.0f;
        float uturnCooldown = 0.0f;
        float neutralPersistSec = 0.0f;
        float slopeStallSec = 0.0f;
        float swarmBrakeRampSec = 0.0f;
        float reverseSteerSign = 1.0f;
        bool reverseIsStuckEscape = false;
        JTurnReverseState jturnState{};
        StarterPulseState starterState{};
        int32_t prevGear = 2;
        int32_t lastCommandedGear = -99;
        float gearHoldTimer = 0.0f;
        int shiftBounceCount = 0;
        uint64_t shiftBounceWindowMs = 0;

        bool waterHunterActive = false;
        float waterPursuitRemainingSec = 0.0f;
        float waterPursuitCooldownSec = 0.0f;

        int overtakeSide = 0;
        float overtakeTimer = 0.0f;
        uintptr_t overtakenCopActor = 0;
        Vec3 overtakenCopPos{};

        WhiskerState whiskers{};
        std::array<uintptr_t, 5> whiskerHitActors{};
        int lastWhiskerHits = 0;

        float holdThrottle = 0.0f;
        float holdBrake = 0.0f;
        float holdSteer = 0.0f;
        float holdHandBrake = 0.0f;
        float holdClutch = 0.0f;
        Vec3 holdDownforce{ 0.0f, 0.0f, 0.0f };
        Vec3 holdRubberband{ 0.0f, 0.0f, 0.0f };
        float speedIntegral = 0.0f;
        uint64_t lastDownshiftMs = 0;
        bool sportShiftActive = false;
        Vec3 closeInPts[32]{};
        uint8_t closeInJunc[32]{};
        int closeInCount = 0;
        uint64_t lastCloseInAStarMs = 0;
        int32_t lastCloseInCopNode = -1;
        int32_t lastCloseInPlyNode = -1;
        bool sirenOn = false;
        bool prevRamContact = false;
    };

    bool TickUnitImpl(uintptr_t drivingAI, uintptr_t vehicle, uintptr_t ctrl, float dt);
    static bool InvokeTickUnitSEH(PolicePursuitDriver* self, uintptr_t drivingAI, uintptr_t vehicle,
                                  uintptr_t ctrl, float dt, bool* outFaulted);
    UnitSlot* FindOrAllocSlot(uintptr_t vehicle, uint64_t nowMs);
    void UpdateWhiskers(UnitSlot& slot, uintptr_t vehicle, const uintptr_t* ignoreActors, int ignoreCount,
                        const Vec3& pos, float fwdX, float fwdY, float rightX, float rightY, float speedCmS);

    std::array<UnitSlot, kMaxPoliceUnits> m_units{};
    std::atomic<bool> m_nativeEnabled{true};
    std::atomic<uint64_t> m_frameCounter{0};
    std::atomic<int> m_frameReplans{0};
    std::atomic<int> m_frameWhiskerCops{0};

    mutable std::atomic<bool> m_nearValid{false};
    std::atomic<uint8_t> m_nearRole{0};
    std::atomic<uint8_t> m_nearMode{0};
    std::atomic<uint8_t> m_nearSwarmStage{0};
    std::atomic<uint8_t> m_nearBoxSlot{0};
    std::atomic<float> m_nearDistM{999.0f};
    std::atomic<float> m_nearSpeedKph{0.0f};
    std::atomic<int32_t> m_nearGear{0};
    std::atomic<float> m_nearRpm{0.0f};
    std::atomic<float> m_nearThrottle{0.0f};
    std::atomic<float> m_nearBrake{0.0f};
    std::atomic<float> m_nearSteer{0.0f};
    std::atomic<bool> m_nearOnRoad{false};
    std::atomic<int> m_nearPathNodes{0};
    std::atomic<int> m_nearWhiskerHits{0};
    std::atomic<uint64_t> m_nearLastUpdateMs{0};
    std::atomic<bool> m_nearOffroadCapable{false};
    std::atomic<bool> m_nearIsOnBridge{false};
    std::atomic<uint8_t> m_nearContactAction{0};
    std::atomic<int8_t> m_nearDiffLockMode{0};

    std::atomic<uint64_t> m_ramContactCount{0};
    std::atomic<uint64_t> m_brakeFightCount{0};
    std::atomic<uint64_t> m_stallCount{0};
    std::atomic<uint64_t> m_shiftLoopCount{0};
    std::atomic<uint64_t> m_slotEvictions{0};
};

} // namespace ai
