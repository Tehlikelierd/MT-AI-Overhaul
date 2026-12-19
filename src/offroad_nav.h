#pragma once
#include "road_graph.h"
#include <array>
#include <cstdint>

namespace ai {

// ============================================================================
// Comprehensive Offroad Route Finding & Polar Context-Steering (VFH) Navigator
// Pure, zero-heap-alloc offroad pathing:
//   1. 9-ray slope-filtered polar obstacle scanner (ignores driveable hills,
//      detects trees, boulders, fences, guardrails, walls, buildings)
//   2. Vehicle-width-convolved 17-heading Context Steering / VFH solver
//      (weaves cleanly around obstacles with heading continuity hysteresis)
//   3. Cliff-safe multi-candidate shallow road re-entry (+15/+30/+45/+60 m)
//   4. Dead-end / treeline box-in reverse escape detection
// ============================================================================

struct OffroadPolarScan {
    static constexpr int kRayCount = 9;
    // Angles in degrees: left (-75) to right (+75)
    static constexpr float kRayAnglesDeg[kRayCount] = {
        -75.0f, -52.0f, -32.0f, -15.0f, 0.0f, +15.0f, +32.0f, +52.0f, +75.0f
    };

    std::array<float, kRayCount> distCm{
        2400.0f, 2400.0f, 2800.0f, 2800.0f, 2800.0f, 2800.0f, 2800.0f, 2400.0f, 2400.0f
    };
    std::array<float, kRayCount> terrainSafety{
        1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f
    };
    float curGroundNormalZ = 1.0f;
    float maxRangeCm = 2800.0f;
    bool valid = false;
};

struct OffroadNavState {
    OffroadPolarScan scan{};
    uint64_t lastScanMs = 0;
    float prevChosenAngleDeg = 0.0f;
    bool hasPrevAngle = false;
    bool inRoadReentryMode = false; // hysteresis to eliminate OFFROAD_RECOV <-> PURSUIT_ROAD thrashing!
};

struct OffroadSteeringResult {
    Vec3 aimPoint{};
    float chosenAngleDeg = 0.0f;
    float corridorClearanceCm = 2800.0f;
    float recommendedSpeedCmS = 2200.0f;
    bool needReverseEscape = false;
    float reverseSteerSign = 1.0f;
};

// Pure testable 17-heading width-convolved Polar VFH / Context Steering solver.
OffroadSteeringResult SolveOffroadPolarSteering(const OffroadPolarScan& scan,
                                                Vec3 copPos, float fwdX, float fwdY,
                                                float rightX, float rightY,
                                                Vec3 goalPos, float prevChosenAngleDeg,
                                                bool hasPrevAngle, float maxSpeedCmS);

// Pure testable multi-candidate cliff-safe shallow road re-entry selector (+15/+30/+45/+60 m).
// Picks the road re-entry point with the shallowest merge angle & highest polar obstacle clearance!
bool SelectBestRoadReentry(const RoadGraph& g, const OffroadPolarScan& scan,
                           Vec3 copPos, float fwdX, float fwdY, float rightX, float rightY,
                           Vec3 playerPos, bool hasPlayer,
                           Vec3& outReentryPos, float& outTanX, float& outTanY);

#ifndef AI_UNIT_TEST_BUILD
// Performs 9-ray slope-filtered polar obstacle scan + 6-ray terrain safety probe on the game thread.
void UpdateOffroadPolarScan(OffroadPolarScan& scan, uintptr_t vehicle, uintptr_t ignorePlayerPawn,
                            const Vec3& pos, float fwdX, float fwdY, float rightX, float rightY,
                            float speedCmS, bool offroadCapable = true,
                            const uintptr_t* extraIgnoreActors = nullptr, int extraIgnoreCount = 0);
#endif

} // namespace ai
