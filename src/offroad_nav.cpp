#include "offroad_nav.h"
#ifndef AI_UNIT_TEST_BUILD
#include "ue_bridge.h"
#endif
#include <algorithm>
#include <cmath>

namespace ai {

static constexpr float kOffPi = 3.14159265358979323846f;
static constexpr float kOffDeg2Rad = kOffPi / 180.0f;
static constexpr float kOffRad2Deg = 180.0f / kOffPi;

constexpr float OffroadPolarScan::kRayAnglesDeg[OffroadPolarScan::kRayCount];

static float ClampOff(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

// Interpolates vehicle-width-convolved clearance (cm) at any query angle in [-75..+75] deg.
static float SampleWidthConvolvedClearance(const OffroadPolarScan& scan, float angleDeg) {
    if (!std::isfinite(angleDeg)) return 0.0f;
    float maxRange = (std::isfinite(scan.maxRangeCm) && scan.maxRangeCm > 0.0f) ? scan.maxRangeCm : 2800.0f;
    auto safeDist = [&](int idx) -> float {
        float v = scan.distCm[(size_t)idx];
        return std::isfinite(v) ? ClampOff(v, 0.0f, maxRange) : 0.0f;
    };

    float conv[OffroadPolarScan::kRayCount];
    for (int i = 0; i < OffroadPolarScan::kRayCount; ++i) {
        float c = safeDist(i);
        if (i > 0) c = (std::min)(c, safeDist(i - 1) * 1.18f + 160.0f);
        if (i + 1 < OffroadPolarScan::kRayCount)
            c = (std::min)(c, safeDist(i + 1) * 1.18f + 160.0f);
        conv[i] = c;
    }

    if (angleDeg <= OffroadPolarScan::kRayAnglesDeg[0]) return conv[0];
    if (angleDeg >= OffroadPolarScan::kRayAnglesDeg[OffroadPolarScan::kRayCount - 1])
        return conv[OffroadPolarScan::kRayCount - 1];

    for (int i = 0; i + 1 < OffroadPolarScan::kRayCount; ++i) {
        float a0 = OffroadPolarScan::kRayAnglesDeg[i];
        float a1 = OffroadPolarScan::kRayAnglesDeg[i + 1];
        if (angleDeg >= a0 && angleDeg <= a1) {
            float t = (angleDeg - a0) / (a1 - a0);
            return conv[i] * (1.0f - t) + conv[i + 1] * t;
        }
    }
    return conv[4];
}

// Interpolates width-aware terrain safety [0..1] at any query angle in [-75..+75] deg.
static float SampleTerrainSafety(const OffroadPolarScan& scan, float angleDeg) {
    if (!std::isfinite(angleDeg)) return 0.0f;
    auto safeTS = [&](int idx) -> float {
        float v = scan.terrainSafety[(size_t)idx];
        return std::isfinite(v) ? ClampOff(v, 0.0f, 1.0f) : 0.0f;
    };

    float conv[OffroadPolarScan::kRayCount];
    for (int i = 0; i < OffroadPolarScan::kRayCount; ++i) {
        float s = safeTS(i);
        if (i > 0)
            s = (std::min)(s, safeTS(i - 1) + 0.45f);
        if (i + 1 < OffroadPolarScan::kRayCount)
            s = (std::min)(s, safeTS(i + 1) + 0.45f);
        conv[i] = s;
    }

    if (angleDeg <= OffroadPolarScan::kRayAnglesDeg[0]) return conv[0];
    if (angleDeg >= OffroadPolarScan::kRayAnglesDeg[OffroadPolarScan::kRayCount - 1])
        return conv[OffroadPolarScan::kRayCount - 1];

    for (int i = 0; i + 1 < OffroadPolarScan::kRayCount; ++i) {
        float a0 = OffroadPolarScan::kRayAnglesDeg[i];
        float a1 = OffroadPolarScan::kRayAnglesDeg[i + 1];
        if (angleDeg >= a0 && angleDeg <= a1) {
            float t = (angleDeg - a0) / (a1 - a0);
            return conv[i] * (1.0f - t) + conv[i + 1] * t;
        }
    }
    return conv[4];
}

OffroadSteeringResult SolveOffroadPolarSteering(const OffroadPolarScan& scan,
                                                Vec3 copPos, float fwdX, float fwdY,
                                                float rightX, float rightY,
                                                Vec3 goalPos, float prevChosenAngleDeg,
                                                bool hasPrevAngle, float maxSpeedCmS) {
    OffroadSteeringResult res{};

    if (!std::isfinite(copPos.x) || !std::isfinite(copPos.y) ||
        !std::isfinite(goalPos.x) || !std::isfinite(goalPos.y) ||
        !std::isfinite(fwdX) || !std::isfinite(fwdY) ||
        !std::isfinite(rightX) || !std::isfinite(rightY)) {
        res.aimPoint = (std::isfinite(copPos.x) && std::isfinite(copPos.y) && std::isfinite(copPos.z))
                           ? copPos
                           : Vec3{};
        res.chosenAngleDeg = 0.0f;
        res.corridorClearanceCm = 0.0f;
        res.recommendedSpeedCmS = 0.0f;
        res.needReverseEscape = false;
        return res;
    }

    Vec3 safeGoal = goalPos;
    if (!std::isfinite(safeGoal.z)) {
        safeGoal.z = std::isfinite(copPos.z) ? copPos.z : 0.0f;
    }
    float safeMaxSpeed = (std::isfinite(maxSpeedCmS) && maxSpeedCmS >= 0.0f) ? maxSpeedCmS : 1200.0f;
    if (!std::isfinite(prevChosenAngleDeg)) {
        hasPrevAngle = false;
        prevChosenAngleDeg = 0.0f;
    }

    float dx = safeGoal.x - copPos.x;
    float dy = safeGoal.y - copPos.y;
    float goalDist = std::sqrt(dx * dx + dy * dy);
    if (!std::isfinite(goalDist)) {
        res.aimPoint = std::isfinite(copPos.z) ? copPos : Vec3{ copPos.x, copPos.y, 0.0f };
        res.chosenAngleDeg = 0.0f;
        res.corridorClearanceCm = 0.0f;
        res.recommendedSpeedCmS = 0.0f;
        return res;
    }
    float goalFwd = (goalDist > 1.0f) ? ((dx * fwdX + dy * fwdY) / goalDist) : 1.0f;
    float goalRight = (goalDist > 1.0f) ? ((dx * rightX + dy * rightY) / goalDist) : 0.0f;
    float goalAngleDeg = std::atan2(goalRight, goalFwd) * kOffRad2Deg;
    if (!std::isfinite(goalAngleDeg)) goalAngleDeg = 0.0f;

    // If scan hasn't populated yet, steer directly toward goal safely
    if (!scan.valid) {
        res.aimPoint = safeGoal;
        res.chosenAngleDeg = ClampOff(goalAngleDeg, -75.0f, 75.0f);
        res.corridorClearanceCm = 2400.0f;
        res.recommendedSpeedCmS = ClampOff(safeMaxSpeed * 0.75f, 1200.0f, 2400.0f);
        return res;
    }

    // Clamp desired angle into forward hemisphere evaluation range [-80..+80]
    float clampedGoalDeg = ClampOff(goalAngleDeg, -80.0f, 80.0f);
    float maxRangeCm = (std::isfinite(scan.maxRangeCm) && scan.maxRangeCm > 0.0f) ? scan.maxRangeCm : 2800.0f;

    // Evaluate 17 candidate headings (-80, -70, ..., 0, ..., +70, +80 deg)
    float bestScore = -1e9f;
    float bestAngleDeg = 0.0f;
    float bestClearCm = 0.0f;
    float bestTerrainSafety = 1.0f;
    float maxAnyClearCm = 0.0f;
    bool anyTerrainSafe = false;
    float leftOpenSum = 0.0f, rightOpenSum = 0.0f;

    for (int i = 0; i < OffroadPolarScan::kRayCount; ++i) {
        float rawD = scan.distCm[(size_t)i];
        float d = std::isfinite(rawD) ? ClampOff(rawD, 0.0f, maxRangeCm) : 0.0f;
        float rawS = scan.terrainSafety[(size_t)i];
        float s = std::isfinite(rawS) ? ClampOff(rawS, 0.0f, 1.0f) : 0.0f;
        float w = 0.05f + 0.95f * s;
        if (i < 4) leftOpenSum += d * w;
        else if (i > 4) rightOpenSum += d * w;
    }

    for (int step = -8; step <= 8; ++step) {
        float candDeg = (float)step * 10.0f;
        float clearCm = SampleWidthConvolvedClearance(scan, candDeg);
        float tSafe = SampleTerrainSafety(scan, candDeg);
        if (tSafe >= 0.15f) anyTerrainSafe = true;

        float safeClear = (tSafe < 0.15f) ? (std::min)(clearCm, 420.0f) : clearCm;
        if (safeClear > maxAnyClearCm) maxAnyClearCm = safeClear;

        // If goal is closer than the obstacle along this ray, the goal itself is clear!
        float effClear = (goalDist < clearCm && std::fabs(candDeg - goalAngleDeg) < 18.0f)
                             ? maxRangeCm
                             : clearCm;
        if (tSafe < 0.15f) {
            effClear = (std::min)(effClear, 420.0f);
        }

        float clearNorm = ClampOff(effClear / 2200.0f, 0.0f, 1.0f);
        float goalAlign = std::cos((candDeg - clampedGoalDeg) * kOffDeg2Rad);
        float contBonus = hasPrevAngle
                              ? (0.28f * (std::max)(0.0f, 1.0f - std::fabs(candDeg - prevChosenAngleDeg) / 45.0f))
                              : 0.0f;
        float turnPenalty = 0.10f * (std::fabs(candDeg) / 80.0f);

        // Hard penalty for headings blocked within 6.5 m (prevents driving into trees/boulders!)
        float blockPenalty = (effClear < 650.0f) ? (1.8f * (1.0f - effClear / 650.0f)) : 0.0f;
        float terrainPenalty = (tSafe < 0.15f) ? 3.0f : (2.15f * (1.0f - tSafe));

        float score = 1.05f * goalAlign + 0.95f * clearNorm + contBonus
                      - turnPenalty - blockPenalty - terrainPenalty;
        if (score > bestScore) {
            bestScore = score;
            bestAngleDeg = candDeg;
            bestClearCm = effClear;
            bestTerrainSafety = tSafe;
        }
    }

    // Dead-end / dense treeline / cliff box-in detection: all-cliff scan OR every forward corridor blocked < 5.2 m!
    if (!anyTerrainSafe || (maxAnyClearCm < 520.0f && goalDist > 800.0f)) {
        res.needReverseEscape = true;
        // Reverse-pivot nose toward the wider open side
        res.reverseSteerSign = (rightOpenSum >= leftOpenSum) ? -1.0f : +1.0f;
        res.chosenAngleDeg = bestAngleDeg;
        res.corridorClearanceCm = maxAnyClearCm;
        res.recommendedSpeedCmS = 500.0f;
        res.aimPoint = safeGoal;
        return res;
    }

    // Project smooth aimPoint along chosen clear corridor
    float rad = bestAngleDeg * kOffDeg2Rad;
    float ca = std::cos(rad), sa = std::sin(rad);
    float dirX = fwdX * ca + rightX * sa;
    float dirY = fwdY * ca + rightY * sa;
    float lookDist = ClampOff((std::min)(goalDist, bestClearCm * 0.85f), 900.0f, 2200.0f);

    res.aimPoint = Vec3{
        copPos.x + dirX * lookDist,
        copPos.y + dirY * lookDist,
        safeGoal.z
    };
    res.chosenAngleDeg = bestAngleDeg;
    res.corridorClearanceCm = bestClearCm;

    // Speed scales smoothly with corridor openness, turning angle & terrain safety:
    // flies across open fields at up to maxSpeedCmS, slows cleanly on slopes & tight trees!
    float clearFactor = ClampOff((bestClearCm - 500.0f) / 1800.0f, 0.30f, 1.0f);
    float turnFactor  = ClampOff(1.0f - (std::fabs(bestAngleDeg) / 95.0f) * 0.55f, 0.45f, 1.0f);
    float terrainFactor = ClampOff(0.45f + 0.55f * bestTerrainSafety, 0.45f, 1.0f);
    float recSpd = safeMaxSpeed * clearFactor * turnFactor * terrainFactor;
    float minSpd = (bestTerrainSafety < 0.80f) ? (std::min)(600.0f, safeMaxSpeed)
                                               : (std::min)(950.0f, safeMaxSpeed);
    res.recommendedSpeedCmS = ClampOff(recSpd, minSpd, safeMaxSpeed);
    return res;
}

bool SelectBestRoadReentry(const RoadGraph& g, const OffroadPolarScan& scan,
                           Vec3 copPos, float fwdX, float fwdY, float rightX, float rightY,
                           Vec3 playerPos, bool hasPlayer,
                           Vec3& outReentryPos, float& outTanX, float& outTanY) {
    if (!g.IsLoaded()) return false;

    int32_t nearN = g.FindNearestNode(copPos, 25000.0f, 2.5f);
    if (nearN < 0) return false;

    const auto& baseNode = g.Node(nearN);
    // Walk forward along the road in the direction that moves closer to the player (or aligned with cop)
    float walkDirX = baseNode.dx, walkDirY = baseNode.dy;
    if (hasPlayer) {
        float toPx = playerPos.x - baseNode.x;
        float toPy = playerPos.y - baseNode.y;
        if (toPx * walkDirX + toPy * walkDirY < 0.0f) {
            walkDirX = -walkDirX;
            walkDirY = -walkDirY;
        }
    } else if (fwdX * walkDirX + fwdY * walkDirY < 0.0f) {
        walkDirX = -walkDirX;
        walkDirY = -walkDirY;
    }

    static constexpr float kAheadDists[4] = { 1500.0f, 3000.0f, 4500.0f, 6000.0f };
    float bestScore = -1e9f;
    bool found = false;

    for (int ci = 0; ci < 4; ++ci) {
        int32_t candN = g.PredictAheadNode(nearN, walkDirX, walkDirY, kAheadDists[ci]);
        if (candN < 0) candN = nearN;
        const auto& cn = g.Node(candN);

        // Filter out steep cliffs / elevated overpasses (> 4.0 m Z delta)
        float dz = std::fabs(cn.z - copPos.z);
        if (dz > 400.0f) continue;

        float dx = cn.x - copPos.x;
        float dy = cn.y - copPos.y;
        float dist = std::sqrt(dx * dx + dy * dy);
        if (dist < 100.0f) continue;

        float ux = dx / dist, uy = dy / dist;
        // Shallow merge alignment: prefer points ahead of cop AND shallow angle onto road spline
        float copAlign = ux * fwdX + uy * fwdY;
        float mergeShallow = std::fabs(ux * cn.dx + uy * cn.dy);

        // Polar obstacle clearance & terrain safety along the direction toward this road re-entry point!
        float candAngleDeg = std::atan2(ux * rightX + uy * rightY, ux * fwdX + uy * fwdY) * kOffRad2Deg;
        float clearNorm = 0.7f;
        float terrainPenalty = 0.0f;
        if (scan.valid && std::fabs(candAngleDeg) <= 80.0f) {
            float tSafe = SampleTerrainSafety(scan, candAngleDeg);
            clearNorm = ClampOff(SampleWidthConvolvedClearance(scan, candAngleDeg) / 2200.0f, 0.0f, 1.0f)
                        * ClampOff(0.25f + 0.75f * tSafe, 0.25f, 1.0f);
            terrainPenalty = (tSafe < 0.25f) ? 2.5f : (1.2f * (1.0f - tSafe));
        }

        float distPenalty = dist / 12000.0f;
        float zPenalty = dz / 350.0f;
        float score = 0.85f * copAlign + 0.65f * mergeShallow + 1.15f * clearNorm - distPenalty - zPenalty - terrainPenalty;

        if (score > bestScore) {
            bestScore = score;
            outReentryPos = Vec3{ cn.x, cn.y, cn.z };
            outTanX = (ux * cn.dx + uy * cn.dy >= 0.0f) ? cn.dx : -cn.dx;
            outTanY = (ux * cn.dx + uy * cn.dy >= 0.0f) ? cn.dy : -cn.dy;
            found = true;
        }
    }

    if (!found) {
        if (std::fabs(baseNode.z - copPos.z) > 400.0f) return false;
        outReentryPos = Vec3{ baseNode.x + walkDirX * 1500.0f, baseNode.y + walkDirY * 1500.0f, baseNode.z };
        outTanX = walkDirX;
        outTanY = walkDirY;
        return true;
    }
    return true;
}

#ifndef AI_UNIT_TEST_BUILD
void UpdateOffroadPolarScan(OffroadPolarScan& scan, uintptr_t vehicle, uintptr_t ignorePlayerPawn,
                            const Vec3& pos, float fwdX, float fwdY, float rightX, float rightY,
                            float speedCmS, bool offroadCapable,
                            const uintptr_t* extraIgnoreActors, int extraIgnoreCount) {
    float maxRange = ClampOff(2200.0f + speedCmS * 0.40f, 2200.0f, 3400.0f);
    scan.maxRangeCm = maxRange;
    scan.terrainSafety.fill(1.0f);
    scan.curGroundNormalZ = 1.0f;

    // Lowered bumper-clear origin (+72 cm Z) + slight upward pitch (+0.5%) with capability-aware
    // slope threshold so sedans detect steep 38-56 deg berms/rock steps as obstacles!
    Vec3 origin{ pos.x + fwdX * 225.0f, pos.y + fwdY * 225.0f, pos.z + 72.0f };
    auto& bridge = UEBridge::Get();
    const float minBlockingNormalZ = offroadCapable ? 0.55f : 0.78f;
    const uintptr_t* ignPtr = (extraIgnoreActors && extraIgnoreCount > 0)
                                  ? extraIgnoreActors
                                  : (ignorePlayerPawn ? &ignorePlayerPawn : nullptr);
    const int ignCnt = (extraIgnoreActors && extraIgnoreCount > 0)
                           ? extraIgnoreCount
                           : (ignorePlayerPawn ? 1 : 0);

    for (int i = 0; i < OffroadPolarScan::kRayCount; ++i) {
        float ang = OffroadPolarScan::kRayAnglesDeg[i] * kOffDeg2Rad;
        float ca = std::cos(ang), sa = std::sin(ang);
        float rx = fwdX * ca + rightX * sa;
        float ry = fwdY * ca + rightY * sa;
        float len = (std::fabs(OffroadPolarScan::kRayAnglesDeg[i]) >= 50.0f) ? (maxRange * 0.72f) : maxRange;
        Vec3 end{ origin.x + rx * len, origin.y + ry * len, origin.z + len * 0.005f };
        float hitDist = 0.0f;
        scan.distCm[(size_t)i] = bridge.LineTraceBumperClear(vehicle, origin, end, hitDist,
                                                             ignPtr, ignCnt, minBlockingNormalZ, nullptr)
                                     ? hitDist
                                     : maxRange;
    }

    auto evalGroundProbe = [&](float probeDist, bool hit, float impactZ, float normalZ) -> float {
        float maxDrop = ClampOff(probeDist * (offroadCapable ? 0.58f : 0.38f), 160.0f, 380.0f);
        float dz = impactZ - pos.z;
        if (!hit || dz < -maxDrop) return 0.0f;

        float maxClimbGrade = offroadCapable ? 0.65f : 0.40f;
        if (dz / probeDist > maxClimbGrade) return 0.0f;

        if (offroadCapable) {
            return ClampOff((normalZ - 0.77f) / (0.84f - 0.77f), 0.0f, 1.0f);
        }
        return ClampOff((normalZ - 0.87f) / (0.92f - 0.87f), 0.0f, 1.0f);
    };

    // 5 forward downward ground probes (-32, -15, 0, +15, +32 deg)
    float probeDist = ClampOff(600.0f + speedCmS * 0.28f, 600.0f, 1300.0f);
    for (int i = 2; i <= 6; ++i) {
        float ang = OffroadPolarScan::kRayAnglesDeg[i] * kOffDeg2Rad;
        float ca = std::cos(ang), sa = std::sin(ang);
        float rx = fwdX * ca + rightX * sa;
        float ry = fwdY * ca + rightY * sa;
        Vec3 pStart{ pos.x + rx * probeDist, pos.y + ry * probeDist, pos.z + 260.0f };
        Vec3 pEnd  { pos.x + rx * probeDist, pos.y + ry * probeDist, pos.z - 650.0f };
        float impZ = 0.0f, nZ = 0.0f;
        bool hit = bridge.LineTraceGroundInfo(vehicle, pStart, pEnd, impZ, nZ);
        scan.terrainSafety[(size_t)i] = evalGroundProbe(probeDist, hit, impZ, nZ);
    }

    // 1 near-cliff downward ground probe (380 cm straight ahead)
    {
        constexpr float kNearDist = 380.0f;
        Vec3 nStart{ pos.x + fwdX * kNearDist, pos.y + fwdY * kNearDist, pos.z + 240.0f };
        Vec3 nEnd  { pos.x + fwdX * kNearDist, pos.y + fwdY * kNearDist, pos.z - 600.0f };
        float nearImpZ = 0.0f, nearNZ = 0.0f;
        bool nearHit = bridge.LineTraceGroundInfo(vehicle, nStart, nEnd, nearImpZ, nearNZ);
        scan.curGroundNormalZ = nearHit ? nearNZ : 0.0f;
        float nearSafe = evalGroundProbe(kNearDist, nearHit, nearImpZ, nearNZ);
        scan.terrainSafety[4] = (std::min)(scan.terrainSafety[4], nearSafe);
    }

    // Inherit outer side-heading terrain safety from +/-32 deg probes
    scan.terrainSafety[0] = scan.terrainSafety[2];
    scan.terrainSafety[1] = scan.terrainSafety[2];
    scan.terrainSafety[7] = scan.terrainSafety[6];
    scan.terrainSafety[8] = scan.terrainSafety[6];

    scan.valid = true;
}
#endif

} // namespace ai
