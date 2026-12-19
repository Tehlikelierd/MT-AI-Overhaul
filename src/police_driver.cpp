#include "police_driver.h"
#include "suspect_learner.h"
#ifndef AI_UNIT_TEST_BUILD
#include "../include/mt_plugin.hpp"
#include "ue_bridge.h"
#include "trace_logger.h"
#ifdef AI_DEV_STRESS_TESTER
#include "driving_debugger.h"
#endif
#include <windows.h>
#endif
#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

namespace ai {

static constexpr float kPi = 3.14159265358979323846f;
static constexpr float kDeg2Rad = kPi / 180.0f;
static constexpr float kRad2Deg = 180.0f / kPi;

static float ClampF(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static float WrapAngleDeg(float deg) {
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

static float WrapAngleRad(float rad) {
    while (rad > kPi) rad -= 2.0f * kPi;
    while (rad < -kPi) rad += 2.0f * kPi;
    return rad;
}

static void ComputePolylineMetrics(const Vec3* pts, int count, Vec3 pos,
                                   float& outSignedCurvRadPerM, float& outMaxKappa,
                                   float& outFrenetCteCm, float& outSegTanX, float& outSegTanY) {
    outSignedCurvRadPerM = 0.0f;
    outMaxKappa = 0.0f;
    outFrenetCteCm = 0.0f;
    outSegTanX = 1.0f;
    outSegTanY = 0.0f;
    if (!pts || count < 2) return;

    int bestSeg = 0;
    float bestD2 = 1e30f;
    for (int i = 0; i + 1 < count; ++i) {
        float ax = pts[i].x, ay = pts[i].y;
        float bx = pts[i + 1].x, by = pts[i + 1].y;
        float sx = bx - ax, sy = by - ay;
        float slen2 = sx * sx + sy * sy;
        float t = (slen2 > 1.0f) ? ClampF(((pos.x - ax) * sx + (pos.y - ay) * sy) / slen2, 0.0f, 1.0f) : 0.0f;
        float px = ax + sx * t, py = ay + sy * t;
        float d2 = (pos.x - px) * (pos.x - px) + (pos.y - py) * (pos.y - py);
        if (d2 < bestD2) {
            bestD2 = d2;
            bestSeg = i;
        }
    }

    float sx = pts[bestSeg + 1].x - pts[bestSeg].x;
    float sy = pts[bestSeg + 1].y - pts[bestSeg].y;
    float sl = std::sqrt(sx * sx + sy * sy);
    if (sl > 10.0f) {
        outSegTanX = sx / sl;
        outSegTanY = sy / sl;
        float rx = -outSegTanY, ry = outSegTanX;
        outFrenetCteCm = (pos.x - pts[bestSeg].x) * rx + (pos.y - pts[bestSeg].y) * ry;
    }

    int lookEnd = (count < bestSeg + 6) ? (count - 2) : (bestSeg + 4);
    float signedSum = 0.0f;
    int signedCnt = 0;
    for (int i = bestSeg; i < lookEnd; ++i) {
        float v1x = pts[i + 1].x - pts[i].x;
        float v1y = pts[i + 1].y - pts[i].y;
        float v2x = pts[i + 2].x - pts[i + 1].x;
        float v2y = pts[i + 2].y - pts[i + 1].y;
        float l1 = std::sqrt(v1x * v1x + v1y * v1y);
        float l2 = std::sqrt(v2x * v2x + v2y * v2y);
        if (l1 < 50.0f || l2 < 50.0f) continue;
        float dot = ClampF((v1x * v2x + v1y * v2y) / (l1 * l2), -1.0f, 1.0f);
        float dTheta = std::acos(dot);
        float crossZ = (v1x * v2y - v1y * v2x) / (l1 * l2);
        float sign = (crossZ >= 0.0f) ? 1.0f : -1.0f;
        float avgM = (std::max)((l1 + l2) * 0.005f, 4.5f);
        float kappa = dTheta / avgM;
        if (kappa > outMaxKappa) outMaxKappa = kappa;
        if (i < bestSeg + 2) {
            signedSum += sign * kappa;
            ++signedCnt;
        }
    }
    if (signedCnt > 0) {
        outSignedCurvRadPerM = signedSum / (float)signedCnt;
    }
}

// ============================================================================
// R3 / R13 Pure Capability, Non-Stacking Grip & Duro Diff-Lock Helpers
// ============================================================================
VehicleCapabilityProfile ClassifyVehicleCapability(const char* className, int differentialsCount,
                                                   float offroadFriction) {
    VehicleCapabilityProfile p{};
    std::string nm = className ? className : "";
    for (auto& c : nm) c = (char)std::tolower((unsigned char)c);

    p.isMuhan = (nm.find("muhan") != std::string::npos);
    p.isDuro = (nm.find("duro") != std::string::npos);
    p.isZydro = (nm.find("zydro") != std::string::npos);
    bool isNuke = (nm.find("nuke") != std::string::npos);
    bool isGunthoo = (nm.find("gunthoo") != std::string::npos);
    bool isInterceptor = (nm.find("interceptor") != std::string::npos);

    int effDiffs = (differentialsCount >= 1) ? differentialsCount : 1;
    if (p.isMuhan && effDiffs <= 1) effDiffs = 3;
    if (p.isDuro && effDiffs <= 1) effDiffs = 2;
    p.differentialsCount = effDiffs;
    p.is4WDChassis = (effDiffs >= 2);

    if (p.isMuhan) {
        p.offroadCapable = true;
        p.isHeavyRhino = true;
        p.aLatMaxMs2 = 6.35f;
        p.aBrakeMaxMs2 = 5.75f;
        p.maxPursuitSpeedCmS = 4700.0f;
    } else if (p.isDuro) {
        p.offroadCapable = true;
        p.isHeavyRhino = true;
        p.aLatMaxMs2 = 6.45f;
        p.aBrakeMaxMs2 = 5.80f;
        p.maxPursuitSpeedCmS = 4800.0f;
    } else if (isNuke) {
        // V7: NukePolice_C (Nuke GT) is a high-speed sports interceptor, not a heavy Rhino
        p.offroadCapable = false;
        p.isHeavyRhino = false;
        p.aLatMaxMs2 = 8.60f;
        p.aBrakeMaxMs2 = 7.20f;
        p.maxPursuitSpeedCmS = 6400.0f;
    } else if (isGunthoo) {
        p.offroadCapable = true;
        p.isBikeOrATV = true;
        p.aLatMaxMs2 = 7.00f;
        p.aBrakeMaxMs2 = 6.00f;
        p.maxPursuitSpeedCmS = 4200.0f;
    } else if (p.isZydro) {
        p.offroadCapable = false;
        p.aLatMaxMs2 = 8.50f;
        p.aBrakeMaxMs2 = 7.10f;
        p.maxPursuitSpeedCmS = 6400.0f;
    } else if (isInterceptor) {
        p.offroadCapable = false;
        p.aLatMaxMs2 = 8.40f;
        p.aBrakeMaxMs2 = 7.00f;
        p.maxPursuitSpeedCmS = 6200.0f;
    } else {
        // Police_C, Elisa_Police_C, Elisa2_Police_C
        p.offroadCapable = false;
        p.aLatMaxMs2 = 8.05f;
        p.aBrakeMaxMs2 = 6.75f;
        p.maxPursuitSpeedCmS = 5600.0f;
    }

    if (p.is4WDChassis && offroadFriction >= 0.85f) {
        p.offroadCapable = true;
    }
    return p;
}

float ComputeEffectiveGripMultiplier(const VehicleCapabilityProfile& cap, bool onRoad, int pavedGripBoostPct) {
    if (cap.isDuro) return 1.25f;
    if (cap.isMuhan) return 1.10f;
    if (onRoad && pavedGripBoostPct > 0) {
        return 1.0f + ClampF((float)pavedGripBoostPct, 0.0f, 50.0f) * 0.01f;
    }
    return 1.0f;
}

int8_t SelectDuroDiffLockTarget(const DuroDiffLockInfo& info, bool isOffroadHunter, bool onRoad,
                                PoliceDriveMode mode, float& offroadSec, float& pavedSec, float dt) {
    if (!info.valid) return -1;
    if (mode == PoliceDriveMode::UTurnHandbrake) {
        return info.activeIdx;
    }
    dt = ClampF(dt, 0.0f, 0.5f);
    if (isOffroadHunter || !onRoad) {
        offroadSec += dt;
        pavedSec = 0.0f;
        if (offroadSec >= 0.5f || isOffroadHunter) {
            return info.idx4H;
        }
        return info.activeIdx;
    }
    pavedSec += dt;
    offroadSec = 0.0f;
    if (pavedSec >= 1.0f) {
        return info.idx2H;
    }
    return info.activeIdx;
}

bool IsReplanPathUsable(const RoadGraph& g, const RoadPath& candidate,
                        Vec3 copPos, float fwdX, float fwdY, float speedCmS) {
    if (!candidate.valid || candidate.count < 2) return false;
    int nextIdx = (candidate.cursor < candidate.count) ? candidate.cursor : (candidate.count - 1);
    const auto& wn = g.Node(candidate.nodes[(size_t)nextIdx]);
    float dx = wn.x - copPos.x;
    float dy = wn.y - copPos.y;
    float dist = std::sqrt(dx * dx + dy * dy);
    if (dist < 50.0f) return true;
    if (speedCmS > 1000.0f) {
        float dot = (dx * fwdX + dy * fwdY) / dist;
        if (dot < -0.10f) return false;
    }
    return true;
}

float ClampLateralOffsetToCorridor(float desiredLatCm, float minLeftCm, float maxRightCm, bool offroadAllowed) {
    if (offroadAllowed) return desiredLatCm;
    float lo = (minLeftCm < -40.0f) ? minLeftCm : -40.0f;
    float hi = (maxRightCm > 40.0f) ? maxRightCm : 40.0f;
    if (lo > hi) std::swap(lo, hi);
    return ClampF(desiredLatCm, lo, hi);
}

float ClampLateralOffsetToCorridor(float desiredLatCm, float roadClearanceCm, bool offroadAllowed) {
    if (offroadAllowed) return desiredLatCm;
    float halfW = (roadClearanceCm > 100.0f) ? roadClearanceCm : 360.0f;
    halfW = ClampF(halfW, 220.0f, 650.0f);
    float maxD = (std::max)(halfW - 80.0f, 120.0f);
    return ClampF(desiredLatCm, -maxD, maxD);
}

bool ShouldSuppressAlliedAvoidance(bool inPursuit, BoxSlot bxSlot, SwarmSlot swSlot,
                                   float distToPlayerCm, bool isHeavyRhino) {
    if (bxSlot != BoxSlot::None || swSlot != SwarmSlot::None) return true;
    if (inPursuit && distToPlayerCm < 2000.0f) return true;
    if (inPursuit && isHeavyRhino && distToPlayerCm < 2500.0f) return true;
    return false;
}

float ComputeRoadEdgeFearBias(float minLeftCm, float maxRightCm, bool offroadAllowed, float& outSpeedScale) {
    outSpeedScale = 1.0f;
    if (offroadAllowed) return 0.0f;
    const float leftMargin = (minLeftCm < 0.0f) ? -minLeftCm : 0.0f;
    const float rightMargin = (maxRightCm > 0.0f) ? maxRightCm : 0.0f;
    if (leftMargin < 110.0f && leftMargin <= rightMargin) {
        const float t = ClampF((110.0f - leftMargin) / 110.0f, 0.0f, 1.0f);
        outSpeedScale = 1.0f - 0.35f * t;
        return +220.0f * t;
    }
    if (rightMargin < 110.0f) {
        const float t = ClampF((110.0f - rightMargin) / 110.0f, 0.0f, 1.0f);
        outSpeedScale = 1.0f - 0.35f * t;
        return -220.0f * t;
    }
    return 0.0f;
}

RoadEdgeBarrierOutput ApplyRoadEdgeBarrierShield(const RoadEdgeBarrierInput& in) {
    RoadEdgeBarrierOutput out{};
    out.steer = in.rawSteer;
    if (in.offroadAllowed || !in.onRoad || !in.corridorValid || in.reversing) {
        return out;
    }

    const float dL = (in.minLeftCm < 0.0f) ? -in.minLeftCm : 0.0f;
    const float dR = (in.maxRightCm > 0.0f) ? in.maxRightCm : 0.0f;
    const float predLeft = dL + in.roadLatVelCmS * 0.55f;
    const float predRight = dR - in.roadLatVelCmS * 0.55f;

    if (dL + dR < 200.0f) {
        if (dL < dR && out.steer < 0.08f) { out.steer = 0.08f; out.active = true; }
        else if (dR < dL && out.steer > -0.08f) { out.steer = -0.08f; out.active = true; }
        return out;
    }

    const float effLeft = (std::min)(dL, predLeft);
    const float effRight = (std::min)(dR, predRight);
    if (effLeft < 115.0f && dL <= dR) {
        const float u = ClampF((115.0f - effLeft) / 115.0f, 0.0f, 1.0f);
        const float minSafeSteer = -0.12f * (1.0f - u) + 0.36f * u;
        if (out.steer < minSafeSteer) {
            out.steer = minSafeSteer;
            out.active = true;
        }
        if (dL < 60.0f && predLeft < 15.0f && in.speedCmS > 900.0f && in.roadLatVelCmS < -220.0f) {
            out.emergencyBrake = ClampF(0.45f + 0.15f * u, 0.45f, 0.60f);
            out.active = true;
        }
    } else if (effRight < 115.0f) {
        const float u = ClampF((115.0f - effRight) / 115.0f, 0.0f, 1.0f);
        const float maxSafeSteer = +0.12f * (1.0f - u) - 0.36f * u;
        if (out.steer > maxSafeSteer) {
            out.steer = maxSafeSteer;
            out.active = true;
        }
        if (dR < 60.0f && predRight < 15.0f && in.speedCmS > 900.0f && in.roadLatVelCmS > +220.0f) {
            out.emergencyBrake = ClampF(0.45f + 0.15f * u, 0.45f, 0.60f);
            out.active = true;
        }
    }
    return out;
}

Vec3 ComputeOffroadGripAssist(const OffroadGripInput& in) {
    if (in.onRoad || std::fabs(in.velZCmS) > 250.0f) {
        return Vec3{ 0.0f, 0.0f, 0.0f };
    }

    // Harmonized -0.20 g (-196 cm/s^2) base offroad normal-load downforce (non-stacking)
    float az = -196.0f;

    float latAssist = 0.0f;
    if (std::fabs(in.fwdSpeedCmS) > 150.0f && std::fabs(in.latSpeedCmS) > 50.0f) {
        latAssist = ClampF(-in.latSpeedCmS * 0.65f, -260.0f, 260.0f);
    }

    float fwdAssist = 0.0f;
    if (!in.reversing && in.throttle > 0.20f && in.brake < 0.05f && in.fwdSpeedCmS < 2400.0f) {
        fwdAssist = in.throttle * 165.0f;
    } else if (in.reversing && in.throttle > 0.20f && in.brake < 0.05f && in.fwdSpeedCmS > -500.0f) {
        fwdAssist = -in.throttle * 120.0f;
    }

    return Vec3{
        in.fwdX * fwdAssist + in.rightX * latAssist,
        in.fwdY * fwdAssist + in.rightY * latAssist,
        az
    };
}

Vec3 ComputeCornerDownforce(const CornerDownforceInput& in) {
    if (!in.inPursuit || !in.onRoad || in.reversing ||
        std::fabs(in.velZCmS) > 250.0f || in.speedCmS < 650.0f) {
        return Vec3{ 0.0f, 0.0f, 0.0f };
    }

    float speedMs = in.speedCmS * 0.01f;
    float steerDemand = ClampF((in.absSteer - 0.12f) / 0.55f, 0.0f, 1.0f);
    float curvDemand  = ClampF((in.roadCurvatureRadPerM - 0.004f) / 0.020f, 0.0f, 1.0f);
    float slipDemand  = ClampF(std::fabs(in.latSpeedCmS) / 450.0f, 0.0f, 1.0f);
    float demand = (std::max)(steerDemand, (std::max)(curvDemand, slipDemand));

    // Harmonized corner downforce up to -0.43 g (-420 cm/s^2)
    float vRatio = ClampF(speedMs / 35.0f, 0.0f, 1.15f);
    float baseDown = vRatio * vRatio * 100.0f;
    float turnDown = demand * ClampF(speedMs / 22.0f, 0.35f, 1.35f) * 320.0f;
    float az = -ClampF(baseDown + turnDown, 0.0f, 420.0f);

    float latAssist = 0.0f;
    if (demand > 0.15f && std::fabs(in.latSpeedCmS) > 90.0f) {
        latAssist = ClampF(-in.latSpeedCmS * 0.55f, -240.0f, 240.0f);
    }

    return Vec3{ in.rightX * latAssist, in.rightY * latAssist, az };
}

RoadTeleportReason UpdateRoadTeleportTimers(RoadTeleportState& st, bool inPursuit, bool onRoad,
                                            float speedKph, bool pinningStoppedPlayer, float dt,
                                            bool playerOffroad, float distToPlayerCm,
                                            float upZ,
                                            bool holdingStationaryBox, bool boxingOffroadAllowed,
                                            bool isOnBridge, int32_t waterBodiesCount,
                                            bool waterHunterExempt) {
    dt = ClampF(dt, 0.001f, 0.25f);
    if (st.cooldownSec > 0.0f) {
        st.cooldownSec = (std::max)(0.0f, st.cooldownSec - dt);
    }
    if (!inPursuit || waterHunterExempt) {
        st.offroadSec = 0.0f;
        st.slowSec = 0.0f;
        st.rescueSec = 0.0f;
        return RoadTeleportReason::None;
    }

    bool offroadExempt = (!onRoad && playerOffroad &&
                          ((distToPlayerCm <= 3000.0f) ||
                           (boxingOffroadAllowed && speedKph >= 6.0f && distToPlayerCm <= 6000.0f)));

    if (!onRoad && !isOnBridge && !offroadExempt) {
        st.offroadSec += dt;
    } else {
        st.offroadSec = 0.0f;
    }

    if (!offroadExempt && speedKph < 5.0f && !pinningStoppedPlayer && !holdingStationaryBox) {
        st.slowSec += dt;
    } else {
        st.slowSec = 0.0f;
    }

    bool waterPlunge = (waterBodiesCount > 0 && !onRoad);
    if (upZ < 0.35f) {
        st.rescueSec += dt * (waterPlunge ? 2.5f : 1.0f);
    } else if (waterPlunge) {
        st.rescueSec += dt * 2.5f;
    } else if (speedKph <= 0.8f && !pinningStoppedPlayer && !holdingStationaryBox &&
               !(offroadExempt && speedKph > 0.3f)) {
        st.rescueSec += dt;
    } else {
        st.rescueSec = 0.0f;
    }

    if (st.cooldownSec > 0.0f) return RoadTeleportReason::None;

    if (st.rescueSec >= 5.0f) {
        st.offroadSec = 0.0f;
        st.slowSec = 0.0f;
        st.rescueSec = 0.0f;
        st.cooldownSec = 5.0f;
        return RoadTeleportReason::FlippedOrZeroKph5s;
    }
    if (st.offroadSec >= 10.0f) {
        st.offroadSec = 0.0f;
        st.slowSec = 0.0f;
        st.rescueSec = 0.0f;
        st.cooldownSec = 5.0f;
        return RoadTeleportReason::Offroad10s;
    }
    if (st.slowSec >= 10.0f) {
        st.offroadSec = 0.0f;
        st.slowSec = 0.0f;
        st.rescueSec = 0.0f;
        st.cooldownSec = 5.0f;
        return RoadTeleportReason::Stalled10s;
    }
    return RoadTeleportReason::None;
}

void UpdateTireGripAwareness(TireGripAwareness& st, bool isHeavyRhino, bool onRoad,
                             float fwdSpeedCmS, float latSpeedCmS, float yawRateRadS,
                             float absSteer, float dt, float optimalSlipDeg) {
    dt = ClampF(dt, 0.001f, 0.12f);
    const float maxCap = isHeavyRhino ? 7.20f : 9.20f;
    const float minFloor = isHeavyRhino ? 4.00f : 4.80f;
    if (!st.initialized) {
        st.perceivedMaxLatMs2 = isHeavyRhino ? 6.40f : 8.20f;
        st.slipRisk = 0.0f;
        st.initialized = true;
    }

    float absFwdMs = std::fabs(fwdSpeedCmS) * 0.01f;
    float absLatCmS = std::fabs(latSpeedCmS);
    float betaDeg = (absFwdMs > 2.5f)
                        ? (std::atan2(absLatCmS, (std::max)(std::fabs(fwdSpeedCmS), 250.0f)) * kRad2Deg)
                        : 0.0f;
    float aLatObsMs2 = absFwdMs * std::fabs(yawRateRadS);
    float slipThreshDeg = ClampF(optimalSlipDeg - 2.0f, 4.5f, 10.5f);

    if (absFwdMs > 5.0f && (betaDeg > slipThreshDeg || absLatCmS > 180.0f)) {
        float slipMag = ClampF((std::max)((betaDeg - slipThreshDeg) / 14.0f, (absLatCmS - 180.0f) / 380.0f),
                               0.15f, 1.0f);
        st.slipRisk = (std::max)(st.slipRisk, slipMag);
        if (onRoad) {
            if (betaDeg > optimalSlipDeg + 2.0f && aLatObsMs2 <= 3.0f) {
                st.perceivedMaxLatMs2 += ClampF(dt * 4.0f, 0.05f, 0.35f) * (minFloor - st.perceivedMaxLatMs2);
            } else {
                float obsCeiling = (aLatObsMs2 > 3.0f) ? (aLatObsMs2 * 0.86f) : (st.perceivedMaxLatMs2 * 0.88f);
                obsCeiling = ClampF(obsCeiling, minFloor, maxCap);
                if (obsCeiling < st.perceivedMaxLatMs2) {
                    st.perceivedMaxLatMs2 += ClampF(dt * 4.0f, 0.05f, 0.35f) * (obsCeiling - st.perceivedMaxLatMs2);
                }
            }
        }
    } else {
        st.slipRisk = (std::max)(0.0f, st.slipRisk - dt * 0.65f);
        // Never boost or modify on-road perceived ceiling while offroad!
        if (onRoad) {
            if (absFwdMs > 8.0f && absSteer > 0.16f && betaDeg < 3.5f && aLatObsMs2 > st.perceivedMaxLatMs2 * 0.75f) {
                st.perceivedMaxLatMs2 = (std::min)(maxCap, st.perceivedMaxLatMs2 + dt * 0.38f);
            } else if (st.perceivedMaxLatMs2 < (isHeavyRhino ? 5.6f : 7.0f)) {
                st.perceivedMaxLatMs2 += dt * 0.18f;
            }
        }
    }
    st.perceivedMaxLatMs2 = ClampF(st.perceivedMaxLatMs2, minFloor, maxCap);
}

void UpdateBrakeGripAwareness(TireGripAwareness& st, bool isHeavyRhino, bool onRoad,
                              float fwdSpeedCmS, float latSpeedCmS, float brakeCmd, float dt) {
    dt = ClampF(dt, 0.001f, 0.12f);
    const float maxBrk = isHeavyRhino ? 6.40f : 8.20f;
    const float minBrk = isHeavyRhino ? 3.80f : 4.60f;
    float curFwdMs = fwdSpeedCmS * 0.01f;
    if (st.hasPrevBrakeSample && onRoad && brakeCmd > 0.50f &&
        curFwdMs > 5.0f && std::fabs(latSpeedCmS) < 150.0f) {
        float obsDecel = (st.prevFwdSpeedMs - curFwdMs) / dt;
        if (obsDecel > 2.5f && obsDecel < 12.0f) {
            float estMax = ClampF(obsDecel / ClampF(brakeCmd, 0.50f, 1.0f), minBrk, maxBrk);
            st.perceivedMaxBrakeMs2 += ClampF(dt * 1.2f, 0.02f, 0.15f) * (estMax - st.perceivedMaxBrakeMs2);
        }
    }
    st.perceivedMaxBrakeMs2 = ClampF(st.perceivedMaxBrakeMs2, minBrk, maxBrk);
    st.prevFwdSpeedMs = curFwdMs;
    st.hasPrevBrakeSample = true;
}

float ComputeSlipAwareSpeedLimitCmS(const TireGripAwareness& st, float roadCurvatureRadPerM,
                                    float absSteer, bool onRoad, float curSpeedCmS) {
    float effLatMs2 = st.perceivedMaxLatMs2 * (1.0f - 0.28f * ClampF(st.slipRisk, 0.0f, 1.0f));
    if (!onRoad) effLatMs2 *= 0.88f;
    if (effLatMs2 < 3.2f) effLatMs2 = 3.2f;

    // V7: Only apply steer-derived curvature cap during genuine corners, never straight-highway lane changes
    float steerKappa = (curSpeedCmS > 1400.0f && absSteer > 0.42f && roadCurvatureRadPerM > 0.002f)
                           ? ((absSteer - 0.36f) * 0.020f)
                           : 0.0f;
    float kappa = (std::max)(roadCurvatureRadPerM, steerKappa);
    if (kappa < 0.0025f) return 1e6f;

    float vMaxMs = std::sqrt(effLatMs2 / kappa);
    return (std::max)(vMaxMs * 100.0f, 650.0f);
}

UTurnDirectionResult SelectOncomingLaneUTurnDirection(
    bool onRoad, float minLeftCm, float maxRightCm,
    float leftWhiskerCm, float rightWhiskerCm,
    float playerLocalRightCm,
    bool offroadAllowed, float terrainSafety,
    float leftTerrainSafety, float rightTerrainSafety) {
    UTurnDirectionResult res{};
    if (onRoad) {
        float leftSpace = std::fabs(minLeftCm);
        float rightSpace = maxRightCm;
        bool isTie = std::fabs(leftSpace - rightSpace) < 60.0f;
        bool pickRight = isTie ? (playerLocalRightCm >= 0.0f) : (rightSpace > leftSpace);

        float wideSpace = pickRight ? rightSpace : leftSpace;
        float wideWhisker = pickRight ? rightWhiskerCm : leftWhiskerCm;
        if (wideSpace >= 320.0f && wideWhisker >= 700.0f) {
            res.allowHandbrakeUTurn = true;
            res.turnSign = pickRight ? +1.0f : -1.0f;
            res.chosenCorridorCm = wideSpace;
            return res;
        }
        if (isTie) {
            float otherSpace = pickRight ? leftSpace : rightSpace;
            float otherWhisker = pickRight ? leftWhiskerCm : rightWhiskerCm;
            if (otherSpace >= 320.0f && otherWhisker >= 700.0f) {
                res.allowHandbrakeUTurn = true;
                res.turnSign = pickRight ? -1.0f : +1.0f;
                res.chosenCorridorCm = otherSpace;
                return res;
            }
        }
        return res;
    }

    if (!offroadAllowed) {
        return res;
    }
    float lSafe = (leftTerrainSafety >= 0.0f) ? leftTerrainSafety : terrainSafety;
    float rSafe = (rightTerrainSafety >= 0.0f) ? rightTerrainSafety : terrainSafety;
    bool pickRight = (playerLocalRightCm >= 0.0f);
    float prefWhisk = pickRight ? rightWhiskerCm : leftWhiskerCm;
    float altWhisk = pickRight ? leftWhiskerCm : rightWhiskerCm;
    float prefSafe = pickRight ? rSafe : lSafe;
    float altSafe = pickRight ? lSafe : rSafe;
    if (prefWhisk >= 700.0f && prefSafe >= 0.65f) {
        res.allowHandbrakeUTurn = true;
        res.turnSign = pickRight ? +1.0f : -1.0f;
        res.chosenCorridorCm = pickRight ? maxRightCm : std::fabs(minLeftCm);
        return res;
    }
    if (altWhisk >= 700.0f && altSafe >= 0.65f) {
        res.allowHandbrakeUTurn = true;
        res.turnSign = pickRight ? -1.0f : +1.0f;
        res.chosenCorridorCm = pickRight ? std::fabs(minLeftCm) : maxRightCm;
        return res;
    }
    return res;
}

UTurnTriggerAction EvaluateUTurnTriggerAction(bool needUTurn, bool enableR14UTurn, bool onRoad,
                                              float corridorWidthCm, float speedCmS, bool isOnBridge) {
    if (!needUTurn) return UTurnTriggerAction::None;
    if (speedCmS <= 1111.1f) return UTurnTriggerAction::LowSpeedReverse;
    if (isOnBridge) return UTurnTriggerAction::None;
    bool canHighSpeedUTurn = enableR14UTurn && (!onRoad || corridorWidthCm >= 620.0f);
    return canHighSpeedUTurn ? UTurnTriggerAction::HighSpeedHandbrake
                             : UTurnTriggerAction::BrakeToReverse;
}

PursuitContactOutput EvaluatePursuitContactTactic(const PursuitContactInput& in) {
    PursuitContactOutput out{};
    const float maxRangeCm = in.hasLOS ? 5500.0f : 3500.0f;
    const float minDot = in.hasLOS ? 0.20f : 0.25f;
    if (!in.inPursuit || in.distToPlayerCm >= maxRangeCm || in.dotToPlayer <= minDot) {
        return out;
    }

    float playerKph = in.playerSpeedCmS * 0.036f;

    // Pin (< 18 kph within 12 m)
    if (playerKph < 18.0f && in.distToPlayerCm < 1200.0f) {
        out.action = PursuitContactAction::Pin;
        out.longOffsetCm = +120.0f;
        out.latOffsetCm = 0.0f;
        out.leadSec = 0.10f;
        out.pinningStoppedPlayer = true;
        if (playerKph < 3.0f && in.distToPlayerCm < 650.0f) {
            out.pinStopDirectBypass = true;
            out.targetSpeedCmS = 400.0f;
            out.inRamPush = false;
        } else {
            out.targetSpeedCmS = ClampF(in.playerSpeedCmS + 550.0f, 1200.0f, in.maxPursuitSpeedCmS);
            out.inRamPush = !in.hasNonSuspectObstacle5m;
        }
        return out;
    }

    // Ram / PIT (< 11 m, >= 18 kph)
    if (in.distToPlayerCm < 1100.0f && playerKph >= 18.0f) {
        bool doPIT = (in.heat >= 2 && playerKph >= 45.0f &&
                      (!in.isHeavyRhino || in.heat >= 3) &&
                      (in.role == PackRole::LeadTailPIT || in.role == PackRole::FlankerLeft ||
                       in.role == PackRole::FlankerRight || in.isHeavyRhino));
        if (doPIT) {
            out.action = PursuitContactAction::PIT;
            float side = (in.role == PackRole::FlankerLeft) ? -95.0f
                       : ((in.role == PackRole::FlankerRight) ? +95.0f
                                                              : (((in.unitPhase & 2u) != 0u) ? +95.0f : -95.0f));
            out.latOffsetCm = ClampLateralOffsetToCorridor(side, in.corridorMinLeftCm, in.corridorMaxRightCm, in.offroadAllowed);
        } else {
            out.action = PursuitContactAction::Ram;
            out.latOffsetCm = 0.0f;
        }
        out.longOffsetCm = +180.0f;
        out.leadSec = 0.20f;
        out.targetSpeedCmS = ClampF(in.playerSpeedCmS * 1.22f + 800.0f, 2400.0f, in.maxPursuitSpeedCmS);
        out.inRamPush = !in.hasNonSuspectObstacle5m;
        return out;
    }

    // CloseIn (11..55 m with LOS, 11..35 m without LOS)
    out.action = PursuitContactAction::CloseIn;
    float rawLat = 0.0f;
    if (in.longLeadCm > 250.0f && in.distToPlayerCm < 3500.0f) {
        // Mirror player's lateral dodge when ahead (inspired by BoxFront)
        rawLat = ClampF(in.playerLatSpeedCmS * 0.30f, -200.0f, 200.0f);
    } else if (in.role == PackRole::FlankerLeft) {
        rawLat = -220.0f;
    } else if (in.role == PackRole::FlankerRight) {
        rawLat = +220.0f;
    }
    out.latOffsetCm = ClampLateralOffsetToCorridor(rawLat, in.corridorMinLeftCm, in.corridorMaxRightCm, in.offroadAllowed);
    out.longOffsetCm = in.isHeavyRhino ? +100.0f : 0.0f;
    out.leadSec = (in.role == PackRole::JukeSweeper) ? 0.14f : 0.25f;
    out.targetSpeedCmS = ClampF(in.playerSpeedCmS * 1.18f + 650.0f, 2200.0f, in.maxPursuitSpeedCmS);
    return out;
}

LowSpeedBoxOutput EvaluateLowSpeedBoxTactic(const LowSpeedBoxInput& in) {
    LowSpeedBoxOutput out{};
    if (in.slot == BoxSlot::None) return out;

    float rx = in.copPos.x - in.playerPos.x;
    float ry = in.copPos.y - in.playerPos.y;
    float longCm = rx * in.playerFwdX + ry * in.playerFwdY;
    float latCm = rx * in.playerRightX + ry * in.playerRightY;

    if (in.slot == BoxSlot::Front) {
        out.driveMode = PoliceDriveMode::BoxFront;
        float mirrorLat = ClampF(in.playerLatSpeedCmS * 0.35f, -220.0f, 220.0f);
        mirrorLat = ClampLateralOffsetToCorridor(mirrorLat, in.corridorMinLeftCm, in.corridorMaxRightCm, in.offroadAllowed);
        out.aimPoint = Vec3{
            in.playerPos.x + in.playerFwdX * 480.0f + in.playerRightX * mirrorLat,
            in.playerPos.y + in.playerFwdY * 480.0f + in.playerRightY * mirrorLat,
            in.playerPos.z
        };
        if (std::fabs(latCm - mirrorLat) < 180.0f && longCm >= 260.0f && longCm <= 620.0f && in.playerFwdSpeedCmS >= -150.0f) {
            out.holdFullBrake = true;
            out.holdingStationaryBox = true;
            out.targetSpeedCmS = 0.0f;
        } else if (longCm > 650.0f && in.playerFwdSpeedCmS < -150.0f) {
            out.reverseToBlock = true;
            out.aimPoint = Vec3{
                in.playerPos.x + in.playerFwdX * 420.0f + in.playerRightX * mirrorLat,
                in.playerPos.y + in.playerFwdY * 420.0f + in.playerRightY * mirrorLat,
                in.playerPos.z
            };
            out.targetSpeedCmS = 600.0f;
        } else {
            out.targetSpeedCmS = ClampF(std::fabs(in.playerFwdSpeedCmS) + 1200.0f, 1400.0f, in.maxPursuitSpeedCmS);
        }
        return out;
    }

    if (in.slot == BoxSlot::Rear) {
        out.driveMode = PoliceDriveMode::BoxRear;
        out.aimPoint = Vec3{
            in.playerPos.x - in.playerFwdX * 220.0f,
            in.playerPos.y - in.playerFwdY * 220.0f,
            in.playerPos.z
        };
        out.pinForward = true;
        out.targetSpeedCmS = ClampF(in.playerFwdSpeedCmS + 750.0f, 900.0f, in.maxPursuitSpeedCmS);
        return out;
    }

    // BoxLeft / BoxRight
    out.driveMode = (in.slot == BoxSlot::Left) ? PoliceDriveMode::BoxLeft : PoliceDriveMode::BoxRight;
    float rawSide = (in.slot == BoxSlot::Left) ? -240.0f : +240.0f;
    float clampedSide = ClampLateralOffsetToCorridor(rawSide, in.corridorMinLeftCm, in.corridorMaxRightCm, in.offroadAllowed);
    out.aimPoint = Vec3{
        in.playerPos.x + in.playerRightX * clampedSide,
        in.playerPos.y + in.playerRightY * clampedSide,
        in.playerPos.z
    };
    float dDoor = std::sqrt(longCm * longCm + (latCm - clampedSide) * (latCm - clampedSide));
    if (dDoor <= 450.0f && in.frontRearEngaged) {
        out.holdFullBrake = true;
        out.holdingStationaryBox = true;
        out.targetSpeedCmS = 0.0f;
    } else {
        out.targetSpeedCmS = ClampF(std::fabs(in.playerFwdSpeedCmS) + 1000.0f, 1200.0f, in.maxPursuitSpeedCmS);
    }
    return out;
}

HighSpeedUTurnOutput EvaluateHighSpeedUTurn(HighSpeedUTurnState& st, const HighSpeedUTurnInput& in) {
    HighSpeedUTurnOutput out{};
    if (!in.active) {
        st = HighSpeedUTurnState{};
        return out;
    }

    float dt = ClampF(in.dt, 0.001f, 0.12f);
    float speedKph = in.speedCmS * 0.036f;
    float errDeg = std::fabs(in.headingErrRad) * kRad2Deg;
    float betaRad = (in.fwdSpeedCmS > 200.0f)
                        ? std::atan2(in.latSpeedCmS, (std::max)(in.fwdSpeedCmS, 200.0f))
                        : 0.0f;

    if (st.phase == HighSpeedUTurnPhase::Inactive || st.phase == HighSpeedUTurnPhase::Done ||
        st.phase == HighSpeedUTurnPhase::FallbackReverse) {
        st.turnSign = (in.preferredTurnSign >= 0.0f) ? 1.0f : -1.0f;
        st.phaseTimer = 0.0f;
        st.totalTimer = 0.0f;
        if (!in.is4WDActive) {
            st.phase = (speedKph > 95.0f) ? HighSpeedUTurnPhase::PreScrub : HighSpeedUTurnPhase::Initiate;
        } else {
            st.phase = (speedKph > 55.0f && in.oppSideClearCm >= 200.0f)
                           ? HighSpeedUTurnPhase::CounterFlick
                           : HighSpeedUTurnPhase::TrailBrake;
        }
    }

    st.phaseTimer += dt;
    st.totalTimer += dt;
    out.phase = st.phase;

    switch (st.phase) {
        case HighSpeedUTurnPhase::PreScrub: {
            out.brake = 0.90f;
            out.throttle = 0.0f;
            out.handBrake = 0.0f;
            out.clutch = 0.0f;
            out.steer = st.turnSign * 0.25f;
            if (speedKph <= 92.0f || st.phaseTimer >= 0.40f) {
                st.phase = HighSpeedUTurnPhase::Initiate;
                st.phaseTimer = 0.0f;
            }
            break;
        }
        case HighSpeedUTurnPhase::Initiate: {
            out.handBrake = 1.0f;
            out.throttle = 0.0f;
            out.brake = 0.0f;
            out.clutch = 1.0f;
            float targetS = st.turnSign * 1.0f;
            float maxDelta = 8.0f * dt;
            out.steer = ClampF(in.prevSteer + ClampF(targetS - in.prevSteer, -maxDelta, maxDelta), -1.0f, 1.0f);
            if (st.phaseTimer >= 0.55f || std::fabs(in.yawRateRadS) >= 1.50f || errDeg <= 75.0f) {
                st.phase = HighSpeedUTurnPhase::CounterSteerCatch;
                st.phaseTimer = 0.0f;
            }
            break;
        }
        case HighSpeedUTurnPhase::CounterFlick: {
            out.steer = -st.turnSign * 0.45f;
            out.throttle = 0.65f;
            out.brake = 0.0f;
            out.handBrake = 0.0f;
            out.clutch = 0.0f;
            if (st.phaseTimer >= 0.12f) {
                st.phase = HighSpeedUTurnPhase::TrailBrake;
                st.phaseTimer = 0.0f;
            }
            break;
        }
        case HighSpeedUTurnPhase::TrailBrake: {
            out.steer = st.turnSign * 1.0f;
            out.brake = 0.72f;
            out.handBrake = 0.0f;
            out.clutch = 1.0f;
            out.throttle = 0.88f;
            int32_t firstG = (in.neutralGear >= 1 ? in.neutralGear : 1) + 1;
            if (in.gear > firstG + 1) {
                out.desiredGear = in.gear - 1;
            }
            if (st.phaseTimer >= 0.22f) {
                st.phase = HighSpeedUTurnPhase::ClutchDrop;
                st.phaseTimer = 0.0f;
            }
            break;
        }
        case HighSpeedUTurnPhase::ClutchDrop: {
            out.brake = 0.0f;
            out.clutch = 0.0f;
            out.throttle = 1.0f;
            out.handBrake = 0.0f;
            out.steer = st.turnSign * 1.0f;
            if (speedKph < 32.0f && errDeg > 95.0f && st.totalTimer >= 0.595f) {
                st.phase = HighSpeedUTurnPhase::FallbackReverse;
                out.phase = st.phase;
                out.fallbackToReverse = true;
                out.finished = true;
                return out;
            }
            if (st.phaseTimer >= 0.51f || std::fabs(in.yawRateRadS) >= 1.30f || errDeg <= 75.0f) {
                st.phase = HighSpeedUTurnPhase::CounterSteerCatch;
                st.phaseTimer = 0.0f;
            }
            break;
        }
        case HighSpeedUTurnPhase::CounterSteerCatch: {
            out.handBrake = 0.0f;
            out.brake = 0.0f;
            out.clutch = 0.0f;
            float effErrRad = (std::fabs(in.headingErrRad) > 2.40f)
                                  ? (st.turnSign * std::fabs(in.headingErrRad))
                                  : in.headingErrRad;
            float rawSteer = ClampF(effErrRad * 1.35f - in.yawRateRadS * 0.48f + betaRad * 0.90f, -1.0f, 1.0f);
            float maxDelta = 4.5f * dt;
            out.steer = ClampF(in.prevSteer + ClampF(rawSteer - in.prevSteer, -maxDelta, maxDelta), -1.0f, 1.0f);
            if (in.is4WDActive) {
                out.throttle = (std::fabs(in.yawRateRadS) > 2.35f) ? 0.85f : 1.0f;
            } else {
                out.throttle = (std::fabs(in.yawRateRadS) > 2.35f)
                                   ? 0.15f
                                   : ClampF(0.55f + 0.45f * (1.0f - ClampF(errDeg / 90.0f, 0.0f, 1.0f)), 0.55f, 1.0f);
            }
            if (errDeg <= 22.0f && std::fabs(in.yawRateRadS) <= 1.35f) {
                st.phase = HighSpeedUTurnPhase::Done;
                out.finished = true;
            } else if (st.totalTimer > 1.70f && speedKph < 30.0f && in.dotToPlayer < 0.20f) {
                st.phase = HighSpeedUTurnPhase::FallbackReverse;
                out.fallbackToReverse = true;
                out.finished = true;
            } else if (st.phaseTimer >= 0.90f) {
                st.phase = HighSpeedUTurnPhase::Done;
                out.finished = true;
            }
            out.phase = st.phase;
            break;
        }
        default:
            out.finished = true;
            break;
    }
    return out;
}

void SmoothPolyline1Pass(Vec3* pts, int count) {
    if (!pts || count < 3) return;
    static constexpr int kMaxPts = 32;
    int n = (count > kMaxPts) ? kMaxPts : count;
    Vec3 tmp[kMaxPts];
    tmp[0] = pts[0];
    tmp[n - 1] = pts[n - 1];
    for (int i = 1; i + 1 < n; ++i) {
        tmp[i].x = 0.25f * pts[i - 1].x + 0.50f * pts[i].x + 0.25f * pts[i + 1].x;
        tmp[i].y = 0.25f * pts[i - 1].y + 0.50f * pts[i].y + 0.25f * pts[i + 1].y;
        tmp[i].z = 0.25f * pts[i - 1].z + 0.50f * pts[i].z + 0.25f * pts[i + 1].z;
    }
    for (int i = 1; i + 1 < n; ++i) pts[i] = tmp[i];
}

float ComputeLookaheadBrakeTargetSpeed(const Vec3* pts, int count, Vec3 copPos,
                                       float aLatMaxMs2, float aBrakeMs2,
                                       const uint8_t* junctionFlags,
                                       float* outJunctionCapCmS) {
    if (outJunctionCapCmS) *outJunctionCapCmS = 1e6f;
    if (!pts || count < 3) return 1e6f;

    int bestSeg = 0;
    float bestD2 = 1e30f;
    for (int i = 0; i + 1 < count; ++i) {
        float ax = pts[i].x, ay = pts[i].y;
        float bx = pts[i + 1].x, by = pts[i + 1].y;
        float sx = bx - ax, sy = by - ay;
        float slen2 = sx * sx + sy * sy;
        float t = (slen2 > 1.0f) ? ClampF(((copPos.x - ax) * sx + (copPos.y - ay) * sy) / slen2, 0.0f, 1.0f) : 0.0f;
        float px = ax + sx * t, py = ay + sy * t;
        float d2 = (copPos.x - px) * (copPos.x - px) + (copPos.y - py) * (copPos.y - py);
        if (d2 < bestD2) {
            bestD2 = d2;
            bestSeg = i;
        }
    }

    float minSafeCmS = 1e6f;
    float minJuncCmS = 1e6f;
    float distAlongCm = std::sqrt((pts[bestSeg + 1].x - copPos.x) * (pts[bestSeg + 1].x - copPos.x) +
                                  (pts[bestSeg + 1].y - copPos.y) * (pts[bestSeg + 1].y - copPos.y));

    // Two-pass minimum-time velocity profile over up to 250 m ahead (no artificial 33.1 kph junction floor)
    static constexpr int kMaxProfPts = 64;
    float vProfMs[kMaxProfPts]{};
    float segLenM[kMaxProfPts]{};
    uint8_t isJuncProf[kMaxProfPts]{};
    int profN = 0;

    float scanDistCm = distAlongCm;
    for (int i = bestSeg; i + 2 < count && scanDistCm <= 25000.0f && profN < kMaxProfPts; ++i) {
        float v1x = pts[i + 1].x - pts[i].x;
        float v1y = pts[i + 1].y - pts[i].y;
        float v2x = pts[i + 2].x - pts[i + 1].x;
        float v2y = pts[i + 2].y - pts[i + 1].y;
        float l1 = std::sqrt(v1x * v1x + v1y * v1y);
        float l2 = std::sqrt(v2x * v2x + v2y * v2y);
        if (i > bestSeg) scanDistCm += l1;
        if (l1 < 50.0f || l2 < 50.0f) continue;

        float dot = ClampF((v1x * v2x + v1y * v2y) / (l1 * l2), -1.0f, 1.0f);
        float dTheta = std::acos(dot);
        float avgSegM = (std::max)((l1 + l2) * 0.005f, 4.5f);
        float kappa = dTheta / avgSegM;

        bool isSharpJunc = (junctionFlags && junctionFlags[i + 1] != 0 && dTheta >= 1.15f);
        float vCornerMs = 100.0f; // 360 kph unconstrained straight
        if (kappa >= 0.0025f) {
            float effLat = isSharpJunc ? (aLatMaxMs2 * 0.88f) : aLatMaxMs2;
            vCornerMs = (std::max)(std::sqrt(effLat / kappa), 6.0f);
        }
        vProfMs[profN] = vCornerMs;
        segLenM[profN] = (profN == 0) ? (std::max)(distAlongCm * 0.01f - 3.5f, 0.0f) : (l1 * 0.01f);
        isJuncProf[profN] = isSharpJunc ? 1 : 0;
        ++profN;
    }

    // Backward braking pass: propagate deceleration limits back to vehicle position
    for (int k = profN - 2; k >= 0; --k) {
        float ds = (std::max)(segLenM[k + 1], 0.0f);
        float vLim = std::sqrt(vProfMs[k + 1] * vProfMs[k + 1] + 2.0f * aBrakeMs2 * ds);
        if (vLim < vProfMs[k]) vProfMs[k] = vLim;
    }
    if (profN > 0) {
        float ds0 = (std::max)(segLenM[0], 0.0f);
        float vNowMs = std::sqrt(vProfMs[0] * vProfMs[0] + 2.0f * aBrakeMs2 * ds0);
        if (vNowMs < 99.0f) minSafeCmS = vNowMs * 100.0f;
        float accumM = ds0;
        for (int k = 0; k < profN; ++k) {
            if (k > 0) accumM += segLenM[k];
            if (isJuncProf[k] != 0) {
                float vj = std::sqrt(vProfMs[k] * vProfMs[k] + 2.0f * aBrakeMs2 * accumM) * 100.0f;
                if (vj < minJuncCmS) minJuncCmS = vj;
            }
        }
    }
    if (outJunctionCapCmS) *outJunctionCapCmS = minJuncCmS;
    return minSafeCmS;
}

int BuildHeadingPrependedPolyline(Vec3 copPos, float copFwdX, float copFwdY,
                                  const Vec3* aheadPts, int aheadCount,
                                  Vec3* outPts, int maxOutPts,
                                  const uint8_t* aheadJunctions,
                                  uint8_t* outJunctions) {
    if (!outPts || maxOutPts < 2) return 0;

    float fl = std::sqrt(copFwdX * copFwdX + copFwdY * copFwdY);
    float fx = (fl > 1e-4f) ? (copFwdX / fl) : 1.0f;
    float fy = (fl > 1e-4f) ? (copFwdY / fl) : 0.0f;
    float rx = -fy;
    float ry = fx;

    outPts[0] = Vec3{ copPos.x - fx * 800.0f, copPos.y - fy * 800.0f, copPos.z };
    outPts[1] = copPos;
    if (outJunctions) {
        outJunctions[0] = 0;
        outJunctions[1] = 0;
    }

    int outCnt = 2;
    if (!aheadPts || aheadCount <= 0) return outCnt;

    int furthestFwdIdx = -1;
    float bestLongFwd = -1e9f;
    float bestDist2D = -1.0f;

    for (int j = 0; j < aheadCount; ++j) {
        float dx = aheadPts[j].x - copPos.x;
        float dy = aheadPts[j].y - copPos.y;
        float longFwd = dx * fx + dy * fy;
        float dist2D = std::sqrt(dx * dx + dy * dy);
        if (longFwd > 0.0f && (longFwd > bestLongFwd + 1.0f ||
                               (std::fabs(longFwd - bestLongFwd) <= 1.0f && dist2D > bestDist2D))) {
            bestLongFwd = longFwd;
            bestDist2D = dist2D;
            furthestFwdIdx = j;
        }
        bool keep = (longFwd > 0.0f && dist2D >= 500.0f);
        if (!keep) continue;
        if (outCnt < maxOutPts) {
            outPts[outCnt] = aheadPts[j];
            if (outJunctions) {
                outJunctions[outCnt] = aheadJunctions ? aheadJunctions[j] : 0;
            }
            ++outCnt;
        }
    }

    if (outCnt == 2 && furthestFwdIdx >= 0 && outCnt < maxOutPts) {
        outPts[outCnt] = aheadPts[furthestFwdIdx];
        if (outJunctions) {
            outJunctions[outCnt] = aheadJunctions ? aheadJunctions[furthestFwdIdx] : 0;
        }
        ++outCnt;
    }

    if (outCnt >= 4) {
        float dx0 = outPts[2].x - copPos.x;
        float dy0 = outPts[2].y - copPos.y;
        float long0 = dx0 * fx + dy0 * fy;
        float lat0 = dx0 * rx + dy0 * ry;
        float sx = outPts[3].x - outPts[2].x;
        float sy = outPts[3].y - outPts[2].y;
        float sl = std::sqrt(sx * sx + sy * sy);
        float segDot = (sl > 1e-4f) ? ((sx * fx + sy * fy) / sl) : 0.0f;
        if (std::fabs(lat0) <= 600.0f && segDot > 0.70f) {
            Vec3 projStart{ outPts[2].x - fx * long0, outPts[2].y - fy * long0, copPos.z };
            outPts[1] = projStart;
            outPts[0] = Vec3{ projStart.x - fx * 800.0f, projStart.y - fy * 800.0f, copPos.z };
        }
    }
    return outCnt;
}

float ComputeEffectivePursuitSpeedCap(float roadSpeedLimitCmS,
                                      bool hasContactAction, float contactTargetSpeedCmS,
                                      float heatMaxSpdCmS, float profileMaxSpdCmS,
                                      float brakeCapCmS, float slipSafeSpdCmS,
                                      bool inRamPush, float trafficMaxSpdCmS) {
    float capCeil = (std::min)(heatMaxSpdCmS, profileMaxSpdCmS);
    float spd = hasContactAction
                    ? contactTargetSpeedCmS
                    : ClampF((std::max)(roadSpeedLimitCmS * 2.50f, 3400.0f), 2200.0f, profileMaxSpdCmS);
    spd = (std::min)(spd, capCeil);
    if (!inRamPush) {
        spd = (std::min)(spd, brakeCapCmS);
        spd = (std::min)(spd, slipSafeSpdCmS);
    }
    spd = (std::min)(spd, trafficMaxSpdCmS);
    return (std::max)(spd, 0.0f);
}

TrafficAvoidanceOutput EvaluateKinematicTrafficAvoidance(
    const TrafficAvoidanceInput& in,
    const NearbyVehicleSample* traffic, int trafficCount) {
    TrafficAvoidanceOutput out{};
    if (!traffic || trafficCount <= 0) return out;

    const float maxLookCm = ClampF(3500.0f + in.copSpeedCmS * 1.45f, 4500.0f, 8000.0f);
    const float maxTtcSec = 3.2f;
    const float copHalfW = 105.0f;
    const float copHalfL = 240.0f;

    float copVelFwd = in.copVel.x * in.copFwdX + in.copVel.y * in.copFwdY;
    float copVelLat = in.copVel.x * in.copRightX + in.copVel.y * in.copRightY;
    if (std::fabs(in.copVel.x) < 1.0f && std::fabs(in.copVel.y) < 1.0f && in.copSpeedCmS > 1.0f) {
        copVelFwd = in.copSpeedCmS;
    }

    float bestTtc = maxTtcSec + 0.01f;
    float bestGapLong = 1e6f;
    float threatLat = 0.0f;
    float threatVelFwd = 0.0f;
    float threatCombHalfW = 275.0f;

    for (int i = 0; i < trafficCount; ++i) {
        const auto& tv = traffic[i];
        if (!tv.actor) continue;
        if (std::fabs(tv.pos.z - in.copPos.z) > 450.0f) continue;

        float dx = tv.pos.x - in.copPos.x;
        float dy = tv.pos.y - in.copPos.y;
        float longCm = dx * in.copFwdX + dy * in.copFwdY;
        float latCm = dx * in.copRightX + dy * in.copRightY;
        float tvVelFwd = tv.vel.x * in.copFwdX + tv.vel.y * in.copFwdY;
        float tvMaxLookCm = (tvVelFwd < -200.0f)
                                ? (std::max)(maxLookCm,
                                             ClampF((std::max)(0.0f, copVelFwd - tvVelFwd) * maxTtcSec + copHalfL + tv.halfLengthCm,
                                                    6500.0f, 8000.0f))
                                : maxLookCm;
        if (longCm < 150.0f || longCm > tvMaxLookCm) continue;

        float gapLong = (std::max)(0.0f, longCm - (copHalfL + tv.halfLengthCm));
        float tvVelLat = tv.vel.x * in.copRightX + tv.vel.y * in.copRightY;
        float relClosing = copVelFwd - tvVelFwd;

        float ttc = 99.0f;
        if (gapLong <= 50.0f) {
            ttc = 0.05f;
        } else if (relClosing > 50.0f) {
            ttc = gapLong / relClosing;
        } else {
            continue;
        }
        if (ttc > maxTtcSec) continue;

        float tPred = ClampF(ttc, 0.0f, 1.8f);
        float relVelLat = tvVelLat - copVelLat;
        float predLat = latCm + relVelLat * tPred;
        float combHalfW = copHalfW + tv.halfWidthCm + 55.0f;

        float minAbsLat = (std::min)(std::fabs(latCm), std::fabs(predLat));
        if ((latCm < 0.0f && predLat > 0.0f) || (latCm > 0.0f && predLat < 0.0f)) {
            minAbsLat = 0.0f;
        }
        if (minAbsLat >= combHalfW) continue;

        if (!out.threatFound || ttc < bestTtc - 0.05f ||
            (std::fabs(ttc - bestTtc) <= 0.05f && gapLong < bestGapLong)) {
            out.threatFound = true;
            bestTtc = ttc;
            bestGapLong = gapLong;
            out.minTtcSec = ttc;
            out.threatActor = tv.actor;
            threatLat = latCm;
            threatVelFwd = tvVelFwd;
            threatCombHalfW = combHalfW;
        }
        if (gapLong < out.closestAheadCm) {
            out.closestAheadCm = gapLong;
        }
    }

    if (!out.threatFound) return out;
    if (bestGapLong < out.closestAheadCm) out.closestAheadCm = bestGapLong;

    float minClearNeeded = threatCombHalfW - 30.0f;
    float rawLeft = threatLat - threatCombHalfW;
    float rawRight = threatLat + threatCombHalfW;

    float candLeft = in.offroadAllowed
                         ? ClampF(rawLeft, -500.0f, -180.0f)
                         : ClampF(rawLeft, in.corridorMinLeftCm, -160.0f);
    float candRight = in.offroadAllowed
                          ? ClampF(rawRight, +180.0f, +500.0f)
                          : ClampF(rawRight, +160.0f, in.corridorMaxRightCm);

    bool leftOk = (in.offroadAllowed || (in.corridorMinLeftCm <= -180.0f && candLeft >= in.corridorMinLeftCm - 1.0f)) &&
                  (std::fabs(candLeft - threatLat) >= minClearNeeded);
    bool rightOk = (in.offroadAllowed || (in.corridorMaxRightCm >= +180.0f && candRight <= in.corridorMaxRightCm + 1.0f)) &&
                   (std::fabs(candRight - threatLat) >= minClearNeeded);

    auto isLaneBlockedByTraffic = [&](float laneLatCm) -> bool {
        for (int i = 0; i < trafficCount; ++i) {
            const auto& tv = traffic[i];
            if (!tv.actor || tv.actor == out.threatActor) continue;
            if (std::fabs(tv.pos.z - in.copPos.z) > 450.0f) continue;

            float dx = tv.pos.x - in.copPos.x;
            float dy = tv.pos.y - in.copPos.y;
            float longCm = dx * in.copFwdX + dy * in.copFwdY;
            float latCm = dx * in.copRightX + dy * in.copRightY;
            float tvVelFwd = tv.vel.x * in.copFwdX + tv.vel.y * in.copFwdY;
            float tvMaxLookCm = (tvVelFwd < -200.0f)
                                    ? (std::max)(maxLookCm,
                                                 ClampF((std::max)(0.0f, copVelFwd - tvVelFwd) * maxTtcSec + copHalfL + tv.halfLengthCm,
                                                        6500.0f, 8000.0f))
                                    : maxLookCm;
            if (longCm < 150.0f || longCm > tvMaxLookCm) continue;

            float gapLong = (std::max)(0.0f, longCm - (copHalfL + tv.halfLengthCm));
            float tvVelLat = tv.vel.x * in.copRightX + tv.vel.y * in.copRightY;
            float relClosing = copVelFwd - tvVelFwd;

            float ttc = (gapLong <= 50.0f) ? 0.05f : ((relClosing > 50.0f) ? (gapLong / relClosing) : 99.0f);
            bool withinDanger = (ttc <= maxTtcSec + 0.6f) || (gapLong < 1600.0f && relClosing > -200.0f);
            if (!withinDanger) continue;

            float tPred = ClampF(ttc, 0.0f, 1.5f);
            float predLat = latCm + (tvVelLat - copVelLat) * tPred;
            float hw = copHalfW + tv.halfWidthCm + 35.0f;
            if (std::fabs(latCm - laneLatCm) < hw || std::fabs(predLat - laneLatCm) < hw) {
                return true;
            }
        }
        return false;
    };

    if (leftOk && isLaneBlockedByTraffic(candLeft)) leftOk = false;
    if (rightOk && isLaneBlockedByTraffic(candRight)) rightOk = false;

    if (leftOk && rightOk) {
        if (in.preferredSide < 0) {
            out.chosenSide = -1;
            out.lateralBiasCm = candLeft;
        } else if (in.preferredSide > 0) {
            out.chosenSide = +1;
            out.lateralBiasCm = candRight;
        } else if (std::fabs(candLeft) <= std::fabs(candRight)) {
            out.chosenSide = -1;
            out.lateralBiasCm = candLeft;
        } else {
            out.chosenSide = +1;
            out.lateralBiasCm = candRight;
        }
    } else if (leftOk) {
        out.chosenSide = -1;
        out.lateralBiasCm = candLeft;
    } else if (rightOk) {
        out.chosenSide = +1;
        out.lateralBiasCm = candRight;
    } else {
        out.mustBrake = true;
        out.chosenSide = 0;
        out.lateralBiasCm = 0.0f;
        if (threatVelFwd < -200.0f) {
            float stopDistM = (std::max)(out.closestAheadCm * 0.01f - 5.0f, 0.0f);
            out.maxSafeSpeedCmS = (out.closestAheadCm < 600.0f)
                                      ? 0.0f
                                      : ClampF(std::sqrt(2.0f * 6.0f * stopDistM) * 100.0f, 0.0f, 3500.0f);
        } else {
            float leadSpd = (std::max)(threatVelFwd, 0.0f);
            float gapM = (std::max)(out.closestAheadCm * 0.01f - 6.0f, 0.0f);
            float vMatchMs = std::sqrt((leadSpd * 0.01f) * (leadSpd * 0.01f) + 2.0f * 5.8f * gapM);
            out.maxSafeSpeedCmS = (out.closestAheadCm < 600.0f)
                                      ? 0.0f
                                      : ClampF(vMatchMs * 100.0f, leadSpd * 0.85f, 4500.0f);
        }
    }

    return out;
}

bool UpdateStarterPulse(StarterPulseState& st, bool ignitionOn, bool isElectric,
                        float rpm, float speedCmS, float dt,
                        bool& outCallSetStarter, bool& outStarterOn) {
    outCallSetStarter = false;
    outStarterOn = false;
    dt = ClampF(dt, 0.0f, 0.25f);
    if (isElectric) {
        if (st.starterEngaged) {
            st.starterEngaged = false;
            st.activeTimer = 0.0f;
            outCallSetStarter = true;
            outStarterOn = false;
        }
        return false;
    }
    if (st.cooldownTimer > 0.0f) {
        st.cooldownTimer = (std::max)(0.0f, st.cooldownTimer - dt);
    }
    if (st.starterEngaged) {
        st.activeTimer -= dt;
        bool engineRunning = (ignitionOn && rpm >= 400.0f);
        if (engineRunning || st.activeTimer <= 0.0f) {
            st.starterEngaged = false;
            st.activeTimer = 0.0f;
            st.cooldownTimer = 6.0f;
            outCallSetStarter = true;
            outStarterOn = false;
        }
        return st.starterEngaged;
    }
    bool needsCrank = (!ignitionOn || (rpm < 150.0f && speedCmS < 100.0f));
    if (needsCrank && st.cooldownTimer <= 0.0f) {
        st.starterEngaged = true;
        st.activeTimer = 0.75f;
        outCallSetStarter = true;
        outStarterOn = true;
        return true;
    }
    return false;
}

bool ShouldSuppressSameDirectionUTurn(float dotToPlayer, float copFwdX, float copFwdY,
                                      float playerFwdX, float playerFwdY, float playerFwdSpeedCmS) {
    float headingDot = copFwdX * playerFwdX + copFwdY * playerFwdY;
    return (dotToPlayer < -0.25f && headingDot > 0.35f && playerFwdSpeedCmS > 300.0f);
}

JTurnReverseOutput EvaluateJTurnReverse(JTurnReverseState& st, const JTurnReverseInput& in) {
    JTurnReverseOutput out{};
    float dt = ClampF(in.dt, 0.001f, 0.15f);
    st.totalSec += dt;

    const int32_t neutralG = (in.neutralGear >= 1) ? in.neutralGear : 1;
    const int32_t reverseG = neutralG - 1;
    const int32_t firstG   = neutralG + 1;
    float steerSign = (in.reverseSteerSign >= 0.0f) ? 1.0f : -1.0f;

    // Hard safety cap so reverse can never hang forever
    float hardCapSec = in.isStuckEscape ? 4.5f : 4.8f;
    if (st.totalSec >= hardCapSec) {
        out.finished = true;
        out.desiredGear = firstG;
        return out;
    }

    // Stage 0: Brake to stop and engage Reverse gear (do NOT consume inGearSec!)
    if (in.fwdSpeedCmS >= 220.0f) {
        out.desiredGear = -1;
        out.throttle = 0.0f;
        out.brake = 0.85f;
        out.steer = 0.0f;
        return out;
    }
    if (in.gear != reverseG) {
        out.desiredGear = reverseG;
        out.throttle = 0.0f;
        out.brake = (in.fwdSpeedCmS > 60.0f) ? 0.55f : 0.0f;
        out.steer = 0.0f;
        return out;
    }

    // Now actually in Reverse gear: advance in-gear timer
    st.inGearSec += dt;
    float revSpeed = (std::max)(0.0f, -in.fwdSpeedCmS);

    if (in.isStuckEscape) {
        // Clean stuck escape: full 2.2s actually moving in reverse
        out.steer = steerSign * 0.85f;
        if (revSpeed < 750.0f) {
            out.throttle = 0.72f;
            out.brake = 0.0f;
        } else {
            out.throttle = 0.0f;
            out.brake = 0.20f;
        }
        if (st.inGearSec >= st.targetInGearSec) {
            out.finished = true;
            out.desiredGear = firstG;
        }
        return out;
    }

    // J-Turn Reverse U-Turn:
    // Exit as soon as nose has whipped around toward player (dotToPlayer > 0.35)
    if (st.inGearSec >= 0.45f && in.dotToPlayer > 0.35f) {
        out.finished = true;
        out.desiredGear = firstG;
        out.brake = (revSpeed > 150.0f) ? 0.45f : 0.0f;
        out.steer = -steerSign * 0.35f;
        return out;
    }

    if (st.inGearSec < 0.85f || (revSpeed < 480.0f && st.inGearSec < 1.25f)) {
        // Stage 1: Reverse launch (build reverse speed cleanly with light pre-angle)
        out.steer = steerSign * 0.25f;
        out.throttle = 0.88f;
        out.brake = 0.0f;
    } else {
        // Stage 2: Full-lock J-turn whip (brief weight-transfer brake tap then power whip)
        out.steer = steerSign * 1.0f;
        if (st.inGearSec < 1.15f && revSpeed > 450.0f) {
            out.throttle = 0.65f;
            out.brake = 0.18f;
        } else if (revSpeed < 1050.0f) {
            out.throttle = 0.82f;
            out.brake = 0.0f;
        } else {
            out.throttle = 0.25f;
            out.brake = 0.15f;
        }
    }

    if (st.inGearSec >= st.targetInGearSec) {
        out.finished = true;
        out.desiredGear = firstG;
    }
    return out;
}

float ComputeStanleyPurePursuitSteer(const SteerInput& in, SteerBreakdown* outBreakdown) {
    if (outBreakdown) {
        *outBreakdown = SteerBreakdown{};
        outBreakdown->aimPoint = in.aimPoint;
    }
    float dx = in.aimPoint.x - in.pos.x;
    float dy = in.aimPoint.y - in.pos.y;
    float dist = std::sqrt(dx * dx + dy * dy);
    if (dist < 1.0f) return 0.0f;

    float localFwd = dx * in.fwdX + dy * in.fwdY;
    float localRight = dx * in.rightX + dy * in.rightY;

    float ppAngle = std::atan2(localRight, (std::max)(localFwd, 50.0f));
    if (localFwd < 0.0f && !in.reversing) {
        ppAngle = (localRight >= 0.0f) ? 1.10f : -1.10f;
    }

    float targetRad = ppAngle;
    float headingErr = 0.0f;
    float ctTerm = 0.0f;
    if (in.hasRoadTangent && !in.reversing) {
        float tanFwd = in.roadTangentX * in.fwdX + in.roadTangentY * in.fwdY;
        float tanRight = in.roadTangentX * in.rightX + in.roadTangentY * in.rightY;
        if (tanFwd > -0.25f) {
            headingErr = std::atan2(tanRight, (std::max)(tanFwd, 0.15f));
            float kCt = 0.65f;
            float vSoft = (std::max)(in.speedCmS, 450.0f);
            float maxCt = (in.speedCmS > 1500.0f) ? 0.35f : 0.45f;
            ctTerm = ClampF(std::atan2(-kCt * in.crossTrackErrCm, vSoft), -maxCt, maxCt);
            if (std::fabs(ppAngle) > 0.35f && (ctTerm * ppAngle < 0.0f)) {
                ctTerm *= 0.50f;
            }
            float stanley = headingErr + ctTerm;
            targetRad = 0.62f * ppAngle + 0.38f * stanley;
        }
    }

    float rawSteer = targetRad / 0.68f;

    // Ackermann / bicycle curvature feedforward so steering anticipates curves proactively
    if (!in.reversing && std::fabs(in.signedCurvatureRadPerM) > 0.0015f) {
        float wbM = ClampF(in.wheelbaseCm * 0.01f, 1.9f, 4.2f);
        float ffAngleRad = std::atan(wbM * in.signedCurvatureRadPerM);
        rawSteer += ClampF((ffAngleRad / 0.68f) * 0.45f, -0.35f, 0.35f);
    }

    // R3: Damp excess yaw rate (yawRateRadS - desiredYawRateRadS) to eliminate corner understeer
    float speedFactor = ClampF(in.speedCmS / 2200.0f, 0.25f, 1.35f);
    float excessYawRate = in.yawRateRadS - in.desiredYawRateRadS;
    float yawDamp = 0.34f * speedFactor * excessYawRate;
    rawSteer -= yawDamp;

    // Body sideslip counter-steer decoupled from tire OptimalSlipAngle (engages smoothly at 4 deg)
    float counterSteerTerm = 0.0f;
    if (!in.reversing && in.fwdSpeedCmS > 400.0f) {
        float betaRad = std::atan2(in.latSpeedCmS, (std::max)(in.fwdSpeedCmS, 200.0f));
        const float kDeadbandRad = 4.0f * kDeg2Rad;
        if (std::fabs(betaRad) > kDeadbandRad) {
            float sign = (betaRad > 0.0f) ? 1.0f : -1.0f;
            float excess = std::fabs(betaRad) - kDeadbandRad;
            counterSteerTerm = sign * ClampF(excess * 1.25f, 0.0f, 0.62f);
            rawSteer += counterSteerTerm;
        }
    }

    // Unified Road-Frame Control Barrier Function (CBF) applied BEFORE steer rate limiter
    if (!in.reversing && in.enableRoadFrameCBF && in.speedCmS > 300.0f) {
        const float marginCm = 115.0f + ClampF(in.speedCmS * 0.025f, 0.0f, 80.0f);
        const float gamma = 2.2f;
        float hRight = in.cbfMaxRightCm - marginCm;
        float hLeft = (-in.cbfMinLeftCm) - marginCm;
        float vMs = (std::max)(in.speedCmS * 0.01f, 3.0f);
        float vLatMs = in.cbfRoadLatVelCmS * 0.01f;
        if (hRight < 220.0f) {
            float maxOutMs = (std::max)(0.0f, gamma * (hRight * 0.01f));
            if (vLatMs > maxOutMs) {
                float excessLat = vLatMs - maxOutMs;
                float cbfCorr = ClampF(excessLat / (vMs * 0.35f), 0.0f, 0.55f);
                rawSteer -= cbfCorr;
            }
        }
        if (hLeft < 220.0f) {
            float maxOutMs = (std::max)(0.0f, gamma * (hLeft * 0.01f));
            if (-vLatMs > maxOutMs) {
                float excessLat = (-vLatMs) - maxOutMs;
                float cbfCorr = ClampF(excessLat / (vMs * 0.35f), 0.0f, 0.55f);
                rawSteer += cbfCorr;
            }
        }
    }

    if (in.reversing) rawSteer = -rawSteer;
    float unClampedRaw = rawSteer;

    // R3: Raise high-speed steer authority floor from 0.34 to 0.58 * (maxSteerAngleDeg / 36)
    float maxSteer = 1.0f;
    if (!in.reversing && in.speedCmS > 900.0f) {
        float t = ClampF((in.speedCmS - 900.0f) / 3400.0f, 0.0f, 1.0f);
        float floorSteer = 0.58f * ClampF(in.maxSteerAngleDeg / 36.0f, 0.70f, 1.30f);
        floorSteer = ClampF(floorSteer, 0.40f, 0.85f);
        maxSteer = 1.0f - t * (1.0f - floorSteer);
    }
    rawSteer = ClampF(rawSteer, -maxSteer, maxSteer);

    float dt = ClampF(in.dt, 0.001f, 0.12f);
    float maxRate = (in.speedCmS > 1800.0f) ? 2.0f : 3.6f;
    float maxDelta = maxRate * dt;
    float delta = ClampF(rawSteer - in.prevSteer, -maxDelta, maxDelta);
    float finalSteer = ClampF(in.prevSteer + delta, -maxSteer, maxSteer);

    if (outBreakdown) {
        outBreakdown->ppAngle = ppAngle;
        outBreakdown->stanleyHeadingErr = headingErr;
        outBreakdown->stanleyCteTerm = ctTerm;
        outBreakdown->yawDampTerm = -yawDamp;
        outBreakdown->counterSteerTerm = counterSteerTerm;
        outBreakdown->rawSteer = unClampedRaw;
        outBreakdown->clampedSteer = rawSteer;
        outBreakdown->rateLimitedSteer = finalSteer;
        outBreakdown->finalSteer = finalSteer;
        outBreakdown->aimPoint = in.aimPoint;
    }
    return finalSteer;
}

LongiOutput ComputeLongitudinalControl(const LongiInput& in, SpeedLimiterBreakdown* outBreakdown) {
    LongiOutput out{};
    out.handBrake = 0.0f;
    out.desiredGear = -1;
    if (outBreakdown) {
        *outBreakdown = SpeedLimiterBreakdown{};
        outBreakdown->requestedTargetKph = in.targetSpeedCmS * 0.036f;
    }

    const int32_t neutralG = (in.neutralGear >= 1) ? in.neutralGear : 1;
    const int32_t reverseG = neutralG - 1;
    const int32_t firstG   = neutralG + 1;

    if (in.reversing) {
        if (in.fwdSpeedCmS >= 250.0f) {
            out.desiredGear = -1;
            out.throttle = 0.0f;
            out.brake = 0.85f;
        } else if (in.gear != reverseG) {
            out.desiredGear = reverseG;
            out.throttle = 0.0f;
            out.brake = (in.fwdSpeedCmS > 80.0f) ? 0.65f : 0.0f;
        } else {
            float revSpeed = -in.fwdSpeedCmS;
            if (revSpeed < 550.0f) {
                out.throttle = 0.58f;
                out.brake = 0.0f;
            } else {
                out.throttle = 0.0f;
                out.brake = 0.25f;
            }
        }
        out.effectiveTargetSpeedCmS = 500.0f;
        if (outBreakdown) {
            outBreakdown->throttle = out.throttle;
            outBreakdown->brake = out.brake;
            std::snprintf(outBreakdown->winningLimiter, sizeof(outBreakdown->winningLimiter), "REVERSE");
        }
        return out;
    }

    if (in.gear < neutralG) {
        out.desiredGear = firstG;
        out.throttle = 0.0f;
        out.brake = (in.fwdSpeedCmS < -60.0f) ? 0.55f : 0.0f;
        out.effectiveTargetSpeedCmS = 0.0f;
        if (outBreakdown) {
            outBreakdown->throttle = out.throttle;
            outBreakdown->brake = out.brake;
            std::snprintf(outBreakdown->winningLimiter, sizeof(outBreakdown->winningLimiter), "SHIFT_FIRST");
        }
        return out;
    }
    if (in.gear == neutralG && !in.isElectric) {
        // Only command 1st gear at low speed (< 15 kph); never money-shift into 1st at highway speed
        if (in.speedCmS < 416.7f && (in.speedCmS < 60.0f || in.neutralPersistSec >= 0.45f)) {
            out.desiredGear = firstG;
            out.throttle = 0.25f;
            out.brake = 0.0f;
            out.effectiveTargetSpeedCmS = in.targetSpeedCmS;
            if (outBreakdown) {
                outBreakdown->throttle = out.throttle;
                outBreakdown->brake = out.brake;
                std::snprintf(outBreakdown->winningLimiter, sizeof(outBreakdown->winningLimiter), "NEUTRAL");
            }
            return out;
        }
        // Brief shift-transition grace (< 0.25s) preserves throttle instead of starving acceleration
        if (in.neutralPersistSec >= 0.25f && in.speedCmS < 416.7f) {
            out.throttle = 0.20f;
            out.brake = 0.0f;
            out.effectiveTargetSpeedCmS = in.targetSpeedCmS;
            if (outBreakdown) {
                outBreakdown->throttle = out.throttle;
                outBreakdown->brake = out.brake;
                std::snprintf(outBreakdown->winningLimiter, sizeof(outBreakdown->winningLimiter), "NEUTRAL");
            }
            return out;
        }
    }

    float targetSpd = (std::max)(in.targetSpeedCmS, 0.0f);
    float curvCapCmS = 1e6f;
    if (!in.inRamPush && in.roadCurvatureRadPerM > 0.003f) {
        float aLatMaxMs2 = in.pursuit ? (std::max)(in.aLatMaxMs2, 3.2f) : 5.0f;
        if (!in.onRoad) aLatMaxMs2 *= 0.88f;
        float vCornerMs = std::sqrt(aLatMaxMs2 / in.roadCurvatureRadPerM);
        float vCornerCmS = vCornerMs * 100.0f;
        curvCapCmS = (std::max)(vCornerCmS, 650.0f);
        targetSpd = (std::min)(targetSpd, curvCapCmS);
    }

    float whiskerCapCmS = 1e6f;
    if (in.obstacleDistCm < 2400.0f) {
        if (in.canBypassObstacle) {
            if (in.obstacleDistCm < 950.0f) {
                float passCap = ClampF((in.obstacleDistCm - 250.0f) * 2.10f, 800.0f, 3400.0f);
                whiskerCapCmS = passCap;
                targetSpd = (std::min)(targetSpd, passCap);
            }
        } else {
            if (in.obstacleDistCm < 500.0f) {
                whiskerCapCmS = 0.0f;
                targetSpd = 0.0f;
            } else {
                float stopCap = (in.obstacleDistCm - 400.0f) * 1.15f;
                whiskerCapCmS = (std::max)(stopCap, 0.0f);
                targetSpd = (std::min)(targetSpd, whiskerCapCmS);
            }
        }
    }

    out.effectiveTargetSpeedCmS = targetSpd;

    // R4 Ram push: bypass overspeed braking & slip/steer throttle cuts cleanly
    if (in.inRamPush && targetSpd >= 30.0f) {
        out.throttle = 1.0f;
        out.brake = 0.0f;
        if (outBreakdown) {
            outBreakdown->whiskerCapKph = (whiskerCapCmS < 1e5f) ? (whiskerCapCmS * 0.036f) : 999.0f;
            outBreakdown->throttle = out.throttle;
            outBreakdown->brake = out.brake;
            std::snprintf(outBreakdown->winningLimiter, sizeof(outBreakdown->winningLimiter), "RAM_PUSH");
        }
        return out;
    }

    float speedErr = targetSpd - in.fwdSpeedCmS;

    if (targetSpd < 30.0f && in.speedCmS < 80.0f) {
        out.throttle = 0.0f;
        out.brake = 0.75f;
        if (outBreakdown) {
            outBreakdown->whiskerCapKph = (whiskerCapCmS < 1e5f) ? (whiskerCapCmS * 0.036f) : 999.0f;
            outBreakdown->throttle = out.throttle;
            outBreakdown->brake = out.brake;
            std::snprintf(outBreakdown->winningLimiter, sizeof(outBreakdown->winningLimiter),
                          (whiskerCapCmS <= 30.0f) ? "WHISKER" : "STOP_HOLD");
        }
        return out;
    }

    // Kamm's friction-circle longitudinal budget from instantaneous lateral acceleration
    float fwdMs = (std::max)(in.fwdSpeedCmS * 0.01f, 0.0f);
    float aLatNowMs2 = std::fabs(fwdMs * in.yawRateRadS);
    float aLatCeilMs2 = (std::max)(in.aLatMaxMs2, 3.5f);
    float latRatio = ClampF(aLatNowMs2 / aLatCeilMs2, 0.0f, 0.98f);
    float kammLongBudget = std::sqrt((std::max)(0.04f, 1.0f - latRatio * latRatio));

    if (speedErr >= -80.0f) {
        out.brake = 0.0f;
        float kp = in.pursuit ? 0.0036f : 0.0014f;
        // Speed-dependent aerodynamic drag + rolling resistance feedforward
        float ff = 0.0f;
        if (targetSpd > 200.0f) {
            float vRefMs = (std::max)(fwdMs, targetSpd * 0.01f * 0.85f);
            float baseFf = in.pursuit ? 0.16f : 0.12f;
            ff = baseFf + 0.0042f * vRefMs + 0.00017f * vRefMs * vRefMs * ClampF(in.aeroDragScale, 0.6f, 1.8f);
            ff = ClampF(ff, 0.0f, 0.88f);
        }
        float integTerm = 0.0f;
        if (in.ioSpeedIntegral) {
            integTerm = *in.ioSpeedIntegral;
        }
        float rawThr = ff + speedErr * kp + integTerm;
        float baseThr = ClampF(rawThr, 0.0f, 1.0f);
        float thr = baseThr;

        bool kammCapped = false;
        // V7: Gate Kamm throttle trim to genuine corners (never choke straights on suspension yaw noise)
        if (in.fwdSpeedCmS > 600.0f && latRatio > 0.65f &&
            (in.absSteer > 0.28f || in.roadCurvatureRadPerM > 0.005f)) {
            float maxCornerThr = ClampF(kammLongBudget, 0.55f, 1.0f);
            if (thr > maxCornerThr) {
                thr = maxCornerThr;
                kammCapped = true;
            }
        }

        // Anti-windup PI update
        if (in.ioSpeedIntegral) {
            float ldt = ClampF(in.dt, 0.001f, 0.12f);
            bool saturatedHigh = (rawThr >= 1.0f && speedErr > 0.0f);
            bool saturatedLow = (rawThr <= 0.0f && speedErr < 0.0f);
            if (!saturatedHigh && !saturatedLow && !kammCapped) {
                *in.ioSpeedIntegral = ClampF(*in.ioSpeedIntegral + (speedErr * 0.00085f) * ldt, -0.20f, 0.35f);
            } else if (kammCapped) {
                *in.ioSpeedIntegral *= ClampF(1.0f - ldt * 2.0f, 0.0f, 1.0f);
            }
        }

        float absLat = std::fabs(in.latSpeedCmS);
        float betaDeg = std::atan2(absLat, (std::max)(in.fwdSpeedCmS, 250.0f)) * kRad2Deg;
        if (betaDeg > 11.0f) {
            float betaScale = ClampF(1.0f - (betaDeg - 11.0f) / 24.0f, 0.38f, 1.0f);
            thr = (std::min)(thr, ClampF(baseThr * betaScale, 0.35f, 1.0f));
        } else if (absLat > 380.0f) {
            float slipScale = ClampF(1.0f - (absLat - 380.0f) / 750.0f, 0.45f, 1.0f);
            thr = (std::min)(thr, ClampF(baseThr * slipScale, 0.40f, 1.0f));
        }
        if (in.absSteer > 0.65f && in.speedCmS < 900.0f) {
            thr = (std::min)(thr, 0.74f);
        }
        if (!in.onRoad && in.speedCmS < 380.0f && targetSpd > 300.0f) {
            thr = (std::max)(thr, 0.62f);
        }
        out.throttle = ClampF(thr, 0.0f, 1.0f);
    } else {
        out.throttle = 0.0f;
        if (in.ioSpeedIntegral) {
            float ldt = ClampF(in.dt, 0.001f, 0.12f);
            *in.ioSpeedIntegral *= ClampF(1.0f - ldt * 4.0f, 0.0f, 1.0f);
        }
        float overSpd = -speedErr;
        float brakeGain = in.pursuit ? 0.0016f : 0.0012f;
        float brk = ClampF((overSpd - 80.0f) * brakeGain, 0.0f, 0.92f);
        // Smooth trail-braking allocation via Kamm's friction circle (bypassed for urgent obstacle stops)
        if (in.obstacleDistCm > 900.0f && latRatio > 0.50f) {
            float maxTrailBrk = ClampF(kammLongBudget * 0.95f, 0.32f, 0.92f);
            brk = (std::min)(brk, maxTrailBrk);
        }
        if (in.absSteer > 0.45f) brk = (std::min)(brk, 0.68f);
        out.brake = brk;
    }

    if (outBreakdown) {
        outBreakdown->whiskerCapKph = (whiskerCapCmS < 1e5f) ? (whiskerCapCmS * 0.036f) : 999.0f;
        outBreakdown->throttle = out.throttle;
        outBreakdown->brake = out.brake;
        outBreakdown->handBrake = out.handBrake;
        if (whiskerCapCmS <= targetSpd + 1.0f && whiskerCapCmS < 1e5f) {
            std::snprintf(outBreakdown->winningLimiter, sizeof(outBreakdown->winningLimiter), "WHISKER");
        } else if (curvCapCmS <= targetSpd + 1.0f && curvCapCmS < 1e5f) {
            std::snprintf(outBreakdown->winningLimiter, sizeof(outBreakdown->winningLimiter), "CURVATURE");
        }
    }
    return out;
}

AvoidanceResult SolveWhiskerAvoidance(const WhiskerState& w) {
    AvoidanceResult res{};
    res.centerObstacleCm = w.distCm[0];
    res.newPreferredSide = w.preferredSide;

    const float range = (std::max)(w.maxRangeCm, 1200.0f);
    for (int i = 0; i < 5; ++i) {
        if (w.distCm[i] < range) ++res.hitCount;
    }

    float leftClear = (std::min)(w.distCm[1], w.distCm[3] * 1.15f);
    float rightClear = (std::min)(w.distCm[2], w.distCm[4] * 1.15f);

    if (w.distCm[0] < 2800.0f) {
        float bestSideClear = (std::max)(leftClear, rightClear);
        if (bestSideClear > 750.0f) {
            res.canBypass = true;
            int side = w.preferredSide;
            if (side == 0) side = (rightClear >= leftClear) ? +1 : -1;
            else if (side == +1 && leftClear > rightClear + 450.0f) side = -1;
            else if (side == -1 && rightClear > leftClear + 450.0f) side = +1;
            res.newPreferredSide = side;
            float urgency = ClampF(1.0f - (w.distCm[0] - 600.0f) / 2200.0f, 0.55f, 1.0f);
            res.lateralBiasCm = (float)side * (400.0f * urgency);
            return res;
        }
        res.canBypass = false;
        res.lateralBiasCm = 0.0f;
        return res;
    }

    float nudge = 0.0f;
    if (w.distCm[1] < 1600.0f) nudge += (1600.0f - w.distCm[1]) * 0.24f;
    if (w.distCm[2] < 1600.0f) nudge -= (1600.0f - w.distCm[2]) * 0.24f;
    if (w.distCm[3] < 500.0f)  nudge += (500.0f - w.distCm[3]) * 0.22f;
    if (w.distCm[4] < 500.0f)  nudge -= (500.0f - w.distCm[4]) * 0.22f;
    res.lateralBiasCm = ClampF(nudge, -320.0f, 320.0f);
    res.canBypass = true;
    res.newPreferredSide = (nudge > 80.0f) ? +1 : ((nudge < -80.0f) ? -1 : 0);
    return res;
}

PolicePursuitDriver& PolicePursuitDriver::Get() {
    static PolicePursuitDriver instance;
    return instance;
}

PolicePursuitDriver::UnitSlot* PolicePursuitDriver::FindOrAllocSlot(uintptr_t vehicle, uint64_t nowMs) {
    UnitSlot* emptySlot = nullptr;
    UnitSlot* oldestSlot = &m_units[0];
    uint64_t oldestMs = UINT64_MAX;

    for (size_t i = 0; i < kMaxPoliceUnits; ++i) {
        auto& s = m_units[i];
        if (s.vehicle == vehicle) {
            s.lastSeenMs = nowMs;
            return &s;
        }
        if (s.vehicle == 0 && !emptySlot) emptySlot = &s;
        if (s.lastSeenMs < oldestMs) {
            oldestMs = s.lastSeenMs;
            oldestSlot = &s;
        }
    }

    if (!emptySlot && oldestSlot->vehicle != 0 &&
        nowMs >= oldestSlot->lastSeenMs && (nowMs - oldestSlot->lastSeenMs) < 5000ULL) {
        m_slotEvictions.fetch_add(1, std::memory_order_relaxed);
    }

    UnitSlot* chosen = emptySlot ? emptySlot : oldestSlot;
    *chosen = UnitSlot{};
    chosen->vehicle = vehicle;
    chosen->lastSeenMs = nowMs;
    chosen->unitSeed = (uint32_t)((vehicle >> 6) ^ 0x9E3779B9u);
    return chosen;
}

void PolicePursuitDriver::ClearSlotsForTest() {
    for (auto& u : m_units) u = UnitSlot{};
}

bool PolicePursuitDriver::AllocSlotForTest(uintptr_t vehicle, uint64_t nowMs) {
    if (!vehicle) return false;
    return FindOrAllocSlot(vehicle, nowMs) != nullptr;
}

void PolicePursuitDriver::ResetSlotPath(uintptr_t vehicle) {
    if (!vehicle) return;
    for (auto& u : m_units) {
        if (u.vehicle == vehicle) {
            u.path.Clear();
            u.closeInCount = 0;
            u.lastCloseInAStarMs = 0;
            u.lastCloseInCopNode = -1;
            u.lastCloseInPlyNode = -1;
            u.mode = PoliceDriveMode::PursuitRoad;
            u.uturnState = HighSpeedUTurnState{};
            u.jturnState = JTurnReverseState{};
            u.uturnCooldown = 4.0f;
            u.reverseIsStuckEscape = false;
            u.stuckTimer = 0.0f;
            u.reverseTimer = 0.0f;
            u.neutralPersistSec = 0.0f;
            u.speedIntegral = 0.0f;
            u.hasPrevYaw = false;
            u.prevSteer = 0.0f;
            u.holdDownforce = Vec3{ 0.0f, 0.0f, 0.0f };
            u.holdRubberband = Vec3{ 0.0f, 0.0f, 0.0f };
            return;
        }
    }
}

void PolicePursuitDriver::ReleaseUnitSlot(uintptr_t vehicle) {
    if (!vehicle) return;
    for (auto& u : m_units) {
        if (u.vehicle == vehicle) {
            u = UnitSlot{};
            return;
        }
    }
}

#ifndef AI_UNIT_TEST_BUILD

void PolicePursuitDriver::BeginFrame() {
    m_frameCounter.fetch_add(1, std::memory_order_relaxed);
    m_frameReplans.store(0, std::memory_order_relaxed);
    m_frameWhiskerCops.store(0, std::memory_order_relaxed);

    uint64_t now = GetTickCount64();
    if (now - m_nearLastUpdateMs.load(std::memory_order_relaxed) > 1500) {
        m_nearValid.store(false, std::memory_order_relaxed);
    }
}

static int8_t ComputeDiffLockMode(const VehicleCapabilityProfile& cap, const DuroDiffLockInfo& dl) {
    if (!cap.isDuro || !dl.valid) return 0;
    if (dl.activeIdx == dl.idx4H) return 4;
    if (dl.activeIdx == dl.idx2H) return 2;
    return 0;
}

void PolicePursuitDriver::ClearAllUnits(bool resetSirens) {
    for (auto& u : m_units) {
        if (resetSirens && u.vehicle && u.sirenOn) {
            UEBridge::Get().SetSirenState(u.vehicle, false);
        }
        u = UnitSlot{};
    }
    m_nearValid.store(false, std::memory_order_relaxed);
}

void PolicePursuitDriver::OnWorldChanged() {
    ClearAllUnits(false);
    m_frameReplans.store(0, std::memory_order_relaxed);
    m_frameWhiskerCops.store(0, std::memory_order_relaxed);
}

void PolicePursuitDriver::ReleaseUnit(uintptr_t vehicle) {
    if (!vehicle) return;
    for (auto& u : m_units) {
        if (u.vehicle == vehicle) {
            if (u.sirenOn) {
                UEBridge::Get().SetSirenState(u.vehicle, false);
            }
            u = UnitSlot{};
            return;
        }
    }
}

void PolicePursuitDriver::UpdateWhiskers(UnitSlot& slot, uintptr_t vehicle, const uintptr_t* ignoreActors,
                                         int ignoreCount, const Vec3& pos, float fwdX, float fwdY,
                                         float rightX, float rightY, float speedCmS) {
    static constexpr float kAnglesDeg[5] = { 0.0f, -16.0f, +16.0f, -36.0f, +36.0f };
    float rangeCm = ClampF(1600.0f + speedCmS * 0.65f, 1600.0f, 3600.0f);
    slot.whiskers.maxRangeCm = rangeCm;

    // R3: Lowered +72 cm Z origin + +0.5% pitch catches low guardrails and sedans while preserving slope filter
    Vec3 origin{ pos.x + fwdX * 225.0f, pos.y + fwdY * 225.0f, pos.z + 72.0f };
    auto& bridge = UEBridge::Get();

    for (int i = 0; i < 5; ++i) {
        float ang = kAnglesDeg[i] * kDeg2Rad;
        float ca = std::cos(ang), sa = std::sin(ang);
        float rx = fwdX * ca + rightX * sa;
        float ry = fwdY * ca + rightY * sa;
        float len = (i >= 3) ? rangeCm * 0.45f : rangeCm;
        Vec3 end{ origin.x + rx * len, origin.y + ry * len, origin.z + len * 0.005f };
        float hitDist = 0.0f;
        uintptr_t hitActor = 0;
        bool blocked = bridge.LineTraceBumperClear(vehicle, origin, end, hitDist,
                                                   ignoreActors, ignoreCount, 0.55f, &hitActor);
        slot.whiskers.distCm[i] = blocked ? hitDist : 1e6f;
        slot.whiskerHitActors[(size_t)i] = blocked ? hitActor : 0;
    }
}

bool PolicePursuitDriver::InvokeTickUnitSEH(PolicePursuitDriver* self, uintptr_t drivingAI,
                                            uintptr_t vehicle, uintptr_t ctrl, float dt, bool* outFaulted) {
    __try {
        return self->TickUnitImpl(drivingAI, vehicle, ctrl, dt);
    } __except (mt::ownFaultOnly(GetExceptionCode(), GetExceptionInformation())) {
        *outFaulted = true;
        return false;
    }
}

bool PolicePursuitDriver::TickUnit(uintptr_t drivingAI, uintptr_t vehicle, uintptr_t ctrl, float dt) {
    auto& director = PursuitDirector::Get();
    if (director.FaultGovernor().IsDisabled(ModSubsystem::Driver)) return false;

    LARGE_INTEGER t0{}, t1{}, freq{};
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&t0);

    bool faulted = false;
    bool handled = InvokeTickUnitSEH(this, drivingAI, vehicle, ctrl, dt, &faulted);

    QueryPerformanceCounter(&t1);
    if (freq.QuadPart > 0) {
        uint64_t us = (uint64_t)((t1.QuadPart - t0.QuadPart) * 1000000ULL / freq.QuadPart);
        director.AddDriverUs((uint32_t)us);
    }
    if (faulted) {
        bool newlyDisabled = director.FaultGovernor().RecordFault(ModSubsystem::Driver);
        MT_LOG("SEH fault in PolicePursuitDriver::TickUnit (count=%d, disabled=%d)",
               director.FaultGovernor().counts[(size_t)ModSubsystem::Driver], (int)newlyDisabled);
        TraceLogger::Get().Logf("SUBSYSTEM_FAULT sub=Driver count=%d disabled=%d",
                                director.FaultGovernor().counts[(size_t)ModSubsystem::Driver], (int)newlyDisabled);
    }
    return handled;
}

bool PolicePursuitDriver::TickUnitImpl(uintptr_t /*drivingAI*/, uintptr_t vehicle, uintptr_t ctrl, float dt) {
    if (!m_nativeEnabled.load(std::memory_order_relaxed)) return false;

    auto& bridge = UEBridge::Get();
    if (!bridge.Offsets().coreReady || !vehicle) return false;

#ifdef AI_DEV_STRESS_TESTER
    LARGE_INTEGER dbgQpc0{}, dbgQpcFreq{};
    QueryPerformanceFrequency(&dbgQpcFreq);
    QueryPerformanceCounter(&dbgQpc0);
#endif

    VehicleTelemetry tel{};
    if (!bridge.ReadVehicleTelemetry(vehicle, ctrl, tel)) return false;

    uint64_t nowMs = GetTickCount64();
    UnitSlot* slot = FindOrAllocSlot(vehicle, nowMs);
    dt = ClampF(dt, 0.002f, 0.08f);

    if (!slot->checkedCap) {
        bridge.ResolveVehicleCapability(vehicle, slot->cap);
        slot->checkedCap = true;
        slot->isHeavyRhino = slot->cap.isHeavyRhino;
        slot->checkedRhinoClass = true;
        uintptr_t vCls = mt::classOf(vehicle);
        std::string clsNm = vCls ? mt::objName(vCls) : std::string("Police");
        std::snprintf(slot->vehClassName, sizeof(slot->vehClassName), "%s", clsNm.c_str());
    }
    if (slot->cap.isDuro && !slot->diffLockChecked) {
        bridge.DiscoverDuroDiffLockIndices(vehicle, slot->diffLock);
        slot->diffLockChecked = true;
    }

    if (slot->isHeavyRhino && !slot->paintedBlackOk && slot->blackPaintAttempts < 6 &&
        (nowMs - slot->lastPaintTryMs) >= 500) {
        slot->lastPaintTryMs = nowMs;
        ++slot->blackPaintAttempts;
        slot->paintedBlackOk = bridge.ApplyUndercoverLook(vehicle, slot->cap.isDuro);
    }

    // 1. V7 Edge-triggered starter pulse with 6s cooldown (eliminates continuous starter sound loop)
    {
        bool callStarter = false;
        bool starterOn = false;
        UpdateStarterPulse(slot->starterState, tel.ignitionOn, slot->cap.isZydro,
                           tel.rpm, tel.pose.speedCmS, dt, callStarter, starterOn);
        if (callStarter) {
            bridge.SetEngineStarter(vehicle, starterOn);
        }
    }

    // 2. Player pose & P6 cached frame -> report to PursuitDirector
    auto wp = bridge.GetWorldPointers();
    auto& director = PursuitDirector::Get();
    const auto& cfg = director.Config();

    ActorPose playerPose{};
    RoadCorridorBounds playerCorridor{};
    const uintptr_t* cachedTrailers = nullptr;
    int cachedTrailerCount = 0;
    bool hasPlayer = false;
    if (director.GetCachedPlayerFrame(playerPose, playerCorridor, cachedTrailers, cachedTrailerCount) &&
        wp.playerPawn != vehicle) {
        hasPlayer = true;
    } else if (wp.playerPawn != 0 && wp.playerPawn != vehicle &&
               bridge.ReadActorPose(wp.playerPawn, playerPose)) {
        hasPlayer = true;
    }

    float distToPlayerCm = 50000.0f;
    if (hasPlayer) {
        float pdx = playerPose.pos.x - tel.pose.pos.x;
        float pdy = playerPose.pos.y - tel.pose.pos.y;
        distToPlayerCm = std::sqrt(pdx * pdx + pdy * pdy);
    }

    DirectorSnapshot dirSnap = director.Snapshot();
    if (dirSnap.heat == 0 && !dirSnap.clearGraceActive && tel.chaseTarget != 0 && tel.chaseTarget == wp.playerPawn) {
        director.SetHeatLevel(1, true);
        dirSnap = director.Snapshot();
    }

    if (hasPlayer && distToPlayerCm < 26000.0f && (nowMs - slot->lastLosMs) >= 350) {
        slot->lastLosMs = nowMs;
        slot->lastLOS = bridge.HasLineOfSight(vehicle, wp.playerPawn, tel.pose.pos, playerPose.pos);
    } else if (!hasPlayer || distToPlayerCm >= 26000.0f) {
        slot->lastLOS = false;
    }
    director.ReportUnit(vehicle, ctrl, tel.pose.pos, distToPlayerCm, slot->lastLOS,
                        slot->isHeavyRhino, slot->cap.offroadCapable, slot->mode,
                        -1, tel.roadId, tel.pose.fwdX, tel.pose.fwdY, tel.pose.fwdSpeedCmS);

    PackRole role = director.GetAssignedRole(vehicle);
    bool releasedToVanilla = director.IsUnitReleasedToVanilla(vehicle);
    bool inPursuit = (dirSnap.heat > 0 && hasPlayer && !director.IsUnitOverBudget(vehicle) &&
                      !releasedToVanilla && distToPlayerCm <= 55000.0f);

    if (ctrl) {
        bridge.SetPoliceSpeedingFlag(ctrl, inPursuit);
    }

    // Clean Heat == 0 Patrol Passthrough to Vanilla DrivingAI
    if (!inPursuit) {
        if (slot->sirenOn) {
            slot->sirenOn = false;
            bridge.SetSirenState(vehicle, false);
        }
        slot->mode = PoliceDriveMode::Patrol;
        slot->path.Clear();
        slot->stuckTimer = 0.0f;
        slot->reverseTimer = 0.0f;
        slot->uturnCooldown = 0.0f;
        slot->neutralPersistSec = 0.0f;
        slot->slopeStallSec = 0.0f;
        slot->swarmBrakeRampSec = 0.0f;
        slot->overtakeSide = 0;
        slot->overtakeTimer = 0.0f;
        slot->overtakenCopActor = 0;
        slot->uturnState = HighSpeedUTurnState{};
        slot->tpState = RoadTeleportState{};
        slot->hasLastDispPos = false;
        slot->lastTpTickMs = nowMs;
        slot->lastControlMs = nowMs;
        slot->holdClutch = 0.0f;
        slot->prevRamContact = false;

        float distM = distToPlayerCm * 0.01f;
        float curNearDist = m_nearDistM.load(std::memory_order_relaxed);
        if (!m_nearValid.load(std::memory_order_relaxed) || distM <= curNearDist + 2.0f ||
            (nowMs - m_nearLastUpdateMs.load(std::memory_order_relaxed)) > 400) {
            m_nearValid.store(true, std::memory_order_relaxed);
            m_nearRole.store((uint8_t)PackRole::Patrol, std::memory_order_relaxed);
            m_nearMode.store((uint8_t)PoliceDriveMode::Patrol, std::memory_order_relaxed);
            m_nearSwarmStage.store((uint8_t)SwarmStage::None, std::memory_order_relaxed);
            m_nearBoxSlot.store((uint8_t)BoxSlot::None, std::memory_order_relaxed);
            m_nearDistM.store(distM, std::memory_order_relaxed);
            m_nearSpeedKph.store(tel.pose.speedCmS * 0.036f, std::memory_order_relaxed);
            m_nearGear.store(tel.gear - tel.neutralGear, std::memory_order_relaxed);
            m_nearRpm.store(tel.rpm, std::memory_order_relaxed);
            m_nearThrottle.store(tel.curThrottle, std::memory_order_relaxed);
            m_nearBrake.store(tel.curBrake, std::memory_order_relaxed);
            m_nearSteer.store(tel.curSteer, std::memory_order_relaxed);
            m_nearOnRoad.store(tel.onRoad, std::memory_order_relaxed);
            m_nearPathNodes.store(0, std::memory_order_relaxed);
            m_nearWhiskerHits.store(0, std::memory_order_relaxed);
            m_nearOffroadCapable.store(slot->cap.offroadCapable, std::memory_order_relaxed);
            m_nearIsOnBridge.store(tel.isOnBridge, std::memory_order_relaxed);
            m_nearContactAction.store(0, std::memory_order_relaxed);
            m_nearDiffLockMode.store(ComputeDiffLockMode(slot->cap, slot->diffLock), std::memory_order_relaxed);
            m_nearLastUpdateMs.store(nowMs, std::memory_order_relaxed);
        }
        return false;
    }

    // R10: Sirens ON + 0.5 s keepalive pulse during pursuit
    if (!slot->sirenOn || (nowMs - slot->lastSirenKeepaliveMs) >= 500) {
        slot->sirenOn = true;
        slot->lastSirenKeepaliveMs = nowMs;
        bridge.SetSirenState(vehicle, true);
    }

    // P3: Offroad grip assist ONLY inside inPursuit, suppressed on bridge decks, non-stacking
    float dbgOffroadAssistZ = 0.0f;
    if (!tel.onRoad && !tel.isOnBridge) {
        OffroadGripInput ogIn{};
        ogIn.onRoad = false;
        ogIn.reversing = (slot->mode == PoliceDriveMode::UTurnReverse);
        ogIn.fwdX = tel.pose.fwdX; ogIn.fwdY = tel.pose.fwdY;
        ogIn.rightX = tel.pose.rightX; ogIn.rightY = tel.pose.rightY;
        ogIn.fwdSpeedCmS = tel.pose.fwdSpeedCmS;
        ogIn.latSpeedCmS = tel.pose.latSpeedCmS;
        ogIn.velZCmS = tel.pose.vel.z;
        ogIn.throttle = tel.curThrottle;
        ogIn.brake = tel.curBrake;
        Vec3 gripForce = ComputeOffroadGripAssist(ogIn);
        float gripMult = ComputeEffectiveGripMultiplier(slot->cap, false, cfg.pavedGripBoostPct);
        gripForce.z *= gripMult;
        dbgOffroadAssistZ = gripForce.z;
        if (gripForce.z < -1.0f || std::fabs(gripForce.x) > 1.0f || std::fabs(gripForce.y) > 1.0f) {
            bridge.AddVehicleAccelForce(vehicle, gripForce);
        }
    }

    // Query coordinator assignments early (needed for timers & teleport exemptions above LOD throttle)
    SwarmStage swStage = SwarmStage::None;
    bool swHasRear = false, swOffroad = false;
    SwarmSlot swSlot = director.GetSwarmSlot(vehicle, swStage, swHasRear, swOffroad);
    bool bxOffroad = false;
    BoxSlot bxSlot = director.GetBoxSlot(vehicle, bxOffroad);

    auto& graph = RoadGraph::Get();

    // ---- Real-Time Wall-Clock Timers & Rescue Teleport (RUNS ABOVE LOD THROTTLE!) ----
    float tpDt = (slot->lastTpTickMs != 0)
                     ? ClampF((float)(nowMs - slot->lastTpTickMs) * 0.001f, 0.002f, 0.25f)
                     : dt;
    slot->lastTpTickMs = nowMs;

    if (tel.gear == tel.neutralGear) slot->neutralPersistSec += tpDt;
    else slot->neutralPersistSec = 0.0f;
    if (slot->uturnCooldown > 0.0f) slot->uturnCooldown = (std::max)(0.0f, slot->uturnCooldown - tpDt);
    if (slot->overtakeTimer > 0.0f) {
        slot->overtakeTimer = (std::max)(0.0f, slot->overtakeTimer - tpDt);
        if (slot->overtakeTimer <= 0.0f) {
            slot->overtakeSide = 0;
            slot->overtakenCopActor = 0;
        }
    }

    if (slot->hasLastDispPos && tpDt >= 0.01f) {
        float ddx = tel.pose.pos.x - slot->lastDispPos.x;
        float ddy = tel.pose.pos.y - slot->lastDispPos.y;
        float instDispKph = (std::sqrt(ddx * ddx + ddy * ddy) / tpDt) * 0.036f;
        slot->dispSpeedKph = 0.65f * slot->dispSpeedKph + 0.35f * instDispKph;
    } else {
        slot->dispSpeedKph = tel.pose.speedCmS * 0.036f;
    }
    slot->lastDispPos = tel.pose.pos;
    slot->hasLastDispPos = true;

    if ((nowMs - slot->lastWakeMs) >= 2000 &&
        ((distToPlayerCm > 10000.0f && tel.rpm < 120.0f) ||
         (slot->dispSpeedKph < 1.0f && slot->holdThrottle > 0.35f))) {
        slot->lastWakeMs = nowMs;
        bridge.WakeDistantVehicle(vehicle);
    }

    // R13: Duro 4H / 2H diff-lock management (locked during UTurnHandbrake)
    if (cfg.enableR13DuroDiffLock && slot->cap.isDuro && slot->diffLock.valid) {
        int8_t desiredDiff = SelectDuroDiffLockTarget(
            slot->diffLock, (role == PackRole::OffroadHunter), tel.onRoad, slot->mode,
            slot->duroOffroadSec, slot->duroPavedSec, tpDt);
        if (desiredDiff >= 0 && desiredDiff != slot->diffLock.activeIdx) {
            if (bridge.SetDuroDiffLockIndex(vehicle, desiredDiff)) {
                slot->diffLock.activeIdx = desiredDiff;
            }
        }
    }

    // Water Hunter 20s underwater pursuit budget
    if (slot->waterPursuitCooldownSec > 0.0f) {
        slot->waterPursuitCooldownSec = (std::max)(0.0f, slot->waterPursuitCooldownSec - tpDt);
    }
    bool isAssignedWaterHunter = dirSnap.playerInWater &&
                                 (vehicle == dirSnap.waterHunterVeh[0] || vehicle == dirSnap.waterHunterVeh[1]);
    if (isAssignedWaterHunter && slot->waterPursuitCooldownSec <= 0.0f) {
        if (!slot->waterHunterActive) {
            slot->waterHunterActive = true;
            slot->waterPursuitRemainingSec = cfg.waterPursuitDurationSec;
        }
        if (tel.waterBodiesCount > 0 && slot->waterPursuitRemainingSec > 0.0f) {
            slot->waterPursuitRemainingSec = (std::max)(0.0f, slot->waterPursuitRemainingSec - tpDt);
            if (slot->waterPursuitRemainingSec <= 0.0f) {
                slot->waterHunterActive = false;
                slot->waterPursuitCooldownSec = 15.0f;
            }
        }
    } else if (!dirSnap.playerInWater) {
        slot->waterHunterActive = false;
    }
    bool waterHunterExempt = (slot->waterHunterActive && slot->waterPursuitRemainingSec > 0.0f &&
                              tel.waterBodiesCount > 0);

    // R7: Rescue & Exemptions
    float velKph = tel.pose.speedCmS * 0.036f;
    float effSpeedKph = (std::min)(velKph, slot->dispSpeedKph);
    bool pinningStoppedPlayer = (hasPlayer && distToPlayerCm < 1400.0f && (playerPose.speedCmS * 0.036f) < 15.0f);
    bool holdingStationaryBox = (bxSlot == BoxSlot::Front || bxSlot == BoxSlot::Left || bxSlot == BoxSlot::Right) &&
                                (distToPlayerCm <= 5000.0f) && (slot->holdBrake >= 0.70f);

    bool inWaterPlunge = (tel.waterBodiesCount > 0) && !waterHunterExempt;
    if (inWaterPlunge && graph.IsLoaded()) {
        int32_t nearN = graph.FindNearestNode(tel.pose.pos, 5000.0f, 3.0f, false);
        bool onDeck = graph.IsOnRoadDeck(tel.pose.pos);
        bool withinDz = (nearN >= 0) && (std::fabs(tel.pose.pos.z - graph.Node(nearN).z) <= 400.0f);
        if (onDeck && withinDz) inWaterPlunge = false;
    }
    bool tpOnRoad = tel.onRoad && !inWaterPlunge;

    RoadTeleportReason tpReason = UpdateRoadTeleportTimers(
        slot->tpState, inPursuit, tpOnRoad, effSpeedKph, pinningStoppedPlayer, tpDt,
        dirSnap.playerOffroad, distToPlayerCm, tel.pose.upZ,
        holdingStationaryBox, bxOffroad, tel.isOnBridge, tel.waterBodiesCount, waterHunterExempt);

    if (tpReason != RoadTeleportReason::None && graph.IsLoaded()) {
        Vec3 occ[PursuitDirector::kMaxUnits]{};
        int occCnt = director.CollectOtherUnitPositions(vehicle, occ, (int)PursuitDirector::kMaxUnits);
        TeleportReservation recent[16]{};
        int recCnt = director.CopyRecentTeleportSpots(recent, 16);

        bool pavedTp = !slot->cap.offroadCapable;
        int32_t safeNode = graph.PickSafeRoadTeleportNode(
            tel.pose.pos, playerPose.pos, hasPlayer, occ, occCnt, recent, recCnt,
            nowMs, 30000.0f, 1800.0f, pavedTp);
        if (safeNode < 0 && pavedTp) {
            safeNode = graph.PickSafeRoadTeleportNode(
                tel.pose.pos, playerPose.pos, hasPlayer, occ, occCnt, recent, recCnt,
                nowMs, 30000.0f, 1800.0f, false);
        }
        if (safeNode >= 0) {
            const auto& rn = graph.Node(safeNode);
            float dirX = rn.dx, dirY = rn.dy;
            if (hasPlayer) {
                float toPx = playerPose.pos.x - rn.x;
                float toPy = playerPose.pos.y - rn.y;
                if (toPx * dirX + toPy * dirY < 0.0f) { dirX = -dirX; dirY = -dirY; }
            }
            float roadYawDeg = std::atan2(dirY, dirX) * kRad2Deg;
            director.ReserveTeleportSpot(Vec3{ rn.x, rn.y, rn.z }, nowMs);
            if (bridge.TeleportVehicleToRoad(vehicle, Vec3{ rn.x, rn.y, rn.z }, roadYawDeg)) {
                bridge.WakeDistantVehicle(vehicle);
                slot->path.Clear();
                slot->stuckTimer = 0.0f;
                slot->reverseTimer = 0.0f;
                slot->slopeStallSec = 0.0f;
                slot->uturnState = HighSpeedUTurnState{};
                slot->hasLastDispPos = false;
                slot->mode = PoliceDriveMode::PursuitRoad;
                const char* rStr = (tpReason == RoadTeleportReason::FlippedOrZeroKph5s)
                                       ? "RESCUE_5S"
                                       : ((tpReason == RoadTeleportReason::Offroad10s) ? "OFFROAD_10S" : "STALLED_10S");
                TraceLogger::Get().Logf("COP_TELEPORT_ROAD reason=%s D=%.0fm node=%d (sep>=18m)",
                                        rStr, distToPlayerCm * 0.01f, safeNode);
#ifdef AI_DEV_STRESS_TESTER
                {
                    char ev[128];
                    std::snprintf(ev, sizeof(ev), "reason=%s D=%.0fm node=%d", rStr, distToPlayerCm * 0.01f, safeNode);
                    DrivingDebugger::Get().LogEvent("TELEPORT", ev);
                }
#endif
                return true;
            }
        }
    }

    // Distance-tiered LOD scheduling (60 / 20 / 15 Hz)
    uint64_t controlIntervalMs = 0;
    uint64_t whiskerIntervalMs = (distToPlayerCm > 12000.0f) ? 66 : 50; // 15 Hz beyond 120 m (R12)
    if (distToPlayerCm > 35000.0f) {
        controlIntervalMs = 66;
        whiskerIntervalMs = 250;
    } else if (distToPlayerCm > 15000.0f) {
        controlIntervalMs = 50;
        whiskerIntervalMs = 200;
    }

    if (controlIntervalMs > 0 && (nowMs - slot->lastControlMs) < controlIntervalMs) {
        bridge.WriteVehicleInputs(vehicle, slot->holdThrottle, slot->holdBrake,
                                  slot->holdSteer, slot->holdHandBrake, slot->holdClutch);
        if (slot->holdDownforce.z < -1.0f || std::fabs(slot->holdDownforce.x) > 1.0f || std::fabs(slot->holdDownforce.y) > 1.0f) {
            bridge.AddVehicleAccelForce(vehicle, slot->holdDownforce);
        }
        if (std::fabs(slot->holdRubberband.x) > 1.0f || std::fabs(slot->holdRubberband.y) > 1.0f) {
            bridge.AddVehicleAccelForce(vehicle, slot->holdRubberband);
        }
        return true;
    }

    // R3: Real elapsed controlDt across LOD throttle
    uint64_t prevControlMs = slot->lastControlMs;
    slot->lastControlMs = nowMs;
    float controlDt = (prevControlMs != 0)
                          ? ClampF((float)(nowMs - prevControlMs) * 0.001f, 0.002f, 0.12f)
                          : dt;

    // 3. Filtered yaw rate using real controlDt (prevents 3-4x inflation under LOD throttle!)
    if (slot->hasPrevYaw) {
        float dYawRad = WrapAngleDeg(tel.pose.yawDeg - slot->prevYawDeg) * kDeg2Rad;
        float instRate = ClampF(dYawRad / controlDt, -4.5f, 4.5f);
        slot->yawRateRadS = 0.78f * slot->yawRateRadS + 0.22f * ClampF(instRate, -3.0f, 3.0f);
    }
    slot->prevYawDeg = tel.pose.yawDeg;
    slot->hasPrevYaw = true;

    // 4. Staggered 5-ray whiskers (using P6 trailers) + 9-ray Offroad Polar Scanner (throttled when over budget)
    if ((nowMs - slot->lastWhiskerMs) >= whiskerIntervalMs) {
        int maxWhiskerCops = director.IsOverBudgetThrottled() ? 1 : 2;
        if (m_frameWhiskerCops.fetch_add(1, std::memory_order_relaxed) < maxWhiskerCops) {
            const uintptr_t fallbackIgn[1] = { wp.playerPawn };
            const uintptr_t* ignPtr = (cachedTrailers && cachedTrailerCount > 0) ? cachedTrailers : (wp.playerPawn ? fallbackIgn : nullptr);
            int ignCnt = (cachedTrailers && cachedTrailerCount > 0) ? cachedTrailerCount : (wp.playerPawn ? 1 : 0);
            UpdateWhiskers(*slot, vehicle, ignPtr, ignCnt, tel.pose.pos,
                           tel.pose.fwdX, tel.pose.fwdY, tel.pose.rightX, tel.pose.rightY,
                           tel.pose.speedCmS);
            slot->lastWhiskerMs = nowMs;
            if (!tel.onRoad && !tel.isOnBridge && (nowMs - slot->offroadNav.lastScanMs) >= 160) {
                UpdateOffroadPolarScan(slot->offroadNav.scan, vehicle, wp.playerPawn,
                                       tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                                       tel.pose.rightX, tel.pose.rightY, tel.pose.speedCmS,
                                       slot->cap.offroadCapable,
                                       inPursuit ? ignPtr : nullptr, inPursuit ? ignCnt : 0);
                slot->offroadNav.lastScanMs = nowMs;
            }
        }
    }
    if (tel.onRoad) {
        slot->offroadNav.inRoadReentryMode = false;
        slot->offroadNav.hasPrevAngle = false;
    }

    // Filter whiskers for breakables (inside 250 m respawn radius), overtaken allied cop, and bridges
    WhiskerState wFiltered = slot->whiskers;
    for (int wi = 0; wi < 5; ++wi) {
        uintptr_t ha = slot->whiskerHitActors[(size_t)wi];
        if (ha && distToPlayerCm <= 25000.0f && bridge.IsBreakableActor(ha)) {
            if (wi <= 2 && slot->whiskers.distCm[wi] <= 380.0f &&
                (effSpeedKph > 22.0f || slot->stuckTimer > 0.5f)) {
                bridge.BreakOrDisableBreakable(ha);
                wFiltered.distCm[wi] = 1e6f;
            } else if (effSpeedKph > 25.0f) {
                wFiltered.distCm[wi] = 1e6f;
            }
        }
    }
    if (slot->overtakeTimer > 0.0f && slot->whiskerHitActors[0] != 0 &&
        (slot->whiskerHitActors[0] == slot->overtakenCopActor ||
         bridge.IsActivePoliceAI(slot->whiskerHitActors[0]))) {
        float cdx = slot->overtakenCopPos.x - tel.pose.pos.x;
        float cdy = slot->overtakenCopPos.y - tel.pose.pos.y;
        float latSep = std::fabs(cdx * tel.pose.rightX + cdy * tel.pose.rightY);
        if (latSep >= 210.0f) {
            wFiltered.distCm[0] = 1e6f;
        }
    }
    if (tel.isOnBridge) {
        wFiltered.distCm[3] = 1e6f;
        wFiltered.distCm[4] = 1e6f;
    }
    AvoidanceResult avoid = SolveWhiskerAvoidance(wFiltered);
    if (tel.isOnBridge) {
        avoid.lateralBiasCm = ClampF(avoid.lateralBiasCm, -150.0f, 150.0f);
    }
    slot->whiskers.preferredSide = avoid.newPreferredSide;
    slot->lastWhiskerHits = avoid.hitCount;

    // 4b. Dynamic Tire-Grip & Slip-Limit Awareness
    UpdateTireGripAwareness(slot->gripAware, slot->isHeavyRhino, tel.onRoad,
                            tel.pose.fwdSpeedCmS, tel.pose.latSpeedCmS,
                            slot->yawRateRadS, std::fabs(slot->prevSteer),
                            controlDt, slot->cap.optimalSlipDeg);

    // Relative geometry to player
    float dotToPlayer = 1.0f;
    float longLeadCm = 0.0f;
    float latErrFromPlayerCm = 0.0f;
    if (hasPlayer) {
        float tdx = playerPose.pos.x - tel.pose.pos.x;
        float tdy = playerPose.pos.y - tel.pose.pos.y;
        if (distToPlayerCm > 1.0f) {
            dotToPlayer = (tdx * tel.pose.fwdX + tdy * tel.pose.fwdY) / distToPlayerCm;
        }
        float relX = tel.pose.pos.x - playerPose.pos.x;
        float relY = tel.pose.pos.y - playerPose.pos.y;
        longLeadCm = relX * playerPose.fwdX + relY * playerPose.fwdY;
        latErrFromPlayerCm = relX * playerPose.rightX + relY * playerPose.rightY;
    }

    RoadCorridorBounds copCorridor{};
    if (graph.IsLoaded()) {
        copCorridor = graph.ComputeRoadCorridorBounds(tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY);
    }
    if (!playerCorridor.valid) playerCorridor = copCorridor;

    // Update timers above LOD-aware control using tpDt: ONLY HeavyRhino units may leave paved roads,
    // and NEVER unless the player is actually offroad!
    bool offroadAllowed = slot->cap.isHeavyRhino && dirSnap.playerOffroad &&
                          ((role == PackRole::OffroadHunter) ||
                           dirSnap.playerDeepOffroad ||
                           bxOffroad || swOffroad || waterHunterExempt);

    // 4c. Zero-Raycast Kinematic Civilian + Allied-Cop TTC Avoidance (45-80 m ahead)
    TrafficAvoidanceOutput trafficAvoid{};
    if (slot->mode != PoliceDriveMode::UTurnReverse) {
        const NearbyVehicleSample* cachedTraffic = nullptr;
        int cachedTrafficCount = 0;
        director.GetCachedTraffic(cachedTraffic, cachedTrafficCount);

        NearbyVehicleSample combinedTraffic[48]{};
        int combinedCount = 0;
        if (cachedTraffic && cachedTrafficCount > 0) {
            int copyCnt = (cachedTrafficCount < 32) ? cachedTrafficCount : 32;
            for (int ci = 0; ci < copyCnt; ++ci) {
                combinedTraffic[combinedCount++] = cachedTraffic[ci];
            }
        }
        if (!ShouldSuppressAlliedAvoidance(inPursuit, bxSlot, swSlot, distToPlayerCm, slot->cap.isHeavyRhino)) {
            int remCap = 48 - combinedCount;
            if (remCap > 0) {
                int copCnt = director.CollectOtherPoliceSamples(vehicle, combinedTraffic + combinedCount, remCap);
                combinedCount += copCnt;
            }
        }
        if (combinedCount > 0) {
            TrafficAvoidanceInput taIn{};
            taIn.copPos = tel.pose.pos;
            taIn.copFwdX = tel.pose.fwdX;
            taIn.copFwdY = tel.pose.fwdY;
            taIn.copRightX = tel.pose.rightX;
            taIn.copRightY = tel.pose.rightY;
            taIn.copVel = tel.pose.vel;
            taIn.copSpeedCmS = tel.pose.speedCmS;
            taIn.corridorMinLeftCm = copCorridor.valid ? copCorridor.minLeftCm : -260.0f;
            taIn.corridorMaxRightCm = copCorridor.valid ? copCorridor.maxRightCm : 260.0f;
            taIn.offroadAllowed = offroadAllowed;
            taIn.onRoad = tel.onRoad;
            taIn.preferredSide = slot->whiskers.preferredSide;
            trafficAvoid = EvaluateKinematicTrafficAvoidance(taIn, combinedTraffic, combinedCount);
        }
    }

    // Sedan slope-stall detector (R14)
    if (!slot->cap.offroadCapable && !tel.onRoad && slot->offroadNav.scan.valid &&
        slot->offroadNav.scan.curGroundNormalZ < 0.88f && tel.pose.speedCmS < 120.0f &&
        slot->mode != PoliceDriveMode::UTurnReverse) {
        slot->slopeStallSec += tpDt;
    } else {
        slot->slopeStallSec = 0.0f;
    }

    // 7. U-turn & stuck / slope-stall transitions (using tpDt!)
    bool sameDirLeadChase = hasPlayer &&
                            ShouldSuppressSameDirectionUTurn(dotToPlayer,
                                                             tel.pose.fwdX, tel.pose.fwdY,
                                                             playerPose.fwdX, playerPose.fwdY,
                                                             playerPose.fwdSpeedCmS);
    bool allowUTurnTrigger = (swStage != SwarmStage::BrakeSlam && swStage != SwarmStage::FullStopHold &&
                              bxSlot == BoxSlot::None && !sameDirLeadChase);
    bool pendingUTurnBrake = false;

    if (slot->mode == PoliceDriveMode::UTurnReverse) {
        // Handled by EvaluateJTurnReverse below (timer only counts once in Reverse gear!)
    } else if (slot->mode == PoliceDriveMode::UTurnHandbrake) {
        // Handled by EvaluateHighSpeedUTurn below
    } else {
        bool inFwdGear = (tel.gear > tel.neutralGear);
        bool blockedFront = (!avoid.canBypass && avoid.centerObstacleCm < 650.0f);
        bool lateralWedged = (slot->whiskers.distCm[1] < 75.0f || slot->whiskers.distCm[2] < 75.0f ||
                              (slot->holdBrake >= 0.70f && avoid.centerObstacleCm < 450.0f));
        bool wantingMove = (inFwdGear && ((slot->holdThrottle > 0.25f) || blockedFront)) || lateralWedged;
        if (wantingMove && tel.pose.speedCmS < 65.0f && !holdingStationaryBox && !waterHunterExempt) {
            bool highRpmWheelspin = (tel.rpm > 3500.0f && tel.pose.speedCmS < 40.0f && slot->holdThrottle > 0.50f);
            float mult = lateralWedged ? 1.60f : (highRpmWheelspin ? 2.00f : 1.0f);
            slot->stuckTimer += tpDt * mult;
        } else {
            slot->stuckTimer = (std::max)(0.0f, slot->stuckTimer - tpDt * 2.0f);
        }

        // Low-Z (+32 cm) breakable/bollard probe when wedged or wheelspinning against an unseen low obstacle
        if (slot->stuckTimer > 0.35f && distToPlayerCm <= 25000.0f) {
            Vec3 lowOrig{ tel.pose.pos.x + tel.pose.fwdX * 225.0f, tel.pose.pos.y + tel.pose.fwdY * 225.0f, tel.pose.pos.z + 32.0f };
            Vec3 lowEnd{ lowOrig.x + tel.pose.fwdX * 400.0f, lowOrig.y + tel.pose.fwdY * 400.0f, lowOrig.z };
            float lowDist = 0.0f;
            uintptr_t lowHit = 0;
            const uintptr_t lowIgn[1] = { wp.playerPawn };
            if (bridge.LineTraceBumperClear(vehicle, lowOrig, lowEnd, lowDist,
                                            wp.playerPawn ? lowIgn : nullptr, wp.playerPawn ? 1 : 0,
                                            0.55f, &lowHit) &&
                lowHit && bridge.IsBreakableActor(lowHit)) {
                bridge.BreakOrDisableBreakable(lowHit);
            }
        }

        if (slot->slopeStallSec >= 1.2f) {
            slot->mode = PoliceDriveMode::UTurnReverse;
            slot->reverseTimer = 2.0f;
            slot->jturnState = JTurnReverseState{ 0.0f, 0.0f, 2.0f };
            slot->reverseIsStuckEscape = true;
            slot->slopeStallSec = 0.0f;
            slot->reverseSteerSign = (slot->whiskers.distCm[2] >= slot->whiskers.distCm[1]) ? -1.0f : +1.0f;
        } else {
            bool needUTurn = allowUTurnTrigger && (slot->uturnCooldown <= 0.0f) &&
                             distToPlayerCm > 1200.0f && dotToPlayer < -0.50f &&
                             avoid.centerObstacleCm > 1000.0f;
            float corridorWidth = copCorridor.valid ? (copCorridor.maxRightCm - copCorridor.minLeftCm) : 0.0f;
            bool allowHbUTurn = cfg.enableR14UTurn && tel.onRoad && copCorridor.valid &&
                                (!slot->cap.isHeavyRhino || corridorWidth >= 1400.0f) &&
                                (offroadAllowed || tel.pose.speedCmS <= 1550.0f);
            UTurnTriggerAction uAct = EvaluateUTurnTriggerAction(
                needUTurn, allowHbUTurn,
                tel.onRoad, corridorWidth, tel.pose.speedCmS, tel.isOnBridge);

            float stuckLimit = (blockedFront || lateralWedged) ? 1.35f : 2.0f;
            if (slot->uturnCooldown <= 0.0f && slot->stuckTimer > stuckLimit && !holdingStationaryBox) {
                slot->mode = PoliceDriveMode::UTurnReverse;
                slot->reverseTimer = 2.2f;
                slot->jturnState = JTurnReverseState{ 0.0f, 0.0f, 2.2f };
                slot->reverseIsStuckEscape = true;
                if (hasPlayer) {
                    float localR = (playerPose.pos.x - tel.pose.pos.x) * tel.pose.rightX +
                                   (playerPose.pos.y - tel.pose.pos.y) * tel.pose.rightY;
                    slot->reverseSteerSign = (localR >= 0.0f) ? -1.0f : +1.0f;
                } else {
                    slot->reverseSteerSign = (slot->whiskers.distCm[2] >= slot->whiskers.distCm[1]) ? -1.0f : +1.0f;
                }
                slot->stuckTimer = 0.0f;
            } else if (uAct == UTurnTriggerAction::HighSpeedHandbrake) {
                float localR = hasPlayer
                                   ? ((playerPose.pos.x - tel.pose.pos.x) * tel.pose.rightX +
                                      (playerPose.pos.y - tel.pose.pos.y) * tel.pose.rightY)
                                   : 0.0f;
                float minLeftCm = copCorridor.valid ? copCorridor.minLeftCm : -260.0f;
                float maxRightCm = copCorridor.valid ? copCorridor.maxRightCm : 260.0f;
                float lSafe = 1.0f;
                float rSafe = 1.0f;
                if (!tel.onRoad && slot->offroadNav.scan.valid) {
                    lSafe = slot->offroadNav.scan.terrainSafety[2];
                    rSafe = slot->offroadNav.scan.terrainSafety[6];
                }
                float maxSafe = (lSafe > rSafe) ? lSafe : rSafe;
                UTurnDirectionResult uDir = SelectOncomingLaneUTurnDirection(
                    tel.onRoad, minLeftCm, maxRightCm,
                    slot->whiskers.distCm[1], slot->whiskers.distCm[2],
                    localR, offroadAllowed, maxSafe, lSafe, rSafe);
                if (uDir.allowHandbrakeUTurn) {
                    slot->mode = PoliceDriveMode::UTurnHandbrake;
                    slot->uturnState = HighSpeedUTurnState{};
                    slot->uturnPreferredSign = uDir.turnSign;
                    slot->uturnChosenCorridorCm = uDir.chosenCorridorCm;
                } else {
                    // Narrow/blocked oncoming lane: skip handbrake U-turn and brake straight into UTurnReverse
                    pendingUTurnBrake = true;
                }
            } else if (uAct == UTurnTriggerAction::LowSpeedReverse) {
                slot->mode = PoliceDriveMode::UTurnReverse;
                slot->reverseTimer = 2.8f;
                slot->jturnState = JTurnReverseState{ 0.0f, 0.0f, 2.8f };
                slot->reverseIsStuckEscape = false;
                float localR = (playerPose.pos.x - tel.pose.pos.x) * tel.pose.rightX +
                               (playerPose.pos.y - tel.pose.pos.y) * tel.pose.rightY;
                slot->reverseSteerSign = (localR >= 0.0f) ? -1.0f : +1.0f;
                slot->stuckTimer = 0.0f;
            } else if (uAct == UTurnTriggerAction::BrakeToReverse) {
                // Narrow 1-lane road (< 620 cm) or R14 U-turn disabled above 40 kph: brake straight into UTurnReverse
                pendingUTurnBrake = true;
            }
        }
    }

    // ---- R14 High-Speed (> 40 kph) Handbrake / 4WD Clutch-Drop U-Turn Execution ----
    if (slot->mode == PoliceDriveMode::UTurnHandbrake) {
        if (!cfg.enableR14UTurn) {
            slot->mode = PoliceDriveMode::PursuitRoad;
            slot->uturnState = HighSpeedUTurnState{};
        } else {
        Vec3 goalPt{
            playerPose.pos.x + playerPose.vel.x * 0.30f,
            playerPose.pos.y + playerPose.vel.y * 0.30f,
            playerPose.pos.z
        };
        if (distToPlayerCm > 4500.0f && graph.IsLoaded()) {
            int32_t gn = graph.FindNearestAlignedNode(playerPose.pos, playerPose.fwdX, playerPose.fwdY,
                                                      8000.0f, 1200.0f, !offroadAllowed);
            if (gn >= 0) {
                const auto& gNode = graph.Node(gn);
                goalPt = Vec3{ gNode.x, gNode.y, gNode.z };
            }
        }
        float gx = goalPt.x - tel.pose.pos.x;
        float gy = goalPt.y - tel.pose.pos.y;
        float gl = std::sqrt(gx * gx + gy * gy);
        float goalRight = (gl > 1.0f) ? ((gx * tel.pose.rightX + gy * tel.pose.rightY) / gl) : 0.0f;
        float goalFwd = (gl > 1.0f) ? ((gx * tel.pose.fwdX + gy * tel.pose.fwdY) / gl) : -1.0f;
        float headingErrRad = std::atan2(goalRight, goalFwd);

        float prefSign = slot->uturnPreferredSign;
        if (std::fabs(prefSign) < 0.5f) {
            float localR = (playerPose.pos.x - tel.pose.pos.x) * tel.pose.rightX +
                           (playerPose.pos.y - tel.pose.pos.y) * tel.pose.rightY;
            float terrSafe = 1.0f;
            if (!tel.onRoad && slot->offroadNav.scan.valid) {
                float lSafe = slot->offroadNav.scan.terrainSafety[2];
                float rSafe = slot->offroadNav.scan.terrainSafety[6];
                terrSafe = (localR >= 0.0f) ? rSafe : lSafe;
            }
            UTurnDirectionResult recheck = SelectOncomingLaneUTurnDirection(
                tel.onRoad,
                copCorridor.valid ? copCorridor.minLeftCm : -260.0f,
                copCorridor.valid ? copCorridor.maxRightCm : 260.0f,
                slot->whiskers.distCm[1], slot->whiskers.distCm[2],
                localR, offroadAllowed, terrSafe);
            prefSign = recheck.allowHandbrakeUTurn ? recheck.turnSign : ((localR >= 0.0f) ? +1.0f : -1.0f);
            slot->uturnPreferredSign = prefSign;
            slot->uturnChosenCorridorCm = recheck.chosenCorridorCm;
        }
        float oppCorr = (prefSign > 0.0f) ? std::fabs(copCorridor.minLeftCm) : copCorridor.maxRightCm;

        bool is4WDActive = slot->cap.isMuhan ||
                           (slot->cap.isDuro && slot->diffLock.valid && slot->diffLock.activeIdx == slot->diffLock.idx4H) ||
                           (slot->cap.is4WDChassis && !slot->cap.isDuro);

        HighSpeedUTurnInput uIn{};
        uIn.active = true;
        uIn.is4WDActive = is4WDActive;
        uIn.speedCmS = tel.pose.speedCmS;
        uIn.fwdSpeedCmS = tel.pose.fwdSpeedCmS;
        uIn.latSpeedCmS = tel.pose.latSpeedCmS;
        uIn.yawRateRadS = slot->yawRateRadS;
        uIn.headingErrRad = headingErrRad;
        uIn.dotToPlayer = dotToPlayer;
        uIn.preferredTurnSign = prefSign;
        uIn.oppSideClearCm = oppCorr;
        uIn.prevSteer = slot->prevSteer;
        uIn.dt = controlDt;
        uIn.gear = tel.gear;
        uIn.neutralGear = tel.neutralGear;

        HighSpeedUTurnOutput uOut = EvaluateHighSpeedUTurn(slot->uturnState, uIn);
        slot->prevSteer = uOut.steer;
        if (uOut.desiredGear >= 0 && uOut.desiredGear != tel.gear && (nowMs - slot->lastGearCmdMs) >= 300) {
            bridge.SetTransmissionGear(vehicle, uOut.desiredGear);
            slot->lastGearCmdMs = nowMs;
        }
        bridge.WriteVehicleInputs(vehicle, uOut.throttle, uOut.brake, uOut.steer, uOut.handBrake, uOut.clutch);
        slot->holdThrottle = uOut.throttle;
        slot->holdBrake = uOut.brake;
        slot->holdSteer = uOut.steer;
        slot->holdHandBrake = uOut.handBrake;
        slot->holdClutch = uOut.clutch;

        if (uOut.fallbackToReverse) {
            slot->mode = PoliceDriveMode::UTurnReverse;
            slot->reverseTimer = 2.8f;
            slot->jturnState = JTurnReverseState{ 0.0f, 0.0f, 2.8f };
            slot->reverseIsStuckEscape = false;
            slot->reverseSteerSign = -slot->uturnState.turnSign;
            slot->uturnState = HighSpeedUTurnState{};
        } else if (uOut.finished) {
            slot->mode = PoliceDriveMode::PursuitRoad;
            slot->uturnCooldown = 2.5f;
            slot->uturnState = HighSpeedUTurnState{};
        }

        if ((nowMs - slot->lastTraceMs) >= 250) {
            slot->lastTraceMs = nowMs;
            int8_t diffMode = ComputeDiffLockMode(slot->cap, slot->diffLock);
            const char* diffStr = (diffMode == 4) ? "4H" : ((diffMode == 2) ? "2H" : "NA");
            bool brakeFight = (uOut.throttle > 0.05f && uOut.brake > 0.05f) && !(uOut.clutch > 0.5f);
            if (brakeFight) m_brakeFightCount.fetch_add(1, std::memory_order_relaxed);
            TraceLogger::Get().Logf("AI_COP H=%d R=%s M=%s D=%.0fm Spd=%.0f/0 G=%d RPM=%.0f T=%.2f B=%.2f S=%+.2f Rd=%d L=%d Gr=%.1f Pth=0 W=%d UpZ=%.2f Brdg=%d Swarm=%s Box=%s GC=%d/7 Diff=%s%s",
                                    dirSnap.heat, PackRoleName(role), PoliceDriveModeName(slot->mode),
                                    distToPlayerCm * 0.01f, tel.pose.speedCmS * 0.036f,
                                    tel.gear - tel.neutralGear, tel.rpm, uOut.throttle, uOut.brake, uOut.steer,
                                    (int)tel.onRoad, copCorridor.valid ? copCorridor.totalLanes : 0,
                                    slot->gripAware.perceivedMaxLatMs2, slot->lastWhiskerHits,
                                    tel.pose.upZ, (int)tel.isOnBridge,
                                    SwarmStageName(swStage), BoxSlotName(bxSlot),
                                    dirSnap.frontRespawnCount, diffStr,
                                    brakeFight ? " [BRAKE_FIGHT]" : "");
        }
#ifdef AI_DEV_STRESS_TESTER
        if ((nowMs - slot->lastDebugLogMs) >= 50ULL) {
            slot->lastDebugLogMs = nowMs;
            LARGE_INTEGER dbgQpc1{};
            QueryPerformanceCounter(&dbgQpc1);
            uint32_t tickUs = (dbgQpcFreq.QuadPart > 0)
                                  ? (uint32_t)(((dbgQpc1.QuadPart - dbgQpc0.QuadPart) * 1000000ULL) / dbgQpcFreq.QuadPart)
                                  : 0u;
            CopDebugFrame df{};
            df.tsMs = nowMs;
            df.veh = vehicle;
            std::snprintf(df.vehClass, sizeof(df.vehClass), "%s", slot->vehClassName);
            df.role = role;
            df.mode = slot->mode;
            df.pos = tel.pose.pos;
            df.vel = tel.pose.vel;
            df.speedKph = tel.pose.speedCmS * 0.036f;
            df.fwdSpeed = tel.pose.fwdSpeedCmS;
            df.latSpeed = tel.pose.latSpeedCmS;
            df.slipBetaDeg = (tel.pose.fwdSpeedCmS > 200.0f)
                                 ? (std::atan2(tel.pose.latSpeedCmS, tel.pose.fwdSpeedCmS) * kRad2Deg)
                                 : 0.0f;
            df.yawDeg = tel.pose.yawDeg;
            df.yawRateRadS = slot->yawRateRadS;
            df.upZ = tel.pose.upZ;
            df.gear = tel.gear - tel.neutralGear;
            df.neutralGear = tel.neutralGear;
            df.rpm = tel.rpm;
            df.onRoad = tel.onRoad;
            df.isOnBridge = tel.isOnBridge;
            df.waterBodies = tel.waterBodiesCount;
            df.roadId = tel.roadId;
            df.diffLock = ComputeDiffLockMode(slot->cap, slot->diffLock);
            df.perceivedMaxLat = slot->gripAware.perceivedMaxLatMs2;
            df.slipRisk = slot->gripAware.slipRisk;
            df.tickUs = tickUs;
            df.offroadAllowed = offroadAllowed;
            df.offroadCapable = slot->cap.offroadCapable;
            df.steer.corridorMinLeftCm = copCorridor.valid ? copCorridor.minLeftCm : -260.0f;
            df.steer.corridorMaxRightCm = copCorridor.valid ? copCorridor.maxRightCm : 260.0f;
            df.steer.finalSteer = uOut.steer;
            df.steer.aimPoint = goalPt;
            df.limiter.throttle = uOut.throttle;
            df.limiter.brake = uOut.brake;
            df.limiter.handBrake = uOut.handBrake;
            df.limiter.clutch = uOut.clutch;
            df.limiter.offroadAssistZ = dbgOffroadAssistZ;
            std::snprintf(df.limiter.winningLimiter, sizeof(df.limiter.winningLimiter), "UTURN_HB");
            for (int wi = 0; wi < 5; ++wi) df.whiskerDist[(size_t)wi] = slot->whiskers.distCm[(size_t)wi];
            df.uturnPhase = (uint8_t)uOut.phase;
            df.uturnTurnSign = prefSign;
            df.playerPos = playerPose.pos;
            df.playerSpeedKph = playerPose.speedCmS * 0.036f;
            df.distToPlayerCm = distToPlayerCm;
            DrivingDebugger::Get().RecordCopFrame(df, SlotEvictionCount());
        }
#endif
        return true;
        }
    }

    // ---- V7 3-Stage J-Turn Reverse U-Turn & Stuck Escape Execution ----
    if (slot->mode == PoliceDriveMode::UTurnReverse) {
        JTurnReverseInput jIn{};
        jIn.isStuckEscape = slot->reverseIsStuckEscape;
        jIn.gear = tel.gear;
        jIn.neutralGear = tel.neutralGear;
        jIn.fwdSpeedCmS = tel.pose.fwdSpeedCmS;
        jIn.dotToPlayer = dotToPlayer;
        jIn.reverseSteerSign = slot->reverseSteerSign;
        jIn.dt = controlDt;
        JTurnReverseOutput jOut = EvaluateJTurnReverse(slot->jturnState, jIn);
        slot->prevSteer = jOut.steer;
        if (jOut.desiredGear >= 0 && jOut.desiredGear != tel.gear && (nowMs - slot->lastGearCmdMs) >= 260) {
            bridge.SetTransmissionGear(vehicle, jOut.desiredGear, true);
            slot->lastGearCmdMs = nowMs;
            slot->lastCommandedGear = jOut.desiredGear;
            slot->gearHoldTimer = 0.55f;
        }
        bridge.WriteVehicleInputs(vehicle, jOut.throttle, jOut.brake, jOut.steer, 0.0f, 0.0f);
        slot->holdThrottle = jOut.throttle;
        slot->holdBrake = jOut.brake;
        slot->holdSteer = jOut.steer;
        slot->holdHandBrake = 0.0f;
        slot->holdClutch = 0.0f;
        if (jOut.finished) {
            slot->mode = PoliceDriveMode::PursuitRoad;
            slot->stuckTimer = 0.0f;
            slot->reverseTimer = 0.0f;
            slot->reverseIsStuckEscape = false;
            slot->jturnState = JTurnReverseState{};
            slot->uturnCooldown = 3.0f;
        }
        if ((nowMs - slot->lastTraceMs) >= 250) {
            slot->lastTraceMs = nowMs;
            TraceLogger::Get().Logf("UNIT[%s] %s/%s Dist=%.0fm Spd=%.0f/%.0fkph G=%d T=%.2f B=%.2f S=%+.2f JRev=%.2f/%.2fs Dot=%.2f",
                                    slot->vehClassName, PackRoleName(role), PoliceDriveModeName(slot->mode),
                                    distToPlayerCm * 0.01f, velKph, 36.0f, (int)(tel.gear - tel.neutralGear),
                                    jOut.throttle, jOut.brake, jOut.steer,
                                    slot->jturnState.inGearSec, slot->jturnState.totalSec, dotToPlayer);
        }
        return true;
    }

    // ---- Standard / Tactical Steering & Longitudinal Control ----
    auto& learner = SuspectLearner::Get();
    Vec3 aimPoint = tel.pose.pos;
    float roadTanX = tel.pose.fwdX, roadTanY = tel.pose.fwdY;
    bool hasRoadTan = false;
    float crossTrackErrCm = 0.0f;
    float targetSpeedCmS = 1500.0f;
    float upcomingCurvature = 0.0f;
    float signedCurvature = 0.0f;

    bool reversing = (slot->mode == PoliceDriveMode::UTurnReverse);
    bool inRamPush = false;
    bool pinStopBypass = false;
    bool forceBrakeActive = false;
    float forcedBrakeVal = 0.0f;
    bool straightSteerClamp = false;
    uint8_t curContactAction = 0;
    bool allowAlliedOvertake = (tel.onRoad && !reversing && swSlot == SwarmSlot::None &&
                               bxSlot == BoxSlot::None && distToPlayerCm > 2000.0f);

    float heatMaxSpd = (4300.0f + dirSnap.heat * 440.0f) * ClampF((float)cfg.aggressionScale, 0.7f, 1.35f);
    if (heatMaxSpd > 6500.0f) heatMaxSpd = 6500.0f;
    float capMaxSpd = (std::min)(heatMaxSpd, slot->cap.maxPursuitSpeedCmS);
    float gripMult = ComputeEffectiveGripMultiplier(slot->cap, tel.onRoad, cfg.pavedGripBoostPct);
    float trafficMaxSpdCmS = (trafficAvoid.threatFound && trafficAvoid.mustBrake) ? trafficAvoid.maxSafeSpeedCmS : 1e6f;

    float dbgRoadLimitCapKph = 999.0f;
    float dbgLookaheadBrakeCapKph = 999.0f;
    float dbgJunctionCapKph = 999.0f;
    float dbgSlipCapKph = 999.0f;
    float dbgTrafficTTCCapKph = (trafficAvoid.threatFound && trafficAvoid.mustBrake)
                                    ? (trafficAvoid.maxSafeSpeedCmS * 0.036f)
                                    : 999.0f;
    bool dbgIsJunctionAhead = false;
    bool dbgTrailUsed = false;
    int32_t dbgCurNode = -1;

    // Helper: follow A* road path with R3 Frenet CTE, 250 m heading-prepended junction braking, and unified speed cap
    auto followRoadPathTo = [&](Vec3 goalWorldPos, float maxPursuitSpdCmS, bool alignGoalToPlayer) {
        bool pavedOnly = !offroadAllowed;
        if (!graph.IsLoaded()) {
            aimPoint = goalWorldPos;
            targetSpeedCmS = maxPursuitSpdCmS * 0.7f;
            return;
        }
        int remNodes = slot->path.valid ? (slot->path.count - slot->path.cursor) : 0;
        float remArcCm = 0.0f;
        if (slot->path.valid && remNodes >= 2) {
            for (int k = slot->path.cursor; k + 1 < slot->path.count; ++k) {
                const auto& a = graph.Node(slot->path.nodes[(size_t)k]);
                const auto& b = graph.Node(slot->path.nodes[(size_t)(k + 1)]);
                remArcCm += std::hypot(b.x - a.x, b.y - a.y);
            }
        }
        bool urgentReplan = (!slot->path.valid || remNodes <= 2 || remArcCm < 8000.0f);
        uint64_t replanIntervalMs = director.IsOverBudgetThrottled()
                                        ? 1400ULL
                                        : ((distToPlayerCm <= 6000.0f) ? 300ULL : 700ULL);
        int frameBudget = urgentReplan ? 4 : 2;
        if ((urgentReplan || (nowMs - slot->lastReplanMs) >= replanIntervalMs) &&
            m_frameReplans.fetch_add(1, std::memory_order_relaxed) < frameBudget) {
            RoadPath candidate{};
            bool found = graph.FindPathRobust(
                tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                goalWorldPos, hasPlayer ? playerPose.fwdX : tel.pose.fwdX,
                hasPlayer ? playerPose.fwdY : tel.pose.fwdY,
                (tel.pose.speedCmS > 550.0f),
                (alignGoalToPlayer && hasPlayer && playerPose.speedCmS > 400.0f),
                true, candidate, 16384, pavedOnly);
            if (found && IsReplanPathUsable(graph, candidate, tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY, tel.pose.speedCmS)) {
                slot->path = candidate;
            }
            slot->lastReplanMs = nowMs;
        }
        if (slot->path.valid && (slot->path.count - slot->path.cursor) < 6) {
            graph.ExtendPathAhead(slot->path, 6, 22000.0f, true, pavedOnly);
        }

        if (slot->path.valid && slot->path.count >= 2) {
            // R3: Tighter waypoint pop radius 550 cm
            while (slot->path.cursor + 1 < slot->path.count) {
                const auto& wn = graph.Node(slot->path.nodes[(size_t)slot->path.cursor]);
                float wx = wn.x - tel.pose.pos.x;
                float wy = wn.y - tel.pose.pos.y;
                float wdist = std::sqrt(wx * wx + wy * wy);
                float wdot = wx * tel.pose.fwdX + wy * tel.pose.fwdY;
                if (wdist < 550.0f || (wdist < 1400.0f && wdot < 0.0f)) {
                    ++slot->path.cursor;
                } else {
                    break;
                }
            }

            if ((slot->path.count - slot->path.cursor) < 6) {
                graph.ExtendPathAhead(slot->path, 6, 22000.0f, true, pavedOnly);
            }

            // V4: Invalidate exhausted 1-node stub if we already passed/reached the final node
            if (slot->path.cursor + 1 >= slot->path.count) {
                const auto& lastN = graph.Node(slot->path.nodes[(size_t)(slot->path.count - 1)]);
                float ldx = lastN.x - tel.pose.pos.x;
                float ldy = lastN.y - tel.pose.pos.y;
                float ldist = std::hypot(ldx, ldy);
                float ldot = ldx * tel.pose.fwdX + ldy * tel.pose.fwdY;
                if (ldist < 600.0f || ldot < 0.0f) {
                    slot->path.Clear();
                }
            }
        }

        if (slot->path.valid && slot->path.count >= 2) {

            int32_t remIndices[32]{};
            int rawCnt = 0;
            for (int k = slot->path.cursor; k < slot->path.count && rawCnt < 32; ++k) {
                remIndices[rawCnt++] = slot->path.nodes[(size_t)k];
            }

            Vec3 hermPts[48]{};
            uint8_t hermJunc[48]{};
            int hermCnt = graph.SubdivideHermitePath(remIndices, rawCnt, hermPts, hermJunc, 48, 1200.0f);

            const auto& curW = graph.Node(slot->path.nodes[(size_t)slot->path.cursor]);
            dbgCurNode = slot->path.nodes[(size_t)slot->path.cursor];

            if (hermCnt >= 2) {
                float dummyCte = 0.0f, segTanX = 1.0f, segTanY = 0.0f;
                ComputePolylineMetrics(hermPts, hermCnt, tel.pose.pos,
                                       signedCurvature, upcomingCurvature, dummyCte, segTanX, segTanY);

                // R3: Tighter curvature-scaled Pure Pursuit lookahead
                float lookaheadCm = ClampF(600.0f + tel.pose.speedCmS * 0.34f, 600.0f, 2200.0f) *
                                    ClampF(1.0f - upcomingCurvature * 16.0f, 0.55f, 1.0f);
                int aimLocal = 0;
                float acc = 0.0f;
                while (aimLocal + 1 < hermCnt && acc < lookaheadCm) {
                    float dx = hermPts[aimLocal + 1].x - hermPts[aimLocal].x;
                    float dy = hermPts[aimLocal + 1].y - hermPts[aimLocal].y;
                    acc += std::sqrt(dx * dx + dy * dy);
                    ++aimLocal;
                }
                aimPoint = hermPts[aimLocal];
                roadTanX = segTanX;
                roadTanY = segTanY;
                hasRoadTan = true;
                crossTrackErrCm = dummyCte;
            } else {
                aimPoint = Vec3{ curW.x, curW.y, curW.z };
                float tl = std::hypot(curW.dx, curW.dy);
                if (tl > 0.5f) {
                    float sgn = ((curW.dx * tel.pose.fwdX + curW.dy * tel.pose.fwdY) < 0.0f) ? -1.0f : 1.0f;
                    roadTanX = (curW.dx / tl) * sgn;
                    roadTanY = (curW.dy / tl) * sgn;
                    hasRoadTan = true;
                } else {
                    hasRoadTan = false;
                }
                crossTrackErrCm = 0.0f;
            }

            // Two-pass minimum-time velocity profiler over pure Hermite spline (no heading-prepended kink)
            float baseLat = tel.onRoad ? (std::min)(slot->gripAware.perceivedMaxLatMs2, slot->cap.aLatMaxMs2)
                                       : (slot->gripAware.perceivedMaxLatMs2 * 0.85f);
            float aLat = baseLat * gripMult;
            float learnedBrk = (std::min)(slot->gripAware.perceivedMaxBrakeMs2, slot->cap.aBrakeMaxMs2);
            float aBrk = tel.onRoad ? learnedBrk : (learnedBrk * 0.80f);
            float juncCapCmS = 1e6f;
            float brakeCapCmS = ComputeLookaheadBrakeTargetSpeed(hermPts, hermCnt, tel.pose.pos, aLat, aBrk, hermJunc, &juncCapCmS);
            if (hermCnt < 3) {
                // Blind-horizon fail-safe: scan road graph ahead or cap at 55 kph
                Vec3 aheadPts[16]{};
                int aCnt = graph.CollectAheadRoadPoints(tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                                                        12000.0f, aheadPts, 16, pavedOnly);
                if (aCnt >= 3) {
                    float aBrkCap = ComputeLookaheadBrakeTargetSpeed(aheadPts, aCnt, tel.pose.pos, aLat, aBrk);
                    brakeCapCmS = (std::min)(brakeCapCmS, aBrkCap);
                } else {
                    brakeCapCmS = (std::min)(brakeCapCmS, tel.onRoad ? 2800.0f : 1800.0f);
                }
            }
            float slipSafeSpd = ComputeSlipAwareSpeedLimitCmS(slot->gripAware, upcomingCurvature,
                                                              std::fabs(slot->prevSteer), tel.onRoad, tel.pose.speedCmS);
            for (int jc = 0; jc < hermCnt && jc < 16; ++jc) {
                if (hermJunc[jc] != 0) { dbgIsJunctionAhead = true; break; }
            }
            dbgRoadLimitCapKph = ClampF((std::max)(curW.speedLimitCmS * 1.85f, 2800.0f), 2200.0f, slot->cap.maxPursuitSpeedCmS) * 0.036f;
            if (brakeCapCmS < 1e5f) dbgLookaheadBrakeCapKph = brakeCapCmS * 0.036f;
            if (juncCapCmS < 1e5f) dbgJunctionCapKph = juncCapCmS * 0.036f;
            if (slipSafeSpd < 1e5f) dbgSlipCapKph = slipSafeSpd * 0.036f;
            targetSpeedCmS = ComputeEffectivePursuitSpeedCap(
                curW.speedLimitCmS, false, 0.0f,
                maxPursuitSpdCmS, slot->cap.maxPursuitSpeedCmS,
                brakeCapCmS, slipSafeSpd, false, trafficMaxSpdCmS);
        } else {
            int32_t alignN = graph.FindNearestAlignedNode(tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                                                          6000.0f, 1500.0f, pavedOnly);
            if (alignN >= 0) {
                int32_t aheadN = graph.PredictAheadNode(alignN, tel.pose.fwdX, tel.pose.fwdY, 2000.0f, true, pavedOnly);
                const auto& an = graph.Node(aheadN >= 0 ? aheadN : alignN);
                aimPoint = Vec3{ an.x, an.y, an.z };
                roadTanX = an.dx; roadTanY = an.dy;
                hasRoadTan = true;
                targetSpeedCmS = (std::min)(maxPursuitSpdCmS, 3600.0f);
            } else {
                aimPoint = goalWorldPos;
                targetSpeedCmS = tel.onRoad ? (std::min)(maxPursuitSpdCmS, 2600.0f) : 1800.0f;
            }
        }
    };

    // Helper: P5 80 m road-ahead curvature scan when path is empty/stale
    auto sampleAheadRoadCurvature80m = [&]() {
        if (!graph.IsLoaded()) return;
        Vec3 aheadPts[16]{};
        int cnt = graph.CollectAheadRoadPoints(tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                                               8000.0f, aheadPts, 16, !offroadAllowed);
        if (cnt >= 3) {
            float dummyCte = 0.0f, dtx = 1.0f, dty = 0.0f;
            ComputePolylineMetrics(aheadPts, cnt, tel.pose.pos,
                                   signedCurvature, upcomingCurvature, dummyCte, dtx, dty);
        }
    };

    // Helper: R14 Offroad Polar VFH wrapper
    auto routeOffroadVFH = [&](Vec3 offGoal, float offMaxSpd, bool isRecovery) {
        if (isRecovery && graph.IsLoaded()) {
            Vec3 rePos{}; float rtx = 1.0f, rty = 0.0f;
            if (SelectBestRoadReentry(graph, slot->offroadNav.scan,
                                      tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                                      tel.pose.rightX, tel.pose.rightY,
                                      playerPose.pos, hasPlayer, rePos, rtx, rty)) {
                offGoal = rePos;
            }
        }
        OffroadSteeringResult vfh = SolveOffroadPolarSteering(
            slot->offroadNav.scan, tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
            tel.pose.rightX, tel.pose.rightY, offGoal,
            slot->offroadNav.prevChosenAngleDeg, slot->offroadNav.hasPrevAngle, offMaxSpd);
        if (vfh.needReverseEscape && slot->uturnCooldown <= 0.0f) {
            slot->mode = PoliceDriveMode::UTurnReverse;
            slot->reverseTimer = 2.2f;
            slot->jturnState = JTurnReverseState{ 0.0f, 0.0f, 2.2f };
            slot->reverseSteerSign = vfh.reverseSteerSign;
            reversing = true;
            aimPoint = Vec3{
                tel.pose.pos.x - tel.pose.fwdX * 800.0f + tel.pose.rightX * (slot->reverseSteerSign * 800.0f),
                tel.pose.pos.y - tel.pose.fwdY * 800.0f + tel.pose.rightY * (slot->reverseSteerSign * 800.0f),
                tel.pose.pos.z
            };
        } else {
            slot->offroadNav.prevChosenAngleDeg = vfh.chosenAngleDeg;
            slot->offroadNav.hasPrevAngle = true;
            aimPoint = vfh.aimPoint;
            targetSpeedCmS = vfh.recommendedSpeedCmS;
            hasRoadTan = false;
        }
    };

    // Helper: Clamp aimPoint inside paved road deck when offroadAllowed == false
    auto clampAimPointToRoadDeck = [&](Vec3& pt) {
        if (offroadAllowed || !graph.IsLoaded()) return;
        if (graph.IsOnRoadDeck(pt, 1400.0f, 320.0f, true, 420.0f)) return;
        int32_t clampN = graph.FindNearestNode(pt, 3000.0f, 3.0f, true);
        if (clampN >= 0) {
            const auto& cn = graph.Node(clampN);
            pt.x = cn.x;
            pt.y = cn.y;
            pt.z = cn.z;
        } else if (copCorridor.valid) {
            float adx = pt.x - tel.pose.pos.x;
            float ady = pt.y - tel.pose.pos.y;
            float aFwd = adx * tel.pose.fwdX + ady * tel.pose.fwdY;
            float aLat = ClampLateralOffsetToCorridor(adx * tel.pose.rightX + ady * tel.pose.rightY,
                                                      copCorridor.minLeftCm, copCorridor.maxRightCm, false);
            pt.x = tel.pose.pos.x + tel.pose.fwdX * aFwd + tel.pose.rightX * aLat;
            pt.y = tel.pose.pos.y + tel.pose.fwdY * aFwd + tel.pose.rightY * aLat;
        }
    };

    if (reversing) {
        aimPoint = Vec3{
            tel.pose.pos.x - tel.pose.fwdX * 800.0f + tel.pose.rightX * (slot->reverseSteerSign * 800.0f),
            tel.pose.pos.y - tel.pose.fwdY * 800.0f + tel.pose.rightY * (slot->reverseSteerSign * 800.0f),
            tel.pose.pos.z
        };
    } else if (swSlot != SwarmSlot::None) {
        // ---- R14 High-Speed Swarm Execution ----
        slot->mode = (swSlot == SwarmSlot::Front) ? PoliceDriveMode::SwarmFront
                   : ((swSlot == SwarmSlot::Left) ? PoliceDriveMode::SwarmLeft
                   : ((swSlot == SwarmSlot::Right) ? PoliceDriveMode::SwarmRight
                                                   : PoliceDriveMode::SwarmRear));
        sampleAheadRoadCurvature80m();
        if (swStage == SwarmStage::Forming) {
            slot->swarmBrakeRampSec = 0.0f;
            float targetLong = 0.0f, targetLat = 0.0f;
            if (swSlot == SwarmSlot::Front) {
                targetLong = +750.0f;
                float openRight = playerCorridor.maxRightCm;
                float openLeft = std::fabs(playerCorridor.minLeftCm);
                targetLat = (longLeadCm < 200.0f) ? ((openRight >= openLeft) ? +260.0f : -260.0f) : 0.0f;
            } else if (swSlot == SwarmSlot::Left) {
                targetLong = +50.0f; targetLat = -250.0f;
            } else if (swSlot == SwarmSlot::Right) {
                targetLong = +50.0f; targetLat = +250.0f;
            } else {
                targetLong = -650.0f; targetLat = 0.0f;
            }
            targetLat = ClampLateralOffsetToCorridor(targetLat, playerCorridor.minLeftCm,
                                                      playerCorridor.maxRightCm, offroadAllowed);
            aimPoint = Vec3{
                playerPose.pos.x + playerPose.vel.x * 0.22f + playerPose.fwdX * targetLong + playerPose.rightX * targetLat,
                playerPose.pos.y + playerPose.vel.y * 0.22f + playerPose.fwdY * targetLong + playerPose.rightY * targetLat,
                playerPose.pos.z
            };
            clampAimPointToRoadDeck(aimPoint);
            roadTanX = playerPose.fwdX; roadTanY = playerPose.fwdY;
            hasRoadTan = true;
            float speedBonus = (swSlot == SwarmSlot::Front) ? 1400.0f : ((swSlot == SwarmSlot::Rear) ? 500.0f : 950.0f);
            targetSpeedCmS = ClampF(playerPose.speedCmS + speedBonus, 2200.0f, capMaxSpd);

            // Guarded SwarmFront / door-boxer power boost (P5 curvature < 0.008 rad/m)
            bool boostSlot = (swSlot == SwarmSlot::Front) ||
                             ((swSlot == SwarmSlot::Left || swSlot == SwarmSlot::Right) && distToPlayerCm > 800.0f);
            if (boostSlot && std::fabs(slot->prevSteer) < 0.35f &&
                std::fabs(tel.pose.latSpeedCmS) < 0.22f * (std::max)(tel.pose.fwdSpeedCmS, 200.0f) &&
                std::fabs(slot->yawRateRadS) < 0.65f && upcomingCurvature < 0.008f &&
                avoid.centerObstacleCm > 1500.0f) {
                float deficit = ClampF((targetSpeedCmS - tel.pose.fwdSpeedCmS) / 1000.0f, 0.0f, 1.0f);
                float boostAccel = 350.0f + deficit * 200.0f;
                bridge.AddVehicleAccelForce(vehicle, Vec3{
                    tel.pose.fwdX * boostAccel,
                    tel.pose.fwdY * boostAccel,
                    -294.0f // +0.30 g stabilizing downforce while boosting
                });
            }
            if (!tel.onRoad && !tel.isOnBridge) {
                routeOffroadVFH(aimPoint, targetSpeedCmS, false);
            }
        } else if (swStage == SwarmStage::BrakeSlam) {
            slot->swarmBrakeRampSec = (std::min)(0.30f, slot->swarmBrakeRampSec + controlDt);
            bool slamUnit = (swSlot == SwarmSlot::Front) || (distToPlayerCm <= 500.0f);
            if (slamUnit) {
                aimPoint = Vec3{ tel.pose.pos.x + tel.pose.fwdX * 1500.0f,
                                 tel.pose.pos.y + tel.pose.fwdY * 1500.0f, tel.pose.pos.z };
                targetSpeedCmS = 0.0f;
                forceBrakeActive = true;
                forcedBrakeVal = ClampF(0.85f + 0.15f * (slot->swarmBrakeRampSec / 0.30f), 0.85f, 1.0f);
                straightSteerClamp = true;
            } else {
                aimPoint = Vec3{
                    playerPose.pos.x - playerPose.fwdX * 220.0f,
                    playerPose.pos.y - playerPose.fwdY * 220.0f,
                    playerPose.pos.z
                };
                targetSpeedCmS = ClampF(playerPose.speedCmS + 600.0f, 1400.0f, capMaxSpd);
            }
        } else { // SwarmStage::FullStopHold
            if (!swHasRear && swSlot != SwarmSlot::Rear && distToPlayerCm <= 1200.0f) {
                // Immediately shift to Reverse to push/block backward escape!
                reversing = true;
                slot->reverseSteerSign = 0.0f;
                aimPoint = Vec3{ tel.pose.pos.x - tel.pose.fwdX * 800.0f,
                                 tel.pose.pos.y - tel.pose.fwdY * 800.0f, tel.pose.pos.z };
                straightSteerClamp = true;
            } else {
                aimPoint = Vec3{ tel.pose.pos.x + tel.pose.fwdX * 1200.0f,
                                 tel.pose.pos.y + tel.pose.fwdY * 1200.0f, tel.pose.pos.z };
                targetSpeedCmS = 0.0f;
                forceBrakeActive = true;
                forcedBrakeVal = 1.0f;
                straightSteerClamp = true;
            }
        }
    } else if (bxSlot != BoxSlot::None) {
        // ---- R14 Low-Speed Boxing Execution ----
        LowSpeedBoxInput bxIn{};
        bxIn.slot = bxSlot;
        bxIn.copPos = tel.pose.pos;
        bxIn.playerPos = playerPose.pos;
        bxIn.playerFwdX = playerPose.fwdX; bxIn.playerFwdY = playerPose.fwdY;
        bxIn.playerRightX = playerPose.rightX; bxIn.playerRightY = playerPose.rightY;
        bxIn.playerFwdSpeedCmS = playerPose.fwdSpeedCmS;
        bxIn.playerLatSpeedCmS = playerPose.latSpeedCmS;
        bxIn.maxPursuitSpeedCmS = capMaxSpd;
        bxIn.corridorMinLeftCm = playerCorridor.minLeftCm;
        bxIn.corridorMaxRightCm = playerCorridor.maxRightCm;
        bxIn.offroadAllowed = offroadAllowed;
        bxIn.frontRearEngaged = (distToPlayerCm < 750.0f);

        LowSpeedBoxOutput bxOut = EvaluateLowSpeedBoxTactic(bxIn);
        slot->mode = bxOut.driveMode;
        aimPoint = bxOut.aimPoint;
        clampAimPointToRoadDeck(aimPoint);
        targetSpeedCmS = bxOut.targetSpeedCmS;
        if (bxOut.holdFullBrake) {
            forceBrakeActive = true;
            forcedBrakeVal = 1.0f;
        } else if (bxOut.reverseToBlock) {
            reversing = true;
            slot->reverseSteerSign = 0.0f;
        } else if (bxOut.pinForward && (playerPose.speedCmS * 0.036f) < 3.0f && distToPlayerCm < 650.0f) {
            pinStopBypass = true;
        } else if (!tel.onRoad && !tel.isOnBridge) {
            routeOffroadVFH(aimPoint, targetSpeedCmS, false);
        }
    } else {
        // ---- R3 Strict Road-Sticking & Offroad Recovery ----
        bool usedOffroadVFH = false;
        if (!tel.onRoad && !tel.isOnBridge) {
            if (!offroadAllowed && graph.IsLoaded()) {
                int32_t nearPaved = graph.FindNearestNode(tel.pose.pos, 25000.0f, 2.5f, true);
                float offD = 1e6f;
                if (nearPaved >= 0) {
                    const auto& rn = graph.Node(nearPaved);
                    offD = std::hypot(rn.x - tel.pose.pos.x, rn.y - tel.pose.pos.y);
                }
                if (offD > 450.0f) slot->offroadNav.inRoadReentryMode = true;
                else if (offD < 220.0f) slot->offroadNav.inRoadReentryMode = false;
            } else {
                slot->offroadNav.inRoadReentryMode = false;
            }

            if (offroadAllowed || slot->offroadNav.inRoadReentryMode) {
                Vec3 offGoal = playerPose.pos;
                float offMaxSpd = 2800.0f;
                if (slot->offroadNav.inRoadReentryMode && graph.IsLoaded()) {
                    slot->mode = PoliceDriveMode::OffroadRecovery;
                    offMaxSpd = 1800.0f; // R3: <= 1800 cm/s return onto paved road
                } else {
                    slot->mode = PoliceDriveMode::PursuitDirect;
                    Vec3 trailAim{}; float trailSpd = 0.0f, ttx = 1.0f, tty = 0.0f;
                    float lookCm = ClampF(1000.0f + tel.pose.speedCmS * 0.40f, 1000.0f, 2400.0f);
                    if (cfg.enableBreadcrumbs && distToPlayerCm > 1800.0f && distToPlayerCm < 20000.0f &&
                        learner.FindTrailLookahead(tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                                                   lookCm, trailAim, trailSpd, ttx, tty,
                                                   !offroadAllowed, &graph)) {
                        offGoal = trailAim;
                        offMaxSpd = ClampF((std::max)(trailSpd * 1.10f + 300.0f, 2200.0f), 1800.0f, 3400.0f);
                    } else {
                        float leadS = ClampF(distToPlayerCm / 2200.0f, 0.10f, 0.40f);
                        offGoal = Vec3{
                            playerPose.pos.x + playerPose.vel.x * leadS,
                            playerPose.pos.y + playerPose.vel.y * leadS,
                            playerPose.pos.z
                        };
                        offMaxSpd = ClampF(playerPose.speedCmS + 550.0f, 2000.0f, (std::min)(3400.0f, capMaxSpd));
                    }
                }
                routeOffroadVFH(offGoal, offMaxSpd, slot->offroadNav.inRoadReentryMode);
                usedOffroadVFH = true;
            }
        }

        // ---- R8 Oncoming Lane Block & Heavy Rhino Divebomb ----
        float hDot = tel.pose.fwdX * playerPose.fwdX + tel.pose.fwdY * playerPose.fwdY;
        float closingSpeedCmS = std::fabs(tel.pose.fwdSpeedCmS) + std::fabs(playerPose.fwdSpeedCmS);
        bool hasNonSuspectObs5m = (wFiltered.distCm[0] < 500.0f) ||
                                  (trafficAvoid.threatFound && trafficAvoid.closestAheadCm < 500.0f);
        bool handledOncoming = false;

        if (cfg.enableR8OncomingBlock && !usedOffroadVFH && tel.onRoad && hDot < -0.45f && longLeadCm > 0.0f) {
            if (slot->cap.isHeavyRhino && distToPlayerCm < 8500.0f) {
                handledOncoming = true;
                slot->mode = PoliceDriveMode::PursuitDirect;
                float tImpact = ClampF(distToPlayerCm / (std::max)(closingSpeedCmS, 1200.0f), 0.0f, 0.40f);
                aimPoint = (distToPlayerCm < 1500.0f)
                               ? playerPose.pos
                               : Vec3{ playerPose.pos.x + playerPose.vel.x * tImpact,
                                       playerPose.pos.y + playerPose.vel.y * tImpact,
                                       playerPose.pos.z };
                targetSpeedCmS = capMaxSpd;
                inRamPush = !hasNonSuspectObs5m;
            } else if (!slot->cap.isHeavyRhino) {
                float turnInDistCm = ClampF((std::max)(4000.0f, closingSpeedCmS * 1.15f), 4000.0f, 8000.0f);
                bool safetyVeto = (wFiltered.distCm[0] < 1500.0f) ||
                                  (trafficAvoid.threatFound && trafficAvoid.closestAheadCm < 2500.0f);
                if (distToPlayerCm <= turnInDistCm && !safetyVeto) {
                    handledOncoming = true;
                    slot->mode = PoliceDriveMode::PursuitDirect;
                    Vec3 lanePt{
                        playerPose.pos.x + playerPose.vel.x * 0.45f + playerPose.fwdX * 1200.0f,
                        playerPose.pos.y + playerPose.vel.y * 0.45f + playerPose.fwdY * 1200.0f,
                        playerPose.pos.z
                    };
                    float latRel = (lanePt.x - tel.pose.pos.x) * tel.pose.rightX +
                                   (lanePt.y - tel.pose.pos.y) * tel.pose.rightY;
                    float safeLat = ClampLateralOffsetToCorridor(latRel, copCorridor.minLeftCm,
                                                                 copCorridor.maxRightCm, false);
                    aimPoint = Vec3{
                        tel.pose.pos.x + tel.pose.fwdX * 1500.0f + tel.pose.rightX * safeLat,
                        tel.pose.pos.y + tel.pose.fwdY * 1500.0f + tel.pose.rightY * safeLat,
                        tel.pose.pos.z
                    };
                    float latToPlayer = std::fabs((playerPose.pos.x - tel.pose.pos.x) * tel.pose.rightX +
                                                  (playerPose.pos.y - tel.pose.pos.y) * tel.pose.rightY);
                    if (latToPlayer < 180.0f && distToPlayerCm < 2200.0f) {
                        targetSpeedCmS = 0.0f;
                        forceBrakeActive = true;
                        forcedBrakeVal = 0.85f;
                    } else {
                        targetSpeedCmS = ClampF(capMaxSpd * 0.75f, 1800.0f, 3400.0f);
                    }
                }
            }
        }

        if (usedOffroadVFH || handledOncoming) {
            // Already handled cleanly
        } else if (sameDirLeadChase && !slot->cap.isHeavyRhino && tel.onRoad) {
            // V7: Spawned/relocated ahead moving same direction -> cruise forward until player passes or reverses
            slot->mode = PoliceDriveMode::PursuitRoad;
            Vec3 cruiseGoal{
                tel.pose.pos.x + tel.pose.fwdX * 14000.0f,
                tel.pose.pos.y + tel.pose.fwdY * 14000.0f,
                tel.pose.pos.z
            };
            if (graph.IsLoaded()) {
                int32_t copN = graph.FindNearestAlignedNode(tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                                                            6000.0f, 1500.0f, !offroadAllowed);
                if (copN >= 0) {
                    int32_t fwdN = graph.PredictAheadNode(copN, tel.pose.fwdX, tel.pose.fwdY,
                                                          16000.0f, true, !offroadAllowed);
                    if (fwdN >= 0) {
                        const auto& fn = graph.Node(fwdN);
                        cruiseGoal = Vec3{ fn.x, fn.y, fn.z };
                    }
                }
            }
            float cruiseSpd = ClampF(playerPose.fwdSpeedCmS * 0.72f, 1100.0f, capMaxSpd * 0.78f);
            followRoadPathTo(cruiseGoal, cruiseSpd, false);
        } else if (!dirSnap.hasLOS && dirSnap.hasLastSeen) {
            slot->mode = PoliceDriveMode::PursuitRoad;
            Vec3 searchGoal = dirSnap.lastSeenPos;
            if (role != PackRole::LeadTailPIT && graph.IsLoaded()) {
                int32_t lsNode = graph.FindNearestNode(dirSnap.lastSeenPos, 10000.0f, 3.0f, !offroadAllowed);
                int32_t fanNode = graph.PredictAheadNode(lsNode, playerPose.fwdX, playerPose.fwdY,
                                                         12000.0f, true, !offroadAllowed);
                if (fanNode >= 0) {
                    const auto& fn = graph.Node(fanNode);
                    searchGoal = Vec3{ fn.x, fn.y, fn.z };
                }
            }
            followRoadPathTo(searchGoal, capMaxSpd * 0.85f, false);
        } else if (role == PackRole::OffroadHunter) {
            slot->mode = PoliceDriveMode::PursuitDirect;
            float leadS = ClampF(distToPlayerCm / 2200.0f, 0.10f, 0.45f);
            aimPoint = Vec3{
                playerPose.pos.x + playerPose.vel.x * leadS,
                playerPose.pos.y + playerPose.vel.y * leadS,
                playerPose.pos.z
            };
            sampleAheadRoadCurvature80m();
            targetSpeedCmS = ClampF(playerPose.speedCmS + 550.0f, 2000.0f, (std::min)(3600.0f, capMaxSpd));
        } else if (((role == PackRole::Interceptor && distToPlayerCm > 4200.0f) ||
                    ((role == PackRole::FlankerLeft || role == PackRole::FlankerRight) && distToPlayerCm > 12000.0f)) &&
                   graph.IsLoaded()) {
            slot->mode = PoliceDriveMode::PursuitRoad;
            int32_t ambushNode = learner.FindAheadHotspot(graph, playerPose.pos, playerPose.fwdX, playerPose.fwdY);
            if (ambushNode < 0) {
                int32_t pNode = graph.FindNearestAlignedNode(playerPose.pos, playerPose.fwdX, playerPose.fwdY,
                                                             8000.0f, 1000.0f, true);
                float estInterceptSec = ClampF(distToPlayerCm / (std::max)(capMaxSpd * 0.72f, 1800.0f), 3.0f, 9.0f);
                float etaLookaheadCm = ClampF(playerPose.speedCmS * estInterceptSec, 10000.0f, 28000.0f);
                ambushNode = graph.PredictAheadNode(pNode, playerPose.fwdX, playerPose.fwdY, etaLookaheadCm, true, true);
            }
            Vec3 goal = playerPose.pos;
            if (ambushNode >= 0) {
                const auto& an = graph.Node(ambushNode);
                goal = Vec3{ an.x, an.y, an.z };
            }
            followRoadPathTo(goal, capMaxSpd, false);
        } else if (role == PackRole::HeavyRhino && distToPlayerCm > 5500.0f) {
            slot->mode = PoliceDriveMode::PursuitRoad;
            followRoadPathTo(playerPose.pos, capMaxSpd * 0.95f, false);
        } else {
            // R4 Aggressive Close-In / Ram / PIT / Pin (< 55 m with LOS) OR Trail/Road pursuit
            PursuitContactInput pcIn{};
            pcIn.inPursuit = true;
            pcIn.isHeavyRhino = slot->cap.isHeavyRhino;
            pcIn.heat = dirSnap.heat;
            pcIn.role = role;
            pcIn.unitPhase = (uint32_t)((nowMs / 1500ULL) + slot->unitSeed);
            pcIn.distToPlayerCm = distToPlayerCm;
            pcIn.dotToPlayer = dotToPlayer;
            pcIn.playerSpeedCmS = playerPose.speedCmS;
            pcIn.maxPursuitSpeedCmS = capMaxSpd;
            pcIn.corridorMinLeftCm = playerCorridor.minLeftCm;
            pcIn.corridorMaxRightCm = playerCorridor.maxRightCm;
            pcIn.offroadAllowed = offroadAllowed;
            pcIn.hasNonSuspectObstacle5m = hasNonSuspectObs5m;
            pcIn.hasLOS = slot->lastLOS;
            pcIn.longLeadCm = longLeadCm;
            pcIn.playerLatSpeedCmS = playerPose.latSpeedCmS;

            PursuitContactOutput pcOut = EvaluatePursuitContactTactic(pcIn);
            curContactAction = (uint8_t)pcOut.action;
            bool chordSafe = true;
            if (pcOut.action != PursuitContactAction::None) {
                if (slot->cap.isHeavyRhino && distToPlayerCm < 1500.0f) {
                    aimPoint = playerPose.pos;
                } else {
                    aimPoint = Vec3{
                        playerPose.pos.x + playerPose.vel.x * pcOut.leadSec +
                            playerPose.fwdX * pcOut.longOffsetCm + playerPose.rightX * pcOut.latOffsetCm,
                        playerPose.pos.y + playerPose.vel.y * pcOut.leadSec +
                            playerPose.fwdY * pcOut.longOffsetCm + playerPose.rightY * pcOut.latOffsetCm,
                        playerPose.pos.z
                    };
                }
                clampAimPointToRoadDeck(aimPoint);
                sampleAheadRoadCurvature80m();
                if (!offroadAllowed && pcOut.action == PursuitContactAction::CloseIn &&
                    distToPlayerCm > 1400.0f && graph.IsLoaded() &&
                    (!graph.IsChordOnRoadDeck(tel.pose.pos, aimPoint, true) || upcomingCurvature > 0.012f)) {
                    chordSafe = false;
                }
            }
            if (pcOut.action != PursuitContactAction::None && chordSafe) {
                slot->mode = PoliceDriveMode::PursuitDirect;
                roadTanX = playerPose.fwdX; roadTanY = playerPose.fwdY;
                hasRoadTan = (playerPose.speedCmS > 300.0f);
                inRamPush = pcOut.inRamPush;
                pinStopBypass = pcOut.pinStopDirectBypass;

                float brakeCapCmS = 1e6f;
                float juncCapCmS = 1e6f;
                if (!inRamPush && !pinStopBypass && pcOut.action == PursuitContactAction::CloseIn) {
                    // Cache CloseIn A* at 5 Hz (or on node change) to avoid 60 Hz CPU spikes tripping over-budget throttle
                    bool needCloseInReplan = (slot->closeInCount < 2 || (nowMs - slot->lastCloseInAStarMs) >= 200);
                    if (graph.IsLoaded() && needCloseInReplan) {
                        slot->lastCloseInAStarMs = nowMs;
                        int32_t copN = graph.FindNearestAlignedNode(tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                                                                    6000.0f, 1200.0f, !offroadAllowed);
                        if (copN < 0) copN = graph.FindNearestNode(tel.pose.pos, 8000.0f, 3.0f, !offroadAllowed);
                        int32_t plyN = graph.FindNearestAlignedNode(playerPose.pos, playerPose.fwdX, playerPose.fwdY,
                                                                    6000.0f, 1200.0f, !offroadAllowed);
                        if (plyN < 0) plyN = graph.FindNearestNode(playerPose.pos, 8000.0f, 3.0f, !offroadAllowed);
                        if (copN != slot->lastCloseInCopNode || plyN != slot->lastCloseInPlyNode || slot->closeInCount < 2) {
                            slot->lastCloseInCopNode = copN;
                            slot->lastCloseInPlyNode = plyN;
                            slot->closeInCount = 0;
                            RoadPath dirPath{};
                            if (copN >= 0 && plyN >= 0 &&
                                graph.FindPath(copN, plyN, true, dirPath, 1024, !offroadAllowed) &&
                                dirPath.count >= 2) {
                                for (int k = 0; k < dirPath.count && slot->closeInCount < 32; ++k) {
                                    int32_t curN = dirPath.nodes[(size_t)k];
                                    int32_t prevN = (k > 0) ? dirPath.nodes[(size_t)(k - 1)] : -1;
                                    int32_t nextN = (k + 1 < dirPath.count) ? dirPath.nodes[(size_t)(k + 1)] : -1;
                                    const auto& n = graph.Node(curN);
                                    slot->closeInPts[slot->closeInCount] = Vec3{ n.x, n.y, n.z };
                                    slot->closeInJunc[slot->closeInCount] = graph.IsJunctionPathVertex(prevN, curN, nextN) ? 1 : 0;
                                    ++slot->closeInCount;
                                }
                            }
                        }
                    }
                    if (slot->closeInCount >= 3) {
                        float aLat = (tel.onRoad ? (std::min)(slot->gripAware.perceivedMaxLatMs2, slot->cap.aLatMaxMs2)
                                                 : (slot->gripAware.perceivedMaxLatMs2 * 0.85f)) * gripMult;
                        float learnedBrk = (std::min)(slot->gripAware.perceivedMaxBrakeMs2, slot->cap.aBrakeMaxMs2);
                        float aBrk = tel.onRoad ? learnedBrk : (learnedBrk * 0.80f);
                        brakeCapCmS = ComputeLookaheadBrakeTargetSpeed(slot->closeInPts, slot->closeInCount,
                                                                       tel.pose.pos, aLat, aBrk, slot->closeInJunc, &juncCapCmS);
                    }
                }
                float slipSafeSpd = (!inRamPush && !pinStopBypass)
                                        ? ComputeSlipAwareSpeedLimitCmS(slot->gripAware, upcomingCurvature,
                                                                          std::fabs(slot->prevSteer), tel.onRoad, tel.pose.speedCmS)
                                        : 1e6f;
                if (brakeCapCmS < 1e5f) dbgLookaheadBrakeCapKph = brakeCapCmS * 0.036f;
                if (juncCapCmS < 1e5f) dbgJunctionCapKph = juncCapCmS * 0.036f;
                if (slipSafeSpd < 1e5f) dbgSlipCapKph = slipSafeSpd * 0.036f;
                targetSpeedCmS = ComputeEffectivePursuitSpeedCap(
                    0.0f, true, pcOut.targetSpeedCmS,
                    heatMaxSpd, slot->cap.maxPursuitSpeedCmS,
                    brakeCapCmS, slipSafeSpd, inRamPush, trafficMaxSpdCmS);
            } else {
                Vec3 trailAim{};
                float trailSpd = 0.0f, tTanX = 1.0f, tTanY = 0.0f;
                float lookCm = ClampF(600.0f + tel.pose.speedCmS * 0.34f, 600.0f, 2200.0f);
                bool hasTrail = cfg.enableBreadcrumbs && (distToPlayerCm < 20000.0f) &&
                                learner.FindTrailLookahead(tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                                                           lookCm, trailAim, trailSpd, tTanX, tTanY,
                                                           !offroadAllowed, &graph);

                // Road-only units stay on paved road when player is offroad!
                if (!offroadAllowed && dirSnap.playerOffroad && graph.IsLoaded()) {
                    slot->mode = PoliceDriveMode::PursuitRoad;
                    int32_t pavedNear = graph.FindNearestNode(playerPose.pos, 30000.0f, 3.0f, true);
                    Vec3 roadShadow = (pavedNear >= 0)
                                          ? Vec3{ graph.Node(pavedNear).x, graph.Node(pavedNear).y, graph.Node(pavedNear).z }
                                          : playerPose.pos;
                    followRoadPathTo(roadShadow, capMaxSpd, false);
                } else if (hasTrail) {
                    float latOff = 0.0f;
                    if (role == PackRole::FlankerLeft) latOff = -240.0f;
                    else if (role == PackRole::FlankerRight) latOff = +240.0f;
                    latOff = ClampLateralOffsetToCorridor(latOff, playerCorridor.minLeftCm,
                                                          playerCorridor.maxRightCm, offroadAllowed);

                    Vec3 trailPts[20];
                    int tCnt = learner.ExtractTrailAheadPoints(tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                                                               12000.0f, trailPts, 20, !offroadAllowed, &graph);
                    float segTanX = tTanX, segTanY = tTanY, frenetCte = 0.0f;
                    if (tCnt >= 2) {
                        ComputePolylineMetrics(trailPts, tCnt, tel.pose.pos,
                                               signedCurvature, upcomingCurvature, frenetCte, segTanX, segTanY);
                    } else {
                        float trX0 = -tTanY, trY0 = tTanX;
                        frenetCte = (tel.pose.pos.x - trailAim.x) * trX0 + (tel.pose.pos.y - trailAim.y) * trY0;
                    }
                    Vec3 candAim{ trailAim.x + (-tTanY) * latOff, trailAim.y + tTanX * latOff, trailAim.z };
                    bool trailRejectedOffroad = false;
                    if (!offroadAllowed) {
                        if (copCorridor.valid) {
                            float dx = candAim.x - tel.pose.pos.x;
                            float dy = candAim.y - tel.pose.pos.y;
                            float aimFwd = dx * tel.pose.fwdX + dy * tel.pose.fwdY;
                            float aimLat = dx * tel.pose.rightX + dy * tel.pose.rightY;
                            float clampedLat = ClampLateralOffsetToCorridor(aimLat, copCorridor.minLeftCm,
                                                                            copCorridor.maxRightCm, false);
                            candAim.x = tel.pose.pos.x + tel.pose.fwdX * aimFwd + tel.pose.rightX * clampedLat;
                            candAim.y = tel.pose.pos.y + tel.pose.fwdY * aimFwd + tel.pose.rightY * clampedLat;
                        }
                        if (graph.IsLoaded() && !graph.IsOnRoadDeck(candAim, 1400.0f, 320.0f, true, 420.0f)) {
                            trailRejectedOffroad = true;
                        }
                    }

                    if (trailRejectedOffroad) {
                        slot->mode = PoliceDriveMode::PursuitRoad;
                        followRoadPathTo(playerPose.pos, capMaxSpd, true);
                    } else {
                        slot->mode = PoliceDriveMode::PursuitTrail;
                        dbgTrailUsed = true;
                        aimPoint = candAim;
                        roadTanX = segTanX; roadTanY = segTanY;
                        hasRoadTan = true;
                        crossTrackErrCm = frenetCte - latOff;

                        Vec3 singleTrail[1] = { trailAim };
                        const Vec3* srcPts = (tCnt >= 2) ? trailPts : singleTrail;
                        int srcCnt = (tCnt >= 2) ? tCnt : 1;
                        Vec3 prepPts[22]{};
                        int prepCnt = BuildHeadingPrependedPolyline(tel.pose.pos, tel.pose.fwdX, tel.pose.fwdY,
                                                                    srcPts, srcCnt, prepPts, 22);
                        float aLat = (tel.onRoad ? (std::min)(slot->gripAware.perceivedMaxLatMs2, slot->cap.aLatMaxMs2)
                                                 : (slot->gripAware.perceivedMaxLatMs2 * 0.85f)) * gripMult;
                        float aBrk = tel.onRoad ? slot->cap.aBrakeMaxMs2 : (slot->cap.aBrakeMaxMs2 * 0.80f);
                        float trailBrakeCap = ComputeLookaheadBrakeTargetSpeed(prepPts, prepCnt, tel.pose.pos, aLat, aBrk);

                        float baseTrailSpd = (upcomingCurvature < 0.004f)
                                                 ? ClampF((std::max)(trailSpd * 1.05f + 200.0f, 2200.0f), 1800.0f, capMaxSpd)
                                                 : ClampF(trailSpd, 1000.0f, capMaxSpd);
                        float slipSafeSpd = ComputeSlipAwareSpeedLimitCmS(slot->gripAware, upcomingCurvature,
                                                                          std::fabs(slot->prevSteer), tel.onRoad, tel.pose.speedCmS);
                        if (trailBrakeCap < 1e5f) dbgLookaheadBrakeCapKph = trailBrakeCap * 0.036f;
                        if (slipSafeSpd < 1e5f) dbgSlipCapKph = slipSafeSpd * 0.036f;
                        targetSpeedCmS = ComputeEffectivePursuitSpeedCap(
                            0.0f, true, baseTrailSpd,
                            heatMaxSpd, slot->cap.maxPursuitSpeedCmS,
                            trailBrakeCap, slipSafeSpd, false, trafficMaxSpdCmS);
                    }
                } else {
                    slot->mode = PoliceDriveMode::PursuitRoad;
                    followRoadPathTo(playerPose.pos, capMaxSpd, true);
                }
            }
        }
    }

    // R9: Allied Cop Overtaking (persistent 1.5-2.2 s +/-310 cm lane shift)
    float dbgOvertakeBiasCm = 0.0f;
    float dbgTrafficBiasCm = 0.0f;
    float dbgWhiskerBiasCm = 0.0f;

    if (pendingUTurnBrake) {
        forceBrakeActive = true;
        forcedBrakeVal = 0.90f;
        targetSpeedCmS = 0.0f;
        straightSteerClamp = true;
    }

    if (allowAlliedOvertake && !pendingUTurnBrake) {
        if (slot->overtakeTimer <= 0.0f) {
            Vec3 aheadCopPos{};
            float aheadCopSpd = 0.0f;
            if (director.QueryAheadAlliedCop(vehicle, tel.pose, aheadCopPos, aheadCopSpd, targetSpeedCmS)) {
                float leftSpace = std::fabs(copCorridor.minLeftCm);
                float rightSpace = copCorridor.maxRightCm;
                if (wFiltered.distCm[1] < 1000.0f) leftSpace *= 0.4f;
                if (wFiltered.distCm[2] < 1000.0f) rightSpace *= 0.4f;
                slot->overtakeSide = (rightSpace >= leftSpace) ? +1 : -1;
                slot->overtakeTimer = 1.80f;
                slot->overtakenCopPos = aheadCopPos;
                slot->overtakenCopActor = (slot->whiskerHitActors[0] && bridge.IsActivePoliceAI(slot->whiskerHitActors[0]))
                                              ? slot->whiskerHitActors[0]
                                              : 0;
            }
        }
        if (slot->overtakeTimer > 0.0f && slot->overtakeSide != 0) {
            float rawOv = (float)slot->overtakeSide * 310.0f;
            float safeOv = ClampLateralOffsetToCorridor(rawOv, copCorridor.minLeftCm,
                                                        copCorridor.maxRightCm, offroadAllowed);
            dbgOvertakeBiasCm = safeOv;
            aimPoint.x += tel.pose.rightX * safeOv;
            aimPoint.y += tel.pose.rightY * safeOv;
            crossTrackErrCm -= safeOv;
        }
    }

    // Apply kinematic civilian traffic avoidance & whisker avoidance cleanly on-road
    if (!reversing && !pinStopBypass && !forceBrakeActive &&
        trafficAvoid.threatFound && trafficAvoid.chosenSide != 0) {
        slot->whiskers.preferredSide = trafficAvoid.chosenSide;
    }

    if (tel.onRoad && !reversing && !pinStopBypass && !forceBrakeActive && !straightSteerClamp) {
        if (trafficAvoid.threatFound && !trafficAvoid.mustBrake && std::fabs(trafficAvoid.lateralBiasCm) > 1.0f) {
            float safeBias = ClampLateralOffsetToCorridor(trafficAvoid.lateralBiasCm,
                                                          copCorridor.minLeftCm, copCorridor.maxRightCm, offroadAllowed);
            dbgTrafficBiasCm = safeBias;
            aimPoint.x += tel.pose.rightX * safeBias;
            aimPoint.y += tel.pose.rightY * safeBias;
            crossTrackErrCm -= safeBias;
        } else if (std::fabs(avoid.lateralBiasCm) > 1.0f) {
            bool overtakingTraffic = (avoid.centerObstacleCm < 2800.0f && avoid.canBypass);
            float spdScale = overtakingTraffic
                                 ? ClampF(1.0f - (tel.pose.speedCmS - 2800.0f) / 4000.0f, 0.85f, 1.0f)
                                 : ClampF(1.0f - (tel.pose.speedCmS - 1800.0f) / 3000.0f, 0.45f, 1.0f);
            float rawBias = avoid.lateralBiasCm * spdScale;
            float safeBias = ClampLateralOffsetToCorridor(rawBias, copCorridor.minLeftCm, copCorridor.maxRightCm, offroadAllowed);
            dbgWhiskerBiasCm = safeBias;
            aimPoint.x += tel.pose.rightX * safeBias;
            aimPoint.y += tel.pose.rightY * safeBias;
            crossTrackErrCm -= safeBias;
        }
    }

    // Racing-line apex offset on clear wide corners (replaces redundant road-edge fear bias; CBF handles boundaries)
    if (!offroadAllowed && tel.onRoad && copCorridor.valid && !trafficAvoid.threatFound &&
        !reversing && !forceBrakeActive && !straightSteerClamp && std::fabs(signedCurvature) > 0.0045f) {
        float halfW = (copCorridor.maxRightCm - copCorridor.minLeftCm) * 0.5f;
        if (halfW > 350.0f) {
            float apexSign = (signedCurvature > 0.0f) ? 1.0f : -1.0f;
            float usable = (std::max)(0.0f, halfW - 145.0f);
            float curvWeight = ClampF((std::fabs(signedCurvature) - 0.0045f) / 0.012f, 0.0f, 1.0f);
            float apexBias = ClampLateralOffsetToCorridor(apexSign * usable * 0.45f * curvWeight,
                                                          copCorridor.minLeftCm, copCorridor.maxRightCm, false);
            aimPoint.x += tel.pose.rightX * apexBias;
            aimPoint.y += tel.pose.rightY * apexBias;
            crossTrackErrCm -= apexBias;
        }
    }

    // 10. Stanley + Pure Pursuit + Desired-Yaw-Rate-Compensated PD + Slip-Angle Counter-Steer
    float steer = 0.0f;
    float desiredYawRate = ClampF((tel.pose.speedCmS * 0.01f) * signedCurvature, -1.6f, 1.6f);
#ifdef AI_DEV_STRESS_TESTER
    SteerBreakdown dbgSteerBd{};
    dbgSteerBd.aimPoint = aimPoint;
#endif
    if (straightSteerClamp) {
        steer = ClampF(-0.42f * slot->yawRateRadS, -0.14f, 0.14f);
#ifdef AI_DEV_STRESS_TESTER
        dbgSteerBd.finalSteer = steer;
#endif
    } else if (reversing) {
        steer = ClampF(slot->reverseSteerSign * 0.85f, -1.0f, 1.0f);
#ifdef AI_DEV_STRESS_TESTER
        dbgSteerBd.finalSteer = steer;
#endif
    } else {
        SteerInput sIn{};
        sIn.pos = tel.pose.pos;
        sIn.fwdX = tel.pose.fwdX; sIn.fwdY = tel.pose.fwdY;
        sIn.rightX = tel.pose.rightX; sIn.rightY = tel.pose.rightY;
        sIn.speedCmS = tel.pose.speedCmS;
        sIn.fwdSpeedCmS = tel.pose.fwdSpeedCmS;
        sIn.latSpeedCmS = tel.pose.latSpeedCmS;
        sIn.yawRateRadS = slot->yawRateRadS;
        sIn.aimPoint = aimPoint;
        sIn.roadTangentX = roadTanX; sIn.roadTangentY = roadTanY;
        sIn.hasRoadTangent = hasRoadTan;
        sIn.crossTrackErrCm = crossTrackErrCm;
        sIn.prevSteer = slot->prevSteer;
        sIn.dt = controlDt;
        sIn.reversing = false;
        sIn.desiredYawRateRadS = desiredYawRate;
        sIn.optimalSlipDeg = slot->cap.optimalSlipDeg;
        sIn.maxSteerAngleDeg = slot->cap.maxSteerAngleDeg;
        sIn.signedCurvatureRadPerM = signedCurvature;
        sIn.wheelbaseCm = slot->cap.wheelbaseCm;
        float trueRoadLatVelCmS = hasRoadTan
                                      ? (tel.pose.vel.x * (-roadTanY) + tel.pose.vel.y * roadTanX)
                                      : tel.pose.latSpeedCmS;
        sIn.enableRoadFrameCBF = (!offroadAllowed && tel.onRoad && copCorridor.valid && !forceBrakeActive);
        sIn.cbfMinLeftCm = copCorridor.minLeftCm;
        sIn.cbfMaxRightCm = copCorridor.maxRightCm;
        sIn.cbfRoadLatVelCmS = trueRoadLatVelCmS;
#ifdef AI_DEV_STRESS_TESTER
        steer = ComputeStanleyPurePursuitSteer(sIn, &dbgSteerBd);
#else
        steer = ComputeStanleyPurePursuitSteer(sIn);
#endif

        // R8 regular oncoming lane-change stability clamp > 50 kph
        if (slot->mode == PoliceDriveMode::PursuitDirect && !slot->cap.isHeavyRhino &&
            tel.onRoad && tel.pose.speedCmS > 1388.9f &&
            (tel.pose.fwdX * playerPose.fwdX + tel.pose.fwdY * playerPose.fwdY) < -0.45f) {
            steer = ClampF(steer, -0.72f, 0.72f);
        }
#ifdef AI_DEV_STRESS_TESTER
        dbgSteerBd.finalSteer = steer;
#endif
    }
    RoadEdgeBarrierOutput cbfOut{};
    if (!reversing && !forceBrakeActive && !straightSteerClamp) {
        RoadEdgeBarrierInput cbfIn{};
        cbfIn.rawSteer = steer;
        cbfIn.minLeftCm = copCorridor.minLeftCm;
        cbfIn.maxRightCm = copCorridor.maxRightCm;
        cbfIn.roadLatVelCmS = hasRoadTan
                                  ? (tel.pose.vel.x * (-roadTanY) + tel.pose.vel.y * roadTanX)
                                  : tel.pose.latSpeedCmS;
        cbfIn.speedCmS = tel.pose.speedCmS;
        cbfIn.offroadAllowed = offroadAllowed;
        cbfIn.onRoad = tel.onRoad;
        cbfIn.corridorValid = copCorridor.valid;
        cbfIn.reversing = reversing;
        cbfOut = ApplyRoadEdgeBarrierShield(cbfIn);
        if (cbfOut.active) {
            steer = cbfOut.steer;
#ifdef AI_DEV_STRESS_TESTER
            dbgSteerBd.finalSteer = steer;
#endif
            if (cbfOut.emergencyBrake > 0.0f) {
                forceBrakeActive = true;
                forcedBrakeVal = (std::max)(forcedBrakeVal, cbfOut.emergencyBrake);
            }
        }
    }
    slot->prevSteer = steer;

    // 10b. Dynamic Tire-Slip Awareness & Kinematic Traffic Speed Cap (skipped during R4 Ram/PIT push!)
    if (!reversing && !inRamPush && !pinStopBypass && !forceBrakeActive) {
        float slipSafeSpd = ComputeSlipAwareSpeedLimitCmS(slot->gripAware, upcomingCurvature,
                                                          std::fabs(steer), tel.onRoad, tel.pose.speedCmS);
        if (slipSafeSpd < 1e5f) {
            dbgSlipCapKph = (std::min)(dbgSlipCapKph, slipSafeSpd * 0.036f);
        }
        targetSpeedCmS = (std::min)(targetSpeedCmS, slipSafeSpd);
    }
    if (!reversing && !pinStopBypass && !forceBrakeActive &&
        trafficAvoid.threatFound && trafficAvoid.mustBrake) {
        targetSpeedCmS = (std::min)(targetSpeedCmS, trafficAvoid.maxSafeSpeedCmS);
    }

    // 11. Shift-Friendly Longitudinal Control (or direct R4 Pin / R14 BrakeSlam bypass)
    LongiOutput lOut{};
#ifdef AI_DEV_STRESS_TESTER
    SpeedLimiterBreakdown dbgLimBd{};
#endif
    if (pinStopBypass) {
        lOut = LongiOutput{ 0.35f, 0.0f, 0.0f, -1, 400.0f };
#ifdef AI_DEV_STRESS_TESTER
        dbgLimBd.throttle = 0.35f;
        std::snprintf(dbgLimBd.winningLimiter, sizeof(dbgLimBd.winningLimiter), "PIN_BYPASS");
#endif
    } else if (forceBrakeActive) {
        lOut = LongiOutput{ 0.0f, forcedBrakeVal, 0.0f, -1, 0.0f };
#ifdef AI_DEV_STRESS_TESTER
        dbgLimBd.brake = forcedBrakeVal;
        std::snprintf(dbgLimBd.winningLimiter, sizeof(dbgLimBd.winningLimiter), "FORCE_BRAKE");
#endif
    } else {
        // R9 straight highway full-throttle guarantee & side guardrail ignore > 75 kph
        bool highwayStraight = tel.onRoad && !reversing && upcomingCurvature < 0.0025f &&
                               std::fabs(steer) < 0.15f && wFiltered.distCm[0] > 2800.0f &&
                               !trafficAvoid.threatFound;
        float effObsDist = wFiltered.distCm[0];
        if (slot->overtakeTimer > 0.0f && slot->overtakenCopActor != 0 &&
            slot->whiskerHitActors[0] == slot->overtakenCopActor) {
            effObsDist = 1e6f;
        }
        bool effCanBypass = avoid.canBypass || (highwayStraight && tel.pose.speedCmS > 2083.3f);
        if (trafficAvoid.threatFound && trafficAvoid.mustBrake) {
            effObsDist = (std::min)(effObsDist, trafficAvoid.closestAheadCm);
            effCanBypass = false;
        }
        LongiInput lIn{};
        lIn.speedCmS = tel.pose.speedCmS;
        lIn.fwdSpeedCmS = tel.pose.fwdSpeedCmS;
        lIn.latSpeedCmS = tel.pose.latSpeedCmS;
        lIn.targetSpeedCmS = targetSpeedCmS;
        lIn.roadCurvatureRadPerM = inRamPush ? 0.0f : upcomingCurvature;
        lIn.absSteer = std::fabs(steer);
        lIn.gear = tel.gear;
        lIn.neutralGear = tel.neutralGear;
        lIn.neutralPersistSec = slot->neutralPersistSec;
        lIn.onRoad = tel.onRoad;
        lIn.pursuit = true;
        lIn.reversing = reversing;
        lIn.obstacleDistCm = effObsDist;
        lIn.canBypassObstacle = effCanBypass;
        lIn.aLatMaxMs2 = (std::min)(slot->gripAware.perceivedMaxLatMs2, slot->cap.aLatMaxMs2) * gripMult;
        lIn.inRamPush = inRamPush;
        lIn.yawRateRadS = slot->yawRateRadS;
        lIn.aBrakeMaxMs2 = (std::min)(slot->gripAware.perceivedMaxBrakeMs2, slot->cap.aBrakeMaxMs2);
        lIn.ioSpeedIntegral = &slot->speedIntegral;
        lIn.dt = controlDt;
        lIn.isElectric = slot->cap.isZydro;
        lIn.aeroDragScale = slot->cap.isHeavyRhino ? 1.35f : (slot->cap.isDuro ? 1.20f : 1.0f);
#ifdef AI_DEV_STRESS_TESTER
        lOut = ComputeLongitudinalControl(lIn, &dbgLimBd);
#else
        lOut = ComputeLongitudinalControl(lIn);
#endif

        if (highwayStraight && targetSpeedCmS > tel.pose.fwdSpeedCmS + 100.0f && lOut.brake <= 0.01f) {
            lOut.throttle = 1.0f;
            lOut.brake = 0.0f;
#ifdef AI_DEV_STRESS_TESTER
            dbgLimBd.throttle = 1.0f;
            dbgLimBd.brake = 0.0f;
#endif
        }
    }

    // Update online braking deceleration estimator
    UpdateBrakeGripAwareness(slot->gripAware, slot->cap.isHeavyRhino, tel.onRoad,
                             tel.pose.fwdSpeedCmS, tel.pose.latSpeedCmS, lOut.brake, controlDt);

    // Hybrid Sport-Shift: raise per-instance comfort shift RPM during pursuit (non-EVs)
    if (!slot->cap.isZydro && !slot->sportShiftActive) {
        bridge.SetPursuitSportShift(vehicle, true);
        slot->sportShiftActive = true;
    }

    // 12. Apply explicit gear shift with hysteresis + forced braking/corner-exit downshift
    if (slot->gearHoldTimer > 0.0f) {
        slot->gearHoldTimer = (std::max)(0.0f, slot->gearHoldTimer - controlDt);
    }
    if (lOut.desiredGear >= 0 && lOut.desiredGear != tel.gear && (nowMs - slot->lastGearCmdMs) >= 300) {
        bool reversalCross = ((lOut.desiredGear < tel.neutralGear && tel.gear > tel.neutralGear) ||
                              (lOut.desiredGear > tel.neutralGear && tel.gear < tel.neutralGear));
        bool holdActive = (slot->gearHoldTimer > 0.0f && lOut.desiredGear != slot->lastCommandedGear);
        if (!holdActive && (!reversalCross || velKph < 4.0f)) {
            bridge.SetTransmissionGear(vehicle, lOut.desiredGear, true);
            slot->lastGearCmdMs = nowMs;
            slot->lastCommandedGear = lOut.desiredGear;
            slot->gearHoldTimer = (lOut.desiredGear < tel.neutralGear) ? 0.65f : 0.85f;
        }
    } else if (!slot->cap.isZydro && !reversing && tel.gear > tel.neutralGear + 1 &&
               (nowMs - slot->lastDownshiftMs) >= 600 && (nowMs - slot->lastGearCmdMs) >= 450) {
        float maxRpm = bridge.ReadVehicleMaxRPM(vehicle);
        bool heavyBrakeDownshift = (lOut.brake > 0.45f && tel.rpm < maxRpm * 0.55f);
        bool luggingExitDownshift = (lOut.throttle > 0.80f && tel.rpm < maxRpm * 0.48f && velKph > 25.0f);
        if (heavyBrakeDownshift || luggingExitDownshift) {
            bridge.SetTransmissionGear(vehicle, tel.gear - 1, true);
            slot->lastDownshiftMs = nowMs;
            slot->lastGearCmdMs = nowMs;
            slot->lastCommandedGear = tel.gear - 1;
            slot->gearHoldTimer = 0.55f;
        }
    }

    // 13. Write inputs cleanly to AMTVehicle (clutch = 0.0f outside Path B U-turn)
    bridge.WriteVehicleInputs(vehicle, lOut.throttle, lOut.brake, steer, lOut.handBrake, 0.0f);
    slot->holdThrottle = lOut.throttle;
    slot->holdBrake = lOut.brake;
    slot->holdSteer = steer;
    slot->holdHandBrake = lOut.handBrake;
    slot->holdClutch = 0.0f;

    // 14. Artificial Cornering Downforce (harmonized <= -420 cm/s^2, scaled by non-stacking gripMult)
    float dbgDownforceZ = 0.0f;
    slot->holdDownforce = Vec3{ 0.0f, 0.0f, 0.0f };
    if (tel.onRoad && !reversing && !forceBrakeActive) {
        CornerDownforceInput dfIn{};
        dfIn.inPursuit = true;
        dfIn.onRoad = true;
        dfIn.reversing = false;
        dfIn.rightX = tel.pose.rightX; dfIn.rightY = tel.pose.rightY;
        dfIn.speedCmS = tel.pose.speedCmS;
        dfIn.latSpeedCmS = tel.pose.latSpeedCmS;
        dfIn.velZCmS = tel.pose.vel.z;
        dfIn.absSteer = std::fabs(steer);
        dfIn.roadCurvatureRadPerM = upcomingCurvature;
        Vec3 dfForce = ComputeCornerDownforce(dfIn);
        dfForce.z *= gripMult;
        dbgDownforceZ = dfForce.z;
        if (dfForce.z < -1.0f || std::fabs(dfForce.x) > 1.0f || std::fabs(dfForce.y) > 1.0f) {
            slot->holdDownforce = dfForce;
            bridge.AddVehicleAccelForce(vehicle, dfForce);
        }
    }

    // 14b. V7 Curvature-Gated Catch-Up Rubberbanding (capped <= 580 cm/s^2, tapered inside 25 m, suppressed during CBF)
    float dbgRubberbandAccel = 0.0f;
    slot->holdRubberband = Vec3{ 0.0f, 0.0f, 0.0f };
    if (cfg.rubberbanding && tel.onRoad && !reversing && !cbfOut.active && !sameDirLeadChase &&
        upcomingCurvature <= 0.012f && std::fabs(steer) <= 0.36f &&
        std::fabs(tel.pose.latSpeedCmS) < 240.0f &&
        lOut.throttle > 0.65f && lOut.brake <= 0.01f &&
        tel.pose.fwdSpeedCmS > 350.0f && tel.pose.speedCmS < capMaxSpd) {
        float boostCmS2 = 0.0f;
        float closeTaper = ClampF((distToPlayerCm - 1200.0f) / 1300.0f, 0.0f, 1.0f);
        if (distToPlayerCm > 2500.0f) {
            float distFactor = ClampF((distToPlayerCm - 2500.0f) / 10000.0f, 0.30f, 1.0f);
            boostCmS2 += (240.0f + dirSnap.heat * 45.0f) * distFactor;
        }
        if (hasPlayer && playerPose.speedCmS > tel.pose.speedCmS + 150.0f) {
            boostCmS2 += ClampF((playerPose.speedCmS - tel.pose.speedCmS) * 0.22f, 0.0f, 220.0f) * closeTaper;
        }
        if (dirSnap.heat >= 4 && distToPlayerCm > 2000.0f) {
            boostCmS2 += (dirSnap.heat == 5) ? 130.0f : 80.0f;
        }
        boostCmS2 = ClampF(boostCmS2, 0.0f, 580.0f);
        if (boostCmS2 > 10.0f) {
            dbgRubberbandAccel = boostCmS2;
            slot->holdRubberband = Vec3{ tel.pose.fwdX * boostCmS2, tel.pose.fwdY * boostCmS2, 0.0f };
            bridge.AddVehicleAccelForce(vehicle, slot->holdRubberband);
        }
    }

    // 15. Update HUD summary, session counters & 4 Hz Trace Telemetry
    bool isRamContactNow = (inRamPush && distToPlayerCm < 650.0f);
    if (isRamContactNow && !slot->prevRamContact) {
        m_ramContactCount.fetch_add(1, std::memory_order_relaxed);
    }
    slot->prevRamContact = isRamContactNow;

    if (tel.gear != slot->prevGear) {
        if (nowMs - slot->shiftBounceWindowMs > 2000) {
            slot->shiftBounceWindowMs = nowMs;
            slot->shiftBounceCount = 0;
        }
        ++slot->shiftBounceCount;
        slot->prevGear = tel.gear;
    }

    int8_t diffMode = ComputeDiffLockMode(slot->cap, slot->diffLock);
    int32_t displayGear = tel.gear - tel.neutralGear;
    float distM = distToPlayerCm * 0.01f;
    float curNearDist = m_nearDistM.load(std::memory_order_relaxed);
    if (!m_nearValid.load(std::memory_order_relaxed) || distM <= curNearDist + 2.0f ||
        (nowMs - m_nearLastUpdateMs.load(std::memory_order_relaxed)) > 400) {
        m_nearValid.store(true, std::memory_order_relaxed);
        m_nearRole.store((uint8_t)role, std::memory_order_relaxed);
        m_nearMode.store((uint8_t)slot->mode, std::memory_order_relaxed);
        m_nearSwarmStage.store((uint8_t)swStage, std::memory_order_relaxed);
        m_nearBoxSlot.store((uint8_t)bxSlot, std::memory_order_relaxed);
        m_nearDistM.store(distM, std::memory_order_relaxed);
        m_nearSpeedKph.store(tel.pose.speedCmS * 0.036f, std::memory_order_relaxed);
        m_nearGear.store(displayGear, std::memory_order_relaxed);
        m_nearRpm.store(tel.rpm, std::memory_order_relaxed);
        m_nearThrottle.store(lOut.throttle, std::memory_order_relaxed);
        m_nearBrake.store(lOut.brake, std::memory_order_relaxed);
        m_nearSteer.store(steer, std::memory_order_relaxed);
        m_nearOnRoad.store(tel.onRoad, std::memory_order_relaxed);
        m_nearPathNodes.store(slot->path.valid ? (slot->path.count - slot->path.cursor) : 0, std::memory_order_relaxed);
        m_nearWhiskerHits.store(slot->lastWhiskerHits, std::memory_order_relaxed);
        m_nearOffroadCapable.store(slot->cap.offroadCapable, std::memory_order_relaxed);
        m_nearIsOnBridge.store(tel.isOnBridge, std::memory_order_relaxed);
        m_nearContactAction.store(curContactAction, std::memory_order_relaxed);
        m_nearDiffLockMode.store(diffMode, std::memory_order_relaxed);
        m_nearLastUpdateMs.store(nowMs, std::memory_order_relaxed);
    }

    if ((nowMs - slot->lastTraceMs) >= 250) {
        slot->lastTraceMs = nowMs;
        bool brakeFight = (lOut.throttle > 0.05f && lOut.brake > 0.05f) &&
                          !(slot->mode == PoliceDriveMode::UTurnHandbrake && slot->holdClutch > 0.5f);
        bool stalled = (lOut.throttle > 0.35f && tel.pose.speedCmS < 45.0f);
        bool shiftLoop = (slot->shiftBounceCount >= 6);
        if (brakeFight) m_brakeFightCount.fetch_add(1, std::memory_order_relaxed);
        if (stalled) m_stallCount.fetch_add(1, std::memory_order_relaxed);
        if (shiftLoop) m_shiftLoopCount.fetch_add(1, std::memory_order_relaxed);
        const char* diffStr = (diffMode == 4) ? "4H" : ((diffMode == 2) ? "2H" : "NA");
        TraceLogger::Get().Logf("AI_COP H=%d R=%s M=%s D=%.0fm Spd=%.0f/%.0f G=%d RPM=%.0f T=%.2f B=%.2f S=%+.2f Rd=%d L=%d Gr=%.1f Pth=%d W=%d UpZ=%.2f Brdg=%d Swarm=%s Box=%s GC=%d/7 Diff=%s%s%s%s%s",
                                dirSnap.heat,
                                PackRoleName(role),
                                PoliceDriveModeName(slot->mode),
                                distM,
                                tel.pose.speedCmS * 0.036f,
                                lOut.effectiveTargetSpeedCmS * 0.036f,
                                displayGear, tel.rpm,
                                lOut.throttle, lOut.brake, steer,
                                (int)tel.onRoad,
                                copCorridor.valid ? copCorridor.totalLanes : 0,
                                slot->gripAware.perceivedMaxLatMs2,
                                slot->path.valid ? (slot->path.count - slot->path.cursor) : 0,
                                slot->lastWhiskerHits,
                                tel.pose.upZ,
                                (int)tel.isOnBridge,
                                SwarmStageName(swStage),
                                BoxSlotName(bxSlot),
                                dirSnap.frontRespawnCount,
                                diffStr,
                                brakeFight ? " [BRAKE_FIGHT]" : "",
                                stalled ? " [STALLED]" : "",
                                shiftLoop ? " [SHIFT_LOOP]" : "",
                                (!tel.onRoad && !tel.isOnBridge) ? " [OFFROAD+20%]" : "");
    }

#ifdef AI_DEV_STRESS_TESTER
    if ((nowMs - slot->lastDebugLogMs) >= 50ULL) {
        slot->lastDebugLogMs = nowMs;
        LARGE_INTEGER dbgQpc1{};
        QueryPerformanceCounter(&dbgQpc1);
        uint32_t tickUs = (dbgQpcFreq.QuadPart > 0)
                              ? (uint32_t)(((dbgQpc1.QuadPart - dbgQpc0.QuadPart) * 1000000ULL) / dbgQpcFreq.QuadPart)
                              : 0u;

        dbgSteerBd.whiskerBiasCm = dbgWhiskerBiasCm;
        dbgSteerBd.trafficBiasCm = dbgTrafficBiasCm;
        dbgSteerBd.overtakeBiasCm = dbgOvertakeBiasCm;
        dbgSteerBd.corridorMinLeftCm = copCorridor.valid ? copCorridor.minLeftCm : -260.0f;
        dbgSteerBd.corridorMaxRightCm = copCorridor.valid ? copCorridor.maxRightCm : 260.0f;

        dbgLimBd.requestedTargetKph = lOut.effectiveTargetSpeedCmS * 0.036f;
        dbgLimBd.roadLimitCapKph = dbgRoadLimitCapKph;
        dbgLimBd.lookaheadBrakeCapKph = dbgLookaheadBrakeCapKph;
        dbgLimBd.junctionCapKph = dbgJunctionCapKph;
        dbgLimBd.slipCapKph = dbgSlipCapKph;
        dbgLimBd.trafficTTCCapKph = dbgTrafficTTCCapKph;
        dbgLimBd.downforceZ = dbgDownforceZ;
        dbgLimBd.offroadAssistZ = dbgOffroadAssistZ;
        dbgLimBd.rubberbandAccel = dbgRubberbandAccel;
        dbgLimBd.throttle = lOut.throttle;
        dbgLimBd.brake = lOut.brake;
        dbgLimBd.handBrake = lOut.handBrake;
        dbgLimBd.clutch = 0.0f;

        if (dbgLimBd.winningLimiter[0] == '\0' || std::strcmp(dbgLimBd.winningLimiter, "NONE") == 0) {
            float minCap = 900.0f;
            const char* win = "NONE";
            auto checkCap = [&](float v, const char* name) {
                if (v < minCap) { minCap = v; win = name; }
            };
            checkCap(dbgLimBd.roadLimitCapKph, "ROAD_LIMIT");
            checkCap(dbgLimBd.junctionCapKph, "JUNCTION");
            checkCap(dbgLimBd.lookaheadBrakeCapKph, "LOOKAHEAD");
            checkCap(dbgLimBd.slipCapKph, "SLIP");
            checkCap(dbgLimBd.trafficTTCCapKph, "TRAFFIC_TTC");
            checkCap(dbgLimBd.whiskerCapKph, "WHISKER");
            if (minCap >= 899.0f) {
                win = (capMaxSpd * 0.036f <= targetSpeedCmS * 0.036f + 1.0f) ? "HEAT_CAP" : "NONE";
            }
            std::snprintf(dbgLimBd.winningLimiter, sizeof(dbgLimBd.winningLimiter), "%s", win);
        }

        CopDebugFrame df{};
        df.tsMs = nowMs;
        df.veh = vehicle;
        std::snprintf(df.vehClass, sizeof(df.vehClass), "%s", slot->vehClassName);
        df.role = role;
        df.mode = slot->mode;
        df.pos = tel.pose.pos;
        df.vel = tel.pose.vel;
        df.speedKph = tel.pose.speedCmS * 0.036f;
        df.fwdSpeed = tel.pose.fwdSpeedCmS;
        df.latSpeed = tel.pose.latSpeedCmS;
        df.slipBetaDeg = (tel.pose.fwdSpeedCmS > 200.0f)
                             ? (std::atan2(tel.pose.latSpeedCmS, tel.pose.fwdSpeedCmS) * kRad2Deg)
                             : 0.0f;
        df.yawDeg = tel.pose.yawDeg;
        df.yawRateRadS = slot->yawRateRadS;
        df.desiredYawRateRadS = desiredYawRate;
        df.upZ = tel.pose.upZ;
        df.gear = displayGear;
        df.neutralGear = tel.neutralGear;
        df.rpm = tel.rpm;
        df.onRoad = tel.onRoad;
        df.isOnBridge = tel.isOnBridge;
        df.waterBodies = tel.waterBodiesCount;
        df.roadId = tel.roadId;
        df.curNode = dbgCurNode;
        df.diffLock = diffMode;
        df.perceivedMaxLat = slot->gripAware.perceivedMaxLatMs2;
        df.slipRisk = slot->gripAware.slipRisk;
        df.tickUs = tickUs;
        df.offroadAllowed = offroadAllowed;
        df.offroadCapable = slot->cap.offroadCapable;
        df.steer = dbgSteerBd;
        df.limiter = dbgLimBd;
        for (int wi = 0; wi < 5; ++wi) df.whiskerDist[(size_t)wi] = slot->whiskers.distCm[(size_t)wi];

        // Nearest civilian ahead within 80 m (for near-miss detection & magenta TTC line)
        const NearbyVehicleSample* cachedTraf = nullptr;
        int cachedTrafCnt = 0;
        director.GetCachedTraffic(cachedTraf, cachedTrafCnt);
        if (cachedTraf && cachedTrafCnt > 0) {
            float bestD = 8000.0f;
            for (int ti = 0; ti < cachedTrafCnt; ++ti) {
                const auto& tv = cachedTraf[ti];
                if (!tv.actor || std::fabs(tv.pos.z - tel.pose.pos.z) > 450.0f) continue;
                float tdx = tv.pos.x - tel.pose.pos.x;
                float tdy = tv.pos.y - tel.pose.pos.y;
                float tLong = tdx * tel.pose.fwdX + tdy * tel.pose.fwdY;
                if (tLong < -100.0f || tLong > bestD) continue;
                float d2d = std::sqrt(tdx * tdx + tdy * tdy);
                if (d2d < bestD) {
                    bestD = d2d;
                    float tLat = tdx * tel.pose.rightX + tdy * tel.pose.rightY;
                    float tvFwd = tv.vel.x * tel.pose.fwdX + tv.vel.y * tel.pose.fwdY;
                    float relSpd = tel.pose.fwdSpeedCmS - tvFwd;
                    float ttc = (relSpd > 50.0f && tLong > 0.0f) ? (tLong / relSpd) : 99.0f;
                    df.hasNearestCiv = true;
                    df.nearestCivDistCm = d2d;
                    df.nearestCivLatCm = tLat;
                    df.nearestCivRelSpeedKph = relSpd * 0.036f;
                    df.nearestCivTTCSec = ttc;
                    df.nearestCivPos = tv.pos;
                }
            }
        }
        if (trafficAvoid.threatFound && trafficAvoid.minTtcSec < df.nearestCivTTCSec) {
            df.nearestCivTTCSec = trafficAvoid.minTtcSec;
        }

        df.pathCount = slot->path.valid ? slot->path.count : 0;
        df.pathCursor = slot->path.valid ? slot->path.cursor : 0;
        df.upcomingCurvature = upcomingCurvature;
        df.signedCurvature = signedCurvature;
        df.isJunctionAhead = dbgIsJunctionAhead;
        df.trailUsed = dbgTrailUsed;
        df.contactAction = curContactAction;
        df.swarmSlot = swSlot;
        df.swarmStage = swStage;
        df.boxSlot = bxSlot;
        df.playerPos = playerPose.pos;
        df.playerSpeedKph = playerPose.speedCmS * 0.036f;
        df.distToPlayerCm = distToPlayerCm;

        if (slot->path.valid && graph.IsLoaded()) {
            int pOut = 0;
            for (int k = slot->path.cursor; k < slot->path.count && pOut < 8; ++k) {
                const auto& pn = graph.Node(slot->path.nodes[(size_t)k]);
                df.pathPts[(size_t)pOut++] = Vec3{ pn.x, pn.y, pn.z };
            }
            df.pathPtsCount = pOut;
        }

        DrivingDebugger::Get().RecordCopFrame(df, SlotEvictionCount());
    }
#endif

    return true;
}

NearestPoliceSummary PolicePursuitDriver::SnapshotNearestSummary() const {
    NearestPoliceSummary s{};
    s.valid = m_nearValid.load(std::memory_order_relaxed);
    s.role = (PackRole)m_nearRole.load(std::memory_order_relaxed);
    s.mode = (PoliceDriveMode)m_nearMode.load(std::memory_order_relaxed);
    s.swarmStage = (SwarmStage)m_nearSwarmStage.load(std::memory_order_relaxed);
    s.boxSlot = (BoxSlot)m_nearBoxSlot.load(std::memory_order_relaxed);
    s.distToPlayerM = m_nearDistM.load(std::memory_order_relaxed);
    s.speedKph = m_nearSpeedKph.load(std::memory_order_relaxed);
    s.gear = m_nearGear.load(std::memory_order_relaxed);
    s.rpm = m_nearRpm.load(std::memory_order_relaxed);
    s.throttle = m_nearThrottle.load(std::memory_order_relaxed);
    s.brake = m_nearBrake.load(std::memory_order_relaxed);
    s.steer = m_nearSteer.load(std::memory_order_relaxed);
    s.onRoad = m_nearOnRoad.load(std::memory_order_relaxed);
    s.pathNodes = m_nearPathNodes.load(std::memory_order_relaxed);
    s.whiskerHits = m_nearWhiskerHits.load(std::memory_order_relaxed);
    s.nativeActive = m_nativeEnabled.load(std::memory_order_relaxed);
    s.offroadCapable = m_nearOffroadCapable.load(std::memory_order_relaxed);
    s.isOnBridge = m_nearIsOnBridge.load(std::memory_order_relaxed);
    s.contactAction = m_nearContactAction.load(std::memory_order_relaxed);
    s.diffLockMode = m_nearDiffLockMode.load(std::memory_order_relaxed);
    return s;
}

#endif // AI_UNIT_TEST_BUILD

} // namespace ai
