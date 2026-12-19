#include "pursuit_director.h"
#include "police_driver.h"
#ifndef AI_UNIT_TEST_BUILD
#include "../include/mt_plugin.hpp"
#include "ue_bridge.h"
#include "driving_hook.h"
#include "trace_logger.h"
#ifdef AI_DEV_STRESS_TESTER
#include "dev_stress_tester.h"
#include "driving_debugger.h"
#endif
#endif
#include <windows.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

namespace ai {

static float ClampDir(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static float WrapDegDir(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

const char* PackRoleName(PackRole r) {
    switch (r) {
        case PackRole::Patrol:        return "PATROL";
        case PackRole::LeadTailPIT:   return "LEAD_PIT";
        case PackRole::Interceptor:   return "INTERCEPT";
        case PackRole::HeavyRhino:    return "RHINO";
        case PackRole::OffroadHunter: return "OFFROAD";
        case PackRole::FlankerLeft:   return "FLANK_L";
        case PackRole::FlankerRight:  return "FLANK_R";
        case PackRole::JukeSweeper:   return "SWEEPER";
        default:                      return "UNKNOWN";
    }
}

const char* PoliceDriveModeName(PoliceDriveMode m) {
    switch (m) {
        case PoliceDriveMode::Patrol:          return "PATROL";
        case PoliceDriveMode::PursuitRoad:     return "PURSUIT_ROAD";
        case PoliceDriveMode::PursuitTrail:    return "PURSUIT_TRAIL";
        case PoliceDriveMode::PursuitDirect:   return "PURSUIT_DIRECT";
        case PoliceDriveMode::OffroadRecovery: return "OFFROAD_RECOV";
        case PoliceDriveMode::UTurnReverse:    return "UTURN_REV";
        case PoliceDriveMode::UTurnHandbrake:  return "UTURN_HB";
        case PoliceDriveMode::BoxFront:        return "BOX_FRONT";
        case PoliceDriveMode::BoxRear:         return "BOX_REAR";
        case PoliceDriveMode::BoxLeft:         return "BOX_LEFT";
        case PoliceDriveMode::BoxRight:        return "BOX_RIGHT";
        case PoliceDriveMode::SwarmFront:      return "SWARM_FRONT";
        case PoliceDriveMode::SwarmLeft:       return "SWARM_LEFT";
        case PoliceDriveMode::SwarmRight:      return "SWARM_RIGHT";
        case PoliceDriveMode::SwarmRear:       return "SWARM_REAR";
        default:                               return "UNKNOWN";
    }
}

const char* SwarmStageName(SwarmStage s) {
    switch (s) {
        case SwarmStage::None:         return "NONE";
        case SwarmStage::Forming:      return "FORMING";
        case SwarmStage::BrakeSlam:    return "BRAKE_SLAM";
        case SwarmStage::FullStopHold: return "FULL_HOLD";
        case SwarmStage::Done:         return "DONE";
        default:                       return "?";
    }
}

const char* BoxSlotName(BoxSlot s) {
    switch (s) {
        case BoxSlot::None:  return "NONE";
        case BoxSlot::Front: return "BOX_F";
        case BoxSlot::Rear:  return "BOX_R";
        case BoxSlot::Left:  return "BOX_L";
        case BoxSlot::Right: return "BOX_RGT";
        default:             return "?";
    }
}

const char* SwarmSlotName(SwarmSlot s) {
    switch (s) {
        case SwarmSlot::None:  return "NONE";
        case SwarmSlot::Front: return "SWARM_F";
        case SwarmSlot::Left:  return "SWARM_L";
        case SwarmSlot::Right: return "SWARM_R";
        case SwarmSlot::Rear:  return "SWARM_REAR";
        default:               return "?";
    }
}

const char* PerfPresetName(PerfPreset p) {
    switch (p) {
        case PerfPreset::Stock:    return "STOCK";
        case PerfPreset::Enhanced: return "ENHANCED";
        case PerfPreset::Chaos:    return "CHAOS";
        default:                   return "ENHANCED";
    }
}

// ============================================================================
// R11: Halved Heat Escalation Rate
// ============================================================================
float ComputeHeatEscalationRate(int heat, float playerSpeedKph, float aggressionScale) {
    if (heat < 1 || heat >= 5) return 0.0f;
    float rate = (1.0f / (56.0f + (float)heat * 20.0f)) * aggressionScale;
    if (playerSpeedKph > 80.0f) rate *= 1.45f;
    if (playerSpeedKph > 140.0f) rate *= 1.35f;
    return rate;
}

// ============================================================================
// R9: Query Ahead Allied Cop (Police-Overtaking-Police)
// ============================================================================
bool FindAheadAlliedCop(uintptr_t selfVehicle, const ActorPose& selfPose,
                        const AlliedCopCandidate* units, int unitCount,
                        Vec3& outPos, float& outFwdSpeedCmS,
                        float desiredSpeedCmS) {
    if (!units || unitCount <= 0) return false;
    float effDesired = (desiredSpeedCmS > 0.0f) ? desiredSpeedCmS : selfPose.speedCmS;
    float bestLong = 1e9f;
    bool found = false;

    for (int i = 0; i < unitCount; ++i) {
        const auto& u = units[i];
        if (!u.valid || u.vehicle == 0 || u.vehicle == selfVehicle) continue;
        if (std::fabs(u.pos.z - selfPose.pos.z) > 450.0f) continue;

        float dx = u.pos.x - selfPose.pos.x;
        float dy = u.pos.y - selfPose.pos.y;
        float longAhead = dx * selfPose.fwdX + dy * selfPose.fwdY;
        if (longAhead < 250.0f || longAhead > 2200.0f) continue;

        float lat = dx * selfPose.rightX + dy * selfPose.rightY;
        if (std::fabs(lat) >= 260.0f) continue;

        if (u.fwdSpeedCmS >= effDesired - 300.0f) continue;

        if (longAhead < bestLong) {
            bestLong = longAhead;
            outPos = u.pos;
            outFwdSpeedCmS = u.fwdSpeedCmS;
            found = true;
        }
    }
    return found;
}

// ============================================================================
// R14: Low-Speed Boxing Coordinator
// ============================================================================
void UpdateBoxingCoordinator(BoxingState& st, const BoxingCoordInput& in,
                             const BoxingUnitInput* units, int unitCount) {
    float dt = ClampDir(in.dt, 0.001f, 0.25f);

    if (in.heat < 1 || in.swarmActive) {
        st = BoxingState{};
        return;
    }

    int unitsIn50m = 0;
    int unitsIn75m = 0;
    int offroadEligibleIn50m = 0;
    int nearbyBoxPoolIn50m = 0;
    float minUnitDistCm = 1e9f;

    if (units && unitCount > 0) {
        for (int i = 0; i < unitCount; ++i) {
            const auto& u = units[i];
            if (!u.vehicle) continue;
            if (u.distToPlayerCm < minUnitDistCm) minUnitDistCm = u.distToPlayerCm;
            if (u.distToPlayerCm <= 7500.0f) ++unitsIn75m;
            if (u.distToPlayerCm <= 5000.0f) {
                ++unitsIn50m;
                if (u.offroadCapable) ++offroadEligibleIn50m;
                if (std::fabs(u.pos.z - in.playerPos.z) <= 550.0f) ++nearbyBoxPoolIn50m;
            }
        }
    }

    // Entry / exit with hysteresis (offroad cap <= 40 kph entry, >= 45 kph exit)
    if (!st.active) {
        bool speedOk = in.playerOffroad ? (in.playerSpeedKph <= 40.0f) : (in.playerSpeedKph < 28.0f);
        if (!speedOk || unitsIn50m < BoxingState::kMinLowSpeedBoxCops) {
            st.boxingOffroadAllowed = false;
            st.offroadCapableReturnSec = 0.0f;
            st.pavedReturnSec = 0.0f;
            st.escapeSec = 0.0f;
            st.assignmentCount = 0;
            return;
        }
        st.active = true;
        st.reassignTimerSec = 0.0f;
        st.escapeSec = 0.0f;
    } else {
        // Exit hysteresis: >= 45 kph offroad, >= 23 kph paved (or 30 kph when bust >= 25%), < 2 units within 75 m, or > 45 kph & > 60 m for >= 2 s
        float pavedExitKph = (in.bustProgress >= 0.25f) ? 36.0f : 32.0f;
        if (in.playerOffroad ? (in.playerSpeedKph >= 45.0f) : (in.playerSpeedKph >= pavedExitKph)) {
            st = BoxingState{};
            return;
        }
        if (unitsIn75m < BoxingState::kMinLowSpeedBoxCops) {
            st = BoxingState{};
            return;
        }
        if (in.playerSpeedKph > 45.0f && minUnitDistCm > 6000.0f) {
            st.escapeSec += dt;
            if (st.escapeSec >= 2.0f) {
                st = BoxingState{};
                return;
            }
        } else {
            st.escapeSec = 0.0f;
        }
    }

    // Offroad < 2 exception & hysteresis
    if (in.playerOffroad) {
        st.pavedReturnSec = 0.0f;
        if (offroadEligibleIn50m < BoxingState::kMinLowSpeedBoxCops &&
            nearbyBoxPoolIn50m >= BoxingState::kMinLowSpeedBoxCops) {
            st.boxingOffroadAllowed = true;
            st.offroadCapableReturnSec = 0.0f;
        } else if (offroadEligibleIn50m >= BoxingState::kMinLowSpeedBoxCops) {
            if (st.boxingOffroadAllowed) {
                st.offroadCapableReturnSec += dt;
                if (st.offroadCapableReturnSec >= 1.5f) {
                    st.boxingOffroadAllowed = false;
                    st.offroadCapableReturnSec = 0.0f;
                }
            }
        } else {
            st.offroadCapableReturnSec = 0.0f;
        }
        if (minUnitDistCm > 7500.0f) {
            st.boxingOffroadAllowed = false;
        }
    } else {
        st.offroadCapableReturnSec = 0.0f;
        st.boxingOffroadAllowed = false;
        st.pavedReturnSec = 0.0f;
    }

    // Collect eligible boxers in 75 m envelope
    struct EligibleBoxer {
        uintptr_t vehicle;
        float longCm;
        float latCm;
        float distCm;
    };
    std::array<EligibleBoxer, 16> pool{};
    int poolCount = 0;

    if (units && unitCount > 0) {
        int lim = (unitCount < 16) ? unitCount : 16;
        for (int i = 0; i < lim; ++i) {
            const auto& u = units[i];
            if (!u.vehicle || u.distToPlayerCm > 7500.0f) continue;
            if (in.playerOffroad) {
                if (!u.offroadCapable) {
                    if (!st.boxingOffroadAllowed) continue;
                    if (std::fabs(u.pos.z - in.playerPos.z) > 550.0f) continue;
                }
            }
            float rx = u.pos.x - in.playerPos.x;
            float ry = u.pos.y - in.playerPos.y;
            float longCm = rx * in.playerFwdX + ry * in.playerFwdY;
            float latCm = rx * in.playerRightX + ry * in.playerRightY;
            pool[(size_t)poolCount++] = EligibleBoxer{ u.vehicle, longCm, latCm, u.distToPlayerCm };
        }
    }

    if (poolCount < BoxingState::kMinLowSpeedBoxCops) {
        st = BoxingState{};
        return;
    }

    auto inPool = [&](uintptr_t v) -> bool {
        if (!v) return false;
        for (int i = 0; i < poolCount; ++i) {
            if (pool[(size_t)i].vehicle == v) return true;
        }
        return false;
    };

    st.reassignTimerSec -= dt;
    bool needReassign = (st.reassignTimerSec <= 0.0f) || (st.assignmentCount == 0) ||
                        !inPool(st.frontUnit) || !inPool(st.rearUnit) ||
                        (poolCount >= 3 && !inPool(st.leftUnit) && !inPool(st.rightUnit)) ||
                        (poolCount >= 4 && (!inPool(st.leftUnit) || !inPool(st.rightUnit)));

    if (!needReassign) {
        for (int i = 0; i < st.assignmentCount; ++i) {
            st.assignments[(size_t)i].boxingOffroadAllowed = st.boxingOffroadAllowed;
        }
        return;
    }

    st.reassignTimerSec = 0.25f;
    std::array<bool, 16> used{};
    auto slotScore = [&](int idx, float targetLong, float targetLat, uintptr_t incumbent) -> float {
        float dl = pool[(size_t)idx].longCm - targetLong;
        float dr = pool[(size_t)idx].latCm - targetLat;
        float d = std::sqrt(dl * dl + dr * dr);
        if (pool[(size_t)idx].vehicle == incumbent && incumbent != 0) d -= 250.0f; // +250 cm incumbent hysteresis
        return d;
    };

    // 1. BoxFront (+480 cm)
    int bestF = -1;
    float bestFScore = 1e9f;
    for (int i = 0; i < poolCount; ++i) {
        float s = slotScore(i, +480.0f, 0.0f, st.frontUnit);
        if (s < bestFScore) { bestFScore = s; bestF = i; }
    }
    if (bestF >= 0) used[(size_t)bestF] = true;

    // 2. BoxRear (-480 cm)
    int bestR = -1;
    float bestRScore = 1e9f;
    for (int i = 0; i < poolCount; ++i) {
        if (used[(size_t)i]) continue;
        float s = slotScore(i, -480.0f, 0.0f, st.rearUnit);
        if (s < bestRScore) { bestRScore = s; bestR = i; }
    }
    if (bestR >= 0) used[(size_t)bestR] = true;

    // 3. Door Blockers
    int bestL = -1;
    int bestRgt = -1;
    int remaining = poolCount - (bestF >= 0 ? 1 : 0) - (bestR >= 0 ? 1 : 0);
    if (remaining == 1) {
        bool pickRight = (std::fabs(in.playerLatSpeedCmS) > 80.0f)
                             ? (in.playerLatSpeedCmS > 0.0f)
                             : (in.corridorMaxRightCm >= std::fabs(in.corridorMinLeftCm));
        int remIdx = -1;
        for (int i = 0; i < poolCount; ++i) {
            if (!used[(size_t)i]) { remIdx = i; break; }
        }
        if (remIdx >= 0) {
            if (pickRight) bestRgt = remIdx;
            else bestL = remIdx;
            used[(size_t)remIdx] = true;
        }
    } else if (remaining >= 2) {
        float bestLScore = 1e9f;
        for (int i = 0; i < poolCount; ++i) {
            if (used[(size_t)i]) continue;
            float s = slotScore(i, 0.0f, -240.0f, st.leftUnit);
            if (s < bestLScore) { bestLScore = s; bestL = i; }
        }
        if (bestL >= 0) used[(size_t)bestL] = true;

        float bestRgtScore = 1e9f;
        for (int i = 0; i < poolCount; ++i) {
            if (used[(size_t)i]) continue;
            float s = slotScore(i, 0.0f, +240.0f, st.rightUnit);
            if (s < bestRgtScore) { bestRgtScore = s; bestRgt = i; }
        }
        if (bestRgt >= 0) used[(size_t)bestRgt] = true;
    }

    st.frontUnit = (bestF >= 0) ? pool[(size_t)bestF].vehicle : 0;
    st.rearUnit  = (bestR >= 0) ? pool[(size_t)bestR].vehicle : 0;
    st.leftUnit  = (bestL >= 0) ? pool[(size_t)bestL].vehicle : 0;
    st.rightUnit = (bestRgt >= 0) ? pool[(size_t)bestRgt].vehicle : 0;

    st.assignmentCount = 0;
    auto pushAssign = [&](int idx, BoxSlot sl) {
        if (idx >= 0 && st.assignmentCount < 16) {
            st.assignments[(size_t)st.assignmentCount++] = BoxingAssignment{
                pool[(size_t)idx].vehicle, sl, st.boxingOffroadAllowed
            };
        }
    };
    pushAssign(bestF, BoxSlot::Front);
    pushAssign(bestR, BoxSlot::Rear);
    pushAssign(bestL, BoxSlot::Left);
    pushAssign(bestRgt, BoxSlot::Right);
}

// ============================================================================
// R14: High-Speed Swarm Coordinator
// ============================================================================
void UpdateSwarmCoordinator(SwarmState& st, const SwarmCoordInput& in,
                            const SwarmUnitInput* units, int unitCount) {
    float dt = ClampDir(in.dt, 0.001f, 0.25f);
    if (st.cooldownSec > 0.0f) {
        st.cooldownSec = (std::max)(0.0f, st.cooldownSec - dt);
    }

    auto finishOrAbort = [&](bool completed) {
        float cd = 105.0f;
        if (in.cooldownOverrideSec >= 0.0f) {
            cd = in.cooldownOverrideSec;
        } else if (!completed) {
            cd = 15.0f; // Short retry cooldown when Swarm aborts during Forming
        } else {
            std::mt19937 rng(st.rngSeed);
            std::uniform_real_distribution<float> dist(90.0f, 120.0f);
            cd = dist(rng);
            st.rngSeed = rng();
        }
        st.stage = SwarmStage::None;
        st.stageTimer = 0.0f;
        st.swarmElapsed = 0.0f;
        st.cooldownSec = cd;
        st.swarmOffroadAllowed = false;
        st.hasRearBlocker = false;
        st.frontUnit = 0;
        st.leftUnit = 0;
        st.rightUnit = 0;
        st.rearUnit = 0;
        st.assignmentCount = 0;
    };

    if (!in.enabled || in.heat < 2 || in.lowSpeedBoxActive) {
        if (st.stage != SwarmStage::None) finishOrAbort(st.stage != SwarmStage::Forming);
        return;
    }

    if (st.stage == SwarmStage::Done) {
        finishOrAbort(true);
        return;
    }

    // Entry precondition when idle (2+ cops allows Rolling Box Funnel to trigger reliably)
    if (st.stage == SwarmStage::None) {
        if (st.cooldownSec > 0.0f || in.playerSpeedKph <= 60.0f || !units || unitCount < 2) {
            return;
        }
        std::array<int, 16> elig{};
        int eligCount = 0;
        int lim = (unitCount < 16) ? unitCount : 16;
        for (int i = 0; i < lim; ++i) {
            if (units[i].vehicle && units[i].hasLOS && units[i].distToPlayerCm <= 5500.0f) {
                elig[(size_t)eligCount++] = i;
            }
        }
        if (eligCount < 2) return;

        std::sort(elig.begin(), elig.begin() + eligCount, [&](int a, int b) {
            return units[a].distToPlayerCm < units[b].distToPlayerCm;
        });

        st.frontUnit = units[elig[0]].vehicle;
        st.leftUnit  = units[elig[1]].vehicle;
        st.rightUnit = (eligCount >= 3) ? units[elig[2]].vehicle : 0;
        st.rearUnit  = 0;

        // Optional 4th closest (within 55 m) -> SwarmRear (may also pick non-LOS if within 55 m)
        if (eligCount >= 4) {
            st.rearUnit = units[elig[3]].vehicle;
        } else {
            float bestRearD = 5500.01f;
            for (int i = 0; i < lim; ++i) {
                uintptr_t v = units[i].vehicle;
                if (!v || v == st.frontUnit || v == st.leftUnit || v == st.rightUnit) continue;
                if (units[i].distToPlayerCm < bestRearD) {
                    bestRearD = units[i].distToPlayerCm;
                    st.rearUnit = v;
                }
            }
        }

        st.stage = SwarmStage::Forming;
        st.stageTimer = 0.0f;
        st.swarmElapsed = 0.0f;
        st.swarmOffroadAllowed = in.playerOffroad;
        st.hasRearBlocker = false;
        st.assignmentCount = 0;
        auto pushSw = [&](uintptr_t v, SwarmSlot sl) {
            if (v && st.assignmentCount < 4) {
                st.assignments[(size_t)st.assignmentCount++] = SwarmAssignment{ v, sl };
            }
        };
        pushSw(st.frontUnit, SwarmSlot::Front);
        pushSw(st.leftUnit, SwarmSlot::Left);
        pushSw(st.rightUnit, SwarmSlot::Right);
        pushSw(st.rearUnit, SwarmSlot::Rear);
        return;
    }

    // Active Swarm update
    st.stageTimer += dt;
    st.swarmElapsed += dt;
    st.swarmOffroadAllowed = in.playerOffroad;

    auto findUnit = [&](uintptr_t v) -> const SwarmUnitInput* {
        if (!v || !units) return nullptr;
        for (int i = 0; i < unitCount; ++i) {
            if (units[i].vehicle == v) return &units[i];
        }
        return nullptr;
    };

    const SwarmUnitInput* uF = findUnit(st.frontUnit);
    const SwarmUnitInput* uL = findUnit(st.leftUnit);
    const SwarmUnitInput* uR = findUnit(st.rightUnit);
    const SwarmUnitInput* uRear = findUnit(st.rearUnit);

    int alive65m = 0;
    float minDist = 1e9f;
    auto checkAlive = [&](const SwarmUnitInput* u) {
        if (!u) return;
        if (u->distToPlayerCm < minDist) minDist = u->distToPlayerCm;
        if (u->distToPlayerCm <= 6500.0f) ++alive65m;
    };
    checkAlive(uF);
    checkAlive(uL);
    checkAlive(uR);
    checkAlive(uRear);

    st.hasRearBlocker = (uRear != nullptr && uRear->distToPlayerCm <= 1000.0f);

    if (!uF || alive65m < 2) {
        finishOrAbort(st.stage != SwarmStage::Forming);
        return;
    }
    if (st.stage != SwarmStage::FullStopHold && st.swarmElapsed > 18.0f) {
        finishOrAbort(st.stage != SwarmStage::Forming);
        return;
    }
    if (st.stage != SwarmStage::Forming && in.playerSpeedKph > 35.0f && minDist > 2000.0f) {
        finishOrAbort(true);
        return;
    }

    if (st.stage == SwarmStage::Forming) {
        bool frontPlanted = (uF->longLeadCm >= 480.0f && uF->longLeadCm <= 1100.0f &&
                             std::fabs(uF->latErrCm) < 210.0f);
        bool straightEnough = (uF->upcomingCurvatureRadPerM < 0.012f);
        bool doorBoxed = (uL && uL->distToPlayerCm <= 600.0f) ||
                         (uR && uR->distToPlayerCm <= 600.0f) ||
                         (uRear && uRear->distToPlayerCm <= 750.0f);
        if (frontPlanted && straightEnough && doorBoxed) {
            st.stage = SwarmStage::BrakeSlam;
            st.stageTimer = 0.0f;
        }
    } else if (st.stage == SwarmStage::BrakeSlam) {
        if (in.playerSpeedKph < 10.0f && minDist <= 1000.0f) {
            st.stage = SwarmStage::FullStopHold;
            st.stageTimer = 0.0f;
        }
    } else if (st.stage == SwarmStage::FullStopHold) {
        if (in.playerSpeedKph > 35.0f && minDist > 1800.0f) {
            finishOrAbort(true);
            return;
        }
    }
}

bool UpdateBustMeter(BustMeterState& st, float playerSpeedKph, int closeCopsWithin12m,
                     float bustSeconds, float dt) {
    dt = ClampDir(dt, 0.001f, 0.1f);
    float duration = (std::max)(bustSeconds, 1.5f);

    if (playerSpeedKph < 12.0f && closeCopsWithin12m >= 1) {
        float boxMult = (closeCopsWithin12m >= 2) ? 1.45f : 1.0f;
        st.progress = ClampDir(st.progress + (dt / duration) * boxMult, 0.0f, 1.0f);
        if (st.progress >= 1.0f) {
            st.triggered = true;
            return true;
        }
    } else if (playerSpeedKph > 18.0f || closeCopsWithin12m == 0) {
        st.progress = ClampDir(st.progress - dt * 0.45f, 0.0f, 1.0f);
    } else {
        st.progress = ClampDir(st.progress - dt * 0.12f, 0.0f, 1.0f);
    }
    st.triggered = false;
    return false;
}

bool UpdatePursuitCooldown(CooldownSyncState& st, const CooldownSyncInput& in) {
    float dt = ClampDir(in.dt, 0.001f, 0.1f);
    if (in.vanillaSuspect) {
        st.syncedWithVanilla = true;
    }

    if (st.syncedWithVanilla && !in.vanillaSuspect) {
        st.progress = 1.0f;
        return true;
    }

    bool spotted = in.hasLOS || (in.vanillaSuspect && !in.vanillaOutOfSight);
    if (spotted) {
        st.timeSinceLOS = 0.0f;
        st.progress = (std::max)(0.0f, st.progress - dt * 0.35f);
        return false;
    }

    st.timeSinceLOS += dt;
    if (st.timeSinceLOS < 4.0f) {
        return false;
    }

    float baseSec = in.vanillaSuspect ? 55.0f : 45.0f;
    float coolSec = baseSec + (float)ClampDir((float)in.heat, 1.0f, 5.0f) * 10.0f;
    st.progress = ClampDir(st.progress + dt / coolSec, 0.0f, 1.0f);

    if (in.vanillaSuspect) {
        if (st.progress > 0.94f) st.progress = 0.94f;
        return false;
    }

    return (st.progress >= 1.0f);
}

DistanceGCAction EvaluateDistanceGC(DistanceGCState& st, float& farGt250Sec,
                                    bool inPursuit, bool holdingAmbush,
                                    bool overBudget, float distCm, float dt) {
    dt = ClampDir(dt, 0.001f, 0.25f);
    if (!inPursuit || holdingAmbush || distCm <= 25000.0f) {
        farGt250Sec = 0.0f;
        return DistanceGCAction::None;
    }

    farGt250Sec += dt;
    if (farGt250Sec < 2.5f) {
        return DistanceGCAction::None;
    }

    farGt250Sec = 0.0f;
    if (overBudget) {
        return DistanceGCAction::DespawnOverBudget;
    }
    if (st.frontRespawnCooldownSec > 0.0f) {
        return (distCm > 65000.0f) ? DistanceGCAction::DespawnCooldown : DistanceGCAction::None;
    }

    ++st.frontRespawnCount;
    if (st.frontRespawnCount >= 7) {
        st.frontRespawnCooldownSec = 120.0f;
        st.frontRespawnCount = 0;
    }
    return DistanceGCAction::RelocateAhead;
}

bool EvaluateWorldAuthority(uintptr_t worldPtr, uintptr_t authorityGameModePtr) {
    return (worldPtr != 0) && (authorityGameModePtr != 0);
}

bool ShouldDestroyOnDistanceGC(bool isModSpawnedRhino) {
    return isModSpawnedRhino;
}

RhinoPruneReason EvaluateRhinoPrune(float distToPlayerCm, uint64_t untickedMs) {
    if (distToPlayerCm > 45000.0f) return RhinoPruneReason::Distance450m;
    if (untickedMs > 15000ULL) return RhinoPruneReason::Unticked15s;
    return RhinoPruneReason::None;
}

bool UpdateRhinoMissedPassTimer(bool& engagedClose, float& missedPassSec,
                                float distToPlayerCm, float dotPlayerFwdToRhino, float dt) {
    dt = ClampDir(dt, 0.0f, 0.25f);
    if (distToPlayerCm < 12000.0f) {
        engagedClose = true;
    }
    if (!engagedClose) return false;
    if (dotPlayerFwdToRhino < -0.35f && distToPlayerCm > 2500.0f) {
        if (distToPlayerCm > 22000.0f) {
            return true;
        }
        missedPassSec += dt;
        if (missedPassSec >= 12.0f) {
            return true;
        }
    } else if (distToPlayerCm <= 2500.0f || dotPlayerFwdToRhino > 0.10f) {
        missedPassSec = (std::max)(0.0f, missedPassSec - dt * 2.0f);
    }
    return false;
}

PoliceSpawnKind SelectSmallPursuerKind(int heat, uint32_t rotationIdx) {
    if (heat <= 1) {
        static constexpr PoliceSpawnKind kH1[3] = {
            PoliceSpawnKind::PoliceSedan, PoliceSpawnKind::PoliceSedan, PoliceSpawnKind::NukeGT
        };
        return kH1[rotationIdx % 3];
    }
    if (heat == 2) {
        static constexpr PoliceSpawnKind kH2[3] = {
            PoliceSpawnKind::PoliceSedan, PoliceSpawnKind::NukeGT, PoliceSpawnKind::PoliceInterceptor
        };
        return kH2[rotationIdx % 3];
    }
    static constexpr PoliceSpawnKind kHigh[4] = {
        PoliceSpawnKind::NukeGT,
        PoliceSpawnKind::ZydroPolice,
        PoliceSpawnKind::PoliceSedan,
        PoliceSpawnKind::PoliceInterceptor
    };
    return kHigh[rotationIdx % 4];
}

bool SubsystemFaultGovernor::RecordFault(ModSubsystem s) {
    size_t idx = (size_t)s;
    if (idx >= (size_t)ModSubsystem::Count) return false;
    if (disabled[idx]) return false;
    ++counts[idx];
    if (counts[idx] >= kMaxFaults) {
        disabled[idx] = true;
        return true;
    }
    return false;
}

bool SubsystemFaultGovernor::IsDisabled(ModSubsystem s) const {
    size_t idx = (size_t)s;
    if (idx >= (size_t)ModSubsystem::Count) return false;
    return disabled[idx];
}

void SubsystemFaultGovernor::Reset() {
    counts.fill(0);
    disabled.fill(false);
}

bool ShouldThrottleSubsystems(uint32_t lastFrameUs, uint32_t budgetUs) {
    return lastFrameUs > budgetUs;
}

// ============================================================================
// PursuitDirector Core (Available in both Live & AI_UNIT_TEST_BUILD)
// ============================================================================
PursuitDirector& PursuitDirector::Get() {
    static PursuitDirector instance;
    return instance;
}

void PursuitDirector::Configure(const DirectorConfig& cfg) {
    m_cfg = cfg;
}

void PursuitDirector::BeginDriverFrame() {
    m_lastDriverUs.store(m_accumDriverUs.exchange(0u, std::memory_order_relaxed), std::memory_order_relaxed);
}

void PursuitDirector::AddDriverUs(uint32_t us) {
    m_accumDriverUs.fetch_add(us, std::memory_order_relaxed);
}

void PursuitDirector::SetLastHudUs(uint32_t us) {
    m_lastHudUs.store(us, std::memory_order_relaxed);
    uint32_t dirUs = m_lastDirectorUs.load(std::memory_order_relaxed);
    uint32_t drvUs = m_lastDriverUs.load(std::memory_order_relaxed);
    uint32_t totUs = dirUs + drvUs + us;
    m_lastTotalUs.store(totUs, std::memory_order_relaxed);
    m_overBudgetThrottle.store(ShouldThrottleSubsystems(totUs), std::memory_order_relaxed);
}

bool PursuitDirector::IsOverBudgetThrottled() const {
    return m_overBudgetThrottle.load(std::memory_order_relaxed);
}

bool PursuitDirector::IsUnitReleasedToVanilla(uintptr_t vehicle) const {
    if (!vehicle) return false;
    for (const auto& u : m_units) {
        if (u.vehicle == vehicle) return u.releasedToVanilla;
    }
    return false;
}

void PursuitDirector::GetCachedTraffic(const NearbyVehicleSample*& outSamples, int& outCount) const {
    outSamples = m_cachedTraffic.data();
    outCount = m_cachedTrafficCount;
}

void PursuitDirector::ReportUnit(uintptr_t vehicle, uintptr_t ctrl, Vec3 pos, float distToPlayerCm,
                                 bool hasLOS, bool isHeavyRhino, bool offroadCapable,
                                 PoliceDriveMode mode, int32_t currentNode, uint32_t roadId,
                                 float fwdX, float fwdY, float fwdSpeedCmS) {
    if (!vehicle) return;
    uint64_t nowMs = GetTickCount64();

    UnitRecord* slot = nullptr;
    UnitRecord* empty = nullptr;
    UnitRecord* oldest = &m_units[0];
    uint64_t oldestMs = UINT64_MAX;

    for (auto& u : m_units) {
        if (u.vehicle == vehicle) { slot = &u; break; }
        if (u.vehicle == 0 && !empty) empty = &u;
        if (u.lastSeenMs < oldestMs) { oldestMs = u.lastSeenMs; oldest = &u; }
    }
    if (!slot) {
        slot = empty ? empty : oldest;
        *slot = UnitRecord{};
        slot->vehicle = vehicle;
    } else if (slot->releasedToVanilla) {
        if (m_heat == 0 || distToPlayerCm < 15000.0f ||
            (m_gcState.frontRespawnCooldownSec <= 0.0f && m_activeCount < EffectivePackCap())) {
            slot->releasedToVanilla = false;
        }
    }

    slot->ctrl = ctrl;
    slot->pos = pos;
    slot->distCm = distToPlayerCm;
    slot->lastSeenMs = nowMs;
    slot->hasLOS = hasLOS;
    slot->isRhino = isHeavyRhino;
    slot->offroadCapable = offroadCapable || isHeavyRhino;
    slot->mode = mode;
    slot->currentNode = currentNode;
    slot->roadId = roadId;
    slot->fwdX = fwdX;
    slot->fwdY = fwdY;
    slot->fwdSpeedCmS = fwdSpeedCmS;

    if (isHeavyRhino) {
        for (auto& r : m_activeRhinos) {
            if (r.actor == vehicle) {
                r.lastTickedMs = nowMs;
                break;
            }
        }
    }
}

int PursuitDirector::CollectOtherUnitPositions(uintptr_t excludeVehicle, Vec3* outPos, int maxOut) const {
    if (!outPos || maxOut <= 0) return 0;
    uint64_t nowMs = GetTickCount64();
    int n = 0;
    for (const auto& u : m_units) {
        if (!u.vehicle || u.vehicle == excludeVehicle) continue;
        if (nowMs - u.lastSeenMs > 3000) continue;
        if (n < maxOut) outPos[n++] = u.pos;
    }
    return n;
}

int PursuitDirector::CollectOtherPoliceSamples(uintptr_t excludeVehicle, NearbyVehicleSample* outSamples, int maxOut) const {
    if (!outSamples || maxOut <= 0) return 0;
    uint64_t nowMs = GetTickCount64();
    int n = 0;
    for (const auto& u : m_units) {
        if (!u.vehicle || u.vehicle == excludeVehicle || u.releasedToVanilla) continue;
        if (nowMs - u.lastSeenMs > 1500ULL) continue;
        if (n >= maxOut) break;
        NearbyVehicleSample s{};
        s.actor = u.vehicle;
        s.pos = u.pos;
        s.vel = Vec3{ u.fwdX * u.fwdSpeedCmS, u.fwdY * u.fwdSpeedCmS, 0.0f };
        s.fwdX = u.fwdX;
        s.fwdY = u.fwdY;
        s.halfWidthCm = 115.0f;
        s.halfLengthCm = 240.0f;
        outSamples[n++] = s;
    }
    return n;
}

int PursuitDirector::CopyRecentTeleportSpots(TeleportReservation* outSpots, int maxOut) const {
    if (!outSpots || maxOut <= 0) return 0;
    int take = (maxOut < (int)kMaxTeleportSpots) ? maxOut : (int)kMaxTeleportSpots;
    for (int i = 0; i < take; ++i) outSpots[i] = m_recentTeleports[(size_t)i];
    return take;
}

void PursuitDirector::ReserveTeleportSpot(Vec3 pos, uint64_t nowMs) {
    m_recentTeleports[(size_t)m_recentTpCursor] = TeleportReservation{ pos, nowMs };
    m_recentTpCursor = (m_recentTpCursor + 1) % (int)kMaxTeleportSpots;
}

int PursuitDirector::EffectivePackCap() const {
    int hIdx = (m_heat < 0) ? 0 : ((m_heat > 5) ? 5 : m_heat);
    int cap = m_cfg.maxPoliceByHeat[hIdx];
    if (m_preset == PerfPreset::Chaos && m_heat >= 3) cap += 2;
    else if (m_preset == PerfPreset::Stock && cap > 5) cap = 5;
    return cap;
}

void PursuitDirector::ReassignPackRoles() {
    uint64_t nowMs = GetTickCount64();

    std::array<int, kMaxUnits> liveIdx{};
    int liveCnt = 0;
    int close12m = 0;
    bool anyLOS = false;
    bool rhinoPresent = false;

    for (int i = 0; i < (int)kMaxUnits; ++i) {
        auto& u = m_units[(size_t)i];
        if (!u.vehicle) continue;
        if (nowMs - u.lastSeenMs > 2000) {
            u.vehicle = 0;
            u.releasedToVanilla = false;
            continue;
        }
        if (u.releasedToVanilla) {
            u.role = PackRole::Patrol;
            u.overBudget = false;
            continue;
        }
        liveIdx[(size_t)liveCnt++] = i;
        if (u.distCm <= 1200.0f) ++close12m;
        if (u.hasLOS) anyLOS = true;
    }

    std::sort(liveIdx.begin(), liveIdx.begin() + liveCnt, [&](int a, int b) {
        return m_units[(size_t)a].distCm < m_units[(size_t)b].distCm;
    });

    m_activeCount = liveCnt;
    m_closeCops12m = close12m;
    if (liveCnt > 0) m_hasLOS = anyLOS;

    int cap = EffectivePackCap();

    const auto& prof = SuspectLearner::Get().Profile();
    int offroadSlots = m_playerDeepOffroad ? 2 : 0;
    int assignedOffroad = 0;

    // P3: Track assignedOffroad separately from rank; ONLY HeavyRhino units may go offroad.
    for (int rank = 0; rank < liveCnt; ++rank) {
        auto& u = m_units[(size_t)liveIdx[(size_t)rank]];
        u.overBudget = (rank >= cap && u.distCm > 6500.0f);

        if (m_heat == 0) {
            u.role = PackRole::Patrol;
            continue;
        }

        if (u.isRhino && m_heat >= 4) {
            u.role = PackRole::HeavyRhino;
            rhinoPresent = true;
            continue;
        }

        if (m_playerDeepOffroad && u.isRhino && assignedOffroad < offroadSlots) {
            u.role = PackRole::OffroadHunter;
            ++assignedOffroad;
            continue;
        }

        switch (rank) {
            case 0: u.role = PackRole::LeadTailPIT; break;
            case 1: u.role = PackRole::Interceptor; break;
            case 2: u.role = (m_heat >= 3) ? PackRole::FlankerLeft : PackRole::LeadTailPIT; break;
            case 3: u.role = (m_heat >= 3) ? PackRole::FlankerRight : PackRole::Interceptor; break;
            default:
                u.role = (prof.EffJuke() > 0.40f) ? PackRole::JukeSweeper : PackRole::Interceptor;
                break;
        }
    }
    m_rhinoActive = rhinoPresent;
}

bool PursuitDirector::HasActiveRhinoType(bool isDuro) const {
    for (const auto& r : m_activeRhinos) {
        if (r.actor && r.isDuro == isDuro) return true;
    }
    return false;
}

int PursuitDirector::ActiveRhinoCount() const {
    int cnt = 0;
    for (const auto& r : m_activeRhinos) {
        if (r.actor) ++cnt;
    }
    return cnt;
}

void PursuitDirector::RemoveActiveRhino(uintptr_t vehicle) {
    if (!vehicle) return;
    for (auto& r : m_activeRhinos) {
        if (r.actor == vehicle) {
            r = ActiveRhinoSlot{};
        }
    }
}

void PursuitDirector::RegisterSpawnedRhino(uintptr_t vehicle, bool isDuro, float groundZ) {
    if (!vehicle) return;
    uint64_t nowMs = GetTickCount64();
    for (auto& r : m_activeRhinos) {
        if (r.actor == vehicle) {
            r.isDuro = isDuro;
            r.spawnMs = nowMs;
            r.lastTickedMs = nowMs;
            r.expectedGroundZ = groundZ;
            r.groundChecked = false;
            return;
        }
    }
    // Enforce hard cap: at most 1 active Muhan_Police + 1 active Duro at any time.
    for (auto& r : m_activeRhinos) {
        if (r.actor != 0 && r.isDuro == isDuro) {
            uintptr_t oldActor = r.actor;
#ifndef AI_UNIT_TEST_BUILD
            TraceLogger::Get().Logf("GC_DESPAWN actor=%p reason=RHINO_PRUNE detail=CAP_REPLACE type=%s",
                                    (void*)oldActor, isDuro ? "DURO" : "MUHAN");
#ifdef AI_DEV_STRESS_TESTER
            DrivingDebugger::Get().LogEvent("GC_DESPAWN", "reason=RHINO_PRUNE detail=CAP_REPLACE");
#endif
            UEBridge::Get().DestroySpawnedPoliceActor(oldActor);
#endif
            PolicePursuitDriver::Get().ReleaseUnitSlot(oldActor);
            for (auto& u : m_units) {
                if (u.vehicle == oldActor) u = UnitRecord{};
            }
            r = ActiveRhinoSlot{};
            r.actor = vehicle;
            r.isDuro = isDuro;
            r.spawnMs = nowMs;
            r.lastTickedMs = nowMs;
            r.undercoverAttempts = 1;
            r.undercoverDone = false;
            r.lastRetryMs = nowMs;
            r.groundChecked = false;
            r.expectedGroundZ = groundZ;
            return;
        }
    }
    for (auto& r : m_activeRhinos) {
        if (r.actor == 0) {
            r.actor = vehicle;
            r.isDuro = isDuro;
            r.spawnMs = nowMs;
            r.lastTickedMs = nowMs;
            r.undercoverAttempts = 1;
            r.undercoverDone = false;
            r.lastRetryMs = nowMs;
            r.groundChecked = false;
            r.expectedGroundZ = groundZ;
            return;
        }
    }
    size_t oldestIdx = 0;
    for (size_t i = 1; i < kMaxActiveRhinos; ++i) {
        if (m_activeRhinos[i].spawnMs < m_activeRhinos[oldestIdx].spawnMs) oldestIdx = i;
    }
    auto& dst = m_activeRhinos[oldestIdx];
    if (dst.actor) {
        uintptr_t evicted = dst.actor;
#ifndef AI_UNIT_TEST_BUILD
        TraceLogger::Get().Logf("GC_DESPAWN actor=%p reason=RHINO_PRUNE detail=SLOT_EVICT type=%s",
                                (void*)evicted, dst.isDuro ? "DURO" : "MUHAN");
#ifdef AI_DEV_STRESS_TESTER
        DrivingDebugger::Get().LogEvent("GC_DESPAWN", "reason=RHINO_PRUNE detail=SLOT_EVICT");
#endif
        UEBridge::Get().DestroySpawnedPoliceActor(evicted);
#endif
        PolicePursuitDriver::Get().ReleaseUnitSlot(evicted);
        for (auto& u : m_units) {
            if (u.vehicle == evicted) u = UnitRecord{};
        }
    }
    dst = ActiveRhinoSlot{};
    dst.actor = vehicle;
    dst.isDuro = isDuro;
    dst.spawnMs = nowMs;
    dst.lastTickedMs = nowMs;
    dst.undercoverAttempts = 1;
    dst.undercoverDone = false;
    dst.lastRetryMs = nowMs;
    dst.groundChecked = false;
    dst.expectedGroundZ = groundZ;
}

void PursuitDirector::SetRhinoTimesForTest(uintptr_t vehicle, uint64_t spawnMs, uint64_t lastTickedMs) {
    for (auto& r : m_activeRhinos) {
        if (r.actor == vehicle) {
            r.spawnMs = spawnMs;
            r.lastTickedMs = lastTickedMs;
            return;
        }
    }
}

int PursuitDirector::PruneRhinosForTest(uint64_t nowMs, const uintptr_t* vehs, const float* distsCm, int count,
                                        uintptr_t* outPruned, int maxOut) {
    int pruned = 0;
    for (auto& r : m_activeRhinos) {
        if (!r.actor) continue;
        float distCm = 0.0f;
        if (vehs && distsCm && count > 0) {
            for (int i = 0; i < count; ++i) {
                if (vehs[i] == r.actor) { distCm = distsCm[i]; break; }
            }
        }
        uint64_t unticked = (nowMs >= r.lastTickedMs) ? (nowMs - r.lastTickedMs) : 0ULL;
        if (EvaluateRhinoPrune(distCm, unticked) != RhinoPruneReason::None) {
            if (outPruned && pruned < maxOut) outPruned[pruned] = r.actor;
            ++pruned;
            for (auto& u : m_units) {
                if (u.vehicle == r.actor) u = UnitRecord{};
            }
            r = ActiveRhinoSlot{};
        }
    }
    return pruned;
}

bool PursuitDirector::IsTrackedRhino(uintptr_t vehicle) const {
    if (!vehicle) return false;
    for (const auto& r : m_activeRhinos) {
        if (r.actor == vehicle) return true;
    }
    return false;
}

bool PursuitDirector::IsTrackedSmallPursuer(uintptr_t vehicle) const {
    if (!vehicle) return false;
    for (uintptr_t a : m_spawnedPursuers) {
        if (a == vehicle) return true;
    }
    return false;
}

void PursuitDirector::RemoveTrackedSmallPursuer(uintptr_t vehicle) {
    if (!vehicle) return;
    for (auto& a : m_spawnedPursuers) {
        if (a == vehicle) a = 0;
    }
}

void PursuitDirector::RegisterSpawnedSmallPursuer(uintptr_t vehicle) {
    if (!vehicle) return;
    for (auto& a : m_spawnedPursuers) {
        if (a == vehicle) return;
    }
    for (auto& a : m_spawnedPursuers) {
        if (a == 0) { a = vehicle; return; }
    }
    m_spawnedPursuers[0] = vehicle;
}

PackRole PursuitDirector::GetAssignedRole(uintptr_t vehicle) const {
    for (const auto& u : m_units) {
        if (u.vehicle == vehicle) return u.role;
    }
    return (m_heat > 0) ? PackRole::LeadTailPIT : PackRole::Patrol;
}

bool PursuitDirector::IsUnitOverBudget(uintptr_t vehicle) const {
    for (const auto& u : m_units) {
        if (u.vehicle == vehicle) return u.overBudget;
    }
    return false;
}

BoxSlot PursuitDirector::GetBoxSlot(uintptr_t vehicle, bool& outBoxingOffroadAllowed) const {
    outBoxingOffroadAllowed = m_boxState.boxingOffroadAllowed;
    if (!m_boxState.active || !vehicle) return BoxSlot::None;
    for (int i = 0; i < m_boxState.assignmentCount; ++i) {
        if (m_boxState.assignments[(size_t)i].vehicle == vehicle) {
            return m_boxState.assignments[(size_t)i].slot;
        }
    }
    return BoxSlot::None;
}

SwarmSlot PursuitDirector::GetSwarmSlot(uintptr_t vehicle, SwarmStage& outStage,
                                        bool& outHasRearBlocker, bool& outSwarmOffroadAllowed) const {
    outStage = m_swarmState.stage;
    outHasRearBlocker = m_swarmState.hasRearBlocker;
    outSwarmOffroadAllowed = m_swarmState.swarmOffroadAllowed;
    if (m_swarmState.stage == SwarmStage::None || m_swarmState.stage == SwarmStage::Done || !vehicle) {
        return SwarmSlot::None;
    }
    for (int i = 0; i < m_swarmState.assignmentCount; ++i) {
        if (m_swarmState.assignments[(size_t)i].vehicle == vehicle) {
            return m_swarmState.assignments[(size_t)i].slot;
        }
    }
    return SwarmSlot::None;
}

bool PursuitDirector::QueryAheadAlliedCop(uintptr_t selfVehicle, const ActorPose& selfPose,
                                          Vec3& outPos, float& outFwdSpeedCmS,
                                          float desiredSpeedCmS) const {
    uint64_t nowMs = GetTickCount64();
    std::array<AlliedCopCandidate, kMaxUnits> cands{};
    int count = 0;
    for (const auto& u : m_units) {
        if (!u.vehicle || u.vehicle == selfVehicle || u.releasedToVanilla) continue;
        if (nowMs - u.lastSeenMs > 2500ULL) continue;
        cands[(size_t)count++] = AlliedCopCandidate{ u.vehicle, u.pos, u.fwdSpeedCmS, true };
    }
    return FindAheadAlliedCop(selfVehicle, selfPose, cands.data(), count,
                              outPos, outFwdSpeedCmS, desiredSpeedCmS);
}

bool PursuitDirector::GetCachedPlayerFrame(ActorPose& outPose, RoadCorridorBounds& outCorridor,
                                           const uintptr_t*& outTrailers, int& outTrailerCount) const {
    if (!m_cachedPlayerPose.valid || m_cachedPlayerPawn == 0) {
        outTrailers = nullptr;
        outTrailerCount = 0;
        return false;
    }
    outPose = m_cachedPlayerPose;
    outCorridor = m_cachedPlayerCorridor;
    outTrailers = m_cachedPlayerTrailers.data();
    outTrailerCount = m_cachedPlayerTrailerCount;
    return true;
}

void PursuitDirector::SetCachedPlayerFrameForTest(uintptr_t playerPawn, const ActorPose& pose,
                                                  const RoadCorridorBounds& corridor,
                                                  const uintptr_t* trailers, int trailerCount) {
    m_cachedPlayerPawn = playerPawn;
    m_cachedPlayerPose = pose;
    m_cachedPlayerCorridor = corridor;
    m_cachedPlayerTrailers.fill(0);
    int cnt = (trailerCount < 0) ? 0 : ((trailerCount > 12) ? 12 : trailerCount);
    for (int i = 0; i < cnt; ++i) {
        m_cachedPlayerTrailers[(size_t)i] = trailers ? trailers[i] : 0;
    }
    m_cachedPlayerTrailerCount = cnt;
    m_cachedPlayerFrameId = ++m_frameId;
}

DirectorSnapshot PursuitDirector::Snapshot() const {
    DirectorSnapshot s{};
    s.heat = m_heat;
    s.heatProgress = m_heatProgress;
    s.hasLOS = m_hasLOS;
    s.cooldownProgress = m_cooldown.progress;
    s.bustProgress = m_bust.progress;
    s.activePolice = m_activeCount;
    int hIdx = (m_heat < 0) ? 0 : ((m_heat > 5) ? 5 : m_heat);
    s.maxPoliceBudget = m_cfg.maxPoliceByHeat[hIdx];
    s.closeCops12m = m_closeCops12m;
    s.appliedTrafficDensity = (m_appliedTrafficDensity > 0.0f) ? m_appliedTrafficDensity : m_cfg.baseTrafficDensity;
    s.swarmActive = (m_swarmState.stage == SwarmStage::Forming ||
                     m_swarmState.stage == SwarmStage::BrakeSlam ||
                     m_swarmState.stage == SwarmStage::FullStopHold);
    s.swarmStage = m_swarmState.stage;
    s.boxActive = m_boxState.active;
    s.rhinoActive = m_rhinoActive;
    int rCnt = 0;
    for (const auto& r : m_activeRhinos) {
        if (r.actor) ++rCnt;
    }
    s.activeRhinoCount = rCnt;
    s.frontRespawnCount = m_gcState.frontRespawnCount;
    s.frontRespawnCooldownSec = m_gcState.frontRespawnCooldownSec;
    s.bannerEvaded = (m_bannerEvadedTimer > 0.0f);
    s.bannerBusted = (m_bannerBustedTimer > 0.0f);
    s.preset = m_preset;
    s.lastSeenPos = m_lastSeenPos;
    s.hasLastSeen = m_hasLastSeen;
    s.playerOffroad = m_playerOffroad;
    s.playerDeepOffroad = m_playerDeepOffroad;
    s.clearGraceActive = (m_clearGraceTimer > 0.0f);
    s.playerInWater = m_playerInWater;
    s.waterHunterVeh[0] = m_waterHunterVeh[0];
    s.waterHunterVeh[1] = m_waterHunterVeh[1];
#ifndef AI_UNIT_TEST_BUILD
    s.damageBlockedCount = UEBridge::Get().DamageBlockedCount();
    s.slotEvictions = PolicePursuitDriver::Get().SlotEvictionCount();
#ifdef AI_DEV_STRESS_TESTER
    s.mistakeCount = DrivingDebugger::Get().TotalMistakeCount();
#endif
#endif
    s.lastDirectorUs = m_lastDirectorUs.load(std::memory_order_relaxed);
    s.lastDriverUs = m_lastDriverUs.load(std::memory_order_relaxed);
    s.lastHudUs = m_lastHudUs.load(std::memory_order_relaxed);
    s.lastTotalUs = m_lastTotalUs.load(std::memory_order_relaxed);
    s.overBudgetThrottle = m_overBudgetThrottle.load(std::memory_order_relaxed);
    return s;
}

#ifndef AI_UNIT_TEST_BUILD

void PursuitDirector::SaveProfileNow() {
    if (!m_profilePath.empty()) {
        SuspectLearner::Get().SaveAtomic(m_profilePath);
    }
}

void PursuitDirector::LoadProfileNow() {
    if (!m_profilePath.empty()) {
        if (SuspectLearner::Get().LoadFromFile(m_profilePath)) {
            const auto& p = SuspectLearner::Get().Profile();
            MT_LOG("SuspectLearner loaded career profile: Off=%.2f Onc=%.2f Jk=%.2f AvgSpd=%.0f Pursuits=%u Busts=%u Evasions=%u",
                   p.careerOffroad, p.careerOncoming, p.careerJuke, p.careerAvgSpeedKph,
                   p.pursuitsTotal, p.bustsTotal, p.evasionsTotal);
        }
    }
}

void PursuitDirector::ApplyEngineCVarsNow() {
    auto& bridge = UEBridge::Get();
    if (!bridge.GetWorldPointers().world) return;

    int tickPerFrame = m_cfg.trafficTickPerFrame;
    if (m_preset == PerfPreset::Stock) tickPerFrame = 15;
    else if (m_preset == PerfPreset::Chaos) tickPerFrame = 30;

    wchar_t buf[96];
    std::swprintf(buf, 96, L"mh.useAIVehicleAsyncSweep %d", m_cfg.asyncSweep ? 1 : 0);
    bridge.ExecuteConsoleCommand(buf);
    std::swprintf(buf, 96, L"mh.useMultithreadTire %d", m_cfg.multithreadTire ? 1 : 0);
    bridge.ExecuteConsoleCommand(buf);
    std::swprintf(buf, 96, L"mh.trafficTickPerFrame %d", tickPerFrame);
    bridge.ExecuteConsoleCommand(buf);
    bridge.ExecuteConsoleCommand(L"mh.aiVehicleMaxDistance 55000");
    bridge.ExecuteConsoleCommand(L"mh.aiVehicleSpawnMinDistance 18000");
    m_cvarsApplied = true;
    UpdateTrafficDensityForHeat();
    MT_LOG("PursuitDirector: applied engine threading/LOD CVars (preset=%s, trafficTick=%d)",
           PerfPresetName(m_preset), tickPerFrame);
}

void PursuitDirector::UpdateTrafficDensityForHeat() {
    auto& bridge = UEBridge::Get();
    if (!bridge.GetWorldPointers().world) return;

    int wantPursuitLod = (m_heat > 0) ? 1 : 0;
    if (wantPursuitLod != m_lastLodPursuitState) {
        m_lastLodPursuitState = wantPursuitLod;
        if (wantPursuitLod) {
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD0MaxOverride 32");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD1MaxOverride 72");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD2MaxOverride 110");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD1Distance 16000");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD2Distance 32000");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD3Distance 40000");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD4Distance 50000");
            bridge.ExecuteConsoleCommand(L"mh.aiVehicleMaxDistance 55000");
            bridge.ExecuteConsoleCommand(L"mh.policePullOverStopSpeed -1");
            bridge.ExecuteConsoleCommand(L"mh.policePullOverStopDistance -1");
        } else {
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD0MaxOverride 0");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD1MaxOverride 0");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD2MaxOverride 0");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD1Distance 5000");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD2Distance 10000");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD3Distance 15000");
            bridge.ExecuteConsoleCommand(L"mh.vehicleLOD4Distance 20000");
            bridge.ExecuteConsoleCommand(L"mh.aiVehicleMaxDistance 55000");
            wchar_t poCmd[96];
            std::swprintf(poCmd, 96, L"mh.policePullOverStopSpeed %.0f", bridge.Offsets().defaultPullOverSpeed);
            bridge.ExecuteConsoleCommand(poCmd);
            std::swprintf(poCmd, 96, L"mh.policePullOverStopDistance %.0f", bridge.Offsets().defaultPullOverDist);
            bridge.ExecuteConsoleCommand(poCmd);
        }
        MT_LOG("PursuitDirector: vehicle LOD distances/overrides -> %s",
               wantPursuitLod ? "PURSUIT (160/320/400/500m, overrides=32/72/110)" : "STOCK (50/100/150/200m, overrides=0)");
    }

    if (!m_cfg.dynamicTrafficScaling) return;
    float base = m_cfg.baseTrafficDensity;
    if (m_preset == PerfPreset::Chaos) base *= 1.15f;
    float desired = (m_heat >= 3) ? (base * m_cfg.pursuitTrafficScale) : base;
    if (std::fabs(desired - m_appliedTrafficDensity) < 0.02f) return;

    m_appliedTrafficDensity = desired;
    wchar_t cmd[96];
    std::swprintf(cmd, 96, L"mh.aiVehicleSpawnMultiplier %.2f", desired);
    bridge.ExecuteConsoleCommand(cmd);
}

void PursuitDirector::SetPerfPreset(PerfPreset p) {
    m_preset = p;
    m_appliedTrafficDensity = -1.0f;
    ApplyEngineCVarsNow();
}

void PursuitDirector::CyclePerfPreset() {
    int next = ((int)m_preset + 1) % 3;
    SetPerfPreset((PerfPreset)next);
}

void PursuitDirector::SetHeatLevel(int heat, bool triggerVoice) {
    int clamped = (heat < 0) ? 0 : ((heat > 5) ? 5 : heat);
    int prev = m_heat;
    m_heat = clamped;
    m_heatProgress = 0.0f;
    m_cooldown.progress = 0.0f;
    m_cooldown.timeSinceLOS = 0.0f;
    m_bust.progress = 0.0f;
    m_bust.triggered = false;

    if (clamped == 0) {
        ClearPursuit(false);
        return;
    }

    auto& bridge = UEBridge::Get();
    bridge.SetModPursuitActive(true);

    auto wp = bridge.GetWorldPointers();
    ActorPose pPose{};
    if (wp.playerPawn && bridge.ReadActorPose(wp.playerPawn, pPose)) {
        m_lastSeenPos = pPose.pos;
        m_hasLastSeen = true;
        m_hasLOS = true;
    }

    UpdateTrafficDensityForHeat();
    ReassignPackRoles();

    if (prev == 0) {
        uintptr_t ctrls[kMaxUnits]{};
        int cCnt = 0;
        for (const auto& u : m_units) {
            if (u.vehicle && u.ctrl && !u.releasedToVanilla && cCnt < (int)kMaxUnits) {
                ctrls[cCnt++] = u.ctrl;
                bridge.SuppressVanillaPullOverOnController(u.ctrl, true);
            }
        }
        bridge.GrantVanillaWanted(ctrls, cCnt);
        m_vanillaGrantRetryTimer = 2.5f;
    }

    if (triggerVoice && prev == 0) {
        bridge.PlayDispatchVoice(8); // EMTVoiceLineType::Police_InPursuit
    }
    TraceLogger::Get().Logf("DIRECTOR_HEAT %d -> %d", prev, clamped);
#ifdef AI_DEV_STRESS_TESTER
    {
        char ev[96];
        std::snprintf(ev, sizeof(ev), "heat=%d->%d", prev, clamped);
        DrivingDebugger::Get().LogEvent("HEAT", ev);
    }
#endif
}

void PursuitDirector::ClearPursuit(bool triggerEvadedBanner) {
    bool wasActive = (m_heat > 0);
    m_heat = 0;
    m_heatProgress = 0.0f;
    m_hasLOS = false;
    m_cooldown = CooldownSyncState{};
    m_bust = BustMeterState{};
    m_hasLastSeen = false;
    m_vanillaGrantRetryTimer = 0.0f;
    m_gcState = DistanceGCState{};
    m_boxState = BoxingState{};
    m_swarmState = SwarmState{};

    auto& bridge = UEBridge::Get();
    bridge.SetModPursuitActive(false);
    m_clearGraceTimer = 3.0f;
    m_playerInWater = false;
    m_playerOutOfWaterSec = 0.0f;
    m_waterHunterVeh[0] = 0;
    m_waterHunterVeh[1] = 0;
    uintptr_t ctrls[kMaxUnits]{};
    int cCnt = 0;
    for (auto& u : m_units) {
        u.farGt250Sec = 0.0f;
        u.releasedToVanilla = false;
        if (u.vehicle && u.ctrl) {
            bridge.SuppressVanillaPullOverOnController(u.ctrl, false);
            if (cCnt < (int)kMaxUnits) ctrls[cCnt++] = u.ctrl;
        }
    }
#ifdef AI_DEV_STRESS_TESTER
    if (wasActive) {
        DrivingDebugger::Get().LogEvent("HEAT", "heat->0 (cleared)");
    }
#endif
    if (triggerEvadedBanner) m_bannerEvadedTimer = 4.0f;
    bridge.ClearVanillaWanted(ctrls, cCnt);
    UpdateTrafficDensityForHeat();
    ReassignPackRoles();
}

void PursuitDirector::TriggerBusted() {
    int64_t fine = 500LL + (int64_t)m_heat * 650LL;
    UEBridge::Get().TriggerVanillaFineOrFallback(fine);
    UEBridge::Get().PlayDispatchVoice(9); // EMTVoiceLineType::Police_SuspectInCustody
    SuspectLearner::Get().OnPursuitOutcome(true);
    SaveProfileNow();
    m_bannerBustedTimer = 4.5f;
    TraceLogger::Get().Logf("BUSTED heat=%d fine=%lld", m_heat, (long long)fine);
    ClearPursuit(false);
}

void PursuitDirector::TriggerEvaded() {
    UEBridge::Get().PlayDispatchVoice(9);
    SuspectLearner::Get().OnPursuitOutcome(false);
    SaveProfileNow();
    TraceLogger::Get().Logf("EVADED heat=%d", m_heat);
    ClearPursuit(true);
}

bool PursuitDirector::TrySpawnRhinoAhead(float aheadDistCm, bool forceDuro) {
    auto& bridge = UEBridge::Get();
    auto& g = RoadGraph::Get();
    auto wp = bridge.GetWorldPointers();
    if (!wp.world || !wp.playerPawn || !g.IsLoaded()) return false;

    bool isDuro = forceDuro;
    if (!forceDuro) {
        bool hasMuhan = HasActiveRhinoType(false);
        bool hasDuro = HasActiveRhinoType(true);
        if (m_heat >= 5 && !hasDuro && m_duroCooldownSec <= 0.0f && (hasMuhan || m_muhanCooldownSec > 0.0f)) {
            isDuro = true;
        } else if (!hasMuhan && m_muhanCooldownSec <= 0.0f) {
            isDuro = false;
        } else if (m_heat >= 5 && !hasDuro && m_duroCooldownSec <= 0.0f) {
            isDuro = true;
        } else {
            return false;
        }
    }
    if (HasActiveRhinoType(isDuro)) return false;

    ActorPose pPose{};
    if (!bridge.ReadActorPose(wp.playerPawn, pPose)) return false;

    int32_t pNode = g.FindNearestAlignedNode(pPose.pos, pPose.fwdX, pPose.fwdY, 10000.0f, 1000.0f);
    if (pNode < 0) pNode = g.FindNearestNode(pPose.pos, 12000.0f);
    if (pNode < 0) return false;

    uint64_t nowMs = GetTickCount64();
    Vec3 occ[kMaxUnits]{};
    int occCnt = CollectOtherUnitPositions(0, occ, (int)kMaxUnits);
    TeleportReservation recent[kMaxTeleportSpots]{};
    int recCnt = CopyRecentTeleportSpots(recent, (int)kMaxTeleportSpots);

    const Vec3& lastPos = isDuro ? m_duroLastSpawnPos : m_muhanLastSpawnPos;
    uint64_t lastMs = isDuro ? m_duroLastSpawnMs : m_muhanLastSpawnMs;
    float& typeCooldown = isDuro ? m_duroCooldownSec : m_muhanCooldownSec;

    const float distOffsets[3] = { aheadDistCm, aheadDistCm + 3000.0f, (std::max)(11000.0f, aheadDistCm - 3000.0f) };
    for (int attempt = 0; attempt < 3; ++attempt) {
        int32_t spawnNode = g.PredictAheadNode(pNode, pPose.fwdX, pPose.fwdY, distOffsets[attempt]);
        if (spawnNode < 0 || spawnNode == pNode) continue;

        const auto& rawSn = g.Node(spawnNode);
        if (lastMs != 0 && (nowMs - lastMs) < 60000ULL) {
            float dx = rawSn.x - lastPos.x;
            float dy = rawSn.y - lastPos.y;
            if (dx * dx + dy * dy < 4000.0f * 4000.0f) {
                continue;
            }
        }

        int32_t safeNode = g.PickSafeRoadTeleportNode(Vec3{ rawSn.x, rawSn.y, rawSn.z }, pPose.pos, true,
                                                      occ, occCnt, recent, recCnt, nowMs, 8000.0f, 2200.0f);
        if (safeNode >= 0) spawnNode = safeNode;

        const auto& sn = g.Node(spawnNode);
        bool clear8m = true;
        {
            float pdx = sn.x - pPose.pos.x, pdy = sn.y - pPose.pos.y;
            if (pdx * pdx + pdy * pdy < 800.0f * 800.0f) clear8m = false;
            for (int oi = 0; oi < occCnt && clear8m; ++oi) {
                float odx = sn.x - occ[oi].x, ody = sn.y - occ[oi].y;
                if (odx * odx + ody * ody < 800.0f * 800.0f) clear8m = false;
            }
        }
        if (!clear8m) continue;

        float tanLen = std::hypot(sn.dx, sn.dy);
        float tx = (tanLen > 1e-4f) ? (sn.dx / tanLen) : pPose.fwdX;
        float ty = (tanLen > 1e-4f) ? (sn.dy / tanLen) : pPose.fwdY;
        if (tx * pPose.fwdX + ty * pPose.fwdY > 0.0f) { tx = -tx; ty = -ty; }
        float oncomingYawDeg = std::atan2(ty, tx) * (180.0f / 3.14159265358979323846f);
        float groundZ = sn.z;
        uintptr_t spawned = bridge.SpawnGroundSnappedPoliceVehicle(isDuro, Vec3{ sn.x, sn.y, sn.z }, oncomingYawDeg, groundZ);
        if (spawned) {
            ReserveTeleportSpot(Vec3{ sn.x, sn.y, groundZ }, nowMs);
            RegisterSpawnedRhino(spawned, isDuro, groundZ);
            typeCooldown = 90.0f;
            m_rhinoSpawnCooldown = 15.0f;
            if (isDuro) {
                m_duroLastSpawnPos = Vec3{ sn.x, sn.y, groundZ };
                m_duroLastSpawnMs = nowMs;
            } else {
                m_muhanLastSpawnPos = Vec3{ sn.x, sn.y, groundZ };
                m_muhanLastSpawnMs = nowMs;
            }
            m_lastRhinoSpawnPos = Vec3{ sn.x, sn.y, groundZ };
            m_lastRhinoSpawnMs = nowMs;
            TraceLogger::Get().Logf("RHINO_SPAWNED type=%s actor=%p heat=%d dist=%.0fm gz=%.0f",
                                    isDuro ? "DURO" : "MUHAN", (void*)spawned, m_heat,
                                    distOffsets[attempt] * 0.01f, groundZ);
#ifdef AI_DEV_STRESS_TESTER
            {
                char ev[128];
                std::snprintf(ev, sizeof(ev), "type=%s actor=%p heat=%d dist=%.0fm",
                              isDuro ? "DURO" : "MUHAN", (void*)spawned, m_heat, distOffsets[attempt] * 0.01f);
                DrivingDebugger::Get().LogEvent("RHINO_SPAWN", ev);
            }
#endif
            return true;
        }
    }

    typeCooldown = 15.0f;
    m_rhinoSpawnCooldown = 15.0f;
    return false;
}

bool PursuitDirector::TrySpawnSmallPursuerAhead(float aheadDistCm) {
    auto& bridge = UEBridge::Get();
    auto& g = RoadGraph::Get();
    auto wp = bridge.GetWorldPointers();
    if (!wp.world || !wp.playerPawn || !g.IsLoaded()) return false;

    ActorPose pPose{};
    if (!bridge.ReadActorPose(wp.playerPawn, pPose)) return false;

    int32_t pNode = g.FindNearestAlignedNode(pPose.pos, pPose.fwdX, pPose.fwdY, 10000.0f, 1000.0f);
    if (pNode < 0) pNode = g.FindNearestNode(pPose.pos, 12000.0f);
    if (pNode < 0) return false;

    uint64_t nowMs = GetTickCount64();
    Vec3 occ[kMaxUnits]{};
    int occCnt = CollectOtherUnitPositions(0, occ, (int)kMaxUnits);
    TeleportReservation recent[kMaxTeleportSpots]{};
    int recCnt = CopyRecentTeleportSpots(recent, (int)kMaxTeleportSpots);

    PoliceSpawnKind kind = SelectSmallPursuerKind(m_heat, m_smallPursuerRot);
    if (!bridge.ResolvePoliceVehicleClass(kind)) {
        kind = PoliceSpawnKind::PoliceSedan;
        if (!bridge.ResolvePoliceVehicleClass(kind)) return false;
    }

    const float distOffsets[3] = { aheadDistCm, aheadDistCm + 4000.0f, (std::max)(22000.0f, aheadDistCm - 3000.0f) };
    for (int attempt = 0; attempt < 3; ++attempt) {
        int32_t spawnNode = g.PredictAheadNode(pNode, pPose.fwdX, pPose.fwdY, distOffsets[attempt]);
        if (spawnNode < 0 || spawnNode == pNode) continue;

        const auto& rawSn = g.Node(spawnNode);
        int32_t safeNode = g.PickSafeRoadTeleportNode(Vec3{ rawSn.x, rawSn.y, rawSn.z }, pPose.pos, true,
                                                      occ, occCnt, recent, recCnt, nowMs, 8000.0f, 2200.0f);
        if (safeNode >= 0) spawnNode = safeNode;

        const auto& sn = g.Node(spawnNode);
        bool clear8m = true;
        {
            float pdx = sn.x - pPose.pos.x, pdy = sn.y - pPose.pos.y;
            if (pdx * pdx + pdy * pdy < 1200.0f * 1200.0f) clear8m = false;
            for (int oi = 0; oi < occCnt && clear8m; ++oi) {
                float odx = sn.x - occ[oi].x, ody = sn.y - occ[oi].y;
                if (odx * odx + ody * ody < 1000.0f * 1000.0f) clear8m = false;
            }
        }
        if (!clear8m) continue;

        // Align WITH player travel direction and inject rolling velocity so unit cruises ahead naturally
        float tanLen = std::hypot(sn.dx, sn.dy);
        float tx = (tanLen > 1e-4f) ? (sn.dx / tanLen) : pPose.fwdX;
        float ty = (tanLen > 1e-4f) ? (sn.dy / tanLen) : pPose.fwdY;
        if (tx * pPose.fwdX + ty * pPose.fwdY < 0.0f) { tx = -tx; ty = -ty; }
        float yawDeg = std::atan2(ty, tx) * (180.0f / 3.14159265358979323846f);
        float rollSpdCmS = ClampDir(pPose.speedCmS * 0.78f, 900.0f, 3600.0f);
        Vec3 initVel{ tx * rollSpdCmS, ty * rollSpdCmS, 0.0f };
        float groundZ = sn.z;
        uintptr_t spawned = bridge.SpawnGroundSnappedPoliceVehicleKind(
            kind, Vec3{ sn.x, sn.y, sn.z }, yawDeg, groundZ, initVel);
        if (spawned) {
            ReserveTeleportSpot(Vec3{ sn.x, sn.y, groundZ }, nowMs);
            RegisterSpawnedSmallPursuer(spawned);
            ++m_smallPursuerRot;
            m_smallPursuerCooldownSec = 14.0f;
            TraceLogger::Get().Logf("PURSUER_SPAWNED type=%s actor=%p heat=%d dist=%.0fm spd=%.0fkph",
                                    PoliceSpawnKindName(kind), (void*)spawned, m_heat,
                                    distOffsets[attempt] * 0.01f, rollSpdCmS * 0.036f);
            return true;
        }
    }
    m_smallPursuerCooldownSec = 5.0f;
    return false;
}

void PursuitDirector::InvokeTickFrameSEH(PursuitDirector* self, float dt, bool* outFaulted) {
    __try {
        self->TickFrameImpl(dt);
    } __except (mt::ownFaultOnly(GetExceptionCode(), GetExceptionInformation())) {
        *outFaulted = true;
    }
}

void PursuitDirector::TickFrame(float dt) {
    if (m_faultGovernor.IsDisabled(ModSubsystem::Director)) return;

    LARGE_INTEGER t0{}, t1{}, freq{};
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&t0);

    bool faulted = false;
    InvokeTickFrameSEH(this, dt, &faulted);

    QueryPerformanceCounter(&t1);
    if (freq.QuadPart > 0) {
        uint64_t us = (uint64_t)((t1.QuadPart - t0.QuadPart) * 1000000ULL / freq.QuadPart);
        m_lastDirectorUs.store((uint32_t)us, std::memory_order_relaxed);
    }
    if (faulted) {
        bool newlyDisabled = m_faultGovernor.RecordFault(ModSubsystem::Director);
        MT_LOG("SEH fault in PursuitDirector::TickFrame (count=%d, disabled=%d)",
               m_faultGovernor.counts[(size_t)ModSubsystem::Director], (int)newlyDisabled);
        TraceLogger::Get().Logf("SUBSYSTEM_FAULT sub=Director count=%d disabled=%d",
                                m_faultGovernor.counts[(size_t)ModSubsystem::Director], (int)newlyDisabled);
    }
}

void PursuitDirector::TickFrameImpl(float dt) {
    uint64_t nowMs = GetTickCount64();
    if (m_lastFrameMs != 0 && dt <= 0.0f) {
        dt = (float)(nowMs - m_lastFrameMs) * 0.001f;
    }
    m_lastFrameMs = nowMs;
    dt = ClampDir(dt, 0.002f, 0.1f);
    ++m_frameId;

    auto& bridge = UEBridge::Get();
    auto wp = bridge.GetWorldPointers();

    // P4: World / Map-Travel Lifecycle Reset
    if (wp.world != m_lastWorld) {
        bool hadWorld = (m_lastWorld != 0);
        m_lastWorld = wp.world;
        if (hadWorld || wp.world != 0) {
            DrivingHook::Get().OnWorldChanged();
            PolicePursuitDriver::Get().OnWorldChanged();
#ifdef AI_DEV_STRESS_TESTER
            DevStressTester::Get().OnWorldChanged();
            DrivingDebugger::Get().OnWorldChanged();
#endif
            m_heat = 0;
            m_heatProgress = 0.0f;
            m_hasLOS = false;
            m_cooldown = CooldownSyncState{};
            m_bust = BustMeterState{};
            m_bannerEvadedTimer = 0.0f;
            m_bannerBustedTimer = 0.0f;
            m_hasLastSeen = false;
            m_playerOffroad = false;
            m_playerDeepOffroadSec = 0.0f;
            m_playerDeepOffroad = false;
            m_playerSpeedKph = 0.0f;
            m_prevPlayerYawDeg = 0.0f;
            m_hasPrevPlayerYaw = false;
            m_vanillaGrantRetryTimer = 0.0f;
            m_clearGraceTimer = 0.0f;
            m_playerInWater = false;
            m_playerOutOfWaterSec = 0.0f;
            m_waterHunterVeh[0] = 0;
            m_waterHunterVeh[1] = 0;
            m_rhinoSpawnCooldown = 0.0f;
            m_muhanCooldownSec = 0.0f;
            m_duroCooldownSec = 0.0f;
            m_smallPursuerCooldownSec = 0.0f;
            m_spawnedPursuers.fill(0);
            m_muhanLastSpawnMs = 0;
            m_duroLastSpawnMs = 0;
            m_lastRhinoSpawnMs = 0;
            m_gcState = DistanceGCState{};
            m_appliedTrafficDensity = -1.0f;
            m_lastLodPursuitState = -1;
            m_cvarsApplied = false;
            m_chassisSpecsDumped = false;
            m_boxState = BoxingState{};
            m_swarmState = SwarmState{};
            m_cachedPlayerPose = ActorPose{};
            m_cachedPlayerCorridor = RoadCorridorBounds{};
            m_cachedPlayerTrailers.fill(0);
            m_cachedPlayerTrailerCount = 0;
            m_cachedPlayerPawn = 0;
            m_cachedPlayerFrameId = 0;
            m_units.fill(UnitRecord{});
            m_activeRhinos.fill(ActiveRhinoSlot{});
            m_recentTeleports.fill(TeleportReservation{});
            m_cachedTrafficCount = 0;
            m_recentTpCursor = 0;
            m_activeCount = 0;
            m_closeCops12m = 0;
            m_rhinoActive = false;
            if (!wp.navActor) {
                RoadGraph::Get().Clear();
            }
            SuspectLearner::Get().ClearTrail();
            bridge.InvalidateWorldCaches();
            MT_LOG("PursuitDirector: P4 world-change reset (world=%p)", (void*)wp.world);
        }
    }

    if (!m_chassisSpecsDumped && wp.world && bridge.Offsets().coreReady) {
        m_chassisSpecsDumped = true;
        bridge.DumpPoliceChassisSpecs();
    }

    if (!m_cvarsApplied && wp.world) {
        ApplyEngineCVarsNow();
    }

    if (m_bannerEvadedTimer > 0.0f) m_bannerEvadedTimer = (std::max)(0.0f, m_bannerEvadedTimer - dt);
    if (m_bannerBustedTimer > 0.0f) m_bannerBustedTimer = (std::max)(0.0f, m_bannerBustedTimer - dt);
    if (m_rhinoSpawnCooldown > 0.0f) m_rhinoSpawnCooldown = (std::max)(0.0f, m_rhinoSpawnCooldown - dt);
    if (m_muhanCooldownSec > 0.0f) m_muhanCooldownSec = (std::max)(0.0f, m_muhanCooldownSec - dt);
    if (m_duroCooldownSec > 0.0f) m_duroCooldownSec = (std::max)(0.0f, m_duroCooldownSec - dt);
    if (m_smallPursuerCooldownSec > 0.0f) m_smallPursuerCooldownSec = (std::max)(0.0f, m_smallPursuerCooldownSec - dt);
    if (m_gcState.frontRespawnCooldownSec > 0.0f) {
        m_gcState.frontRespawnCooldownSec = (std::max)(0.0f, m_gcState.frontRespawnCooldownSec - dt);
    }

    if (wp.playerPawn) {
        bridge.RestoreDamageOnPlayerVehicle(wp.playerPawn);
    }

    // P6: Sample live player pose, corridor, and trailer ignore-list once per frame
    ActorPose pPose{};
    bool hasPlayerPose = (wp.playerPawn && bridge.ReadActorPose(wp.playerPawn, pPose));
    auto& g = RoadGraph::Get();
    int32_t playerNearNode = -1;
    uint32_t playerCurRoadId = 0;

    if (hasPlayerPose) {
        m_playerSpeedKph = pPose.speedCmS * 0.036f;
        float yawDelta = 0.0f;
        if (m_hasPrevPlayerYaw) yawDelta = WrapDegDir(pPose.yawDeg - m_prevPlayerYawDeg);
        m_prevPlayerYawDeg = pPose.yawDeg;
        m_hasPrevPlayerYaw = true;

        int32_t nearNode = g.IsLoaded() ? g.FindNearestAlignedNode(pPose.pos, pPose.fwdX, pPose.fwdY, 5000.0f, 1200.0f) : -1;
        if (nearNode < 0 && g.IsLoaded()) nearNode = g.FindNearestNode(pPose.pos, 10000.0f);
        playerNearNode = nearNode;

        uintptr_t curRoadActor = 0;
        bool vehicleOnRoad = false;
        if (bridge.Offsets().vehicle_CurrentRoad >= 0 && bridge.Offsets().cVehicle &&
            mt::api->is_a(mt::classOf(wp.playerPawn), bridge.Offsets().cVehicle)) {
            curRoadActor = mt::get<uintptr_t>(wp.playerPawn + bridge.Offsets().vehicle_CurrentRoad, 0);
            vehicleOnRoad = (curRoadActor != 0);
        }
        if (curRoadActor && g.IsLoaded()) {
            playerCurRoadId = g.FindRoadIdByActor(curRoadActor);
        }
        if (playerCurRoadId == 0 && nearNode >= 0 && g.IsLoaded()) {
            playerCurRoadId = g.Node(nearNode).roadId;
        }

        bool onPavedDeck = g.IsLoaded() && g.IsOnRoadDeck(pPose.pos, 1400.0f, 320.0f, true, 420.0f);
        bool onRoad = (vehicleOnRoad && (nearNode < 0 || g.IsNodePaved(nearNode)) && (!g.IsLoaded() || onPavedDeck)) ||
                      (!vehicleOnRoad && onPavedDeck);
        bool oncoming = false;
        if (nearNode >= 0) {
            const auto& rn = g.Node(nearNode);
            float dot = rn.dx * pPose.fwdX + rn.dy * pPose.fwdY;
            oncoming = (onRoad && pPose.speedCmS > 500.0f && dot < -0.55f);
        }
        m_playerOffroad = !onRoad;
        if (m_playerOffroad && g.IsLoaded()) {
            int32_t pavedNear = g.FindNearestNode(pPose.pos, 30000.0f, 3.0f, true);
            bool farFromPaved = true;
            if (pavedNear >= 0) {
                const auto& pn = g.Node(pavedNear);
                float dx = pPose.pos.x - pn.x;
                float dy = pPose.pos.y - pn.y;
                farFromPaved = (dx * dx + dy * dy) > (1800.0f * 1800.0f);
            }
            if (farFromPaved) m_playerDeepOffroadSec += dt;
            else m_playerDeepOffroadSec = 0.0f;
        } else {
            m_playerDeepOffroadSec = 0.0f;
        }
        m_playerDeepOffroad = (m_playerDeepOffroadSec >= 4.0f);

        // P6: Populate cached player frame
        m_cachedPlayerPose = pPose;
        m_cachedPlayerCorridor = g.IsLoaded()
                                     ? g.ComputeRoadCorridorBounds(pPose.pos, pPose.fwdX, pPose.fwdY)
                                     : RoadCorridorBounds{};
        m_cachedPlayerTrailers.fill(0);
        m_cachedPlayerTrailerCount = bridge.CollectSuspectIgnoreActors(
            wp.playerPawn, m_cachedPlayerTrailers.data(), (int)m_cachedPlayerTrailers.size());
        if (m_cachedPlayerTrailerCount == 0 && wp.playerPawn) {
            m_cachedPlayerTrailers[0] = wp.playerPawn;
            m_cachedPlayerTrailerCount = 1;
        }
        m_cachedPlayerPawn = wp.playerPawn;
        m_cachedPlayerFrameId = m_frameId;

#ifdef AI_DEV_STRESS_TESTER
        if ((nowMs - m_lastPlayerDebugLogMs) >= 50ULL) {
            m_lastPlayerDebugLogMs = nowMs;
            PlayerDebugFrame pf{};
            pf.tsMs = nowMs;
            pf.pos = pPose.pos;
            pf.vel = pPose.vel;
            pf.speedKph = m_playerSpeedKph;
            pf.yawDeg = pPose.yawDeg;
            pf.onRoad = onRoad;
            pf.roadId = playerCurRoadId;
            pf.corridorMinLeftCm = m_cachedPlayerCorridor.valid ? m_cachedPlayerCorridor.minLeftCm : -260.0f;
            pf.corridorMaxRightCm = m_cachedPlayerCorridor.valid ? m_cachedPlayerCorridor.maxRightCm : 260.0f;
            pf.heat = m_heat;
            pf.bustProgress = m_bust.progress;
            pf.cooldownProgress = m_cooldown.progress;
            DrivingDebugger::Get().RecordPlayerFrame(pf);
        }
#endif

        if (m_heat > 0 || pPose.speedCmS > 300.0f) {
            SuspectLearner::Get().RecordPlayerSample(
                pPose.pos, pPose.fwdX, pPose.fwdY, pPose.speedCmS,
                onRoad, oncoming, yawDelta, nearNode, dt);
        }

        if (m_heat > 0 && m_hasLOS) {
            m_lastSeenPos = pPose.pos;
            m_hasLastSeen = true;
        }

        if (wp.gameState) {
            m_cachedTrafficCount = bridge.CollectNearbyTrafficVehicles(
                pPose.pos, 30000.0f,
                m_cachedPlayerTrailers.data(), m_cachedPlayerTrailerCount,
                m_cachedTraffic.data(), (int)m_cachedTraffic.size());
        } else {
            m_cachedTrafficCount = 0;
        }
    } else {
        m_cachedPlayerPose = ActorPose{};
        m_cachedPlayerCorridor = RoadCorridorBounds{};
        m_cachedPlayerTrailers.fill(0);
        m_cachedPlayerTrailerCount = 0;
        m_cachedPlayerPawn = 0;
        m_cachedPlayerFrameId = 0;
        m_cachedTrafficCount = 0;
    }

    // P2: Validate m_activeRhinos[4], prune zombies (> 450 m or unticked > 15 s), drive 10x / 500 ms undercover retries & ground settle
    {
        const auto& off = bridge.Offsets();
        for (auto& r : m_activeRhinos) {
            if (!r.actor) continue;
            uintptr_t cls = mt::classOf(r.actor);
            if (!cls || !off.cVehicle || !mt::api->is_a(cls, off.cVehicle)) {
                PolicePursuitDriver::Get().ReleaseUnitSlot(r.actor);
                r = ActiveRhinoSlot{};
                continue;
            }
            if (bridge.IsActorBeingDestroyed(r.actor)) {
                PolicePursuitDriver::Get().ReleaseUnitSlot(r.actor);
                r = ActiveRhinoSlot{};
                continue;
            }
            uintptr_t ctrl = (off.pawn_Controller >= 0) ? mt::get<uintptr_t>(r.actor + off.pawn_Controller, 0) : 0;
            if (!ctrl && (nowMs - r.spawnMs) > 2500ULL) {
                uintptr_t deadRhino = r.actor;
                bridge.DestroySpawnedPoliceActor(deadRhino);
                PolicePursuitDriver::Get().ReleaseUnitSlot(deadRhino);
                for (auto& u : m_units) {
                    if (u.vehicle == deadRhino) u = UnitRecord{};
                }
                r = ActiveRhinoSlot{};
                continue;
            }

            if (r.lastTickedMs == 0) r.lastTickedMs = r.spawnMs;
            for (const auto& u : m_units) {
                if (u.vehicle == r.actor && u.lastSeenMs > r.lastTickedMs) {
                    r.lastTickedMs = u.lastSeenMs;
                }
            }

            float distCm = 0.0f;
            float dotPlayerFwdToRhino = 0.0f;
            ActorPose rPose{};
            if (hasPlayerPose && bridge.ReadActorPose(r.actor, rPose)) {
                float rdx = rPose.pos.x - pPose.pos.x;
                float rdy = rPose.pos.y - pPose.pos.y;
                distCm = std::sqrt(rdx * rdx + rdy * rdy);
                if (distCm > 1.0f) {
                    dotPlayerFwdToRhino = (rdx * pPose.fwdX + rdy * pPose.fwdY) / distCm;
                }
            }
            uint64_t untickedMs = (nowMs >= r.lastTickedMs) ? (nowMs - r.lastTickedMs) : 0ULL;
            RhinoPruneReason pruneReason = EvaluateRhinoPrune(distCm, untickedMs);
            if (pruneReason == RhinoPruneReason::None && hasPlayerPose &&
                UpdateRhinoMissedPassTimer(r.engagedClose, r.missedPassSec, distCm, dotPlayerFwdToRhino, dt)) {
                pruneReason = RhinoPruneReason::MissedPass;
            }
            if (pruneReason != RhinoPruneReason::None) {
                uintptr_t deadRhino = r.actor;
                const char* rDetail = (pruneReason == RhinoPruneReason::Distance450m)
                                          ? "DIST_450M"
                                          : ((pruneReason == RhinoPruneReason::MissedPass) ? "MISSED_PASS" : "UNTICKED_15S");
                TraceLogger::Get().Logf("GC_DESPAWN actor=%p reason=RHINO_PRUNE detail=%s type=%s dist=%.0fm untickedMs=%llu",
                                        (void*)deadRhino, rDetail, r.isDuro ? "DURO" : "MUHAN",
                                        distCm * 0.01f, (unsigned long long)untickedMs);
#ifdef AI_DEV_STRESS_TESTER
                {
                    char ev[128];
                    std::snprintf(ev, sizeof(ev), "reason=RHINO_PRUNE detail=%s type=%s dist=%.0fm",
                                  rDetail, r.isDuro ? "DURO" : "MUHAN", distCm * 0.01f);
                    DrivingDebugger::Get().LogEvent("GC_DESPAWN", ev);
                }
#endif
                bridge.DestroySpawnedPoliceActor(deadRhino);
                PolicePursuitDriver::Get().ReleaseUnitSlot(deadRhino);
                for (auto& u : m_units) {
                    if (u.vehicle == deadRhino) u = UnitRecord{};
                }
                r = ActiveRhinoSlot{};
                continue;
            }

            if (!r.undercoverDone && r.undercoverAttempts < 10 && (nowMs - r.lastRetryMs) >= 500ULL) {
                r.lastRetryMs = nowMs;
                ++r.undercoverAttempts;
                r.undercoverDone = bridge.ApplyUndercoverLook(r.actor, r.isDuro);
            }

            if (!r.groundChecked && (nowMs - r.spawnMs) >= 600ULL) {
                r.groundChecked = true;
                VehicleTelemetry rTel{};
                if (bridge.ReadVehicleTelemetry(r.actor, ctrl, rTel)) {
                    float gz = r.expectedGroundZ;
                    float nz = 1.0f;
                    bool hit = bridge.LineTraceGroundInfo(
                        r.actor,
                        Vec3{ rTel.pose.pos.x, rTel.pose.pos.y, rTel.pose.pos.z + 300.0f },
                        Vec3{ rTel.pose.pos.x, rTel.pose.pos.y, rTel.pose.pos.z - 1200.0f },
                        gz, nz);
                    if (rTel.pose.speedCmS < 50.0f && rTel.rpm > 900.0f && hit &&
                        ValidateGroundSnapZ(gz, rTel.pose.pos.z, nz, 0.70f, 1000.0f) &&
                        (rTel.pose.pos.z - gz) > 90.0f) {
                        bridge.TeleportVehicleToRoad(r.actor, Vec3{ rTel.pose.pos.x, rTel.pose.pos.y, gz }, rTel.pose.yawDeg);
                        bridge.WakeDistantVehicle(r.actor);
                        TraceLogger::Get().Logf("RHINO_GROUND_SETTLE actor=%p dz=%.0f->+22cm",
                                                (void*)r.actor, rTel.pose.pos.z - gz);
                    }
                }
            }
        }
    }

    ReassignPackRoles();
    if (!m_rhinoActive) {
        for (const auto& r : m_activeRhinos) {
            if (r.actor) { m_rhinoActive = true; break; }
        }
    }

    // R14: High-Speed Swarm & Low-Speed Boxing Coordinators (strict mutual exclusion)
    if (m_heat > 0 && hasPlayerPose) {
        std::array<SwarmUnitInput, kMaxUnits> swUnits{};
        std::array<BoxingUnitInput, kMaxUnits> bxUnits{};
        int swCnt = 0;
        int bxCnt = 0;

        for (const auto& u : m_units) {
            if (!u.vehicle || u.releasedToVanilla || u.overBudget || (nowMs - u.lastSeenMs) > 2000ULL) continue;
            float rx = u.pos.x - pPose.pos.x;
            float ry = u.pos.y - pPose.pos.y;
            float longLead = rx * pPose.fwdX + ry * pPose.fwdY;
            float latErr = rx * pPose.rightX + ry * pPose.rightY;

            float maxKappa = 0.0f;
            if (g.IsLoaded()) {
                Vec3 aheadPts[16]{};
                int pCnt = g.CollectAheadRoadPoints(u.pos, u.fwdX, u.fwdY, 8000.0f, aheadPts, 16, false);
                for (int k = 0; k + 2 < pCnt; ++k) {
                    float v1x = aheadPts[k + 1].x - aheadPts[k].x;
                    float v1y = aheadPts[k + 1].y - aheadPts[k].y;
                    float v2x = aheadPts[k + 2].x - aheadPts[k + 1].x;
                    float v2y = aheadPts[k + 2].y - aheadPts[k + 1].y;
                    float l1 = std::sqrt(v1x * v1x + v1y * v1y);
                    float l2 = std::sqrt(v2x * v2x + v2y * v2y);
                    if (l1 < 50.0f || l2 < 50.0f) continue;
                    float dot = ClampDir((v1x * v2x + v1y * v2y) / (l1 * l2), -1.0f, 1.0f);
                    float dTheta = std::acos(dot);
                    float avgM = (std::max)((l1 + l2) * 0.005f, 4.5f);
                    float kappa = dTheta / avgM;
                    if (kappa > maxKappa) maxKappa = kappa;
                }
            }

            swUnits[(size_t)swCnt++] = SwarmUnitInput{
                u.vehicle, u.pos, u.distCm, u.hasLOS, longLead, latErr, maxKappa
            };
            bxUnits[(size_t)bxCnt++] = BoxingUnitInput{
                u.vehicle, u.pos, u.distCm, u.offroadCapable
            };
        }

        SwarmCoordInput swIn{};
        swIn.enabled = (m_cfg.enableBrakeCheck && m_cfg.enableR14Swarm);
        swIn.heat = m_heat;
        swIn.lowSpeedBoxActive = m_boxState.active;
        swIn.playerOffroad = m_playerOffroad;
        swIn.playerSpeedKph = m_playerSpeedKph;
        swIn.dt = dt;

        BoxingCoordInput bxIn{};
        bxIn.heat = m_heat;
        bxIn.swarmActive = false;
        bxIn.playerOffroad = m_playerOffroad;
        bxIn.playerPos = pPose.pos;
        bxIn.playerFwdX = pPose.fwdX;
        bxIn.playerFwdY = pPose.fwdY;
        bxIn.playerRightX = pPose.rightX;
        bxIn.playerRightY = pPose.rightY;
        bxIn.playerSpeedKph = m_playerSpeedKph;
        bxIn.playerLatSpeedCmS = pPose.latSpeedCmS;
        bxIn.corridorMinLeftCm = m_cachedPlayerCorridor.valid ? m_cachedPlayerCorridor.minLeftCm : -260.0f;
        bxIn.corridorMaxRightCm = m_cachedPlayerCorridor.valid ? m_cachedPlayerCorridor.maxRightCm : 260.0f;
        bxIn.dt = dt;
        bxIn.bustProgress = m_bust.progress;

        bool swarmWasActive = (m_swarmState.stage != SwarmStage::None && m_swarmState.stage != SwarmStage::Done);
        if (swarmWasActive) {
            UpdateSwarmCoordinator(m_swarmState, swIn, swUnits.data(), swCnt);
            bool swarmNowActive = (m_swarmState.stage != SwarmStage::None && m_swarmState.stage != SwarmStage::Done);
            if (swarmNowActive || !m_cfg.enableR14Box) {
                m_boxState = BoxingState{};
            } else {
                bxIn.swarmActive = false;
                UpdateBoxingCoordinator(m_boxState, bxIn, bxUnits.data(), bxCnt);
            }
        } else {
            // Try Swarm entry first when high speed (> 60 kph) and Box not already active; otherwise Box first
            if (!m_boxState.active && swIn.enabled && m_heat >= 2 &&
                m_swarmState.cooldownSec <= 0.0f && m_playerSpeedKph > 60.0f) {
                UpdateSwarmCoordinator(m_swarmState, swIn, swUnits.data(), swCnt);
            } else {
                // Keep Swarm cooldown ticking while idle/box-active
                swIn.lowSpeedBoxActive = true;
                UpdateSwarmCoordinator(m_swarmState, swIn, swUnits.data(), swCnt);
            }

            bool swarmNowActive = (m_swarmState.stage != SwarmStage::None && m_swarmState.stage != SwarmStage::Done);
            if (swarmNowActive || !m_cfg.enableR14Box) {
                m_boxState = BoxingState{};
            } else {
                bxIn.swarmActive = false;
                UpdateBoxingCoordinator(m_boxState, bxIn, bxUnits.data(), bxCnt);
            }
        }
    } else {
        m_boxState = BoxingState{};
        SwarmCoordInput swOff{};
        swOff.heat = 0;
        swOff.dt = dt;
        UpdateSwarmCoordinator(m_swarmState, swOff, nullptr, 0);
    }

#ifdef AI_DEV_STRESS_TESTER
    {
        bool swNow = (m_swarmState.stage == SwarmStage::Forming ||
                      m_swarmState.stage == SwarmStage::BrakeSlam ||
                      m_swarmState.stage == SwarmStage::FullStopHold);
        if (swNow != m_prevSwarmActiveDbg) {
            m_prevSwarmActiveDbg = swNow;
            char ev[64];
            std::snprintf(ev, sizeof(ev), "active=%d stage=%s", (int)swNow, SwarmStageName(m_swarmState.stage));
            DrivingDebugger::Get().LogEvent("SWARM", ev);
        }
        if (m_boxState.active != m_prevBoxActiveDbg) {
            m_prevBoxActiveDbg = m_boxState.active;
            char ev[64];
            std::snprintf(ev, sizeof(ev), "active=%d count=%d", (int)m_boxState.active, m_boxState.assignmentCount);
            DrivingDebugger::Get().LogEvent("BOX", ev);
        }
    }
#endif

    // R12: > 250 m Despawn & 150 m Front-Respawn Garbage Collection
    if (m_heat > 0 && hasPlayerPose) {
        for (auto& u : m_units) {
            if (!u.vehicle || u.releasedToVanilla || (nowMs - u.lastSeenMs) > 2000ULL) continue;
            DistanceGCAction gcAct = EvaluateDistanceGC(
                m_gcState, u.farGt250Sec, true, false, u.overBudget, u.distCm, dt);
            if (gcAct == DistanceGCAction::None) continue;

            if (gcAct == DistanceGCAction::DespawnOverBudget || gcAct == DistanceGCAction::DespawnCooldown) {
                uintptr_t deadVeh = u.vehicle;
                bool isModSpawned = IsTrackedRhino(deadVeh) || IsTrackedSmallPursuer(deadVeh);
                RemoveActiveRhino(deadVeh);
                RemoveTrackedSmallPursuer(deadVeh);
                if (ShouldDestroyOnDistanceGC(isModSpawned)) {
                    u = UnitRecord{};
                    bridge.DestroySpawnedPoliceActor(deadVeh);
                    PolicePursuitDriver::Get().ReleaseUnitSlot(deadVeh);
                    TraceLogger::Get().Logf("GC_DESPAWN actor=%p reason=%s cd=%.0fs",
                                            (void*)deadVeh,
                                            (gcAct == DistanceGCAction::DespawnOverBudget) ? "OVER_BUDGET" : "COOLDOWN_120S",
                                            m_gcState.frontRespawnCooldownSec);
#ifdef AI_DEV_STRESS_TESTER
                    DrivingDebugger::Get().LogEvent("GC_DESPAWN",
                        (gcAct == DistanceGCAction::DespawnOverBudget) ? "reason=OVER_BUDGET" : "reason=COOLDOWN_120S");
#endif
                } else {
                    u.releasedToVanilla = true;
                    u.farGt250Sec = 0.0f;
                    u.role = PackRole::Patrol;
                    u.overBudget = false;
                    PolicePursuitDriver::Get().ReleaseUnit(deadVeh);
                    if (u.ctrl) {
                        bridge.SetPoliceSpeedingFlag(u.ctrl, false);
                        bridge.SuppressVanillaPullOverOnController(u.ctrl, false);
                    }
                    TraceLogger::Get().Logf("GC_RELEASE_VANILLA actor=%p reason=%s cd=%.0fs",
                                            (void*)deadVeh,
                                            (gcAct == DistanceGCAction::DespawnOverBudget) ? "OVER_BUDGET" : "COOLDOWN_120S",
                                            m_gcState.frontRespawnCooldownSec);
                }
            } else if (gcAct == DistanceGCAction::RelocateAhead && g.IsLoaded()) {
                int32_t pNode = g.FindNearestAlignedNode(pPose.pos, pPose.fwdX, pPose.fwdY, 10000.0f, 1000.0f);
                if (pNode < 0) pNode = g.FindNearestNode(pPose.pos, 12000.0f);
                float relocateAheadCm = ClampDir(26000.0f + pPose.speedCmS * 2.5f, 26000.0f, 35000.0f);
                int32_t aheadNode = (pNode >= 0) ? g.PredictAheadNode(pNode, pPose.fwdX, pPose.fwdY, relocateAheadCm) : -1;
                if (aheadNode >= 0) {
                    Vec3 occ[kMaxUnits]{};
                    int occCnt = CollectOtherUnitPositions(u.vehicle, occ, (int)kMaxUnits);
                    TeleportReservation recent[kMaxTeleportSpots]{};
                    int recCnt = CopyRecentTeleportSpots(recent, (int)kMaxTeleportSpots);
                    const auto& rawAn = g.Node(aheadNode);
                    int32_t safeNode = g.PickSafeRoadTeleportNode(
                        Vec3{ rawAn.x, rawAn.y, rawAn.z }, pPose.pos, true,
                        occ, occCnt, recent, recCnt, nowMs, 8000.0f, 1800.0f);
                    if (safeNode >= 0) aheadNode = safeNode;
                    const auto& sn = g.Node(aheadNode);
                    float gz = sn.z, nz = 1.0f;
                    bool groundOk = bridge.LineTraceGroundInfo(
                        u.vehicle,
                        Vec3{ sn.x, sn.y, sn.z + 600.0f },
                        Vec3{ sn.x, sn.y, sn.z - 1500.0f },
                        gz, nz);
                    if (!groundOk || !ValidateGroundSnapZ(gz, sn.z, nz, 0.75f, 1000.0f)) gz = sn.z;

                    float tanLen = std::hypot(sn.dx, sn.dy);
                    float tx = (tanLen > 1e-4f) ? (sn.dx / tanLen) : pPose.fwdX;
                    float ty = (tanLen > 1e-4f) ? (sn.dy / tanLen) : pPose.fwdY;
                    // Align relocated unit WITH player travel direction for rolling chase/ambush
                    if (tx * pPose.fwdX + ty * pPose.fwdY < 0.0f) { tx = -tx; ty = -ty; }
                    float yawDeg = std::atan2(ty, tx) * (180.0f / 3.14159265358979323846f);
                    float matchSpdCmS = ClampDir(pPose.speedCmS * 0.80f, 800.0f, 3600.0f);
                    Vec3 initVel{ tx * matchSpdCmS, ty * matchSpdCmS, 0.0f };
                    Vec3 dest{ sn.x, sn.y, gz };
                    ReserveTeleportSpot(dest, nowMs);
                    if (bridge.TeleportVehicleToRoad(u.vehicle, dest, yawDeg, initVel)) {
                        PolicePursuitDriver::Get().ResetSlotPath(u.vehicle);
                        bridge.WakeDistantVehicle(u.vehicle);
                        VehicleTelemetry relTel{};
                        if (bridge.ReadVehicleTelemetry(u.vehicle, u.ctrl, relTel) && relTel.gear <= relTel.neutralGear) {
                            bridge.SetTransmissionGear(u.vehicle, relTel.neutralGear + 2, true);
                        }
                        bridge.EnforcePoliceDamageImmunity(u.vehicle, true);
                        u.pos = dest;
                        u.distCm = relocateAheadCm;
                        u.farGt250Sec = 0.0f;
                        TraceLogger::Get().Logf("GC_FRONT_RELOCATE actor=%p count=%d/7 cd=%.0fs",
                                                (void*)u.vehicle, m_gcState.frontRespawnCount,
                                                m_gcState.frontRespawnCooldownSec);
#ifdef AI_DEV_STRESS_TESTER
                        DrivingDebugger::Get().LogEvent("GC_RELOCATE", "front_relocate");
#endif
                    }
                }
            }
        }
    }

    // R11: Sync mod pursuit state & suppress vanilla 0 kph pullovers on active controllers
    bridge.SetModPursuitActive(m_heat > 0);
    for (const auto& u : m_units) {
        if (u.vehicle && u.ctrl && !u.releasedToVanilla && (nowMs - u.lastSeenMs) <= 2500ULL) {
            bridge.SuppressVanillaPullOverOnController(u.ctrl, m_heat > 0);
        }
    }

    if (m_clearGraceTimer > 0.0f) {
        m_clearGraceTimer = (std::max)(0.0f, m_clearGraceTimer - dt);
    }

    // Underwater player detection + 1-2 closest waterHunter assignment
    bool rawInWater = (wp.playerPawn != 0) && bridge.IsPlayerInWater(wp.playerPawn);
    if (rawInWater) {
        m_playerInWater = true;
        m_playerOutOfWaterSec = 0.0f;
    } else if (m_playerInWater) {
        m_playerOutOfWaterSec += dt;
        if (m_playerOutOfWaterSec >= 2.0f) {
            m_playerInWater = false;
        }
    }
    m_waterHunterVeh[0] = 0;
    m_waterHunterVeh[1] = 0;
    if (m_playerInWater && m_heat > 0) {
        int maxHunters = (m_cfg.maxWaterHunters < 1) ? 1 : ((m_cfg.maxWaterHunters > 2) ? 2 : m_cfg.maxWaterHunters);
        bool anyRhino = false;
        for (const auto& u : m_units) {
            if (u.vehicle && !u.releasedToVanilla && (nowMs - u.lastSeenMs) <= 2500ULL && u.isRhino) {
                anyRhino = true;
                break;
            }
        }
        uintptr_t bestVeh[2]{ 0, 0 };
        float bestScore[2]{ 1e30f, 1e30f };
        for (const auto& u : m_units) {
            if (!u.vehicle || u.releasedToVanilla || (nowMs - u.lastSeenMs) > 2500ULL) continue;
            if (anyRhino && !u.isRhino) continue;
            float sc = u.distCm - (u.isRhino ? 10000.0f : (u.offroadCapable ? 2500.0f : 0.0f));
            if (sc < bestScore[0]) {
                bestScore[1] = bestScore[0]; bestVeh[1] = bestVeh[0];
                bestScore[0] = sc; bestVeh[0] = u.vehicle;
            } else if (sc < bestScore[1]) {
                bestScore[1] = sc; bestVeh[1] = u.vehicle;
            }
        }
        for (int hi = 0; hi < maxHunters; ++hi) m_waterHunterVeh[hi] = bestVeh[hi];
    }

    // Sync with Motor Town's vanilla Police wanted system (AMTPolice::Net_Suspects)
    VanillaSuspectState vSus{};
    bridge.ReadVanillaSuspectState(vSus);
    if (m_clearGraceTimer > 0.0f) {
        if (vSus.isSuspect) {
            uintptr_t ctrls[kMaxUnits]{};
            int cCnt = 0;
            for (const auto& u : m_units) {
                if (u.vehicle && u.ctrl && cCnt < (int)kMaxUnits) ctrls[cCnt++] = u.ctrl;
            }
            bridge.ClearVanillaWanted(ctrls, cCnt);
        }
    } else if (vSus.isSuspect && m_heat == 0) {
        m_cooldown.syncedWithVanilla = true;
        SetHeatLevel(1, false);
        if (vSus.lastSeenPos.x != 0.0f || vSus.lastSeenPos.y != 0.0f) {
            m_lastSeenPos = vSus.lastSeenPos;
            m_hasLastSeen = true;
        }
        MT_LOG("PursuitDirector: synced Heat 0 -> 1 with vanilla AMTPolice::Net_Suspects");
    }

    // Heat 1..5 escalation (0.5x R11), Vanilla-Synced Out-of-Sight Cooldown & NFS Bust Meter
    if (m_heat > 0) {
        bool effectivelySpotted = m_hasLOS || (vSus.isSuspect && !vSus.outOfSight);
        if (vSus.isSuspect && !vSus.outOfSight && (vSus.lastSeenPos.x != 0.0f || vSus.lastSeenPos.y != 0.0f)) {
            m_lastSeenPos = vSus.lastSeenPos;
            m_hasLastSeen = true;
        }

        if (effectivelySpotted) {
            if (m_heat < 5) {
                float rate = ComputeHeatEscalationRate(m_heat, m_playerSpeedKph, m_cfg.aggressionScale);
                m_heatProgress += rate * dt;
                if (m_heatProgress >= 1.0f) {
                    SetHeatLevel(m_heat + 1, false);
                }
            }
        }

        CooldownSyncInput csIn{};
        csIn.heat = m_heat;
        csIn.hasLOS = m_hasLOS;
        csIn.vanillaSuspect = vSus.isSuspect;
        csIn.vanillaOutOfSight = vSus.outOfSight;
        csIn.dt = dt;
        bool wasSynced = m_cooldown.syncedWithVanilla;
        if (UpdatePursuitCooldown(m_cooldown, csIn)) {
            if (wasSynced && !vSus.isSuspect && (m_hasLOS || bridge.ConsumeSurrenderRequested())) {
                TraceLogger::Get().Logf("VANILLA_SURRENDER_SYNC_CLEAR heat=%d (surrender)", m_heat);
                MT_LOG("PursuitDirector: vanilla suspect cleared while spotted -> honoring Surrender (Heat -> 0)");
                ClearPursuit(false);
                return;
            } else {
                TriggerEvaded();
                return;
            }
        }

        if (!m_cooldown.syncedWithVanilla && !vSus.isSuspect) {
            m_vanillaGrantRetryTimer -= dt;
            if (m_vanillaGrantRetryTimer <= 0.0f) {
                m_vanillaGrantRetryTimer = 2.5f;
                uintptr_t ctrls[kMaxUnits]{};
                int cCnt = 0;
                for (const auto& u : m_units) {
                    if (u.vehicle && u.ctrl && !u.releasedToVanilla && cCnt < (int)kMaxUnits) ctrls[cCnt++] = u.ctrl;
                }
                if (cCnt > 0) bridge.GrantVanillaWanted(ctrls, cCnt);
            }
        }

        if (UpdateBustMeter(m_bust, m_playerSpeedKph, m_closeCops12m, m_cfg.bustSeconds, dt)) {
            TriggerBusted();
            return;
        }

        // V7: Actively maintain fast small-vehicle pursuers (Police_C, NukePolice_C, Zydro_Police_C, PoliceInterceptor1_C)
        if (m_heat >= 1 && m_hasLOS && m_smallPursuerCooldownSec <= 0.0f) {
            int activeSmall = 0;
            for (const auto& u : m_units) {
                if (u.vehicle && !u.releasedToVanilla && !u.isRhino && (nowMs - u.lastSeenMs) <= 2500ULL) {
                    ++activeSmall;
                }
            }
            int desiredSmall = (std::min)(EffectivePackCap() - ActiveRhinoCount(), m_heat + 1);
            if (desiredSmall < 2) desiredSmall = 2;
            int trackedSpawned = 0;
            for (auto& a : m_spawnedPursuers) {
                if (!a) continue;
                if (!mt::classOf(a) || bridge.IsActorBeingDestroyed(a)) { a = 0; continue; }
                ++trackedSpawned;
            }
            if (activeSmall < desiredSmall && trackedSpawned < (int)kMaxSpawnedPursuers - 2) {
                float aheadCm = ClampDir(26000.0f + pPose.speedCmS * 2.2f, 26000.0f, 34000.0f);
                TrySpawnSmallPursuerAhead(aheadCm);
            }
        }

        if (m_heat >= 4 && m_hasLOS) {
            if (!HasActiveRhinoType(false) && m_muhanCooldownSec <= 0.0f) {
                TrySpawnRhinoAhead(29000.0f, false);
            }
            if (m_heat >= 5 && !HasActiveRhinoType(true) && m_duroCooldownSec <= 0.0f) {
                TrySpawnRhinoAhead(27000.0f, true);
            }
        }

        m_profileSaveTimer += dt;
        if (m_profileSaveTimer >= 60.0f) {
            m_profileSaveTimer = 0.0f;
            SaveProfileNow();
        }
    }
}

#endif // AI_UNIT_TEST_BUILD

} // namespace ai
