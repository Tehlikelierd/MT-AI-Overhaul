#include "driving_debugger.h"

#if defined(AI_DEV_STRESS_TESTER) || defined(AI_UNIT_TEST_BUILD)

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace ai {

const char* MistakeTypeName(MistakeType m) {
    switch (m) {
        case MistakeType::UndersteerRunOff:      return "UndersteerRunOff";
        case MistakeType::MissedJunctionBrake:   return "MissedJunctionBrake";
        case MistakeType::CivilianNearMissOrHit: return "CivilianNearMissOrHit";
        case MistakeType::OffroadUTurn:          return "OffroadUTurn";
        case MistakeType::SteerOscillation:      return "SteerOscillation";
        case MistakeType::StalledOrWedged:       return "StalledOrWedged";
        case MistakeType::SlotThrash:            return "SlotThrash";
        default:                                 return "Unknown";
    }
}

uint32_t EvaluateDrivingMistakes(CopMistakeEvalState& state, const CopDebugFrame& frame,
                                 uint64_t currentSlotEvictions,
                                 uint64_t prevSessionEvictions) {
    uint32_t mask = 0;

    float dtSec = 0.05f;
    if (state.initialized && frame.tsMs > state.prevTsMs) {
        uint64_t diffMs = frame.tsMs - state.prevTsMs;
        dtSec = (float)diffMs * 0.001f;
        if (dtSec < 0.001f) dtSec = 0.001f;
        if (dtSec > 0.25f) dtSec = 0.25f;
    }

    // 1. UndersteerRunOff: road-only cop transitions onRoad 1->0 at > 25 kph, not on bridge, not offroadAllowed
    if (state.initialized && state.prevOnRoad && !frame.onRoad &&
        frame.speedKph > 25.0f && !frame.isOnBridge &&
        !frame.offroadAllowed && !frame.offroadCapable) {
        mask |= (1u << (uint8_t)MistakeType::UndersteerRunOff);
    }

    // 2. MissedJunctionBrake: upcomingCurvature >= 0.030, speedKph > junctionCapKph + 18, brake < 0.15 for >= 0.35 s
    if (frame.limiter.junctionCapKph > 1.0f && frame.limiter.junctionCapKph < 500.0f &&
        frame.upcomingCurvature >= 0.030f &&
        frame.speedKph > frame.limiter.junctionCapKph + 18.0f &&
        frame.limiter.brake < 0.15f) {
        state.missedJunctionBrakeSec += dtSec;
        if (state.missedJunctionBrakeSec >= 0.35f) {
            mask |= (1u << (uint8_t)MistakeType::MissedJunctionBrake);
        }
    } else {
        state.missedJunctionBrakeSec = 0.0f;
    }

    // 3. CivilianNearMissOrHit: nearestCivDistCm < 420 && fabs(nearestCivLatCm) < 210 OR sudden -25 kph decel spike near civilian
    bool nearCivDirect = (frame.nearestCivDistCm < 420.0f && std::fabs(frame.nearestCivLatCm) < 210.0f);
    bool nearCivSpike = (state.initialized &&
                         (state.prevSpeedKph - frame.speedKph) >= 25.0f &&
                         frame.nearestCivDistCm < 900.0f);
    if (nearCivDirect || nearCivSpike) {
        mask |= (1u << (uint8_t)MistakeType::CivilianNearMissOrHit);
    }

    // 4. OffroadUTurn: UTurnHandbrake while !onRoad for road-only cop OR initiating into < 320 cm corridor
    if (frame.mode == PoliceDriveMode::UTurnHandbrake) {
        bool offroadViolation = (!frame.onRoad && !frame.offroadCapable && !frame.offroadAllowed);
        bool narrowCorridor = false;
        if (!state.uturnInitChecked) {
            state.uturnInitChecked = true;
            if (frame.onRoad) {
                float dir = (std::fabs(frame.uturnTurnSign) > 0.1f) ? frame.uturnTurnSign : frame.steer.finalSteer;
                if (dir < 0.0f && std::fabs(frame.steer.corridorMinLeftCm) < 320.0f) {
                    narrowCorridor = true;
                } else if (dir > 0.0f && frame.steer.corridorMaxRightCm < 320.0f) {
                    narrowCorridor = true;
                }
            }
        }
        if (offroadViolation || narrowCorridor) {
            mask |= (1u << (uint8_t)MistakeType::OffroadUTurn);
        }
    } else {
        state.uturnInitChecked = false;
    }

    // 5. SteerOscillation: >= 4 sign flips with peak-to-peak |deltaSteer| > 0.70 within 1.2 s at > 30 kph
    // Tracks half-cycle extrema so both instant jumps and rate-limited ramps (2.0-3.6/s @ 20 Hz) trigger accurately.
    if (frame.speedKph > 30.0f) {
        float curS = frame.steer.finalSteer;
        int8_t curSign = (curS >= 0.05f) ? int8_t(1) : ((curS <= -0.05f) ? int8_t(-1) : int8_t(0));
        if (!state.initialized) {
            if (curSign != 0) {
                state.oscActiveSign = curSign;
                state.oscExtremum = curS;
            }
        } else {
            if (curSign != 0) {
                if (state.oscActiveSign == 0) {
                    state.oscActiveSign = curSign;
                    state.oscExtremum = curS;
                } else if (curSign == state.oscActiveSign) {
                    if (std::fabs(curS) > std::fabs(state.oscExtremum)) {
                        state.oscExtremum = curS;
                    }
                } else {
                    state.oscPrevExtremum = state.oscExtremum;
                    state.oscActiveSign = curSign;
                    state.oscExtremum = curS;
                    state.oscFlipPending = true;
                }
            }
            if (state.oscFlipPending && std::fabs(state.oscExtremum - state.oscPrevExtremum) > 0.70f) {
                state.oscFlipPending = false;
                state.flipTimestampsMs[(size_t)state.flipHead] = frame.tsMs;
                state.flipHead = (state.flipHead + 1) % CopMistakeEvalState::kMaxFlipHistory;
                if (state.flipCount < CopMistakeEvalState::kMaxFlipHistory) ++state.flipCount;
            }
            int recentFlips = 0;
            for (int i = 0; i < state.flipCount; ++i) {
                uint64_t fts = state.flipTimestampsMs[(size_t)i];
                if (frame.tsMs >= fts && (frame.tsMs - fts) <= 1200ULL) {
                    ++recentFlips;
                }
            }
            if (recentFlips >= 4) {
                mask |= (1u << (uint8_t)MistakeType::SteerOscillation);
            }
        }
    } else {
        state.flipCount = 0;
        state.flipHead = 0;
        state.oscActiveSign = 0;
        state.oscExtremum = 0.0f;
        state.oscPrevExtremum = 0.0f;
        state.oscFlipPending = false;
    }

    // 6. StalledOrWedged: throttle > 0.35 && speedKph < 2.0 for >= 2.0 s outside Pin/Box
    bool inPinOrBox = (frame.contactAction == 4) ||
                      (frame.boxSlot != BoxSlot::None) ||
                      (frame.mode == PoliceDriveMode::BoxFront) ||
                      (frame.mode == PoliceDriveMode::BoxRear) ||
                      (frame.mode == PoliceDriveMode::BoxLeft) ||
                      (frame.mode == PoliceDriveMode::BoxRight);
    if (!inPinOrBox && frame.limiter.throttle > 0.35f && frame.speedKph < 2.0f) {
        state.stalledSec += dtSec;
        if (state.stalledSec >= 2.0f) {
            mask |= (1u << (uint8_t)MistakeType::StalledOrWedged);
        }
    } else {
        state.stalledSec = 0.0f;
    }

    // 7. SlotThrash: m_slotEvictions incremented
    uint64_t evictVal = (currentSlotEvictions > frame.slotEvictionsSnapshot)
                            ? currentSlotEvictions
                            : frame.slotEvictionsSnapshot;
    uint64_t baselineEvict = state.initialized
                                 ? (std::max)(state.prevSlotEvictions, prevSessionEvictions)
                                 : prevSessionEvictions;
    if (evictVal > baselineEvict) {
        mask |= (1u << (uint8_t)MistakeType::SlotThrash);
    }
    state.prevSlotEvictions = evictVal;

    state.initialized = true;
    state.prevOnRoad = frame.onRoad;
    state.prevSpeedKph = frame.speedKph;
    state.prevSteer = frame.steer.finalSteer;
    state.prevTsMs = frame.tsMs;
    return mask;
}

} // namespace ai

#endif // AI_DEV_STRESS_TESTER || AI_UNIT_TEST_BUILD

#if defined(AI_DEV_STRESS_TESTER) && !defined(AI_UNIT_TEST_BUILD)

#include "../include/mt_plugin.hpp"
#include "ue_bridge.h"
#include "road_graph.h"
#include <windows.h>
#include <cwchar>

namespace ai {

static float SanitizeJsonF(float v) {
    return std::isfinite(v) ? v : 0.0f;
}

static void SanitizeIdent(const char* src, char* dst, size_t cap) {
    if (!dst || cap == 0) return;
    if (!src || !*src) {
        std::snprintf(dst, cap, "Unknown");
        return;
    }
    size_t w = 0;
    for (size_t i = 0; src[i] != '\0' && w + 1 < cap; ++i) {
        char c = src[i];
        bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                  (c >= '0' && c <= '9') || c == '_' || c == '-';
        dst[w++] = ok ? c : '_';
    }
    dst[w] = '\0';
    if (w == 0) std::snprintf(dst, cap, "Unknown");
}

static void WriteJsonEscaped(std::string& out, const char* s) {
    if (!s) return;
    for (; *s; ++s) {
        char c = *s;
        if (c == '"' || c == '\\') {
            out.push_back('\\');
            out.push_back(c);
        } else if (c == '\n' || c == '\r' || c == '\t') {
            out.push_back(' ');
        } else if ((unsigned char)c >= 0x20) {
            out.push_back(c);
        }
    }
}

static void FormatCopFrameJson(const CopDebugFrame& f, std::string& out) {
    char buf[2048];
    char clsClean[32]{};
    char winClean[24]{};
    SanitizeIdent(f.vehClass, clsClean, sizeof(clsClean));
    SanitizeIdent(f.limiter.winningLimiter, winClean, sizeof(winClean));

    out.clear();
    out.reserve(1600);

    int n = std::snprintf(
        buf, sizeof(buf),
        "{\"ts\":%llu,\"copId\":%u,\"veh\":\"0x%llX\",\"vehClass\":\"%s\","
        "\"role\":\"%s\",\"mode\":\"%s\","
        "\"pos\":[%.1f,%.1f,%.1f],\"vel\":[%.1f,%.1f,%.1f],"
        "\"speedKph\":%.2f,\"fwdSpeed\":%.1f,\"latSpeed\":%.1f,\"slipBetaDeg\":%.2f,"
        "\"yawDeg\":%.2f,\"yawRateRadS\":%.3f,\"desiredYawRateRadS\":%.3f,\"upZ\":%.3f,"
        "\"gear\":%d,\"neutralGear\":%d,\"rpm\":%.0f,\"onRoad\":%d,\"isOnBridge\":%d,"
        "\"waterBodies\":%d,\"roadId\":%u,\"curNode\":%d,\"diffLock\":%d,"
        "\"perceivedMaxLat\":%.2f,\"slipRisk\":%.3f,\"tickUs\":%u,"
        "\"offroadAllowed\":%d,\"offroadCapable\":%d,"
        "\"playerPos\":[%.1f,%.1f,%.1f],\"playerSpeedKph\":%.2f,\"distToPlayerM\":%.2f,",
        (unsigned long long)f.tsMs, f.copId, (unsigned long long)f.veh, clsClean,
        PackRoleName(f.role), PoliceDriveModeName(f.mode),
        SanitizeJsonF(f.pos.x), SanitizeJsonF(f.pos.y), SanitizeJsonF(f.pos.z),
        SanitizeJsonF(f.vel.x), SanitizeJsonF(f.vel.y), SanitizeJsonF(f.vel.z),
        SanitizeJsonF(f.speedKph), SanitizeJsonF(f.fwdSpeed), SanitizeJsonF(f.latSpeed), SanitizeJsonF(f.slipBetaDeg),
        SanitizeJsonF(f.yawDeg), SanitizeJsonF(f.yawRateRadS), SanitizeJsonF(f.desiredYawRateRadS), SanitizeJsonF(f.upZ),
        f.gear, f.neutralGear, SanitizeJsonF(f.rpm), (int)f.onRoad, (int)f.isOnBridge,
        f.waterBodies, f.roadId, f.curNode, (int)f.diffLock,
        SanitizeJsonF(f.perceivedMaxLat), SanitizeJsonF(f.slipRisk), f.tickUs,
        (int)f.offroadAllowed, (int)f.offroadCapable,
        SanitizeJsonF(f.playerPos.x), SanitizeJsonF(f.playerPos.y), SanitizeJsonF(f.playerPos.z),
        SanitizeJsonF(f.playerSpeedKph), SanitizeJsonF(f.distToPlayerCm * 0.01f));
    if (n > 0) out.append(buf, (size_t)n);

    n = std::snprintf(
        buf, sizeof(buf),
        "\"steer\":{\"ppAngle\":%.4f,\"stanleyHeadingErr\":%.4f,\"stanleyCteTerm\":%.4f,"
        "\"yawDampTerm\":%.4f,\"counterSteerTerm\":%.4f,\"whiskerBiasCm\":%.1f,"
        "\"trafficBiasCm\":%.1f,\"overtakeBiasCm\":%.1f,\"corridorMinLeftCm\":%.1f,"
        "\"corridorMaxRightCm\":%.1f,\"rawSteer\":%.4f,\"clampedSteer\":%.4f,"
        "\"rateLimitedSteer\":%.4f,\"finalSteer\":%.4f,\"aimPoint\":[%.1f,%.1f,%.1f]},",
        SanitizeJsonF(f.steer.ppAngle), SanitizeJsonF(f.steer.stanleyHeadingErr), SanitizeJsonF(f.steer.stanleyCteTerm),
        SanitizeJsonF(f.steer.yawDampTerm), SanitizeJsonF(f.steer.counterSteerTerm), SanitizeJsonF(f.steer.whiskerBiasCm),
        SanitizeJsonF(f.steer.trafficBiasCm), SanitizeJsonF(f.steer.overtakeBiasCm), SanitizeJsonF(f.steer.corridorMinLeftCm),
        SanitizeJsonF(f.steer.corridorMaxRightCm), SanitizeJsonF(f.steer.rawSteer), SanitizeJsonF(f.steer.clampedSteer),
        SanitizeJsonF(f.steer.rateLimitedSteer), SanitizeJsonF(f.steer.finalSteer),
        SanitizeJsonF(f.steer.aimPoint.x), SanitizeJsonF(f.steer.aimPoint.y), SanitizeJsonF(f.steer.aimPoint.z));
    if (n > 0) out.append(buf, (size_t)n);

    n = std::snprintf(
        buf, sizeof(buf),
        "\"limiter\":{\"requestedTargetKph\":%.2f,\"roadLimitCapKph\":%.2f,\"lookaheadBrakeCapKph\":%.2f,"
        "\"junctionCapKph\":%.2f,\"slipCapKph\":%.2f,\"trafficTTCCapKph\":%.2f,\"whiskerCapKph\":%.2f,"
        "\"winningLimiter\":\"%s\",\"throttle\":%.3f,\"brake\":%.3f,\"handBrake\":%.3f,\"clutch\":%.3f,"
        "\"downforceZ\":%.1f,\"offroadAssistZ\":%.1f,\"rubberbandAccel\":%.1f},",
        SanitizeJsonF(f.limiter.requestedTargetKph), SanitizeJsonF(f.limiter.roadLimitCapKph), SanitizeJsonF(f.limiter.lookaheadBrakeCapKph),
        SanitizeJsonF(f.limiter.junctionCapKph), SanitizeJsonF(f.limiter.slipCapKph), SanitizeJsonF(f.limiter.trafficTTCCapKph),
        SanitizeJsonF(f.limiter.whiskerCapKph), winClean,
        SanitizeJsonF(f.limiter.throttle), SanitizeJsonF(f.limiter.brake), SanitizeJsonF(f.limiter.handBrake), SanitizeJsonF(f.limiter.clutch),
        SanitizeJsonF(f.limiter.downforceZ), SanitizeJsonF(f.limiter.offroadAssistZ), SanitizeJsonF(f.limiter.rubberbandAccel));
    if (n > 0) out.append(buf, (size_t)n);

    n = std::snprintf(
        buf, sizeof(buf),
        "\"whiskerDist\":[%.0f,%.0f,%.0f,%.0f,%.0f],"
        "\"nearestCivDistCm\":%.1f,\"nearestCivTTCSec\":%.2f,\"nearestCivLatCm\":%.1f,"
        "\"nearestCivRelSpeedKph\":%.2f,\"nearestCivPos\":[%.1f,%.1f,%.1f],\"hasNearestCiv\":%d,"
        "\"pathCount\":%d,\"pathCursor\":%d,\"upcomingCurvature\":%.5f,\"signedCurvature\":%.5f,"
        "\"isJunctionAhead\":%d,\"trailUsed\":%d,\"contactAction\":%u,"
        "\"swarmSlot\":\"%s\",\"swarmStage\":\"%s\",\"boxSlot\":\"%s\","
        "\"uturnPhase\":%u,\"uturnTurnSign\":%.1f,\"activeMistakeMask\":%u,\"pathPts\":[",
        SanitizeJsonF(f.whiskerDist[0]), SanitizeJsonF(f.whiskerDist[1]), SanitizeJsonF(f.whiskerDist[2]),
        SanitizeJsonF(f.whiskerDist[3]), SanitizeJsonF(f.whiskerDist[4]),
        SanitizeJsonF(f.nearestCivDistCm), SanitizeJsonF(f.nearestCivTTCSec), SanitizeJsonF(f.nearestCivLatCm),
        SanitizeJsonF(f.nearestCivRelSpeedKph),
        SanitizeJsonF(f.nearestCivPos.x), SanitizeJsonF(f.nearestCivPos.y), SanitizeJsonF(f.nearestCivPos.z),
        (int)f.hasNearestCiv, f.pathCount, f.pathCursor,
        SanitizeJsonF(f.upcomingCurvature), SanitizeJsonF(f.signedCurvature),
        (int)f.isJunctionAhead, (int)f.trailUsed, (unsigned)f.contactAction,
        SwarmSlotName(f.swarmSlot), SwarmStageName(f.swarmStage), BoxSlotName(f.boxSlot),
        (unsigned)f.uturnPhase, SanitizeJsonF(f.uturnTurnSign), f.activeMistakeMask);
    if (n > 0) out.append(buf, (size_t)n);

    int pCnt = (f.pathPtsCount < 0) ? 0 : ((f.pathPtsCount > 8) ? 8 : f.pathPtsCount);
    for (int i = 0; i < pCnt; ++i) {
        n = std::snprintf(buf, sizeof(buf), "%s[%.1f,%.1f,%.1f]",
                          (i > 0) ? "," : "",
                          SanitizeJsonF(f.pathPts[(size_t)i].x),
                          SanitizeJsonF(f.pathPts[(size_t)i].y),
                          SanitizeJsonF(f.pathPts[(size_t)i].z));
        if (n > 0) out.append(buf, (size_t)n);
    }
    out.append("]}");
}

DrivingDebugger& DrivingDebugger::Get() {
    static DrivingDebugger instance;
    return instance;
}

void DrivingDebugger::StartSession() {
    if (m_running.load(std::memory_order_acquire)) return;

    CreateDirectoryA("C:\\mtmod", nullptr);
    CreateDirectoryA("C:\\mtmod\\logs", nullptr);
    CreateDirectoryA("C:\\mtmod\\logs\\sessions", nullptr);

    SYSTEMTIME st{};
    GetLocalTime(&st);
    char dirBuf[256];
    std::snprintf(dirBuf, sizeof(dirBuf),
                  "C:\\mtmod\\logs\\sessions\\session_%04d%02d%02d_%02d%02d%02d",
                  st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
    m_sessionDir = dirBuf;
    CreateDirectoryA(m_sessionDir.c_str(), nullptr);
    CreateDirectoryA((m_sessionDir + "\\cops").c_str(), nullptr);
    CreateDirectoryA((m_sessionDir + "\\incidents").c_str(), nullptr);

    m_queue = new QueueSlot[kFrameQueueCap]();
    m_writerCops = new WriterCopState[kMaxTrackedCops]();
    m_writeIdx.store(0, std::memory_order_release);
    m_readIdx.store(0, std::memory_order_release);
    m_totalMistakes.store(0, std::memory_order_relaxed);
    m_dropped.store(0, std::memory_order_relaxed);
    m_lockedVeh.store(0, std::memory_order_relaxed);
    m_lockedCopId.store(0, std::memory_order_relaxed);
    m_nextCopId = 1;
    m_lastSlotEvictions = 0;
    m_liveCops.fill(CopLiveSlot{});
    m_recentFeed.fill(MistakeFeedEntry{});
    m_feedWriteIdx = 0;
    m_feedCount = 0;
    m_pendingIncidents.fill(PendingIncident{});

    m_eventsFile = std::fopen((m_sessionDir + "\\events.jsonl").c_str(), "wb");
    m_playerFile = std::fopen((m_sessionDir + "\\player.jsonl").c_str(), "wb");

    m_running.store(true, std::memory_order_release);

    struct Trampoline {
        static DWORD WINAPI Run(LPVOID ctx) {
            static_cast<DrivingDebugger*>(ctx)->WriterLoop();
            return 0;
        }
    };
    m_thread = CreateThread(nullptr, 0, &Trampoline::Run, this, 0, nullptr);
    MT_LOG("DrivingDebugger: session started -> %s", m_sessionDir.c_str());
}

void DrivingDebugger::StopSession() {
    if (!m_running.exchange(false, std::memory_order_acq_rel)) return;
    bool threadExitedCleanly = true;
    if (m_thread) {
        DWORD waitRes = WaitForSingleObject(static_cast<HANDLE>(m_thread), INFINITE);
        threadExitedCleanly = (waitRes == WAIT_OBJECT_0);
        CloseHandle(static_cast<HANDLE>(m_thread));
        m_thread = nullptr;
    }
    if (!threadExitedCleanly) {
        return;
    }

    if (m_writerCops) {
        for (size_t i = 0; i < kMaxTrackedCops; ++i) {
            if (m_writerCops[i].fileHandle) {
                std::fclose(static_cast<FILE*>(m_writerCops[i].fileHandle));
                m_writerCops[i].fileHandle = nullptr;
            }
        }
        delete[] m_writerCops;
        m_writerCops = nullptr;
    }
    if (m_eventsFile) {
        std::fclose(static_cast<FILE*>(m_eventsFile));
        m_eventsFile = nullptr;
    }
    if (m_playerFile) {
        std::fclose(static_cast<FILE*>(m_playerFile));
        m_playerFile = nullptr;
    }
    delete[] m_queue;
    m_queue = nullptr;
}

bool DrivingDebugger::PushQueue(const QueueSlot& item) {
    if (!m_running.load(std::memory_order_acquire) || !m_queue) return false;
    uint64_t w = m_writeIdx.load(std::memory_order_relaxed);
    for (;;) {
        uint64_t r = m_readIdx.load(std::memory_order_acquire);
        if (w - r >= kFrameQueueCap) {
            m_dropped.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        if (m_writeIdx.compare_exchange_weak(w, w + 1, std::memory_order_acq_rel, std::memory_order_relaxed)) {
            break;
        }
    }
    QueueSlot& dst = m_queue[w & (kFrameQueueCap - 1)];
    dst.kind = item.kind;
    dst.copFrame = item.copFrame;
    dst.playerFrame = item.playerFrame;
    std::memcpy(dst.eventType, item.eventType, sizeof(dst.eventType));
    std::memcpy(dst.eventDetail, item.eventDetail, sizeof(dst.eventDetail));
    dst.tsMs = item.tsMs;
    dst.ready.store(1, std::memory_order_release);
    return true;
}

bool DrivingDebugger::PopQueue(QueueSlot& out) {
    if (!m_queue) return false;
    uint64_t r = m_readIdx.load(std::memory_order_relaxed);
    uint64_t w = m_writeIdx.load(std::memory_order_acquire);
    if (r >= w) return false;
    QueueSlot& src = m_queue[r & (kFrameQueueCap - 1)];
    if (src.ready.load(std::memory_order_acquire) == 0) return false;
    out.kind = src.kind;
    out.copFrame = src.copFrame;
    out.playerFrame = src.playerFrame;
    std::memcpy(out.eventType, src.eventType, sizeof(out.eventType));
    std::memcpy(out.eventDetail, src.eventDetail, sizeof(out.eventDetail));
    out.tsMs = src.tsMs;
    src.ready.store(0, std::memory_order_release);
    m_readIdx.store(r + 1, std::memory_order_release);
    return true;
}

void DrivingDebugger::WriteIncidentFile(WriterCopState& wc, const PendingIncident& inc) {
    if (m_sessionDir.empty()) return;
    char path[512];
    char misClean[32]{};
    SanitizeIdent(inc.mistakeName, misClean, sizeof(misClean));
    std::snprintf(path, sizeof(path),
                  "%s\\incidents\\inc_%llu_cop%u_%s.jsonl",
                  m_sessionDir.c_str(),
                  (unsigned long long)inc.triggerTsMs,
                  inc.copId, misClean);

    FILE* f = std::fopen(path, "wb");
    if (!f) return;

    CopDebugFrame frames[IncidentRingBuffer::kCapacity];
    size_t cnt = wc.ring.CopyChronological(frames, IncidentRingBuffer::kCapacity);

    char clsClean[32]{};
    SanitizeIdent(inc.vehClass, clsClean, sizeof(clsClean));
    std::fprintf(f,
                 "{\"header\":true,\"mistake\":\"%s\",\"copId\":%u,\"veh\":\"0x%llX\","
                 "\"vehClass\":\"%s\",\"triggerTs\":%llu,\"frameCount\":%zu}\n",
                 misClean, inc.copId, (unsigned long long)inc.veh, clsClean,
                 (unsigned long long)inc.triggerTsMs, cnt);

    std::string line;
    for (size_t i = 0; i < cnt; ++i) {
        FormatCopFrameJson(frames[i], line);
        std::fwrite(line.data(), 1, line.size(), f);
        std::fputc('\n', f);
    }
    std::fclose(f);
}

void DrivingDebugger::ProcessQueueItem(const QueueSlot& item) {
    if (item.kind == QueueItemKind::WorldChanged) {
        FILE* ef = static_cast<FILE*>(m_eventsFile);
        if (ef) {
            std::fprintf(ef, "{\"ts\":%llu,\"type\":\"WORLD_CHANGED\",\"detail\":\"%s\"}\n",
                         (unsigned long long)item.tsMs, item.eventDetail);
            std::fflush(ef);
        }
        if (m_writerCops) {
            for (size_t i = 0; i < kMaxTrackedCops; ++i) {
                auto& wc = m_writerCops[i];
                if (wc.fileHandle) {
                    FILE* cf = static_cast<FILE*>(wc.fileHandle);
                    std::fflush(cf);
                    std::fclose(cf);
                    wc.fileHandle = nullptr;
                }
                wc.veh = 0;
                wc.copId = 0;
                wc.ring.Clear();
            }
        }
        for (auto& pi : m_pendingIncidents) pi.active = false;
        return;
    }

    if (item.kind == QueueItemKind::Event) {
        FILE* ef = static_cast<FILE*>(m_eventsFile);
        if (ef) {
            std::string line;
            line.reserve(320);
            char head[96];
            std::snprintf(head, sizeof(head), "{\"ts\":%llu,\"type\":\"", (unsigned long long)item.tsMs);
            line.append(head);
            WriteJsonEscaped(line, item.eventType);
            line.append("\",\"detail\":\"");
            WriteJsonEscaped(line, item.eventDetail);
            line.append("\"}\n");
            std::fwrite(line.data(), 1, line.size(), ef);
        }
        return;
    }

    if (item.kind == QueueItemKind::PlayerFrame) {
        FILE* pf = static_cast<FILE*>(m_playerFile);
        if (pf) {
            const auto& p = item.playerFrame;
            std::fprintf(
                pf,
                "{\"ts\":%llu,\"pos\":[%.1f,%.1f,%.1f],\"vel\":[%.1f,%.1f,%.1f],"
                "\"speedKph\":%.2f,\"yawDeg\":%.2f,\"onRoad\":%d,\"roadId\":%u,"
                "\"corridorMinLeftCm\":%.1f,\"corridorMaxRightCm\":%.1f,"
                "\"heat\":%d,\"bustProgress\":%.3f,\"cooldownProgress\":%.3f}\n",
                (unsigned long long)p.tsMs,
                SanitizeJsonF(p.pos.x), SanitizeJsonF(p.pos.y), SanitizeJsonF(p.pos.z),
                SanitizeJsonF(p.vel.x), SanitizeJsonF(p.vel.y), SanitizeJsonF(p.vel.z),
                SanitizeJsonF(p.speedKph), SanitizeJsonF(p.yawDeg), (int)p.onRoad, p.roadId,
                SanitizeJsonF(p.corridorMinLeftCm), SanitizeJsonF(p.corridorMaxRightCm),
                p.heat, SanitizeJsonF(p.bustProgress), SanitizeJsonF(p.cooldownProgress));
        }
        return;
    }

    if (item.kind == QueueItemKind::F10Marker) {
        FILE* ef = static_cast<FILE*>(m_eventsFile);
        if (ef) {
            std::fprintf(ef, "{\"ts\":%llu,\"type\":\"F10_MARKER\",\"detail\":\"%s\"}\n",
                         (unsigned long long)item.tsMs, item.eventDetail);
        }
        // Snapshot the targeted cop (or first active cop) immediately
        if (m_writerCops) {
            WriterCopState* target = nullptr;
            for (size_t i = 0; i < kMaxTrackedCops; ++i) {
                if (m_writerCops[i].veh != 0 && m_writerCops[i].copId == item.copFrame.copId) {
                    target = &m_writerCops[i];
                    break;
                }
                if (!target && m_writerCops[i].veh != 0 && m_writerCops[i].ring.Count() > 0) {
                    target = &m_writerCops[i];
                }
            }
            if (target && target->ring.Count() > 0) {
                PendingIncident inc{};
                inc.active = true;
                inc.copId = target->copId;
                inc.veh = target->veh;
                std::snprintf(inc.vehClass, sizeof(inc.vehClass), "%s", target->vehClass);
                std::snprintf(inc.mistakeName, sizeof(inc.mistakeName), "F10Marker");
                inc.triggerTsMs = item.tsMs;
                WriteIncidentFile(*target, inc);
            }
        }
        return;
    }

    if (item.kind == QueueItemKind::CopFrame && m_writerCops) {
        const auto& f = item.copFrame;
        WriterCopState* wc = nullptr;
        WriterCopState* empty = nullptr;
        WriterCopState* oldestNoPending = nullptr;
        WriterCopState* oldestAny = nullptr;
        for (size_t i = 0; i < kMaxTrackedCops; ++i) {
            WriterCopState& cand = m_writerCops[i];
            if (cand.veh == f.veh && cand.copId == f.copId) {
                wc = &cand;
                break;
            }
            if (cand.veh == 0) {
                if (!empty) empty = &cand;
                continue;
            }
            bool hasPending = false;
            for (const auto& pi : m_pendingIncidents) {
                if (pi.active && pi.veh == cand.veh && pi.copId == cand.copId) {
                    hasPending = true;
                    break;
                }
            }
            if (!hasPending && (!oldestNoPending || cand.lastFrameTsMs < oldestNoPending->lastFrameTsMs)) {
                oldestNoPending = &cand;
            }
            if (!oldestAny || cand.lastFrameTsMs < oldestAny->lastFrameTsMs) {
                oldestAny = &cand;
            }
        }
        if (!wc) {
            WriterCopState* target = empty ? empty : (oldestNoPending ? oldestNoPending : oldestAny);
            if (!target) return;
            if (target->veh != 0) {
                for (auto& pi : m_pendingIncidents) {
                    if (pi.active && pi.veh == target->veh && pi.copId == target->copId) {
                        WriteIncidentFile(*target, pi);
                        pi.active = false;
                    }
                }
                if (target->fileHandle) {
                    FILE* oldF = static_cast<FILE*>(target->fileHandle);
                    std::fflush(oldF);
                    std::fclose(oldF);
                    target->fileHandle = nullptr;
                }
            }
            wc = target;
            wc->veh = f.veh;
            wc->copId = f.copId;
            std::snprintf(wc->vehClass, sizeof(wc->vehClass), "%s", f.vehClass);
            wc->ring.Clear();
            wc->lastFrameTsMs = f.tsMs;

            char clsClean[32]{};
            SanitizeIdent(f.vehClass, clsClean, sizeof(clsClean));
            char cpath[512];
            std::snprintf(cpath, sizeof(cpath), "%s\\cops\\cop_%u_%s.jsonl",
                          m_sessionDir.c_str(), f.copId, clsClean);
            wc->fileHandle = std::fopen(cpath, "wb");
        }
        if (!wc) return;

        wc->ring.Push(f);
        wc->lastFrameTsMs = f.tsMs;

        if (wc->fileHandle) {
            std::string line;
            FormatCopFrameJson(f, line);
            FILE* cf = static_cast<FILE*>(wc->fileHandle);
            std::fwrite(line.data(), 1, line.size(), cf);
            std::fputc('\n', cf);
        }

        // Check if an incident dump is scheduled for this cop (triggered by eventDetail carrying mistake name)
        if (item.eventType[0] != '\0') {
            for (auto& pi : m_pendingIncidents) {
                if (!pi.active) {
                    pi.active = true;
                    pi.copId = f.copId;
                    pi.veh = f.veh;
                    std::snprintf(pi.vehClass, sizeof(pi.vehClass), "%s", f.vehClass);
                    std::snprintf(pi.mistakeName, sizeof(pi.mistakeName), "%s", item.eventType);
                    pi.triggerTsMs = f.tsMs;
                    pi.postRemaining = kPostFrames;
                    break;
                }
            }
        }

        for (auto& pi : m_pendingIncidents) {
            if (!pi.active || pi.copId != f.copId || pi.veh != f.veh) continue;
            if (pi.postRemaining > 0) {
                --pi.postRemaining;
                if (pi.postRemaining == 0) {
                    WriteIncidentFile(*wc, pi);
                    pi.active = false;
                }
            }
        }
    }
}

void DrivingDebugger::WriterLoop() {
    QueueSlot slot{};
    uint64_t lastFlushMs = GetTickCount64();

    while (m_running.load(std::memory_order_acquire)) {
        bool any = false;
        while (PopQueue(slot)) {
            ProcessQueueItem(slot);
            any = true;
        }
        uint64_t nowMs = GetTickCount64();
        if (any && (nowMs - lastFlushMs) >= 500ULL) {
            lastFlushMs = nowMs;
            if (m_eventsFile) std::fflush(static_cast<FILE*>(m_eventsFile));
            if (m_playerFile) std::fflush(static_cast<FILE*>(m_playerFile));
            if (m_writerCops) {
                for (size_t i = 0; i < kMaxTrackedCops; ++i) {
                    if (m_writerCops[i].fileHandle) {
                        std::fflush(static_cast<FILE*>(m_writerCops[i].fileHandle));
                    }
                }
            }
        }
        Sleep(20);
    }

    // Drain remaining queued items and flush any pending post-trigger incidents
    while (PopQueue(slot)) {
        ProcessQueueItem(slot);
    }
    if (m_writerCops) {
        for (auto& pi : m_pendingIncidents) {
            if (!pi.active) continue;
            for (size_t i = 0; i < kMaxTrackedCops; ++i) {
                if (m_writerCops[i].veh == pi.veh && m_writerCops[i].copId == pi.copId) {
                    WriteIncidentFile(m_writerCops[i], pi);
                    break;
                }
            }
            pi.active = false;
        }
    }
    if (m_eventsFile) std::fflush(static_cast<FILE*>(m_eventsFile));
    if (m_playerFile) std::fflush(static_cast<FILE*>(m_playerFile));
    if (m_writerCops) {
        for (size_t i = 0; i < kMaxTrackedCops; ++i) {
            if (m_writerCops[i].fileHandle) {
                std::fflush(static_cast<FILE*>(m_writerCops[i].fileHandle));
            }
        }
    }
}

void DrivingDebugger::LogEvent(const char* eventType, const char* detail) {
    if (!m_running.load(std::memory_order_acquire) || !eventType) return;
    QueueSlot item{};
    item.kind = QueueItemKind::Event;
    item.tsMs = GetTickCount64();
    std::snprintf(item.eventType, sizeof(item.eventType), "%s", eventType);
    if (detail) std::snprintf(item.eventDetail, sizeof(item.eventDetail), "%s", detail);
    PushQueue(item);
}

void DrivingDebugger::RecordPlayerFrame(const PlayerDebugFrame& frame) {
    if (!m_running.load(std::memory_order_acquire)) return;
    QueueSlot item{};
    item.kind = QueueItemKind::PlayerFrame;
    item.playerFrame = frame;
    item.tsMs = frame.tsMs;
    PushQueue(item);
}

void DrivingDebugger::TriggerF10Marker() {
    if (!m_running.load(std::memory_order_acquire)) return;
    QueueSlot item{};
    item.kind = QueueItemKind::F10Marker;
    item.tsMs = GetTickCount64();
    item.copFrame.copId = m_lockedCopId.load(std::memory_order_relaxed);
    std::snprintf(item.eventDetail, sizeof(item.eventDetail), "USER MARKER (F10)");
    PushQueue(item);
}

int DrivingDebugger::FindOrAllocLiveSlot(uintptr_t veh, uint64_t nowMs) {
    int empty = -1;
    int oldest = 0;
    uint64_t oldestMs = UINT64_MAX;
    for (size_t i = 0; i < kMaxTrackedCops; ++i) {
        if (m_liveCops[i].veh == veh) return (int)i;
        if (m_liveCops[i].veh == 0 && empty < 0) empty = (int)i;
        if (m_liveCops[i].lastSeenMs < oldestMs) {
            oldestMs = m_liveCops[i].lastSeenMs;
            oldest = (int)i;
        }
    }
    int chosen = (empty >= 0) ? empty : oldest;
    m_liveCops[(size_t)chosen] = CopLiveSlot{};
    m_liveCops[(size_t)chosen].veh = veh;
    m_liveCops[(size_t)chosen].copId = m_nextCopId++;
    m_liveCops[(size_t)chosen].lastSeenMs = nowMs;
    return chosen;
}

void DrivingDebugger::RecordCopFrame(const CopDebugFrame& frameIn, uint64_t slotEvictions) {
    if (!frameIn.veh) return;
    uint64_t nowMs = frameIn.tsMs ? frameIn.tsMs : GetTickCount64();
    int idx = FindOrAllocLiveSlot(frameIn.veh, nowMs);
    auto& live = m_liveCops[(size_t)idx];
    live.lastSeenMs = nowMs;

    CopDebugFrame frame = frameIn;
    frame.copId = live.copId;
    frame.tsMs = nowMs;
    frame.slotEvictionsSnapshot = slotEvictions;

    uint32_t mask = EvaluateDrivingMistakes(live.evalState, frame, slotEvictions, m_lastSlotEvictions);
    if (slotEvictions > m_lastSlotEvictions) {
        m_lastSlotEvictions = slotEvictions;
    }
    frame.activeMistakeMask = mask;
    live.latestFrame = frame;

    if (m_lockedVeh.load(std::memory_order_relaxed) == 0) {
        m_lockedVeh.store(frame.veh, std::memory_order_relaxed);
        m_lockedCopId.store(frame.copId, std::memory_order_relaxed);
    }

    const char* triggeredIncidentMistake = nullptr;
    if (mask != 0) {
        for (uint8_t m = 0; m < (uint8_t)MistakeType::Count; ++m) {
            if ((mask & (1u << m)) == 0) continue;
            uint64_t prevTrig = live.lastTriggerMs[(size_t)m];
            if (prevTrig == 0 || (nowMs - prevTrig) >= kDebounceMs) {
                live.lastTriggerMs[(size_t)m] = nowMs;
                m_totalMistakes.fetch_add(1, std::memory_order_relaxed);

                MistakeFeedEntry& fe = m_recentFeed[(size_t)m_feedWriteIdx];
                fe.tsMs = nowMs;
                fe.copId = frame.copId;
                fe.type = (MistakeType)m;
                std::snprintf(fe.info, sizeof(fe.info), "%s %.0fkph",
                              PoliceDriveModeName(frame.mode), frame.speedKph);
                m_feedWriteIdx = (m_feedWriteIdx + 1) % 5;
                if (m_feedCount < 5) ++m_feedCount;

                if (m_autoLockOnMistake.load(std::memory_order_relaxed)) {
                    m_lockedVeh.store(frame.veh, std::memory_order_relaxed);
                    m_lockedCopId.store(frame.copId, std::memory_order_relaxed);
                }

                if (!triggeredIncidentMistake) {
                    triggeredIncidentMistake = MistakeTypeName((MistakeType)m);
                }

                char ev[160];
                std::snprintf(ev, sizeof(ev), "copId=%u mistake=%s mode=%s spd=%.1f",
                              frame.copId, MistakeTypeName((MistakeType)m),
                              PoliceDriveModeName(frame.mode), frame.speedKph);
                LogEvent("MISTAKE_TRIGGERED", ev);
            }
        }
    }

    if (m_running.load(std::memory_order_acquire)) {
        QueueSlot item{};
        item.kind = QueueItemKind::CopFrame;
        item.copFrame = frame;
        item.tsMs = nowMs;
        if (triggeredIncidentMistake) {
            std::snprintf(item.eventType, sizeof(item.eventType), "%s", triggeredIncidentMistake);
        }
        PushQueue(item);
    }
}

void DrivingDebugger::PollInput(bool gameFocused) {
    if (!gameFocused) {
        m_prevF7 = false;
        m_prevLBracket = false;
        m_prevRBracket = false;
        m_prevBackslash = false;
        return;
    }

    bool downF7 = (GetAsyncKeyState(VK_F7) & 0x8000) != 0;
    bool downLB = (GetAsyncKeyState(VK_OEM_4) & 0x8000) != 0;
    bool downRB = (GetAsyncKeyState(VK_OEM_6) & 0x8000) != 0;
    bool downBS = (GetAsyncKeyState(VK_OEM_5) & 0x8000) != 0;

    if (downF7 && !m_prevF7) m_cmdMask.EnqueueBit(1u << 0);
    if (downLB && !m_prevLBracket) m_cmdMask.EnqueueBit(1u << 1);
    if (downRB && !m_prevRBracket) m_cmdMask.EnqueueBit(1u << 2);
    if (downBS && !m_prevBackslash) m_cmdMask.EnqueueBit(1u << 3);

    m_prevF7 = downF7;
    m_prevLBracket = downLB;
    m_prevRBracket = downRB;
    m_prevBackslash = downBS;
}

void DrivingDebugger::CycleLockedCop(int delta) {
    uint64_t nowMs = GetTickCount64();
    std::array<int, kMaxTrackedCops> active{};
    int cnt = 0;
    for (int i = 0; i < (int)kMaxTrackedCops; ++i) {
        if (m_liveCops[(size_t)i].veh != 0 && (nowMs - m_liveCops[(size_t)i].lastSeenMs) <= 4000ULL) {
            active[(size_t)cnt++] = i;
        }
    }
    if (cnt == 0) return;

    uintptr_t curV = m_lockedVeh.load(std::memory_order_relaxed);
    int curPos = 0;
    for (int i = 0; i < cnt; ++i) {
        if (m_liveCops[(size_t)active[(size_t)i]].veh == curV) {
            curPos = i;
            break;
        }
    }
    int nextPos = (curPos + delta + cnt) % cnt;
    const auto& nextSlot = m_liveCops[(size_t)active[(size_t)nextPos]];
    m_lockedVeh.store(nextSlot.veh, std::memory_order_relaxed);
    m_lockedCopId.store(nextSlot.copId, std::memory_order_relaxed);
}

void DrivingDebugger::OnWorldChanged() {
    m_cmdMask.DrainAll();
    m_prevF7 = false;
    m_prevLBracket = false;
    m_prevRBracket = false;
    m_prevBackslash = false;
    m_lockedVeh.store(0, std::memory_order_relaxed);
    m_lockedCopId.store(0, std::memory_order_relaxed);
    m_liveCops.fill(CopLiveSlot{});
    m_recentFeed.fill(MistakeFeedEntry{});
    m_feedWriteIdx = 0;
    m_feedCount = 0;

    if (m_running.load(std::memory_order_acquire)) {
        QueueSlot item{};
        item.kind = QueueItemKind::WorldChanged;
        item.tsMs = GetTickCount64();
        std::snprintf(item.eventDetail, sizeof(item.eventDetail), "World/Map changed");
        PushQueue(item);
    }
}

void DrivingDebugger::ExportMapContext(const WorldMapBounds& bounds, const RoadGraph& graph) {
    if (m_sessionDir.empty()) return;
    if (bounds.valid) {
        char mpath[512];
        std::snprintf(mpath, sizeof(mpath), "%s\\map_meta.json", m_sessionDir.c_str());
        if (FILE* mf = std::fopen(mpath, "wb")) {
            std::fprintf(mf,
                         "{\"mapId\":\"%s\",\"worldMin\":[%.2f,%.2f],\"worldMax\":[%.2f,%.2f]}\n",
                         bounds.mapId, bounds.minX, bounds.minY, bounds.maxX, bounds.maxY);
            std::fclose(mf);
        }
        char ev[160];
        std::snprintf(ev, sizeof(ev), "map=%s min=[%.0f,%.0f] max=[%.0f,%.0f]",
                      bounds.mapId, bounds.minX, bounds.minY, bounds.maxX, bounds.maxY);
        LogEvent("MAP_BOUNDS", ev);
    }

    if (graph.IsLoaded() && graph.NodeCount() >= 1000) {
        char rpath[512];
        std::snprintf(rpath, sizeof(rpath), "%s\\road_overlay.json", m_sessionDir.c_str());
        if (FILE* rf = std::fopen(rpath, "wb")) {
            std::fprintf(rf, "{\"edges\":[");
            bool first = true;
            const int n = graph.NodeCount();
            for (int32_t i = 0; i < n; ++i) {
                uint16_t eCnt = 0;
                const CompactEdge* edges = graph.ForwardEdges(i, eCnt);
                if (!edges || eCnt == 0) continue;
                const auto& a = graph.Node(i);
                bool aPaved = graph.IsNodePaved(i);
                for (uint16_t ei = 0; ei < eCnt; ++ei) {
                    int32_t j = edges[ei].toNode;
                    if (j <= i) continue; // emit undirected unique edges to keep file compact
                    const auto& b = graph.Node(j);
                    std::fprintf(rf, "%s[%.0f,%.0f,%.0f,%.0f,%d]",
                                 first ? "" : ",", a.x, a.y, b.x, b.y, aPaved ? 1 : 0);
                    first = false;
                }
            }
            std::fprintf(rf, "]}\n");
            std::fclose(rf);
        }
    }
}

void DrivingDebugger::DrainPendingCommands() {
    uint32_t mask = m_cmdMask.DrainAll();
    if (mask == 0u) return;
    if (!UEBridge::Get().IsPlayableWorld(RoadGraph::Get().NodeCount())) return;

    for (int idx = PendingCommandMask::PopNextIndex(mask);
         idx >= 0;
         idx = PendingCommandMask::PopNextIndex(mask)) {
        switch (idx) {
            case 0: {
                bool next = !m_overlayEnabled.load(std::memory_order_relaxed);
                m_overlayEnabled.store(next, std::memory_order_relaxed);
                MT_LOG("DrivingDebugger [F7]: 3D overlay=%d", (int)next);
                break;
            }
            case 1:
                CycleLockedCop(-1);
                break;
            case 2:
                CycleLockedCop(+1);
                break;
            case 3: {
                bool next = !m_autoLockOnMistake.load(std::memory_order_relaxed);
                m_autoLockOnMistake.store(next, std::memory_order_relaxed);
                if (m_feedCount > 0) {
                    int latestIdx = (m_feedWriteIdx + 4) % 5;
                    uint32_t cid = m_recentFeed[(size_t)latestIdx].copId;
                    for (const auto& c : m_liveCops) {
                        if (c.veh && c.copId == cid) {
                            m_lockedVeh.store(c.veh, std::memory_order_relaxed);
                            m_lockedCopId.store(c.copId, std::memory_order_relaxed);
                            break;
                        }
                    }
                }
                MT_LOG("DrivingDebugger [\\]: autoLockOnMistake=%d", (int)next);
                break;
            }
        }
    }
}

void DrivingDebugger::RenderOverlay(uintptr_t hud, float viewW, float viewH) {
    if (!m_overlayEnabled.load(std::memory_order_relaxed) || !hud ||
        !UEBridge::Get().IsPlayableWorld(RoadGraph::Get().NodeCount())) {
        return;
    }

    uint64_t nowMs = GetTickCount64();
    const CopLiveSlot* locked = nullptr;
    uintptr_t lockedVeh = m_lockedVeh.load(std::memory_order_relaxed);
    for (const auto& c : m_liveCops) {
        if (c.veh && c.veh == lockedVeh && (nowMs - c.lastSeenMs) <= 4000ULL) {
            locked = &c;
            break;
        }
    }
    if (!locked) {
        float bestDist = 1e9f;
        for (const auto& c : m_liveCops) {
            if (c.veh && (nowMs - c.lastSeenMs) <= 4000ULL &&
                c.latestFrame.distToPlayerCm < bestDist) {
                bestDist = c.latestFrame.distToPlayerCm;
                locked = &c;
            }
        }
        if (locked) {
            m_lockedVeh.store(locked->veh, std::memory_order_relaxed);
            m_lockedCopId.store(locked->copId, std::memory_order_relaxed);
        }
    }

    auto& bridge = UEBridge::Get();
    const FLinearColor kBg       { 0.02f, 0.02f, 0.04f, 0.92f };
    const FLinearColor kHdrBg    { 0.14f, 0.06f, 0.24f, 0.96f };
    const FLinearColor kWhite    { 1.00f, 1.00f, 1.00f, 1.00f };
    const FLinearColor kCyan     { 0.15f, 0.92f, 1.00f, 1.00f };
    const FLinearColor kYellow   { 1.00f, 0.90f, 0.15f, 1.00f };
    const FLinearColor kGreen    { 0.22f, 1.00f, 0.42f, 1.00f };
    const FLinearColor kAmber    { 1.00f, 0.72f, 0.16f, 1.00f };
    const FLinearColor kRed      { 1.00f, 0.22f, 0.22f, 1.00f };
    const FLinearColor kMagenta  { 1.00f, 0.25f, 0.90f, 1.00f };
    const FLinearColor kMuted    { 0.72f, 0.78f, 0.86f, 1.00f };

    // 1. 3D World-to-Screen Projection Vectors for Locked Cop
    if (locked) {
        const auto& f = locked->latestFrame;
        auto onScreen = [&](float x, float y) -> bool {
            return x >= -100.0f && x <= viewW + 100.0f && y >= -100.0f && y <= viewH + 100.0f;
        };

        float copX = 0.0f, copY = 0.0f;
        bool copVis = bridge.ProjectWorldToScreen(hud, Vec3{ f.pos.x, f.pos.y, f.pos.z + 60.0f }, copX, copY) &&
                      onScreen(copX, copY);

        // Cyan A* path polyline
        if (f.pathPtsCount >= 2) {
            for (int i = 0; i + 1 < f.pathPtsCount; ++i) {
                float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
                if (bridge.ProjectWorldToScreen(hud, Vec3{ f.pathPts[(size_t)i].x, f.pathPts[(size_t)i].y, f.pathPts[(size_t)i].z + 45.0f }, x1, y1) &&
                    bridge.ProjectWorldToScreen(hud, Vec3{ f.pathPts[(size_t)(i + 1)].x, f.pathPts[(size_t)(i + 1)].y, f.pathPts[(size_t)(i + 1)].z + 45.0f }, x2, y2) &&
                    onScreen(x1, y1) && onScreen(x2, y2)) {
                    bridge.DrawHudLine(hud, x1, y1, x2, y2, kCyan, 2.5f);
                }
            }
        }

        // Yellow aim-point vector
        float aimX = 0.0f, aimY = 0.0f;
        if (copVis &&
            bridge.ProjectWorldToScreen(hud, Vec3{ f.steer.aimPoint.x, f.steer.aimPoint.y, f.steer.aimPoint.z + 45.0f }, aimX, aimY) &&
            onScreen(aimX, aimY)) {
            bridge.DrawHudLine(hud, copX, copY, aimX, aimY, kYellow, 2.2f);
            bridge.DrawHudRect(hud, kYellow, aimX - 4.0f, aimY - 4.0f, 8.0f, 8.0f);
        }

        // Green left/right corridor boundary markers
        float rad = f.yawDeg * (3.14159265358979323846f / 180.0f);
        float fx = std::cos(rad), fy = std::sin(rad);
        float rx = -fy, ry = fx;

        auto drawCorridorTick = [&](float latCm) {
            Vec3 p0{ f.pos.x + rx * latCm - fx * 300.0f, f.pos.y + ry * latCm - fy * 300.0f, f.pos.z + 35.0f };
            Vec3 p1{ f.pos.x + rx * latCm + fx * 600.0f, f.pos.y + ry * latCm + fy * 600.0f, f.pos.z + 35.0f };
            float sx0 = 0.0f, sy0 = 0.0f, sx1 = 0.0f, sy1 = 0.0f;
            if (bridge.ProjectWorldToScreen(hud, p0, sx0, sy0) &&
                bridge.ProjectWorldToScreen(hud, p1, sx1, sy1) &&
                onScreen(sx0, sy0) && onScreen(sx1, sy1)) {
                bridge.DrawHudLine(hud, sx0, sy0, sx1, sy1, kGreen, 2.5f);
            }
        };
        drawCorridorTick(f.steer.corridorMinLeftCm);
        drawCorridorTick(f.steer.corridorMaxRightCm);

        // Color-coded 5 whisker rays
        static constexpr float kWhiskerAnglesDeg[5] = { 0.0f, -16.0f, +16.0f, -36.0f, +36.0f };
        Vec3 wOrig{ f.pos.x + fx * 225.0f, f.pos.y + fy * 225.0f, f.pos.z + 72.0f };
        float ox = 0.0f, oy = 0.0f;
        if (bridge.ProjectWorldToScreen(hud, wOrig, ox, oy) && onScreen(ox, oy)) {
            for (int wi = 0; wi < 5; ++wi) {
                float dist = f.whiskerDist[(size_t)wi];
                float maxLen = (wi >= 3) ? 900.0f : 1800.0f;
                float drawLen = (dist < maxLen) ? dist : maxLen;
                float wRad = kWhiskerAnglesDeg[wi] * (3.14159265358979323846f / 180.0f);
                float ca = std::cos(wRad), sa = std::sin(wRad);
                float wx = fx * ca + rx * sa;
                float wy = fy * ca + ry * sa;
                Vec3 wEnd{ wOrig.x + wx * drawLen, wOrig.y + wy * drawLen, wOrig.z };
                float ex = 0.0f, ey = 0.0f;
                if (bridge.ProjectWorldToScreen(hud, wEnd, ex, ey) && onScreen(ex, ey)) {
                    FLinearColor col = (dist < 700.0f) ? kRed : ((dist < 1500.0f) ? kAmber : kGreen);
                    bridge.DrawHudLine(hud, ox, oy, ex, ey, col, 1.8f);
                }
            }
        }

        // Magenta civilian TTC threat line
        if (f.hasNearestCiv && f.nearestCivDistCm < 8000.0f && copVis) {
            float cx = 0.0f, cy = 0.0f;
            if (bridge.ProjectWorldToScreen(hud, Vec3{ f.nearestCivPos.x, f.nearestCivPos.y, f.nearestCivPos.z + 70.0f }, cx, cy) &&
                onScreen(cx, cy)) {
                bridge.DrawHudLine(hud, copX, copY, cx, cy, kMagenta, 2.5f);
                wchar_t ttcBuf[48];
                std::swprintf(ttcBuf, 48, L"CIV TTC=%.2fs D=%.0fm", f.nearestCivTTCSec, f.nearestCivDistCm * 0.01f);
                bridge.DrawHudText(hud, ttcBuf, kMagenta, cx + 6.0f, cy - 10.0f, 0.90f, 0);
            }
        }

        if (copVis) {
            wchar_t tag[64];
            std::swprintf(tag, 64, L"COP#%u [%S] %.0fkph", f.copId, PoliceDriveModeName(f.mode), f.speedKph);
            bridge.DrawHudText(hud, tag, kYellow, copX - 45.0f, copY - 22.0f, 0.92f, 0);
        }
    }

    // 2. Right-Side Deep Inspector Panel
    const float pw = 420.0f;
    const float px = (std::max)(18.0f, viewW - pw - 18.0f);
    const float py = 18.0f;
    const float hdrH = 28.0f;
    const float lineH = 19.0f;
    const int numLines = 15;
    const float ph = hdrH + 12.0f + numLines * lineH + 8.0f;
    (void)viewH;

    bridge.DrawHudRect(hud, kBg, px, py, pw, ph);
    bridge.DrawHudRect(hud, kHdrBg, px, py, pw, hdrH);
    bridge.DrawHudRect(hud, kMagenta, px, py, 4.0f, ph);

    wchar_t hdr[128];
    std::swprintf(hdr, 128, L"DRIVING DEBUGGER (F7 | [/] Cop | \\ Auto:%s)",
                  m_autoLockOnMistake.load(std::memory_order_relaxed) ? L"ON" : L"OFF");
    bridge.DrawHudText(hud, hdr, kWhite, px + 12.0f, py + 5.0f, 0.95f, 0);

    float y = py + hdrH + 8.0f;
    const float tx = px + 12.0f;
    wchar_t line[180];

    if (locked) {
        const auto& f = locked->latestFrame;
        std::swprintf(line, 180, L"Cop #%u (%S) | %S | %.0fkph | Rd=%d | Mask=0x%X",
                      f.copId, f.vehClass, PoliceDriveModeName(f.mode), f.speedKph,
                      (int)f.onRoad, f.activeMistakeMask);
        bridge.DrawHudText(hud, line, f.activeMistakeMask ? kRed : kYellow, tx, y, 0.88f, 0);
        y += lineH;

        std::swprintf(line, 180, L"Steer PP=%+.2f StH=%+.2f StC=%+.2f YD=%+.2f CS=%+.2f",
                      f.steer.ppAngle, f.steer.stanleyHeadingErr, f.steer.stanleyCteTerm,
                      f.steer.yawDampTerm, f.steer.counterSteerTerm);
        bridge.DrawHudText(hud, line, kCyan, tx, y, 0.85f, 0);
        y += lineH;

        std::swprintf(line, 180, L"Biases Whisk=%.0f Traf=%.0f Ovt=%.0f Corr=[%.0f,%.0f]",
                      f.steer.whiskerBiasCm, f.steer.trafficBiasCm, f.steer.overtakeBiasCm,
                      f.steer.corridorMinLeftCm, f.steer.corridorMaxRightCm);
        bridge.DrawHudText(hud, line, kWhite, tx, y, 0.85f, 0);
        y += lineH;

        std::swprintf(line, 180, L"SteerOut Raw=%+.2f Clamp=%+.2f Rate=%+.2f Final=%+.2f",
                      f.steer.rawSteer, f.steer.clampedSteer, f.steer.rateLimitedSteer, f.steer.finalSteer);
        bridge.DrawHudText(hud, line, kGreen, tx, y, 0.85f, 0);
        y += lineH;

        std::swprintf(line, 180, L"SpeedReq=%.0f Rd=%.0f Look=%.0f Junc=%.0f Slip=%.0f",
                      f.limiter.requestedTargetKph, f.limiter.roadLimitCapKph,
                      f.limiter.lookaheadBrakeCapKph, f.limiter.junctionCapKph, f.limiter.slipCapKph);
        bridge.DrawHudText(hud, line, kWhite, tx, y, 0.85f, 0);
        y += lineH;

        std::swprintf(line, 180, L"TrafTTC=%.0f Whisk=%.0f WIN=%S",
                      f.limiter.trafficTTCCapKph, f.limiter.whiskerCapKph, f.limiter.winningLimiter);
        bridge.DrawHudText(hud, line, kAmber, tx, y, 0.86f, 0);
        y += lineH;

        std::swprintf(line, 180, L"Ctrl T=%.2f B=%.2f HB=%.2f Cl=%.2f | Curv=%.3f(%+.3f)",
                      f.limiter.throttle, f.limiter.brake, f.limiter.handBrake, f.limiter.clutch,
                      f.upcomingCurvature, f.signedCurvature);
        bridge.DrawHudText(hud, line, kWhite, tx, y, 0.85f, 0);
        y += lineH;

        std::swprintf(line, 180, L"Forces DFz=%.0f Offz=%.0f Rub=%.0f | CivD=%.0f TTC=%.1f",
                      f.limiter.downforceZ, f.limiter.offroadAssistZ, f.limiter.rubberbandAccel,
                      f.nearestCivDistCm, f.nearestCivTTCSec);
        bridge.DrawHudText(hud, line, kMuted, tx, y, 0.84f, 0);
        y += lineH;
    } else {
        bridge.DrawHudText(hud, L"Waiting for active Police AI telemetry...", kMuted, tx, y, 0.88f, 0);
        y += lineH * 8.0f;
    }

    std::swprintf(line, 180, L"--- Last 5 Mistakes (Total=%llu Dropped=%llu) ---",
                  (unsigned long long)m_totalMistakes.load(std::memory_order_relaxed),
                  (unsigned long long)m_dropped.load(std::memory_order_relaxed));
    bridge.DrawHudText(hud, line, kMagenta, tx, y, 0.85f, 0);
    y += lineH;

    for (int i = 0; i < 5; ++i) {
        if (i < m_feedCount) {
            int pos = (m_feedWriteIdx - 1 - i + 5) % 5;
            const auto& fe = m_recentFeed[(size_t)pos];
            float ageSec = (nowMs >= fe.tsMs) ? ((float)(nowMs - fe.tsMs) * 0.001f) : 0.0f;
            std::swprintf(line, 180, L"[%.1fs] Cop#%u %S (%S)",
                          ageSec, fe.copId, MistakeTypeName(fe.type), fe.info);
            bridge.DrawHudText(hud, line, (ageSec < 5.0f) ? kRed : kAmber, tx, y, 0.83f, 0);
        } else {
            bridge.DrawHudText(hud, L"--", kMuted, tx, y, 0.83f, 0);
        }
        y += lineH;
    }
}

} // namespace ai

#endif // AI_DEV_STRESS_TESTER && !AI_UNIT_TEST_BUILD
