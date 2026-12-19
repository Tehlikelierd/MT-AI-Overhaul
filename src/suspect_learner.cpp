#include "suspect_learner.h"
#ifndef AI_UNIT_TEST_BUILD
#include "../include/mt_plugin.hpp"
#endif
#include <windows.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace ai {

static float Clamp01(float v) { return (v < 0.0f) ? 0.0f : ((v > 1.0f) ? 1.0f : v); }

SuspectLearner& SuspectLearner::Get() {
    static SuspectLearner instance;
    return instance;
}

void SuspectLearner::ClearTrail() {
    for (auto& t : m_trail) t.valid = false;
    m_trailHead = 0;
    m_trailCount = 0;
    m_hasLastSample = false;
}

void SuspectLearner::ResetAllLearning() {
    m_profile = SuspectProfile{};
    ClearTrail();
    for (auto& h : m_hotspots) h = HotspotEntry{};
    m_hotspotCount = 0;
    m_lastHotspotNode = -1;
}

void SuspectLearner::OnPursuitOutcome(bool busted) {
    ++m_profile.pursuitsTotal;
    if (busted) ++m_profile.bustsTotal;
    else ++m_profile.evasionsTotal;
}

void SuspectLearner::TouchHotspot(int32_t nodeIdx, float speedCmS) {
    if (nodeIdx < 0 || nodeIdx == m_lastHotspotNode) return;
    m_lastHotspotNode = nodeIdx;

    for (int i = 0; i < m_hotspotCount; ++i) {
        if (m_hotspots[(size_t)i].nodeIdx == nodeIdx) {
            ++m_hotspots[(size_t)i].visits;
            m_hotspots[(size_t)i].safeSpeedCmS = 0.75f * m_hotspots[(size_t)i].safeSpeedCmS + 0.25f * speedCmS;
            return;
        }
    }

    if (m_hotspotCount < (int)kHotspotCapacity) {
        m_hotspots[(size_t)m_hotspotCount++] = HotspotEntry{ nodeIdx, 1, (std::max)(speedCmS, 900.0f) };
        return;
    }

    // Evict lowest-visit slot
    int minIdx = 0;
    uint32_t minVis = m_hotspots[0].visits;
    for (int i = 1; i < (int)kHotspotCapacity; ++i) {
        if (m_hotspots[(size_t)i].visits < minVis) {
            minVis = m_hotspots[(size_t)i].visits;
            minIdx = i;
        }
    }
    m_hotspots[(size_t)minIdx] = HotspotEntry{ nodeIdx, 1, (std::max)(speedCmS, 900.0f) };
}

void SuspectLearner::RecordPlayerSample(Vec3 pos, float fwdX, float fwdY, float speedCmS,
                                        bool onRoad, bool oncoming, float yawDeltaDeg,
                                        int32_t nearestRoadNode, float dt) {
    dt = (std::max)(0.005f, (std::min)(0.25f, dt));

    // Dual-timescale EMAs: Live adapts quickly (~12 s), Career adapts slowly (~120 s)
    const float aLive = Clamp01(dt / 12.0f);
    const float aCareer = Clamp01(dt / 120.0f);

    float offObs = onRoad ? 0.0f : 1.0f;
    float oncObs = oncoming ? 1.0f : 0.0f;
    float jukeObs = (std::fabs(yawDeltaDeg) / (std::max)(dt, 0.02f) > 55.0f && speedCmS > 400.0f) ? 1.0f : 0.0f;
    float spdKph = speedCmS * 0.036f;

    m_profile.liveOffroad   += aLive * (offObs - m_profile.liveOffroad);
    m_profile.liveOncoming  += aLive * (oncObs - m_profile.liveOncoming);
    m_profile.liveJuke      += aLive * (jukeObs - m_profile.liveJuke);
    if (spdKph > 15.0f) {
        m_profile.liveAvgSpeedKph += aLive * (spdKph - m_profile.liveAvgSpeedKph);
    }

    m_profile.careerOffroad   += aCareer * (offObs - m_profile.careerOffroad);
    m_profile.careerOncoming  += aCareer * (oncObs - m_profile.careerOncoming);
    m_profile.careerJuke      += aCareer * (jukeObs - m_profile.careerJuke);
    if (spdKph > 15.0f) {
        m_profile.careerAvgSpeedKph += aCareer * (spdKph - m_profile.careerAvgSpeedKph);
    }

    // Push into 128-sample racing-line trail ring buffer every >= 4 m of travel
    bool push = !m_hasLastSample;
    if (m_hasLastSample) {
        float dx = pos.x - m_lastSamplePos.x;
        float dy = pos.y - m_lastSamplePos.y;
        float d2 = dx * dx + dy * dy;
        if (d2 >= 400.0f * 400.0f) {
            // Reset trail cleanly if player teleported > 120 m in one tick
            if (d2 > 12000.0f * 12000.0f) ClearTrail();
            push = true;
        }
    }

    if (push) {
        m_trail[(size_t)m_trailHead] = TrailSample{ pos, fwdX, fwdY, speedCmS, onRoad, true };
        m_trailHead = (m_trailHead + 1) % (int)kTrailCapacity;
        if (m_trailCount < (int)kTrailCapacity) ++m_trailCount;
        m_lastSamplePos = pos;
        m_hasLastSample = true;

        if (nearestRoadNode >= 0 && speedCmS > 400.0f) {
            TouchHotspot(nearestRoadNode, speedCmS);
        }
    }
}

bool SuspectLearner::FindTrailLookahead(Vec3 copPos, float copFwdX, float copFwdY, float lookaheadCm,
                                        Vec3& outAim, float& outTrailSpeedCmS,
                                        float& outTanX, float& outTanY,
                                        bool onRoadOnly, const RoadGraph* graph) const {
    if (m_trailCount < 3) return false;

    auto isSampleAllowed = [&](const TrailSample& s) -> bool {
        if (!s.valid) return false;
        if (!onRoadOnly) return true;
        if (!s.onRoad) return false;
        if (graph && graph->IsLoaded()) {
            if (!graph->IsOnRoadDeck(s.pos, 1400.0f, 320.0f, true, 420.0f)) return false;
        }
        return true;
    };

    // Find closest breadcrumb sample to copPos (within 30 m XY and 4.5 m Z so overpasses stay separated)
    int bestAge = -1; // 0 = newest, m_trailCount-1 = oldest
    float bestD2 = 3000.0f * 3000.0f;

    for (int age = 0; age < m_trailCount; ++age) {
        int idx = (m_trailHead - 1 - age + (int)kTrailCapacity) % (int)kTrailCapacity;
        const auto& s = m_trail[(size_t)idx];
        if (!isSampleAllowed(s)) continue;
        if (std::fabs(s.pos.z - copPos.z) > 450.0f) continue;
        float dx = s.pos.x - copPos.x;
        float dy = s.pos.y - copPos.y;
        float d2 = dx * dx + dy * dy;
        if (d2 < bestD2) {
            // Ensure trail flows forward relative to cop (prevents 90-deg junction corner-cutting)
            float align = s.fwdX * copFwdX + s.fwdY * copFwdY;
            if (align > 0.35f) {
                bestD2 = d2;
                bestAge = age;
            }
        }
    }

    if (bestAge < 0) return false;

    // Walk forward along the trail (toward age == 0 = player) by lookaheadCm
    float acc = 0.0f;
    int curAge = bestAge;
    while (curAge > 0 && acc < lookaheadCm) {
        int iA = (m_trailHead - 1 - curAge + (int)kTrailCapacity) % (int)kTrailCapacity;
        int iB = (m_trailHead - 1 - (curAge - 1) + (int)kTrailCapacity) % (int)kTrailCapacity;
        if (onRoadOnly && !isSampleAllowed(m_trail[(size_t)iB])) {
            break; // Stop walking before any offroad sample
        }
        float dx = m_trail[(size_t)iB].pos.x - m_trail[(size_t)iA].pos.x;
        float dy = m_trail[(size_t)iB].pos.y - m_trail[(size_t)iA].pos.y;
        acc += std::sqrt(dx * dx + dy * dy);
        --curAge;
    }

    int targetIdx = (m_trailHead - 1 - curAge + (int)kTrailCapacity) % (int)kTrailCapacity;
    const auto& ts = m_trail[(size_t)targetIdx];
    if (!isSampleAllowed(ts)) return false;

    if (onRoadOnly && graph && graph->IsLoaded()) {
        float cdx = ts.pos.x - copPos.x;
        float cdy = ts.pos.y - copPos.y;
        if (cdx * cdx + cdy * cdy > 1200.0f * 1200.0f) {
            Vec3 mid{
                0.5f * (copPos.x + ts.pos.x),
                0.5f * (copPos.y + ts.pos.y),
                0.5f * (copPos.z + ts.pos.z)
            };
            if (!graph->IsOnRoadDeck(mid, 1400.0f, 350.0f, true, 450.0f)) {
                return false;
            }
        }
    }

    outAim = ts.pos;
    outTrailSpeedCmS = ts.speedCmS;
    outTanX = ts.fwdX;
    outTanY = ts.fwdY;
    return true;
}

int SuspectLearner::ExtractTrailAheadPoints(Vec3 copPos, float copFwdX, float copFwdY, float maxDistCm,
                                            Vec3* outPts, int maxPts,
                                            bool onRoadOnly, const RoadGraph* graph) const {
    if (m_trailCount < 3 || !outPts || maxPts < 3) return 0;

    auto isSampleAllowed = [&](const TrailSample& s) -> bool {
        if (!s.valid) return false;
        if (!onRoadOnly) return true;
        if (!s.onRoad) return false;
        if (graph && graph->IsLoaded()) {
            if (!graph->IsOnRoadDeck(s.pos, 1400.0f, 320.0f, true, 420.0f)) return false;
        }
        return true;
    };

    int bestAge = -1;
    float bestD2 = 3000.0f * 3000.0f;
    for (int age = 0; age < m_trailCount; ++age) {
        int idx = (m_trailHead - 1 - age + (int)kTrailCapacity) % (int)kTrailCapacity;
        const auto& s = m_trail[(size_t)idx];
        if (!isSampleAllowed(s)) continue;
        if (std::fabs(s.pos.z - copPos.z) > 450.0f) continue;
        float dx = s.pos.x - copPos.x;
        float dy = s.pos.y - copPos.y;
        float d2 = dx * dx + dy * dy;
        if (d2 < bestD2 && (s.fwdX * copFwdX + s.fwdY * copFwdY) > 0.35f) {
            bestD2 = d2;
            bestAge = age;
        }
    }
    if (bestAge < 0) return 0;

    int written = 0;
    float acc = 0.0f;
    Vec3 prev = copPos;
    for (int age = bestAge; age >= 0 && written < maxPts && acc <= maxDistCm; --age) {
        int idx = (m_trailHead - 1 - age + (int)kTrailCapacity) % (int)kTrailCapacity;
        const auto& s = m_trail[(size_t)idx];
        if (!s.valid) continue;
        if (onRoadOnly && !isSampleAllowed(s)) break;
        float dx = s.pos.x - prev.x;
        float dy = s.pos.y - prev.y;
        acc += std::sqrt(dx * dx + dy * dy);
        outPts[written++] = s.pos;
        prev = s.pos;
    }
    return written;
}

int32_t SuspectLearner::FindAheadHotspot(const RoadGraph& g, Vec3 playerPos,
                                         float playerFwdX, float playerFwdY,
                                         float minDistCm, float maxDistCm) const {
    if (!g.IsLoaded() || m_hotspotCount == 0) return -1;
    int32_t bestNode = -1;
    float bestScore = -1.0f;

    for (int i = 0; i < m_hotspotCount; ++i) {
        const auto& h = m_hotspots[(size_t)i];
        if (h.nodeIdx < 0 || h.nodeIdx >= g.NodeCount() || h.visits < 2) continue;
        const auto& n = g.Node(h.nodeIdx);
        float dx = n.x - playerPos.x;
        float dy = n.y - playerPos.y;
        float dist = std::sqrt(dx * dx + dy * dy);
        if (dist < minDistCm || dist > maxDistCm) continue;
        float dot = (dx * playerFwdX + dy * playerFwdY) / dist;
        if (dot < 0.45f) continue; // must lie ahead of suspect's travel cone
        float score = (float)h.visits * dot * (1.0f - (dist - minDistCm) / (maxDistCm - minDistCm + 1.0f));
        if (score > bestScore) {
            bestScore = score;
            bestNode = h.nodeIdx;
        }
    }
    return bestNode;
}

std::string SuspectLearner::SerializeJson() const {
    char buf[1024];
    std::snprintf(buf, sizeof(buf),
        "{\n"
        "  \"version\": 1,\n"
        "  \"careerOffroad\": %.4f,\n"
        "  \"careerOncoming\": %.4f,\n"
        "  \"careerJuke\": %.4f,\n"
        "  \"careerAvgSpeedKph\": %.2f,\n"
        "  \"pursuitsTotal\": %u,\n"
        "  \"bustsTotal\": %u,\n"
        "  \"evasionsTotal\": %u,\n"
        "  \"hotspots\": [",
        m_profile.careerOffroad, m_profile.careerOncoming, m_profile.careerJuke,
        m_profile.careerAvgSpeedKph, m_profile.pursuitsTotal, m_profile.bustsTotal, m_profile.evasionsTotal);

    std::string out(buf);
    int written = 0;
    for (int i = 0; i < m_hotspotCount && written < 64; ++i) {
        const auto& h = m_hotspots[(size_t)i];
        if (h.nodeIdx < 0 || h.visits < 2) continue;
        char hb[96];
        std::snprintf(hb, sizeof(hb), "%s{\"n\":%d,\"v\":%u,\"s\":%.0f}",
                      written ? "," : "", h.nodeIdx, h.visits, h.safeSpeedCmS);
        out += hb;
        ++written;
    }
    out += "]\n}\n";
    return out;
}

static bool ExtractJsonNumber(const std::string& json, const char* key, double& outVal) {
    std::string pat = std::string("\"") + key + "\"";
    size_t pos = json.find(pat);
    if (pos == std::string::npos) return false;
    pos = json.find(':', pos + pat.size());
    if (pos == std::string::npos) return false;
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) ++pos;
    char* end = nullptr;
    double v = std::strtod(json.c_str() + pos, &end);
    if (!end || end == json.c_str() + pos) return false;
    outVal = v;
    return true;
}

bool SuspectLearner::DeserializeJson(const std::string& json) {
    if (json.find("\"version\"") == std::string::npos) return false;
    double v = 0.0;
    if (ExtractJsonNumber(json, "careerOffroad", v)) m_profile.careerOffroad = Clamp01((float)v);
    if (ExtractJsonNumber(json, "careerOncoming", v)) m_profile.careerOncoming = Clamp01((float)v);
    if (ExtractJsonNumber(json, "careerJuke", v)) m_profile.careerJuke = Clamp01((float)v);
    if (ExtractJsonNumber(json, "careerAvgSpeedKph", v)) m_profile.careerAvgSpeedKph = (float)(std::max)(20.0, (std::min)(300.0, v));
    if (ExtractJsonNumber(json, "pursuitsTotal", v)) m_profile.pursuitsTotal = (uint32_t)(std::max)(0.0, v);
    if (ExtractJsonNumber(json, "bustsTotal", v)) m_profile.bustsTotal = (uint32_t)(std::max)(0.0, v);
    if (ExtractJsonNumber(json, "evasionsTotal", v)) m_profile.evasionsTotal = (uint32_t)(std::max)(0.0, v);

    // Seed live EMAs softly from career so fresh sessions start informed
    m_profile.liveOffroad = m_profile.careerOffroad;
    m_profile.liveOncoming = m_profile.careerOncoming;
    m_profile.liveJuke = m_profile.careerJuke;
    m_profile.liveAvgSpeedKph = m_profile.careerAvgSpeedKph;

    // Parse hotspots array if present
    m_hotspotCount = 0;
    size_t hpos = json.find("\"hotspots\"");
    if (hpos != std::string::npos) {
        size_t p = json.find('[', hpos);
        size_t endArr = json.find(']', p);
        while (p != std::string::npos && endArr != std::string::npos && p < endArr &&
               m_hotspotCount < (int)kHotspotCapacity) {
            size_t objStart = json.find('{', p);
            if (objStart == std::string::npos || objStart >= endArr) break;
            size_t objEnd = json.find('}', objStart);
            if (objEnd == std::string::npos || objEnd > endArr) break;
            std::string slice = json.substr(objStart, objEnd - objStart + 1);
            double nVal = -1, vVal = 0, sVal = 2000;
            if (ExtractJsonNumber(slice, "n", nVal) && ExtractJsonNumber(slice, "v", vVal)) {
                ExtractJsonNumber(slice, "s", sVal);
                m_hotspots[(size_t)m_hotspotCount++] = HotspotEntry{
                    (int32_t)nVal, (uint32_t)(std::max)(1.0, vVal), (float)(std::max)(500.0, sVal)
                };
            }
            p = objEnd + 1;
        }
    }
    return true;
}

bool SuspectLearner::SaveAtomic(const std::wstring& path) const {
    std::wstring tmpPath = path + L".tmp";
    std::string data = SerializeJson();

    HANDLE h = CreateFileW(tmpPath.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) return false;

    DWORD written = 0;
    BOOL ok = WriteFile(h, data.data(), (DWORD)data.size(), &written, nullptr);
    FlushFileBuffers(h);
    CloseHandle(h);
    if (!ok || written != data.size()) {
        DeleteFileW(tmpPath.c_str());
        return false;
    }

    return MoveFileExW(tmpPath.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) != 0;
}

bool SuspectLearner::LoadFromFile(const std::wstring& path) {
    HANDLE h = CreateFileW(path.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) return false;

    LARGE_INTEGER sz{};
    if (!GetFileSizeEx(h, &sz) || sz.QuadPart <= 0 || sz.QuadPart > 1024 * 1024) {
        CloseHandle(h);
        return false;
    }
    std::string content((size_t)sz.QuadPart, '\0');
    DWORD rdBytes = 0;
    BOOL ok = ReadFile(h, content.data(), (DWORD)content.size(), &rdBytes, nullptr);
    CloseHandle(h);
    if (!ok || rdBytes == 0) return false;
    content.resize(rdBytes);
    return DeserializeJson(content);
}

} // namespace ai
