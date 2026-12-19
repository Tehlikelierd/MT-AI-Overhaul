#pragma once
#include "road_graph.h"
#include <array>
#include <cstdint>
#include <string>

namespace ai {

struct TrailSample {
    Vec3 pos{};
    float fwdX = 1.0f, fwdY = 0.0f;
    float speedCmS = 0.0f;
    bool onRoad = true;
    bool valid = false;
};

struct HotspotEntry {
    int32_t nodeIdx = -1;
    uint32_t visits = 0;
    float safeSpeedCmS = 2200.0f;
};

struct SuspectProfile {
    // Live session EMAs (fast adaptation)
    float liveOffroad = 0.0f;
    float liveOncoming = 0.0f;
    float liveJuke = 0.0f;
    float liveAvgSpeedKph = 80.0f;

    // Cross-session Career EMAs (persisted atomically to ai_overhaul_profile.json)
    float careerOffroad = 0.0f;
    float careerOncoming = 0.0f;
    float careerJuke = 0.0f;
    float careerAvgSpeedKph = 80.0f;

    uint32_t pursuitsTotal = 0;
    uint32_t bustsTotal = 0;
    uint32_t evasionsTotal = 0;

    // Blended effective scores (65% Live + 35% Career)
    float EffOffroad() const { return 0.65f * liveOffroad + 0.35f * careerOffroad; }
    float EffOncoming() const { return 0.65f * liveOncoming + 0.35f * careerOncoming; }
    float EffJuke() const { return 0.65f * liveJuke + 0.35f * careerJuke; }
    float EffAvgSpeedKph() const { return 0.65f * liveAvgSpeedKph + 0.35f * careerAvgSpeedKph; }
};

class SuspectLearner {
public:
    static constexpr size_t kTrailCapacity = 192; // 192 x 4m = ~768m continuous breadcrumb memory
    static constexpr size_t kHotspotCapacity = 128;

    static SuspectLearner& Get();

    // Records live player movement sample (updates trail ring buffer, hotspots, and dual EMAs).
    void RecordPlayerSample(Vec3 pos, float fwdX, float fwdY, float speedCmS,
                            bool onRoad, bool oncoming, float yawDeltaDeg,
                            int32_t nearestRoadNode, float dt);

    // Dual-source apex cutting: finds a forward point along the player's recent racing-line trail
    // relative to a chasing cop's position so LeadTailPIT mirrors the exact driving line!
    bool FindTrailLookahead(Vec3 copPos, float copFwdX, float copFwdY, float lookaheadCm,
                            Vec3& outAim, float& outTrailSpeedCmS,
                            float& outTanX, float& outTanY,
                            bool onRoadOnly = false, const RoadGraph* graph = nullptr) const;

    // Extracts up to maxPts consecutive trail points ahead of copPos (up to maxDistCm)
    // for physics look-ahead corner braking along the player's racing line.
    int ExtractTrailAheadPoints(Vec3 copPos, float copFwdX, float copFwdY, float maxDistCm,
                                Vec3* outPts, int maxPts,
                                bool onRoadOnly = false, const RoadGraph* graph = nullptr) const;

    // Finds a learned frequent hotspot node ahead of the suspect for Interceptor ambushes.
    int32_t FindAheadHotspot(const RoadGraph& g, Vec3 playerPos, float playerFwdX, float playerFwdY,
                             float minDistCm = 8000.0f, float maxDistCm = 32000.0f) const;

    void ClearTrail();
    void ResetAllLearning();

    void OnPursuitOutcome(bool busted);

    const SuspectProfile& Profile() const { return m_profile; }
    int TrailCount() const { return m_trailCount; }
    int HotspotCount() const { return m_hotspotCount; }

    // Pure testable JSON serialization + atomic file save/load (temp + rename, never touches game saves!)
    std::string SerializeJson() const;
    bool DeserializeJson(const std::string& json);
    bool SaveAtomic(const std::wstring& path) const;
    bool LoadFromFile(const std::wstring& path);

private:
    void TouchHotspot(int32_t nodeIdx, float speedCmS);

    SuspectProfile m_profile{};
    std::array<TrailSample, kTrailCapacity> m_trail{};
    int m_trailHead = 0;
    int m_trailCount = 0;
    Vec3 m_lastSamplePos{};
    bool m_hasLastSample = false;

    std::array<HotspotEntry, kHotspotCapacity> m_hotspots{};
    int m_hotspotCount = 0;
    int32_t m_lastHotspotNode = -1;
};

} // namespace ai
