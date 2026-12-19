#pragma once
#include "pursuit_director.h"
#include "police_driver.h"
#include <array>
#include <atomic>
#include <cstdint>
#include <string>

#if defined(AI_DEV_STRESS_TESTER) && !defined(AI_UNIT_TEST_BUILD)
#include "canvas_hud.h"
#endif

namespace ai {

#if defined(AI_DEV_STRESS_TESTER) || defined(AI_UNIT_TEST_BUILD)

enum class MistakeType : uint8_t {
    UndersteerRunOff = 0,
    MissedJunctionBrake = 1,
    CivilianNearMissOrHit = 2,
    OffroadUTurn = 3,
    SteerOscillation = 4,
    StalledOrWedged = 5,
    SlotThrash = 6,
    Count = 7
};

const char* MistakeTypeName(MistakeType m);

struct PlayerDebugFrame {
    uint64_t tsMs = 0;
    Vec3 pos{};
    Vec3 vel{};
    float speedKph = 0.0f;
    float yawDeg = 0.0f;
    bool onRoad = false;
    uint32_t roadId = 0;
    float corridorMinLeftCm = -260.0f;
    float corridorMaxRightCm = 260.0f;
    int heat = 0;
    float bustProgress = 0.0f;
    float cooldownProgress = 0.0f;
};

struct CopDebugFrame {
    // Pose & Chassis
    uint64_t tsMs = 0;
    uintptr_t veh = 0;
    uint32_t copId = 0;
    char vehClass[32]{};
    PackRole role = PackRole::Patrol;
    PoliceDriveMode mode = PoliceDriveMode::Patrol;
    Vec3 pos{};
    Vec3 vel{};
    float speedKph = 0.0f;
    float fwdSpeed = 0.0f;
    float latSpeed = 0.0f;
    float slipBetaDeg = 0.0f;
    float yawDeg = 0.0f;
    float yawRateRadS = 0.0f;
    float desiredYawRateRadS = 0.0f;
    float upZ = 1.0f;
    int32_t gear = 0;
    int32_t neutralGear = 1;
    float rpm = 0.0f;
    bool onRoad = false;
    bool isOnBridge = false;
    int32_t waterBodies = 0;
    uint32_t roadId = 0;
    int32_t curNode = -1;
    int8_t diffLock = 0;
    float perceivedMaxLat = 7.65f;
    float slipRisk = 0.0f;
    uint32_t tickUs = 0;
    bool offroadAllowed = false;
    bool offroadCapable = false;

    // Breakdowns
    SteerBreakdown steer{};
    SpeedLimiterBreakdown limiter{};

    // Perception, Nav & Tactics
    std::array<float, 5> whiskerDist{ 1e6f, 1e6f, 1e6f, 1e6f, 1e6f };
    float nearestCivDistCm = 1e6f;
    float nearestCivTTCSec = 99.0f;
    float nearestCivLatCm = 0.0f;
    float nearestCivRelSpeedKph = 0.0f;
    Vec3 nearestCivPos{};
    bool hasNearestCiv = false;

    int pathCount = 0;
    int pathCursor = 0;
    float upcomingCurvature = 0.0f;
    float signedCurvature = 0.0f;
    bool isJunctionAhead = false;
    bool trailUsed = false;
    uint8_t contactAction = 0;
    SwarmSlot swarmSlot = SwarmSlot::None;
    SwarmStage swarmStage = SwarmStage::None;
    BoxSlot boxSlot = BoxSlot::None;
    uint8_t uturnPhase = 0;
    float uturnTurnSign = 0.0f;
    uint32_t activeMistakeMask = 0;
    std::array<Vec3, 8> pathPts{};
    int pathPtsCount = 0;

    // Context
    Vec3 playerPos{};
    float playerSpeedKph = 0.0f;
    float distToPlayerCm = 0.0f;
    uint64_t slotEvictionsSnapshot = 0;
};

struct WorldMapBounds;
class RoadGraph;

struct CopMistakeEvalState {
    bool initialized = false;
    bool prevOnRoad = false;
    bool uturnInitChecked = false;
    float prevSpeedKph = 0.0f;
    float prevSteer = 0.0f;
    uint64_t prevTsMs = 0;
    float missedJunctionBrakeSec = 0.0f;
    float stalledSec = 0.0f;
    uint64_t prevSlotEvictions = 0;

    static constexpr int kMaxFlipHistory = 16;
    std::array<uint64_t, kMaxFlipHistory> flipTimestampsMs{};
    int flipHead = 0;
    int flipCount = 0;
    int8_t oscActiveSign = 0;
    float oscExtremum = 0.0f;
    float oscPrevExtremum = 0.0f;
    bool oscFlipPending = false;
};

// Pure, unit-testable 7-mistake evaluator. Returns bitmask (1u << (int)MistakeType).
uint32_t EvaluateDrivingMistakes(CopMistakeEvalState& state, const CopDebugFrame& frame,
                                 uint64_t currentSlotEvictions = 0,
                                 uint64_t prevSessionEvictions = 0);

// Fixed-capacity 140-frame (7 s @ 20 Hz) incident ring buffer.
class IncidentRingBuffer {
public:
    static constexpr size_t kCapacity = 140;

    void Clear() {
        m_head = 0;
        m_count = 0;
    }

    void Push(const CopDebugFrame& f) {
        m_frames[m_head] = f;
        m_head = (m_head + 1) % kCapacity;
        if (m_count < kCapacity) ++m_count;
    }

    size_t Count() const { return m_count; }

    size_t CopyChronological(CopDebugFrame* out, size_t maxOut) const {
        if (!out || maxOut == 0 || m_count == 0) return 0;
        size_t take = (m_count < maxOut) ? m_count : maxOut;
        size_t start = (m_head + kCapacity - m_count) % kCapacity;
        size_t skip = m_count - take;
        start = (start + skip) % kCapacity;
        for (size_t i = 0; i < take; ++i) {
            out[i] = m_frames[(start + i) % kCapacity];
        }
        return take;
    }

private:
    std::array<CopDebugFrame, kCapacity> m_frames{};
    size_t m_head = 0;
    size_t m_count = 0;
};

#endif // AI_DEV_STRESS_TESTER || AI_UNIT_TEST_BUILD

#if defined(AI_DEV_STRESS_TESTER) && !defined(AI_UNIT_TEST_BUILD)

class DrivingDebugger {
public:
    static constexpr size_t kMaxTrackedCops = 32;
    static constexpr size_t kFrameQueueCap = 2048; // power of 2
    static constexpr size_t kPostFrames = 40;      // 2.0 s @ 20 Hz
    static constexpr uint64_t kDebounceMs = 8000ULL;

    static DrivingDebugger& Get();

    void StartSession();
    void StopSession();
    void OnWorldChanged();
    void ExportMapContext(const WorldMapBounds& bounds, const RoadGraph& graph);

    void PollInput(bool gameFocused);
    void DrainPendingCommands();

    void RecordCopFrame(const CopDebugFrame& frame, uint64_t slotEvictions);
    void RecordPlayerFrame(const PlayerDebugFrame& frame);
    void LogEvent(const char* eventType, const char* detail);
    void TriggerF10Marker();

    void RenderOverlay(uintptr_t hud, float viewW, float viewH);

    bool IsOverlayEnabled() const { return m_overlayEnabled.load(std::memory_order_relaxed); }
    uint64_t TotalMistakeCount() const { return m_totalMistakes.load(std::memory_order_relaxed); }
    uint64_t DroppedCount() const { return m_dropped.load(std::memory_order_relaxed); }
    std::string SessionDir() const { return m_sessionDir; }

private:
    enum class QueueItemKind : uint8_t {
        Event = 0,
        CopFrame,
        PlayerFrame,
        F10Marker,
        WorldChanged
    };

    struct QueueSlot {
        std::atomic<uint32_t> ready{0};
        QueueItemKind kind = QueueItemKind::Event;
        CopDebugFrame copFrame{};
        PlayerDebugFrame playerFrame{};
        char eventType[32]{};
        char eventDetail[256]{};
        uint64_t tsMs = 0;
    };

    struct CopLiveSlot {
        uintptr_t veh = 0;
        uint32_t copId = 0;
        uint64_t lastSeenMs = 0;
        CopMistakeEvalState evalState{};
        std::array<uint64_t, (size_t)MistakeType::Count> lastTriggerMs{};
        CopDebugFrame latestFrame{};
    };

    struct MistakeFeedEntry {
        uint64_t tsMs = 0;
        uint32_t copId = 0;
        MistakeType type = MistakeType::UndersteerRunOff;
        char info[48]{};
    };

    struct WriterCopState {
        uintptr_t veh = 0;
        uint32_t copId = 0;
        char vehClass[32]{};
        IncidentRingBuffer ring{};
        void* fileHandle = nullptr;
        uint64_t lastFrameTsMs = 0;
    };

    struct PendingIncident {
        bool active = false;
        uint32_t copId = 0;
        uintptr_t veh = 0;
        char vehClass[32]{};
        char mistakeName[32]{};
        uint64_t triggerTsMs = 0;
        size_t postRemaining = 0;
    };

    bool PushQueue(const QueueSlot& item);
    bool PopQueue(QueueSlot& out);
    void WriterLoop();
    void ProcessQueueItem(const QueueSlot& item);
    void WriteIncidentFile(WriterCopState& wc, const PendingIncident& inc);
    void CycleLockedCop(int delta);
    int FindOrAllocLiveSlot(uintptr_t veh, uint64_t nowMs);

    std::string m_sessionDir;
    std::atomic<bool> m_running{false};
    std::atomic<bool> m_overlayEnabled{true};
    std::atomic<bool> m_autoLockOnMistake{true};
    std::atomic<uint64_t> m_totalMistakes{0};
    std::atomic<uint64_t> m_dropped{0};

    PendingCommandMask m_cmdMask{};
    bool m_prevF7 = false;
    bool m_prevLBracket = false;
    bool m_prevRBracket = false;
    bool m_prevBackslash = false;

    std::atomic<uintptr_t> m_lockedVeh{0};
    std::atomic<uint32_t> m_lockedCopId{0};
    uint32_t m_nextCopId = 1;
    uint64_t m_lastSlotEvictions = 0;

    std::array<CopLiveSlot, kMaxTrackedCops> m_liveCops{};
    std::array<MistakeFeedEntry, 5> m_recentFeed{};
    int m_feedWriteIdx = 0;
    int m_feedCount = 0;

    // Heap-allocated on StartSession(), freed on StopSession() so zero static bloat
    QueueSlot* m_queue = nullptr;
    std::atomic<uint64_t> m_writeIdx{0};
    std::atomic<uint64_t> m_readIdx{0};

    WriterCopState* m_writerCops = nullptr;
    void* m_eventsFile = nullptr;
    void* m_playerFile = nullptr;
    std::array<PendingIncident, 16> m_pendingIncidents{};
    void* m_thread = nullptr;
};

#elif !defined(AI_UNIT_TEST_BUILD)

// Release build: zero runtime footprint, zero symbols/strings emitted.
class DrivingDebugger {
public:
    static DrivingDebugger& Get() { static DrivingDebugger s; return s; }
    void StartSession() {}
    void StopSession() {}
    void PollInput(bool) {}
    void DrainPendingCommands() {}
    void LogEvent(const char*, const char*) {}
    void TriggerF10Marker() {}
    void RenderOverlay(uintptr_t, float, float) {}
    bool IsOverlayEnabled() const { return false; }
    uint64_t TotalMistakeCount() const { return 0; }
};

#endif

} // namespace ai
