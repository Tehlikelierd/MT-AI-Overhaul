#pragma once
#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace ai {

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct NearbyVehicleSample {
    uintptr_t actor = 0;
    Vec3 pos{};
    Vec3 vel{};
    float fwdX = 1.0f;
    float fwdY = 0.0f;
    float halfWidthCm = 115.0f;
    float halfLengthCm = 240.0f;
};

bool ValidateGroundSnapZ(float groundZ, float roadZ, float normalZ,
                         float minNormalZ, float maxDzCm = 1000.0f);

struct RawRoadEdge {
    int32_t toNode = -1;
    float cost = 0.0f;
    float distance = 0.0f;
    uint32_t flags = 0;
};

struct RawRoadNode {
    Vec3 pos{};
    Vec3 dir{};
    Vec3 right{};
    float speedLimit = 60.0f;
    uint32_t flags = 0;
    int32_t crossroadId = -1;
    float rightClearance = 300.0f;
    std::vector<RawRoadEdge> edges;
    uint32_t roadId = 0;
};

struct CompactEdge {
    int32_t toNode = -1;
    float cost = 0.0f;
    float distance = 0.0f;
    uint32_t flags = 0;
};

struct CompactNode {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    float dx = 1.0f, dy = 0.0f;
    float rx = 0.0f, ry = 1.0f;
    float speedLimitCmS = 1666.0f; // normalized to cm/s
    uint32_t edgeOffset = 0;
    uint32_t revEdgeOffset = 0;
    uint16_t edgeCount = 0;
    uint16_t revEdgeCount = 0;
    uint32_t flags = 0;
    int32_t crossroadId = -1;
    float rightClearance = 300.0f;
    uint32_t roadId = 0;
};

struct RoadMeta {
    uint32_t roadFlags = 0;
    float laneWidthCm = 350.0f;
    int32_t numFwdLanes = 1;
    int32_t numBwdLanes = 1;
    float speedLimitCmS = 1666.7f;
};

// Asymmetric multi-lane road corridor bounds relative to a query position & heading
// (minLeftCm <= 0 on left side, maxRightCm >= 0 on right side).
// Automatically detects 1-lane, 2-lane, 3-lane, and 4-lane paved road widths!
struct RoadCorridorBounds {
    float minLeftCm = -260.0f;
    float maxRightCm = 260.0f;
    int totalLanes = 1;
    int sameDirLanes = 1;
    bool valid = false;
};

struct TeleportReservation {
    Vec3 pos{};
    uint64_t timestampMs = 0;
};

// Fixed-capacity path output buffer (zero heap allocations during gameplay).
struct RoadPath {
    static constexpr int kMaxWaypoints = 160;
    std::array<int32_t, kMaxWaypoints> nodes{};
    int count = 0;
    int cursor = 0;
    bool valid = false;

    void Clear() { count = 0; cursor = 0; valid = false; }
};

class RoadGraph {
public:
    static constexpr float kCellSizeCm = 10000.0f;         // 100 m spatial hash cell
    static constexpr float kReverseCostMultiplier = 1.65f; // pursuit penalty on oncoming edges (prevents casual lane-hopping)
    static constexpr float kShallowMergeAheadCm = 1200.0f; // +12 m shallow offroad re-entry
    static constexpr uint32_t kOffroadRoadFlagsMask = (1u | 2u | 4u | 8u | 256u); // Offroad|Dirt|Gravel|NoAI|Mud
    static constexpr uint32_t kEdgeFlagCrossRoadTurn = 4u;
    static constexpr uint32_t kEdgeFlagTurnTight = 32u;
    static constexpr uint32_t kEdgeFlagUTurn = 64u;
    static constexpr uint32_t kEdgeFlagBlocked = 128u;

    static RoadGraph& Get();

    // Pure testable builder: converts raw road nodes into flat CompactNode + edge arrays + spatial hash.
    bool BuildFromRaw(const std::vector<RawRoadNode>& rawNodes);

    // Splits edges longer than maxEdgeCm into ~targetStepCm Hermite-interpolated segments.
    static void DensifyRawNodes(std::vector<RawRoadNode>& rawNodes,
                                float maxEdgeCm = 2000.0f, float targetStepCm = 1500.0f);

    // Clears the cached graph (e.g. on map travel).
    void Clear();

#ifndef AI_UNIT_TEST_BUILD
    // SEH-guarded snapshot directly from UE's AMotorTownNavigation actor.
    // Returns true if loaded/already up-to-date. Safe to call when navActor changes.
    bool SnapshotFromNavigation(uintptr_t navActor);
#endif

    bool IsLoaded() const { return !m_nodes.empty(); }
    int NodeCount() const { return (int)m_nodes.size(); }
    int EdgeCount() const { return (int)m_edges.size(); }
    uintptr_t SourceNavActor() const { return m_sourceNavActor; }

    const CompactNode& Node(int32_t idx) const { return m_nodes[(size_t)idx]; }
    const CompactEdge* ForwardEdges(int32_t idx, uint16_t& outCount) const {
        const auto& n = m_nodes[(size_t)idx];
        outCount = n.edgeCount;
        return n.edgeCount ? (m_edges.data() + n.edgeOffset) : nullptr;
    }
    const CompactEdge* ReverseEdges(int32_t idx, uint16_t& outCount) const {
        const auto& n = m_nodes[(size_t)idx];
        outCount = n.revEdgeCount;
        return n.revEdgeCount ? (m_revEdges.data() + n.revEdgeOffset) : nullptr;
    }
    const int32_t* CrossroadNodes(int32_t crossroadId, int32_t& outCount) const;
    const RoadMeta* GetRoadMeta(uint32_t roadId) const;
    uint32_t FindRoadIdByActor(uintptr_t roadActor) const;
    void SetRoadMetasForTest(std::vector<RoadMeta> metas) { m_roads = std::move(metas); }

    bool IsNodePaved(int32_t idx) const {
        if (idx < 0 || idx >= (int32_t)m_nodes.size()) return false;
        const auto& n = m_nodes[(size_t)idx];
        if ((n.flags & kOffroadRoadFlagsMask) != 0) return false;
        if (n.roadId > 0 && n.roadId < (uint32_t)m_roads.size()) {
            if ((m_roads[n.roadId].roadFlags & kOffroadRoadFlagsMask) != 0) return false;
        }
        return true;
    }

    // Z-aware 100 m spatial hash nearest-node lookup. Returns -1 if none within maxRadiusCm.
    int32_t FindNearestNode(Vec3 pos, float maxRadiusCm = 15000.0f, float zWeight = 3.0f,
                            bool pavedOnly = false) const;

    // Nearest node aligned with vehicle heading (prefers same travel direction so moving cops
    // never snap to opposite lanes or side roads).
    int32_t FindNearestAlignedNode(Vec3 pos, float fwdX, float fwdY, float maxRadiusCm = 5000.0f,
                                   float headingWeightCm = 1200.0f, bool pavedOnly = false) const;

    // Computes smooth upcoming curvature (rad/m) from ACTUAL path segment vectors (P[k+1]-P[k]),
    // immune to 180-deg node.dx flips on reverse edges!
    float ComputePathSegmentCurvature(const RoadPath& path, int startCursor, int maxLookSegments = 5) const;

    // Scans parallel same-road graph nodes around `pos` (1-lane, 2-lane, 3-lane, 4-lane+)
    // and computes exact asymmetric paved corridor bounds [minLeftCm, maxRightCm] in the
    // query heading's lateral frame (with 0.8 m curb safety margin).
    RoadCorridorBounds ComputeRoadCorridorBounds(Vec3 pos, float fwdX, float fwdY,
                                                 float maxLateralScanCm = 1600.0f) const;

    // Generation-stamped binary-heap A* (O(1) reset, zero heap allocations per call).
    // Returns true if a path (or best partial path within maxExpansions) is written into outPath.
    bool FindPath(int32_t startNode, int32_t goalNode, bool allowReverse,
                  RoadPath& outPath, int maxExpansions = 16384, bool pavedOnly = false);

    // Extends an existing path forward past its tail using edge continuity until BOTH
    // remainingNodes >= minRemainingNodes AND remainingArcLength >= minRemainingDistCm.
    int ExtendPathAhead(RoadPath& path, int minRemainingNodes = 4, float minRemainingDistCm = 18000.0f,
                        bool allowReverse = true, bool pavedOnly = false) const;

    // Multi-candidate A* (k=3 aligned start/goal nodes) + ExtendPathAhead to prevent 2-node stubs.
    bool FindPathRobust(Vec3 startPos, float startFwdX, float startFwdY,
                        Vec3 goalPos, float goalFwdX, float goalFwdY,
                        bool alignStart, bool alignGoal, bool allowReverse,
                        RoadPath& outPath, int maxExpansions = 16384, bool pavedOnly = false);

    // Greedily walks forward (and optionally reverse) road edges aligned with forwardDir up to lookaheadDistCm.
    int32_t PredictAheadNode(int32_t startNode, float fwdX, float fwdY, float lookaheadDistCm,
                             bool allowReverse = true, bool pavedOnly = false) const;

    // P5: Zero-alloc 2-way road-ahead polyline collector (used by SwarmFront & PursuitDirect).
    int CollectAheadRoadPoints(Vec3 pos, float fwdX, float fwdY, float maxDistCm,
                               Vec3* outPts, int maxPts, bool pavedOnly = false) const;

    // R9: Checks whether vehicle is on an elevated bridge/road deck even when AMTVehicle::CurrentRoad is nullptr.
    // Segment-aware check with optional pavedOnly & lateral corridor enforcement.
    bool IsOnRoadDeck(Vec3 pos, float maxDist2DCm = 1400.0f, float maxDzCm = 320.0f,
                      bool pavedOnly = false, float maxLateralCm = 420.0f) const;
    bool IsChordOnRoadDeck(Vec3 a, Vec3 b, bool pavedOnly = true) const;

    bool IsJunctionPathVertex(int32_t prevNode, int32_t node, int32_t nextNode = -1) const;

    // Computes a shallow +12 m re-entry point along the nearest road spline for offroad recovery.
    bool ComputeOffroadMergePoint(Vec3 pos, Vec3& outMergeTarget, int32_t& outNode) const;

    // Picks the closest safe road node for teleporting a stuck/offroad Police AI:
    // enforces >= minSeparationCm from any spot used in the last 10 s, any other live Police unit,
    // and the player so two cops NEVER merge/explode on the same node!
    int32_t PickSafeRoadTeleportNode(Vec3 copPos, Vec3 playerPos, bool hasPlayer,
                                     const Vec3* occupiedPositions, int occupiedCount,
                                     const TeleportReservation* recentSpots, int recentCount,
                                     uint64_t nowMs, float maxRadiusCm = 25000.0f,
                                     float minSeparationCm = 1800.0f, bool pavedOnly = false) const;

    // Picks a clean next forward node for calm Patrol cruising.
    int32_t PickPatrolNextNode(int32_t currentNode, uint32_t unitSeed) const;

    // Subdivides sparse road-graph chords (> 16 m) into smooth ~10 m points using node (dx, dy) Hermite tangents.
    int SubdivideHermitePath(const int32_t* nodeIndices, int nodeCount,
                             Vec3* outPts, uint8_t* outJunc, int maxOutPts,
                             float maxSegLenCm = 1200.0f) const;

private:
    static int64_t CellKey(int32_t cx, int32_t cy) {
        return (static_cast<int64_t>(cx) << 32) | static_cast<uint32_t>(cy);
    }
    static float NormalizeSpeedLimitCmS(float raw);

    struct HeapItem {
        float f;
        int32_t node;
    };

    void EnsureScratch();
    void HeapPush(float f, int32_t node);
    HeapItem HeapPop();

    std::vector<CompactNode> m_nodes;
    std::vector<CompactEdge> m_edges;
    std::vector<CompactEdge> m_revEdges;

    // Spatial hash: cellKey -> slice in m_cellNodes (flat array, zero per-cell vectors!)
    struct CellSlice {
        uint32_t offset = 0;
        uint32_t count = 0;
    };
    std::unordered_map<int64_t, CellSlice> m_grid;
    std::vector<int32_t> m_cellNodes;

    // O(1) CrossroadId -> nodes lookup
    std::unordered_map<int32_t, CellSlice> m_crossroadGrid;
    std::vector<int32_t> m_crossroadNodes;

    // Road metadata (index 0 = invalid/unknown)
    std::vector<RoadMeta> m_roads;
    std::unordered_map<uintptr_t, uint32_t> m_roadActorToId;

    // Pre-allocated A* scratch buffers (zero heap allocations on FindPath!)
    std::vector<float> m_gScore;
    std::vector<int32_t> m_parent;
    std::vector<uint32_t> m_seenGen;
    std::vector<uint32_t> m_closedGen;
    std::vector<HeapItem> m_heap;
    std::vector<int32_t> m_revChain;
    int m_heapSize = 0;
    uint32_t m_curGen = 0;

    uintptr_t m_sourceNavActor = 0;
    int32_t m_sourceNodeCount = 0;
};

} // namespace ai
