#include "road_graph.h"
#ifndef AI_UNIT_TEST_BUILD
#include "../include/mt_plugin.hpp"
#include "ue_bridge.h"
#include "trace_logger.h"
#endif
#include <algorithm>
#include <cmath>
#include <cstring>

namespace ai {

bool ValidateGroundSnapZ(float groundZ, float roadZ, float normalZ,
                         float minNormalZ, float maxDzCm) {
    return std::isfinite(groundZ) && std::isfinite(roadZ) && std::isfinite(normalZ) &&
           normalZ >= minNormalZ && std::fabs(groundZ - roadZ) <= maxDzCm;
}

RoadGraph& RoadGraph::Get() {
    static RoadGraph instance;
    return instance;
}

float RoadGraph::NormalizeSpeedLimitCmS(float raw) {
    if (raw <= 1.0f) return 1666.7f;         // fallback 60 kph
    if (raw > 250.0f) return raw;            // already cm/s
    return raw * (100000.0f / 3600.0f);      // kph -> cm/s
}

void RoadGraph::Clear() {
    m_nodes.clear();
    m_edges.clear();
    m_revEdges.clear();
    m_grid.clear();
    m_cellNodes.clear();
    m_crossroadGrid.clear();
    m_crossroadNodes.clear();
    m_roads.clear();
    m_roadActorToId.clear();
    m_sourceNavActor = 0;
    m_sourceNodeCount = 0;
}

void RoadGraph::EnsureScratch() {
    size_t n = m_nodes.size();
    if (m_gScore.size() < n) {
        m_gScore.assign(n, 0.0f);
        m_parent.assign(n, -1);
        m_seenGen.assign(n, 0);
        m_closedGen.assign(n, 0);
        m_heap.resize(n > 64 ? n : 64);
        m_revChain.reserve(256);
    }
}

void RoadGraph::DensifyRawNodes(std::vector<RawRoadNode>& rawNodes, float maxEdgeCm, float targetStepCm) {
    const size_t origN = rawNodes.size();
    if (origN == 0 || maxEdgeCm <= 100.0f || targetStepCm <= 100.0f) return;

    auto normVec3 = [](Vec3 v, Vec3 fallback) -> Vec3 {
        float len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
        if (len > 1e-4f) return Vec3{ v.x / len, v.y / len, v.z / len };
        return fallback;
    };

    for (size_t i = 0; i < origN; ++i) {
        const size_t edgeCnt = rawNodes[i].edges.size();
        for (size_t ei = 0; ei < edgeCnt; ++ei) {
            const RawRoadEdge origEdge = rawNodes[i].edges[ei];
            if (origEdge.toNode < 0 || (size_t)origEdge.toNode >= origN || (size_t)origEdge.toNode == i) continue;

            const RawRoadNode n0 = rawNodes[i];
            const RawRoadNode n1 = rawNodes[(size_t)origEdge.toNode];
            const float dx = n1.pos.x - n0.pos.x;
            const float dy = n1.pos.y - n0.pos.y;
            const float dz = n1.pos.z - n0.pos.z;
            const float L = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (L <= maxEdgeCm) continue;

            int segs = (int)std::ceil(L / targetStepCm);
            if (segs < 2) segs = 2;
            if (segs > 16) segs = 16;

            const Vec3 chord{ dx / L, dy / L, dz / L };
            const Vec3 t0 = normVec3(n0.dir, chord);
            const Vec3 t1 = normVec3(n1.dir, chord);
            const Vec3 m0{ t0.x * L, t0.y * L, t0.z * L };
            const Vec3 m1{ t1.x * L, t1.y * L, t1.z * L };
            const float totalCost = (origEdge.cost > 1.0f) ? origEdge.cost : L;
            const uint32_t midFlags = ((n0.flags & kOffroadRoadFlagsMask) != 0 ||
                                       (n1.flags & kOffroadRoadFlagsMask) != 0)
                                          ? (n0.flags | n1.flags)
                                          : n0.flags;

            int32_t prevIdx = (int32_t)i;
            Vec3 prevPos = n0.pos;
            int32_t firstMid = -1;

            for (int k = 1; k < segs; ++k) {
                const float u = (float)k / (float)segs;
                const float u2 = u * u;
                const float u3 = u2 * u;

                const float h00 = 2.0f * u3 - 3.0f * u2 + 1.0f;
                const float h10 = u3 - 2.0f * u2 + u;
                const float h01 = -2.0f * u3 + 3.0f * u2;
                const float h11 = u3 - u2;

                Vec3 pos{
                    n0.pos.x * h00 + m0.x * h10 + n1.pos.x * h01 + m1.x * h11,
                    n0.pos.y * h00 + m0.y * h10 + n1.pos.y * h01 + m1.y * h11,
                    n0.pos.z * h00 + m0.z * h10 + n1.pos.z * h01 + m1.z * h11
                };

                const float dh00 = 6.0f * u2 - 6.0f * u;
                const float dh10 = 3.0f * u2 - 4.0f * u + 1.0f;
                const float dh01 = -6.0f * u2 + 6.0f * u;
                const float dh11 = 3.0f * u2 - 2.0f * u;

                Vec3 tan = normVec3(Vec3{
                    n0.pos.x * dh00 + m0.x * dh10 + n1.pos.x * dh01 + m1.x * dh11,
                    n0.pos.y * dh00 + m0.y * dh10 + n1.pos.y * dh01 + m1.y * dh11,
                    n0.pos.z * dh00 + m0.z * dh10 + n1.pos.z * dh01 + m1.z * dh11
                }, chord);

                float rLen = std::sqrt(tan.x * tan.x + tan.y * tan.y);
                Vec3 right = (rLen > 1e-4f) ? Vec3{ -tan.y / rLen, tan.x / rLen, 0.0f } : Vec3{ 0.0f, 1.0f, 0.0f };

                RawRoadNode mid{};
                mid.pos = pos;
                mid.dir = tan;
                mid.right = right;
                mid.speedLimit = n0.speedLimit + (n1.speedLimit - n0.speedLimit) * u;
                mid.flags = midFlags;
                mid.crossroadId = -1;
                mid.rightClearance = n0.rightClearance + (n1.rightClearance - n0.rightClearance) * u;
                mid.roadId = n0.roadId;

                int32_t midIdx = (int32_t)rawNodes.size();
                rawNodes.push_back(std::move(mid));

                float segDx = pos.x - prevPos.x;
                float segDy = pos.y - prevPos.y;
                float segDz = pos.z - prevPos.z;
                float segDist = (std::max)(1.0f, std::sqrt(segDx * segDx + segDy * segDy + segDz * segDz));
                float segCost = (std::max)(1.0f, totalCost * (segDist / L));

                if (k == 1) {
                    firstMid = midIdx;
                    rawNodes[i].edges[ei].toNode = firstMid;
                    rawNodes[i].edges[ei].distance = segDist;
                    rawNodes[i].edges[ei].cost = segCost;
                } else {
                    rawNodes[(size_t)prevIdx].edges.push_back(RawRoadEdge{ midIdx, segCost, segDist, origEdge.flags });
                }

                prevIdx = midIdx;
                prevPos = pos;
            }

            if (prevIdx != (int32_t)i) {
                float endDx = n1.pos.x - prevPos.x;
                float endDy = n1.pos.y - prevPos.y;
                float endDz = n1.pos.z - prevPos.z;
                float endDist = (std::max)(1.0f, std::sqrt(endDx * endDx + endDy * endDy + endDz * endDz));
                float endCost = (std::max)(1.0f, totalCost * (endDist / L));
                rawNodes[(size_t)prevIdx].edges.push_back(RawRoadEdge{ origEdge.toNode, endCost, endDist, origEdge.flags });
            }
        }
    }
}

bool RoadGraph::BuildFromRaw(const std::vector<RawRoadNode>& rawNodes) {
    Clear();
    const size_t n = rawNodes.size();
    if (n == 0) return false;

    m_nodes.resize(n);

    // 1. Count forward & reverse edges
    size_t totalFwd = 0;
    std::vector<uint32_t> revCounts(n, 0);
    for (size_t i = 0; i < n; ++i) {
        for (const auto& e : rawNodes[i].edges) {
            if (e.toNode >= 0 && (size_t)e.toNode < n && (size_t)e.toNode != i) {
                ++totalFwd;
                ++revCounts[(size_t)e.toNode];
            }
        }
    }

    m_edges.resize(totalFwd);
    m_revEdges.resize(totalFwd);

    // Prefix sums for reverse edges
    std::vector<uint32_t> revWritePos(n, 0);
    uint32_t revRunning = 0;
    for (size_t i = 0; i < n; ++i) {
        m_nodes[i].revEdgeOffset = revRunning;
        revWritePos[i] = revRunning;
        uint32_t rc = revCounts[i];
        m_nodes[i].revEdgeCount = (rc > 65535u) ? 65535u : (uint16_t)rc;
        revRunning += rc;
    }

    // 2. Populate CompactNodes, forward edges, and 1.35x reverse edges
    uint32_t fwdWrite = 0;
    std::unordered_map<int64_t, uint32_t> cellCounts;
    cellCounts.reserve(n / 8 + 16);

    for (size_t i = 0; i < n; ++i) {
        const auto& src = rawNodes[i];
        auto& dst = m_nodes[i];
        dst.x = src.pos.x;
        dst.y = src.pos.y;
        dst.z = src.pos.z;

        float dlen = std::sqrt(src.dir.x * src.dir.x + src.dir.y * src.dir.y);
        if (dlen > 1e-4f) {
            dst.dx = src.dir.x / dlen;
            dst.dy = src.dir.y / dlen;
        } else {
            dst.dx = 1.0f;
            dst.dy = 0.0f;
        }

        float rlen = std::sqrt(src.right.x * src.right.x + src.right.y * src.right.y);
        if (rlen > 1e-4f) {
            dst.rx = src.right.x / rlen;
            dst.ry = src.right.y / rlen;
        } else {
            dst.rx = -dst.dy;
            dst.ry = dst.dx;
        }

        dst.speedLimitCmS = NormalizeSpeedLimitCmS(src.speedLimit);
        dst.flags = src.flags;
        dst.crossroadId = src.crossroadId;
        dst.rightClearance = src.rightClearance;
        dst.roadId = src.roadId;
        dst.edgeOffset = fwdWrite;

        uint32_t ec = 0;
        for (const auto& e : src.edges) {
            if (e.toNode < 0 || (size_t)e.toNode >= n || (size_t)e.toNode == i) continue;
            float dist = e.distance;
            if (dist <= 1.0f) {
                float ex = rawNodes[(size_t)e.toNode].pos.x - src.pos.x;
                float ey = rawNodes[(size_t)e.toNode].pos.y - src.pos.y;
                float ez = rawNodes[(size_t)e.toNode].pos.z - src.pos.z;
                dist = std::sqrt(ex * ex + ey * ey + ez * ez);
            }
            float baseCost = (e.cost > 1.0f) ? e.cost : dist;
            if (baseCost < 1.0f) baseCost = 1.0f;

            m_edges[fwdWrite++] = CompactEdge{ e.toNode, baseCost, dist, e.flags };
            ++ec;

            // Reverse edge (toNode -> i) with 1.35x pursuit cost penalty
            uint32_t rpos = revWritePos[(size_t)e.toNode]++;
            m_revEdges[rpos] = CompactEdge{ (int32_t)i, baseCost * kReverseCostMultiplier, dist, e.flags };
        }
        dst.edgeCount = (ec > 65535u) ? 65535u : (uint16_t)ec;

        int32_t cx = (int32_t)std::floor(dst.x / kCellSizeCm);
        int32_t cy = (int32_t)std::floor(dst.y / kCellSizeCm);
        ++cellCounts[CellKey(cx, cy)];
    }

    // 3. Build flat spatial hash table (single contiguous m_cellNodes buffer)
    m_grid.reserve(cellCounts.size() * 2 + 16);
    m_cellNodes.resize(n);
    uint32_t off = 0;
    for (const auto& kv : cellCounts) {
        m_grid[kv.first] = CellSlice{ off, 0 };
        off += kv.second;
    }
    for (size_t i = 0; i < n; ++i) {
        int32_t cx = (int32_t)std::floor(m_nodes[i].x / kCellSizeCm);
        int32_t cy = (int32_t)std::floor(m_nodes[i].y / kCellSizeCm);
        auto& sl = m_grid[CellKey(cx, cy)];
        m_cellNodes[sl.offset + sl.count++] = (int32_t)i;
    }

    // 4. Build O(1) CrossroadId index
    std::unordered_map<int32_t, uint32_t> crossCounts;
    size_t crossTotal = 0;
    for (size_t i = 0; i < n; ++i) {
        int32_t cid = m_nodes[i].crossroadId;
        if (cid >= 0) {
            ++crossCounts[cid];
            ++crossTotal;
        }
    }
    m_crossroadGrid.reserve(crossCounts.size() * 2 + 8);
    m_crossroadNodes.resize(crossTotal);
    uint32_t coff = 0;
    for (const auto& kv : crossCounts) {
        m_crossroadGrid[kv.first] = CellSlice{ coff, 0 };
        coff += kv.second;
    }
    for (size_t i = 0; i < n; ++i) {
        int32_t cid = m_nodes[i].crossroadId;
        if (cid >= 0) {
            auto& sl = m_crossroadGrid[cid];
            m_crossroadNodes[sl.offset + sl.count++] = (int32_t)i;
        }
    }

    EnsureScratch();
    return true;
}

const int32_t* RoadGraph::CrossroadNodes(int32_t crossroadId, int32_t& outCount) const {
    outCount = 0;
    if (crossroadId < 0) return nullptr;
    auto it = m_crossroadGrid.find(crossroadId);
    if (it == m_crossroadGrid.end() || it->second.count == 0) return nullptr;
    outCount = (int32_t)it->second.count;
    return m_crossroadNodes.data() + it->second.offset;
}

const RoadMeta* RoadGraph::GetRoadMeta(uint32_t roadId) const {
    if (roadId == 0 || roadId >= (uint32_t)m_roads.size()) return nullptr;
    return &m_roads[roadId];
}

uint32_t RoadGraph::FindRoadIdByActor(uintptr_t roadActor) const {
    if (!roadActor) return 0;
    auto it = m_roadActorToId.find(roadActor);
    return (it != m_roadActorToId.end()) ? it->second : 0;
}

#ifndef AI_UNIT_TEST_BUILD
bool RoadGraph::SnapshotFromNavigation(uintptr_t navActor) {
    if (!navActor || !mt::api) return false;
    const auto& off = UEBridge::Get().Offsets();
    if (off.nav_GraphData < 0) return false;

    // FMTRoadGraphData::Nodes is TArray<FMTRoadGraphNode> at +0x00 (Data ptr, int32 Num, int32 Max)
    uintptr_t graphBase = navActor + off.nav_GraphData;
    uintptr_t nodesData = mt::get<uintptr_t>(graphBase + 0x00, 0);
    int32_t nodesNum = mt::get<int32_t>(graphBase + 0x08, 0);
    if (!nodesData || nodesNum <= 0 || nodesNum > 200000) return false;

    // Already snapshotted this world's graph
    if (navActor == m_sourceNavActor && nodesNum == m_sourceNodeCount && !m_nodes.empty()) {
        return true;
    }

    // Verified FMTRoadGraphNode layout (size 0xB0):
    //   +0x20 FVector AbsoluteLocation (3 doubles = 24 B)
    //   +0x38 FVector Direction        (3 doubles = 24 B)
    //   +0x50 FVector RightVector      (3 doubles = 24 B)
    //   +0x7C uint32 Flags
    //   +0x88 TArray<FMTRoadGraphNodeEdge> Edges (Data, Num, Max)
    //   +0x98 float SpeedLimit
    //   +0xA0 int32 CrossroadId
    //   +0xA4 float RightSideClearance
    // Verified FMTRoadGraphNodeEdge layout (size 0x10):
    //   +0x00 int32 NodeIndex, +0x04 float Cost, +0x08 float Distance, +0x0C uint32 Flags
    static constexpr size_t kRawNodeStride = 0xB0;
    static constexpr size_t kRawEdgeStride = 0x10;

    std::vector<uint8_t> nodeChunk;
    const int32_t kBatch = 256;
    nodeChunk.resize((size_t)kBatch * kRawNodeStride);

    std::vector<RawRoadNode> raw;
    raw.resize((size_t)nodesNum);

    float minSpd = 1e9f, maxSpd = 0.0f;
    size_t totalEdgesRead = 0;
    std::vector<RoadMeta> snappedRoads(1); // index 0 = invalid
    std::unordered_map<uintptr_t, uint32_t> roadPtrToId;

    for (int32_t base = 0; base < nodesNum; base += kBatch) {
        int32_t count = (std::min)(kBatch, nodesNum - base);
        if (!mt::rd(nodesData + (uintptr_t)base * kRawNodeStride, nodeChunk.data(), (size_t)count * kRawNodeStride)) {
            MT_LOG("RoadGraph::SnapshotFromNavigation read error at node batch %d/%d", base, nodesNum);
            return false;
        }
        for (int32_t k = 0; k < count; ++k) {
            const uint8_t* p = nodeChunk.data() + (size_t)k * kRawNodeStride;
            auto& rn = raw[(size_t)(base + k)];

            // FMTRoadGraphNode::Road at +0x00
            uintptr_t roadPtr = 0;
            std::memcpy(&roadPtr, p + 0x00, sizeof(uintptr_t));
            if (roadPtr) {
                auto it = roadPtrToId.find(roadPtr);
                if (it != roadPtrToId.end()) {
                    rn.roadId = it->second;
                } else {
                    RoadMeta rm{};
                    if (off.road_LaneWidth >= 0) rm.laneWidthCm = mt::get<float>(roadPtr + off.road_LaneWidth, 350.0f);
                    if (off.road_NumFwdLanes >= 0) rm.numFwdLanes = mt::get<int32_t>(roadPtr + off.road_NumFwdLanes, 1);
                    if (off.road_NumBwdLanes >= 0) rm.numBwdLanes = mt::get<int32_t>(roadPtr + off.road_NumBwdLanes, 1);
                    if (off.road_Flags >= 0) rm.roadFlags = mt::get<uint32_t>(roadPtr + off.road_Flags, 0);
                    if (off.road_SpeedLimitKPH >= 0) {
                        rm.speedLimitCmS = NormalizeSpeedLimitCmS(mt::get<float>(roadPtr + off.road_SpeedLimitKPH, 60.0f));
                    }
                    uint32_t newId = (uint32_t)snappedRoads.size();
                    snappedRoads.push_back(rm);
                    roadPtrToId[roadPtr] = newId;
                    rn.roadId = newId;
                }
            }

            double loc[3], dir[3], rgt[3];
            std::memcpy(loc, p + 0x20, 24);
            std::memcpy(dir, p + 0x38, 24);
            std::memcpy(rgt, p + 0x50, 24);
            rn.pos = Vec3{ (float)loc[0], (float)loc[1], (float)loc[2] };
            rn.dir = Vec3{ (float)dir[0], (float)dir[1], (float)dir[2] };
            rn.right = Vec3{ (float)rgt[0], (float)rgt[1], (float)rgt[2] };

            std::memcpy(&rn.flags, p + 0x7C, 4);
            std::memcpy(&rn.speedLimit, p + 0x98, 4);
            std::memcpy(&rn.crossroadId, p + 0xA0, 4);
            std::memcpy(&rn.rightClearance, p + 0xA4, 4);

            if (rn.speedLimit > 0.1f) {
                minSpd = (std::min)(minSpd, rn.speedLimit);
                maxSpd = (std::max)(maxSpd, rn.speedLimit);
            }

            uintptr_t edgeData = 0;
            int32_t edgeNum = 0;
            std::memcpy(&edgeData, p + 0x88, 8);
            std::memcpy(&edgeNum, p + 0x90, 4);
            if (edgeData && edgeNum > 0 && edgeNum <= 64) {
                uint8_t ebuf[64 * kRawEdgeStride];
                if (mt::rd(edgeData, ebuf, (size_t)edgeNum * kRawEdgeStride)) {
                    rn.edges.resize((size_t)edgeNum);
                    for (int32_t ei = 0; ei < edgeNum; ++ei) {
                        const uint8_t* ep = ebuf + (size_t)ei * kRawEdgeStride;
                        auto& re = rn.edges[(size_t)ei];
                        std::memcpy(&re.toNode, ep + 0x00, 4);
                        std::memcpy(&re.cost, ep + 0x04, 4);
                        std::memcpy(&re.distance, ep + 0x08, 4);
                        std::memcpy(&re.flags, ep + 0x0C, 4);
                    }
                    totalEdgesRead += (size_t)edgeNum;
                }
            }
        }
    }

    const size_t rawCountBeforeDensify = raw.size();
    DensifyRawNodes(raw, 2000.0f, 1500.0f);
    MT_LOG("RoadGraph::DensifyRawNodes: %zu -> %zu nodes", rawCountBeforeDensify, raw.size());
    if (!BuildFromRaw(raw)) return false;
    m_roads = std::move(snappedRoads);
    m_roadActorToId = std::move(roadPtrToId);
    m_sourceNavActor = navActor;
    m_sourceNodeCount = nodesNum;

    MT_LOG("RoadGraph::SnapshotFromNavigation OK: %d nodes, %d fwd+rev edges, %zu hash cells, rawSpeed=[%.1f..%.1f]",
           NodeCount(), EdgeCount(), m_grid.size(), minSpd < 1e8f ? minSpd : 0.0f, maxSpd);
    TraceLogger::Get().Logf("ROAD_GRAPH_LOADED nodes=%d edges=%d cells=%zu rawSpd=%.1f..%.1f",
                            NodeCount(), EdgeCount(), m_grid.size(), minSpd < 1e8f ? minSpd : 0.0f, maxSpd);
    return true;
}
#endif

int32_t RoadGraph::FindNearestNode(Vec3 pos, float maxRadiusCm, float zWeight, bool pavedOnly) const {
    if (m_nodes.empty()) return -1;
    int32_t cx0 = (int32_t)std::floor(pos.x / kCellSizeCm);
    int32_t cy0 = (int32_t)std::floor(pos.y / kCellSizeCm);
    int32_t span = (int32_t)std::ceil(maxRadiusCm / kCellSizeCm);
    if (span < 1) span = 1;
    if (span > 4) span = 4;

    const float maxR2 = maxRadiusCm * maxRadiusCm;
    float bestScore = maxR2;
    int32_t bestIdx = -1;

    for (int32_t dy = -span; dy <= span; ++dy) {
        for (int32_t dx = -span; dx <= span; ++dx) {
            auto it = m_grid.find(CellKey(cx0 + dx, cy0 + dy));
            if (it == m_grid.end()) continue;
            const auto& sl = it->second;
            for (uint32_t k = 0; k < sl.count; ++k) {
                int32_t idx = m_cellNodes[sl.offset + k];
                if (pavedOnly && !IsNodePaved(idx)) continue;
                const auto& n = m_nodes[(size_t)idx];
                float ex = n.x - pos.x;
                float ey = n.y - pos.y;
                float ez = (n.z - pos.z) * zWeight;
                float d2 = ex * ex + ey * ey + ez * ez;
                if (d2 < bestScore) {
                    bestScore = d2;
                    bestIdx = idx;
                }
            }
        }
    }
    return bestIdx;
}

int32_t RoadGraph::FindNearestAlignedNode(Vec3 pos, float fwdX, float fwdY, float maxRadiusCm,
                                          float headingWeightCm, bool pavedOnly) const {
    if (m_nodes.empty()) return -1;
    int32_t cx0 = (int32_t)std::floor(pos.x / kCellSizeCm);
    int32_t cy0 = (int32_t)std::floor(pos.y / kCellSizeCm);
    int32_t span = (int32_t)std::ceil(maxRadiusCm / kCellSizeCm);
    if (span < 1) span = 1;
    if (span > 3) span = 3;

    float bestScore = 1e30f;
    int32_t bestIdx = -1;
    const float maxR2 = maxRadiusCm * maxRadiusCm;

    for (int32_t dy = -span; dy <= span; ++dy) {
        for (int32_t dx = -span; dx <= span; ++dx) {
            auto it = m_grid.find(CellKey(cx0 + dx, cy0 + dy));
            if (it == m_grid.end()) continue;
            const auto& sl = it->second;
            for (uint32_t k = 0; k < sl.count; ++k) {
                int32_t idx = m_cellNodes[sl.offset + k];
                if (pavedOnly && !IsNodePaved(idx)) continue;
                const auto& n = m_nodes[(size_t)idx];
                float ex = n.x - pos.x;
                float ey = n.y - pos.y;
                float ez = (n.z - pos.z) * 3.0f;
                float d2 = ex * ex + ey * ey + ez * ez;
                if (d2 > maxR2) continue;
                float dot = n.dx * fwdX + n.dy * fwdY;
                bool bidir = false;
                if (n.roadId > 0 && n.roadId < (uint32_t)m_roads.size()) {
                    const auto& rm = m_roads[n.roadId];
                    bidir = (rm.numFwdLanes > 0 && rm.numBwdLanes > 0);
                }
                float alignErr = bidir ? ((1.0f - std::fabs(dot)) + (dot < 0.0f ? 0.15f : 0.0f)) : (1.0f - dot);
                float headingPenalty = alignErr * headingWeightCm;
                float score = std::sqrt(d2) + headingPenalty;
                if (score < bestScore) {
                    bestScore = score;
                    bestIdx = idx;
                }
            }
        }
    }
    return bestIdx;
}

float RoadGraph::ComputePathSegmentCurvature(const RoadPath& path, int startCursor, int maxLookSegments) const {
    if (!path.valid || path.count < 3) return 0.0f;
    int i0 = (startCursor < 0) ? 0 : startCursor;
    if (i0 + 2 >= path.count) return 0.0f;

    float maxKappa = 0.0f;
    int checks = (std::min)(maxLookSegments, path.count - i0 - 2);
    for (int k = 0; k < checks; ++k) {
        const auto& p0 = m_nodes[(size_t)path.nodes[(size_t)(i0 + k)]];
        const auto& p1 = m_nodes[(size_t)path.nodes[(size_t)(i0 + k + 1)]];
        const auto& p2 = m_nodes[(size_t)path.nodes[(size_t)(i0 + k + 2)]];

        float v1x = p1.x - p0.x, v1y = p1.y - p0.y;
        float v2x = p2.x - p1.x, v2y = p2.y - p1.y;
        float l1 = std::sqrt(v1x * v1x + v1y * v1y);
        float l2 = std::sqrt(v2x * v2x + v2y * v2y);
        if (l1 < 50.0f || l2 < 50.0f) continue;

        float dot = (v1x * v2x + v1y * v2y) / (l1 * l2);
        if (dot > 1.0f) dot = 1.0f;
        if (dot < -1.0f) dot = -1.0f;
        float dTheta = std::acos(dot);
        float avgSegM = (std::max)((l1 + l2) * 0.005f, 5.0f);
        float kappa = dTheta / avgSegM;
        if (kappa > maxKappa) maxKappa = kappa;
    }
    return maxKappa;
}

RoadCorridorBounds RoadGraph::ComputeRoadCorridorBounds(Vec3 pos, float fwdX, float fwdY,
                                                        float maxLateralScanCm) const {
    RoadCorridorBounds out{};
    if (m_nodes.empty()) return out;
    if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(pos.z) ||
        !std::isfinite(maxLateralScanCm)) {
        return out;
    }

    float fl = std::sqrt(fwdX * fwdX + fwdY * fwdY);
    if (!std::isfinite(fl) || fl < 1e-4f) return out;
    float fx = fwdX / fl, fy = fwdY / fl;
    float rx = -fy, ry = fx;

    // R3 Fix: When vehicle is sliding (e.g. 45 deg), align corridor query frame with nearest road node tangent
    // so |dot| >= 0.80 still captures all parallel lanes cleanly!
    int32_t anchorNode = FindNearestNode(pos, 2400.0f, 3.0f, false);
    if (anchorNode >= 0) {
        const auto& an = m_nodes[(size_t)anchorNode];
        if (std::fabs(an.z - pos.z) <= 350.0f) {
            float dot = an.dx * fx + an.dy * fy;
            if (std::fabs(dot) < 0.85f) {
                float sign = (dot >= 0.0f) ? 1.0f : -1.0f;
                fx = an.dx * sign;
                fy = an.dy * sign;
                rx = -fy;
                ry = fx;
            }
        }
    }

    struct LaneSample {
        float latCm;
        float leftEdgeCm;
        float rightEdgeCm;
        bool sameDir;
    };
    std::array<LaneSample, 16> clusters{};
    int clusterCount = 0;

    int32_t cx0 = (int32_t)std::floor(pos.x / kCellSizeCm);
    int32_t cy0 = (int32_t)std::floor(pos.y / kCellSizeCm);
    int32_t span = (int32_t)std::ceil((maxLateralScanCm + 3200.0f) / kCellSizeCm);
    if (span < 1) span = 1;
    if (span > 2) span = 2;

    for (int32_t dy = -span; dy <= span; ++dy) {
        for (int32_t dx = -span; dx <= span; ++dx) {
            auto it = m_grid.find(CellKey(cx0 + dx, cy0 + dy));
            if (it == m_grid.end()) continue;
            const auto& sl = it->second;
            for (uint32_t k = 0; k < sl.count; ++k) {
                const auto& n = m_nodes[(size_t)m_cellNodes[sl.offset + k]];
                if (std::fabs(n.z - pos.z) > 350.0f) continue;

                float ex = n.x - pos.x;
                float ey = n.y - pos.y;
                float longD = ex * fx + ey * fy;
                if (std::fabs(longD) > 3200.0f) continue;

                float latD = ex * rx + ey * ry;
                if (std::fabs(latD) > maxLateralScanCm) continue;

                float dot = n.dx * fx + n.dy * fy;
                if (std::fabs(dot) < 0.80f) continue;

                bool sameDir = (dot >= 0.0f);
                float rClear = (n.rightClearance > 100.0f) ? n.rightClearance : 240.0f;
                if (rClear < 160.0f) rClear = 160.0f;
                if (rClear > 380.0f) rClear = 380.0f;
                float halfLane = 180.0f;

                float lEdge = sameDir ? (latD - halfLane) : (latD - rClear);
                float rEdge = sameDir ? (latD + rClear) : (latD + halfLane);

                // Merge into existing lateral lane cluster if within 190 cm laterally
                int found = -1;
                for (int c = 0; c < clusterCount; ++c) {
                    if (std::fabs(clusters[(size_t)c].latCm - latD) < 190.0f) {
                        found = c;
                        break;
                    }
                }
                if (found >= 0) {
                    auto& cl = clusters[(size_t)found];
                    cl.latCm = 0.5f * (cl.latCm + latD);
                    cl.leftEdgeCm = (std::min)(cl.leftEdgeCm, lEdge);
                    cl.rightEdgeCm = (std::max)(cl.rightEdgeCm, rEdge);
                    if (sameDir) cl.sameDir = true;
                } else if (clusterCount < (int)clusters.size()) {
                    clusters[(size_t)clusterCount++] = LaneSample{ latD, lEdge, rEdge, sameDir };
                }
            }
        }
    }

    if (clusterCount == 0) return out;

    // Sort lane clusters left -> right so we can find the contiguous carriageway (stops at highway medians!)
    std::sort(clusters.begin(), clusters.begin() + clusterCount,
              [](const LaneSample& a, const LaneSample& b) { return a.latCm < b.latCm; });

    int anchor = 0;
    float bestAbsLat = std::fabs(clusters[0].latCm);
    for (int i = 1; i < clusterCount; ++i) {
        float al = std::fabs(clusters[(size_t)i].latCm);
        if (al < bestAbsLat) {
            bestAbsLat = al;
            anchor = i;
        }
    }

    // Expand across contiguous adjacent lanes (gap <= 520 cm; breaks cleanly at wide divided medians/frontage roads)
    int loIdx = anchor;
    while (loIdx > 0 && (clusters[(size_t)loIdx].latCm - clusters[(size_t)(loIdx - 1)].latCm) <= 520.0f) {
        --loIdx;
    }
    int hiIdx = anchor;
    while (hiIdx + 1 < clusterCount && (clusters[(size_t)(hiIdx + 1)].latCm - clusters[(size_t)hiIdx].latCm) <= 520.0f) {
        ++hiIdx;
    }

    float minL = clusters[(size_t)loIdx].leftEdgeCm;
    float maxR = clusters[(size_t)hiIdx].rightEdgeCm;
    int sameCnt = 0;
    for (int i = loIdx; i <= hiIdx; ++i) {
        minL = (std::min)(minL, clusters[(size_t)i].leftEdgeCm);
        maxR = (std::max)(maxR, clusters[(size_t)i].rightEdgeCm);
        if (clusters[(size_t)i].sameDir) ++sameCnt;
    }

    // Apply 80 cm (0.8 m) outer curb safety margin
    float safeL = minL + 80.0f;
    float safeR = maxR - 80.0f;
    if (safeL > -40.0f) safeL = -40.0f;
    if (safeR < 40.0f) safeR = 40.0f;
    if (safeL < -1500.0f) safeL = -1500.0f;
    if (safeR > 1500.0f) safeR = 1500.0f;

    out.minLeftCm = safeL;
    out.maxRightCm = safeR;
    out.totalLanes = (hiIdx - loIdx) + 1;
    out.sameDirLanes = (sameCnt > 0) ? sameCnt : 1;

    // Incorporate RoadMeta lane count/width when available (without shrinking multi-lane clusters)
    if (anchorNode >= 0) {
        uint32_t rid = m_nodes[(size_t)anchorNode].roadId;
        if (rid > 0 && rid < (uint32_t)m_roads.size()) {
            const auto& rm = m_roads[rid];
            int metaLanes = rm.numFwdLanes + rm.numBwdLanes;
            if (metaLanes > out.totalLanes) out.totalLanes = metaLanes;
        }
    }

    out.valid = true;
    return out;
}

void RoadGraph::HeapPush(float f, int32_t node) {
    if (m_heapSize >= (int)m_heap.size()) return;
    int i = m_heapSize++;
    m_heap[(size_t)i] = HeapItem{ f, node };
    while (i > 0) {
        int p = (i - 1) >> 1;
        if (m_heap[(size_t)p].f <= m_heap[(size_t)i].f) break;
        std::swap(m_heap[(size_t)p], m_heap[(size_t)i]);
        i = p;
    }
}

RoadGraph::HeapItem RoadGraph::HeapPop() {
    HeapItem top = m_heap[0];
    --m_heapSize;
    if (m_heapSize > 0) {
        m_heap[0] = m_heap[(size_t)m_heapSize];
        int i = 0;
        for (;;) {
            int l = (i << 1) + 1;
            int r = l + 1;
            int smallest = i;
            if (l < m_heapSize && m_heap[(size_t)l].f < m_heap[(size_t)smallest].f) smallest = l;
            if (r < m_heapSize && m_heap[(size_t)r].f < m_heap[(size_t)smallest].f) smallest = r;
            if (smallest == i) break;
            std::swap(m_heap[(size_t)i], m_heap[(size_t)smallest]);
            i = smallest;
        }
    }
    return top;
}

bool RoadGraph::FindPath(int32_t startNode, int32_t goalNode, bool allowReverse,
                         RoadPath& outPath, int maxExpansions, bool pavedOnly) {
    outPath.Clear();
    const int n = (int)m_nodes.size();
    if (n == 0 || startNode < 0 || startNode >= n || goalNode < 0 || goalNode >= n) return false;

    if (startNode == goalNode) {
        outPath.nodes[0] = startNode;
        outPath.count = 1;
        outPath.valid = true;
        return true;
    }

    EnsureScratch();
    ++m_curGen;
    if (m_curGen == 0) {
        std::fill(m_seenGen.begin(), m_seenGen.end(), 0);
        std::fill(m_closedGen.begin(), m_closedGen.end(), 0);
        m_curGen = 1;
    }
    const uint32_t gen = m_curGen;
    m_heapSize = 0;

    const bool startWasUnpaved = pavedOnly && !IsNodePaved(startNode);
    const auto& goal = m_nodes[(size_t)goalNode];
    auto heuristic = [&](int32_t idx) -> float {
        const auto& u = m_nodes[(size_t)idx];
        float dx = goal.x - u.x;
        float dy = goal.y - u.y;
        float dz = goal.z - u.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    };

    m_seenGen[(size_t)startNode] = gen;
    m_gScore[(size_t)startNode] = 0.0f;
    m_parent[(size_t)startNode] = -1;
    float h0 = heuristic(startNode);
    HeapPush(h0, startNode);

    int32_t bestClosest = startNode;
    float bestClosestH = h0;
    bool reachedGoal = false;
    int expanded = 0;

    auto relaxEdges = [&](int32_t u, const CompactEdge* edges, uint16_t cnt) {
        float gu = m_gScore[(size_t)u];
        bool uPaved = IsNodePaved(u);
        for (uint16_t i = 0; i < cnt; ++i) {
            if ((edges[i].flags & kEdgeFlagBlocked) != 0) continue; // P9: skip runtime-blocked edges
            int32_t v = edges[i].toNode;
            if (m_closedGen[(size_t)v] == gen) continue;

            float stepCost = edges[i].cost;
            if (!IsNodePaved(v)) {
                // Allow exiting if startNode itself is unpaved (or still on unpaved branch), else skip when pavedOnly!
                if (pavedOnly && (uPaved || !startWasUnpaved)) continue;
                stepCost *= 5.0f;
            }
            if ((edges[i].flags & kEdgeFlagUTurn) != 0) stepCost *= 1.45f;
            else if ((edges[i].flags & kEdgeFlagTurnTight) != 0) stepCost *= 1.15f;

            float ng = gu + stepCost;
            if (m_seenGen[(size_t)v] != gen || ng < m_gScore[(size_t)v]) {
                m_seenGen[(size_t)v] = gen;
                m_gScore[(size_t)v] = ng;
                m_parent[(size_t)v] = u;
                float hv = heuristic(v);
                if (hv < bestClosestH) {
                    bestClosestH = hv;
                    bestClosest = v;
                }
                HeapPush(ng + hv, v);
            }
        }
    };

    while (m_heapSize > 0 && expanded < maxExpansions) {
        HeapItem cur = HeapPop();
        int32_t u = cur.node;
        if (m_closedGen[(size_t)u] == gen) continue;
        m_closedGen[(size_t)u] = gen;

        if (u == goalNode) {
            reachedGoal = true;
            break;
        }
        ++expanded;

        const auto& nu = m_nodes[(size_t)u];
        if (nu.edgeCount > 0) {
            relaxEdges(u, m_edges.data() + nu.edgeOffset, nu.edgeCount);
        }
        if (allowReverse && nu.revEdgeCount > 0) {
            relaxEdges(u, m_revEdges.data() + nu.revEdgeOffset, nu.revEdgeCount);
        }
    }

    int32_t endNode = reachedGoal ? goalNode : bestClosest;
    if (endNode == startNode && !reachedGoal) return false;

    m_revChain.clear();
    int32_t cur = endNode;
    int guard = 0;
    while (cur >= 0 && guard < 2048) {
        m_revChain.push_back(cur);
        if (cur == startNode) break;
        cur = m_parent[(size_t)cur];
        ++guard;
    }

    // Copy forward from startNode up to kMaxWaypoints
    int total = (int)m_revChain.size();
    int take = (total < RoadPath::kMaxWaypoints) ? total : RoadPath::kMaxWaypoints;
    for (int i = 0; i < take; ++i) {
        outPath.nodes[(size_t)i] = m_revChain[(size_t)(total - 1 - i)];
    }
    outPath.count = take;
    outPath.cursor = (take > 1) ? 1 : 0;
    outPath.valid = (take > 0);
    return outPath.valid;
}

int32_t RoadGraph::PredictAheadNode(int32_t startNode, float fwdX, float fwdY, float lookaheadDistCm,
                                    bool allowReverse, bool pavedOnly) const {
    if (startNode < 0 || startNode >= (int32_t)m_nodes.size()) return -1;
    int32_t cur = startNode;
    float accum = 0.0f;
    float curFx = fwdX, curFy = fwdY;
    float fl = std::sqrt(curFx * curFx + curFy * curFy);
    if (fl > 1e-4f) { curFx /= fl; curFy /= fl; }
    else { curFx = m_nodes[(size_t)cur].dx; curFy = m_nodes[(size_t)cur].dy; }

    for (int step = 0; step < 32 && accum < lookaheadDistCm; ++step) {
        const auto& n = m_nodes[(size_t)cur];
        int32_t bestNext = -1;
        float bestDot = -2.0f;
        float bestDist = 0.0f;
        float bestDirX = curFx, bestDirY = curFy;

        auto scanList = [&](const CompactEdge* list, uint16_t cnt) {
            for (uint16_t i = 0; i < cnt; ++i) {
                const auto& e = list[i];
                if ((e.flags & kEdgeFlagBlocked) != 0) continue;
                if (pavedOnly && !IsNodePaved(e.toNode)) continue;
                const auto& nxt = m_nodes[(size_t)e.toNode];
                float ex = nxt.x - n.x;
                float ey = nxt.y - n.y;
                float el = std::sqrt(ex * ex + ey * ey);
                if (el < 1.0f) continue;
                float ux = ex / el, uy = ey / el;
                float dot = ux * curFx + uy * curFy;
                if (dot > bestDot) {
                    bestDot = dot;
                    bestNext = e.toNode;
                    bestDist = (e.distance > 1.0f) ? e.distance : el;
                    bestDirX = ux;
                    bestDirY = uy;
                }
            }
        };

        if (n.edgeCount > 0) scanList(m_edges.data() + n.edgeOffset, n.edgeCount);
        if (allowReverse && n.revEdgeCount > 0) scanList(m_revEdges.data() + n.revEdgeOffset, n.revEdgeCount);

        if (bestNext < 0 || bestDot < 0.25f) break;
        curFx = bestDirX;
        curFy = bestDirY;
        cur = bestNext;
        accum += bestDist;
    }
    return cur;
}

int RoadGraph::CollectAheadRoadPoints(Vec3 pos, float fwdX, float fwdY, float maxDistCm,
                                      Vec3* outPts, int maxPts, bool pavedOnly) const {
    if (!outPts || maxPts <= 0 || m_nodes.empty()) return 0;
    int32_t cur = FindNearestAlignedNode(pos, fwdX, fwdY, 5000.0f, 1200.0f, pavedOnly);
    if (cur < 0) cur = FindNearestNode(pos, 5000.0f, 3.0f, pavedOnly);
    if (cur < 0) return 0;

    float fl = std::sqrt(fwdX * fwdX + fwdY * fwdY);
    float curFx = (fl > 1e-4f) ? (fwdX / fl) : m_nodes[(size_t)cur].dx;
    float curFy = (fl > 1e-4f) ? (fwdY / fl) : m_nodes[(size_t)cur].dy;

    int count = 0;
    const auto& n0 = m_nodes[(size_t)cur];
    outPts[count++] = Vec3{ n0.x, n0.y, n0.z };
    float accum = 0.0f;

    for (int step = 0; step < 32 && count < maxPts && accum < maxDistCm; ++step) {
        const auto& n = m_nodes[(size_t)cur];
        int32_t bestNext = -1;
        float bestDot = -2.0f;
        float bestDist = 0.0f;
        float bestUx = curFx, bestUy = curFy;

        auto scanList = [&](const CompactEdge* list, uint16_t cnt) {
            for (uint16_t i = 0; i < cnt; ++i) {
                const auto& e = list[i];
                if ((e.flags & kEdgeFlagBlocked) != 0) continue;
                if (pavedOnly && !IsNodePaved(e.toNode)) continue;
                const auto& nxt = m_nodes[(size_t)e.toNode];
                float ex = nxt.x - n.x;
                float ey = nxt.y - n.y;
                float el = std::sqrt(ex * ex + ey * ey);
                if (el < 1.0f) continue;
                float ux = ex / el, uy = ey / el;
                float dot = ux * curFx + uy * curFy;
                if (dot > bestDot) {
                    bestDot = dot;
                    bestNext = e.toNode;
                    bestDist = (e.distance > 1.0f) ? e.distance : el;
                    bestUx = ux;
                    bestUy = uy;
                }
            }
        };

        if (n.edgeCount > 0) scanList(m_edges.data() + n.edgeOffset, n.edgeCount);
        if (n.revEdgeCount > 0) scanList(m_revEdges.data() + n.revEdgeOffset, n.revEdgeCount);

        if (bestNext < 0 || bestDot < 0.25f) break;
        const auto& nxt = m_nodes[(size_t)bestNext];
        outPts[count++] = Vec3{ nxt.x, nxt.y, nxt.z };
        curFx = bestUx;
        curFy = bestUy;
        cur = bestNext;
        accum += bestDist;
    }
    return count;
}

bool RoadGraph::IsJunctionPathVertex(int32_t prevNode, int32_t node, int32_t nextNode) const {
    const int32_t n = (int32_t)m_nodes.size();
    if (node < 0 || node >= n) return false;
    if (m_nodes[(size_t)node].crossroadId >= 0) return true;

    constexpr uint32_t kJunctionMask = kEdgeFlagCrossRoadTurn | kEdgeFlagTurnTight;
    auto hasJunctionEdge = [&](int32_t from, int32_t to) -> bool {
        if (from < 0 || from >= n || to < 0 || to >= n) return false;
        uint16_t fc = 0, rc = 0;
        const CompactEdge* fe = ForwardEdges(from, fc);
        for (uint16_t i = 0; i < fc; ++i) {
            if (fe[i].toNode == to && (fe[i].flags & kJunctionMask) != 0) return true;
        }
        const CompactEdge* re = ReverseEdges(from, rc);
        for (uint16_t i = 0; i < rc; ++i) {
            if (re[i].toNode == to && (re[i].flags & kJunctionMask) != 0) return true;
        }
        return false;
    };

    if (prevNode >= 0 && (hasJunctionEdge(prevNode, node) || hasJunctionEdge(node, prevNode))) return true;
    if (nextNode >= 0 && (hasJunctionEdge(node, nextNode) || hasJunctionEdge(nextNode, node))) return true;
    return false;
}

bool RoadGraph::IsOnRoadDeck(Vec3 pos, float maxDist2DCm, float maxDzCm,
                             bool pavedOnly, float maxLateralCm) const {
    if (m_nodes.empty()) return false;
    if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(pos.z)) return false;
    if (maxDist2DCm <= 0.0f || maxLateralCm <= 0.0f) return false;

    const float segR = maxDist2DCm + (std::max)(maxLateralCm, 650.0f) + 400.0f;
    const float segR2 = segR * segR;
    const float maxR2 = maxDist2DCm * maxDist2DCm;

    int32_t cx0 = (int32_t)std::floor(pos.x / kCellSizeCm);
    int32_t cy0 = (int32_t)std::floor(pos.y / kCellSizeCm);
    int32_t span = (int32_t)std::ceil(segR / kCellSizeCm);
    if (span < 1) span = 1;
    if (span > 4) span = 4;

    for (int32_t dy = -span; dy <= span; ++dy) {
        for (int32_t dx = -span; dx <= span; ++dx) {
            auto it = m_grid.find(CellKey(cx0 + dx, cy0 + dy));
            if (it == m_grid.end()) continue;
            const auto& sl = it->second;
            for (uint32_t k = 0; k < sl.count; ++k) {
                int32_t idx = m_cellNodes[sl.offset + k];
                if (pavedOnly && !IsNodePaved(idx)) continue;
                const auto& n = m_nodes[(size_t)idx];
                if (std::fabs(n.z - pos.z) > maxDzCm) continue;
                float ex = n.x - pos.x;
                float ey = n.y - pos.y;
                float nodeD2 = ex * ex + ey * ey;
                if (nodeD2 > segR2) continue;

                const float latLim = (n.crossroadId >= 0) ? (std::max)(maxLateralCm, 650.0f) : maxLateralCm;
                const float latLim2 = latLim * latLim;

                uint16_t fc = 0;
                const CompactEdge* fe = ForwardEdges(idx, fc);
                for (uint16_t ei = 0; ei < fc; ++ei) {
                    int32_t nxtIdx = fe[ei].toNode;
                    if (nxtIdx < 0 || nxtIdx >= (int32_t)m_nodes.size()) continue;
                    if (pavedOnly && !IsNodePaved(nxtIdx)) continue;
                    const auto& nxt = m_nodes[(size_t)nxtIdx];
                    if (std::fabs(nxt.z - pos.z) > maxDzCm) continue;

                    float abx = nxt.x - n.x;
                    float aby = nxt.y - n.y;
                    float ab2 = abx * abx + aby * aby;
                    float segDist2 = 1e30f;
                    if (ab2 > 1e-4f) {
                        float t = ((pos.x - n.x) * abx + (pos.y - n.y) * aby) / ab2;
                        if (t < 0.0f) t = 0.0f;
                        else if (t > 1.0f) t = 1.0f;
                        float px = n.x + t * abx - pos.x;
                        float py = n.y + t * aby - pos.y;
                        segDist2 = px * px + py * py;
                    } else {
                        segDist2 = nodeD2;
                    }
                    if (segDist2 <= latLim2) return true;
                }

                if (nodeD2 <= maxR2) {
                    float lat = std::fabs((pos.x - n.x) * n.rx + (pos.y - n.y) * n.ry);
                    float lng = std::fabs((pos.x - n.x) * n.dx + (pos.y - n.y) * n.dy);
                    if (lat <= latLim && lng <= maxDist2DCm) return true;
                }
            }
        }
    }
    return false;
}

bool RoadGraph::IsChordOnRoadDeck(Vec3 a, Vec3 b, bool pavedOnly) const {
    if (m_nodes.empty()) return true;
    float dx = b.x - a.x;
    float dy = b.y - a.y;
    float dist = std::hypot(dx, dy);
    if (dist < 100.0f) return true;
    if (dist < 1200.0f) {
        Vec3 mid{ a.x + dx * 0.5f, a.y + dy * 0.5f, a.z + (b.z - a.z) * 0.5f };
        return IsOnRoadDeck(mid, 1400.0f, 320.0f, pavedOnly, 420.0f);
    }
    static constexpr float kSamples[3] = { 0.25f, 0.50f, 0.75f };
    for (float t : kSamples) {
        Vec3 pt{ a.x + dx * t, a.y + dy * t, a.z + (b.z - a.z) * t };
        if (!IsOnRoadDeck(pt, 1400.0f, 320.0f, pavedOnly, 420.0f)) return false;
    }
    return true;
}

bool RoadGraph::ComputeOffroadMergePoint(Vec3 pos, Vec3& outMergeTarget, int32_t& outNode) const {
    int32_t nearest = FindNearestNode(pos, 15000.0f, 3.0f);
    if (nearest < 0) {
        outNode = -1;
        return false;
    }
    const auto& n = m_nodes[(size_t)nearest];
    outNode = nearest;
    // Project shallow +12 m forward along road spline so re-entry never hits guardrail head-on
    outMergeTarget = Vec3{
        n.x + n.dx * kShallowMergeAheadCm,
        n.y + n.dy * kShallowMergeAheadCm,
        n.z
    };
    return true;
}

int32_t RoadGraph::PickSafeRoadTeleportNode(Vec3 copPos, Vec3 playerPos, bool hasPlayer,
                                            const Vec3* occupiedPositions, int occupiedCount,
                                            const TeleportReservation* recentSpots, int recentCount,
                                            uint64_t nowMs, float maxRadiusCm,
                                            float minSeparationCm, bool pavedOnly) const {
    if (m_nodes.empty()) return -1;

    int32_t cx0 = (int32_t)std::floor(copPos.x / kCellSizeCm);
    int32_t cy0 = (int32_t)std::floor(copPos.y / kCellSizeCm);
    int32_t span = (int32_t)std::ceil(maxRadiusCm / kCellSizeCm);
    if (span < 1) span = 1;
    if (span > 3) span = 3;

    const float maxR2 = maxRadiusCm * maxRadiusCm;
    const float minSep2 = minSeparationCm * minSeparationCm;
    const float occSep2 = (minSeparationCm * 0.90f) * (minSeparationCm * 0.90f);
    const float playerMin2 = 1500.0f * 1500.0f;

    int32_t bestIdx = -1;
    float bestScore = maxR2;

    for (int32_t dy = -span; dy <= span; ++dy) {
        for (int32_t dx = -span; dx <= span; ++dx) {
            auto it = m_grid.find(CellKey(cx0 + dx, cy0 + dy));
            if (it == m_grid.end()) continue;
            const auto& sl = it->second;
            for (uint32_t k = 0; k < sl.count; ++k) {
                int32_t idx = m_cellNodes[sl.offset + k];
                if (pavedOnly && !IsNodePaved(idx)) continue;
                const auto& n = m_nodes[(size_t)idx];
                float ex = n.x - copPos.x;
                float ey = n.y - copPos.y;
                float ez = (n.z - copPos.z) * 1.5f;
                float d2 = ex * ex + ey * ey + ez * ez;
                if (d2 >= bestScore) continue;

                // 1. Reject spots within minSeparationCm of ANY teleport used in the past 10 seconds!
                bool blocked = false;
                for (int r = 0; r < recentCount; ++r) {
                    if (recentSpots[r].timestampMs == 0) continue;
                    if (nowMs >= recentSpots[r].timestampMs && (nowMs - recentSpots[r].timestampMs) < 10000ULL) {
                        float rx = n.x - recentSpots[r].pos.x;
                        float ry = n.y - recentSpots[r].pos.y;
                        if (rx * rx + ry * ry < minSep2) { blocked = true; break; }
                    }
                }
                if (blocked) continue;

                // 2. Reject spots currently occupied by any other Police AI unit
                for (int o = 0; o < occupiedCount; ++o) {
                    float ox = n.x - occupiedPositions[o].x;
                    float oy = n.y - occupiedPositions[o].y;
                    if (ox * ox + oy * oy < occSep2) { blocked = true; break; }
                }
                if (blocked) continue;

                // 3. Never teleport directly on top of the player
                if (hasPlayer) {
                    float px = n.x - playerPos.x;
                    float py = n.y - playerPos.y;
                    if (px * px + py * py < playerMin2) continue;
                }

                bestScore = d2;
                bestIdx = idx;
            }
        }
    }
    return bestIdx;
}

int32_t RoadGraph::PickPatrolNextNode(int32_t currentNode, uint32_t unitSeed) const {
    if (currentNode < 0 || currentNode >= (int32_t)m_nodes.size()) return -1;
    const auto& n = m_nodes[(size_t)currentNode];
    if (n.edgeCount == 0) return -1;
    if (n.edgeCount == 1) return m_edges[n.edgeOffset].toNode;

    // Prefer straightest continuation most of the time, occasionally taking clean branches using unitSeed
    int32_t straightBest = m_edges[n.edgeOffset].toNode;
    float bestDot = -2.0f;
    for (uint16_t i = 0; i < n.edgeCount; ++i) {
        const auto& nxt = m_nodes[(size_t)m_edges[n.edgeOffset + i].toNode];
        float dot = nxt.dx * n.dx + nxt.dy * n.dy;
        if (dot > bestDot) {
            bestDot = dot;
            straightBest = m_edges[n.edgeOffset + i].toNode;
        }
    }
    if ((unitSeed % 5u) != 0u) return straightBest;
    return m_edges[n.edgeOffset + (unitSeed % n.edgeCount)].toNode;
}

int RoadGraph::ExtendPathAhead(RoadPath& path, int minRemainingNodes, float minRemainingDistCm,
                               bool allowReverse, bool pavedOnly) const {
    if (!path.valid || path.count <= 0 || m_nodes.empty()) return 0;
    int curCursor = (path.cursor >= 0 && path.cursor < path.count) ? path.cursor : 0;

    float remDist = 0.0f;
    for (int i = curCursor; i + 1 < path.count; ++i) {
        const auto& a = m_nodes[(size_t)path.nodes[(size_t)i]];
        const auto& b = m_nodes[(size_t)path.nodes[(size_t)(i + 1)]];
        remDist += std::hypot(b.x - a.x, b.y - a.y);
    }

    float dirX = 1.0f, dirY = 0.0f;
    if (path.count >= 2) {
        const auto& p0 = m_nodes[(size_t)path.nodes[(size_t)(path.count - 2)]];
        const auto& p1 = m_nodes[(size_t)path.nodes[(size_t)(path.count - 1)]];
        float dx = p1.x - p0.x, dy = p1.y - p0.y;
        float dl = std::hypot(dx, dy);
        if (dl > 1.0f) { dirX = dx / dl; dirY = dy / dl; }
        else { dirX = p1.dx; dirY = p1.dy; }
    } else {
        const auto& p0 = m_nodes[(size_t)path.nodes[0]];
        dirX = p0.dx; dirY = p0.dy;
    }

    int added = 0;
    while ((path.count - curCursor < minRemainingNodes || remDist < minRemainingDistCm) &&
           path.count < RoadPath::kMaxWaypoints) {
        int32_t cur = path.nodes[(size_t)(path.count - 1)];
        const auto& n = m_nodes[(size_t)cur];
        int32_t bestNext = -1;
        float bestDot = 0.35f; // require smooth forward continuation
        float bestDist = 0.0f;
        float bestUx = dirX, bestUy = dirY;

        auto scanList = [&](const CompactEdge* list, uint16_t cnt) {
            for (uint16_t i = 0; i < cnt; ++i) {
                const auto& e = list[i];
                if ((e.flags & kEdgeFlagBlocked) != 0) continue;
                if (pavedOnly && !IsNodePaved(e.toNode)) continue;
                bool inPath = false;
                for (int k = 0; k < path.count; ++k) {
                    if (path.nodes[(size_t)k] == e.toNode) { inPath = true; break; }
                }
                if (inPath) continue;
                const auto& nxt = m_nodes[(size_t)e.toNode];
                float ex = nxt.x - n.x, ey = nxt.y - n.y;
                float el = std::hypot(ex, ey);
                if (el < 1.0f) continue;
                float ux = ex / el, uy = ey / el;
                float dot = ux * dirX + uy * dirY;
                if (dot > bestDot) {
                    bestDot = dot;
                    bestNext = e.toNode;
                    bestDist = el;
                    bestUx = ux;
                    bestUy = uy;
                }
            }
        };

        if (n.edgeCount > 0) scanList(m_edges.data() + n.edgeOffset, n.edgeCount);
        if (allowReverse && n.revEdgeCount > 0) scanList(m_revEdges.data() + n.revEdgeOffset, n.revEdgeCount);
        if (bestNext < 0) {
            // Fallback for 90-deg turns / T-junctions so lookahead braking still sees sharp corners
            bestDot = -0.25f;
            if (n.edgeCount > 0) scanList(m_edges.data() + n.edgeOffset, n.edgeCount);
            if (allowReverse && n.revEdgeCount > 0) scanList(m_revEdges.data() + n.revEdgeOffset, n.revEdgeCount);
        }
        if (bestNext < 0) break;

        path.nodes[(size_t)path.count++] = bestNext;
        dirX = bestUx;
        dirY = bestUy;
        remDist += bestDist;
        ++added;
    }
    return added;
}

bool RoadGraph::FindPathRobust(Vec3 startPos, float startFwdX, float startFwdY,
                               Vec3 goalPos, float goalFwdX, float goalFwdY,
                               bool alignStart, bool alignGoal, bool allowReverse,
                               RoadPath& outPath, int maxExpansions, bool pavedOnly) {
    outPath.Clear();
    if (m_nodes.empty()) return false;

    auto collectTopNodes = [&](Vec3 pos, float fx, float fy, bool aligned, float maxRadCm,
                               float hWeight, bool pOnly, bool preferAhead, int32_t outIds[3]) -> int {
        float scores[3]{ 1e30f, 1e30f, 1e30f };
        for (int i = 0; i < 3; ++i) outIds[i] = -1;
        int32_t cx0 = (int32_t)std::floor(pos.x / kCellSizeCm);
        int32_t cy0 = (int32_t)std::floor(pos.y / kCellSizeCm);
        int32_t span = (int32_t)std::ceil(maxRadCm / kCellSizeCm);
        if (span < 1) span = 1;
        if (span > 3) span = 3;
        const float maxR2 = maxRadCm * maxRadCm;

        for (int32_t dy = -span; dy <= span; ++dy) {
            for (int32_t dx = -span; dx <= span; ++dx) {
                auto it = m_grid.find(CellKey(cx0 + dx, cy0 + dy));
                if (it == m_grid.end()) continue;
                const auto& sl = it->second;
                for (uint32_t k = 0; k < sl.count; ++k) {
                    int32_t idx = m_cellNodes[sl.offset + k];
                    if (pOnly && !IsNodePaved(idx)) continue;
                    const auto& n = m_nodes[(size_t)idx];
                    float ex = n.x - pos.x, ey = n.y - pos.y, ez = (n.z - pos.z) * 3.0f;
                    float d2 = ex * ex + ey * ey + ez * ez;
                    if (d2 > maxR2) continue;
                    float sc = std::sqrt(d2);
                    if (aligned) {
                        float dot = n.dx * fx + n.dy * fy;
                        bool bidir = false;
                        if (n.roadId > 0 && n.roadId < (uint32_t)m_roads.size()) {
                            const auto& rm = m_roads[n.roadId];
                            bidir = (rm.numFwdLanes > 0 && rm.numBwdLanes > 0);
                        }
                        float alignErr = bidir ? ((1.0f - std::fabs(dot)) + (dot < 0.0f ? 0.15f : 0.0f)) : (1.0f - dot);
                        sc += alignErr * hWeight;
                        if (preferAhead && (ex * fx + ey * fy) < -100.0f) {
                            sc += 2500.0f; // prevent moving start from anchoring behind bumper
                        }
                    }
                    for (int slot = 0; slot < 3; ++slot) {
                        if (sc < scores[slot]) {
                            for (int sh = 2; sh > slot; --sh) {
                                scores[sh] = scores[sh - 1];
                                outIds[sh] = outIds[sh - 1];
                            }
                            scores[slot] = sc;
                            outIds[slot] = idx;
                            break;
                        }
                    }
                }
            }
        }
        int cnt = 0;
        for (int i = 0; i < 3; ++i) if (outIds[i] >= 0) ++cnt;
        return cnt;
    };

    int32_t starts[3]{ -1, -1, -1 };
    int32_t goals[3]{ -1, -1, -1 };
    int sCnt = collectTopNodes(startPos, startFwdX, startFwdY, alignStart, 8000.0f, 1500.0f, pavedOnly, alignStart, starts);
    if (sCnt == 0 && pavedOnly) {
        sCnt = collectTopNodes(startPos, startFwdX, startFwdY, false, 3500.0f, 0.0f, false, false, starts);
    }
    int gCnt = collectTopNodes(goalPos, goalFwdX, goalFwdY, alignGoal, 12000.0f, 1200.0f, pavedOnly, false, goals);
    if (gCnt == 0) {
        gCnt = collectTopNodes(goalPos, goalFwdX, goalFwdY, false, 30000.0f, 0.0f, pavedOnly, false, goals);
    }
    if (sCnt == 0 || gCnt == 0) return false;

    float directDistCm = std::hypot(goalPos.x - startPos.x, goalPos.y - startPos.y);
    RoadPath bestPath{};
    float bestEndDist = 1e30f;

    for (int si = 0; si < sCnt; ++si) {
        for (int gi = 0; gi < gCnt; ++gi) {
            RoadPath cand{};
            if (!FindPath(starts[si], goals[gi], allowReverse, cand, maxExpansions, pavedOnly)) continue;
            const auto& tail = m_nodes[(size_t)cand.nodes[(size_t)(cand.count - 1)]];
            float endDist = std::hypot(tail.x - goalPos.x, tail.y - goalPos.y);
            if (!bestPath.valid || (cand.count > 2 && bestPath.count <= 2) ||
                ((cand.count > 2 || bestPath.count <= 2) && endDist < bestEndDist - 500.0f)) {
                bestPath = cand;
                bestEndDist = endDist;
            }
            if (bestPath.valid && (bestPath.count > 2 || directDistCm <= 4000.0f) && bestEndDist < 2500.0f) {
                si = sCnt;
                break;
            }
        }
    }
    if (!bestPath.valid) return false;
    outPath = bestPath;
    ExtendPathAhead(outPath, 4, 18000.0f, allowReverse, pavedOnly);
    return true;
}

int RoadGraph::SubdivideHermitePath(const int32_t* nodeIndices, int nodeCount,
                                    Vec3* outPts, uint8_t* outJunc, int maxOutPts,
                                    float maxSegLenCm) const {
    if (!nodeIndices || nodeCount <= 0 || !outPts || maxOutPts <= 0 || m_nodes.empty()) return 0;
    int outCnt = 0;

    for (int i = 0; i < nodeCount && outCnt < maxOutPts; ++i) {
        int32_t idx0 = nodeIndices[i];
        if (idx0 < 0 || idx0 >= (int32_t)m_nodes.size()) continue;
        const auto& n0 = m_nodes[(size_t)idx0];
        outPts[outCnt] = Vec3{ n0.x, n0.y, n0.z };
        if (outJunc) {
            int32_t prevN = (i > 0) ? nodeIndices[i - 1] : -1;
            int32_t nextN = (i + 1 < nodeCount) ? nodeIndices[i + 1] : -1;
            outJunc[outCnt] = IsJunctionPathVertex(prevN, idx0, nextN) ? 1 : 0;
        }
        ++outCnt;

        if (i + 1 >= nodeCount) break;
        int32_t idx1 = nodeIndices[i + 1];
        if (idx1 < 0 || idx1 >= (int32_t)m_nodes.size()) continue;
        const auto& n1 = m_nodes[(size_t)idx1];

        float chX = n1.x - n0.x, chY = n1.y - n0.y;
        float segLen = std::hypot(chX, chY);
        if (segLen <= 1600.0f) continue;

        float stepCm = (maxSegLenCm >= 400.0f) ? maxSegLenCm : 1000.0f;
        int steps = (int)std::ceil(segLen / stepCm);
        if (steps < 2) steps = 2;
        if (steps > 6) steps = 6;
        if (outCnt + steps >= maxOutPts) continue;

        float ux = chX / segLen, uy = chY / segLen;
        float t0x = n0.dx, t0y = n0.dy;
        float t0Len = std::hypot(t0x, t0y);
        if (t0Len > 0.1f) { t0x /= t0Len; t0y /= t0Len; } else { t0x = ux; t0y = uy; }
        if (t0x * ux + t0y * uy < 0.0f) { t0x = -t0x; t0y = -t0y; }

        float t1x = n1.dx, t1y = n1.dy;
        float t1Len = std::hypot(t1x, t1y);
        if (t1Len > 0.1f) { t1x /= t1Len; t1y /= t1Len; } else { t1x = ux; t1y = uy; }
        if (t1x * ux + t1y * uy < 0.0f) { t1x = -t1x; t1y = -t1y; }

        float tanDot = t0x * t1x + t0y * t1y;
        float tanScale = (tanDot < 0.30f) ? (0.15f * segLen) : (0.35f * segLen);
        float m0x = t0x * tanScale, m0y = t0y * tanScale;
        float m1x = t1x * tanScale, m1y = t1y * tanScale;

        for (int s = 1; s < steps && outCnt < maxOutPts; ++s) {
            float u = (float)s / (float)steps;
            float u2 = u * u;
            float u3 = u2 * u;
            float h00 = 2.0f * u3 - 3.0f * u2 + 1.0f;
            float h10 = u3 - 2.0f * u2 + u;
            float h01 = -2.0f * u3 + 3.0f * u2;
            float h11 = u3 - u2;
            outPts[outCnt] = Vec3{
                h00 * n0.x + h10 * m0x + h01 * n1.x + h11 * m1x,
                h00 * n0.y + h10 * m0y + h01 * n1.y + h11 * m1y,
                n0.z + (n1.z - n0.z) * u
            };
            if (outJunc) outJunc[outCnt] = 0;
            ++outCnt;
        }
    }
    return outCnt;
}

} // namespace ai
