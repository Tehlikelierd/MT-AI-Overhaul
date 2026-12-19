#include "../src/driving_hook.h"
#include "../src/canvas_hud.h"
#include "../src/trace_logger.h"
#include "../src/road_graph.h"
#include "../src/offroad_nav.h"
#include "../src/suspect_learner.h"
#include "../src/pursuit_director.h"
#include "../src/police_driver.h"
#include "../src/driving_debugger.h"
#include <windows.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

static int g_checks = 0;
static int g_failed = 0;

static void Check(bool cond, const char* name) {
    ++g_checks;
    if (cond) {
        std::printf("  %-62s ok\n", name);
    } else {
        ++g_failed;
        std::printf("  %-62s FAIL\n", name);
    }
}

static void TestVehicleDispatcher() {
    using namespace ai;

    {
        ClassificationInput in{};
        in.hasVehicle = false;
        in.isPoliceAIController = true;
        Check(ClassifyVehicleFlags(in) == VehicleCategory::Unknown, "null vehicle classifies as Unknown");
    }
    {
        ClassificationInput in{};
        in.hasVehicle = true;
        in.isPoliceAIController = true;
        in.hasPoliceComponent = true;
        Check(ClassifyVehicleFlags(in) == VehicleCategory::PoliceAI, "MTPoliceVehicleAIController classifies as PoliceAI");
    }
    {
        ClassificationInput in{};
        in.hasVehicle = true;
        in.isPlayerController = true;
        in.hasPoliceComponent = true;
        Check(ClassifyVehicleFlags(in) == VehicleCategory::PlayerAutopilot, "player driving police vehicle is NEVER PoliceAI");
    }
    {
        ClassificationInput in{};
        in.hasVehicle = true;
        in.isVehicleAIController = true;
        in.hasPoliceComponent = true;
        Check(ClassifyVehicleFlags(in) == VehicleCategory::PoliceAI, "VehicleAIController + PoliceComponent classifies as PoliceAI");
    }
    {
        ClassificationInput in{};
        in.hasVehicle = true;
        in.isVehicleAIController = true;
        in.hasPoliceComponent = false;
        Check(ClassifyVehicleFlags(in) == VehicleCategory::CivilianAI, "civilian VehicleAIController classifies as CivilianAI");
    }
    {
        ClassificationInput in{};
        in.hasVehicle = true;
        Check(ClassifyVehicleFlags(in) == VehicleCategory::Unknown, "unpossessed vehicle classifies as Unknown");
    }
}

static void TestDetourEncoding() {
    using namespace ai;

    uint8_t jmp[14]{};
    const uint64_t dst = 0x00007FF812345678ULL;
    BuildAbsJump14(jmp, dst);

    Check(jmp[0] == 0xFF && jmp[1] == 0x25 && jmp[2] == 0 && jmp[3] == 0 && jmp[4] == 0 && jmp[5] == 0,
          "BuildAbsJump14 encodes FF 25 00 00 00 00 opcode");

    uint64_t decoded = 0;
    std::memcpy(&decoded, jmp + 6, sizeof(decoded));
    Check(decoded == dst, "BuildAbsJump14 encodes exact 64-bit target address");

    const uint8_t origPrologue[15] = {
        0x48, 0x8B, 0xC4, 0x48, 0x89, 0x58, 0x10, 0x48,
        0x89, 0x68, 0x18, 0x48, 0x89, 0x70, 0x20
    };
    const uint64_t resumeAddr = 0x00000001456C0B8FULL;
    uint8_t tramp[29]{};
    BuildTrampolineBytes(tramp, origPrologue, resumeAddr);

    Check(std::memcmp(tramp, origPrologue, 15) == 0, "BuildTrampolineBytes preserves all 15 prologue bytes");
    Check(tramp[15] == 0xFF && tramp[16] == 0x25, "BuildTrampolineBytes appends absolute jump after prologue");
    uint64_t decodedResume = 0;
    std::memcpy(&decodedResume, tramp + 21, sizeof(decodedResume));
    Check(decodedResume == resumeAddr, "BuildTrampolineBytes encodes exact resume address (target+15)");

    const uint8_t hudPrologue[19] = {
        0x40, 0x53, 0x48, 0x81, 0xEC, 0x90, 0x00, 0x00, 0x00,
        0x48, 0x8B, 0xD9, 0x48, 0x81, 0xC1, 0x30, 0x03, 0x00, 0x00
    };
    const uint64_t hudResume = 0x0000000144055D13ULL;
    uint8_t hudTramp[19 + 14]{};
    BuildTrampolineBytesN(hudTramp, hudPrologue, 19, hudResume);
    Check(std::memcmp(hudTramp, hudPrologue, 19) == 0, "BuildTrampolineBytesN preserves all 19 AHUD::DrawHUD bytes");
    uint64_t decodedHudResume = 0;
    std::memcpy(&decodedHudResume, hudTramp + 19 + 6, sizeof(decodedHudResume));
    Check(decodedHudResume == hudResume, "BuildTrampolineBytesN encodes exact resume address (target+19)");
}

static void TestTraceRingBuffer() {
    using namespace ai;

    TraceRingBuffer ring;
    char out[TraceRingBuffer::kMaxLine]{};

    Check(!ring.Pop(out, sizeof(out)), "empty TraceRingBuffer returns false on Pop");
    Check(ring.Push("line-1") && ring.Push("line-2"), "TraceRingBuffer accepts pushes");
    Check(ring.Pop(out, sizeof(out)) && std::strcmp(out, "line-1") == 0, "TraceRingBuffer FIFO pop #1");
    Check(ring.Pop(out, sizeof(out)) && std::strcmp(out, "line-2") == 0, "TraceRingBuffer FIFO pop #2");
    Check(!ring.Pop(out, sizeof(out)), "TraceRingBuffer empty after draining");

    std::string huge(500, 'X');
    Check(ring.Push(huge.c_str()), "TraceRingBuffer accepts oversized line safely");
    Check(ring.Pop(out, sizeof(out)) && std::strlen(out) == TraceRingBuffer::kMaxLine - 1,
          "TraceRingBuffer safely truncates oversized line with NUL");

    bool allPushed = true;
    for (size_t i = 0; i < TraceRingBuffer::kCapacity; ++i) {
        char tmp[32];
        std::snprintf(tmp, sizeof(tmp), "msg-%zu", i);
        if (!ring.Push(tmp)) allPushed = false;
    }
    Check(allPushed, "TraceRingBuffer fills to exact kCapacity");
    Check(!ring.Push("overflow-msg") && ring.DroppedCount() == 1,
          "TraceRingBuffer drops cleanly when full and increments dropped count");

    size_t popped = 0;
    while (ring.Pop(out, sizeof(out))) ++popped;
    Check(popped == TraceRingBuffer::kCapacity, "TraceRingBuffer drains all kCapacity entries cleanly");
    Check(ring.Push("after-drain") && ring.Pop(out, sizeof(out)) && std::strcmp(out, "after-drain") == 0,
          "TraceRingBuffer recovers cleanly after full-buffer drain");
}

static void TestRoadGraphAStar() {
    using namespace ai;

    // Build a synthetic directed road graph:
    //   0 -> 1 -> 2 -> 3 (straight highway along +X, 1000 cm spacing)
    //   0 -> 4 -> 3      (longer detour via Y=+2000, cost 5000)
    //   Node 5: overpass directly above node 1 at Z=+700
    std::vector<RawRoadNode> raw(6);
    for (int i = 0; i < 4; ++i) {
        raw[i].pos = Vec3{ i * 1000.0f, 0.0f, 0.0f };
        raw[i].dir = Vec3{ 1.0f, 0.0f, 0.0f };
        raw[i].right = Vec3{ 0.0f, 1.0f, 0.0f };
        raw[i].speedLimit = 80.0f; // kph
        if (i < 3) raw[i].edges.push_back(RawRoadEdge{ i + 1, 1000.0f, 1000.0f, 0 });
    }
    raw[4].pos = Vec3{ 1500.0f, 2000.0f, 0.0f };
    raw[4].dir = Vec3{ 1.0f, 0.0f, 0.0f };
    raw[0].edges.push_back(RawRoadEdge{ 4, 2500.0f, 2500.0f, 0 });
    raw[4].edges.push_back(RawRoadEdge{ 3, 2500.0f, 2500.0f, 0 });

    // Overpass node 5 directly above node 1
    raw[5].pos = Vec3{ 1000.0f, 0.0f, 700.0f };
    raw[5].dir = Vec3{ 0.0f, 1.0f, 0.0f };

    RoadGraph g;
    Check(g.BuildFromRaw(raw) && g.NodeCount() == 6, "RoadGraph builds 6 nodes cleanly");

    // Shortest forward path 0 -> 3 should pick 0->1->2->3 (cost 3000) over 0->4->3 (cost 5000)
    RoadPath path{};
    Check(g.FindPath(0, 3, false, path) && path.count == 4 && path.nodes[0] == 0 &&
          path.nodes[1] == 1 && path.nodes[2] == 2 && path.nodes[3] == 3,
          "RoadGraph A* finds shortest forward path 0->1->2->3");

    // Reverse path 3 -> 0: blocked when allowReverse=false, succeeds via 1.35x reverse edges when true
    RoadPath revBlocked{};
    Check(!g.FindPath(3, 0, false, revBlocked), "RoadGraph A* blocks reverse traversal when allowReverse=false");

    RoadPath revAllowed{};
    Check(g.FindPath(3, 0, true, revAllowed) && revAllowed.count == 4 &&
          revAllowed.nodes[0] == 3 && revAllowed.nodes[3] == 0,
          "RoadGraph A* uses 1.35x reverse edges when allowReverse=true");

    // Z-aware spatial hash distinguishes ground node 1 (Z=0) from overpass node 5 (Z=700)
    Check(g.FindNearestNode(Vec3{ 1020.0f, 10.0f, 20.0f }) == 1,
          "Z-aware spatial hash snaps ground query to underpass node 1");
    Check(g.FindNearestNode(Vec3{ 1020.0f, 10.0f, 680.0f }) == 5,
          "Z-aware spatial hash snaps elevated query to overpass node 5");

    // PredictAheadNode walks forward ~2200 cm from node 0 -> lands on node 3
    Check(g.PredictAheadNode(0, 1.0f, 0.0f, 2200.0f) == 3,
          "PredictAheadNode walks forward spline accurately");

    // Shallow +12 m offroad merge point (15 m south of node 1 -> nearest is node 1 at (1000,0,0))
    Vec3 mergePt{};
    int32_t mergeNode = -1;
    Check(g.ComputeOffroadMergePoint(Vec3{ 1000.0f, -1500.0f, 0.0f }, mergePt, mergeNode) &&
          mergeNode == 1 && std::fabs(mergePt.x - 2200.0f) < 5.0f && std::fabs(mergePt.y) < 5.0f,
          "ComputeOffroadMergePoint projects +12m shallow merge along road");

    // Segment curvature on reverse path 3->2->1->0 is ~0 rad/m (immune to opposite node.dx!)
    Check(g.ComputePathSegmentCurvature(revAllowed, 0, 4) < 0.001f,
          "Segment curvature is ~0 on straight reverse path (no false 180-deg spike)");

    // Anti-dive replan validator rejects 1-node degenerate paths and instant-backward highway snaps
    RoadPath degen{};
    degen.valid = true; degen.count = 1; degen.nodes[0] = 0;
    Check(!IsReplanPathUsable(g, degen, Vec3{ 0, 0, 0 }, 1.0f, 0.0f, 1500.0f),
          "IsReplanPathUsable rejects degenerate 1-node paths");
    Check(!IsReplanPathUsable(g, revAllowed, Vec3{ 2800.0f, 0.0f, 0.0f }, 1.0f, 0.0f, 1800.0f),
          "IsReplanPathUsable rejects backward-pointing replan at highway speed");
    Check(IsReplanPathUsable(g, path, Vec3{ 0.0f, 0.0f, 0.0f }, 1.0f, 0.0f, 1800.0f),
          "IsReplanPathUsable accepts clean forward multi-node path");
}

static void TestSteeringStabilityHighSpeed() {
    using namespace ai;

    // Simulate a vehicle at 3200 cm/s (115 kph) starting 250 cm right of centerline (y = +250)
    // using a kinematic bicycle model over 180 ticks (3.0 s @ 60 Hz).
    float x = 0.0f, y = 250.0f, yaw = 0.0f;
    float yawRate = 0.0f, prevSteer = 0.0f;
    const float speed = 3200.0f;
    const float wheelbase = 270.0f;
    const float dt = 1.0f / 60.0f;
    float maxAbsSteer = 0.0f;
    int zeroCrossings = 0;
    float prevY = y;

    for (int step = 0; step < 180; ++step) {
        float fwdX = std::cos(yaw), fwdY = std::sin(yaw);
        float rightX = -fwdY, rightY = fwdX;

        SteerInput in{};
        in.pos = Vec3{ x, y, 0.0f };
        in.fwdX = fwdX; in.fwdY = fwdY;
        in.rightX = rightX; in.rightY = rightY;
        in.speedCmS = speed;
        in.yawRateRadS = yawRate;
        in.aimPoint = Vec3{ x + 2200.0f, 0.0f, 0.0f }; // 22 m lookahead on centerline
        in.roadTangentX = 1.0f; in.roadTangentY = 0.0f;
        in.hasRoadTangent = true;
        in.crossTrackErrCm = y;
        in.prevSteer = prevSteer;
        in.dt = dt;

        float steer = ComputeStanleyPurePursuitSteer(in);
        prevSteer = steer;
        if (std::fabs(steer) > maxAbsSteer) maxAbsSteer = std::fabs(steer);

        float wheelAngle = steer * 0.62f;
        float nextYawRate = (speed / wheelbase) * std::tan(wheelAngle);
        // Smooth yaw inertia like real tires
        yawRate = 0.72f * yawRate + 0.28f * nextYawRate;
        yaw += yawRate * dt;
        x += std::cos(yaw) * speed * dt;
        y += std::sin(yaw) * speed * dt;

        if ((prevY > 5.0f && y < -5.0f) || (prevY < -5.0f && y > 5.0f)) ++zeroCrossings;
        prevY = y;
    }

    Check(std::fabs(y) < 35.0f, "High-speed (3200 cm/s) steering converges within 35 cm of centerline");
    Check(std::fabs(yawRate) < 0.08f, "High-speed yaw-rate PD damps cleanly (< 0.08 rad/s)");
    Check(maxAbsSteer <= 0.60f, "High-speed steer clamp prevents highway snap-spin (<= 0.60)");
    Check(zeroCrossings <= 2, "High-speed lane convergence has zero slaloming oscillation");
}

static void TestLongitudinalAndWhiskers() {
    using namespace ai;

    // 1. Exhaustive ZERO BRAKE_FIGHT invariant sweep
    bool anyBrakeFight = false;
    for (float spd = 0.0f; spd <= 4500.0f; spd += 500.0f) {
        for (float tgt = 0.0f; tgt <= 4500.0f; tgt += 750.0f) {
            for (float curv : { 0.0f, 0.01f, 0.04f }) {
                LongiInput in{};
                in.speedCmS = spd;
                in.fwdSpeedCmS = spd;
                in.targetSpeedCmS = tgt;
                in.roadCurvatureRadPerM = curv;
                in.gear = 2;
                in.pursuit = true;
                LongiOutput out = ComputeLongitudinalControl(in);
                if (out.throttle > 0.01f && out.brake > 0.01f) anyBrakeFight = true;
                if (out.handBrake > 0.01f) anyBrakeFight = true;
            }
        }
    }
    Check(!anyBrakeFight, "Longitudinal PID guarantees ZERO BRAKE_FIGHT and HandBrake=0");

    // 2. Shift-friendly mid-upshift protection (raw Neutral gear==1 while moving)
    {
        LongiInput in{};
        in.speedCmS = 900.0f;
        in.fwdSpeedCmS = 900.0f;
        in.targetSpeedCmS = 3500.0f;
        in.gear = 1;           // Motor Town raw Neutral (0=R, 1=N, 2=1st)
        in.neutralGear = 1;
        in.neutralPersistSec = 0.15f;
        in.pursuit = true;
        LongiOutput out = ComputeLongitudinalControl(in);
        Check(out.desiredGear == -1 && out.throttle > 0.20f && out.brake == 0.0f,
              "Mid-shift Neutral preserves throttle grace without money-shifting to 1st");
    }

    // 3. Stationary Neutral requests raw 1st gear (2) cleanly (and persistent Neutral recovers!)
    {
        LongiInput in{};
        in.speedCmS = 10.0f;
        in.fwdSpeedCmS = 10.0f;
        in.targetSpeedCmS = 2000.0f;
        in.gear = 1;
        in.neutralGear = 1;
        LongiOutput out = ComputeLongitudinalControl(in);
        Check(out.desiredGear == 2, "Stationary Neutral (1) requests Motor Town 1st gear (2)");

        in.speedCmS = 150.0f;
        in.neutralPersistSec = 0.70f;
        out = ComputeLongitudinalControl(in);
        Check(out.desiredGear == 2, "Stuck Neutral (>0.55s) recovers to 1st gear (2)");
    }

    // 4. Reverse maneuver shifts to raw Reverse (0) and applies throttle once engaged
    {
        LongiInput in{};
        in.speedCmS = 0.0f;
        in.fwdSpeedCmS = 0.0f;
        in.gear = 2; // currently in 1st
        in.neutralGear = 1;
        in.reversing = true;
        LongiOutput out = ComputeLongitudinalControl(in);
        Check(out.desiredGear == 0, "UTurnReverse requests Motor Town raw Reverse gear (0)");

        in.gear = 0; // Reverse now engaged
        out = ComputeLongitudinalControl(in);
        Check(out.desiredGear == -1 && out.throttle > 0.45f && out.brake == 0.0f,
              "UTurnReverse accelerates cleanly once raw Reverse (0) is engaged");

        // Multi-reverse truck (neutralGear = 2 -> R=1, N=2, 1st=3)
        in.neutralGear = 2;
        in.gear = 3;
        out = ComputeLongitudinalControl(in);
        Check(out.desiredGear == 1, "Multi-reverse truck maps Reverse to neutralGear-1 (1)");
        in.reversing = false;
        in.gear = 2;
        out = ComputeLongitudinalControl(in);
        Check(out.desiredGear == 3, "Multi-reverse truck maps 1st gear to neutralGear+1 (3)");
    }

    // 5. Sharp curve speed cap triggers braking from high speed
    {
        LongiInput in{};
        in.speedCmS = 3200.0f;
        in.fwdSpeedCmS = 3200.0f;
        in.targetSpeedCmS = 4500.0f;
        in.roadCurvatureRadPerM = 0.035f; // sharp ~28m radius curve
        in.gear = 5; // 4th gear (neutral=1 + 4)
        in.neutralGear = 1;
        in.pursuit = true;
        LongiOutput out = ComputeLongitudinalControl(in);
        Check(out.effectiveTargetSpeedCmS < 1600.0f && out.brake > 0.3f && out.throttle == 0.0f,
              "Curvature speed cap brakes cleanly before sharp corners");
    }

    // 5. Whisker avoidance: center blocked, right open -> positive bypass bias
    {
        WhiskerState w{};
        w.distCm = { 850.0f, 600.0f, 1e6f, 500.0f, 1e6f };
        w.maxRangeCm = 2000.0f;
        auto res = SolveWhiskerAvoidance(w);
        Check(res.canBypass && res.lateralBiasCm > 100.0f && res.newPreferredSide == +1,
              "Whiskers steer smoothly right around parked obstacle when right is open");
    }

    // 6. Whisker avoidance: all front rays blocked -> cannot bypass
    {
        WhiskerState w{};
        w.distCm = { 500.0f, 450.0f, 450.0f, 400.0f, 400.0f };
        w.maxRangeCm = 2000.0f;
        auto res = SolveWhiskerAvoidance(w);
        Check(!res.canBypass && res.hitCount == 5,
              "Whiskers report cannot-bypass when all front lanes are blocked");
    }
}

static void TestSwarmCoordinator() {
    using namespace ai;

    auto makeUnits4 = []() {
        std::array<SwarmUnitInput, 4> u{};
        u[0] = SwarmUnitInput{ 0x101, Vec3{ 0, 0, 0 }, 1200.0f, true, 800.0f, 40.0f, 0.002f };
        u[1] = SwarmUnitInput{ 0x102, Vec3{ 0, 0, 0 }, 1800.0f, true, 0.0f, -240.0f, 0.002f };
        u[2] = SwarmUnitInput{ 0x103, Vec3{ 0, 0, 0 }, 2200.0f, true, 0.0f, +240.0f, 0.002f };
        u[3] = SwarmUnitInput{ 0x104, Vec3{ 0, 0, 0 }, 3000.0f, false, -700.0f, 0.0f, 0.002f };
        return u;
    };

    // 1. Entry gating: < 3 cops, Heat < 2, <= 60 kph, or lowSpeedBoxActive refuses Swarm
    {
        auto u = makeUnits4();
        SwarmCoordInput in{};
        in.enabled = true; in.heat = 2; in.playerSpeedKph = 95.0f; in.dt = 0.1f;

        SwarmState st{};
        UpdateSwarmCoordinator(st, in, u.data(), 1);
        Check(st.stage == SwarmStage::None, "Swarm refuses entry with < 2 cops");

        in.heat = 1;
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        Check(st.stage == SwarmStage::None, "Swarm refuses entry when Heat < 2");

        in.heat = 2; in.playerSpeedKph = 60.0f;
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        Check(st.stage == SwarmStage::None, "Swarm refuses entry when playerSpeedKph <= 60");

        in.playerSpeedKph = 95.0f; in.lowSpeedBoxActive = true;
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        Check(st.stage == SwarmStage::None, "Swarm refuses entry when lowSpeedBoxActive is true");
    }

    // 2. Valid entry assigns SwarmFront/Left/Right (+ optional SwarmRear) in Forming
    {
        auto u = makeUnits4();
        SwarmCoordInput in{};
        in.enabled = true; in.heat = 2; in.playerSpeedKph = 95.0f; in.dt = 0.1f;

        SwarmState st{};
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        Check(st.stage == SwarmStage::Forming &&
              st.frontUnit == 0x101 && st.leftUnit == 0x102 &&
              st.rightUnit == 0x103 && st.rearUnit == 0x104 &&
              st.assignmentCount == 4 &&
              st.assignments[0].slot == SwarmSlot::Front &&
              st.assignments[1].slot == SwarmSlot::Left &&
              st.assignments[2].slot == SwarmSlot::Right &&
              st.assignments[3].slot == SwarmSlot::Rear,
              "Swarm enters Forming and assigns Front/Left/Right/Rear slots");
    }

    // 3. Progression Forming -> BrakeSlam -> FullStopHold -> Done with [90, 120] cooldown
    {
        auto u = makeUnits4();

        SwarmCoordInput in{};
        in.enabled = true; in.heat = 3; in.playerSpeedKph = 110.0f; in.dt = 0.1f;
        in.cooldownOverrideSec = -1.0f;

        SwarmState st{};
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        Check(st.stage == SwarmStage::Forming && st.frontUnit == 0x101,
              "Swarm progression starts in Forming");

        // Flankers close in to box doors; sharp curve on SwarmFront (>= 0.011 rad/m) refuses BrakeSlam
        u[1].distToPlayerCm = 450.0f;
        u[2].distToPlayerCm = 480.0f;
        u[3].distToPlayerCm = 900.0f;
        u[0].upcomingCurvatureRadPerM = 0.012f;
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        Check(st.stage == SwarmStage::Forming,
              "Swarm refuses BrakeSlam when SwarmFront upcomingCurvature >= 0.011");

        // Straight road + planted front + door boxed -> BrakeSlam
        u[0].upcomingCurvatureRadPerM = 0.002f;
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        Check(st.stage == SwarmStage::BrakeSlam,
              "Swarm transitions Forming -> BrakeSlam on straight road");

        // Player slowed < 10 kph with close cop -> FullStopHold
        in.playerSpeedKph = 7.0f;
        u[0].distToPlayerCm = 650.0f;
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        Check(st.stage == SwarmStage::FullStopHold && st.hasRearBlocker,
              "Swarm transitions BrakeSlam -> FullStopHold when player stopped");

        // Done -> None + random cooldown in [90.0, 120.0]
        st.stage = SwarmStage::Done;
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        Check(st.stage == SwarmStage::None && st.assignmentCount == 0 &&
              st.cooldownSec >= 90.0f && st.cooldownSec <= 120.0f,
              "Swarm Done resets state and sets [90, 120]s random cooldown");
    }

    // 4. 18s Forming timeout / curve abort sets [90, 120]s cooldown
    {
        auto u = makeUnits4();
        u[0].upcomingCurvatureRadPerM = 0.015f; // blocks BrakeSlam throughout
        u[1].distToPlayerCm = 450.0f;
        SwarmCoordInput in{};
        in.enabled = true; in.heat = 3; in.playerSpeedKph = 100.0f; in.dt = 0.2f;
        in.cooldownOverrideSec = -1.0f;

        SwarmState st{};
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        for (int i = 0; i < 91; ++i) {
            UpdateSwarmCoordinator(st, in, u.data(), 4);
        }
        Check(st.stage == SwarmStage::None &&
              st.cooldownSec >= 14.0f && st.cooldownSec <= 16.0f,
              "Swarm 18s Forming curve timeout aborts with 15s short retry cooldown");
    }

    // 5. Paved-to-offroad continuation keeps swarmOffroadAllowed true mid-Swarm
    {
        auto u = makeUnits4();
        SwarmCoordInput in{};
        in.enabled = true; in.heat = 2; in.playerSpeedKph = 95.0f;
        in.playerOffroad = false; in.dt = 0.1f;

        SwarmState st{};
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        bool initiallyPaved = (st.stage == SwarmStage::Forming && !st.swarmOffroadAllowed);

        in.playerOffroad = true;
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        bool enabledOffroad = st.swarmOffroadAllowed;

        in.playerOffroad = false;
        UpdateSwarmCoordinator(st, in, u.data(), 4);
        Check(initiallyPaved && enabledOffroad && !st.swarmOffroadAllowed &&
              st.stage == SwarmStage::Forming,
              "Swarm clears swarmOffroadAllowed immediately when player returns to paved road");
    }
}

static void TestBustMeterAndSuspectLearner() {
    using namespace ai;

    // 1. Bust Meter build, multi-cop speedup, escape decay, and 100% trigger
    {
        BustMeterState bm{};
        bool hit = false;
        for (int i = 0; i < 20; ++i) hit = UpdateBustMeter(bm, 5.0f, 1, 4.5f, 0.1f);
        Check(!hit && bm.progress > 0.40f && bm.progress < 0.50f,
              "BustMeter builds ~44% over 2.0s with 1 close cop (< 12 kph)");

        // Escape > 18 kph drains rapidly over 0.5 s (5 x 0.1 s frames)
        float before = bm.progress;
        for (int i = 0; i < 5; ++i) UpdateBustMeter(bm, 35.0f, 1, 4.5f, 0.1f);
        Check(bm.progress < before - 0.15f, "BustMeter drains rapidly when suspect escapes > 18 kph");

        // 2+ cops box-in reaches 100% faster and triggers bust
        for (int i = 0; i < 40 && !hit; ++i) hit = UpdateBustMeter(bm, 2.0f, 2, 4.5f, 0.1f);
        Check(hit && bm.triggered && bm.progress >= 1.0f,
              "BustMeter triggers BUSTED at 100% when boxed in");
    }

    // 2. SuspectLearner dual-EMA, trail lookahead & atomic JSON round-trip
    {
        SuspectLearner learner;
        learner.ResetAllLearning();
        for (int i = 0; i < 12; ++i) {
            learner.RecordPlayerSample(Vec3{ i * 500.0f, 0.0f, 0.0f }, 1.0f, 0.0f, 2500.0f,
                                       false /*offroad*/, true /*oncoming*/, 12.0f, 42, 0.2f);
        }
        Check(learner.TrailCount() == 12, "SuspectLearner records 12 spaced trail samples");
        Check(learner.Profile().EffOffroad() > 0.10f && learner.Profile().EffOncoming() > 0.10f,
              "SuspectLearner updates dual-timescale EMAs cleanly");

        Vec3 aim{}; float spd = 0, tx = 0, ty = 0;
        Check(learner.FindTrailLookahead(Vec3{ 1000.0f, 50.0f, 0.0f }, 1.0f, 0.0f, 1500.0f, aim, spd, tx, ty) &&
              aim.x >= 2400.0f && spd >= 2400.0f,
              "SuspectLearner FindTrailLookahead mirrors racing line ahead of cop");

        learner.OnPursuitOutcome(true);
        wchar_t tmpDir[MAX_PATH]{};
        GetTempPathW(MAX_PATH, tmpDir);
        std::wstring testFile = std::wstring(tmpDir) + L"mt_aioverhaul_profile_test.json";
        Check(learner.SaveAtomic(testFile), "SuspectLearner SaveAtomic writes profile cleanly");

        SuspectLearner reloaded;
        Check(reloaded.LoadFromFile(testFile) &&
              reloaded.Profile().bustsTotal == 1 &&
              std::fabs(reloaded.Profile().careerOffroad - learner.Profile().careerOffroad) < 0.002f,
              "SuspectLearner atomic JSON save/load round-trip preserves career profile");
        DeleteFileW(testFile.c_str());

        Vec3 aheadPts[16]{};
        int cnt = learner.ExtractTrailAheadPoints(Vec3{ 1000.0f, 0.0f, 0.0f }, 1.0f, 0.0f, 4000.0f, aheadPts, 16);
        Check(cnt >= 5 && aheadPts[cnt - 1].x > aheadPts[0].x,
              "SuspectLearner ExtractTrailAheadPoints returns ordered forward polyline");
    }
}

static void TestHumanLikePhysicsUpgrades() {
    using namespace ai;

    // 1. Frenet (s, d) hard road-corridor clamping
    Check(std::fabs(ClampLateralOffsetToCorridor(340.0f, 300.0f, false) - 220.0f) < 1.0f,
          "Frenet corridor clamps +340cm overtake inside 300cm road (220cm max)");
    Check(std::fabs(ClampLateralOffsetToCorridor(-340.0f, 300.0f, false) - (-220.0f)) < 1.0f,
          "Frenet corridor clamps -340cm flank inside 300cm road (-220cm max)");
    Check(std::fabs(ClampLateralOffsetToCorridor(450.0f, 300.0f, true) - 450.0f) < 1.0f,
          "Frenet corridor allows unrestricted offset in OffroadHunter mode");

    // 2. 1-pass Laplacian polyline corner smoothing
    {
        Vec3 pts[3] = { { 0.0f, 0.0f, 0.0f }, { 1000.0f, 400.0f, 0.0f }, { 2000.0f, 0.0f, 0.0f } };
        SmoothPolyline1Pass(pts, 3);
        Check(pts[0].y == 0.0f && pts[2].y == 0.0f && std::fabs(pts[1].y - 200.0f) < 1.0f,
              "SmoothPolyline1Pass pins endpoints and damps sharp interior kink 50%");
    }

    // 3. Physics braking-distance look-ahead (straight vs 90-deg bend 50m and 20m ahead)
    {
        Vec3 straight[5] = { {0,0,0}, {2000,0,0}, {4000,0,0}, {6000,0,0}, {8000,0,0} };
        float straightCap = ComputeLookaheadBrakeTargetSpeed(straight, 5, Vec3{0,0,0}, 7.6f, 6.5f);
        Check(straightCap > 5000.0f, "Look-ahead braking allows full speed on straight road");

        // 90-degree left bend at x = 5000 cm (50 m ahead)
        Vec3 bendFar[5] = { {0,0,0}, {2500,0,0}, {5000,0,0}, {5000,2500,0}, {5000,5000,0} };
        float cap50m = ComputeLookaheadBrakeTargetSpeed(bendFar, 5, Vec3{0,0,0}, 7.6f, 6.5f);
        float cap20m = ComputeLookaheadBrakeTargetSpeed(bendFar, 5, Vec3{3000,0,0}, 7.6f, 6.5f);
        Check(cap50m < 3200.0f && cap20m < cap50m && cap20m < 2000.0f,
              "Look-ahead braking ramps down smoothly before sharp bend (cap20m < cap50m < 3200)");
    }

    // 4. Explicit slip-angle (beta) counter-steer catch + throttle modulation
    {
        SteerInput s{};
        s.pos = Vec3{ 0, 0, 0 };
        s.fwdX = 1.0f; s.fwdY = 0.0f; s.rightX = 0.0f; s.rightY = 1.0f;
        s.speedCmS = 2136.0f;
        s.fwdSpeedCmS = 2000.0f;
        s.latSpeedCmS = +750.0f; // rear sliding right -> beta ~ +20.5 deg -> counter-steer RIGHT (+)
        s.aimPoint = Vec3{ 2000.0f, 0.0f, 0.0f };
        s.prevSteer = 0.0f;
        s.dt = 0.1f;
        float steerCounter = ComputeStanleyPurePursuitSteer(s);
        Check(steerCounter > 0.12f, "Slip-angle beta > 10 deg triggers automatic counter-steer into slide");

        LongiInput lClean{};
        lClean.speedCmS = 2000.0f; lClean.fwdSpeedCmS = 2000.0f; lClean.latSpeedCmS = 0.0f;
        lClean.targetSpeedCmS = 3500.0f; lClean.gear = 3; lClean.pursuit = true;
        LongiInput lSlide = lClean;
        lSlide.latSpeedCmS = 750.0f;
        auto outClean = ComputeLongitudinalControl(lClean);
        auto outSlide = ComputeLongitudinalControl(lSlide);
        Check(outSlide.throttle < outClean.throttle * 0.80f,
              "High slip-angle modulates throttle so rear tires catch grip");
    }
}

static void TestMultiLaneCorridorsAndOffroadGrip() {
    using namespace ai;

    // Helper: build a synthetic straight road with given lane Y offsets and directions (+1 or -1)
    auto buildMultiLane = [](const std::vector<std::pair<float, float>>& lanes) -> RoadGraph {
        std::vector<RawRoadNode> raw;
        for (size_t li = 0; li < lanes.size(); ++li) {
            float y = lanes[li].first;
            float dirX = lanes[li].second;
            int base = (int)raw.size();
            for (int k = 0; k < 5; ++k) {
                RawRoadNode n{};
                n.pos = Vec3{ k * 1000.0f, y, 0.0f };
                n.dir = Vec3{ dirX, 0.0f, 0.0f };
                n.right = Vec3{ 0.0f, dirX, 0.0f };
                n.speedLimit = 80.0f;
                n.rightClearance = 240.0f;
                if (dirX > 0.0f && k < 4) n.edges.push_back(RawRoadEdge{ base + k + 1, 1000.0f, 1000.0f, 0 });
                if (dirX < 0.0f && k > 0) n.edges.push_back(RawRoadEdge{ base + k - 1, 1000.0f, 1000.0f, 0 });
                raw.push_back(n);
            }
        }
        RoadGraph g;
        g.BuildFromRaw(raw);
        return g;
    };

    // 1. 1-lane narrow road: tight safe corridor (no cliff drops!)
    {
        auto g1 = buildMultiLane({ { 0.0f, +1.0f } });
        auto b = g1.ComputeRoadCorridorBounds(Vec3{ 2000.0f, 0.0f, 0.0f }, 1.0f, 0.0f);
        Check(b.valid && b.totalLanes == 1 && b.minLeftCm >= -150.0f && b.maxRightCm <= 200.0f,
              "1-lane road corridor stays tight inside single paved lane");
        float cl = ClampLateralOffsetToCorridor(+340.0f, b.minLeftCm, b.maxRightCm, false);
        Check(cl <= 200.0f && cl >= 100.0f, "1-lane corridor clamps +340cm lateral bias safely inside curb");
    }

    // 2. 2-lane bidirectional road: cop in right lane (y=0) has full left oncoming lane open (-5.1m) + tight right curb (+1.6m)
    {
        auto g2 = buildMultiLane({ { -350.0f, -1.0f }, { 0.0f, +1.0f } });
        auto b = g2.ComputeRoadCorridorBounds(Vec3{ 2000.0f, 0.0f, 0.0f }, 1.0f, 0.0f);
        Check(b.valid && b.totalLanes == 2 && b.minLeftCm <= -450.0f && b.maxRightCm <= 200.0f,
              "2-lane road gives asymmetric corridor: open left lane + tight right curb");
        float leftPass = ClampLateralOffsetToCorridor(-340.0f, b.minLeftCm, b.maxRightCm, false);
        Check(std::fabs(leftPass - (-340.0f)) < 1.0f,
              "2-lane road allows full -340cm left overtake without clamping");
    }

    // 3. 3-lane road (1 oncoming + 2 forward): cop in center lane has full width on both sides
    {
        auto g3 = buildMultiLane({ { -350.0f, -1.0f }, { 0.0f, +1.0f }, { +350.0f, +1.0f } });
        auto b = g3.ComputeRoadCorridorBounds(Vec3{ 2000.0f, 0.0f, 0.0f }, 1.0f, 0.0f);
        Check(b.valid && b.totalLanes == 3 && b.sameDirLanes == 2 &&
              b.minLeftCm <= -450.0f && b.maxRightCm >= 450.0f,
              "3-lane road spans all 3 lanes cleanly on both sides of middle lane");
    }

    // 4. 4-lane highway: cop in lane 3 (y=+175) has 3 lanes to left and 1 lane to right
    {
        auto g4 = buildMultiLane({ { -525.0f, -1.0f }, { -175.0f, -1.0f }, { +175.0f, +1.0f }, { +525.0f, +1.0f } });
        auto b = g4.ComputeRoadCorridorBounds(Vec3{ 2000.0f, +175.0f, 0.0f }, 1.0f, 0.0f);
        Check(b.valid && b.totalLanes == 4 && b.minLeftCm <= -800.0f && b.maxRightCm >= 450.0f,
              "4-lane highway spans full 4-lane paved width asymmetrically from lane 3");
    }

    // 5. Divided 4-lane highway with 8 m physical median gap: stops at median (never crosses guardrail!)
    {
        auto gDiv = buildMultiLane({ { -1150.0f, -1.0f }, { -800.0f, -1.0f }, { 0.0f, +1.0f }, { +350.0f, +1.0f } });
        auto b = gDiv.ComputeRoadCorridorBounds(Vec3{ 2000.0f, 0.0f, 0.0f }, 1.0f, 0.0f);
        Check(b.valid && b.totalLanes == 2 && b.minLeftCm >= -150.0f && b.maxRightCm >= 450.0f,
              "Divided highway corridor stops cleanly at 8m physical median barrier");
    }

    // 6. +30% Offroad Grip Boost (ComputeOffroadGripAssist)
    {
        OffroadGripInput onRd{};
        onRd.onRoad = true; onRd.fwdX = 1.0f; onRd.rightY = 1.0f; onRd.throttle = 1.0f; onRd.fwdSpeedCmS = 1000.0f;
        Vec3 fOn = ComputeOffroadGripAssist(onRd);
        Check(fOn.x == 0.0f && fOn.y == 0.0f && fOn.z == 0.0f,
              "Offroad grip boost is strictly ZERO on paved road");

        OffroadGripInput air = onRd;
        air.onRoad = false; air.velZCmS = 320.0f;
        Vec3 fAir = ComputeOffroadGripAssist(air);
        Check(fAir.x == 0.0f && fAir.y == 0.0f && fAir.z == 0.0f,
              "Offroad grip boost is strictly ZERO while airborne");

        OffroadGripInput off{};
        off.onRoad = false; off.fwdX = 1.0f; off.fwdY = 0.0f; off.rightX = 0.0f; off.rightY = 1.0f;
        off.fwdSpeedCmS = 1000.0f; off.latSpeedCmS = +200.0f; off.velZCmS = -20.0f; off.throttle = 0.8f;
        Vec3 fOff = ComputeOffroadGripAssist(off);
        Check(std::fabs(fOff.z - (-196.0f)) < 0.5f && fOff.x > 100.0f && fOff.y < -50.0f,
              "Offroad grip boost applies exact -20% g downforce + traction pull + lateral damping offroad");
    }
}

static void TestRecoverySyncOvertakeDownforceAndBreadcrumbs() {
    using namespace ai;

    // 1. 10s Offroad & 10s Slow (< 5 kph) Auto-Teleport State Machine
    {
        RoadTeleportState tp{};
        RoadTeleportReason r = RoadTeleportReason::None;
        for (int i = 0; i < 95; ++i) r = UpdateRoadTeleportTimers(tp, true, false, 40.0f, false, 0.1f);
        Check(r == RoadTeleportReason::None, "Offroad 9.5s does NOT teleport yet");
        for (int i = 0; i < 6 && r == RoadTeleportReason::None; ++i)
            r = UpdateRoadTeleportTimers(tp, true, false, 40.0f, false, 0.1f);
        Check(r == RoadTeleportReason::Offroad10s && tp.cooldownSec >= 4.5f,
              "Offroad >= 10s triggers Offroad10s road teleport + 5s cooldown");

        // Stalled < 5 kph while NOT pinning stopped player triggers Stalled10s
        RoadTeleportState tp2{};
        r = RoadTeleportReason::None;
        for (int i = 0; i < 105 && r == RoadTeleportReason::None; ++i)
            r = UpdateRoadTeleportTimers(tp2, true, true, 3.0f, false, 0.1f);
        Check(r == RoadTeleportReason::Stalled10s, "Speed < 5 kph for >= 10s triggers Stalled10s road teleport");

        // Stalled < 5 kph while actively pinning stopped player (Bust Meter) NEVER teleports away!
        RoadTeleportState tp3{};
        r = RoadTeleportReason::None;
        for (int i = 0; i < 150; ++i)
            r = UpdateRoadTeleportTimers(tp3, true, true, 1.0f, true, 0.1f);
        Check(r == RoadTeleportReason::None, "Pinning stopped player for Bust Meter never triggers slow teleport");
    }

    // 2. Vanilla Wanted Cooldown Sync (never evades before vanilla clears Net_Suspects!)
    {
        CooldownSyncState cs{};
        CooldownSyncInput in{};
        in.heat = 2; in.hasLOS = false; in.vanillaSuspect = true; in.vanillaOutOfSight = true; in.dt = 0.1f;
        bool evaded = false;
        for (int i = 0; i < 1200; ++i) evaded = UpdatePursuitCooldown(cs, in); // 120 seconds
        Check(!evaded && cs.progress <= 0.95f && cs.syncedWithVanilla,
              "Cooldown NEVER evades prematurely while vanilla AMTPolice::Net_Suspects is still active");

        // The moment vanilla clears Net_Suspects -> lockstep evasion completes!
        in.vanillaSuspect = false;
        evaded = UpdatePursuitCooldown(cs, in);
        Check(evaded, "Cooldown finishes evasion in lockstep as soon as vanilla wanted clears");

        // Manual F8 pursuit (no vanilla wanted) takes > 50s at Heat 1 (not rapid 22s!)
        CooldownSyncState csMan{};
        CooldownSyncInput inMan{};
        inMan.heat = 1; inMan.hasLOS = false; inMan.vanillaSuspect = false; inMan.dt = 0.1f;
        bool evaded30s = false;
        for (int i = 0; i < 300; ++i) evaded30s = UpdatePursuitCooldown(csMan, inMan); // 30s
        Check(!evaded30s && csMan.progress < 0.60f,
              "Manual pursuit cooldown matches vanilla pace (not evaded after 30s)");
    }

    // 3. Artificial Cornering Downforce for Sharp Turns
    {
        CornerDownforceInput idle{};
        idle.inPursuit = false; idle.onRoad = true; idle.speedCmS = 2800.0f; idle.absSteer = 0.6f;
        Vec3 fPatrol = ComputeCornerDownforce(idle);
        Check(fPatrol.z == 0.0f, "Corner downforce is ZERO during Patrol");

        CornerDownforceInput turn{};
        turn.inPursuit = true; turn.onRoad = true; turn.rightX = 0.0f; turn.rightY = 1.0f;
        turn.speedCmS = 2800.0f; turn.latSpeedCmS = +250.0f; turn.velZCmS = 0.0f;
        turn.absSteer = 0.55f; turn.roadCurvatureRadPerM = 0.020f;
        Vec3 fTurn = ComputeCornerDownforce(turn);
        Check(fTurn.z < -220.0f && fTurn.z >= -425.0f && fTurn.y < -50.0f,
              "Sharp high-speed pursuit corner applies strong downforce + lateral slide stabilization");
    }

    // 4. Proactive Traffic AI Overtaking at 24 m ahead (instead of ramming!)
    {
        WhiskerState w{};
        w.maxRangeCm = 3200.0f;
        w.distCm = { 2400.0f, 3200.0f, 900.0f, 3200.0f, 800.0f }; // traffic 24m ahead, left wide open
        auto av = SolveWhiskerAvoidance(w);
        Check(av.canBypass && av.lateralBiasCm < -200.0f && av.newPreferredSide == -1,
              "Whiskers initiate decisive full-lane left overtake at 24m before slow traffic");
    }

    // 5. 200 m Player Breadcrumbs (SuspectLearner) + Overpass Z-Isolation
    {
        SuspectLearner learner;
        learner.ResetAllLearning();
        for (int i = 0; i < 60; ++i) { // 60 x 4m = 240m trail!
            learner.RecordPlayerSample(Vec3{ i * 400.0f, 0.0f, 0.0f }, 1.0f, 0.0f, 2600.0f,
                                       true, false, 0.0f, i, 0.15f);
        }
        Vec3 aim{}; float spd = 0, tx = 0, ty = 0;
        // Cop 180 m behind player (at x = 5600 while player is at x = 23600)
        Check(learner.FindTrailLookahead(Vec3{ 5600.0f, 200.0f, 0.0f }, 1.0f, 0.0f, 2000.0f, aim, spd, tx, ty) &&
              aim.x >= 7200.0f,
              "Breadcrumbs lock on and guide chasing cop smoothly from 180m behind player");
        // Overpass 6m above MUST NOT grab ground breadcrumbs
        Check(!learner.FindTrailLookahead(Vec3{ 5600.0f, 0.0f, 600.0f }, 1.0f, 0.0f, 2000.0f, aim, spd, tx, ty),
              "Breadcrumbs reject overpass samples separated by > 4.5m in Z");
    }

    // 6. Wide-Spaced Highway Node Corridor Detection (fixes L=0 between 28m highway nodes!)
    {
        std::vector<RawRoadNode> raw;
        for (int lane = 0; lane < 2; ++lane) {
            float y = (lane == 0) ? -350.0f : 0.0f;
            float dx = (lane == 0) ? -1.0f : +1.0f;
            for (int k = 0; k < 4; ++k) {
                RawRoadNode n{};
                n.pos = Vec3{ k * 2800.0f, y, 0.0f }; // 28 m highway node spacing!
                n.dir = Vec3{ dx, 0.0f, 0.0f };
                n.right = Vec3{ 0.0f, dx, 0.0f };
                n.rightClearance = 240.0f;
                raw.push_back(n);
            }
        }
        RoadGraph gWide;
        gWide.BuildFromRaw(raw);
        // Query exactly halfway between nodes (x = 4200, 14m from nearest node!)
        auto b = gWide.ComputeRoadCorridorBounds(Vec3{ 4200.0f, 0.0f, 0.0f }, 1.0f, 0.0f);
        Check(b.valid && b.totalLanes == 2,
              "Wide-spaced (28m) highway still detects full 2-lane corridor halfway between nodes (no L=0)");
    }

    // 7. Vanilla Fine Sync: paying fine RIGHT NEXT TO a cop (hasLOS = true) MUST clear Heat immediately!
    {
        CooldownSyncState cs{};
        CooldownSyncInput in{};
        in.heat = 3; in.hasLOS = true; in.vanillaSuspect = true; in.vanillaOutOfSight = false; in.dt = 0.1f;
        Check(!UpdatePursuitCooldown(cs, in) && cs.syncedWithVanilla,
              "Active vanilla wanted with LOS sets syncedWithVanilla cleanly");
        // Player pays vanilla fine while cop is staring at them (hasLOS still true, vanillaSuspect -> false)
        in.vanillaSuspect = false;
        Check(UpdatePursuitCooldown(cs, in),
              "Vanilla fine clearing Net_Suspects IMMEDIATELY clears Heat even while cop still has LOS");
    }

    // 8. 10-Second Teleport Spot Separation (prevents two cops/Rhinos merging onto the same node!)
    {
        std::vector<RawRoadNode> raw;
        for (int k = 0; k < 6; ++k) {
            RawRoadNode n{};
            n.pos = Vec3{ k * 1000.0f, 0.0f, 0.0f }; // 10 m node spacing
            n.dir = Vec3{ 1.0f, 0.0f, 0.0f };
            n.right = Vec3{ 0.0f, 1.0f, 0.0f };
            raw.push_back(n);
        }
        RoadGraph gTp;
        gTp.BuildFromRaw(raw);

        TeleportReservation recent[2]{};
        recent[0] = TeleportReservation{ Vec3{ 0.0f, 0.0f, 0.0f }, 50000ULL }; // node 0 used at t=50s
        // Second cop at same offroad spot 100ms later MUST skip node 0 and node 1 (10m < 18m) -> picks node 2 (20m)!
        int32_t n2 = gTp.PickSafeRoadTeleportNode(Vec3{ 0.0f, 500.0f, 0.0f }, Vec3{ 10000.0f, 0.0f, 0.0f },
                                                  true, nullptr, 0, recent, 1, 50100ULL, 10000.0f, 1800.0f);
        Check(n2 == 2, "Teleport reservation forces 2nd cop >= 18m away from spot used < 10s ago (zero merging!)");

        // After 10.5 seconds (> 10s window), node 0 is available again!
        int32_t nExpired = gTp.PickSafeRoadTeleportNode(Vec3{ 0.0f, 500.0f, 0.0f }, Vec3{ 10000.0f, 0.0f, 0.0f },
                                                        true, nullptr, 0, recent, 1, 60500ULL, 10000.0f, 1800.0f);
        Check(nExpired == 0, "Teleport reservation expires cleanly after 10 seconds");
    }

    // 9. Dynamic Tire-Slip Awareness System
    {
        TireGripAwareness sedan{}, rhino{};
        UpdateTireGripAwareness(sedan, false, true, 1500.0f, 0.0f, 0.0f, 0.0f, 0.05f);
        UpdateTireGripAwareness(rhino, true,  true, 1500.0f, 0.0f, 0.0f, 0.0f, 0.05f);
        Check(rhino.perceivedMaxLatMs2 < sedan.perceivedMaxLatMs2,
              "Tire-slip awareness starts Heavy Rhino with lower lateral grip ceiling than cruiser");

        float beforeSpd = ComputeSlipAwareSpeedLimitCmS(sedan, 0.015f, 0.45f, true);
        // Simulate tires slipping laterally (beta > 12 deg at 20 m/s)
        for (int i = 0; i < 10; ++i) {
            UpdateTireGripAwareness(sedan, false, true, 2000.0f, 450.0f, 0.28f, 0.55f, 0.05f);
        }
        float afterSpd = ComputeSlipAwareSpeedLimitCmS(sedan, 0.015f, 0.45f, true);
        Check(sedan.slipRisk > 0.25f && afterSpd < beforeSpd - 200.0f,
              "Tire-slip awareness detects lateral slip and lowers corner speed limit to keep control");
    }

    // 10. Slow-speed turn MUST NOT be capped to 23 kph by steering-lock curvature!
    {
        TireGripAwareness cruiser{};
        UpdateTireGripAwareness(cruiser, false, true, 500.0f, 0.0f, 0.0f, 1.0f, 0.05f);
        float lowSpdCap = ComputeSlipAwareSpeedLimitCmS(cruiser, 0.0f, 1.0f, true, 500.0f);
        Check(lowSpdCap > 5000.0f,
              "Tire-slip awareness never caps slow accelerating cruisers turning onto a road");
    }

    // 12. Comprehensive Offroad Navigator (Polar VFH Obstacle Weaving, Dead-End Escape & Cliff-Safe Road Re-Entry)
    {
        // A. Tree directly ahead + blocked right, wide-open left -> weaves cleanly left!
        OffroadPolarScan scan{};
        scan.valid = true;
        scan.maxRangeCm = 2800.0f;
        // Rays: -75, -52, -32, -15, 0, +15, +32, +52, +75
        scan.distCm = { 2800.0f, 2800.0f, 2800.0f, 2200.0f, 450.0f, 480.0f, 520.0f, 700.0f, 800.0f };
        auto res = SolveOffroadPolarSteering(scan, Vec3{ 0, 0, 0 }, 1.0f, 0.0f, 0.0f, 1.0f,
                                             Vec3{ 5000.0f, 0.0f, 0.0f }, 0.0f, false, 2800.0f);
        Check(!res.needReverseEscape && res.chosenAngleDeg <= -20.0f && res.aimPoint.y < -300.0f,
              "Offroad Polar VFH weaves cleanly left around tree/rocks blocking center+right");

        // B. Continuity hysteresis prevents tree-dodge oscillation when both sides are equally open
        OffroadPolarScan sym{};
        sym.valid = true; sym.maxRangeCm = 2800.0f;
        sym.distCm = { 2800.0f, 2800.0f, 2600.0f, 1400.0f, 400.0f, 1400.0f, 2600.0f, 2800.0f, 2800.0f };
        auto resHyst = SolveOffroadPolarSteering(sym, Vec3{ 0, 0, 0 }, 1.0f, 0.0f, 0.0f, 1.0f,
                                                 Vec3{ 5000.0f, 0.0f, 0.0f }, +35.0f, true, 2800.0f);
        Check(resHyst.chosenAngleDeg >= +20.0f,
              "Offroad Polar VFH heading hysteresis commits smoothly to previously chosen gap");

        // C. Dense treeline dead-end (all 9 rays blocked < 5m) -> triggers reverse escape toward wider side!
        OffroadPolarScan boxed{};
        boxed.valid = true; boxed.maxRangeCm = 2800.0f;
        boxed.distCm = { 480.0f, 450.0f, 400.0f, 350.0f, 300.0f, 300.0f, 300.0f, 280.0f, 260.0f };
        auto resBox = SolveOffroadPolarSteering(boxed, Vec3{ 0, 0, 0 }, 1.0f, 0.0f, 0.0f, 1.0f,
                                                Vec3{ 5000.0f, 0.0f, 0.0f }, 0.0f, false, 2800.0f);
        Check(resBox.needReverseEscape && resBox.reverseSteerSign > 0.0f,
              "Offroad Polar VFH detects dense treeline box-in and triggers angled reverse escape");

        // D. Multi-candidate road re-entry skips blocked close node and picks clear shallow re-entry further ahead!
        std::vector<RawRoadNode> raw;
        for (int k = 0; k < 6; ++k) {
            RawRoadNode n{};
            n.pos = Vec3{ k * 1500.0f, 0.0f, 0.0f };
            n.dir = Vec3{ 1.0f, 0.0f, 0.0f };
            n.right = Vec3{ 0.0f, 1.0f, 0.0f };
            if (k < 5) n.edges.push_back(RawRoadEdge{ k + 1, 1500.0f, 1500.0f, 0 });
            raw.push_back(n);
        }
        RoadGraph gRe;
        gRe.BuildFromRaw(raw);
        // Cop offroad at (0, +1500) facing +X; immediate left (-52..-75 deg) blocked by guardrail, shallow left (-15..-32 deg) open!
        OffroadPolarScan reScan{};
        reScan.valid = true; reScan.maxRangeCm = 2800.0f;
        reScan.distCm = { 300.0f, 350.0f, 2800.0f, 2800.0f, 2800.0f, 2800.0f, 2800.0f, 2800.0f, 2800.0f };
        Vec3 rePos{}; float rtx = 0, rty = 0;
        Check(SelectBestRoadReentry(gRe, reScan, Vec3{ 0.0f, 1500.0f, 0.0f }, 1.0f, 0.0f, 0.0f, 1.0f,
                                    Vec3{ 9000.0f, 0.0f, 0.0f }, true, rePos, rtx, rty) &&
              rePos.x >= 2900.0f,
              "Offroad road re-entry skips guardrail-blocked near node and picks shallow clear gap ahead");
    }
}

static void TestDamageImmunityLogic() {
    using namespace ai;

    // 1. PoliceAI damage & spike-pad RPCs are blocked
    {
        DamageRpcBlockInput in{};
        in.category = VehicleCategory::PoliceAI;

        in.kind = DamageRpcKind::PartDamage;
        in.newDamage = 0.35f;
        Check(EvaluateDamageRpcBlock(in), "R1 blocks PoliceAI PartDamage (> 0)");

        in.newDamage = -0.10f; // repair
        Check(!EvaluateDamageRpcBlock(in), "R1 allows PoliceAI PartDamage repair (<= 0)");

        in.kind = DamageRpcKind::MulticastCondition;
        in.condition = 0.80f;
        Check(EvaluateDamageRpcBlock(in), "R1 blocks PoliceAI MulticastCondition (< healthy)");
        in.condition = 1.0f;
        Check(!EvaluateDamageRpcBlock(in), "R1 allows PoliceAI MulticastCondition (>= healthy)");

        in.kind = DamageRpcKind::ServerSetParts;
        in.applyingPretune = false;
        Check(EvaluateDamageRpcBlock(in), "R1 blocks PoliceAI ServerSetParts when not pretuning");
        in.applyingPretune = true;
        Check(!EvaluateDamageRpcBlock(in), "R1 allows PoliceAI ServerSetParts during pretuning");

        in.kind = DamageRpcKind::ClientSetState;
        Check(EvaluateDamageRpcBlock(in), "R1 blocks PoliceAI ClientSetState");

        in.kind = DamageRpcKind::GenericDamage;
        Check(EvaluateDamageRpcBlock(in), "R1 blocks PoliceAI GenericDamage");

        in.kind = DamageRpcKind::SpikePadOverlap;
        in.otherIsSpikePad = true;
        Check(EvaluateDamageRpcBlock(in), "R1 blocks PoliceAI SpikePadOverlap");
        in.otherIsSpikePad = false;
        Check(!EvaluateDamageRpcBlock(in), "R1 allows PoliceAI non-spike overlap");
    }

    // 2. PlayerAutopilot (including player driving police vehicle) & CivilianAI are NEVER blocked
    {
        DamageRpcBlockInput p{};
        p.category = VehicleCategory::PlayerAutopilot;
        p.kind = DamageRpcKind::PartDamage; p.newDamage = 0.5f;
        Check(!EvaluateDamageRpcBlock(p), "R1 allows PlayerAutopilot PartDamage (stolen police car)");
        p.kind = DamageRpcKind::SpikePadOverlap; p.otherIsSpikePad = true;
        Check(!EvaluateDamageRpcBlock(p), "R1 allows PlayerAutopilot SpikePadOverlap");

        DamageRpcBlockInput c{};
        c.category = VehicleCategory::CivilianAI;
        c.kind = DamageRpcKind::GenericDamage;
        Check(!EvaluateDamageRpcBlock(c), "R1 allows CivilianAI GenericDamage");
    }
}

static void TestVehicleCapabilityAndHandling() {
    using namespace ai;

    // 1. ClassifyVehicleCapability & 4WD chassis
    {
        auto muhan = ClassifyVehicleCapability("Muhan_Police_C", 3, 1.0f);
        auto duro = ClassifyVehicleCapability("Duro_C", 2, 1.0f);
        auto nuke = ClassifyVehicleCapability("NukePolice_C", 1, 0.5f);
        auto gunthoo = ClassifyVehicleCapability("Gunthoo_Police_C", 1, 0.9f);
        auto zydro = ClassifyVehicleCapability("Zydro_Police_C", 1, 0.5f);
        auto inter = ClassifyVehicleCapability("PoliceInterceptor1_C", 1, 0.5f);
        auto sedan = ClassifyVehicleCapability("Police_C", 1, 0.5f);
        Check(muhan.offroadCapable && muhan.is4WDChassis &&
              duro.offroadCapable && duro.is4WDChassis &&
              !nuke.isHeavyRhino && !nuke.offroadCapable && nuke.maxPursuitSpeedCmS >= 6000.0f &&
              gunthoo.offroadCapable &&
              !zydro.offroadCapable && !inter.offroadCapable && !sedan.offroadCapable &&
              !sedan.is4WDChassis,
              "R3/V7 ClassifyVehicleCapability separates offroad/4WD Rhinos vs paved fast pursuers");
    }

    // 2. pavedOnly A* with 3.5x unpaved-start exit + 2-way PredictAheadNode
    {
        // 0 (unpaved) -> 1 (paved) -> 2 (paved goal)
        // 0 (unpaved) -> 3 (unpaved) -> 2 (paved goal), with lower base cost on 0->3->2
        std::vector<RawRoadNode> raw(4);
        raw[0].pos = { 0, 0, 0 };        raw[0].flags = 1; raw[0].dir = { 1, 0, 0 };
        raw[1].pos = { 1000, 0, 0 };     raw[1].flags = 0; raw[1].dir = { 1, 0, 0 };
        raw[2].pos = { 2000, 0, 0 };     raw[2].flags = 0; raw[2].dir = { 1, 0, 0 };
        raw[3].pos = { 1000, 500, 0 };   raw[3].flags = 1; raw[3].dir = { 1, 0, 0 };
        raw[0].edges.push_back({ 1, 1000, 1000, 0 });
        raw[1].edges.push_back({ 2, 1000, 1000, 0 });
        raw[0].edges.push_back({ 3, 900, 900, 0 }); // would be cheaper without 3.5x unpaved penalty
        raw[3].edges.push_back({ 2, 900, 900, 0 });

        RoadGraph g;
        g.BuildFromRaw(raw);
        RoadPath p{};
        bool ok = g.FindPath(0, 2, false, p, 4096, true /*pavedOnly*/);
        Check(ok && p.count == 3 && p.nodes[1] == 1 &&
              g.FindNearestNode(Vec3{ 1000, 500, 0 }, 5000.0f, 3.0f, true) == 1,
              "R3 pavedOnly A* exits unpaved start via 3.5x cost onto paved route");

        // 2-way PredictAheadNode: edge 2->1->0 is reverse for +X heading? Build reverse-oriented road
        std::vector<RawRoadNode> revRaw(4);
        for (int k = 0; k < 4; ++k) {
            revRaw[k].pos = Vec3{ k * 1000.0f, 0.0f, 0.0f };
            revRaw[k].dir = Vec3{ -1.0f, 0.0f, 0.0f };
            if (k > 0) revRaw[k].edges.push_back({ k - 1, 1000, 1000, 0 });
        }
        RoadGraph gRev;
        gRev.BuildFromRaw(revRaw);
        int32_t pred = gRev.PredictAheadNode(0, 1.0f, 0.0f, 2500.0f, true);
        Check(pred == 3, "R3 PredictAheadNode walks 2-way reverse edges cleanly");
    }

    // 3. 45-deg slide ComputeRoadCorridorBounds + [-40, +40] floor
    {
        std::vector<RawRoadNode> raw;
        for (int lane = 0; lane < 2; ++lane) {
            float y = (lane == 0) ? -350.0f : 0.0f;
            float dx = (lane == 0) ? -1.0f : +1.0f;
            for (int k = 0; k < 5; ++k) {
                RawRoadNode n{};
                n.pos = Vec3{ k * 1000.0f, y, 0.0f };
                n.dir = Vec3{ dx, 0.0f, 0.0f };
                n.right = Vec3{ 0.0f, dx, 0.0f };
                n.rightClearance = 240.0f;
                raw.push_back(n);
            }
        }
        RoadGraph g;
        g.BuildFromRaw(raw);
        auto b45 = g.ComputeRoadCorridorBounds(Vec3{ 2000.0f, 0.0f, 0.0f }, 0.7071f, 0.7071f);
        float clL = ClampLateralOffsetToCorridor(-120.0f, -15.0f, +15.0f, false);
        float clR = ClampLateralOffsetToCorridor(+120.0f, -15.0f, +15.0f, false);
        Check(b45.valid && b45.totalLanes == 2 && clL == -40.0f && clR == +40.0f,
              "R3 45-deg slide preserves 2-lane corridor and enforces [-40, +40] narrow floor");
    }

    // 4. 220 m Lookahead braking on 90-deg bend + desiredYawRateRadS + >= 0.58 highway steer + !onRoad grip
    {
        std::vector<Vec3> pts;
        for (int k = 0; k <= 22; ++k) pts.push_back(Vec3{ k * 1000.0f, 0.0f, 0.0f }); // 0..220 m
        pts.push_back(Vec3{ 22000.0f, 1000.0f, 0.0f });
        pts.push_back(Vec3{ 22000.0f, 2000.0f, 0.0f });
        float cap220m = ComputeLookaheadBrakeTargetSpeed(pts.data(), (int)pts.size(), Vec3{ 0, 0, 0 }, 7.6f, 6.5f);
        Check(cap220m < 5600.0f && cap220m > 4000.0f,
              "R3 ComputeLookaheadBrakeTargetSpeed detects 90-deg bend 220 m ahead");

        SteerInput sZero{};
        sZero.pos = { 0, 0, 0 }; sZero.fwdX = 1.0f; sZero.rightY = 1.0f;
        sZero.speedCmS = 3500.0f; sZero.fwdSpeedCmS = 3500.0f;
        sZero.yawRateRadS = 0.25f; sZero.aimPoint = { 1000.0f, 400.0f, 0.0f };
        sZero.prevSteer = 0.50f; sZero.dt = 0.1f;
        SteerInput sDes = sZero;
        sDes.desiredYawRateRadS = 0.25f;
        float steerNoDes = ComputeStanleyPurePursuitSteer(sZero);
        float steerWithDes = ComputeStanleyPurePursuitSteer(sDes);
        Check(steerWithDes > steerNoDes + 0.08f,
              "R3 desiredYawRateRadS prevents excess-yaw PD from fighting cornering");

        SteerInput sHwy{};
        sHwy.pos = { 0, 0, 0 }; sHwy.fwdX = 1.0f; sHwy.rightY = 1.0f;
        sHwy.speedCmS = 4300.0f; sHwy.fwdSpeedCmS = 4300.0f;
        sHwy.aimPoint = { 300.0f, 1200.0f, 0.0f };
        sHwy.maxSteerAngleDeg = 36.0f; sHwy.prevSteer = 0.50f; sHwy.dt = 0.12f;
        float hwySteer = ComputeStanleyPurePursuitSteer(sHwy);
        Check(hwySteer >= 0.575f,
              "R3 high-speed steer authority maintains >= 0.58 authority ceiling");

        TireGripAwareness tg{};
        tg.initialized = true;
        tg.perceivedMaxLatMs2 = 5.4f;
        for (int i = 0; i < 20; ++i) {
            UpdateTireGripAwareness(tg, false, false /*onRoad*/, 2000.0f, 0.0f, 0.35f, 0.30f, 0.05f);
        }
        Check(tg.perceivedMaxLatMs2 <= 5.41f,
              "R3 UpdateTireGripAwareness never boosts on-road grip ceiling while !onRoad");
    }
}

static void TestAggressiveRamPinPIT() {
    using namespace ai;

    // 1. CloseIn at Heat 1 solo (zero standoff, targetSpeed > playerSpeed)
    {
        PursuitContactInput in{};
        in.inPursuit = true; in.heat = 1; in.role = PackRole::LeadTailPIT;
        in.distToPlayerCm = 2000.0f; in.dotToPlayer = 0.90f;
        in.playerSpeedCmS = 2500.0f; in.maxPursuitSpeedCmS = 4650.0f;
        auto out = EvaluatePursuitContactTactic(in);
        Check(out.action == PursuitContactAction::CloseIn && out.targetSpeedCmS > in.playerSpeedCmS,
              "R4 CloseIn charges suspect with zero standoff at Heat 1");
    }

    // 2. Ram + inRamPush longitudinal bypass
    {
        PursuitContactInput in{};
        in.inPursuit = true; in.heat = 1; in.role = PackRole::LeadTailPIT; in.unitPhase = 0;
        in.distToPlayerCm = 800.0f; in.dotToPlayer = 0.92f;
        in.playerSpeedCmS = 2000.0f; in.maxPursuitSpeedCmS = 4650.0f;
        auto out = EvaluatePursuitContactTactic(in);
        Check(out.action == PursuitContactAction::Ram && out.inRamPush &&
              out.targetSpeedCmS > in.playerSpeedCmS,
              "R4 Ram activates < 11 m with inRamPush=true");

        LongiInput li{};
        li.speedCmS = 2500.0f; li.fwdSpeedCmS = 2500.0f; li.targetSpeedCmS = out.targetSpeedCmS;
        li.roadCurvatureRadPerM = 0.025f; li.gear = 3; li.pursuit = true; li.inRamPush = out.inRamPush;
        auto lo = ComputeLongitudinalControl(li);
        Check(lo.throttle >= 0.95f && lo.brake == 0.0f,
              "R4 inRamPush bypasses curvature braking for full-throttle contact");
    }

    // 3. PIT at Heat 5 pack
    {
        PursuitContactInput in{};
        in.inPursuit = true; in.heat = 5; in.role = PackRole::FlankerLeft; in.unitPhase = 1;
        in.distToPlayerCm = 850.0f; in.dotToPlayer = 0.88f;
        in.playerSpeedCmS = 2200.0f; in.maxPursuitSpeedCmS = 4650.0f;
        in.corridorMinLeftCm = -450.0f; in.corridorMaxRightCm = +450.0f;
        auto out = EvaluatePursuitContactTactic(in);
        Check(out.action == PursuitContactAction::PIT && out.latOffsetCm < -50.0f && out.inRamPush,
              "R4 PIT aims at rear quarter panel in Heat 5 pack");
    }

    // 4. Pin (< 3 kph within 6.5 m) activates pinStopDirectBypass
    {
        PursuitContactInput in{};
        in.inPursuit = true; in.heat = 3; in.role = PackRole::LeadTailPIT;
        in.distToPlayerCm = 450.0f; in.dotToPlayer = 0.95f;
        in.playerSpeedCmS = 40.0f; // 1.44 kph < 3 kph
        auto out = EvaluatePursuitContactTactic(in);
        Check(out.action == PursuitContactAction::Pin && out.pinStopDirectBypass && out.pinningStoppedPlayer,
              "R4 Pin (< 3 kph) triggers pinStopDirectBypass and pinningStoppedPlayer");
    }
}

static void TestRefinementsM1ToM5() {
    using namespace ai;

    // 1. P3: overBudget + assignedOffroad protection of rank 0 + strict offroadCapable filtering
    {
        auto& dir = PursuitDirector::Get();
        dir.ClearUnitsForTest();
        DirectorConfig cfg{};
        cfg.maxPoliceByHeat[3] = 4;
        dir.Configure(cfg);

        // u0: closest, NOT offroadCapable -> must stay LeadTailPIT!
        // u1: 2nd, NOT offroadCapable -> must NOT get OffroadHunter!
        // u2: 3rd, HeavyRhino -> gets OffroadHunter when heat < 4!
        // u3: 4th, non-Rhino offroadCapable -> must NOT get OffroadHunter (Rhino-only offroad)!
        // u4: 5th (rank 4 >= cap 4), dist = 5000 <= 6500 -> NOT overBudget
        // u5: 6th (rank 5 >= cap 4), dist = 8000 > 6500 -> overBudget = true
        dir.ReportUnit(0x301, 1, Vec3{ 0, 0, 0 }, 1000.0f, true, false, false);
        dir.ReportUnit(0x302, 2, Vec3{ 0, 0, 0 }, 2000.0f, true, false, false);
        dir.ReportUnit(0x303, 3, Vec3{ 0, 0, 0 }, 3000.0f, true, true, true);
        dir.ReportUnit(0x304, 4, Vec3{ 0, 0, 0 }, 4000.0f, true, false, true);
        dir.ReportUnit(0x305, 5, Vec3{ 0, 0, 0 }, 5000.0f, true, false, false); // rank 4, <= 6500 -> NOT overBudget
        dir.ReportUnit(0x306, 6, Vec3{ 0, 0, 0 }, 8000.0f, true, false, false); // rank 5, > 6500 -> overBudget
        dir.ReassignPackRolesForTest(3, true /*playerOffroad*/);

        Check(dir.GetAssignedRole(0x301) == PackRole::LeadTailPIT &&
              dir.GetAssignedRole(0x302) != PackRole::OffroadHunter &&
              dir.GetAssignedRole(0x303) == PackRole::OffroadHunter &&
              dir.GetAssignedRole(0x304) != PackRole::OffroadHunter &&
              !dir.IsUnitOverBudget(0x305) && dir.IsUnitOverBudget(0x306),
              "P3 protects rank-0 LeadTailPIT, filters OffroadHunter, and marks far rank>=cap overBudget");
        dir.ClearUnitsForTest();
        dir.Configure(DirectorConfig{});
    }

    // 2. P5: CollectAheadRoadPoints 80 m 2-way road scan
    {
        std::vector<RawRoadNode> raw(10);
        for (int k = 0; k < 10; ++k) {
            raw[k].pos = Vec3{ k * 1000.0f, (k >= 5 ? (k - 4) * 300.0f : 0.0f), 0.0f };
            raw[k].dir = Vec3{ 1.0f, 0.0f, 0.0f };
            if (k < 9) raw[k].edges.push_back({ k + 1, 1000.0f, 1000.0f, 0 });
        }
        RoadGraph g;
        g.BuildFromRaw(raw);
        Vec3 pts[16]{};
        int cnt = g.CollectAheadRoadPoints(Vec3{ 100.0f, 0.0f, 0.0f }, 1.0f, 0.0f, 8000.0f, pts, 16);
        Check(cnt >= 8 && pts[cnt - 1].x > pts[0].x && pts[cnt - 1].y > 0.0f,
              "P5 CollectAheadRoadPoints collects ordered 80 m ahead polyline");
    }

    // 3. P6: 12-slot trailer cache in PursuitDirector
    {
        auto& dir = PursuitDirector::Get();
        ActorPose p{}; p.valid = true; p.pos = { 100, 200, 0 };
        RoadCorridorBounds cb{}; cb.valid = true; cb.totalLanes = 2;
        std::array<uintptr_t, 14> tr{};
        for (size_t i = 0; i < tr.size(); ++i) tr[i] = 0x5000 + i;
        dir.SetCachedPlayerFrameForTest(0x5000, p, cb, tr.data(), 14);

        ActorPose outP{}; RoadCorridorBounds outC{};
        const uintptr_t* outT = nullptr; int outCnt = 0;
        bool ok = dir.GetCachedPlayerFrame(outP, outC, outT, outCnt);
        Check(ok && outCnt == 12 && outT[0] == 0x5000 && outT[11] == 0x500B,
              "P6 GetCachedPlayerFrame preserves clamped 12-slot trailer ignore list");
    }

    // 4. P9: FindPath skips kEdgeFlagBlocked (128) and scales kEdgeFlagUTurn (64) 1.45x vs kEdgeFlagTurnTight (32) 1.15x
    {
        // Graph: 0 -> 1 -> 4 (blocked 128)
        //        0 -> 2 -> 4 (UTurn 64: 1.45x)
        //        0 -> 3 -> 4 (TurnTight 32: 1.15x)
        std::vector<RawRoadNode> raw(5);
        raw[0].pos = { 0, 0, 0 };
        raw[1].pos = { 1000, 500, 0 };
        raw[2].pos = { 1000, 0, 0 };
        raw[3].pos = { 1000, -500, 0 };
        raw[4].pos = { 2000, 0, 0 };
        raw[0].edges.push_back({ 1, 1000, 1000, 0 });
        raw[1].edges.push_back({ 4, 1000, 1000, RoadGraph::kEdgeFlagBlocked });
        raw[0].edges.push_back({ 2, 1000, 1000, RoadGraph::kEdgeFlagUTurn });
        raw[2].edges.push_back({ 4, 1000, 1000, RoadGraph::kEdgeFlagUTurn });
        raw[0].edges.push_back({ 3, 1000, 1000, RoadGraph::kEdgeFlagTurnTight });
        raw[3].edges.push_back({ 4, 1000, 1000, RoadGraph::kEdgeFlagTurnTight });

        RoadGraph g;
        g.BuildFromRaw(raw);
        RoadPath p{};
        bool ok = g.FindPath(0, 4, false, p);
        Check(ok && p.count == 3 && p.nodes[1] == 3,
              "P9 FindPath skips kEdgeFlagBlocked (128) and prefers 1.15x TurnTight over 1.45x UTurn");
    }
}

static void TestPoliceAITxtFeaturesM1ToM5() {
    using namespace ai;

    // 1. R7: 30m/60m offroad exemption, 5s upZ<0.35 / unpinned 0kph rescue, 2s water plunge
    {
        RoadTeleportState tpOff{};
        RoadTeleportReason rOff = RoadTeleportReason::None;
        for (int i = 0; i < 120; ++i) { // 12 s <= 30 m
            rOff = UpdateRoadTeleportTimers(tpOff, true, false, 2.0f, false, 0.1f, true, 2500.0f);
        }
        Check(rOff == RoadTeleportReason::None,
              "R7 30 m offroad exemption pauses BOTH Offroad10s and Stalled10s");

        RoadTeleportState tpBoxOff{};
        RoadTeleportReason rBoxOff = RoadTeleportReason::None;
        for (int i = 0; i < 120; ++i) { // 12 s <= 60 m with boxingOffroadAllowed & >= 6 kph
            rBoxOff = UpdateRoadTeleportTimers(tpBoxOff, true, false, 8.0f, false, 0.1f, true, 5500.0f,
                                               1.0f, false, true);
        }
        Check(rBoxOff == RoadTeleportReason::None,
              "R7 60 m boxingOffroadAllowed (>= 6 kph) exempts Offroad10s");

        RoadTeleportState tpFlip{};
        RoadTeleportReason rFlip = RoadTeleportReason::None;
        for (int i = 0; i < 51 && rFlip == RoadTeleportReason::None; ++i) { // 5.0 s upZ < 0.35
            rFlip = UpdateRoadTeleportTimers(tpFlip, true, false, 0.0f, true, 0.1f, true, 1500.0f, -0.2f);
        }
        Check(rFlip == RoadTeleportReason::FlippedOrZeroKph5s,
              "R7 upside-down (upZ < 0.35) rescues unconditionally at 5.0 s");

        RoadTeleportState tpZero{}, tpPin{}, tpBox{};
        RoadTeleportReason rZero = RoadTeleportReason::None, rPin = RoadTeleportReason::None, rBox = RoadTeleportReason::None;
        for (int i = 0; i < 52; ++i) {
            if (rZero == RoadTeleportReason::None)
                rZero = UpdateRoadTeleportTimers(tpZero, true, true, 0.0f, false, 0.1f, false, 2000.0f, 1.0f);
            rPin = UpdateRoadTeleportTimers(tpPin, true, true, 0.0f, true, 0.1f, false, 500.0f, 1.0f);
            rBox = UpdateRoadTeleportTimers(tpBox, true, true, 0.0f, false, 0.1f, false, 500.0f, 1.0f, true);
        }
        Check(rZero == RoadTeleportReason::FlippedOrZeroKph5s &&
              rPin == RoadTeleportReason::None && rBox == RoadTeleportReason::None,
              "R7 upright 0 kph unpinned rescues at 5.0 s while pin/stationaryBox stay exempted");

        RoadTeleportState tpWater{};
        RoadTeleportReason rWater = RoadTeleportReason::None;
        for (int i = 0; i < 20 && rWater == RoadTeleportReason::None; ++i) { // 2.0 s @ 2.5x = 5.0 s
            rWater = UpdateRoadTeleportTimers(tpWater, true, false, 0.0f, false, 0.1f, false, 3000.0f,
                                              1.0f, false, false, false, 1);
        }
        Check(rWater == RoadTeleportReason::FlippedOrZeroKph5s,
              "R7 waterBodiesCount > 0 triggers fast 2.0 s water-plunge rescue");
    }

    // 2. R9: IsOnRoadDeck bridge check + FindAheadAlliedCop
    {
        std::vector<RawRoadNode> raw(2);
        raw[0].pos = { 1000.0f, 0.0f, 500.0f };
        raw[1].pos = { 2000.0f, 0.0f, 500.0f };
        RoadGraph g;
        g.BuildFromRaw(raw);
        Check(g.IsOnRoadDeck(Vec3{ 1000.0f, 100.0f, 750.0f }) &&
              !g.IsOnRoadDeck(Vec3{ 1000.0f, 100.0f, 0.0f }),
              "R9 IsOnRoadDeck matches bridge deck within |dz|<=320 cm and rejects overpass/underpass");

        ActorPose self{}; self.pos = { 0, 0, 0 }; self.fwdX = 1; self.rightY = 1; self.speedCmS = 2200.0f;
        AlliedCopCandidate cands[2]{
            { 0x401, Vec3{ 1000.0f, 80.0f, 0.0f }, 1200.0f, true }, // 10 m ahead, slow
            { 0x402, Vec3{ 800.0f, 350.0f, 0.0f }, 1000.0f, true }  // outside |lat| < 260
        };
        Vec3 outPos{}; float outSpd = 0.0f;
        Check(FindAheadAlliedCop(0x400, self, cands, 2, outPos, outSpd, 2200.0f) &&
              outPos.x == 1000.0f && outSpd == 1200.0f,
              "R9 FindAheadAlliedCop detects slower allied cop 2.5-22 m ahead in lane");
    }

    // 3. R11: 0.5x Heat escalation rate
    {
        float r1 = ComputeHeatEscalationRate(1, 50.0f, 1.0f);
        float rFast = ComputeHeatEscalationRate(1, 150.0f, 1.0f);
        float r5 = ComputeHeatEscalationRate(5, 150.0f, 1.0f);
        Check(std::fabs(r1 - (1.0f / 76.0f)) < 1e-4f &&
              rFast > r1 * 1.9f && r5 == 0.0f,
              "R11 ComputeHeatEscalationRate matches 0.5x baseline and speed multipliers");
    }

    // 4. R12: EvaluateDistanceGC (7 relocates -> 120 s cooldown -> DespawnCooldown; overBudget direct destroy)
    {
        DistanceGCState gc{};
        float farSec = 0.0f;
        int reloc = 0;
        for (int k = 0; k < 7; ++k) {
            DistanceGCAction act = DistanceGCAction::None;
            for (int step = 0; step < 10 && act == DistanceGCAction::None; ++step) {
                act = EvaluateDistanceGC(gc, farSec, true, false, false, 30000.0f, 0.25f);
            }
            if (act == DistanceGCAction::RelocateAhead) ++reloc;
        }
        DistanceGCAction after7Near = DistanceGCAction::None;
        for (int step = 0; step < 10 && after7Near == DistanceGCAction::None; ++step) {
            after7Near = EvaluateDistanceGC(gc, farSec, true, false, false, 30000.0f, 0.25f);
        }
        DistanceGCAction after7Orphan = DistanceGCAction::None;
        for (int step = 0; step < 10 && after7Orphan == DistanceGCAction::None; ++step) {
            after7Orphan = EvaluateDistanceGC(gc, farSec, true, false, false, 70000.0f, 0.25f);
        }
        DistanceGCAction overB = DistanceGCAction::None;
        for (int step = 0; step < 10 && overB == DistanceGCAction::None; ++step) {
            overB = EvaluateDistanceGC(gc, farSec, true, false, true, 30000.0f, 0.25f);
        }
        Check(reloc == 7 && gc.frontRespawnCooldownSec >= 119.0f &&
              after7Near == DistanceGCAction::None &&
              after7Orphan == DistanceGCAction::DespawnCooldown &&
              overB == DistanceGCAction::DespawnOverBudget,
              "R12 EvaluateDistanceGC relocates 7 distant cops, preserves 300m chasers during cooldown, despawns >650m/overBudget");
    }

    // 5. R13: Non-stacking grip multiplier & Duro DiffLock 4H/2H selector
    {
        auto duro = ClassifyVehicleCapability("Duro_C", 2, 1.0f);
        auto muhan = ClassifyVehicleCapability("Muhan_Police_C", 3, 1.0f);
        auto sedan = ClassifyVehicleCapability("Police_C", 1, 0.5f);
        Check(std::fabs(ComputeEffectiveGripMultiplier(duro, true, 25) - 1.25f) < 1e-3f &&
              std::fabs(ComputeEffectiveGripMultiplier(muhan, true, 25) - 1.10f) < 1e-3f &&
              std::fabs(ComputeEffectiveGripMultiplier(sedan, true, 25) - 1.25f) < 1e-3f &&
              std::fabs(ComputeEffectiveGripMultiplier(sedan, false, 25) - 1.0f) < 1e-3f,
              "R13 ComputeEffectiveGripMultiplier applies non-stacking Rhino & paved sedan boosts");

        DuroDiffLockInfo inv{ false, 0, 1, 0 };
        float offS = 0, pavS = 0;
        Check(SelectDuroDiffLockTarget(inv, true, false, PoliceDriveMode::OffroadRecovery, offS, pavS, 0.2f) == -1,
              "R13 SelectDuroDiffLockTarget ignores invalid DuroDiffLockInfo");

        DuroDiffLockInfo dl{ true, 0 /*2H*/, 1 /*4H*/, 0 /*active=2H*/ };
        int8_t tOff = SelectDuroDiffLockTarget(dl, true, true, PoliceDriveMode::PursuitRoad, offS, pavS, 0.1f);
        dl.activeIdx = tOff;
        int8_t tLock = SelectDuroDiffLockTarget(dl, false, true, PoliceDriveMode::UTurnHandbrake, offS, pavS, 0.5f);
        int8_t tPav = dl.activeIdx;
        for (int i = 0; i < 6; ++i) {
            tPav = SelectDuroDiffLockTarget(dl, false, true, PoliceDriveMode::PursuitRoad, offS, pavS, 0.2f);
        }
        Check(tOff == 1 && tLock == 1 && tPav == 0,
              "R13 Duro DiffLock switches 4H offroad/hunter, locks in UTurnHandbrake, reverts 2H paved");
    }

    // 6. R14: Low-Speed Boxing (1/2/3/4 cops, hysteresis, <2 offroad exception & |dz|<=5.5m, terrainSafety, rotation, Swarm mutual exclusion)
    {
        BoxingState bs{};
        BoxingCoordInput bi{};
        bi.heat = 2; bi.playerSpeedKph = 12.0f; bi.playerFwdX = 1.0f; bi.playerRightY = 1.0f; bi.dt = 0.1f;

        std::array<BoxingUnitInput, 4> bu{};
        bu[0] = { 0x501, Vec3{ +400, 0, 0 }, 400.0f, false };
        bu[1] = { 0x502, Vec3{ -400, 0, 0 }, 400.0f, false };
        bu[2] = { 0x503, Vec3{ 0, -240, 0 }, 240.0f, false };
        bu[3] = { 0x504, Vec3{ 0, +240, 0 }, 240.0f, false };

        UpdateBoxingCoordinator(bs, bi, bu.data(), 1);
        Check(!bs.active, "R14 Low-Speed Box stays inactive with 1 cop");

        UpdateBoxingCoordinator(bs, bi, bu.data(), 2);
        Check(bs.active && bs.frontUnit == 0x501 && bs.rearUnit == 0x502 && bs.assignmentCount == 2,
              "R14 Low-Speed Box assigns Front+Rear with 2 cops");

        bs.reassignTimerSec = 0.0f;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 3);
        Check(bs.assignmentCount == 3 && (bs.leftUnit != 0 || bs.rightUnit != 0),
              "R14 Low-Speed Box adds Door blocker with 3 cops");

        bs.reassignTimerSec = 0.0f;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 4);
        Check(bs.assignmentCount == 4 && bs.leftUnit != 0 && bs.rightUnit != 0,
              "R14 Low-Speed Box fills all 4 slots with >= 4 cops");

        // Hysteresis: stays active at 29.5 kph paved, exits at 32.5 kph paved
        bi.playerSpeedKph = 29.5f;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 4);
        bool stayed29 = bs.active;
        bi.playerSpeedKph = 32.5f;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 4);
        Check(stayed29 && !bs.active,
              "R14 Low-Speed Box hysteresis holds at 29.5 kph and exits >= 32 kph paved");

        // Dynamic rotation reassignment on 180-deg player heading flip
        bs = BoxingState{};
        bi.playerSpeedKph = 10.0f; bi.playerFwdX = 1.0f; bi.playerRightY = 1.0f;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 2);
        uintptr_t origF = bs.frontUnit;
        bi.playerFwdX = -1.0f; bi.playerRightY = -1.0f;
        for (int i = 0; i < 4; ++i) UpdateBoxingCoordinator(bs, bi, bu.data(), 2);
        Check(bs.frontUnit != origF && bs.rearUnit == origF,
              "R14 Low-Speed Box dynamically reassigns Front/Rear on player rotation");

        // Offroad < 2 offroad-capable exception + |dz| <= 5.5 m filter
        BoxingState bsOff{};
        BoxingCoordInput biOff{};
        biOff.heat = 2; biOff.playerOffroad = true; biOff.playerSpeedKph = 35.0f;
        biOff.playerFwdX = 1.0f; biOff.playerRightY = 1.0f; biOff.dt = 0.1f;
        std::array<BoxingUnitInput, 2> buOff{};
        buOff[0] = { 0x601, Vec3{ 300, 0, 0 }, 300.0f, true };
        buOff[1] = { 0x602, Vec3{ -300, 0, 800.0f }, 850.0f, false }; // |dz| = 8 m > 5.5 m -> rejected!
        UpdateBoxingCoordinator(bsOff, biOff, buOff.data(), 2);
        bool rejectedOverpass = !bsOff.boxingOffroadAllowed;

        buOff[1].pos.z = 100.0f; // |dz| = 1 m <= 5.5 m -> allowed!
        UpdateBoxingCoordinator(bsOff, biOff, buOff.data(), 2);
        Check(rejectedOverpass && bsOff.active && bsOff.boxingOffroadAllowed,
              "R14 Offroad < 2 exception enables nearby <=5.5m sedans and rejects >5.5m overpass");

        // EvaluateLowSpeedBoxTactic
        LowSpeedBoxInput lbi{};
        lbi.slot = BoxSlot::Front; lbi.copPos = { 460, 0, 0 }; lbi.playerPos = { 0, 0, 0 };
        lbi.playerFwdX = 1.0f; lbi.playerRightY = 1.0f;
        auto lboF = EvaluateLowSpeedBoxTactic(lbi);
        lbi.slot = BoxSlot::Rear; lbi.copPos = { -400, 0, 0 };
        auto lboR = EvaluateLowSpeedBoxTactic(lbi);
        Check(lboF.driveMode == PoliceDriveMode::BoxFront && lboF.holdFullBrake &&
              lboR.driveMode == PoliceDriveMode::BoxRear && lboR.pinForward,
              "R14 EvaluateLowSpeedBoxTactic drives BoxFront hold and BoxRear forward pin");

        // Mutual exclusion: swarmActive clears BoxingState; allowed during Swarm cooldown
        bi.swarmActive = true;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 2);
        bool clearedDuringSwarm = !bs.active;
        bi.swarmActive = false;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 2);
        Check(clearedDuringSwarm && bs.active,
              "R14 Boxing clears while Swarm is active and resumes during Swarm cooldown");

        // terrainSafety cliff veto in SolveOffroadPolarSteering
        OffroadPolarScan cliff{};
        cliff.valid = true; cliff.maxRangeCm = 2800.0f;
        cliff.terrainSafety = { 1.0f, 1.0f, 0.8f, 0.0f, 0.0f, 0.0f, 0.8f, 1.0f, 1.0f };
        auto cliffAvoid = SolveOffroadPolarSteering(cliff, Vec3{ 0, 0, 0 }, 1, 0, 0, 1,
                                                    Vec3{ 5000, 0, 0 }, 0.0f, false, 2800.0f);
        cliff.terrainSafety.fill(0.0f);
        auto cliffBoxed = SolveOffroadPolarSteering(cliff, Vec3{ 0, 0, 0 }, 1, 0, 0, 1,
                                                    Vec3{ 5000, 0, 0 }, 0.0f, false, 2800.0f);
        Check(!cliffAvoid.needReverseEscape && std::fabs(cliffAvoid.chosenAngleDeg) >= 30.0f &&
              cliffBoxed.needReverseEscape,
              "R14 OffroadPolarScan terrainSafety steers around cliff and triggers reverse when boxed");
    }

    // 7. R14: High-Speed U-Turn (2WD HandBrake vs 4WD TrailBrake + ClutchDrop + <32 kph fallback)
    {
        // Path A: 2WD / Duro-2H at 75 kph
        HighSpeedUTurnState st2{};
        HighSpeedUTurnInput in2{};
        in2.active = true; in2.is4WDActive = false;
        in2.speedCmS = 2083.0f; in2.fwdSpeedCmS = 2083.0f;
        in2.headingErrRad = 2.5f; in2.preferredTurnSign = 1.0f; in2.dt = 0.1f;

        auto o2Init = EvaluateHighSpeedUTurn(st2, in2);
        bool hbUsed = (o2Init.phase == HighSpeedUTurnPhase::Initiate && o2Init.handBrake >= 0.99f);
        in2.yawRateRadS = 1.6f; // triggers transition to CounterSteerCatch
        EvaluateHighSpeedUTurn(st2, in2);
        in2.headingErrRad = 0.7f; in2.latSpeedCmS = -250.0f;
        auto o2Catch = EvaluateHighSpeedUTurn(st2, in2);
        Check(hbUsed && o2Catch.phase == HighSpeedUTurnPhase::CounterSteerCatch && o2Catch.handBrake == 0.0f,
              "R14 2WD HighSpeedUTurn pulls HandBrake=1.0 then releases into CounterSteerCatch");

        // Path B: 4WD (Muhan_Police / Duro-4H) TrailBrake + ClutchDrop + FallbackReverse < 32 kph
        HighSpeedUTurnState st4{};
        HighSpeedUTurnInput in4{};
        in4.active = true; in4.is4WDActive = true;
        in4.speedCmS = 2083.0f; in4.fwdSpeedCmS = 2083.0f;
        in4.headingErrRad = 2.6f; in4.oppSideClearCm = 300.0f; in4.dt = 0.12f;

        auto oFlick = EvaluateHighSpeedUTurn(st4, in4);
        auto oTrail = EvaluateHighSpeedUTurn(st4, in4);
        EvaluateHighSpeedUTurn(st4, in4); // advances TrailBrake -> ClutchDrop
        auto oClutch = EvaluateHighSpeedUTurn(st4, in4);
        EvaluateHighSpeedUTurn(st4, in4); // totalTimer ~0.60 s
        in4.speedCmS = 800.0f; in4.fwdSpeedCmS = 800.0f; // < 32 kph
        auto oFall = EvaluateHighSpeedUTurn(st4, in4);
        Check(oFlick.phase == HighSpeedUTurnPhase::CounterFlick && oFlick.handBrake == 0.0f &&
              oTrail.phase == HighSpeedUTurnPhase::TrailBrake && oTrail.handBrake == 0.0f &&
              oTrail.brake > 0.65f && oTrail.clutch >= 0.99f && oTrail.throttle > 0.80f &&
              oClutch.phase == HighSpeedUTurnPhase::ClutchDrop && oClutch.clutch == 0.0f && oClutch.throttle >= 0.99f &&
              oFall.phase == HighSpeedUTurnPhase::FallbackReverse && oFall.fallbackToReverse,
              "R14 4WD HighSpeedUTurn runs TrailBrake+ClutchDrop (HB=0) and <32 kph FallbackReverse");
    }
}

static void TestGate2EdgeCaseRegressions() {
    using namespace ai;

    // 1. SolveOffroadPolarSteering: all-cliff (terrainSafety=0) triggers reverse even with goalDist = 300 cm (< 800 cm)
    {
        OffroadPolarScan cliffClose{};
        cliffClose.valid = true;
        cliffClose.maxRangeCm = 2800.0f;
        cliffClose.terrainSafety.fill(0.0f);
        auto res = SolveOffroadPolarSteering(cliffClose, Vec3{ 0, 0, 0 }, 1.0f, 0.0f, 0.0f, 1.0f,
                                             Vec3{ 300.0f, 0.0f, 0.0f }, 0.0f, false, 2800.0f);
        Check(res.needReverseEscape,
              "Gate2 Reg: all-cliff terrainSafety=0 triggers reverse escape even at goalDist=300cm");
    }

    // 2. SelectBestRoadReentry: elevated overpass-only road (z=1200 above cop at z=0) returns false
    {
        std::vector<RawRoadNode> raw(5);
        for (int k = 0; k < 5; ++k) {
            raw[k].pos = Vec3{ k * 1500.0f, 0.0f, 1200.0f };
            raw[k].dir = Vec3{ 1.0f, 0.0f, 0.0f };
            raw[k].right = Vec3{ 0.0f, 1.0f, 0.0f };
            if (k < 4) raw[k].edges.push_back({ k + 1, 1500.0f, 1500.0f, 0 });
        }
        RoadGraph gOver;
        gOver.BuildFromRaw(raw);
        OffroadPolarScan clearScan{};
        clearScan.valid = true;
        Vec3 outPos{}; float otx = 0, oty = 0;
        bool ok = SelectBestRoadReentry(gOver, clearScan, Vec3{ 0.0f, 500.0f, 0.0f },
                                        1.0f, 0.0f, 0.0f, 1.0f,
                                        Vec3{ 6000.0f, 0.0f, 1200.0f }, true, outPos, otx, oty);
        Check(!ok, "Gate2 Reg: SelectBestRoadReentry rejects overpass nodes (>4m Z) and returns false");
    }

    // 3. UpdateBoxingCoordinator: offroad + 1 offroadCapable + 1 overpass sedan (|dz|=551 > 550) clears active state
    {
        BoxingState bs{};
        BoxingCoordInput bi{};
        bi.heat = 2; bi.playerOffroad = true; bi.playerSpeedKph = 20.0f;
        bi.playerPos = { 0, 0, 0 }; bi.playerFwdX = 1.0f; bi.playerRightY = 1.0f; bi.dt = 0.1f;

        std::array<BoxingUnitInput, 2> bu{};
        bu[0] = { 0x701, Vec3{ 300.0f, 0.0f, 0.0f }, 300.0f, true };
        bu[1] = { 0x702, Vec3{ -300.0f, 0.0f, 551.0f }, 630.0f, false }; // overpass |dz|=551 > 550

        UpdateBoxingCoordinator(bs, bi, bu.data(), 2);
        Check(!bs.active && bs.assignmentCount == 0 && !bs.boxingOffroadAllowed,
              "Gate2 Reg: offroad Boxing stays inactive (no phantom state) when only 2nd unit is >550cm overpass");
    }

    // 5. EvaluateHighSpeedUTurn Path B ClutchDrop <32 kph fallback at exact dt=0.12f x 5 ticks (0.59999996f)
    {
        HighSpeedUTurnState st{};
        HighSpeedUTurnInput in{};
        in.active = true; in.is4WDActive = true;
        in.speedCmS = 2083.0f; in.fwdSpeedCmS = 2083.0f;
        in.headingErrRad = 2.6f; in.oppSideClearCm = 300.0f; in.dt = 0.12f;

        EvaluateHighSpeedUTurn(st, in); // tick 1: CounterFlick -> TrailBrake (0.12)
        EvaluateHighSpeedUTurn(st, in); // tick 2: TrailBrake (0.24)
        EvaluateHighSpeedUTurn(st, in); // tick 3: TrailBrake -> ClutchDrop (0.36)
        EvaluateHighSpeedUTurn(st, in); // tick 4: ClutchDrop (0.48)
        in.speedCmS = 800.0f; in.fwdSpeedCmS = 800.0f; // < 32 kph on tick 5 (totalTimer = 0.59999996 >= 0.595)
        auto out5 = EvaluateHighSpeedUTurn(st, in);
        Check(out5.phase == HighSpeedUTurnPhase::FallbackReverse && out5.fallbackToReverse,
              "Gate2 Reg: 4WD ClutchDrop <32 kph fallback triggers cleanly at 5x0.12f ticks");
    }
}

static void TestM55BugfixesAndHardening() {
    using namespace ai;

    // 1. ValidateGroundSnapZ: sky-respawn gz=0 rejection, normalZ threshold, NaN/Inf
    {
        const float nanVal = std::numeric_limits<float>::quiet_NaN();
        const float infVal = std::numeric_limits<float>::infinity();
        Check(ValidateGroundSnapZ(1500.0f, 1200.0f, 0.95f, 0.70f, 1000.0f) &&
              ValidateGroundSnapZ(2200.0f, 1200.0f, 0.70f, 0.70f, 1000.0f),
              "M5.5 ValidateGroundSnapZ accepts finite groundZ within 1000 cm and minNormalZ");
        Check(!ValidateGroundSnapZ(0.0f, 2500.0f, 1.00f, 0.70f, 1000.0f),
              "M5.5 ValidateGroundSnapZ rejects gz=0 when roadZ > 1000 cm (sky-respawn fix)");
        Check(!ValidateGroundSnapZ(1200.0f, 1200.0f, 0.65f, 0.70f, 1000.0f) &&
              !ValidateGroundSnapZ(nanVal, 1200.0f, 1.00f, 0.70f, 1000.0f) &&
              !ValidateGroundSnapZ(infVal, 1200.0f, 1.00f, 0.70f, 1000.0f) &&
              !ValidateGroundSnapZ(1200.0f, 1200.0f, nanVal, 0.70f, 1000.0f),
              "M5.5 ValidateGroundSnapZ rejects low normalZ, NaN, and Inf");
    }

    // 2. IsOnRoadDeck (pavedOnly=true, maxLateralCm=420): 28m spacing, crossroad widening, grass & dirt rejection
    {
        std::vector<RawRoadNode> raw(5);
        // Paved highway segment 0 -> 1 with 28 m (2800 cm) longitudinal spacing
        raw[0].pos = { 0.0f, 0.0f, 0.0f };       raw[0].dir = { 1, 0, 0 }; raw[0].right = { 0, 1, 0 };
        raw[1].pos = { 2800.0f, 0.0f, 0.0f };    raw[1].dir = { 1, 0, 0 }; raw[1].right = { 0, 1, 0 };
        raw[0].edges.push_back({ 1, 2800.0f, 2800.0f, 0 });
        // Crossroad node 2 at x=6000 (crossroadId = 7)
        raw[2].pos = { 6000.0f, 0.0f, 0.0f };    raw[2].dir = { 1, 0, 0 }; raw[2].right = { 0, 1, 0 };
        raw[2].crossroadId = 7;
        // Unpaved/dirt road 3 -> 4 at y=3000 (flags = 1)
        raw[3].pos = { 0.0f, 3000.0f, 0.0f };    raw[3].dir = { 1, 0, 0 }; raw[3].right = { 0, 1, 0 };
        raw[3].flags = 1;
        raw[4].pos = { 2000.0f, 3000.0f, 0.0f }; raw[4].dir = { 1, 0, 0 }; raw[4].right = { 0, 1, 0 };
        raw[4].flags = 1;
        raw[3].edges.push_back({ 4, 2000.0f, 2000.0f, 0 });

        RoadGraph g;
        g.BuildFromRaw(raw);

        // Midpoint of 28m segment at (1400, 0, 0) & lane offset (1300, 150, 0) -> on paved deck
        bool onMid28m = g.IsOnRoadDeck(Vec3{ 1400.0f, 0.0f, 0.0f }, 1400.0f, 320.0f, true, 420.0f) &&
                        g.IsOnRoadDeck(Vec3{ 1300.0f, 150.0f, 0.0f }, 1400.0f, 320.0f, true, 420.0f);
        // Slightly offroad grass at (1300, 480, 0): within 1400cm node radius, but 480 > 420cm lateral -> rejected!
        bool offGrass = g.IsOnRoadDeck(Vec3{ 1300.0f, 480.0f, 0.0f }, 1400.0f, 320.0f, true, 420.0f);
        // Crossroad widened to 650 cm: (6000, 600, 0) accepted, (6000, 720, 0) rejected
        bool onCross = g.IsOnRoadDeck(Vec3{ 6000.0f, 600.0f, 0.0f }, 1400.0f, 320.0f, true, 420.0f);
        bool offCross = g.IsOnRoadDeck(Vec3{ 6000.0f, 720.0f, 0.0f }, 1400.0f, 320.0f, true, 420.0f);
        // Dirt node rejected when pavedOnly=true, accepted when pavedOnly=false
        bool dirtRejected = g.IsOnRoadDeck(Vec3{ 1000.0f, 3000.0f, 0.0f }, 1400.0f, 320.0f, true, 420.0f);
        bool dirtAllowed = g.IsOnRoadDeck(Vec3{ 1000.0f, 3000.0f, 0.0f }, 1400.0f, 320.0f, false, 420.0f);

        Check(onMid28m && !offGrass && onCross && !offCross && !dirtRejected && dirtAllowed,
              "M5.5 IsOnRoadDeck pavedOnly+420cm passes 28m/crossroad & rejects grass/dirt");
    }

    // 3. Junction & T-turn braking + BuildHeadingPrependedPolyline lateral-kink immunity
    {
        // Sharp 90-deg T-turn right ahead (4m away -> brakeDistM = 0) brakes to <= 9.5 m/s (~22-33 kph)
        Vec3 tTurn[3] = { { 0.0f, 0.0f, 0.0f }, { 1000.0f, 0.0f, 0.0f }, { 1000.0f, 1000.0f, 0.0f } };
        float tTurnCap = ComputeLookaheadBrakeTargetSpeed(tTurn, 3, Vec3{ 600.0f, 0.0f, 0.0f }, 7.6f, 6.5f);
        Check(tTurnCap >= 600.0f && tTurnCap <= 950.0f,
              "M5.5 ComputeLookaheadBrakeTargetSpeed brakes >=55 deg T-turn to ~22-33 kph (<=9.5 m/s)");

        // Sharp ~75 deg (1.30 rad) junction applies visibility margin while gentle 40 deg fork stays curvature-driven
        Vec3 jTurn[3] = {
            { 0.0f, 0.0f, 0.0f },
            { 1000.0f, 0.0f, 0.0f },
            { 1000.0f + 1000.0f * std::cos(1.30f), 1000.0f * std::sin(1.30f), 0.0f }
        };
        uint8_t jFlags[3] = { 0, 1, 0 };
        float capNoFlag = ComputeLookaheadBrakeTargetSpeed(jTurn, 3, Vec3{ 600.0f, 0.0f, 0.0f }, 7.6f, 6.5f, nullptr);
        float capWithFlag = ComputeLookaheadBrakeTargetSpeed(jTurn, 3, Vec3{ 600.0f, 0.0f, 0.0f }, 7.6f, 6.5f, jFlags);
        Check(capWithFlag < capNoFlag && capWithFlag >= 600.0f,
              "M5.5 junctionFlags applies visibility margin on sharp >=1.15 rad urban junction turn");

        // Multi-lane 3 m (300 cm) lateral offset: close/behind points skipped so straight highway does NOT false-brake
        Vec3 ahead[5] = {
            { -200.0f, 300.0f, 0.0f }, // behind (longFwd < 200) -> skip
            {  300.0f, 300.0f, 0.0f }, // close (dist2D = 424 < 500) -> skip!
            { 2000.0f, 300.0f, 0.0f },
            { 4000.0f, 300.0f, 0.0f },
            { 6000.0f, 300.0f, 0.0f }
        };
        uint8_t aheadJ[5] = { 0, 0, 1, 0, 0 };
        Vec3 outPts[8]{};
        uint8_t outJ[8]{};
        int outCnt = BuildHeadingPrependedPolyline(Vec3{ 0.0f, 0.0f, 0.0f }, 1.0f, 0.0f,
                                                   ahead, 5, outPts, 8, aheadJ, outJ);
        float straightOffsetCap = ComputeLookaheadBrakeTargetSpeed(outPts, outCnt, Vec3{ 0.0f, 0.0f, 0.0f },
                                                                   7.6f, 6.5f, outJ);
        Check(outCnt == 5 && outPts[0].x == -800.0f && outPts[1].x == 0.0f &&
              outPts[2].x == 2000.0f && outJ[2] == 1 && straightOffsetCap > 2500.0f,
              "M5.5 BuildHeadingPrependedPolyline skips <500cm/<200cm pts (no 3m-lane false braking)");
    }

    // 4. EvaluateKinematicTrafficAvoidance: same-dir & oncoming TTC, lane change vs both-sides-blocked brake
    {
        TrafficAvoidanceInput in{};
        in.copPos = { 0.0f, 0.0f, 0.0f };
        in.copFwdX = 1.0f; in.copFwdY = 0.0f;
        in.copRightX = 0.0f; in.copRightY = 1.0f;
        in.copVel = { 3000.0f, 0.0f, 0.0f };
        in.copSpeedCmS = 3000.0f;
        in.corridorMinLeftCm = -420.0f;
        in.corridorMaxRightCm = +420.0f;
        in.offroadAllowed = false;

        // A. Slow same-direction civilian 50 m ahead (TTC ~ (5000-480)/(3000-1000) = 2.26 s <= 3.2 s)
        NearbyVehicleSample slowAhead{};
        slowAhead.actor = 0xA01;
        slowAhead.pos = { 5000.0f, 0.0f, 0.0f };
        slowAhead.vel = { 1000.0f, 0.0f, 0.0f };
        auto resSame = EvaluateKinematicTrafficAvoidance(in, &slowAhead, 1);
        Check(resSame.threatFound && !resSame.mustBrake && resSame.threatActor == 0xA01 &&
              resSame.minTtcSec <= 3.2f && resSame.chosenSide != 0 &&
              resSame.lateralBiasCm >= in.corridorMinLeftCm &&
              resSame.lateralBiasCm <= in.corridorMaxRightCm,
              "M5.5 KinematicTrafficAvoidance detects 50m same-dir civilian and picks clear corridor lane");

        // B. Fast oncoming civilian 75 m ahead (closing 6000 cm/s -> TTC ~ 1.17 s) with left side blocked
        NearbyVehicleSample oncoming[2]{};
        oncoming[0].actor = 0xA02;
        oncoming[0].pos = { 7500.0f, 0.0f, 0.0f };
        oncoming[0].vel = { -3000.0f, 0.0f, 0.0f };
        oncoming[1].actor = 0xA03;
        oncoming[1].pos = { 6500.0f, -280.0f, 0.0f };
        oncoming[1].vel = { 0.0f, 0.0f, 0.0f };
        auto resOnc = EvaluateKinematicTrafficAvoidance(in, oncoming, 2);
        Check(resOnc.threatFound && !resOnc.mustBrake && resOnc.chosenSide == +1 &&
              resOnc.lateralBiasCm >= +160.0f && resOnc.lateralBiasCm <= in.corridorMaxRightCm,
              "M5.5 KinematicTrafficAvoidance detects 75m oncoming threat and steers into open right lane");

        // C. Both left and right lanes blocked -> mustBrake = true with bounded maxSafeSpeedCmS
        NearbyVehicleSample allBlocked[3] = { oncoming[0], oncoming[1], oncoming[1] };
        allBlocked[2].actor = 0xA04;
        allBlocked[2].pos = { 6500.0f, +280.0f, 0.0f };
        auto resBlk = EvaluateKinematicTrafficAvoidance(in, allBlocked, 3);
        Check(resBlk.threatFound && resBlk.mustBrake && resBlk.chosenSide == 0 &&
              resBlk.maxSafeSpeedCmS > 0.0f && resBlk.maxSafeSpeedCmS <= 3500.0f,
              "M5.5 KinematicTrafficAvoidance sets mustBrake and bounded maxSafeSpeed when boxed in");
    }

    // 5. Strict on-road breadcrumbing + ComputeEffectivePursuitSpeedCap precedence
    {
        std::vector<RawRoadNode> raw(5);
        for (int k = 0; k < 5; ++k) {
            raw[k].pos = { k * 1000.0f, 0.0f, 0.0f };
            raw[k].dir = { 1, 0, 0 };
            raw[k].right = { 0, 1, 0 };
            if (k < 4) raw[k].edges.push_back({ k + 1, 1000.0f, 1000.0f, 0 });
        }
        RoadGraph g;
        g.BuildFromRaw(raw);

        SuspectLearner learner;
        learner.ResetAllLearning();
        // Samples 0..2 on paved road, 3 stale onRoad=true but >420cm off paved deck (y=600), 4 !onRoad
        learner.RecordPlayerSample({    0.0f,   0.0f, 0.0f }, 1, 0, 2200.0f, true,  false, 0.0f, 0, 0.2f);
        learner.RecordPlayerSample({  500.0f,   0.0f, 0.0f }, 1, 0, 2200.0f, true,  false, 0.0f, 0, 0.2f);
        learner.RecordPlayerSample({ 1000.0f,   0.0f, 0.0f }, 1, 0, 2200.0f, true,  false, 0.0f, 1, 0.2f);
        learner.RecordPlayerSample({ 1500.0f, 600.0f, 0.0f }, 1, 0, 2200.0f, true,  false, 0.0f, 1, 0.2f); // stale onRoad=true!
        learner.RecordPlayerSample({ 2000.0f, 700.0f, 0.0f }, 1, 0, 2200.0f, false, false, 0.0f, 2, 0.2f);

        Vec3 aim{}; float spd = 0, tx = 0, ty = 0;
        // Stops before stale offroad sample (aim.x <= 1000.0f)
        bool okOnRoad = learner.FindTrailLookahead(Vec3{ 0.0f, 0.0f, 0.0f }, 1.0f, 0.0f, 2000.0f,
                                                   aim, spd, tx, ty, true, &g);
        // Rejects perpendicular (>90-deg / align <= 0.35) cop heading
        bool okPerp = learner.FindTrailLookahead(Vec3{ 0.0f, 0.0f, 0.0f }, 0.0f, 1.0f, 1000.0f,
                                                 aim, spd, tx, ty, true, &g);
        // ExtractTrailAheadPoints stops before offroad / stale-offroad samples (only 3 paved pts)
        Vec3 pts[8]{};
        int exCnt = learner.ExtractTrailAheadPoints(Vec3{ 0.0f, 0.0f, 0.0f }, 1.0f, 0.0f, 4000.0f,
                                                    pts, 8, true, &g);
        int exPerp = learner.ExtractTrailAheadPoints(Vec3{ 0.0f, 0.0f, 0.0f }, 0.2f, 0.98f, 4000.0f,
                                                     pts, 8, true, &g);
        Check(okOnRoad && aim.x <= 1000.0f && !okPerp && exCnt == 3 && exPerp == 0,
              "M5.5 Strict onRoad breadcrumbing rejects stale offroad & align<=0.35");

        // ComputeEffectivePursuitSpeedCap precedence
        float normalCap = ComputeEffectivePursuitSpeedCap(2000.0f, false, 0.0f,
                                                          5500.0f, 5800.0f, 2400.0f, 3500.0f, false, 1e6f);
        float contactBrake = ComputeEffectivePursuitSpeedCap(2000.0f, true, 4800.0f,
                                                             5500.0f, 5800.0f, 2400.0f, 3500.0f, false, 1e6f);
        float ramPushCap = ComputeEffectivePursuitSpeedCap(2000.0f, true, 6000.0f,
                                                           5200.0f, 5800.0f, 1800.0f, 2100.0f, true, 4900.0f);
        Check(std::fabs(normalCap - 2400.0f) < 1.0f &&
              std::fabs(contactBrake - 2400.0f) < 1.0f &&
              std::fabs(ramPushCap - 4900.0f) < 1.0f,
              "M5.5 ComputeEffectivePursuitSpeedCap enforces min(heat,profile), brake/slip & ramPush");
    }

    // 6. EvaluateWorldAuthority
    Check(EvaluateWorldAuthority(0x1000, 0x2000) &&
          !EvaluateWorldAuthority(0x1000, 0) &&
          !EvaluateWorldAuthority(0, 0x2000) &&
          !EvaluateWorldAuthority(0, 0),
          "M5.5 EvaluateWorldAuthority requires non-null world AND authorityGameMode");

    // 7. Offroad Low-Speed Boxing speed cap: <= 40 kph entry, >= 45 kph exit, never at 100 kph
    {
        BoxingState bs{};
        BoxingCoordInput bi{};
        bi.heat = 2; bi.playerOffroad = true; bi.playerFwdX = 1.0f; bi.playerRightY = 1.0f; bi.dt = 0.1f;
        std::array<BoxingUnitInput, 2> bu{};
        bu[0] = { 0x801, Vec3{ +400, 0, 0 }, 400.0f, true };
        bu[1] = { 0x802, Vec3{ -400, 0, 0 }, 400.0f, true };

        bi.playerSpeedKph = 100.0f;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 2);
        bool refused100 = !bs.active;

        bi.playerSpeedKph = 41.0f;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 2);
        bool refused41 = !bs.active;

        bi.playerSpeedKph = 40.0f;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 2);
        bool entered40 = bs.active;

        bi.playerSpeedKph = 43.0f;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 2);
        bool stayed43 = bs.active;

        bi.playerSpeedKph = 45.0f;
        UpdateBoxingCoordinator(bs, bi, bu.data(), 2);
        bool exited45 = !bs.active;

        Check(refused100 && refused41 && entered40 && stayed43 && exited45,
              "M5.5 Offroad Boxing enters <=40 kph, holds <45 kph, exits >=45 kph (never at 100 kph)");
    }

    // 8. EvaluateHighSpeedUTurn Path A Initiate clutch = 1.0f alongside handBrake = 1.0f
    {
        HighSpeedUTurnState st{};
        HighSpeedUTurnInput in{};
        in.active = true; in.is4WDActive = false;
        in.speedCmS = 2000.0f; in.fwdSpeedCmS = 2000.0f;
        in.headingErrRad = 2.5f; in.preferredTurnSign = 1.0f; in.dt = 0.1f;
        auto out = EvaluateHighSpeedUTurn(st, in);
        Check(out.phase == HighSpeedUTurnPhase::Initiate &&
              out.handBrake >= 0.99f && out.clutch >= 0.99f,
              "M5.5 EvaluateHighSpeedUTurn Path A Initiate sets clutch=1.0f + handBrake=1.0f");
    }

    // 9. ShouldDestroyOnDistanceGC: true only for mod-spawned Rhino
    Check(ShouldDestroyOnDistanceGC(true) && !ShouldDestroyOnDistanceGC(false),
          "M5.5 ShouldDestroyOnDistanceGC destroys only mod-spawned Rhino (preserves vanilla pool)");

    // 10. SubsystemFaultGovernor & ShouldThrottleSubsystems
    {
        SubsystemFaultGovernor gov;
        bool transitions[6]{};
        for (int i = 0; i < 6; ++i) {
            transitions[i] = gov.RecordFault(ModSubsystem::Driver);
        }
        bool exactFifth = !transitions[0] && !transitions[1] && !transitions[2] &&
                          !transitions[3] && transitions[4] && !transitions[5];
        bool isolated = gov.IsDisabled(ModSubsystem::Driver) &&
                        !gov.IsDisabled(ModSubsystem::Director) &&
                        !gov.IsDisabled(ModSubsystem::Hud);
        gov.Reset();
        Check(exactFifth && isolated && !gov.IsDisabled(ModSubsystem::Driver),
              "M5.5 SubsystemFaultGovernor disables after 5 faults and resets cleanly");
        Check(!ShouldThrottleSubsystems(2500) && ShouldThrottleSubsystems(2501),
              "M5.5 ShouldThrottleSubsystems triggers strictly above 2500 us");
    }
}

static void TestM6Refinements() {
    using namespace ai;

    // 1. P1: PendingCommandMask lock-free EnqueueBit + DrainAll + PopNextIndex
    {
        PendingCommandMask mask{};
        mask.EnqueueBit(1u << 7);
        mask.EnqueueBit(1u << 1);
        mask.EnqueueBit(1u << 4);
        uint32_t drained = mask.DrainAll();
        bool clearedAfterDrain = (mask.DrainAll() == 0u);

        int idx0 = PendingCommandMask::PopNextIndex(drained);
        int idx1 = PendingCommandMask::PopNextIndex(drained);
        int idx2 = PendingCommandMask::PopNextIndex(drained);
        int idxDone = PendingCommandMask::PopNextIndex(drained);
        Check(clearedAfterDrain && idx0 == 1 && idx1 == 4 && idx2 == 7 &&
              idxDone == -1 && drained == 0u,
              "M6 P1 PendingCommandMask drains bits in ascending order and resets to 0");
    }

    // 2. P8: ComputePursuitHudLayout at 1280 vs 1920
    {
        auto l1280Open = ComputePursuitHudLayout(1280.0f, true, false);
        auto l1280Stress = ComputePursuitHudLayout(1280.0f, false, true);
        auto l1280Closed = ComputePursuitHudLayout(1280.0f, false, false);
        auto l1920Open = ComputePursuitHudLayout(1920.0f, true, true);

        float expectedCard1280 = 1280.0f * 0.36f; // 460.8 < 520
        float expectedMinX1280 = 18.0f + expectedCard1280 + 12.0f;
        float expectedCentered1280 = (1280.0f - 380.0f) * 0.5f;
        float expectedCentered1920 = (1920.0f - 380.0f) * 0.5f;

        Check(std::fabs(l1280Open.cardWidth - expectedCard1280) < 0.5f &&
              l1280Open.pursuitX >= expectedMinX1280 - 0.1f &&
              l1280Stress.pursuitX >= expectedMinX1280 - 0.1f &&
              std::fabs(l1280Closed.pursuitX - expectedCentered1280) < 0.5f &&
              std::fabs(l1920Open.cardWidth - 520.0f) < 0.5f &&
              std::fabs(l1920Open.pursuitX - expectedCentered1920) < 0.5f,
              "M6 P8 ComputePursuitHudLayout shifts at 1280 when F9/F8 open and centers at 1920");
    }

    // 3. P10: FormatSessionSummary (< 256 B with all 9 counters) & RotateTraceLogFiles (-prev1..3.log)
    {
        SessionSummaryStats stats{};
        stats.polTicks = 12345;
        stats.dmgBlocked = 67;
        stats.mistakes = 8;
        stats.slotEvict = 4;
        stats.ramContacts = 19;
        stats.brakeFights = 0;
        stats.stalls = 2;
        stats.shiftLoops = 1;
        stats.dropped = 3;
        std::string sum = FormatSessionSummary(stats);
        bool hasAll9 = sum.find("SESSION_SUMMARY") == 0 &&
                       sum.find("PolTicks=12345") != std::string::npos &&
                       sum.find("DmgBlocked=67") != std::string::npos &&
                       sum.find("Mistakes=8") != std::string::npos &&
                       sum.find("SlotEvict=4") != std::string::npos &&
                       sum.find("RamContacts=19") != std::string::npos &&
                       sum.find("BrakeFights=0") != std::string::npos &&
                       sum.find("Stalls=2") != std::string::npos &&
                       sum.find("ShiftLoops=1") != std::string::npos &&
                       sum.find("Dropped=3") != std::string::npos;
        Check(hasAll9 && sum.size() < 230 && sum.size() < 256,
              "M6 P10 FormatSessionSummary stays < 256 bytes and includes all 9 counters");

        wchar_t tmpRoot[MAX_PATH]{};
        GetTempPathW(MAX_PATH, tmpRoot);
        std::wstring dirW = std::wstring(tmpRoot) + L"mt_aioverhaul_logrot_test";
        CreateDirectoryW(dirW.c_str(), nullptr);

        char dirUtf8[MAX_PATH * 2]{};
        WideCharToMultiByte(CP_UTF8, 0, dirW.c_str(), -1, dirUtf8, sizeof(dirUtf8), nullptr, nullptr);
        std::string logA = std::string(dirUtf8) + "\\trace.log";

        auto wPath = [&](const wchar_t* name) { return dirW + L"\\" + name; };
        auto writeTag = [&](const wchar_t* name, const char* txt) {
            HANDLE h = CreateFileW(wPath(name).c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS,
                                   FILE_ATTRIBUTE_NORMAL, nullptr);
            if (h != INVALID_HANDLE_VALUE) {
                DWORD nw = 0;
                WriteFile(h, txt, (DWORD)std::strlen(txt), &nw, nullptr);
                CloseHandle(h);
            }
        };
        auto readTag = [&](const wchar_t* name) -> std::string {
            HANDLE h = CreateFileW(wPath(name).c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr,
                                   OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
            if (h == INVALID_HANDLE_VALUE) return {};
            char buf[64]{};
            DWORD nr = 0;
            ReadFile(h, buf, sizeof(buf) - 1, &nr, nullptr);
            CloseHandle(h);
            return std::string(buf, nr);
        };

        // Clean no-op when log does not yet exist
        bool noopOk = RotateTraceLogFiles(logA, 3);

        // Rotate 4 generations -> keeps newest 3 (-prev1, -prev2, -prev3)
        writeTag(L"trace.log", "gen1");
        bool r1 = RotateTraceLogFiles(logA, 3);
        writeTag(L"trace.log", "gen2");
        bool r2 = RotateTraceLogFiles(logA, 3);
        writeTag(L"trace.log", "gen3");
        bool r3 = RotateTraceLogFiles(logA, 3);
        writeTag(L"trace.log", "gen4");
        bool r4 = RotateTraceLogFiles(logA, 3);

        bool rotatedOk = noopOk && r1 && r2 && r3 && r4 &&
                         GetFileAttributesW(wPath(L"trace.log").c_str()) == INVALID_FILE_ATTRIBUTES &&
                         readTag(L"trace-prev1.log") == "gen4" &&
                         readTag(L"trace-prev2.log") == "gen3" &&
                         readTag(L"trace-prev3.log") == "gen2";

        DeleteFileW(wPath(L"trace.log").c_str());
        DeleteFileW(wPath(L"trace-prev1.log").c_str());
        DeleteFileW(wPath(L"trace-prev2.log").c_str());
        DeleteFileW(wPath(L"trace-prev3.log").c_str());
        RemoveDirectoryW(dirW.c_str());

        Check(rotatedOk,
              "M6 P10 RotateTraceLogFiles handles missing log and rotates -prev1..3.log cleanly");
    }
}

static void TestGate2PostFixRegressions() {
    using namespace ai;

    // 1. P10: FormatSessionSummary with UINT64_MAX across all 9 fields (< 256 B, valid NUL-terminated, no stack over-read)
    {
        SessionSummaryStats worst{};
        worst.polTicks = (std::numeric_limits<uint64_t>::max)();
        worst.dmgBlocked = (std::numeric_limits<uint64_t>::max)();
        worst.mistakes = (std::numeric_limits<uint64_t>::max)();
        worst.slotEvict = (std::numeric_limits<uint64_t>::max)();
        worst.ramContacts = (std::numeric_limits<uint64_t>::max)();
        worst.brakeFights = (std::numeric_limits<uint64_t>::max)();
        worst.stalls = (std::numeric_limits<uint64_t>::max)();
        worst.shiftLoops = (std::numeric_limits<uint64_t>::max)();
        worst.dropped = (std::numeric_limits<uint64_t>::max)();
        std::string sum = FormatSessionSummary(worst);
        Check(!sum.empty() && sum.size() < 256 &&
              std::strlen(sum.c_str()) == sum.size() &&
              sum.find("SESSION_SUMMARY") == 0,
              "Gate2 PostFix: FormatSessionSummary(UINT64_MAX) stays <256B with no over-read");
    }

    // 2. RoadGraph::IsOnRoadDeck on 28 m paved segment midpoint (y=150, y=350 true vs y=480 false)
    {
        std::vector<RawRoadNode> raw(2);
        raw[0].pos = { 0.0f, 0.0f, 0.0f };    raw[0].dir = { 1, 0, 0 }; raw[0].right = { 0, 1, 0 };
        raw[1].pos = { 2800.0f, 0.0f, 0.0f }; raw[1].dir = { 1, 0, 0 }; raw[1].right = { 0, 1, 0 };
        raw[0].edges.push_back({ 1, 2800.0f, 2800.0f, 0 });
        RoadGraph g28;
        g28.BuildFromRaw(raw);

        bool mid150 = g28.IsOnRoadDeck(Vec3{ 1400.0f, 150.0f, 0.0f }, 1400.0f, 320.0f, true, 420.0f);
        bool mid350 = g28.IsOnRoadDeck(Vec3{ 1400.0f, 350.0f, 0.0f }, 1400.0f, 320.0f, true, 420.0f);
        bool off480 = g28.IsOnRoadDeck(Vec3{ 1400.0f, 480.0f, 0.0f }, 1400.0f, 320.0f, true, 420.0f);
        Check(mid150 && mid350 && !off480,
              "Gate2 PostFix: IsOnRoadDeck 28m midpoint passes y=150/350cm and rejects y=480cm");
    }

    // 3. BuildHeadingPrependedPolyline + ComputeLookaheadBrakeTargetSpeed:
    //    - straight 5m/10m road (with/without junctionFlags) at 3.0m & 4.5m lateral offsets (>= 1e5 cm/s, no false brake)
    //    - < 5m (copX=1900, 1980) before 90-deg T-junction (<= 950 cm/s, brakes cleanly)
    {
        std::vector<Vec3> s10 = { {0,0,0}, {1000,0,0}, {2000,0,0}, {3000,0,0}, {4000,0,0} };
        std::vector<uint8_t> j10(5, 0);
        std::vector<Vec3> s5 = { {500,0,0}, {1000,0,0}, {2000,0,0}, {3000,0,0} };
        std::vector<uint8_t> j5 = { 1, 0, 0, 0 };

        bool noFalseBrake = true;
        for (float lat : { 300.0f, 450.0f }) {
            Vec3 cop{ 0.0f, lat, 0.0f };
            Vec3 p[16]{};
            uint8_t pj[16]{};
            int c10 = BuildHeadingPrependedPolyline(cop, 1.0f, 0.0f, s10.data(), (int)s10.size(), p, 16, j10.data(), pj);
            float cap10 = ComputeLookaheadBrakeTargetSpeed(p, c10, cop, 7.6f, 6.5f, pj);
            int c5 = BuildHeadingPrependedPolyline(cop, 1.0f, 0.0f, s5.data(), (int)s5.size(), p, 16, j5.data(), pj);
            float cap5 = ComputeLookaheadBrakeTargetSpeed(p, c5, cop, 7.6f, 6.5f, pj);
            if (cap10 < 1e5f || cap5 < 1e5f) noFalseBrake = false;
        }
        Check(noFalseBrake,
              "Gate2 PostFix: straight 5m/10m road at 3.0m/4.5m lateral offset has no false brake");

        std::vector<RawRoadNode> tRaw(6);
        tRaw[0].pos = { 0, 0, 0 }; tRaw[0].dir = { 1, 0, 0 };
        tRaw[1].pos = { 1000, 0, 0 }; tRaw[1].dir = { 1, 0, 0 };
        tRaw[2].pos = { 2000, 0, 0 }; tRaw[2].dir = { 1, 0, 0 }; tRaw[2].crossroadId = 1;
        tRaw[3].pos = { 2000, 1000, 0 }; tRaw[3].dir = { 0, 1, 0 };
        tRaw[4].pos = { 2000, 2000, 0 }; tRaw[4].dir = { 0, 1, 0 };
        tRaw[5].pos = { 2000, -1000, 0 }; tRaw[5].dir = { 0, -1, 0 };
        tRaw[0].edges.push_back({ 1, 1000, 1000, 0 });
        tRaw[1].edges.push_back({ 2, 1000, 1000, RoadGraph::kEdgeFlagCrossRoadTurn });
        tRaw[2].edges.push_back({ 3, 1000, 1000, RoadGraph::kEdgeFlagCrossRoadTurn });
        tRaw[3].edges.push_back({ 4, 1000, 1000, 0 });
        tRaw[2].edges.push_back({ 5, 1000, 1000, RoadGraph::kEdgeFlagCrossRoadTurn });
        RoadGraph tg;
        tg.BuildFromRaw(tRaw);

        bool tBrakesClean = true;
        for (float copX : { 1900.0f, 1980.0f }) {
            Vec3 copPos{ copX, 0.0f, 0.0f };
            Vec3 plyPos{ 2000.0f, 1500.0f, 0.0f };
            int32_t copN = tg.FindNearestAlignedNode(copPos, 1.0f, 0.0f, 6000.0f, 1200.0f, true);
            int32_t plyN = tg.FindNearestAlignedNode(plyPos, 0.0f, 1.0f, 6000.0f, 1200.0f, true);
            RoadPath dp{};
            tg.FindPath(copN, plyN, true, dp, 512, true);
            Vec3 rPts[32]{};
            uint8_t rJ[32]{};
            int rCnt = 0;
            for (int k = 0; k < dp.count && rCnt < 32; ++k) {
                int32_t curN = dp.nodes[(size_t)k];
                int32_t prevN = (k > 0) ? dp.nodes[(size_t)(k - 1)] : -1;
                int32_t nextN = (k + 1 < dp.count) ? dp.nodes[(size_t)(k + 1)] : -1;
                rPts[rCnt] = Vec3{ tg.Node(curN).x, tg.Node(curN).y, tg.Node(curN).z };
                rJ[rCnt] = tg.IsJunctionPathVertex(prevN, curN, nextN) ? 1 : 0;
                ++rCnt;
            }
            Vec3 pPts[34]{};
            uint8_t pJ[34]{};
            int pCnt = BuildHeadingPrependedPolyline(copPos, 1.0f, 0.0f, rPts, rCnt, pPts, 34, rJ, pJ);
            float cap = ComputeLookaheadBrakeTargetSpeed(pPts, pCnt, copPos, 7.6f, 6.5f, pJ);
            if (cap > 950.0f || cap < 550.0f) tBrakesClean = false;
        }
        Check(tBrakesClean,
              "Gate2 PostFix: <5m (copX=1900,1980) before 90-deg T-junction brakes cleanly <=950 cm/s");
    }

    // 4. EvaluateKinematicTrafficAvoidance: 60 kph cop vs 60 kph oncoming civilian at 75 m
    {
        TrafficAvoidanceInput in{};
        in.copPos = { 0.0f, 0.0f, 0.0f };
        in.copFwdX = 1.0f; in.copFwdY = 0.0f;
        in.copRightX = 0.0f; in.copRightY = 1.0f;
        in.copSpeedCmS = 1666.7f;
        in.copVel = { 1666.7f, 0.0f, 0.0f };
        in.corridorMinLeftCm = -420.0f;
        in.corridorMaxRightCm = +220.0f;
        in.offroadAllowed = false;

        NearbyVehicleSample onc{};
        onc.actor = 0xB01;
        onc.pos = { 7500.0f, 0.0f, 0.0f };
        onc.vel = { -1666.7f, 0.0f, 0.0f };
        auto res = EvaluateKinematicTrafficAvoidance(in, &onc, 1);
        Check(res.threatFound && !res.mustBrake && res.threatActor == 0xB01 &&
              res.minTtcSec <= 3.2f && res.chosenSide != 0 &&
              res.lateralBiasCm >= in.corridorMinLeftCm &&
              res.lateralBiasCm <= in.corridorMaxRightCm,
              "Gate2 PostFix: 60kph cop detects 60kph oncoming civilian at 75m and picks open lane");
    }

    // 5. R12 DistanceGC over-budget pack-cap baseline check (activeCount >= cap marks far unit overBudget)
    {
        auto& dir = PursuitDirector::Get();
        dir.ClearUnitsForTest();
        DirectorConfig cfg{};
        cfg.maxPoliceByHeat[1] = 2;
        dir.Configure(cfg);

        dir.ReportUnit(0xC01, 0xD01, Vec3{ 0, 0, 0 }, 5000.0f, true, false, false);
        dir.ReportUnit(0xC02, 0xD02, Vec3{ 1000, 0, 0 }, 6000.0f, true, false, false);
        dir.ReportUnit(0xC03, 0xD03, Vec3{ 28000, 0, 0 }, 28000.0f, false, false, false);
        dir.ReassignPackRolesForTest(1, false);

        Check(dir.Snapshot().activePolice == 3 &&
              !dir.IsUnitOverBudget(0xC01) && !dir.IsUnitOverBudget(0xC02) &&
              dir.IsUnitOverBudget(0xC03) && !dir.IsUnitReleasedToVanilla(0xC03),
              "Gate2 PostFix: R12 pack cap marks 3rd far unit overBudget while active");
        dir.ClearUnitsForTest();
        dir.Configure(DirectorConfig{});
    }
}

static void TestOncomingLaneUTurnSelection() {
    using namespace ai;

    // 1. Right-lane driving: wider left oncoming corridor (-510 vs +160) -> turnSign == -1 even if player is right
    {
        auto res = SelectOncomingLaneUTurnDirection(true, -510.0f, 160.0f, 2000.0f, 2000.0f, +200.0f);
        Check(res.allowHandbrakeUTurn && res.turnSign == -1.0f && std::fabs(res.chosenCorridorCm - 510.0f) < 1.0f,
              "UTurn right-lane selects wider left oncoming corridor (turnSign=-1)");
    }

    // 2. Left-lane driving: wider right oncoming corridor (-160 vs +510) -> turnSign == +1 even if player is left
    {
        auto res = SelectOncomingLaneUTurnDirection(true, -160.0f, 510.0f, 2000.0f, 2000.0f, -200.0f);
        Check(res.allowHandbrakeUTurn && res.turnSign == +1.0f && std::fabs(res.chosenCorridorCm - 510.0f) < 1.0f,
              "UTurn left-lane selects wider right oncoming corridor (turnSign=+1)");
    }

    // 3. Symmetric tie-breaking (|left - right| < 60 cm) uses playerLocalRightCm (+ fallback if whisker blocked)
    {
        auto tieLeft = SelectOncomingLaneUTurnDirection(true, -420.0f, 400.0f, 2000.0f, 2000.0f, -100.0f);
        auto tieRight = SelectOncomingLaneUTurnDirection(true, -420.0f, 400.0f, 2000.0f, 2000.0f, +100.0f);
        auto tieFallback = SelectOncomingLaneUTurnDirection(true, -420.0f, 400.0f, 2000.0f, 400.0f, +100.0f);
        Check(tieLeft.allowHandbrakeUTurn && tieLeft.turnSign == -1.0f &&
              tieRight.allowHandbrakeUTurn && tieRight.turnSign == +1.0f &&
              tieFallback.allowHandbrakeUTurn && tieFallback.turnSign == -1.0f,
              "UTurn symmetric tie (<60cm) breaks via playerLocalRightCm & whisker fallback");
    }

    // 4. Narrow corridor rejection (wideSpace < 320 cm)
    {
        auto narrow = SelectOncomingLaneUTurnDirection(true, -310.0f, 180.0f, 2000.0f, 2000.0f, -150.0f);
        Check(!narrow.allowHandbrakeUTurn,
              "UTurn rejects narrow corridor (wideSpace < 320 cm) so cop uses UTurnReverse");
    }

    // 5. Blocked whisker rejection (wideWhisker < 700 cm)
    {
        auto blocked = SelectOncomingLaneUTurnDirection(true, -510.0f, 160.0f, 690.0f, 2000.0f, -150.0f);
        Check(!blocked.allowHandbrakeUTurn,
              "UTurn rejects blocked wide-side whisker (< 700 cm)");
    }

    // 6. !onRoad rejection for road-only cops (offroadAllowed=false)
    {
        auto roadOnlyOff = SelectOncomingLaneUTurnDirection(false, -510.0f, 510.0f, 2000.0f, 2000.0f, -100.0f,
                                                             false, 1.0f);
        Check(!roadOnlyOff.allowHandbrakeUTurn,
              "UTurn forbids handbrake U-turn offroad for road-only cops (offroadAllowed=false)");
    }

    // 7. !onRoad offroad-capable cops require terrainSafety >= 0.65f and per-side cliff avoidance
    {
        auto safeOff = SelectOncomingLaneUTurnDirection(false, -450.0f, 450.0f, 1200.0f, 1200.0f, -80.0f,
                                                        true, 0.65f);
        auto unsafeOff = SelectOncomingLaneUTurnDirection(false, -450.0f, 450.0f, 1200.0f, 1200.0f, -80.0f,
                                                          true, 0.64f);
        // Preferred left (-80) is cliff (0.20 < 0.65) while right is safe (0.85 >= 0.65) -> selects right (+1)
        auto avoidLeftCliff = SelectOncomingLaneUTurnDirection(false, -450.0f, 450.0f, 1200.0f, 1200.0f, -80.0f,
                                                               true, 1.0f, 0.20f, 0.85f);
        // Preferred right (+80) is cliff (0.20 < 0.65) while left is safe (0.85 >= 0.65) -> selects left (-1)
        auto avoidRightCliff = SelectOncomingLaneUTurnDirection(false, -450.0f, 450.0f, 1200.0f, 1200.0f, +80.0f,
                                                                true, 1.0f, 0.85f, 0.20f);
        auto bothCliffs = SelectOncomingLaneUTurnDirection(false, -450.0f, 450.0f, 1200.0f, 1200.0f, -80.0f,
                                                           true, 1.0f, 0.20f, 0.30f);
        Check(safeOff.allowHandbrakeUTurn && safeOff.turnSign == -1.0f && !unsafeOff.allowHandbrakeUTurn &&
              avoidLeftCliff.allowHandbrakeUTurn && avoidLeftCliff.turnSign == +1.0f &&
              avoidRightCliff.allowHandbrakeUTurn && avoidRightCliff.turnSign == -1.0f &&
              !bothCliffs.allowHandbrakeUTurn,
              "UTurn offroad-capable checks >=0.65f & picks safe opposite side around per-side cliff");
    }

    // 8. Narrow 1-lane road (< 620 cm) & !enableR14UTurn above 40 kph fall back to BrakeToReverse
    {
        bool okNarrow = (EvaluateUTurnTriggerAction(true, true, true, 480.0f, 1800.0f, false) ==
                         UTurnTriggerAction::BrakeToReverse);
        bool okDisabled = (EvaluateUTurnTriggerAction(true, false, true, 800.0f, 1800.0f, false) ==
                           UTurnTriggerAction::BrakeToReverse);
        bool okBridge = (EvaluateUTurnTriggerAction(true, true, true, 800.0f, 1800.0f, true) ==
                         UTurnTriggerAction::None);
        bool okLowSpd = (EvaluateUTurnTriggerAction(true, false, true, 480.0f, 900.0f, false) ==
                         UTurnTriggerAction::LowSpeedReverse);
        bool okHighSpd = (EvaluateUTurnTriggerAction(true, true, true, 700.0f, 1800.0f, false) ==
                          UTurnTriggerAction::HighSpeedHandbrake);
        Check(okNarrow && okDisabled && okBridge && okLowSpd && okHighSpd,
              "UTurn trigger falls back to BrakeToReverse on narrow 1-lane (<620cm) or !enableR14UTurn >40kph");
    }
}

static void TestDrivingMistakeDetectors() {
    using namespace ai;

    auto makeBaseFrame = [](uint64_t tsMs) {
        CopDebugFrame f{};
        f.tsMs = tsMs;
        f.veh = 0x9001;
        f.copId = 1;
        f.mode = PoliceDriveMode::PursuitRoad;
        f.onRoad = true;
        f.speedKph = 60.0f;
        f.steer.corridorMinLeftCm = -420.0f;
        f.steer.corridorMaxRightCm = +420.0f;
        f.nearestCivDistCm = 5000.0f;
        f.nearestCivLatCm = 600.0f;
        f.limiter.junctionCapKph = 999.0f;
        f.limiter.throttle = 0.5f;
        f.limiter.brake = 0.0f;
        return f;
    };

    // 1. UndersteerRunOff: onRoad 1->0 at > 25 kph (not on bridge, road-only cop)
    {
        CopMistakeEvalState st{};
        auto f0 = makeBaseFrame(1000);
        uint32_t m0 = EvaluateDrivingMistakes(st, f0);
        auto f1 = makeBaseFrame(1050);
        f1.onRoad = false;
        f1.speedKph = 42.0f;
        uint32_t m1 = EvaluateDrivingMistakes(st, f1);

        CopMistakeEvalState stBridge{};
        EvaluateDrivingMistakes(stBridge, f0);
        auto fBridge = f1;
        fBridge.isOnBridge = true;
        uint32_t mBridge = EvaluateDrivingMistakes(stBridge, fBridge);

        Check(m0 == 0 && (m1 & (1u << (uint8_t)MistakeType::UndersteerRunOff)) != 0 && mBridge == 0,
              "Mistake #1 UndersteerRunOff detects paved->offroad >25kph (ignores bridges)");
    }

    // 2. MissedJunctionBrake: curv >= 0.030, speed > jCap + 18, brake < 0.15 for >= 0.35 s
    {
        CopMistakeEvalState st{};
        uint32_t maskBefore = 0;
        uint32_t maskAfter = 0;
        for (int i = 0; i < 8; ++i) {
            auto f = makeBaseFrame(2000 + (uint64_t)i * 50);
            f.upcomingCurvature = 0.035f;
            f.limiter.junctionCapKph = 35.0f;
            f.speedKph = 60.0f; // > 35 + 18 = 53
            f.limiter.brake = 0.05f;
            uint32_t m = EvaluateDrivingMistakes(st, f);
            if (i < 6) maskBefore |= m;
            if (i == 7) maskAfter = m;
        }
        Check((maskBefore & (1u << (uint8_t)MistakeType::MissedJunctionBrake)) == 0 &&
              (maskAfter & (1u << (uint8_t)MistakeType::MissedJunctionBrake)) != 0,
              "Mistake #2 MissedJunctionBrake triggers after >= 0.35 s without braking");
    }

    // 3. CivilianNearMissOrHit: direct proximity AND -25 kph decel spike near civilian
    {
        CopMistakeEvalState stProx{};
        auto fProx = makeBaseFrame(3000);
        fProx.nearestCivDistCm = 390.0f;
        fProx.nearestCivLatCm = 140.0f;
        uint32_t mProx = EvaluateDrivingMistakes(stProx, fProx);

        CopMistakeEvalState stSpike{};
        auto fA = makeBaseFrame(3000);
        fA.speedKph = 80.0f;
        fA.nearestCivDistCm = 750.0f;
        fA.nearestCivLatCm = 350.0f; // outside <210 direct lateral box
        EvaluateDrivingMistakes(stSpike, fA);
        auto fB = fA;
        fB.tsMs = 3050;
        fB.speedKph = 52.0f; // -28 kph sudden decel near civilian
        uint32_t mSpike = EvaluateDrivingMistakes(stSpike, fB);

        Check((mProx & (1u << (uint8_t)MistakeType::CivilianNearMissOrHit)) != 0 &&
              (mSpike & (1u << (uint8_t)MistakeType::CivilianNearMissOrHit)) != 0,
              "Mistake #3 CivilianNearMissOrHit detects proximity & -25kph impact decel");
    }

    // 4. OffroadUTurn: !onRoad road-only AND < 320 cm corridor
    {
        CopMistakeEvalState st1{}, st2{}, stOk{};
        auto fOff = makeBaseFrame(4000);
        fOff.mode = PoliceDriveMode::UTurnHandbrake;
        fOff.onRoad = false;
        uint32_t mOff = EvaluateDrivingMistakes(st1, fOff);

        auto fNar = makeBaseFrame(4050);
        fNar.mode = PoliceDriveMode::UTurnHandbrake;
        fNar.onRoad = true;
        fNar.uturnTurnSign = -1.0f;
        fNar.steer.corridorMinLeftCm = -220.0f;
        uint32_t mNar = EvaluateDrivingMistakes(st2, fNar);

        auto fWide = fNar;
        fWide.steer.corridorMinLeftCm = -480.0f;
        uint32_t mWide = EvaluateDrivingMistakes(stOk, fWide);

        Check((mOff & (1u << (uint8_t)MistakeType::OffroadUTurn)) != 0 &&
              (mNar & (1u << (uint8_t)MistakeType::OffroadUTurn)) != 0 &&
              mWide == 0,
              "Mistake #4 OffroadUTurn detects !onRoad UTurn & <320cm corridor (allows >=320cm)");
    }

    // 5. SteerOscillation: realistic rate-limited 20 Hz ramp (<=0.18/step, 4 flips |extremum_diff|>0.70 in <=1.2 s) + tiny jitter ignored
    {
        CopMistakeEvalState st{};
        // 50 ms steps (20 Hz), max step = 0.17 <= 0.18:
        // +0.50 -> -0.52 (t=250 flip1) -> +0.50 (t=550 flip2) -> -0.52 (t=850 flip3) -> +0.33 (t=1150 flip4)
        const float rampSteers[24] = {
            +0.50f, +0.33f, +0.16f, -0.01f, -0.18f, -0.35f, -0.52f,
            -0.35f, -0.18f, -0.01f, +0.16f, +0.33f, +0.50f,
            +0.33f, +0.16f, -0.01f, -0.18f, -0.35f, -0.52f,
            -0.35f, -0.18f, -0.01f, +0.16f, +0.33f
        };
        uint32_t mEarly = 0, mFinal = 0;
        for (int i = 0; i < 24; ++i) {
            auto f = makeBaseFrame(5000 + (uint64_t)i * 50);
            f.speedKph = 55.0f;
            f.steer.finalSteer = rampSteers[i];
            uint32_t m = EvaluateDrivingMistakes(st, f);
            if (i < 22) mEarly |= m;
            if (i == 23) mFinal = m;
        }

        // Tiny zero-crossing jitter (+0.10 <-> -0.10, peak-to-peak 0.20 <= 0.70) must NOT trigger
        CopMistakeEvalState stJitter{};
        uint32_t mJitter = 0;
        for (int i = 0; i < 10; ++i) {
            auto f = makeBaseFrame(5000 + (uint64_t)i * 50);
            f.speedKph = 55.0f;
            f.steer.finalSteer = (i % 2 == 0) ? +0.10f : -0.10f;
            mJitter |= EvaluateDrivingMistakes(stJitter, f);
        }

        Check((mEarly & (1u << (uint8_t)MistakeType::SteerOscillation)) == 0 &&
              (mFinal & (1u << (uint8_t)MistakeType::SteerOscillation)) != 0 &&
              (mJitter & (1u << (uint8_t)MistakeType::SteerOscillation)) == 0,
              "Mistake #5 SteerOscillation detects 20Hz rate-limited ramp and ignores +/-0.10 jitter");
    }

    // 6. StalledOrWedged: throttle > 0.35 && speed < 2 kph >= 2.0 s outside Pin/Box (ignored inside Pin/Box)
    {
        CopMistakeEvalState stFree{}, stPin{}, stBox{};
        uint32_t mFree = 0, mPin = 0, mBox = 0;
        for (int i = 0; i < 12; ++i) { // 12 * 200 ms = 2.4 s
            auto f = makeBaseFrame(6000 + (uint64_t)i * 200);
            f.limiter.throttle = 0.70f;
            f.speedKph = 0.8f;
            mFree |= EvaluateDrivingMistakes(stFree, f);

            auto fPin = f;
            fPin.contactAction = 4; // Pin
            mPin |= EvaluateDrivingMistakes(stPin, fPin);

            auto fBox = f;
            fBox.boxSlot = BoxSlot::Front;
            fBox.mode = PoliceDriveMode::BoxFront;
            mBox |= EvaluateDrivingMistakes(stBox, fBox);
        }
        Check((mFree & (1u << (uint8_t)MistakeType::StalledOrWedged)) != 0 &&
              mPin == 0 && mBox == 0,
              "Mistake #6 StalledOrWedged triggers >=2.0s free and ignores Pin/Box");
    }

    // 7. SlotThrash: triggers when slotEvictions increments (and ignores prior session evictions on new cop)
    {
        CopMistakeEvalState st{};
        auto f = makeBaseFrame(7000);
        uint32_t m0 = EvaluateDrivingMistakes(st, f, 0, 0);
        f.tsMs = 7050;
        uint32_t m1 = EvaluateDrivingMistakes(st, f, 1, 0);
        f.tsMs = 7100;
        uint32_t m2 = EvaluateDrivingMistakes(st, f, 1, 1);

        // Newly seen cop's initial frame when prevSessionEvictions == evictVal must NOT false-positive
        CopMistakeEvalState stNewNoChange{};
        auto fNew = makeBaseFrame(8000);
        fNew.veh = 0x9002;
        fNew.copId = 2;
        uint32_t mNewSame = EvaluateDrivingMistakes(stNewNoChange, fNew, 3, 3);

        // Newly seen cop when evictVal actually increments above prevSessionEvictions DOES fire
        CopMistakeEvalState stNewInc{};
        uint32_t mNewInc = EvaluateDrivingMistakes(stNewInc, fNew, 4, 3);

        Check(m0 == 0 &&
              (m1 & (1u << (uint8_t)MistakeType::SlotThrash)) != 0 &&
              (m2 & (1u << (uint8_t)MistakeType::SlotThrash)) == 0 &&
              (mNewSame & (1u << (uint8_t)MistakeType::SlotThrash)) == 0 &&
              (mNewInc & (1u << (uint8_t)MistakeType::SlotThrash)) != 0,
              "Mistake #7 SlotThrash triggers only on slotEvictions increment (no false positive on new cop)");
    }

    // 8. IncidentRingBuffer 140-frame pre/post chronological capture & MistakeTypeName
    {
        IncidentRingBuffer ring;
        for (int i = 0; i < 160; ++i) {
            auto f = makeBaseFrame(10000 + (uint64_t)i * 50); // 100 pre-wrapped + 40 post = 140 kept
            f.copId = (uint32_t)i;
            ring.Push(f);
        }
        std::array<CopDebugFrame, IncidentRingBuffer::kCapacity> out{};
        size_t copied = ring.CopyChronological(out.data(), out.size());
        Check(IncidentRingBuffer::kCapacity == 140 &&
              ring.Count() == 140 && copied == 140 &&
              out[0].copId == 20 && out[0].tsMs == 11000 &&
              out[139].copId == 159 && out[139].tsMs == 17950 &&
              std::strcmp(MistakeTypeName(MistakeType::SlotThrash), "SlotThrash") == 0,
              "IncidentRingBuffer preserves exact 140-frame (7s@20Hz) chronological window");
    }
}

static void TestRhinoLifecycleAndSlotCapacity() {
    using namespace ai;

    // 1. Capacity constants == 32 & 32 concurrent live slots -> 0 evictions; 33rd live slot -> 1 eviction
    {
        auto& drv = PolicePursuitDriver::Get();
        drv.ClearSlotsForTest();
        drv.ResetSlotEvictionsForTest();

        bool all32Ok = true;
        for (uintptr_t i = 0; i < 32; ++i) {
            if (!drv.AllocSlotForTest(0x10000 + i, 10000ULL + i)) all32Ok = false;
        }
        uint64_t evictAt32 = drv.SlotEvictionCount();

        // 33rd live unit within < 5000 ms evicts oldest live slot -> m_slotEvictions == 1
        bool alloc33Ok = drv.AllocSlotForTest(0x10020, 12000ULL);
        uint64_t evictAt33 = drv.SlotEvictionCount();

        // Expired slot (>= 5000 ms old) does NOT increment m_slotEvictions
        bool allocExpiredOk = drv.AllocSlotForTest(0x10021, 20000ULL);
        uint64_t evictAfterExpired = drv.SlotEvictionCount();

        // ReleaseUnitSlot frees an active slot without incrementing m_slotEvictions
        drv.ClearSlotsForTest();
        drv.ResetSlotEvictionsForTest();
        for (uintptr_t i = 0; i < 32; ++i) {
            drv.AllocSlotForTest(0x20000 + i, 30000ULL + i);
        }
        drv.ReleaseUnitSlot(0x20000);
        bool allocAfterReleaseOk = drv.AllocSlotForTest(0x20099, 30100ULL);
        uint64_t evictAfterRelease = drv.SlotEvictionCount();

        drv.ClearSlotsForTest();
        drv.ResetSlotEvictionsForTest();

        Check(PursuitDirector::kMaxUnits == 32 &&
              PolicePursuitDriver::kMaxPoliceUnits == 32 &&
              all32Ok && evictAt32 == 0 &&
              alloc33Ok && evictAt33 == 1 &&
              allocExpiredOk && evictAfterExpired == 1 &&
              allocAfterReleaseOk && evictAfterRelease == 0,
              "kMaxUnits/kMaxPoliceUnits==32: 32 live slots 0 evictions, 33rd live increments, ReleaseUnitSlot frees cleanly");
    }

    // 2. Hard cap: at most 1 active Muhan_Police + 1 active Duro at any time
    {
        auto& dir = PursuitDirector::Get();
        dir.ClearRhinosForTest();
        dir.ClearUnitsForTest();

        dir.RegisterSpawnedRhino(0xA001, false /*Muhan*/, 0.0f);
        dir.RegisterSpawnedRhino(0xA002, false /*Muhan*/, 0.0f); // replaces 0xA001
        bool oneMuhan = (dir.ActiveRhinoCount() == 1 && !dir.IsTrackedRhino(0xA001) &&
                         dir.IsTrackedRhino(0xA002) && dir.HasActiveRhinoType(false) &&
                         !dir.HasActiveRhinoType(true));

        dir.RegisterSpawnedRhino(0xB001, true /*Duro*/, 0.0f);
        dir.RegisterSpawnedRhino(0xB002, true /*Duro*/, 0.0f); // replaces 0xB001
        bool oneEach = (dir.ActiveRhinoCount() == 2 && !dir.IsTrackedRhino(0xB001) &&
                        dir.IsTrackedRhino(0xA002) && dir.IsTrackedRhino(0xB002) &&
                        dir.HasActiveRhinoType(false) && dir.HasActiveRhinoType(true));

        Check(oneMuhan && oneEach,
              "Rhino hard cap keeps at most 1 active Muhan_Police + 1 active Duro");

        // 3. EvaluateRhinoPrune (> 450 m / > 15 s unticked) & PruneRhinosForTest
        bool evalOk = (EvaluateRhinoPrune(45000.0f, 15000ULL) == RhinoPruneReason::None) &&
                      (EvaluateRhinoPrune(45001.0f, 0ULL) == RhinoPruneReason::Distance450m) &&
                      (EvaluateRhinoPrune(1000.0f, 15001ULL) == RhinoPruneReason::Unticked15s);
        Check(evalOk, "EvaluateRhinoPrune thresholds (>450m, >15s unticked)");

        // Keep 0xA002 healthy (dist=150m, unticked=2s); prune 0xB002 (>450m)
        dir.SetRhinoTimesForTest(0xA002, 1000ULL, 18000ULL);
        dir.SetRhinoTimesForTest(0xB002, 1000ULL, 19000ULL);
        uintptr_t vehs1[2] = { 0xA002, 0xB002 };
        float dists1[2] = { 15000.0f, 46000.0f };
        uintptr_t prunedIds1[4]{};
        int p1 = dir.PruneRhinosForTest(20000ULL, vehs1, dists1, 2, prunedIds1, 4);
        Check(p1 == 1 && prunedIds1[0] == 0xB002 &&
              dir.ActiveRhinoCount() == 1 && dir.IsTrackedRhino(0xA002),
              "PruneRhinosForTest prunes >450m Rhino while keeping healthy Rhino");

        // Now let 0xA002 become unticked > 15 s (18000 -> 36000 = 18 s)
        uintptr_t prunedIds2[4]{};
        int p2 = dir.PruneRhinosForTest(36000ULL, nullptr, nullptr, 0, prunedIds2, 4);
        Check(p2 == 1 && prunedIds2[0] == 0xA002 && dir.ActiveRhinoCount() == 0,
              "PruneRhinosForTest prunes >15s unticked Rhino");

        dir.ClearRhinosForTest();
        dir.ClearUnitsForTest();
    }
}

static void TestForensicFixesAndMultiNodeHermite() {
    using namespace ai;
    std::printf("== TestForensicFixesAndMultiNodeHermite ==\n");

    // 1. RoadGraph::ExtendPathAhead + SubdivideHermitePath on a curved 6-node chain (50 m edges)
    RoadGraph g;
    std::vector<RawRoadNode> raw(6);
    for (int i = 0; i < 6; ++i) {
        float ang = i * 0.25f;
        raw[(size_t)i].pos = Vec3{ i * 5000.0f, std::sin(ang) * 4000.0f, 0.0f };
        float tx = 5000.0f;
        float ty = std::cos(ang) * 0.25f * 4000.0f;
        float tl = std::hypot(tx, ty);
        raw[(size_t)i].dir = Vec3{ tx / tl, ty / tl, 0.0f };
        raw[(size_t)i].right = Vec3{ -raw[(size_t)i].dir.y, raw[(size_t)i].dir.x, 0.0f };
        raw[(size_t)i].speedLimit = 2222.0f;
        if (i < 5) {
            RawRoadEdge e{};
            e.toNode = i + 1;
            e.distance = 5000.0f;
            e.cost = 5000.0f;
            raw[(size_t)i].edges.push_back(e);
        }
    }
    g.BuildFromRaw(raw);

    RoadPath p{};
    p.nodes[0] = 0;
    p.nodes[1] = 1;
    p.count = 2;
    p.cursor = 0;
    p.valid = true;
    int added = g.ExtendPathAhead(p, 4, 18000.0f, false, false);
    float totalArc = 0.0f;
    for (int i = 0; i + 1 < p.count; ++i) {
        const auto& a = g.Node(p.nodes[(size_t)i]);
        const auto& b = g.Node(p.nodes[(size_t)(i + 1)]);
        totalArc += std::hypot(b.x - a.x, b.y - a.y);
    }
    Check(added >= 3 && p.count >= 5 && totalArc >= 18000.0f,
          "ExtendPathAhead extends 2-node stub to >=4 nodes and >=180m arc length");

    // SubdivideHermitePath on just 2 curved nodes with angled tangents produces >= 4 smooth points & finite lookahead braking
    RoadGraph cg;
    std::vector<RawRoadNode> craw(2);
    craw[0].pos = Vec3{ 0.0f, 0.0f, 0.0f };
    craw[0].dir = Vec3{ 1.0f, 0.0f, 0.0f };
    craw[0].right = Vec3{ 0.0f, 1.0f, 0.0f };
    craw[0].edges.push_back(RawRoadEdge{ 1, 3600.0f, 3600.0f, 0u });
    craw[1].pos = Vec3{ 3000.0f, 2000.0f, 0.0f };
    craw[1].dir = Vec3{ 0.2f, 0.9798f, 0.0f };
    craw[1].right = Vec3{ -0.9798f, 0.2f, 0.0f };
    cg.BuildFromRaw(craw);
    int32_t twoNodes[2] = { 0, 1 };
    Vec3 hPts[16]{};
    int hCnt = cg.SubdivideHermitePath(twoNodes, 2, hPts, nullptr, 16, 1000.0f);
    float brakeCap = ComputeLookaheadBrakeTargetSpeed(hPts, hCnt, Vec3{ 0.0f, 0.0f, 0.0f }, 7.5f, 8.5f);
    Check(hCnt >= 4 && brakeCap < 1e5f,
          "SubdivideHermitePath densifies 2-node curve and enables finite lookahead braking");

    // 2. ComputeStanleyPurePursuitSteer ctTerm clamp prevents CTE from overriding active cornering
    SteerInput sIn{};
    sIn.pos = Vec3{ 0.0f, 0.0f, 0.0f };
    sIn.fwdX = 1.0f; sIn.fwdY = 0.0f;
    sIn.rightX = 0.0f; sIn.rightY = 1.0f;
    sIn.aimPoint = Vec3{ 800.0f, -600.0f, 0.0f }; // strong left turn (ppAngle < 0)
    sIn.hasRoadTangent = true;
    sIn.roadTangentX = 0.8f; sIn.roadTangentY = -0.6f; // headingErr < 0
    sIn.crossTrackErrCm = -2500.0f; // huge negative CTE -> positive ctTerm opposing turn
    sIn.speedCmS = 2200.0f;
    sIn.prevSteer = -0.3f;
    sIn.dt = 0.05f;
    SteerBreakdown bd{};
    float outS = ComputeStanleyPurePursuitSteer(sIn, &bd);
    Check(std::fabs(bd.stanleyCteTerm) <= 0.351f && outS < 0.0f,
          "ComputeStanleyPurePursuitSteer clamps ctTerm <= 0.35 rad at high speed and preserves turn direction");

    // 3. EvaluateHighSpeedUTurn CounterSteerCatch rate limiting & +-pi sign continuity
    HighSpeedUTurnState utSt{};
    utSt.phase = HighSpeedUTurnPhase::CounterSteerCatch;
    utSt.turnSign = 1.0f;
    HighSpeedUTurnInput utIn{};
    utIn.active = true;
    utIn.speedCmS = 1400.0f;
    utIn.fwdSpeedCmS = 1350.0f;
    utIn.headingErrRad = -3.10f; // wrapped across -pi while turnSign=+1
    utIn.prevSteer = 0.80f;
    utIn.dt = 0.02f;
    HighSpeedUTurnOutput utOut = EvaluateHighSpeedUTurn(utSt, utIn);
    Check(std::fabs(utOut.steer - utIn.prevSteer) <= (4.5f * utIn.dt + 0.01f) && utOut.steer > 0.0f,
          "CounterSteerCatch rate-limits steer and preserves turnSign across +-pi");

    // 4. EvaluateDrivingMistakes OffroadUTurn initiation-only corridor check
    CopMistakeEvalState mSt{};
    CopDebugFrame f1{};
    f1.tsMs = 1000;
    f1.onRoad = true;
    f1.mode = PoliceDriveMode::UTurnHandbrake;
    f1.uturnTurnSign = 1.0f;
    f1.steer.corridorMinLeftCm = -137.0f;
    f1.steer.corridorMaxRightCm = 801.0f; // wide oncoming lane at entry
    uint32_t m1 = EvaluateDrivingMistakes(mSt, f1, 0, 0);
    CopDebugFrame f2 = f1;
    f2.tsMs = 1050;
    f2.steer.corridorMinLeftCm = -1073.0f;
    f2.steer.corridorMaxRightCm = 40.0f; // rotated mid-spin while still onRoad
    uint32_t m2 = EvaluateDrivingMistakes(mSt, f2, 0, 0);
    Check((m1 & (1u << (uint8_t)MistakeType::OffroadUTurn)) == 0 &&
          (m2 & (1u << (uint8_t)MistakeType::OffroadUTurn)) == 0,
          "OffroadUTurn does not false-trigger mid-spin when initiation corridor was valid");

    // 5. UpdateRoadTeleportTimers waterHunterExempt suppresses 2s water rescue
    RoadTeleportState tpSt{};
    RoadTeleportReason rExempt = RoadTeleportReason::None;
    for (int i = 0; i < 40; ++i) {
        rExempt = UpdateRoadTeleportTimers(tpSt, true, false, 10.0f, false, 0.2f,
                                           true, 800.0f, 1.0f, false, false, false, 1, true);
    }
    RoadTeleportReason rExpired = RoadTeleportReason::None;
    for (int i = 0; i < 15; ++i) {
        rExpired = UpdateRoadTeleportTimers(tpSt, true, false, 10.0f, false, 0.2f,
                                            true, 800.0f, 1.0f, false, false, false, 1, false);
        if (rExpired != RoadTeleportReason::None) break;
    }
    Check(rExempt == RoadTeleportReason::None && rExpired == RoadTeleportReason::FlippedOrZeroKph5s,
          "waterHunterExempt pauses water plunge rescue for 20s budget, then rescues cleanly");
}

static void TestV2DensificationOffroadFearAndDefaults() {
    using namespace ai;
    std::printf("TestV2DensificationOffroadFearAndDefaults...\n");

    // 1. DensifyRawNodes splits > 20 m edges into ~15 m segments and fixes mid-edge corridor coverage
    std::vector<RawRoadNode> raw(2);
    raw[0].pos = Vec3{ 0.0f, 0.0f, 0.0f };
    raw[0].dir = Vec3{ 1.0f, 0.0f, 0.0f };
    raw[0].right = Vec3{ 0.0f, 1.0f, 0.0f };
    raw[0].rightClearance = 400.0f;
    raw[0].roadId = 1;
    raw[0].edges.push_back(RawRoadEdge{ 1, 9000.0f, 9000.0f, 0u });

    raw[1].pos = Vec3{ 9000.0f, 0.0f, 0.0f }; // 90 m sparse edge
    raw[1].dir = Vec3{ 1.0f, 0.0f, 0.0f };
    raw[1].right = Vec3{ 0.0f, 1.0f, 0.0f };
    raw[1].rightClearance = 400.0f;
    raw[1].roadId = 1;

    RoadGraph::DensifyRawNodes(raw, 2000.0f, 1500.0f);
    Check(raw.size() == 7, "DensifyRawNodes splits 90m edge into 6 segments (7 total nodes)");

    RoadGraph gDens{};
    Check(gDens.BuildFromRaw(raw), "Densified 90m graph builds cleanly");
    RoadCorridorBounds midCorridor = gDens.ComputeRoadCorridorBounds(Vec3{ 4500.0f, 0.0f, 0.0f }, 1.0f, 0.0f);
    Check(midCorridor.valid && midCorridor.maxRightCm >= 250.0f,
          "ComputeRoadCorridorBounds succeeds at 45m midpoint after densification");

    // 2. RoadPath::kMaxWaypoints == 160 & 5.0x unpaved cost penalty
    Check(RoadPath::kMaxWaypoints == 160, "RoadPath::kMaxWaypoints bumped to 160");
    std::vector<RawRoadNode> costRaw(4);
    for (int i = 0; i < 4; ++i) {
        costRaw[i].dir = Vec3{ 1.0f, 0.0f, 0.0f };
        costRaw[i].right = Vec3{ 0.0f, 1.0f, 0.0f };
        costRaw[i].roadId = 1;
    }
    costRaw[0].pos = Vec3{ 0.0f, 0.0f, 0.0f };
    costRaw[1].pos = Vec3{ 1000.0f, 2000.0f, 0.0f }; // paved longer detour (total ~2500)
    costRaw[2].pos = Vec3{ 1000.0f, 0.0f, 0.0f };    // unpaved shortcut (dist 2000 * 5x = 10000)
    costRaw[2].flags = RoadGraph::kOffroadRoadFlagsMask;
    costRaw[3].pos = Vec3{ 2000.0f, 0.0f, 0.0f };
    costRaw[0].edges.push_back(RawRoadEdge{ 1, 2236.0f, 2236.0f, 0u });
    costRaw[1].edges.push_back(RawRoadEdge{ 3, 2236.0f, 2236.0f, 0u });
    costRaw[0].edges.push_back(RawRoadEdge{ 2, 1000.0f, 1000.0f, 0u });
    costRaw[2].edges.push_back(RawRoadEdge{ 3, 1000.0f, 1000.0f, 0u });
    RoadGraph gCost{};
    gCost.BuildFromRaw(costRaw);
    RoadPath costPath{};
    Check(gCost.FindPath(0, 3, false, costPath, 8192, false) && costPath.count == 3 && costPath.nodes[1] == 1,
          "5.0x unpaved penalty routes even offroad-capable units via paved road");

    // 3. ComputeRoadEdgeFearBias
    float spScale = 1.0f;
    float bOff = ComputeRoadEdgeFearBias(-20.0f, 300.0f, true, spScale);
    Check(bOff == 0.0f && spScale == 1.0f, "ComputeRoadEdgeFearBias disabled when offroadAllowed=true");

    float bCenter = ComputeRoadEdgeFearBias(-250.0f, 250.0f, false, spScale);
    Check(bCenter == 0.0f && spScale == 1.0f, "ComputeRoadEdgeFearBias zero in lane center");

    float bLeft = ComputeRoadEdgeFearBias(-55.0f, 300.0f, false, spScale);
    Check(bLeft > 100.0f && spScale < 0.85f, "ComputeRoadEdgeFearBias pushes right and slows near left shoulder");

    float bRight = ComputeRoadEdgeFearBias(-300.0f, 0.0f, false, spScale);
    Check(std::fabs(bRight + 220.0f) < 0.1f && std::fabs(spScale - 0.65f) < 0.01f,
          "ComputeRoadEdgeFearBias hits -220cm & 0.65x speed at right edge");

    // 4. DirectorConfig::enableBreadcrumbs defaults to false
    DirectorConfig dcfg{};
    Check(!dcfg.enableBreadcrumbs, "DirectorConfig::enableBreadcrumbs defaults to false");
}

static void TestV3AlliedAvoidanceStrictOffroadAndBoxingUpgrades() {
    using namespace ai;
    std::printf("TestV3AlliedAvoidanceStrictOffroadAndBoxingUpgrades...\n");

    // 1. ShouldSuppressAlliedAvoidance
    Check(!ShouldSuppressAlliedAvoidance(true, BoxSlot::None, SwarmSlot::None, 3200.0f, false),
          "Allied avoidance active in open pursuit > 25m");
    Check(ShouldSuppressAlliedAvoidance(true, BoxSlot::Front, SwarmSlot::None, 4000.0f, false),
          "Allied avoidance suppressed during Box tactic");
    Check(ShouldSuppressAlliedAvoidance(true, BoxSlot::None, SwarmSlot::Left, 4000.0f, false),
          "Allied avoidance suppressed during Swarm tactic");
    Check(ShouldSuppressAlliedAvoidance(true, BoxSlot::None, SwarmSlot::None, 1800.0f, false),
          "Allied avoidance suppressed in < 20m close-in");
    Check(ShouldSuppressAlliedAvoidance(true, BoxSlot::None, SwarmSlot::None, 2300.0f, true),
          "Allied avoidance suppressed for HeavyRhino < 25m");

    // 2. EvaluateKinematicTrafficAvoidance avoids allied police sample when not suppressed
    TrafficAvoidanceInput ta{};
    ta.copPos = Vec3{ 0.0f, 0.0f, 0.0f };
    ta.copFwdX = 1.0f; ta.copFwdY = 0.0f;
    ta.copRightX = 0.0f; ta.copRightY = 1.0f;
    ta.copVel = Vec3{ 2500.0f, 0.0f, 0.0f };
    ta.copSpeedCmS = 2500.0f;
    ta.corridorMinLeftCm = -450.0f;
    ta.corridorMaxRightCm = +450.0f;
    ta.onRoad = true;
    NearbyVehicleSample ally{};
    ally.actor = 0xCAFE;
    ally.pos = Vec3{ 3500.0f, 0.0f, 0.0f };
    ally.vel = Vec3{ 500.0f, 0.0f, 0.0f };
    ally.fwdX = 1.0f; ally.fwdY = 0.0f;
    TrafficAvoidanceOutput taOut = EvaluateKinematicTrafficAvoidance(ta, &ally, 1);
    Check(taOut.threatFound && std::fabs(taOut.lateralBiasCm) > 100.0f,
          "Kinematic traffic avoidance detects and steers around slower allied cop ahead");

    // 3. EvaluatePursuitContactTactic: 55m CloseIn with hasLOS=true, 35m without LOS + front mirroring
    PursuitContactInput pc{};
    pc.inPursuit = true;
    pc.distToPlayerCm = 4500.0f;
    pc.dotToPlayer = 0.5f;
    pc.playerSpeedCmS = 2500.0f;
    pc.hasLOS = false;
    Check(EvaluatePursuitContactTactic(pc).action == PursuitContactAction::None,
          "PursuitContactTactic rejects 45m CloseIn without LOS");
    pc.hasLOS = true;
    Check(EvaluatePursuitContactTactic(pc).action == PursuitContactAction::CloseIn,
          "PursuitContactTactic enables 45m CloseIn with LOS");

    pc.distToPlayerCm = 2000.0f;
    pc.longLeadCm = 400.0f;
    pc.playerLatSpeedCmS = 500.0f;
    pc.corridorMinLeftCm = -400.0f;
    pc.corridorMaxRightCm = +400.0f;
    PursuitContactOutput pcMir = EvaluatePursuitContactTactic(pc);
    Check(pcMir.action == PursuitContactAction::CloseIn && std::fabs(pcMir.latOffsetCm - 150.0f) < 1.0f,
          "PursuitContactTactic mirrors player lateral velocity when ahead");

    // 4. ComputeEffectivePursuitSpeedCap 2.50x road-limit & 3400 cm/s floor
    float capSpd = ComputeEffectivePursuitSpeedCap(1666.7f /*60kph*/, false, 0.0f,
                                                   5000.0f, 5000.0f, 1e6f, 1e6f, false, 1e6f);
    Check(std::fabs(capSpd - 1666.7f * 2.50f) < 5.0f,
          "ComputeEffectivePursuitSpeedCap uses 2.50x road speed limit");
    float floorSpd = ComputeEffectivePursuitSpeedCap(1000.0f /*36kph*/, false, 0.0f,
                                                     5000.0f, 5000.0f, 1e6f, 1e6f, false, 1e6f);
    Check(std::fabs(floorSpd - 3400.0f) < 1.0f,
          "ComputeEffectivePursuitSpeedCap uses 3400 cm/s (122.4 kph) floor");

    // 5. Box & Swarm immediately clear offroadAllowed when playerOffroad=false
    BoxingState bst{};
    bst.active = true;
    bst.boxingOffroadAllowed = true;
    BoxingCoordInput bin{};
    bin.heat = 3;
    bin.playerOffroad = false;
    bin.playerSpeedKph = 10.0f;
    bin.dt = 0.05f;
    BoxingUnitInput bunits[2]{};
    bunits[0].vehicle = 0x1; bunits[0].distToPlayerCm = 500.0f;
    bunits[1].vehicle = 0x2; bunits[1].distToPlayerCm = 600.0f;
    UpdateBoxingCoordinator(bst, bin, bunits, 2);
    Check(!bst.boxingOffroadAllowed, "UpdateBoxingCoordinator clears boxingOffroadAllowed immediately on paved road");

    SwarmState sst{};
    sst.stage = SwarmStage::Forming;
    sst.swarmOffroadAllowed = true;
    SwarmCoordInput sin{};
    sin.enabled = true;
    sin.heat = 3;
    sin.playerOffroad = false;
    sin.playerSpeedKph = 80.0f;
    sin.dt = 0.05f;
    SwarmUnitInput sunits[3]{};
    for (int i = 0; i < 3; ++i) {
        sunits[i].vehicle = (uintptr_t)(0x10 + i);
        sunits[i].hasLOS = true;
        sunits[i].distToPlayerCm = 2000.0f;
    }
    UpdateSwarmCoordinator(sst, sin, sunits, 3);
    Check(!sst.swarmOffroadAllowed, "UpdateSwarmCoordinator clears swarmOffroadAllowed immediately on paved road");
}

static void TestV4OffroadCBFChordAndStickyBust() {
    using namespace ai;
    std::printf("TestV4OffroadCBFChordAndStickyBust...\n");

    // 1. ApplyRoadEdgeBarrierShield
    RoadEdgeBarrierInput cbf{};
    cbf.rawSteer = -0.60f; // steering left off-road at left edge
    cbf.minLeftCm = -40.0f;
    cbf.maxRightCm = 400.0f;
    cbf.roadLatVelCmS = -250.0f; // drifting left
    cbf.speedCmS = 1400.0f;
    cbf.offroadAllowed = false;
    cbf.onRoad = true;
    cbf.corridorValid = true;
    RoadEdgeBarrierOutput outL = ApplyRoadEdgeBarrierShield(cbf);
    Check(outL.active && outL.steer > 0.20f && outL.emergencyBrake >= 0.45f,
          "CBF shield overrides left-edge outward steer and applies stabilizing brake");

    cbf.rawSteer = +0.55f; // steering right off-road at right edge
    cbf.minLeftCm = -400.0f;
    cbf.maxRightCm = 40.0f;
    cbf.roadLatVelCmS = +250.0f;
    RoadEdgeBarrierOutput outR = ApplyRoadEdgeBarrierShield(cbf);
    Check(outR.active && outR.steer < -0.20f && outR.emergencyBrake >= 0.45f,
          "CBF shield overrides right-edge outward steer and applies stabilizing brake");

    cbf.offroadAllowed = true;
    RoadEdgeBarrierOutput outOff = ApplyRoadEdgeBarrierShield(cbf);
    Check(!outOff.active && outOff.steer == +0.55f && outOff.emergencyBrake == 0.0f,
          "CBF shield is no-op when offroadAllowed=true");

    cbf.offroadAllowed = false;
    cbf.minLeftCm = -260.0f; cbf.maxRightCm = 260.0f; cbf.roadLatVelCmS = 0.0f;
    RoadEdgeBarrierOutput outCtr = ApplyRoadEdgeBarrierShield(cbf);
    Check(!outCtr.active && outCtr.steer == +0.55f,
          "CBF shield is no-op in lane center");

    // 2. IsChordOnRoadDeck + ExtendPathAhead 90-deg turn + FindPathRobust forward bias
    std::vector<RawRoadNode> raw(5);
    // 0(0,0) -> 1(1500,0) -> 2(3000,0) -> 3(3000,1500) -> 4(3000,3000)
    raw[0].pos = Vec3{ 0.0f, 0.0f, 0.0f };    raw[0].dir = Vec3{ 1.0f, 0.0f, 0.0f };
    raw[1].pos = Vec3{ 1500.0f, 0.0f, 0.0f }; raw[1].dir = Vec3{ 1.0f, 0.0f, 0.0f };
    raw[2].pos = Vec3{ 3000.0f, 0.0f, 0.0f }; raw[2].dir = Vec3{ 1.0f, 0.0f, 0.0f };
    raw[3].pos = Vec3{ 3000.0f, 1500.0f, 0.0f }; raw[3].dir = Vec3{ 0.0f, 1.0f, 0.0f };
    raw[4].pos = Vec3{ 3000.0f, 3000.0f, 0.0f }; raw[4].dir = Vec3{ 0.0f, 1.0f, 0.0f };
    for (int i = 0; i < 5; ++i) {
        raw[i].right = Vec3{ -raw[i].dir.y, raw[i].dir.x, 0.0f };
        raw[i].rightClearance = 350.0f;
        raw[i].roadId = 1;
        if (i + 1 < 5) raw[i].edges.push_back(RawRoadEdge{ i + 1, 1500.0f, 1500.0f, 0u });
    }
    RoadGraph g{};
    g.BuildFromRaw(raw);
    Check(g.IsChordOnRoadDeck(Vec3{ 0.0f, 0.0f, 0.0f }, Vec3{ 2800.0f, 0.0f, 0.0f }, true),
          "IsChordOnRoadDeck passes along straight road");
    Check(!g.IsChordOnRoadDeck(Vec3{ 0.0f, 0.0f, 0.0f }, Vec3{ 3000.0f, 3000.0f, 0.0f }, true),
          "IsChordOnRoadDeck rejects chord cutting across 90-deg bend");

    RoadPath extP{};
    extP.valid = true;
    extP.nodes[0] = 1;
    extP.nodes[1] = 2;
    extP.count = 2;
    extP.cursor = 0;
    int added = g.ExtendPathAhead(extP, 4, 18000.0f, true, true);
    Check(added >= 2 && extP.count >= 4 && extP.nodes[2] == 3,
          "ExtendPathAhead 90-deg fallback appends sharp turning edges");

    RoadPath robP{};
    bool robOk = g.FindPathRobust(Vec3{ 1300.0f, 0.0f, 0.0f }, 1.0f, 0.0f,
                                  Vec3{ 3000.0f, 3000.0f, 0.0f }, 0.0f, 1.0f,
                                  true, true, true, robP, 16384, true);
    Check(robOk && robP.valid && robP.nodes[0] == 1,
          "FindPathRobust prefers forward start node 1 over node 0 behind bumper");

    // 3. Sticky bust-lock Boxing
    BoxingState bst{};
    bst.active = true;
    BoxingCoordInput bin{};
    bin.heat = 3;
    bin.playerOffroad = false;
    bin.playerSpeedKph = 34.0f;
    bin.bustProgress = 0.40f;
    bin.dt = 0.05f;
    BoxingUnitInput bunits[2]{};
    bunits[0].vehicle = 0x1; bunits[0].distToPlayerCm = 500.0f;
    bunits[1].vehicle = 0x2; bunits[1].distToPlayerCm = 600.0f;
    UpdateBoxingCoordinator(bst, bin, bunits, 2);
    Check(bst.active, "UpdateBoxingCoordinator holds Boxing at 34 kph when bustProgress=0.40");

    bin.bustProgress = 0.0f;
    UpdateBoxingCoordinator(bst, bin, bunits, 2);
    Check(!bst.active, "UpdateBoxingCoordinator exits Boxing at 34 kph when bustProgress=0.00");
}

static void TestV6OverhaulFixesAndFeatures() {
    using namespace ai;
    std::printf("TestV6OverhaulFixesAndFeatures...\n");

    // 1. Aero-FF + anti-windup PI eliminates highway steady-state droop
    {
        float integ = 0.0f;
        LongiInput in{};
        in.speedCmS = 4400.0f;      // 158.4 kph
        in.fwdSpeedCmS = 4400.0f;
        in.targetSpeedCmS = 4444.0f; // 160 kph (only +44 cm/s error)
        in.gear = 5; in.neutralGear = 1;
        in.pursuit = true;
        in.ioSpeedIntegral = &integ;
        in.dt = 0.05f;
        LongiOutput out = ComputeLongitudinalControl(in);
        Check(out.throttle >= 0.60f && out.brake == 0.0f,
              "V6 Aero-FF holds >=0.60 throttle at 160 kph without steady-state speed droop");
    }

    // 2. Kamm's friction circle modulates throttle when near lateral grip limit
    {
        LongiInput in{};
        in.speedCmS = 2800.0f;
        in.fwdSpeedCmS = 2800.0f;
        in.targetSpeedCmS = 4000.0f;
        in.gear = 4; in.neutralGear = 1;
        in.pursuit = true;
        in.aLatMaxMs2 = 7.5f;
        in.absSteer = 0.35f;
        in.roadCurvatureRadPerM = 0.008f;
        in.yawRateRadS = 0.25f; // 28 m/s * 0.25 = 7.0 m/s^2 (93% of grip!)
        LongiOutput out = ComputeLongitudinalControl(in);
        Check(out.throttle < 0.65f && out.throttle >= 0.50f,
              "V6/V7 Kamm friction circle trims genuine corner throttle near lateral grip ceiling");
    }

    // 3. Body-slip countersteer engages at 6 deg (fixes old 15.5 deg OptSlip deadband bug)
    {
        SteerInput sIn{};
        sIn.pos = { 0.0f, 0.0f, 0.0f };
        sIn.aimPoint = { 1500.0f, 0.0f, 0.0f };
        sIn.fwdX = 1.0f; sIn.rightY = 1.0f;
        sIn.speedCmS = 2500.0f;
        sIn.fwdSpeedCmS = 2500.0f;
        sIn.latSpeedCmS = 280.0f; // ~6.4 deg body slip right
        sIn.optimalSlipDeg = 14.0f; // old bug set deadband to 15.5 deg!
        sIn.dt = 0.05f;
        SteerBreakdown bd{};
        ComputeStanleyPurePursuitSteer(sIn, &bd);
        Check(bd.counterSteerTerm > 0.03f,
              "V6 Body-slip countersteer engages at 6.4 deg despite optimalSlipDeg=14");
    }

    // 4. Pre-limiter Road-Frame CBF steers back from right edge
    {
        SteerInput sIn{};
        sIn.pos = { 0.0f, 0.0f, 0.0f };
        sIn.aimPoint = { 1500.0f, 0.0f, 0.0f };
        sIn.fwdX = 1.0f; sIn.rightY = 1.0f;
        sIn.speedCmS = 2500.0f;
        sIn.fwdSpeedCmS = 2500.0f;
        sIn.dt = 0.05f;
        sIn.enableRoadFrameCBF = true;
        sIn.cbfMinLeftCm = -400.0f;
        sIn.cbfMaxRightCm = 170.0f; // close to right shoulder
        sIn.cbfRoadLatVelCmS = 400.0f; // heading right toward edge
        float st = ComputeStanleyPurePursuitSteer(sIn);
        Check(st < -0.05f, "V6 Pre-limiter Road-Frame CBF steers left away from right edge");
    }

    // 5. EV neutral-gear fix: Zydro EV never starves throttle or shifts to 1st
    {
        LongiInput in{};
        in.speedCmS = 2000.0f; in.fwdSpeedCmS = 2000.0f;
        in.targetSpeedCmS = 3500.0f;
        in.gear = 1; in.neutralGear = 1;
        in.neutralPersistSec = 1.0f;
        in.pursuit = true;
        in.isElectric = true;
        LongiOutput out = ComputeLongitudinalControl(in);
        Check(out.desiredGear == -1 && out.throttle > 0.70f,
              "V6 EV bypasses neutral-gear throttle starvation and 1st-gear money-shift");
    }

    // 6. PIT triggers on both even & odd unitPhase (no 50% lockout) and allows HeavyRhino at Heat >= 3
    {
        PursuitContactInput pc{};
        pc.inPursuit = true; pc.heat = 3;
        pc.role = PackRole::LeadTailPIT;
        pc.distToPlayerCm = 800.0f;
        pc.playerSpeedCmS = 2200.0f;
        pc.hasLOS = true;
        pc.dotToPlayer = 0.95f;
        pc.unitPhase = 2u; // even phase (previously blocked!)
        auto oEven = EvaluatePursuitContactTactic(pc);
        pc.isHeavyRhino = true; pc.role = PackRole::HeavyRhino;
        auto oRhino = EvaluatePursuitContactTactic(pc);
        Check(oEven.action == PursuitContactAction::PIT && oRhino.action == PursuitContactAction::PIT,
              "V6 PIT removes 50% unitPhase lockout and enables HeavyRhino PIT at Heat >= 3");
    }

    // 7. Online braking estimator adapts perceivedMaxBrakeMs2
    {
        TireGripAwareness tg{};
        UpdateBrakeGripAwareness(tg, false, true, 3000.0f, 0.0f, 0.8f, 0.05f);
        UpdateBrakeGripAwareness(tg, false, true, 2965.0f, 0.0f, 0.8f, 0.05f); // 7.0 m/s^2 at 0.8 brake
        Check(tg.perceivedMaxBrakeMs2 > 6.20f,
              "V6 UpdateBrakeGripAwareness adapts perceivedMaxBrakeMs2 upward on high-grip braking");
    }
}

static void TestV7FeedbackOverhaul() {
    using namespace ai;
    std::printf("TestV7FeedbackOverhaul...\n");

    // 1. Starter pulse + 6s cooldown state machine
    {
        StarterPulseState st{};
        bool call = false, on = false;
        // Stalled engine triggers ON edge
        UpdateStarterPulse(st, false, false, 0.0f, 0.0f, 0.05f, call, on);
        Check(call && on && st.starterEngaged, "V7 Starter fires ON edge when ignition is off");
        // Subsequent tick while active does not spam SetEngineStarter
        UpdateStarterPulse(st, false, false, 100.0f, 0.0f, 0.10f, call, on);
        Check(!call && st.starterEngaged, "V7 Starter does not spam calls during active pulse");
        // Engine catches -> OFF edge + 6s cooldown
        UpdateStarterPulse(st, true, false, 850.0f, 0.0f, 0.05f, call, on);
        Check(call && !on && !st.starterEngaged && st.cooldownTimer >= 5.9f,
              "V7 Starter emits OFF edge on engine catch and enters 6s cooldown");
        // During cooldown, stalled reading does NOT re-crank
        UpdateStarterPulse(st, false, false, 0.0f, 0.0f, 1.0f, call, on);
        Check(!call && !st.starterEngaged, "V7 Starter respects 6s cooldown");
        // Electric vehicle never cranks
        StarterPulseState ev{};
        UpdateStarterPulse(ev, false, true, 0.0f, 0.0f, 0.05f, call, on);
        Check(!call && !ev.starterEngaged, "V7 Starter never cranks electric vehicles");
    }

    // 2. Same-direction lead-chase U-turn suppression
    {
        bool supSame = ShouldSuppressSameDirectionUTurn(-0.85f, 1.0f, 0.0f, 0.95f, 0.1f, 2200.0f);
        bool supOpp  = ShouldSuppressSameDirectionUTurn(-0.85f, 1.0f, 0.0f, -0.95f, 0.1f, 2200.0f);
        bool supPass = ShouldSuppressSameDirectionUTurn(+0.70f, 1.0f, 0.0f, 0.95f, 0.1f, 2200.0f);
        Check(supSame && !supOpp && !supPass,
              "V7 Same-direction lead-chase suppresses U-turn until player reverses or passes");
    }

    // 3. 3-Stage J-Turn Reverse U-Turn
    {
        JTurnReverseState st{ 0.0f, 0.0f, 2.8f };
        JTurnReverseInput in{};
        in.isStuckEscape = false;
        in.gear = 3; in.neutralGear = 1; // forward 2nd gear
        in.fwdSpeedCmS = 800.0f;
        in.dotToPlayer = -0.90f;
        in.reverseSteerSign = 1.0f;
        in.dt = 0.25f;
        // Braking stage does NOT consume inGearSec
        auto o0 = EvaluateJTurnReverse(st, in);
        Check(o0.brake >= 0.80f && st.inGearSec == 0.0f && !o0.finished,
              "V7 J-Turn braking phase does not burn reverse timer");
        // Slow enough to request Reverse gear
        in.fwdSpeedCmS = 100.0f;
        auto o1 = EvaluateJTurnReverse(st, in);
        Check(o1.desiredGear == 0 && st.inGearSec == 0.0f && !o1.finished,
              "V7 J-Turn requests Reverse gear before counting reverse duration");
        // Now in Reverse gear: Stage 1 launch
        in.gear = 0; in.fwdSpeedCmS = -250.0f;
        auto o2 = EvaluateJTurnReverse(st, in);
        Check(o2.throttle >= 0.85f && std::fabs(o2.steer) <= 0.30f && st.inGearSec > 0.0f,
              "V7 J-Turn Stage 1 launches cleanly in reverse");
        // Advance into Stage 2 whip
        in.fwdSpeedCmS = -650.0f;
        for (int k = 0; k < 4; ++k) EvaluateJTurnReverse(st, in);
        auto o3 = EvaluateJTurnReverse(st, in);
        Check(std::fabs(o3.steer) >= 0.99f && !o3.finished,
              "V7 J-Turn Stage 2 applies full-lock whip steer");
        // Nose swings around toward player -> clean exit to 1st gear
        in.dotToPlayer = 0.55f;
        auto o4 = EvaluateJTurnReverse(st, in);
        Check(o4.finished && o4.desiredGear == 2,
              "V7 J-Turn exits into 1st gear once nose faces player");
    }

    // 4. Kamm straight-road non-trigger (no T=0.22 choke on straights)
    {
        LongiInput in{};
        in.speedCmS = 2800.0f; in.fwdSpeedCmS = 2800.0f; in.targetSpeedCmS = 4500.0f;
        in.gear = 4; in.neutralGear = 1; in.pursuit = true; in.aLatMaxMs2 = 7.5f;
        in.absSteer = 0.05f; in.roadCurvatureRadPerM = 0.0005f; in.yawRateRadS = 0.25f;
        LongiOutput out = ComputeLongitudinalControl(in);
        Check(out.throttle >= 0.95f && out.brake == 0.0f,
              "V7 Kamm circle does not choke throttle on straight roads");
    }

    // 5. Rhino missed-pass despawn timer
    {
        bool engaged = false;
        float missed = 0.0f;
        // Far ahead: not engaged yet
        Check(!UpdateRhinoMissedPassTimer(engaged, missed, 25000.0f, 0.95f, 1.0f) && !engaged,
              "V7 Rhino missed-pass waits until Rhino closes < 120m");
        // Closes to 50m ahead -> engaged
        Check(!UpdateRhinoMissedPassTimer(engaged, missed, 5000.0f, 0.90f, 0.5f) && engaged,
              "V7 Rhino marks engaged once within 120m");
        // Player passes Rhino -> accumulates 12s behind
        bool pruned = false;
        for (int i = 0; i < 60; ++i) {
            if (UpdateRhinoMissedPassTimer(engaged, missed, 8000.0f, -0.80f, 0.25f)) {
                pruned = true; break;
            }
        }
        Check(pruned, "V7 Rhino despawns after 12s behind player following missed pass");
        // Immediate despawn if > 220m behind after pass
        float missed2 = 0.0f;
        Check(UpdateRhinoMissedPassTimer(engaged, missed2, 23000.0f, -0.90f, 0.1f),
              "V7 Rhino despawns immediately if > 220m behind player after missed pass");
    }

    // 6. Small pursuer roster selector + full unit speed verification
    {
        Check(SelectSmallPursuerKind(1, 0) == PoliceSpawnKind::PoliceSedan &&
              SelectSmallPursuerKind(3, 0) == PoliceSpawnKind::NukeGT &&
              SelectSmallPursuerKind(3, 1) == PoliceSpawnKind::ZydroPolice &&
              SelectSmallPursuerKind(3, 2) == PoliceSpawnKind::PoliceSedan &&
              SelectSmallPursuerKind(3, 3) == PoliceSpawnKind::PoliceInterceptor,
              "V7 SelectSmallPursuerKind rotates Police_C, NukePolice_C, Zydro_Police_C, Interceptor");

        auto pol   = ClassifyVehicleCapability("Police_C", 1, 0.5f);
        auto nuke  = ClassifyVehicleCapability("NukePolice_C", 1, 0.5f);
        auto zydro = ClassifyVehicleCapability("Zydro_Police_C", 1, 0.5f);
        auto inter = ClassifyVehicleCapability("PoliceInterceptor1_C", 1, 0.5f);
        auto muhan = ClassifyVehicleCapability("Muhan_Police_C", 3, 1.0f);
        auto duro  = ClassifyVehicleCapability("Duro_C", 2, 1.0f);
        Check(pol.maxPursuitSpeedCmS >= 5600.0f && nuke.maxPursuitSpeedCmS >= 6400.0f &&
              zydro.maxPursuitSpeedCmS >= 6400.0f && inter.maxPursuitSpeedCmS >= 6200.0f &&
              muhan.maxPursuitSpeedCmS >= 4700.0f && duro.maxPursuitSpeedCmS >= 4800.0f,
              "V7 All police unit speed profiles meet upgraded pursuit targets");
    }
}

int main() {
    std::printf("mt_plugin_aioverhaul comprehensive unit tests (Phases 1-5 + Full Pursuit Polish)\n\n");
    TestVehicleDispatcher();
    TestDetourEncoding();
    TestTraceRingBuffer();
    TestRoadGraphAStar();
    TestSteeringStabilityHighSpeed();
    TestLongitudinalAndWhiskers();
    TestSwarmCoordinator();
    TestBustMeterAndSuspectLearner();
    TestHumanLikePhysicsUpgrades();
    TestMultiLaneCorridorsAndOffroadGrip();
    TestRecoverySyncOvertakeDownforceAndBreadcrumbs();
    TestDamageImmunityLogic();
    TestVehicleCapabilityAndHandling();
    TestAggressiveRamPinPIT();
    TestRefinementsM1ToM5();
    TestPoliceAITxtFeaturesM1ToM5();
    TestGate2EdgeCaseRegressions();
    TestM55BugfixesAndHardening();
    TestM6Refinements();
    TestGate2PostFixRegressions();
    TestOncomingLaneUTurnSelection();
    TestDrivingMistakeDetectors();
    TestRhinoLifecycleAndSlotCapacity();
    TestForensicFixesAndMultiNodeHermite();
    TestV2DensificationOffroadFearAndDefaults();
    TestV3AlliedAvoidanceStrictOffroadAndBoxingUpgrades();
    TestV4OffroadCBFChordAndStickyBust();
    TestV6OverhaulFixesAndFeatures();
    TestV7FeedbackOverhaul();
    std::printf("\n%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
