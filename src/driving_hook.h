#pragma once
#include <array>
#include <atomic>
#include <cstdint>

namespace ai {

enum class VehicleCategory : uint8_t {
    Unknown = 0,
    PoliceAI,
    CivilianAI,
    PlayerAutopilot
};

struct ClassificationInput {
    bool hasVehicle = false;
    bool isPlayerController = false;
    bool isPoliceAIController = false;
    bool isVehicleAIController = false;
    bool hasPoliceComponent = false;
};

// Pure testable classifier: decides whether a ticking DrivingAI belongs to Police AI,
// Civilian AI, or Player Autopilot. Player-possessed vehicles (even police cars!) NEVER
// classify as PoliceAI.
VehicleCategory ClassifyVehicleFlags(const ClassificationInput& in);

enum class DamageRpcKind : uint8_t {
    Unknown = 0,
    PartDamage,         // ServerSetPartDamage / MulticastSetPartDamage / ClientConfirmPartDamage / ServerSetVehiclePartDamage
    MulticastCondition, // MulticastSetCondition
    ServerSetParts,     // ServerSetParts (zero Damage in-place unless applyingPretune)
    ClientSetState,     // ClientSetVehicleState
    SpikePadOverlap,    // ReceiveActorBeginOverlap with AMTSpikePad
    GenericDamage       // ReceiveAnyDamage / ReceivePointDamage / ReceiveRadialDamage
};

struct DamageRpcBlockInput {
    DamageRpcKind kind = DamageRpcKind::Unknown;
    VehicleCategory category = VehicleCategory::Unknown;
    bool applyingPretune = false;
    float newDamage = 0.0f;
    float condition = 1.0f;
    float healthyConditionThreshold = 0.99f;
    bool otherIsSpikePad = false;
};

// Pure testable gate for R1 damage/spike-pad RPC blocking.
// Returns true if the call should be blocked (or 0-clamped); false to allow normal execution.
bool EvaluateDamageRpcBlock(const DamageRpcBlockInput& in);

// Pure testable x64 detour byte builders (14-byte absolute indirect jump FF 25 00000000 <addr64>).
void BuildAbsJump14(uint8_t out[14], uint64_t targetAddr);
void BuildTrampolineBytes(uint8_t out[29], const uint8_t origPrologue[15], uint64_t resumeAddr);

struct HookStats {
    int sigMatches = 0;
    uintptr_t targetAddr = 0;
    bool installed = false;
    uint64_t policeTicks = 0;
    uint64_t civilianTicks = 0;
    uint64_t autopilotTicks = 0;
    uint64_t unknownTicks = 0;
    int activePoliceCount = 0;
    int activeCivilianCount = 0;
    float lastPoliceThrottle = 0.0f;
    float lastPoliceBrake = 0.0f;
    float lastPoliceSteer = 0.0f;
    float lastPoliceHandBrake = 0.0f;
    bool lastPoliceOnRoad = false;
};

class DrivingHook {
public:
    // Verified 1/1 IDA signature for UMotorTownDrivingAI::Tick(UMotorTownDrivingAI* this, float DeltaSeconds)
    // First 15 bytes: 48 8B C4 | 48 89 58 10 | 48 89 68 18 | 48 89 70 20 (zero RIP-relative instructions)
    static constexpr const char* kDrivingAITickSig =
        "48 8B C4 48 89 58 10 48 89 68 18 48 89 70 20 57 41 54 41 57 48 81 EC 90 00 00 00 4C 8B 61 28 48 8D 79 28";
    static constexpr size_t kPrologueLen = 15;

    static DrivingHook& Get();

    // Scans .text with mt::find_sig, verifies 1/1 match, builds trampoline, patches prologue.
    // Fails gracefully (logs error, leaves exe untouched) if match count != 1.
    bool Install(bool enableCivilianSeam = false);

    // Disables detour logic and restores the 15 original prologue bytes cleanly.
    void Uninstall();

    HookStats SnapshotStats() const;

    // Copies recently active civilian AI vehicle actors (for traffic avoidance fallback).
    int CopyActiveCivVehicles(uintptr_t* outActors, int maxActors, uint64_t nowMs, uint64_t maxAgeMs = 1500ULL) const;

    // Clears cached police/civilian vehicle slots on P4 world/map change.
    void OnWorldChanged();

    // Called from the x64 detour trampoline on the game thread.
    void OnDrivingAITick(uintptr_t drivingAI, float dt);

private:
    using DrivingAITickFn = void(__fastcall*)(uintptr_t drivingAI, float dt);

    static void __fastcall DetourThunk(uintptr_t drivingAI, float dt);

    VehicleCategory ClassifyLive(uintptr_t drivingAI, uintptr_t& outVehicle, uintptr_t& outCtrl) const;
    void RecordActiveVehicle(uintptr_t vehicle, VehicleCategory cat, uint64_t nowMs);

    uintptr_t m_targetAddr = 0;
    int m_sigMatches = 0;
    uint8_t m_origBytes[kPrologueLen]{};
    uint8_t* m_trampolineMem = nullptr;
    DrivingAITickFn m_origFn = nullptr;
    std::atomic<bool> m_active{false};
    std::atomic<int> m_inFlight{0};
    bool m_installed = false;
    bool m_enableCivilianSeam = false;
    uint64_t m_lastFullSweepMs = 0;

    std::atomic<uint64_t> m_policeTicks{0};
    std::atomic<uint64_t> m_civilianTicks{0};
    std::atomic<uint64_t> m_autopilotTicks{0};
    std::atomic<uint64_t> m_unknownTicks{0};

    // Fixed-size zero-allocation active vehicle trackers (entries expire after 1500 ms)
    struct ActiveSlot {
        uintptr_t vehicle = 0;
        uint64_t lastMs = 0;
    };
    static constexpr size_t kMaxTrackedPolice = 32;
    static constexpr size_t kMaxTrackedCiv = 128;
    std::array<ActiveSlot, kMaxTrackedPolice> m_policeSlots{};
    std::array<ActiveSlot, kMaxTrackedCiv> m_civSlots{};

    std::atomic<int> m_activePolice{0};
    std::atomic<int> m_activeCiv{0};
    std::atomic<uint64_t> m_lastTelemetryMs{0};
    std::atomic<uint64_t> m_lastCountSweepMs{0};

    // Last observed police telemetry for HUD card
    std::atomic<float> m_lastPolThrottle{0.0f};
    std::atomic<float> m_lastPolBrake{0.0f};
    std::atomic<float> m_lastPolSteer{0.0f};
    std::atomic<float> m_lastPolHandBrake{0.0f};
    std::atomic<bool> m_lastPolOnRoad{false};
};

} // namespace ai
