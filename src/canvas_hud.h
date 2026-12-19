#pragma once
#include <atomic>
#include <cstdint>

namespace ai {

// Pure testable generic trampoline builder for arbitrary RIP-independent prologue length N >= 14.
void BuildTrampolineBytesN(uint8_t* out, const uint8_t* origPrologue, size_t prologueLen, uint64_t resumeAddr);

// P1: Lock-free command bitmask shared between worker hotkey poll and game-thread HUD drain.
struct PendingCommandMask {
    std::atomic<uint32_t> bits{0};

    void EnqueueBit(uint32_t bit) {
        bits.fetch_or(bit, std::memory_order_release);
    }

    uint32_t DrainAll() {
        return bits.exchange(0u, std::memory_order_acq_rel);
    }

    static int PopNextIndex(uint32_t& mask) {
        if (mask == 0u) return -1;
        for (int i = 0; i < 32; ++i) {
            uint32_t b = (1u << i);
            if ((mask & b) != 0u) {
                mask &= ~b;
                return i;
            }
        }
        return -1;
    }
};

// P8: Resolution-aware HUD layout avoiding overlap between left debug/stress cards and top-center Pursuit HUD.
struct PursuitHudLayout {
    float cardWidth = 520.0f;
    float pursuitX = 770.0f;
    float pursuitWidth = 380.0f;
};

PursuitHudLayout ComputePursuitHudLayout(float viewW, bool debugCardExpanded, bool stressMenuOpen);

class CanvasHUD {
public:
    // Verified 1/1 IDA signature for AHUD::DrawHUD(AHUD* this)
    // First 19 bytes: 40 53 | 48 81 EC 90 00 00 00 | 48 8B D9 | 48 81 C1 30 03 00 00 (zero RIP-relative ops)
    static constexpr const char* kDrawHUDSig =
        "40 53 48 81 EC 90 00 00 00 48 8B D9 48 81 C1 30 03 00 00 8B 41 0C C7 41 08 00 00 00 00";
    static constexpr size_t kPrologueLen = 19;

    static CanvasHUD& Get();

    // Installs native 1/1 x64 detour on AHUD::DrawHUD() — draws cleanly on UE UCanvas
    // regardless of Blueprint ReceiveDrawHUD overrides or UE4SS ProcessEvent hooks.
    bool Install(bool startDebugCardVisible);
    void Uninstall();

    void ToggleDebugCard();
    bool IsDebugCardVisible() const { return m_debugCardVisible.load(std::memory_order_relaxed); }
    uint64_t FramesDrawn() const { return m_framesDrawn.load(std::memory_order_relaxed); }

    void OnDrawHUD(uintptr_t hud);

private:
    using DrawHUDFn = void(__fastcall*)(uintptr_t hud);
    static void __fastcall DetourThunk(uintptr_t hud);

    void Render(uintptr_t hud);
    void RenderDrawingImpl(uintptr_t hud);
    static void InvokeRenderSEH(CanvasHUD* self, uintptr_t hud);
    static void InvokeHudDrawSEH(CanvasHUD* self, uintptr_t hud, bool* outFaulted);

    uintptr_t m_targetAddr = 0;
    uint8_t m_origBytes[kPrologueLen]{};
    uint8_t* m_trampolineMem = nullptr;
    DrawHUDFn m_origFn = nullptr;
    std::atomic<bool> m_active{false};
    std::atomic<int> m_inFlight{0};
    bool m_installed = false;
    std::atomic<bool> m_debugCardVisible{true};
    std::atomic<uint64_t> m_framesDrawn{0};
};

} // namespace ai
