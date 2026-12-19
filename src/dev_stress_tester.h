#pragma once
#include <atomic>
#include <cstdint>
#ifdef AI_DEV_STRESS_TESTER
#include "canvas_hud.h"
#endif

// ============================================================================
// Strippable Dev Stress Tester
// Compile with /DAI_DEV_STRESS_TESTER during development.
// Remove /DAI_DEV_STRESS_TESTER (or delete dev_stress_tester.h/.cpp) to strip
// 100% of stress-tester code from release builds with zero runtime footprint.
// ============================================================================

namespace ai {

#ifdef AI_DEV_STRESS_TESTER

class DevStressTester {
public:
    static DevStressTester& Get();

    void PollInput(bool gameFocused);
    void DrainPendingCommands();
    void OnWorldChanged();
    void RenderCanvas(uintptr_t hud, float topY, float panelWidth = 520.0f);

    bool IsMenuOpen() const;
    bool ConsumeReloadGraphRequest();

private:
    std::atomic<bool> m_menuOpen{false};
    PendingCommandMask m_pendingCmdMask{};
    bool m_prevF8 = false;
    bool m_prevNum[7]{};
    std::atomic<bool> m_reloadGraphRequested{false};
    char m_statusMsg[96] = "Ready";
    uint64_t m_statusExpireMs = 0;
};

#else

class DevStressTester {
public:
    static DevStressTester& Get() { static DevStressTester s; return s; }
    void PollInput(bool) {}
    void DrainPendingCommands() {}
    void OnWorldChanged() {}
    void RenderCanvas(uintptr_t, float, float = 520.0f) {}
    bool IsMenuOpen() const { return false; }
    bool ConsumeReloadGraphRequest() { return false; }
};

#endif

} // namespace ai
