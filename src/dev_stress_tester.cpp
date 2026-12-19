#include "dev_stress_tester.h"

#ifdef AI_DEV_STRESS_TESTER
#include "../include/mt_plugin.hpp"
#include "ue_bridge.h"
#include "police_driver.h"
#include "pursuit_director.h"
#include "suspect_learner.h"
#include "road_graph.h"
#include "trace_logger.h"
#include <windows.h>
#include <cstdio>
#include <cwchar>

namespace ai {

DevStressTester& DevStressTester::Get() {
    static DevStressTester instance;
    return instance;
}

bool DevStressTester::IsMenuOpen() const {
    return m_menuOpen.load(std::memory_order_relaxed);
}

bool DevStressTester::ConsumeReloadGraphRequest() {
    return m_reloadGraphRequested.exchange(false, std::memory_order_acq_rel);
}

void DevStressTester::PollInput(bool gameFocused) {
    if (!gameFocused) {
        m_prevF8 = false;
        for (bool& b : m_prevNum) b = false;
        return;
    }

    bool downF8 = (GetAsyncKeyState(VK_F8) & 0x8000) != 0;
    if (downF8 && !m_prevF8) {
        bool nextOpen = !m_menuOpen.load(std::memory_order_relaxed);
        m_menuOpen.store(nextOpen, std::memory_order_relaxed);
        MT_LOG("DevStressTester: menu=%d", (int)nextOpen);
    }
    m_prevF8 = downF8;

    if (!m_menuOpen.load(std::memory_order_relaxed)) {
        for (bool& b : m_prevNum) b = false;
        return;
    }

    static constexpr int kKeys[7][2] = {
        { '1', VK_NUMPAD1 },
        { '2', VK_NUMPAD2 },
        { '3', VK_NUMPAD3 },
        { '4', VK_NUMPAD4 },
        { '5', VK_NUMPAD5 },
        { '6', VK_NUMPAD6 },
        { '7', VK_NUMPAD7 }
    };

    for (int i = 0; i < 7; ++i) {
        bool down = ((GetAsyncKeyState(kKeys[i][0]) & 0x8000) != 0) ||
                    ((GetAsyncKeyState(kKeys[i][1]) & 0x8000) != 0);
        if (down && !m_prevNum[i]) {
            m_pendingCmdMask.EnqueueBit(1u << i);
        }
        m_prevNum[i] = down;
    }
}

void DevStressTester::OnWorldChanged() {
    m_pendingCmdMask.DrainAll();
    m_menuOpen.store(false, std::memory_order_relaxed);
    m_prevF8 = false;
    for (bool& b : m_prevNum) b = false;
    std::snprintf(m_statusMsg, sizeof(m_statusMsg), "Ready");
    m_statusExpireMs = 0;
    PolicePursuitDriver::Get().SetNativeOverrideEnabled(true);
}

void DevStressTester::DrainPendingCommands() {
    uint32_t mask = m_pendingCmdMask.DrainAll();
    if (mask == 0u) return;
    if (!UEBridge::Get().IsPlayableWorld(RoadGraph::Get().NodeCount())) {
        std::snprintf(m_statusMsg, sizeof(m_statusMsg), "Disabled in Main Menu");
        m_statusExpireMs = GetTickCount64() + 2000;
        return;
    }

    auto setStatus = [&](const char* msg) {
        std::snprintf(m_statusMsg, sizeof(m_statusMsg), "%s", msg);
        m_statusExpireMs = GetTickCount64() + 3000;
    };

    auto& dir = PursuitDirector::Get();
    auto& drv = PolicePursuitDriver::Get();

    for (int i = PendingCommandMask::PopNextIndex(mask);
         i >= 0;
         i = PendingCommandMask::PopNextIndex(mask)) {
        switch (i) {
            case 0: {
                int nextHeat = (dir.Snapshot().heat + 1) % 6;
                if (nextHeat == 0) {
                    dir.ClearPursuit(false);
                    drv.ClearAllUnits();
                } else {
                    dir.SetHeatLevel(nextHeat, true);
                }
                char tmp[64];
                std::snprintf(tmp, sizeof(tmp), "Heat set to %d", nextHeat);
                setStatus(tmp);
                MT_LOG("DevStressTester [1]: Heat=%d", nextHeat);
                break;
            }
            case 1: {
                dir.ClearPursuit(false);
                drv.ClearAllUnits();
                setStatus("Pursuit Cleared -> Calm Patrol");
                MT_LOG("DevStressTester [2]: Cleared Pursuit -> Patrol");
                TraceLogger::Get().Logf("DEV_STRESS clear_patrol");
                break;
            }
            case 2: {
                bool next = !drv.IsNativeOverrideEnabled();
                drv.SetNativeOverrideEnabled(next);
                setStatus(next ? "AI Engine: NATIVE C++ 60Hz" : "AI Engine: VANILLA (A/B)");
                MT_LOG("DevStressTester [3]: NativeOverride=%d", (int)next);
                TraceLogger::Get().Logf("DEV_STRESS native_override=%d", (int)next);
                break;
            }
            case 3: {
                dir.CyclePerfPreset();
                char tmp[64];
                std::snprintf(tmp, sizeof(tmp), "Perf Preset -> %s", PerfPresetName(dir.Snapshot().preset));
                setStatus(tmp);
                break;
            }
            case 4: {
                SuspectLearner::Get().ResetAllLearning();
                dir.SaveProfileNow();
                setStatus("Reset Learned Suspect Profile");
                MT_LOG("DevStressTester [5]: Reset learned profile");
                break;
            }
            case 5: {
                TraceLogger::Get().StampMarker("STRESS TESTER MARKER");
                setStatus("Stamped Trace Log Marker");
                break;
            }
            case 6: {
                if (dir.Snapshot().heat < 4) dir.SetHeatLevel(4, false);
                bool ok = dir.TrySpawnRhinoAhead(15000.0f);
                setStatus(ok ? "Spawned Black Muhan/Duro Rhino ahead!" : "Rhino spawn blocked (check road/log)");
                break;
            }
        }
    }
}

void DevStressTester::RenderCanvas(uintptr_t hud, float topY, float panelWidth) {
    if (!m_menuOpen.load(std::memory_order_relaxed) || !hud) return;

    auto& bridge = UEBridge::Get();
    auto& drv = PolicePursuitDriver::Get();
    auto dir = PursuitDirector::Get().Snapshot();

    const FLinearColor kBg         { 0.03f, 0.03f, 0.05f, 0.94f };
    const FLinearColor kHeaderBg   { 0.28f, 0.12f, 0.04f, 0.96f };
    const FLinearColor kAccent     { 1.00f, 0.56f, 0.14f, 0.95f };
    const FLinearColor kWhite      { 1.00f, 1.00f, 1.00f, 1.00f };
    const FLinearColor kGreen      { 0.25f, 1.00f, 0.45f, 1.00f };
    const FLinearColor kAmber      { 1.00f, 0.82f, 0.25f, 1.00f };
    const FLinearColor kMuted      { 0.72f, 0.78f, 0.86f, 1.00f };

    const float x = 18.0f;
    const float y0 = topY + 10.0f;
    const float w = panelWidth;
    const float headerH = 28.0f;
    const float lineH = 21.0f;
    const int lines = 8;
    const float h = headerH + 12.0f + lines * lineH + 10.0f;

    bridge.DrawHudRect(hud, kBg, x, y0, w, h);
    bridge.DrawHudRect(hud, kHeaderBg, x, y0, w, headerH);
    bridge.DrawHudRect(hud, kAccent, x, y0, 4.0f, h);

    bridge.DrawHudText(hud, L"DEV STRESS TESTER  (F8 Close | Strippable Build)", kWhite, x + 14.0f, y0 + 5.0f, 1.02f, 0);

    float y = y0 + headerH + 8.0f;
    const float tx = x + 14.0f;
    wchar_t buf[180];

    int nextH = (dir.heat + 1) % 6;
    std::swprintf(buf, 180, L"[1] Cycle Heat Level : HEAT %d -> %d  (0=Patrol, 2+=Swarm, 4+=Rhino)", dir.heat, nextH);
    bridge.DrawHudText(hud, buf, dir.heat > 0 ? kAmber : kWhite, tx, y, 0.94f, 0);
    y += lineH;

    bridge.DrawHudText(hud, L"[2] Clear Pursuit    : Reset Heat -> 0 + Calm Patrol + Sirens OFF", kWhite, tx, y, 0.94f, 0);
    y += lineH;

    bool nativeOn = drv.IsNativeOverrideEnabled();
    std::swprintf(buf, 180, L"[3] Police AI Engine : %s", nativeOn ? L"NATIVE C++ 60Hz (DLL)" : L"VANILLA DrivingAI (A/B)");
    bridge.DrawHudText(hud, buf, nativeOn ? kGreen : kAmber, tx, y, 0.94f, 0);
    y += lineH;

    std::swprintf(buf, 180, L"[4] Perf Preset      : %S  (Stock / Enhanced / Chaos)", PerfPresetName(dir.preset));
    bridge.DrawHudText(hud, buf, kWhite, tx, y, 0.94f, 0);
    y += lineH;

    bridge.DrawHudText(hud, L"[5] Reset Learned AI : Clear EMAs, Trail & Hotspots JSON", kWhite, tx, y, 0.94f, 0);
    y += lineH;

    bridge.DrawHudText(hud, L"[6] Stamp Log Marker : Write marker to police_ai_trace.log", kMuted, tx, y, 0.94f, 0);
    y += lineH;

    bridge.DrawHudText(hud, L"[7] Spawn Black Rhino: Spawn Muhan/Duro Rhino oncoming ahead", kAmber, tx, y, 0.94f, 0);
    y += lineH;

    wchar_t wStatus[128]{};
    if (GetTickCount64() < m_statusExpireMs) {
        std::swprintf(wStatus, 128, L"Status: %S", m_statusMsg);
        bridge.DrawHudText(hud, wStatus, kGreen, tx, y, 0.95f, 0);
    } else {
        bridge.DrawHudText(hud, L"Press 1-7 (or Numpad 1-7) while this panel is open", kMuted, tx, y, 0.92f, 0);
    }
}

} // namespace ai
#endif // AI_DEV_STRESS_TESTER
