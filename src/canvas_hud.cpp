#include "canvas_hud.h"
#include "driving_hook.h"
#ifndef AI_UNIT_TEST_BUILD
#include "../include/mt_plugin.hpp"
#include "ue_bridge.h"
#include "road_graph.h"
#include "police_driver.h"
#include "pursuit_director.h"
#include "suspect_learner.h"
#ifdef AI_DEV_STRESS_TESTER
#include "dev_stress_tester.h"
#include "driving_debugger.h"
#endif
#include "trace_logger.h"
#include <windows.h>
#endif
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <cwchar>

namespace ai {

void BuildTrampolineBytesN(uint8_t* out, const uint8_t* origPrologue, size_t prologueLen, uint64_t resumeAddr) {
    std::memcpy(out, origPrologue, prologueLen);
    BuildAbsJump14(out + prologueLen, resumeAddr);
}

PursuitHudLayout ComputePursuitHudLayout(float viewW, bool debugCardExpanded, bool stressMenuOpen) {
    if (viewW < 1.0f) viewW = 1920.0f;
    PursuitHudLayout out{};
    out.cardWidth = (std::min)(520.0f, viewW * 0.36f);
    out.pursuitWidth = (std::min)(380.0f, viewW * 0.34f);
    float centeredX = (viewW - out.pursuitWidth) * 0.5f;
    if (viewW < 1480.0f && (debugCardExpanded || stressMenuOpen)) {
        out.pursuitX = (std::max)(centeredX, 18.0f + out.cardWidth + 12.0f);
    } else {
        out.pursuitX = centeredX;
    }
    return out;
}

#ifndef AI_UNIT_TEST_BUILD

CanvasHUD& CanvasHUD::Get() {
    static CanvasHUD instance;
    return instance;
}

void __fastcall CanvasHUD::DetourThunk(uintptr_t hud) {
    auto& inst = CanvasHUD::Get();
    struct InFlightGuard {
        std::atomic<int>& c;
        explicit InFlightGuard(std::atomic<int>& counter) : c(counter) {
            c.fetch_add(1, std::memory_order_acquire);
        }
        ~InFlightGuard() {
            c.fetch_sub(1, std::memory_order_release);
        }
    } guard(inst.m_inFlight);
    inst.OnDrawHUD(hud);
}

bool CanvasHUD::Install(bool startDebugCardVisible) {
    m_debugCardVisible.store(startDebugCardVisible, std::memory_order_relaxed);
    if (m_installed) return true;
    if (!mt::api) return false;

    auto matches = mt::find_sig(kDrawHUDSig);
    if (matches.size() != 1) {
        MT_LOG("CanvasHUD::Install ABORTED: AHUD::DrawHUD signature matched %zu sites (expected 1).", matches.size());
        TraceLogger::Get().Logf("HUD_HOOK_ABORT sig_matches=%zu", matches.size());
        return false;
    }

    m_targetAddr = matches[0];
    if (!mt::rd(m_targetAddr, m_origBytes, kPrologueLen)) {
        MT_LOG("CanvasHUD::Install FAILED: could not read %zu prologue bytes at %p", kPrologueLen, (void*)m_targetAddr);
        return false;
    }

    m_trampolineMem = (uint8_t*)VirtualAlloc(nullptr, 64, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
    if (!m_trampolineMem) {
        MT_LOG("CanvasHUD::Install FAILED: VirtualAlloc returned null");
        return false;
    }

    uint8_t tramp[kPrologueLen + 14]{};
    BuildTrampolineBytesN(tramp, m_origBytes, kPrologueLen, (uint64_t)(m_targetAddr + kPrologueLen));
    std::memcpy(m_trampolineMem, tramp, sizeof(tramp));
    FlushInstructionCache(GetCurrentProcess(), m_trampolineMem, sizeof(tramp));
    m_origFn = reinterpret_cast<DrawHUDFn>(m_trampolineMem);

    m_active.store(true, std::memory_order_release);

    uint8_t patch[kPrologueLen]{};
    BuildAbsJump14(patch, (uint64_t)&CanvasHUD::DetourThunk);
    for (size_t i = 14; i < kPrologueLen; ++i) patch[i] = 0x90;

    if (!mt::api->patch_bytes(m_targetAddr, patch, (int)kPrologueLen)) {
        m_active.store(false, std::memory_order_release);
        MT_LOG("CanvasHUD::Install FAILED: api->patch_bytes failed at %p", (void*)m_targetAddr);
        return false;
    }

    m_installed = true;
    uintptr_t rva = m_targetAddr - mt::api->module_base();
    MT_LOG("CanvasHUD::Install OK (1/1 AHUD::DrawHUD sig match) target=%p (RVA=0x%llX)",
           (void*)m_targetAddr, (unsigned long long)rva);
    TraceLogger::Get().Logf("HUD_HOOK_OK sig=1/1 target=0x%llX RVA=0x%llX",
                            (unsigned long long)m_targetAddr, (unsigned long long)rva);
    return true;
}

void CanvasHUD::Uninstall() {
    m_active.store(false, std::memory_order_release);
    if (!m_installed || !m_targetAddr || !mt::api) return;
    mt::api->patch_bytes(m_targetAddr, m_origBytes, (int)kPrologueLen);
    for (int i = 0; i < 500 && m_inFlight.load(std::memory_order_acquire) > 0; ++i) {
        Sleep(1);
    }
    m_installed = false;
    MT_LOG("CanvasHUD::Uninstall restored %zu original bytes at %p (inFlight=%d)",
           kPrologueLen, (void*)m_targetAddr, m_inFlight.load(std::memory_order_relaxed));
}

void CanvasHUD::ToggleDebugCard() {
    bool prev = m_debugCardVisible.load(std::memory_order_relaxed);
    m_debugCardVisible.store(!prev, std::memory_order_relaxed);
}

void CanvasHUD::InvokeRenderSEH(CanvasHUD* self, uintptr_t hud) {
    __try {
        self->Render(hud);
    } __except (mt::ownFaultOnly(GetExceptionCode(), GetExceptionInformation())) {
    }
}

void CanvasHUD::InvokeHudDrawSEH(CanvasHUD* self, uintptr_t hud, bool* outFaulted) {
    __try {
        self->RenderDrawingImpl(hud);
    } __except (mt::ownFaultOnly(GetExceptionCode(), GetExceptionInformation())) {
        if (outFaulted) *outFaulted = true;
    }
}

void CanvasHUD::OnDrawHUD(uintptr_t hud) {
    if (m_origFn) m_origFn(hud);

    if (!hud || !m_active.load(std::memory_order_acquire) || !mt::api || mt::api->stopping()) return;

    InvokeRenderSEH(this, hud);
}

static void DrawProgressBar(const UEBridge& bridge, uintptr_t hud,
                            float x, float y, float w, float h, float frac,
                            FLinearColor bg, FLinearColor fill) {
    if (frac < 0.0f) frac = 0.0f;
    if (frac > 1.0f) frac = 1.0f;
    bridge.DrawHudRect(hud, bg, x, y, w, h);
    if (frac > 0.005f) {
        bridge.DrawHudRect(hud, fill, x, y, w * frac, h);
    }
}

static const char* ContactActionShortName(uint8_t action) {
    switch (action) {
        case 1: return "CloseIn";
        case 2: return "Ram";
        case 3: return "PIT";
        case 4: return "Pin";
        default: return "None";
    }
}

void CanvasHUD::Render(uintptr_t hud) {
    auto& bridge = UEBridge::Get();
    const auto& off = bridge.Offsets();
    if (!off.hudReady) {
        if (!bridge.ResolveHUD()) return;
    }

    // 1. Refresh world pointers & authority flag
    bridge.UpdateWorldFromHUD(hud);

    // 2. Standalone / Listen-Server authority guard: idle cleanly when joined as a multiplayer client
    if (!bridge.HasWorldAuthority()) {
        if (PursuitDirector::Get().Snapshot().heat > 0) {
            PursuitDirector::Get().ClearPursuit(false);
            PolicePursuitDriver::Get().ClearAllUnits(false);
        }
        if (m_debugCardVisible.load(std::memory_order_relaxed)) {
            const FLinearColor kSolidBlack{ 0.02f, 0.02f, 0.03f, 0.92f };
            const FLinearColor kAmber     { 1.00f, 0.78f, 0.18f, 1.00f };
            const FLinearColor kMuted     { 0.72f, 0.78f, 0.86f, 1.00f };
            bridge.DrawHudRect(hud, kSolidBlack, 18.0f, 18.0f, 340.0f, 28.0f);
            bridge.DrawHudRect(hud, kAmber, 18.0f, 18.0f, 4.0f, 28.0f);
            bridge.DrawHudText(hud, L"[AI OVERHAUL] CLIENT MODE (IDLE)", kMuted, 30.0f, 24.0f, 1.0f, 0);
        }
        return;
    }

    // 3. RoadGraph load / reload check + export map bounds & road overlay for offline HTML debugger
    auto wp = bridge.GetWorldPointers();
    auto& graph = RoadGraph::Get();
    bool manualReload = false;
#ifdef AI_DEV_STRESS_TESTER
    manualReload = DevStressTester::Get().ConsumeReloadGraphRequest();
#endif
    if (wp.navActor && (manualReload || wp.navActor != graph.SourceNavActor() || !graph.IsLoaded())) {
        if (manualReload) graph.Clear();
        if (graph.SnapshotFromNavigation(wp.navActor)) {
#ifdef AI_DEV_STRESS_TESTER
            if (bridge.IsPlayableWorld(graph.NodeCount())) {
                WorldMapBounds mb{};
                bridge.ReadWorldMapBounds(mb);
                DrivingDebugger::Get().ExportMapContext(mb, graph);
            }
#endif
        }
    }

    // 4. Begin per-frame driver & budget windows and tick PursuitDirector (detects P4 world change BEFORE commands!)
    PursuitDirector::Get().BeginDriverFrame();
    PolicePursuitDriver::Get().BeginFrame();
    PursuitDirector::Get().TickFrame(0.0f);

    // 5. Drain queued DevStressTester & DrivingDebugger commands on the game thread
#ifdef AI_DEV_STRESS_TESTER
    DevStressTester::Get().DrainPendingCommands();
    DrivingDebugger::Get().DrainPendingCommands();
#endif

    // 7. HUD drawing phase (guarded by ModSubsystem::Hud; 5 faults ONLY disable step 7 drawing)
    auto& gov = PursuitDirector::Get().FaultGovernor();
    if (!gov.IsDisabled(ModSubsystem::Hud)) {
        LARGE_INTEGER qpcStart{}, qpcEnd{}, qpcFreq{};
        QueryPerformanceFrequency(&qpcFreq);
        QueryPerformanceCounter(&qpcStart);
        bool hudFaulted = false;
        InvokeHudDrawSEH(this, hud, &hudFaulted);
        QueryPerformanceCounter(&qpcEnd);
        if (hudFaulted) {
            bool newlyDisabled = gov.RecordFault(ModSubsystem::Hud);
            MT_LOG("CanvasHUD: SEH fault caught in HUD draw (disabled=%d)", (int)newlyDisabled);
        }
        uint32_t hudUs = (qpcFreq.QuadPart > 0)
                             ? (uint32_t)(((qpcEnd.QuadPart - qpcStart.QuadPart) * 1000000LL) / qpcFreq.QuadPart)
                             : 0u;
        PursuitDirector::Get().SetLastHudUs(hudUs);
    } else {
        PursuitDirector::Get().SetLastHudUs(0u);
    }
}

void CanvasHUD::RenderDrawingImpl(uintptr_t hud) {
    auto& bridge = UEBridge::Get();
    const auto& off = bridge.Offsets();
    auto& graph = RoadGraph::Get();

    // Read viewport SizeX/SizeY dynamically via UCanvas::SizeX / SizeY (fallback +0x40/+0x44)
    float viewW = 1920.0f;
    float viewH = 1080.0f;
    if (off.hud_Canvas >= 0) {
        uintptr_t canvas = mt::get<uintptr_t>(hud + off.hud_Canvas, 0);
        if (!canvas) return;
        int offSX = (off.canvas_SizeX >= 0) ? off.canvas_SizeX : 0x40;
        int offSY = (off.canvas_SizeY >= 0) ? off.canvas_SizeY : 0x44;
        int32_t sx = mt::get<int32_t>(canvas + offSX, 1920);
        int32_t sy = mt::get<int32_t>(canvas + offSY, 1080);
        if (sx >= 640 && sx <= 7680) viewW = (float)sx;
        if (sy >= 360 && sy <= 4320) viewH = (float)sy;
    }
    (void)viewH;

    uint64_t frame = m_framesDrawn.fetch_add(1, std::memory_order_relaxed) + 1;
    if (frame == 1) {
        MT_LOG("CanvasHUD: first native AHUD::DrawHUD frame rendered cleanly on hud=%p (viewW=%.0f)", (void*)hud, viewW);
        TraceLogger::Get().Logf("CANVAS_HUD_FIRST_FRAME hud=0x%llX viewW=%.0f", (unsigned long long)hud, viewW);
    }

    HookStats st = DrivingHook::Get().SnapshotStats();
    NearestPoliceSummary nearCop = PolicePursuitDriver::Get().SnapshotNearestSummary();
    DirectorSnapshot dir = PursuitDirector::Get().Snapshot();
    const auto& prof = SuspectLearner::Get().Profile();
    uintptr_t font = 0;

    const bool debugExpanded = m_debugCardVisible.load(std::memory_order_relaxed);
    bool stressOpen = false;
#ifdef AI_DEV_STRESS_TESTER
    stressOpen = DevStressTester::Get().IsMenuOpen();
#endif
    PursuitHudLayout layout = ComputePursuitHudLayout(viewW, debugExpanded, stressOpen);

    const FLinearColor kSolidBlack { 0.02f, 0.02f, 0.03f, 0.92f };
    const FLinearColor kHeaderBg   { 0.06f, 0.14f, 0.28f, 0.96f };
    const FLinearColor kBorderBlue { 0.20f, 0.58f, 1.00f, 0.95f };
    const FLinearColor kWhite      { 1.00f, 1.00f, 1.00f, 1.00f };
    const FLinearColor kBrightGrn  { 0.25f, 1.00f, 0.48f, 1.00f };
    const FLinearColor kCyan       { 0.20f, 0.85f, 1.00f, 1.00f };
    const FLinearColor kRed        { 0.96f, 0.22f, 0.22f, 1.00f };
    const FLinearColor kAmber      { 1.00f, 0.78f, 0.18f, 1.00f };
    const FLinearColor kMuted      { 0.72f, 0.78f, 0.86f, 1.00f };
    const FLinearColor kBarBg      { 0.12f, 0.14f, 0.18f, 0.95f };

    // =========================================================================
    // 1. TOP-CENTER PURSUIT HUD (Heat 1-5 Badge, Evading/Bust Bars — Tactic-Free per R11)
    // =========================================================================
    if (dir.heat > 0) {
        const float pw = layout.pursuitWidth;
        const float px = layout.pursuitX;
        const float py = 18.0f;
        const float ph = 74.0f;

        FLinearColor heatCol = (dir.heat >= 4) ? kRed : ((dir.heat >= 2) ? kAmber : kBorderBlue);
        bridge.DrawHudRect(hud, kSolidBlack, px, py, pw, ph);
        bridge.DrawHudRect(hud, heatCol, px, py, pw, 4.0f);

        wchar_t hdr[128];
        std::swprintf(hdr, 128, L"HEAT %d  |  %s  |  UNITS: %d/%d",
                      dir.heat, dir.hasLOS ? L"PURSUIT" : L"COOLDOWN",
                      dir.activePolice, dir.maxPoliceBudget);
        bridge.DrawHudText(hud, hdr, heatCol, px + 14.0f, py + 10.0f, 1.15f, font);

        if (dir.bustProgress > 0.01f) {
            bridge.DrawHudText(hud, L"BUSTED", kRed, px + 14.0f, py + 34.0f, 1.0f, font);
            DrawProgressBar(bridge, hud, px + 14.0f, py + 54.0f, pw - 28.0f, 10.0f, dir.bustProgress, kBarBg, kRed);
        } else if (!dir.hasLOS && dir.cooldownProgress > 0.01f) {
            bridge.DrawHudText(hud, L"EVADING / COOLDOWN", kCyan, px + 14.0f, py + 34.0f, 1.0f, font);
            DrawProgressBar(bridge, hud, px + 14.0f, py + 54.0f, pw - 28.0f, 10.0f, dir.cooldownProgress, kBarBg, kCyan);
        } else {
            wchar_t sub[96];
            std::swprintf(sub, 96, L"PURSUIT ACTIVE  %s", dir.heat < 5 ? L"(ESCALATING)" : L"(MAX HEAT)");
            bridge.DrawHudText(hud, sub, kWhite, px + 14.0f, py + 34.0f, 0.96f, font);
            DrawProgressBar(bridge, hud, px + 14.0f, py + 54.0f, pw - 28.0f, 8.0f,
                            dir.heat < 5 ? dir.heatProgress : 1.0f, kBarBg, heatCol);
        }
    } else if (dir.bannerEvaded || dir.bannerBusted) {
        const float pw = (std::min)(320.0f, layout.pursuitWidth);
        const float px = layout.pursuitX + (layout.pursuitWidth - pw) * 0.5f;
        const float py = 22.0f;
        FLinearColor col = dir.bannerBusted ? kRed : kBrightGrn;
        bridge.DrawHudRect(hud, kSolidBlack, px, py, pw, 40.0f);
        bridge.DrawHudRect(hud, col, px, py, pw, 4.0f);
        bridge.DrawHudText(hud, dir.bannerBusted ? L"BUSTED  -  FINE ISSUED" : L"EVADED  -  PURSUIT CLEARED",
                           col, px + 26.0f, py + 12.0f, 1.18f, font);
    }

    // =========================================================================
    // 2. TOP-LEFT F9 SOLID-BLACK POLICE AI DEBUG CARD
    // =========================================================================
    const float bx = 18.0f;
    const float by = 18.0f;
    float cardBottomY = by;

    if (!debugExpanded) {
        const float bw = (std::min)(390.0f, layout.cardWidth);
        const float bh = 28.0f;
        bridge.DrawHudRect(hud, kSolidBlack, bx, by, bw, bh);
        bridge.DrawHudRect(hud, st.installed ? kBorderBlue : kRed, bx, by, 4.0f, bh);
        wchar_t badge[160];
        std::swprintf(badge, 160, L"[AI OVERHAUL v1] %s | H:%d P:%d C:%d (F8/F9)",
                      nearCop.nativeActive ? L"NATIVE" : L"VANILLA",
                      dir.heat, st.activePoliceCount, st.activeCivilianCount);
        bridge.DrawHudText(hud, badge, st.installed ? kWhite : kRed, bx + 12.0f, by + 6.0f, 1.0f, font);
        cardBottomY = by + bh;
    } else {
        const float cw = layout.cardWidth;
        const float lineH = 22.0f;
        const int numLines = 10;
        const float headerH = 30.0f;
        const float ch = headerH + 14.0f + numLines * lineH + 10.0f;

        bridge.DrawHudRect(hud, kSolidBlack, bx, by, cw, ch);
        bridge.DrawHudRect(hud, kHeaderBg, bx, by, cw, headerH);
        bridge.DrawHudRect(hud, st.installed ? kBorderBlue : kRed, bx, by, 4.0f, ch);

        bridge.DrawHudText(hud, L"POLICE AI OVERHAUL DLL v1  [COMPREHENSIVE 60Hz]", kWhite, bx + 14.0f, by + 6.0f, 1.06f, font);

        float y = by + headerH + 10.0f;
        const float tx = bx + 14.0f;
        wchar_t line[240];

        std::swprintf(line, 240, L"Engine & Graph : %s | Graph=%d nodes | Preset=%S",
                      nearCop.nativeActive ? L"NATIVE 60Hz" : L"VANILLA",
                      graph.NodeCount(), PerfPresetName(dir.preset));
        bridge.DrawHudText(hud, line, (st.installed && graph.IsLoaded()) ? kBrightGrn : kAmber, tx, y, 0.94f, font);
        y += lineH;

        std::swprintf(line, 240, L"Heat & Budget  : H=%d (%s) | Pol=%d/%d Civ=%d | Traf=%.2fx",
                      dir.heat, dir.hasLOS ? L"LOS" : L"NO-LOS",
                      st.activePoliceCount, dir.maxPoliceBudget, st.activeCivilianCount,
                      dir.appliedTrafficDensity);
        bridge.DrawHudText(hud, line, dir.heat > 0 ? kAmber : kWhite, tx, y, 0.94f, font);
        y += lineH;

        std::swprintf(line, 240, L"Player Profile : Off=%.0f%% Onc=%.0f%% Jk=%.0f%% Avg=%.0fkph | Tr=%d Hot=%d",
                      prof.EffOffroad() * 100.0f, prof.EffOncoming() * 100.0f,
                      prof.EffJuke() * 100.0f, prof.EffAvgSpeedKph(),
                      SuspectLearner::Get().TrailCount(), SuspectLearner::Get().HotspotCount());
        bridge.DrawHudText(hud, line, kCyan, tx, y, 0.92f, font);
        y += lineH;

        if (nearCop.valid) {
            const char* tacticTag = "";
            if (dir.swarmActive && nearCop.swarmStage != SwarmStage::None) {
                tacticTag = SwarmStageName(nearCop.swarmStage);
            } else if (dir.boxActive && nearCop.boxSlot != BoxSlot::None) {
                tacticTag = BoxSlotName(nearCop.boxSlot);
            }
            std::swprintf(line, 240, L"Nearest Cop    : [%S] %S%s%S  D=%.0fm  %.0fkph  G=%d",
                          PackRoleName(nearCop.role),
                          PoliceDriveModeName(nearCop.mode),
                          (tacticTag[0] != '\0') ? L":" : L"",
                          tacticTag,
                          nearCop.distToPlayerM, nearCop.speedKph, nearCop.gear);
            bridge.DrawHudText(hud, line, kAmber, tx, y, 0.94f, font);
            y += lineH;

            std::swprintf(line, 240, L"Cop Controls   : T=%.2f B=%.2f S=%+.2f RPM=%.0f Rd=%s Brdg=%d A*=%d W=%d",
                          nearCop.throttle, nearCop.brake, nearCop.steer, nearCop.rpm,
                          nearCop.onRoad ? L"Y" : L"N", (int)nearCop.isOnBridge,
                          nearCop.pathNodes, nearCop.whiskerHits);
            bridge.DrawHudText(hud, line, kWhite, tx, y, 0.92f, font);
            y += lineH;

            const wchar_t* capStr = nearCop.offroadCapable ? L"OFFROAD_CAP" : L"ROAD_ONLY";
            const wchar_t* diffStr = (nearCop.diffLockMode == 4) ? L"4H" : ((nearCop.diffLockMode == 2) ? L"2H" : L"N/A");
            std::swprintf(line, 240, L"Cop Substates  : %s | Diff=%s | Contact=%S | GC=%d/7 (%.0fs)",
                          capStr, diffStr, ContactActionShortName(nearCop.contactAction),
                          dir.frontRespawnCount, dir.frontRespawnCooldownSec);
            bridge.DrawHudText(hud, line, kCyan, tx, y, 0.92f, font);
            y += lineH;
        } else {
            bridge.DrawHudText(hud, L"Nearest Cop    : (waiting for active police vehicle)", kMuted, tx, y, 0.94f, font);
            y += lineH;
            bridge.DrawHudText(hud, L"Cop Controls   : --", kMuted, tx, y, 0.94f, font);
            y += lineH;
            std::swprintf(line, 240, L"Cop Substates  : -- | GC=%d/7 (%.0fs)",
                          dir.frontRespawnCount, dir.frontRespawnCooldownSec);
            bridge.DrawHudText(hud, line, kMuted, tx, y, 0.92f, font);
            y += lineH;
        }

        std::swprintf(line, 240, L"Tactics (R14)  : Swarm=%S | Box=%s | SlotEvict=%llu | Mistakes=%llu",
                      SwarmStageName(dir.swarmStage),
                      dir.boxActive ? L"ON" : L"OFF",
                      (unsigned long long)dir.slotEvictions,
                      (unsigned long long)dir.mistakeCount);
        bridge.DrawHudText(hud, line, (dir.swarmActive || dir.boxActive || dir.mistakeCount > 0) ? kAmber : kMuted, tx, y, 0.92f, font);
        y += lineH;

        std::swprintf(line, 240, L"Meters & R1    : Cool=%.0f%% Bust=%.0f%% (C12=%d) | DmgBlocked=%llu",
                      dir.cooldownProgress * 100.0f, dir.bustProgress * 100.0f, dir.closeCops12m,
                      (unsigned long long)dir.damageBlockedCount);
        bridge.DrawHudText(hud, line, kMuted, tx, y, 0.92f, font);
        y += lineH;

        std::swprintf(line, 240, L"Perf & Trace   : Dir=%u Drv=%u Hud=%u Tot=%uus%s | Log=%s(%llu)",
                      dir.lastDirectorUs, dir.lastDriverUs, dir.lastHudUs, dir.lastTotalUs,
                      dir.overBudgetThrottle ? L"!" : L"",
                      TraceLogger::Get().IsEnabled() ? L"ON" : L"OFF",
                      (unsigned long long)TraceLogger::Get().LinesWritten());
        bridge.DrawHudText(hud, line, dir.overBudgetThrottle ? kAmber : kMuted, tx, y, 0.91f, font);
        y += lineH;

        std::swprintf(line, 240, L"Hotkeys        : F7 Dbg | F8 Stress | F9 Card | F10 Mark | P=%u B=%u E=%u",
                      prof.pursuitsTotal, prof.bustsTotal, prof.evasionsTotal);
        bridge.DrawHudText(hud, line, kWhite, tx, y, 0.92f, font);
        cardBottomY = by + ch;
    }

    // Strippable Dev Stress Tester & Driving Debugger panels (compiled only when AI_DEV_STRESS_TESTER is defined)
#ifdef AI_DEV_STRESS_TESTER
    DevStressTester::Get().RenderCanvas(hud, cardBottomY, layout.cardWidth);
    DrivingDebugger::Get().RenderOverlay(hud, viewW, viewH);
#endif
}

#endif // AI_UNIT_TEST_BUILD

} // namespace ai
