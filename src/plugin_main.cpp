#include "../include/mt_plugin.hpp"
#include "ue_bridge.h"
#include "road_graph.h"
#include "police_driver.h"
#include "pursuit_director.h"
#include "suspect_learner.h"
#include "driving_hook.h"
#include "canvas_hud.h"
#ifdef AI_DEV_STRESS_TESTER
#include "dev_stress_tester.h"
#include "driving_debugger.h"
#endif
#include "trace_logger.h"
#include <windows.h>
#include <atomic>
#include <string>

namespace {

static constexpr const wchar_t* kIniFile = L"ai_overhaul.ini";

struct PluginConfig {
    bool debugHUD = true;
    bool traceLogging = true;
    bool rotateTraceLogs = true;
    bool enableCivilianAI = false;
    bool enableBrakeCheck = true;
    bool rubberbanding = true;
    bool dynamicTrafficScaling = true;
    int maxPolicePatrol = 2;
    int maxPoliceHeat1 = 4;
    int maxPoliceHeat2 = 5;
    int maxPoliceHeat3 = 7;
    int maxPoliceHeat4 = 9;
    int maxPoliceHeat5 = 10;
    double baseTrafficDensity = 1.0;
    double pursuitTrafficScale = 0.55;
    int trafficTickPerFrame = 20;
    bool asyncSweep = true;
    bool multithreadTire = true;
    double bustSeconds = 4.5;
    double aggressionScale = 1.0;
    double pavedGripBoostPct = 0;
    double waterPursuitDurationSec = 20.0;
    int maxWaterHunters = 2;

    bool enableR1DamageImmunity = true;
    bool enableR8OncomingBlock = true;
    bool enableR13Pretune = true;
    bool enableR13DuroDiffLock = true;
    bool enableR14Swarm = true;
    bool enableR14Box = true;
    bool enableR14UTurn = true;
    bool enableBreadcrumbs = false;
};

static PluginConfig LoadConfig() {
    PluginConfig cfg{};
    cfg.debugHUD              = mt::iniInt(kIniFile, L"General",     L"DebugHUD",              1) != 0;
    cfg.traceLogging          = mt::iniInt(kIniFile, L"General",     L"TraceLogging",          1) != 0;
    cfg.rotateTraceLogs       = mt::iniInt(kIniFile, L"General",     L"RotateTraceLogs",       1) != 0;
    cfg.enableCivilianAI      = mt::iniInt(kIniFile, L"General",     L"EnableCivilianAI",      0) != 0;
    cfg.enableBrakeCheck      = mt::iniInt(kIniFile, L"Pursuit",     L"EnableBrakeCheck",      1) != 0;
    cfg.rubberbanding         = mt::iniInt(kIniFile, L"Pursuit",     L"Rubberbanding",         1) != 0;
    cfg.bustSeconds           = mt::iniNum(kIniFile, L"Pursuit",     L"BustSeconds",           4.5);
    cfg.aggressionScale       = mt::iniNum(kIniFile, L"Pursuit",     L"AggressionScale",       1.0);
    cfg.pavedGripBoostPct     = mt::iniInt(kIniFile, L"Pursuit",     L"PavedGripBoostPct",     0);
    cfg.maxPolicePatrol       = mt::iniInt(kIniFile, L"Budget",      L"MaxPolicePatrol",       2);
    cfg.maxPoliceHeat1        = mt::iniInt(kIniFile, L"Budget",      L"MaxPoliceHeat1",        4);
    cfg.maxPoliceHeat2        = mt::iniInt(kIniFile, L"Budget",      L"MaxPoliceHeat2",        5);
    cfg.maxPoliceHeat3        = mt::iniInt(kIniFile, L"Budget",      L"MaxPoliceHeat3",        7);
    cfg.maxPoliceHeat4        = mt::iniInt(kIniFile, L"Budget",      L"MaxPoliceHeat4",        9);
    cfg.maxPoliceHeat5        = mt::iniInt(kIniFile, L"Budget",      L"MaxPoliceHeat5",        10);
    cfg.dynamicTrafficScaling = mt::iniInt(kIniFile, L"Performance", L"DynamicTrafficScaling", 1) != 0;
    cfg.baseTrafficDensity    = mt::iniNum(kIniFile, L"Performance", L"BaseTrafficDensity",    1.0);
    cfg.pursuitTrafficScale   = mt::iniNum(kIniFile, L"Performance", L"PursuitTrafficScale",   0.55);
    cfg.trafficTickPerFrame   = mt::iniInt(kIniFile, L"Performance", L"TrafficTickPerFrame",   20);
    cfg.asyncSweep            = mt::iniInt(kIniFile, L"Performance", L"AsyncSweep",            1) != 0;
    cfg.multithreadTire       = mt::iniInt(kIniFile, L"Performance", L"MultithreadTire",       1) != 0;

    cfg.enableR1DamageImmunity = mt::iniInt(kIniFile, L"Features",   L"EnableR1DamageImmunity", 1) != 0;
    cfg.enableR8OncomingBlock  = mt::iniInt(kIniFile, L"Features",   L"EnableR8OncomingBlock",  1) != 0;
    cfg.enableR13Pretune       = mt::iniInt(kIniFile, L"Features",   L"EnableR13Pretune",       1) != 0;
    cfg.enableR13DuroDiffLock  = mt::iniInt(kIniFile, L"Features",   L"EnableR13DuroDiffLock",  1) != 0;
    cfg.enableR14Swarm         = mt::iniInt(kIniFile, L"Features",   L"EnableR14Swarm",         1) != 0;
    cfg.enableR14Box           = mt::iniInt(kIniFile, L"Features",   L"EnableR14Box",           1) != 0;
    cfg.enableR14UTurn         = mt::iniInt(kIniFile, L"Features",   L"EnableR14UTurn",         1) != 0;
    cfg.enableBreadcrumbs      = mt::iniInt(kIniFile, L"Features",   L"EnableBreadcrumbs",      0) != 0;
    cfg.waterPursuitDurationSec = mt::iniNum(kIniFile, L"Pursuit",   L"WaterPursuitDurationSec", 20.0);
    cfg.maxWaterHunters        = mt::iniInt(kIniFile, L"Pursuit",    L"MaxWaterHunters",        2);
    return cfg;
}

static bool IsGameWindowFocused() {
    HWND fg = GetForegroundWindow();
    if (!fg) return false;
    DWORD pid = 0;
    GetWindowThreadProcessId(fg, &pid);
    return pid == GetCurrentProcessId();
}

static DWORD WINAPI WorkerThreadProc(LPVOID /*param*/) {
    MT_LOG("mt_plugin_aioverhaul v1 (Comprehensive Police AI) worker starting...");

    PluginConfig cfg = LoadConfig();
    MT_LOG("Config loaded: DebugHUD=%d TraceLogging=%d BrakeCheck=%d Rubberband=%d DynTraffic=%d",
           (int)cfg.debugHUD, (int)cfg.traceLogging, (int)cfg.enableBrakeCheck,
           (int)cfg.rubberbanding, (int)cfg.dynamicTrafficScaling);

    // Wire .ini config and atomic JSON suspect profile path into PursuitDirector
    ai::DirectorConfig dcfg{};
    dcfg.enableBrakeCheck = cfg.enableBrakeCheck;
    dcfg.rubberbanding = cfg.rubberbanding;
    dcfg.dynamicTrafficScaling = cfg.dynamicTrafficScaling;
    dcfg.bustSeconds = (float)cfg.bustSeconds;
    dcfg.aggressionScale = (float)cfg.aggressionScale;
    dcfg.pavedGripBoostPct = (int)cfg.pavedGripBoostPct;
    dcfg.maxPoliceByHeat[0] = cfg.maxPolicePatrol;
    dcfg.maxPoliceByHeat[1] = cfg.maxPoliceHeat1;
    dcfg.maxPoliceByHeat[2] = cfg.maxPoliceHeat2;
    dcfg.maxPoliceByHeat[3] = cfg.maxPoliceHeat3;
    dcfg.maxPoliceByHeat[4] = cfg.maxPoliceHeat4;
    dcfg.maxPoliceByHeat[5] = cfg.maxPoliceHeat5;
    dcfg.baseTrafficDensity = (float)cfg.baseTrafficDensity;
    dcfg.pursuitTrafficScale = (float)cfg.pursuitTrafficScale;
    dcfg.trafficTickPerFrame = cfg.trafficTickPerFrame;
    dcfg.asyncSweep = cfg.asyncSweep;
    dcfg.multithreadTire = cfg.multithreadTire;
    dcfg.enableR1DamageImmunity = cfg.enableR1DamageImmunity;
    dcfg.enableR8OncomingBlock = cfg.enableR8OncomingBlock;
    dcfg.enableR13Pretune = cfg.enableR13Pretune;
    dcfg.enableR13DuroDiffLock = cfg.enableR13DuroDiffLock;
    dcfg.enableR14Swarm = cfg.enableR14Swarm;
    dcfg.enableR14Box = cfg.enableR14Box;
    dcfg.enableR14UTurn = cfg.enableR14UTurn;
    dcfg.enableBreadcrumbs = cfg.enableBreadcrumbs;
    dcfg.waterPursuitDurationSec = (float)cfg.waterPursuitDurationSec;
    dcfg.maxWaterHunters = cfg.maxWaterHunters;

    ai::UEBridge::Get().SetDamageImmunityEnabled(cfg.enableR1DamageImmunity);
    ai::UEBridge::Get().SetPretuneEnabled(cfg.enableR13Pretune);

    auto& director = ai::PursuitDirector::Get();
    director.Configure(dcfg);
    director.SetProfilePath(mt::gameDir() + L"plugins\\ai_overhaul_profile.json");
    director.LoadProfileNow();

    // Ensure logs directory exists and start async trace logger
    CreateDirectoryA("C:\\mtmod", nullptr);
    CreateDirectoryA("C:\\mtmod\\logs", nullptr);
    ai::TraceLogger::Get().Start("C:\\mtmod\\logs\\police_ai_trace.log", cfg.traceLogging, cfg.rotateTraceLogs);
    ai::TraceLogger::Get().Logf("PLUGIN_INIT v1_comprehensive DebugHUD=%d BrakeCheck=%d Rotate=%d",
                                (int)cfg.debugHUD, (int)cfg.enableBrakeCheck, (int)cfg.rotateTraceLogs);
#ifdef AI_DEV_STRESS_TESTER
    ai::DrivingDebugger::Get().StartSession();
#endif

    // Wait for mt-plugin-loader engine discovery while watching api->stopping()
    while (!mt::api->wait_engine(500)) {
        if (mt::api->stopping()) {
            MT_LOG("Worker exiting early: engine stopping before ready");
#ifdef AI_DEV_STRESS_TESTER
            ai::DrivingDebugger::Get().StopSession();
#endif
            ai::TraceLogger::Get().Stop();
            return 0;
        }
    }

    MT_LOG("Engine ready (module_base=%p, objects=%d)",
           (void*)mt::api->module_base(), mt::api->num_objects());

    // Resolve UE classes & UPROPERTY offsets dynamically
    if (!ai::UEBridge::Get().ResolveCore()) {
        MT_LOG("WARNING: UEBridge::ResolveCore incomplete — retrying once after 2s...");
        Sleep(2000);
        if (!mt::api->stopping()) ai::UEBridge::Get().ResolveCore();
    }
    ai::UEBridge::Get().ResolveHUD();

    // Install verified 1/1 x64 detour on UMotorTownDrivingAI::Tick
    bool hookOk = ai::DrivingHook::Get().Install(cfg.enableCivilianAI);
    MT_LOG("DrivingHook install result: %s", hookOk ? "SUCCESS" : "FAILED (graceful no-op)");

    // Install native AHUD::DrawHUD detour for ReShade-safe UCanvas rendering
    bool hudOk = ai::CanvasHUD::Get().Install(cfg.debugHUD);
    MT_LOG("CanvasHUD install result: %s", hudOk ? "SUCCESS" : "FAILED (graceful no-op)");

    bool prevF9 = false;
    bool prevF10 = false;

    while (!mt::api->stopping()) {
        // Poll hotkeys only while Motor Town is the active foreground window
        bool focused = IsGameWindowFocused();
#ifdef AI_DEV_STRESS_TESTER
        ai::DevStressTester::Get().PollInput(focused);
        ai::DrivingDebugger::Get().PollInput(focused);
#endif
        if (focused) {
            bool downF9 = (GetAsyncKeyState(VK_F9) & 0x8000) != 0;
            bool downF10 = (GetAsyncKeyState(VK_F10) & 0x8000) != 0;

            if (downF9 && !prevF9) {
                ai::CanvasHUD::Get().ToggleDebugCard();
                MT_LOG("Hotkey F9: DebugCard=%d", (int)ai::CanvasHUD::Get().IsDebugCardVisible());
            }
            if (downF10 && !prevF10) {
                ai::TraceLogger::Get().StampMarker("USER MARKER (F10)");
#ifdef AI_DEV_STRESS_TESTER
                ai::DrivingDebugger::Get().TriggerF10Marker();
#endif
                MT_LOG("Hotkey F10: stamped trace log marker");
            }

            prevF9 = downF9;
            prevF10 = downF10;
        } else {
            prevF9 = false;
            prevF10 = false;
        }

        Sleep(50);
    }

    // Clean teardown when engine shuts down: quiesce game-thread hooks first before reading/saving state
    ai::CanvasHUD::Get().Uninstall();
    ai::DrivingHook::Get().Uninstall();

    auto st = ai::DrivingHook::Get().SnapshotStats();
    MT_LOG("Engine stopping — shutting down cleanly (PolTicks=%llu CivTicks=%llu AutoTicks=%llu HUDFrames=%llu)",
           (unsigned long long)st.policeTicks,
           (unsigned long long)st.civilianTicks,
           (unsigned long long)st.autopilotTicks,
           (unsigned long long)ai::CanvasHUD::Get().FramesDrawn());

    ai::TraceLogger::Get().Logf("PLUGIN_SHUTDOWN PolTicks=%llu CivTicks=%llu AutoTicks=%llu HUDFrames=%llu",
                                (unsigned long long)st.policeTicks,
                                (unsigned long long)st.civilianTicks,
                                (unsigned long long)st.autopilotTicks,
                                (unsigned long long)ai::CanvasHUD::Get().FramesDrawn());

    auto dirSnap = ai::PursuitDirector::Get().Snapshot();
    auto& drv = ai::PolicePursuitDriver::Get();
    ai::SessionSummaryStats sumStats{};
    sumStats.polTicks    = st.policeTicks;
    sumStats.dmgBlocked  = dirSnap.damageBlockedCount;
#ifdef AI_DEV_STRESS_TESTER
    sumStats.mistakes    = dirSnap.mistakeCount;
#else
    sumStats.mistakes    = 0;
#endif
    sumStats.slotEvict   = drv.SlotEvictionCount();
    sumStats.ramContacts = drv.RamContactCount();
    sumStats.brakeFights = drv.BrakeFightCount();
    sumStats.stalls      = drv.StallCount();
    sumStats.shiftLoops  = drv.ShiftLoopCount();
    sumStats.dropped     = ai::TraceLogger::Get().DroppedCount();
    std::string summaryLine = ai::FormatSessionSummary(sumStats);
    if (!summaryLine.empty()) {
        ai::TraceLogger::Get().Logf("%s", summaryLine.c_str());
    }
#ifdef AI_DEV_STRESS_TESTER
    {
        char dbgSum[256];
        std::snprintf(dbgSum, sizeof(dbgSum),
                      "PolTicks=%llu DmgBlocked=%llu Mistakes=%llu SlotEvict=%llu RamContacts=%llu BrakeFights=%llu Stalls=%llu ShiftLoops=%llu",
                      (unsigned long long)st.policeTicks,
                      (unsigned long long)dirSnap.damageBlockedCount,
                      (unsigned long long)dirSnap.mistakeCount,
                      (unsigned long long)dirSnap.slotEvictions,
                      (unsigned long long)sumStats.ramContacts,
                      (unsigned long long)sumStats.brakeFights,
                      (unsigned long long)sumStats.stalls,
                      (unsigned long long)sumStats.shiftLoops);
        ai::DrivingDebugger::Get().LogEvent("SESSION_SUMMARY", dbgSum);
    }
#endif

    ai::PursuitDirector::Get().SaveProfileNow();
#ifdef AI_DEV_STRESS_TESTER
    ai::DrivingDebugger::Get().StopSession();
#endif
    ai::TraceLogger::Get().Stop();
    return 0;
}

} // namespace

extern "C" __declspec(dllexport) int PluginInit(const MtApi* api) {
    if (!mt::attach(api)) return 1;
    if (mt::iniDisabled(kIniFile)) {
        MT_LOG("mt_plugin_aioverhaul disabled via [General] Disabled=1");
        return 0;
    }
    HANDLE h = CreateThread(nullptr, 0, &WorkerThreadProc, nullptr, 0, nullptr);
    if (!h) return 2;
    CloseHandle(h);
    return 0;
}
