# PoliceAI Mod — Session Handoff (`mt_plugin_aioverhaul`)

**Last Updated:** 2026-12-18
**Workspace:** `C:\mtmod\mt_plugin_aioverhaul`
**Deployed DLL:** `C:\Program Files (x86)\Steam\steamapps\common\Motor Town\MotorTown\Binaries\Win64\plugins\mt_plugin_aioverhaul.dll`
**Current Build State:** **V4** (last source edit `2026-12-16 12:29`, `260/260` unit tests passing, `0` release-strip leaks). All work since V4 deployment has been **strict read-only forensic auditing** — zero `.cpp`, `.h`, `.ini`, `.bat`, `.ps1`, or `.pak` files have been modified.

---

## 1. Key Reference Reports (Read These First)

| Document | Path | What It Contains |
|---|---|---|
| **Opus Findings (Primary V5 Synthesis)** | [opus_findings.md](file:///C:/mtmod/mt_plugin_aioverhaul/opus_findings.md) | Cross-session analysis of all 3 sessions (including newest `session_20261216_210012`), **the gearbox/comfort-RPM discovery**, "ghost-of-the-player" pace comparison, Motor Town vanilla AI vs. mod architecture diagram, 30+ weighed ideas (Tiers A–E), alternative architectures (**off-screen spline rider** & **precomputed per-node speed profile**), and Step 0–6 execution roadmap. |
| **V5 High-Speed & Codebase Audit** | [HIGH_SPEED_AND_CODEBASE_AUDIT_V5.md](file:///C:/mtmod/mt_plugin_aioverhaul/HIGH_SPEED_AND_CODEBASE_AUDIT_V5.md) | Deep telemetry tables for `session_20261216_123824` (flat-out high-speed up to `184.9 kph`), 7 proven high-speed catch-up root causes, 14-item codebase bug/overlap/anomaly table with exact file/line links, and Tier 1 + revised Tier 2 solutions. |
| **Independent Code Verification** | [claude_findings.md](file:///C:/mtmod/mt_plugin_aioverhaul/claude_findings.md) | Independent re-check of V5 claims, corrections (e.g., `ResetSlotPath` does not exist yet; `GC_RELOCATE` backwards yaw is intentional; `SlipAware` is `min()`-combined not stacked; Zydro pretune exclusion is intentional), dead-code candidates (~25 unused symbols in `src\`), and retune-risk warning. |
| **V4 Baseline Findings** | [OFFROAD_AND_CHASE_FINDINGS_V4.md](file:///C:/mtmod/mt_plugin_aioverhaul/OFFROAD_AND_CHASE_FINDINGS_V4.md) | V3 -> V4 baseline (`session_20261216_113058`) and V4 fixes (`UndersteerRunOff` `83 -> 3`, `StalledOrWedged` `69 -> 13`, `TELEPORT` `125 -> 8`). |

### Raw Telemetry & SDK Paths
- **Recorded Sessions:** `C:\mtmod\logs\sessions\`
  - `session_20261216_113058` (46 min, mixed)
  - `session_20261216_123824` (14 min, flat-out high-speed up to `184.9 kph`)
  - `session_20261216_210012` (40 min, newest V4 session, 2 busts)
- **Plugin Runtime Logs:** `C:\Program Files (x86)\Steam\steamapps\common\Motor Town\MotorTown\Binaries\Win64\plugins\logs\aioverhaul\`
- **DLL Trace Log:** `C:\mtmod\logs\police_ai_trace.log`
- **UE SDK Header Dump:** `C:\mtmod\tools\CXXHeaderDump\MotorTown.hpp`
- **Deployed Config:** `C:\Program Files (x86)\Steam\steamapps\common\Motor Town\MotorTown\Binaries\Win64\plugins\ai_overhaul.ini`

---

## 2. Summary of Verified Root Causes (Why Cops Lag at High Speed)

1. **Gearbox Lugging at Comfort RPM (`opus_findings.md` §2.1 — New #1 Finding):** At full throttle, every geared police car sits at **2,300–2,900 RPM** across 20–100 kph (`1.3–2.3 m/s²`), whereas single-speed electric `Zydro_Police_C` pulls **4.3–4.5 m/s²** flat to 80 kph. The mod only commands Reverse/Neutral/1st (`police_driver.cpp:1300-1366`) and never touches `FMHTransmissionProperty::AutoShiftComportRPM_Gasoline/Diesel` (`MotorTown.hpp:306`) or upshift/downshift scheduling via native `SetTransmissionGear` (`ue_bridge.cpp:1366`).
2. **`ApplyChassisPretuning` Is 100% Silently Dead (`ue_bridge.cpp:117`, `:2798`):** Looks up `"MTGameInstance"` instead of `"MotorTownGameInstance"` (`UMotorTownGameInstance` in `MotorTown.hpp:15815`). All police cars run stock ~100 HP engines and stock tires.
3. **LOD-Skipped `AddVehicleAccelForce` (`police_driver.cpp:2014-2028`):** Beyond `150 m`, early-return LOD frames call `WriteVehicleInputs` only, dropping rubberbanding, corner downforce, and offroad grip assist on 67–83% of ticks.
4. **`GC_RELOCATE` 0-kph Head-On Loop (`pursuit_director.cpp:2068-2075`):** Teleports cops `150 m` ahead facing backwards at `0 kph` without clearing `slot->path` (driver has no `ResetSlotPath` API yet). Combined with `OFFROAD_RECOV`, ~20% of all cop time is wasted going nowhere.
5. **Distant Engine Sleep (`ue_bridge.cpp:2404`):** `WakeDistantVehicle` never pulses `SetStarterOn(true)` when `rpm == 0` (`49.6%` `0 RPM` at `>280 m`, `84–96%` at `>400 m`).
6. **Overlapping Control Loops (`SteerOscillation: 2 -> 7 -> 9`):** Dual allied-cop avoidance (`QueryAheadAlliedCop` vs. `CollectOtherPoliceSamples`), 4–5 road-edge handlers (`ApplyRoadEdgeBarrierShield` runs *after* the steer rate limiter), and ~7 stacked speed caps (`ROAD_LIMIT` caps Heat 3–5 at `100.8 kph` on 50 kph roads; `maxPursuitSpeedCmS` caps trucks at `136–149 kph`).
7. **No High-Speed Slowdown Tools:** Busts require `< 12 kph`, Boxing only enters `< 20 kph`, and PIT fires on only `0.07–0.25%` of frames (Rhinos are excluded from PIT despite being the closest cop `56–83%` of the time).

---

## 3. Open Decisions Needed From User Before Coding V5

1. **Gearbox control:** Mod-owned peak-power shift schedule (using existing native `SetGear`) vs. minimal per-instance patch of `AutoShiftComportRPM_*`?
2. **Off-screen spline rider (`opus_findings.md` §6.1):** Is kinematic road-graph riding for far, out-of-view cops (`>150 m` & off-screen) acceptable to guarantee effortless catch-up?
3. **Bust & slowdown tools:** Keep busts "must stop" (`<12 kph`), or add active forcing tools (PIT for Rhinos, vanilla `AMTSpikePadBarrier` spike strips ahead, rolling box funnel at `20–120 kph`)?
4. **High-speed realism budget:** Acceptable Heat 4–5 top speeds (proposed: `200–240 kph` interceptors, `180 kph` Rhinos)?

---

## 4. Recommended Execution Order (When Ready to Exit Read-Only Mode)

> [!WARNING]
> **Retune Risk:** Land **Step 1 (gearbox + pretuning)** *before* loosening cornering caps. All V2–V4 caps (`aLatMaxMs2`, `gripMult`, downforce, rubberbanding) were tuned on stock, lugging cars. Re-measure one play session after Step 1.

1. **Step 0 (Instrumentation):** Log `cMTGameInstance` / pretune catalog status, per-frame gear/RPM/ratio, and all speed caps per tick.
2. **Step 1 (Drivetrain):** Fix `UMotorTownGameInstance` pretuning + implement gearbox shift fix + `SetStarterOn` wake pulse at `>240 m` + persist `AddVehicleAccelForce` across LOD frames.
3. **Step 2 (Stop Wasting Time):** Rolling forward `GC_RELOCATE` (`85–100%` player speed aligned with road tangent + new `Driver::OnTeleported` to clear path/timers), lift `ROAD_LIMIT` at Heat `>= 2`, raise `maxPursuitSpeedCmS` ceilings.
4. **Step 3 (Catch-Up Architecture — if approved):** Off-screen spline rider (`>150 m` out of frustum) + relevance-based LOD (closest 3 cops always full rate).
5. **Step 4 (Tactics & Busts):** PIT for Rhinos, Heat 4–5 interceptor pack composition, rolling box funnel (`20–120 kph`), optional spike strips / timed roadblocks.
6. **Step 5 (Consolidation & Cleanup):** Precomputed per-node speed profile (`opus_findings.md` §6.2), single unified road-edge CBF before rate limiter, single allied-cop avoidance pass, dead-code & `ai_overhaul.ini` cleanup.
