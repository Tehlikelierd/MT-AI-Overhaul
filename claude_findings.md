# claude_findings.md — Independent code audit of `mt_plugin_aioverhaul\src`

Read-only. No source/config touched. Method: re-verified the key claims of `HIGH_SPEED_AND_CODEBASE_AUDIT_V5.md` directly against the code and the `2026-12-16_12-38.log`, then scanned for dead code, overlaps and oddities. Items are tagged **VERIFIED** (I re-read the code/log myself), **CORRECTED** (V5 doc is wrong or imprecise) or **CANDIDATE** (needs a human check or a runtime test).

---

## A. Verdict on `HIGH_SPEED_AND_CODEBASE_AUDIT_V5.md`

| V5 claim | Status | Notes |
|---|---|---|
| Pretuning dead because `find_object("Class","MTGameInstance")` | **VERIFIED, very likely** | `ue_bridge.cpp:117` uses `"MTGameInstance"`. The SDK class is `UMotorTownGameInstance` (`MotorTown.hpp:15815`). Every other lookup in that block uses the SDK name minus the `U/A` prefix (`MTVehicle`, `MTEngineComponent`, `MTGameResource` ...), so the reflected name is almost certainly `MotorTownGameInstance`. Chain: `cMTGameInstance==0` → `ResolveField(...,"GameResource")` returns -1 (`:317`) → `EnsurePartCatalogScanned` returns at `:2798` → `ApplyChassisPretuning` returns false at `:3014`. The 12-38 log has no catalog/pretune line at all, which agrees. **Not 100% proven:** I did not run the game. A one-line runtime check (log `cMTGameInstance` after `ResolveCore`) settles it. |
| `AddVehicleAccelForce` skipped on LOD frames | **VERIFIED** | `police_driver.cpp:2014-2028`: beyond 150 m (`controlIntervalMs` 50, beyond 350 m 66) the tick returns after `WriteVehicleInputs`. Downforce (`:3520`) and rubberband (`:3545`) are both after that return, so both are applied only on full-control frames. |
| `GC_RELOCATE` never clears the path / needs `ResetSlotPath` | **CORRECTED** | `ResetSlotPath` does not exist anywhere in `src\`. The driver clears via `slot->path.Clear()` (e.g. `police_driver.cpp:1989`). The director (`pursuit_director.cpp:2045-2085`) does not touch the slot. A new driver entry point is needed, not a call to an existing one. |
| GC_RELOCATE faces backwards by mistake | **PARTLY CORRECTED** | `atan2(-sn.dy,-sn.dx)` (`:2068`, also `:1487`) is deliberate: the unit is put 150 m ahead facing the oncoming direction (a head-on blocker). It is a design choice that fails at speed, not a typo. It is only wrong if the node's `dx,dy` already points against traffic. The teleport zeroes velocity, so it is a 0 kph blocker. |
| `ComputeSlipAwareSpeedLimitCmS` "called twice per tick" | **CORRECTED** | Calls at `:2675`, `:3135`, `:3223` are in different mode branches (road, direct, trail). `:3402` is the shared final pass. So the cap is applied twice in a tick (once with `prevSteer`, once with final `steer`), but through `min()`, not stacked. The extra cost is a second, stricter steer-dependent cut, not double counting. |
| Max speed ceilings | **VERIFIED** | `police_driver.cpp:125-159`: Muhan 4050 (145.8 kph), Duro 4150 (149.4), Nuke 3800 (136.8), Gunthoo 3900, interceptor/Zydro 5800 (208.8), default 4650 (167.4). |
| `CHASSIS_SPEC` all `OptSlip=20 LimLatG=0 COM=0` | **VERIFIED** | Log lines 29-34 and again at 12:38:42. Every class identical, so those fields are not class data. `Lift` and `ARB0` do differ per class, so the struct is being read; only some fields are wrong/zero. |
| Zydro excluded from V8/turbo | **VERIFIED, but intentional** | `ue_bridge.cpp:3055,3158,3159,3218,3222` mark Zydro as "already landed" (`engLanded = isZydro || ...`). Likely because Zydro is already a high-power car. V5 §11 should not call it a bug without checking Zydro's stock engine. Its real problem in the data (`FT_RPM=686`) is stall/distance (see §B.4). |
| Roadmap success targets | **UNVALIDATED** | Targets like "median 156 m → <65 m" are guesses; fixing pretuning alone may change things a lot (see §B.1). Fix and measure one thing at a time. |

---

## B. New / additional findings

### B.1 Pretuning, when fixed, will change every other number (risk)
Once `ApplyChassisPretuning` works, all cops gain V8 + turbo + KM2 tires + springs/dampers + LSD (Muhan/Duro). Everything tuned in V2-V4 (`aLatMaxMs2` 5.6-8.1, `aBrakeMaxMs2`, `kp`, rubberband limits, `maxPursuitSpeedCmS`, `ComputeEffectiveGripMultiplier` 1.25/1.10, downforce -420) was tuned **on stock cars**. Real grip and power will rise, so:
- the grip multipliers (`ComputeEffectiveGripMultiplier`) and the pretuned tires double count (the code boosts grip virtually *and* physically);
- `UpdateTireGripAwareness` learns `perceivedMaxLatMs2` from observed behaviour, so it will self-correct upward but with a lag;
- UndersteerRunOff (83 → 3 in V4) may regress at speed with more power and the same conservative-but-wrong brake model.
Recommendation: land pretuning alone, play one session, then touch the caps.

### B.2 Rubberband gate is stacked with other limiters (design smell)
`police_driver.cpp:3526-3530` requires: on road, not CBF-active, `curv<=0.006`, `|steer|<=0.24`, `|lat|<180`, **`lOut.throttle>0.70`**, `brake<=0.01`, `fwdSpeed>400`, `speed<capMaxSpd`.
- The `throttle>0.70` condition means the boost only turns on when the speed controller is *already* near full throttle. Any cap (LOOKAHEAD/SLIP/ROAD_LIMIT, which together dominate the high-speed bands) holds throttle below that, so the boost is off exactly when the cop is far and capped. This matches V5's 21.6% active.
- The boost also has no relation to `targetSpeedCmS`; it pushes toward `capMaxSpd` even if a limiter wants the cop slower (it is gated only by the throttle proxy). That is a latent safety issue once throttle gating is loosened. Gate on `speed < targetSpeedCmS` instead of `throttle`.
- Boost at 3.4 m/s² max is small compared with a car limited to ~1 m/s² on a 100 HP engine; it was never going to close 100+ m at 150 kph on its own.

### B.3 Overlaps and double handling (confirmed in code)
1. **Allied cop avoidance twice**: `QueryAheadAlliedCop` (`:3256`, overtake lateral bias, safeOv clamp `:3271`) and `CollectOtherPoliceSamples` (`:2160`, joins `combinedTraffic` → `trafficAvoid.lateralBiasCm` `:3288/3300`, plus `mustBrake` speed cap `:3409-3412`). Both act on the same cop ahead, one by lateral shift and one by brake+shift. Merge or make them mutually exclusive.
2. **Road-edge handling in 4+ places**: `ClampLateralOffsetToCorridor` (used ~12 times, `:215/:223` two overloads), `clampAimPointToRoadDeck` lambda (used at `:2808, :2886, :3077`), `ComputeRoadEdgeFearBias` (`:239`, applied `:3312`), `ApplyRoadEdgeBarrierShield` (`:257`, applied `:3386`, after the steering rate limiter). The shield can change steer discontinuously after rate limiting. This fits the `SteerOscillation` 2 → 7 rise.
3. **Speed caps stack with `min()` across ~6 sources**: ROAD_LIMIT (`1.85x`, 100.8 kph floor, `:2680`), lookahead brake (`:858`), junction cap, slip-aware (`:477`), longitudinal `curvCapCmS` (`:1369-1376`, `:1466`), traffic `maxSafeSpeed` (`:3409`), edge-fear speed scale. The telemetry "limiter" label only names the lowest, so tuning one cap often just exposes the next. Add a per-tick `all caps` debug dump before tuning.
4. **`ComputeSlipAwareSpeedLimitCmS` is fed `prevSteer` in one place and `steer` in another** (see §A). Pick one.
5. **Two `ClampLateralOffsetToCorridor` overloads** (`:215`, `:223`) with different semantics (corridor bounds vs `roadClearanceCm`). Easy to call the wrong one; the second looks like legacy.

### B.4 Behaviour/logic that does not make sense
- **Far-cop fallback is slow by construction**: beyond 350 m the unit runs control at 15 Hz and whiskers at 4 Hz, and `0 RPM` is 49.6% of frames (V5). A cop that is already beyond 280 m has the least chance to catch up and gets the least simulation attention. LOD should save CPU on cops that are *irrelevant*, not on the cops that need to catch up. Consider LOD by relevance (closest 2-3 cops always full rate).
- **`WakeDistantVehicle` is called at `:1902` and `:1988`** and in `GC_RELOCATE`; it never touches the starter. `SetStarterOn` exists (`ue_bridge.cpp:450, 1376`) but is only used elsewhere. Verify whether it is called for stalled far cops at all (**CANDIDATE**).
- **`GC_RELOCATE` budget**: the log says `count=%d/7` and a cooldown; the relocation puts a 0 kph car 150 m ahead (`u.distCm=15000`). At high player speed this guarantees a fly-by and a U-turn, i.e. it *creates* the mode (`UTURN_REV`) the debugger then reports as a mistake. Relocating with matching velocity along the road tangent is the obvious fix; the code already has `PredictAheadNode`.
- **Teleport double ground trace**: caller does `LineTraceGroundInfo` (`:2061`) and `TeleportVehicleToRoad` traces again (V5 #13). Minor.
- **Hardcoded paths**: `plugin_main.cpp:149-151` uses `C:\mtmod\logs\police_ai_trace.log` and creates `C:\mtmod` on the player's machine. Fine for a dev build; wrong for release. Same family: `DrivingDebugger` session output.
- **Config drift**: deployed `ai_overhaul.ini` has `EnableR2Ambush=1` (no reader exists in `plugin_main.cpp` — ambush was removed), `MaxPoliceHeat1..4 = 3/4/5/6`, while code defaults are `4/5/7/9` and `PursuitTrafficScale=0.75` vs default 0.55. Whatever the user plays with is the ini, not the code defaults, so some "default" analysis in docs is off.
- **`bustSeconds` appears at `pursuit_director.cpp:558/560/2211`**; confirm one source of truth (BoxingCoordinator vs. bust accumulation).

### B.5 Dead or test-only code candidates
Names whose only references are the declaration and definition (no caller in `src\`; tests directory not scanned, so some may be test-only):
- `UEBridge`: `ClearParkingBrake`, `GetHUDFont`, `SpawnBlackMuhanRhino`, `SetApplyingPretune` (**1 ref, declaration only / never called**), `IsApplyingPretune`.
- `PolicePursuitDriver`: `SmoothPolyline1Pass`.
- `PursuitDirector`: `ActiveRhinoCount`, `EvaluateWorldAuthority`.
- `RoadGraph`: `ComputeOffroadMergePoint`, `ComputePathSegmentCurvature`, `CrossroadNodes`, `GetRoadMeta`, `PickPatrolNextNode`, `ReverseEdges`, `SourceNavActor`.
- `SuspectLearner`: `EffAvgSpeedKph`, `EffOffroad`, `EffOncoming`, `HotspotCount`, `TrailCount` (and trail/hotspot work runs even with `EnableBreadcrumbs=0`).
- `BoxingCoordInput::playerDeepOffroad` (`pursuit_director.h:102`) per V5; not re-verified by me.
- `ComputeRoadCorridorBounds` and `PickPatrolNextNode`-style patrol code: only meaningful when patrol is active; if civilian/patrol handling is vanilla, large parts are unreachable.
Action: delete after confirming with a build (`/Wl,--gc-sections`/linker map) or a test run; keep test hooks (`*ForTest`).

### B.6 Smaller anomalies
- `TraceLogger`: ring buffer, `FlushLoop` sleeps 500 ms; `Stop()` waits 2 s. If the game crashes the last 500 ms is lost. Acceptable.
- `TraceLogger::Logf` timestamp is `GetTickCount64() % 1e8` ms; wraps every ~27.7 h; fine.
- `Logf` silently drops lines when the ring is full (`DroppedCount`) — the session summary shows `Dropped`; check it in the 12-38 session (not in the summary I read).
- `plugin_main.cpp` worker polls hotkeys with `GetAsyncKeyState` every 50 ms on a thread; fine, but `PollInput` of debugger/stress tester is `#ifdef AI_DEV_STRESS_TESTER` — a **release build compiles all debugger code out**, so any user-facing "mistake counter" or visualiser depends on the dev define. Confirm that is intended for the version the user plays.
- `DirectorConfig.maxPoliceByHeat` has 6 entries, ini gives Patrol + Heat1..5; ensure heat index maps 1:1 (`pursuit_director.cpp:829,1159`).
- `CHASSIS_SPEC` is printed twice (12:38:33 and 12:38:42) with identical values — either the world was reloaded or the dump is not deduplicated.
- `m_pretunedVehicles` fixed-size array with `m_pretunedVehicles[0]` overwrite when full (`ue_bridge.cpp:3031`): when full, slot 0 is replaced without checking whether it is still alive. If pretuning starts working and >kMax cops exist, slot 0 will repeatedly be retuned. Raise or evict the oldest.

---

## C. Suggested order of work (nothing executed)

1. **Instrument first (no behaviour change):** log `cMTGameInstance`, `gi_GameResource`, `gr_VehicleParts`, `scanned`; log per-cop the final cap source and every cap value; log `Dropped`.
2. Fix `MTGameInstance` → `MotorTownGameInstance`, play a session, re-measure acceleration (50-130 kph) before changing anything else.
3. Persist accel/downforce across LOD-skipped ticks (apply the held force each tick) and make LOD relevance-based.
4. Rework `GC_RELOCATE` (rolling velocity along road tangent, new driver entry that clears the path and replan timers).
5. Remove duplicate overlapping controllers (allied avoidance, edge handling), then retune caps with the full-cap dump.
6. Clean dead code and ini drift last.

<!-- GOAL_COMPLETE -->
