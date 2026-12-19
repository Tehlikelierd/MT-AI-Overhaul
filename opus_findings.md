# opus_findings.md — PoliceAI chase forensics, code audit and redesign proposals

**Mode:** read-only. No `.cpp/.h/.ini/.bat/.ps1/.pak` file was changed. The only files written are this one (and a mirror in the conversation's artifact folder).
**Data used:** all three recorded sessions in `C:\mtmod\logs\sessions` (`113058` 46 min, `123824` 14 min high speed, `210012` 40 min, newest), the runtime logs in `plugins\logs\aioverhaul\`, `police_ai_trace.log`, the full `src\` tree, the UE header dump `C:\mtmod\tools\CXXHeaderDump\MotorTown.hpp`, and `HIGH_SPEED_AND_CODEBASE_AUDIT_V5.md` / `claude_findings.md`.
**Build state:** the source was last modified at 12:29 on 16 Dec, so all three sessions (apart from part of `113058`) ran the same V4 build. Session `210012` was played on that build.

Each claim is tagged with a confidence level:
- **[FACT]**: measured from the logs or read directly in the code.
- **[STRONG]**: several independent signals agree.
- **[HYPOTHESIS]**: plausible, but needs one runtime check.

---

## 0. TL;DR — the five things that would make the chase feel effortless

1. **[STRONG] The cops are slow because of their drivetrain, not their driving logic.** On the exact stretch of road where the player was driving 60–120 kph, the cop *asked* for roughly the player's speed: requested 74 against player 72, and 100 against 101. It actually ran 20–35 kph slower. At full throttle, every geared police car sits at **2,300–2,900 RPM** at every speed (20–100 kph). The gearbox shifts up far too early, so the engine lugs. The only car that is not affected, the single-speed `Zydro_Police_C`, accelerates **4.3–4.5 m/s²** flat up to 80 kph. The geared cars do 1.3–2.3 m/s² at 60–80 kph. This is the main cause and it has never been addressed. (§2.1)
2. **[STRONG] Pretuning has never run** (`"MTGameInstance"` against the real class name `UMotorTownGameInstance`). All cops are on stock engines and tires. Fixing items 1 and 2 together is probably worth roughly 2× the acceleration with no AI change at all. (§2.2)
3. **[FACT] About 20% of all cop time is wasted** in `UTURN_REV` (≈7–10 kph) and `OFFROAD_RECOV` (≈15–20 kph). That share is the same in all three sessions (19%, 19%, 20%). A large part of it is self-inflicted by `GC_RELOCATE`, which drops a cop at 0 kph facing the player. (§2.4)
4. **[FACT] Busts only ever happen when you are nearly stopped.** The bust meter needs the player below 12 kph, and the average player speed while it was filling was 1.9–6.5 kph. The PIT manoeuvre fires on **0.2–0.3% of frames**, so in practice nothing ever *forces* you to slow down. The pursuit is a "follow until the player makes a mistake" game. Effortless busts need tools that slow the player: rolling box, PIT that actually fires, spike strips (the game already has `AMTSpikePadBarrier`), and timed roadblocks. (§2.5, §5)
5. **[PROPOSAL] Two architectural shortcuts instead of more patching:**
   - an **off-screen "spline rider"**: cops that are far away and not visible ride the road graph kinematically at a planned speed (NFS/GTA-style, cheap, solves catch-up completely);
   - a **precomputed per-node speed profile**: a forward/backward velocity pass on the 51,739-node graph, built once at load, which replaces the three overlapping curvature caps. (§6)

---

## 1. What was measured — session overview

| Session | Pursuit episodes | Outcome | Player avg / p90 / max (kph) | Median closest cop | Closest <30 m |
|---|---|---|---|---|---|
| `113058` (46 min) | 828 s / 280 s / 1580 s | BUST, BUST, session end | 47 / 83 / 127 · 50 / 84 / 168 · 58 / 102 / 181 | 33 m · 19 m · 54 m | 46% · 60% · 32% |
| `123824` (14 min, flat-out) | 679 s / 90 s / 134 s | meter 1.00, 1.00, 0.38 | 96 / 146 / 185 · 78 / 151 / 162 · 46 / 100 / 137 | 124 m · 43 m · 25 m | 13% · 30% · 57% |
| `210012` (newest) | 298 s / 408 s / 66 s | **BUST ($3,750)**, **BUST ($3,750)**, ongoing | 45 / 91 / 121 · 38 / 83 / 135 · 47 / 69 / 80 | 22 m · 23 m · 41 m | 62% · 56% · 41% |

**Closest cop by player speed** ([FACT], typical across sessions):

| Player speed | Median closest cop | Bust meter rising |
|---|---|---|
| 0–20 kph | 14–16 m | 24–36% of the time |
| 20–40 kph | 15–17 m | 1–6% |
| 40–70 kph | 25–33 m | 0% |
| 70–100 kph | 39–96 m | 0% |
| 100–140 kph | 40–166 m | 0% |
| 140+ kph | 149–309 m | 0% |

**Takeaway:** under ~40 kph the AI is already very good. It sits on your bumper and busts you once you stop. Above 70 kph distance grows almost linearly with speed. That is the signature of an acceleration and top-speed deficit, not a pathing one.

---

## 2. Deep findings — why they cannot hang on

### 2.1 [STRONG] The gearbox shifts at "comfort" RPM, so engines lug at full throttle

Full-throttle frames only (throttle ≥ 0.95, no brake, |steer| < 0.12, on road, within 150 m):

| Car (session `113058`) | 20 kph | 40 kph | 60 kph | 80 kph | 100+ kph | Full-throttle RPM (median) |
|---|---|---|---|---|---|---|
| `Muhan_Police_C` | 3.3 m/s² | 2.0 | 1.8 | 1.3 | **2.0–2.2 (gear 2, 4,360–5,190 RPM)** | 2,370–2,880 |
| `Duro_C` | 2.3 | 1.7 | 1.1 | 0.75 | 0.09 | 2,330–2,670 |
| `Police_C` | 2.7 | 1.9 | 1.6 | 1.3 | 2.2 (gear 2/3, 4,546 RPM) | 2,320–2,880 |
| `Elisa_Police_C` | 2.4 | 1.5 | 1.5 | 1.2 | — | 2,260–2,740 |
| `Elisa2_Police_C` (113058) | 3.5 | 2.7 | 2.5 | — | — | **4,200–5,400** |
| `Elisa2_Police_C` (210012) | 2.3 | 1.5 | — | — | — | **2,100–2,400** |
| `Zydro_Police_C` (single-speed EV) | 4.4 | 4.3 | 4.4 | 4.2 | 3.2–3.9 | rises with speed up to 9,600 |

Three independent proofs that it is gearing, not just low power:
- **Same car, two gears.** Muhan at 80 kph in its normal gear (≈2,800 RPM) gives 1.3 m/s². At 100–120 kph while held in a *lower* gear at 4,400–5,200 RPM it gives 2.0–2.2 m/s², more than at a lower speed.
- **Same car, two sessions.** Elisa2 at 4,800–5,400 RPM accelerates 50–70% harder than Elisa2 at 2,100–2,400 RPM.
- **No gearbox.** Zydro accelerates at a nearly flat 4.4 m/s².

**Mechanism.** Motor Town's `FMHTransmissionProperty` (`MotorTown.hpp:306`) has `AutoShiftComportRPM_Gasoline` (+0x20) and `AutoShiftComportRPM_Diesel` (+0x24), i.e. "comfort" shift RPM for the automatic gearbox. The mod never touches them: `trans_Prop` is resolved at `ue_bridge.cpp:286` but only used to count reverse gears. The mod also only commands gears for reverse, neutral and first (`ComputeLongitudinalControl`, `police_driver.cpp:1300-1366`). From second gear up, the vanilla automatic chooses, and it shifts at comfort RPM. [HYPOTHESIS for the exact field semantics; the 2,300–2,900 RPM full-throttle signature is FACT.]

**Fix options (best first):**
1. **Mod-owned shift schedule.** The mod already resolves native `SetGear` (`SetTransmissionGear`, `ue_bridge.cpp:1366`). Each control tick, for each forward gear compute `rpm_g = wheelRPM × ratio_g × final`. Pick the gear that maximises wheel torque `T(rpm_g) × ratio_g` (from `EngineData→EngineProperty.TorqueCurve/MaxRPM`, `MotorTown.hpp:1794`), subject to `rpm_g ≤ 0.95 × MaxRPM`. Add a hysteresis of 0.3 s or ±5% RPM. The upshift point becomes close to peak power instead of about 2,500 RPM. Brake downshifts come for free.
2. **Cheap patch.** On each police vehicle, write the *instance* copy `TransmissionComp + trans_Prop + 0x20/0x24 = 0.85 × MaxRPM`. Do **not** write the `UMTTransmissionDataAsset` / `UMHEngineDataAsset`: those are shared assets, and the player's car would change too.
3. **Torque converter / lockup.** `TorqueConverterLockup` (+0x64) on automatics: enabling early lockup removes slip losses. Lower priority.

**Expected effect:** on the evidence above, 1.5–2× acceleration at 50–120 kph for every geared cop, before any engine upgrade.

### 2.2 [STRONG] Pretuning is silently dead (confirmed again)
`ue_bridge.cpp:117` looks up `find_object("Class","MTGameInstance","/Script/MotorTown")`. The SDK class is `UMotorTownGameInstance` (`MotorTown.hpp:15815`). Every sibling lookup uses the SDK name minus the U/A prefix. The chain is: `gi_GameResource = -1` (`:317`) → `EnsurePartCatalogScanned` returns (`:2798`) → `ApplyChassisPretuning` returns false (`:3014`). No pretune or catalog log line appears in any of the eight runtime logs. One runtime log line after `ResolveCore` would settle it.

> [!WARNING]
> Fix §2.1 and §2.2 **alone first** and play one session. Every speed cap, the `aLat` values, the grip multipliers, downforce and the rubberband were tuned on stock, lugging cars. With roughly 2× power, the cornering model may suddenly be too optimistic, and `UndersteerRunOff` could come back.

### 2.3 [FACT] The planner is mostly fine below 120 kph; the gap is in execution

"Ghost-of-the-player" test: for every on-road cop frame in a `PURSUIT_*` mode, I found the speed **the player himself drove at that same spot** (within 6 m, in the previous 90 s) and compared it with what the cop asked for and what it actually did.

| Player's speed at that spot | Player | Cop requested | Cop actual | Plan gap | Execution gap |
|---|---|---|---|---|---|
| 30–60 (`113058`) | 46.2 | 61.7 | 35.6 | none (+15) | **−26** |
| 60–90 (`113058`) | 71.7 | 73.7 | 51.5 | ≈0 | **−22** |
| 90–120 (`113058`) | 100.9 | 99.7 | 74.7 | ≈0 | **−25** |
| 120+ (`113058`) | 136.7 | 113.7 | 78.6 | −23 | **−35** |
| 120+ (`123824`) | 136.8 | 80.0 | 45.7 | −57 | −34 |

- Below 120 kph the requested speed equals or exceeds the player's real line. The `LOOKAHEAD` cap is below 0.8 × player only 10–17% of the time.
- Above 120 kph the plan also collapses. `ROAD_LIMIT` is below the player's speed 32–43% of the time, `LOOKAHEAD` and `SLIP` 24–38%.
- Across all bands and sessions the cop runs ≥5 kph below its own request on **69–81%** of frames, while at full throttle only 48–65% of the time. The rest is the controller holding back: `betaDeg > 12` throttle scaling, the `absSteer > 0.65` cap, the 0.15 "NEUTRAL" throttle, and shift pauses.

**Takeaway:** stop tuning caps first. Fix the powertrain (§2.1, §2.2). Then remove `ROAD_LIMIT` during the chase and fix the >120 kph plan.

### 2.4 [FACT] About 20% of cop time is spent going nowhere

| Mode | `113058` share | `123824` share | `210012` share | Cop speed | Closing speed (player ≥ 50) |
|---|---|---|---|---|---|
| `UTURN_REV` | 6% | 12% | 10% | 7–10 kph | −10 to −39 kph |
| `OFFROAD_RECOV` | 14% | 7% | 9% | 15–20 kph | −31 to −47 kph |
| `PURSUIT_ROAD` | 55% | 60% | 51% | 35–37 | −1 to +15 |
| `PURSUIT_DIRECT` | 14% | 9% | 13% | 36–48 | **+15 to +53** |

- **`GC_RELOCATE` creates U-turns.** `pursuit_director.cpp:2068` deliberately faces the teleported unit *against* the player (`atan2(-sn.dy,-sn.dx)`), and the teleport zeroes its velocity. The player passes it within seconds, `dotToPlayer` flips to −1, and the unit enters `UTURN_REV`. Counts: 19 relocates in `210012`, 32 in `123824`. Combined with 26 `COP_TELEPORT_ROAD` events in `210012`, that is a teleport about every 15 s of active pursuit.
- **`OFFROAD_RECOV`** remains the biggest single loss in long sessions. `TELEPORT reason=OFFROAD_10S` fired 17 times in `210012` alone.
- **`PURSUIT_DIRECT`** is the only mode with clearly positive closing. Part of this is selection bias, because it is active when close (31–46 m). It also aims at the player rather than a path point, and requests 80–94 kph against 67–71 kph for `PURSUIT_ROAD`. That matches the earlier boxing research: player-relative targets beat path-relative targets.

### 2.5 [FACT] Busting is "wait for the player to stop"
- `UpdateBustMeter` (`pursuit_director.cpp:557`) fills only while the player is under 12 kph with a cop within 12 m (×1.45 with 2 cops). It drains fast above 18 kph.
- Player speed while the meter was rising: 1.9 / 4.6 / 6.5 kph on average. Cop modes within 20 m at those moments: `BOX_FRONT` ≫ `BOX_REAR` > `PURSUIT_DIRECT`.
- Boxing only *enters* below 20 kph (`pursuit_director.cpp:190`), so it is a finisher, not a tactic that slows the player.
- Contact actions as a share of frames:

  | Session | CloseIn | Ram | PIT | Pin |
  |---|---|---|---|---|
  | `210012` | 9.7% | 2.2% | **0.2%** | 0.1% |
  | `123824` | 4.0% | 0.8% | **0.07%** | — |
  | `113058` | 8.4% | 1.8% | **0.25%** | 0.1% |

  PIT requires heat ≥ 2, player ≥ 45 kph, a non-Rhino unit and specific roles (`police_driver.cpp:592`). Rhinos (Muhan, Duro, Nuke) are 56–83% of the "closest cop" samples, so the units actually next to you are excluded from PIT.
- **Who is closest to you:**

  | Session | Muhan | Duro | Nuke | Zydro | Others |
  |---|---|---|---|---|---|
  | `210012` | 39% | 25% | 17% | 15% | Elisa2 1% |
  | `123824` | 44% | 9% | 9% | 5% | Police_C 13%, Elisa2 9%, Elisa 7% |
  | `113058` | 27% | 24% | 2% | 12% | Police_C 14%, Elisa 12% |

  The heaviest, slowest-accelerating trucks do the chasing because they are spawned as heat 4–5 Rhinos, 190–210 m away.

### 2.6 Other observations
- **[FACT]** Far-away cops are idle: at 400 m and beyond, 84–96% of frames show 0 RPM. Combined with LOD control at 15–20 Hz and the rubberband/downforce being skipped on LOD frames (`police_driver.cpp:2024-2028`), the cops that most need to catch up get the least help.
- **[FACT]** In the `210012` episodes the player was offroad 36–59% of the time (Jeju map). Paved units correctly refused to follow. Pursuit then relies on Rhinos, which are slow on asphalt.
- **[FACT]** `DMG_CLEARED` fired 648 times in 40 minutes (damage immunity is constantly repairing). That is harmless, but the trace and event volume is high.
- **[FACT]** `CHASSIS_SPEC` reads `OptSlip=20 LimLatG=0 COM=(0,0,0)` for every class, so per-car grip data is not real (offset or CDO issue).

---

## 3. How Motor Town's AI works, and what the mod replaces

```mermaid
flowchart LR
  subgraph Vanilla["Motor Town (vanilla)"]
    VC["AMTVehicleAIController (bRoaming, bRacing, bIsSpeeding, bUseMeshPath, TargetActor, Bus/Truck/Taxi driver)"] --> DA["UMotorTownDrivingAI (Vehicle, TrackCourse = AMotorTownRoad spline, SignComponents)"]
    PC["AMTPoliceVehicleAIController (AIPerception, ChaseTargetActor, PullOverStopSpeed/Distance)"] --> DA
    DA -->|"Tick: throttle/brake/steer"| VEH["AMTVehicle"]
    VEH --> TR["UMHTransmissionComponent (auto shift at AutoShiftComportRPM)"]
    VEH --> EN["UMTEngineComponent (EngineData asset, Turbo, SetStarterOn)"]
    POL["AMTPolice (Net_Suspects, ColdState, Server_SpikeBarriers)"]
  end
  subgraph Mod["mt_plugin_aioverhaul.dll"]
    HK["DrivingHook detour on UMotorTownDrivingAI::Tick"] -->|PoliceAI| PD["PolicePursuitDriver (60 Hz, writes inputs directly)"]
    HK -->|Civilian/Player| DA
    DIR["PursuitDirector (heat, roles, box, swarm, GC, rhino spawns, bust meter)"] --> PD
    RG["RoadGraph (game navigation 17,756 to 51,739 nodes)"] --> PD
    UB["UEBridge (offsets, ProcessEvent, teleports, forces, damage immunity, pretune)"]
  end
  PD --> VEH
```

- **Vanilla:** the driving AI is a per-controller `UObject` that follows a road spline (`TrackCourse`) and obeys road signs. Police behaviour comes from the controller's perception and chase target, plus the global `AMTPolice` actor, which keeps the suspect list and cold state and owns spike-barrier support. Shifting, engine and turbo are vehicle components the AI never controls.
- **The mod:** detours the driving-AI tick (1/1 signature). For police it runs its own driver *instead of* vanilla (`handled=true`) and writes throttle, brake, steer, handbrake and clutch straight into `AMTVehicle`. Civilians and player autopilot run vanilla. It also:
  - spawns its own "undercover" Muhan/Duro Rhinos;
  - grants vanilla wanted status for HUD and bust compatibility;
  - suppresses vanilla pull-over through cvars and controller fields;
  - keeps cops immune by watching damage RPCs;
  - changes engine LOD and threading cvars during pursuit;
  - builds its own road graph from the game's navigation data.
- **What the mod does *not* control yet:** the gearbox (beyond first and reverse), engine tuning (pretune is dead), engine start at range, and vanilla's spike barriers. These are all easy wins because "everything is alterable".

---

## 4. Code audit — anomalies, overlaps, unnecessary things

### 4.1 Corrections to `HIGH_SPEED_AND_CODEBASE_AUDIT_V5.md`

| V5 says | Reality |
|---|---|
| Call `PolicePursuitDriver::ResetSlotPath` after relocate | **Does not exist.** The driver clears with `slot->path.Clear()` (`police_driver.cpp:1989`). The director has no handle to the slot, so a new driver API is needed. |
| `GC_RELOCATE` facing is a bug | It is **intentional** (a head-on blocker). It fails because of 0 kph plus the U-turn logic, not because of the maths. |
| `ComputeSlipAwareSpeedLimitCmS` called twice and stacked | The calls at `:2675`, `:3135`, `:3223` are in exclusive mode branches. `:3402` is a final pass through `min()`. It is applied twice per tick (with `prevSteer`, then with `steer`), not stacked. |
| Zydro exclusion from pretune is a bug | It is **intentional** (`engLanded = isZydro || …`, `ue_bridge.cpp:3158`). The data shows Zydro is already the best accelerator. |
| Root causes: caps, LOD, relocate, ceilings | All real, but **V5 missed the biggest one: gear selection (§2.1).** |

### 4.2 Overlaps and conflicting systems [FACT]
1. **Allied-cop avoidance is done twice.** `QueryAheadAlliedCop` (`:3256`, overtake lateral bias) and `CollectOtherPoliceSamples` (`:2160`) feed `trafficAvoid` (lateral bias plus a `mustBrake` speed cap at `:3409`). Both react to the same cop.
2. **Road-edge handling exists in five places:**
   - two `ClampLateralOffsetToCorridor` overloads (`:215`, `:223`), used about 12 times;
   - the `clampAimPointToRoadDeck` lambda (`:2753`);
   - `ComputeRoadEdgeFearBias` (`:239`, which also cuts speed);
   - `ApplyRoadEdgeBarrierShield` (`:257`, applied *after* the steering rate limiter at `:3386`, so it can jump steer).

   This matches `SteerOscillation` rising from 2 to 7 and to 9 in `210012`.
3. **About seven speed caps stack through `min()`:** ROAD_LIMIT (1.85× limit, 100.8 kph floor, `:2680`), lookahead brake, junction, slip-aware (twice), longitudinal curvature cap (`:1369`), whisker, traffic TTC, and edge-fear scale. Logging only names the lowest. The "requested" value logged (`requestedTargetKph`) is taken *before* the longitudinal curvature and whisker caps, so debugger "req" overstates the target.
4. **Rubberband vs. limiters.** The boost requires `lOut.throttle > 0.70` (`:3529`), so it is off exactly when a limiter is holding the car back. It is also not tied to `targetSpeedCmS`, so once the gate is loosened it could push past a safety cap.
5. **Grip accounted for three times:** real downforce force, plus `gripMult` applied to `aLat`, plus learned `perceivedMaxLatMs2` that already includes the downforce effect.
6. **The 1-node-stub path clear (V4) vs. the replan budget.** `pCnt=0` frames wait for the next replan slot (300–700 ms), falling back to the 55 kph blind cap. Path empty was 12–19% of frames within 80 m in `210012`.

### 4.3 Things that do not make sense [FACT unless noted]
- **LOD by distance instead of relevance.** The far cops, which need to catch up, get 15 Hz control, 4 Hz whiskers, no extra force, and engines that die (0 RPM at 400 m+).
- **Rhinos are excluded from PIT,** yet Rhinos are most of the cops that are actually close.
- **Bust needs a stop, but boxing only starts at under 20 kph.** Nothing bridges the 20–120 kph range where the player actually lives.
- **The rubberband is capped at 3.4 m/s² but only partially applied** (LOD frames), so it delivers almost nothing.
- **`maxPursuitSpeedCmS` hard caps** (`police_driver.cpp:125-159`): Muhan 145.8, Duro 149.4, Nuke 136.8, default 167.4 kph, even at heat 5.
- **`m_pretunedVehicles` overflow** overwrites slot 0 without checking liveness (`ue_bridge.cpp:3031`).
- **Config drift.** The deployed ini has `EnableR2Ambush=1` (ambush was removed, and nothing reads the key) and Heat 1–4 budgets of 3/4/5/6, against code defaults of 4/5/7/9.
- **Hardcoded `C:\mtmod\logs`** (`plugin_main.cpp:149-151`) on the user's machine.
- **All debugger and HUD-mistake code is behind `AI_DEV_STRESS_TESTER`**, so a release build silently loses it.

### 4.4 Probably unnecessary or dead code [FACT: no caller in `src\`; `tests\` not scanned]
- **`UEBridge`:** `ClearParkingBrake`, `GetHUDFont`, `SpawnBlackMuhanRhino`, `SetApplyingPretune` (declared only), `IsApplyingPretune`.
- **`PolicePursuitDriver`:** `SmoothPolyline1Pass`.
- **`PursuitDirector`:** `ActiveRhinoCount`, `EvaluateWorldAuthority`.
- **`RoadGraph`:** `ComputeOffroadMergePoint`, `ComputePathSegmentCurvature`, `CrossroadNodes`, `GetRoadMeta`, `PickPatrolNextNode`, `ReverseEdges`, `SourceNavActor`.
- **`SuspectLearner`:** `EffAvgSpeedKph`, `EffOffroad`, `EffOncoming`, `HotspotCount`, `TrailCount`. The trail and hotspot work still runs with breadcrumbs off.
- **Field `BoxingCoordInput::playerDeepOffroad`:** never written or read.
- **Duplicate ground trace** before `TeleportVehicleToRoad` (`pursuit_director.cpp:2061`).

---

## 5. Ideas and solutions — weighed

Scores: **Impact** (on "effortless chase"), **Effort**, **Risk**.

### Tier A — fix the car before the driver
| # | Idea | Impact | Effort | Risk | Notes |
|---|---|---|---|---|---|
| A1 | **Mod-owned shift schedule** at peak-power RPM (§2.1) | ★★★★★ | M | Low | Uses the existing native `SetGear`. The car runs near peak power instead of about 2,500 RPM. |
| A2 | Fix `UMotorTownGameInstance` so pretune (V8, turbo, KM2 tires, LSD) actually applies | ★★★★ | S | Med | Retune caps after. |
| A3 | **Heat-scaled "interceptor engine":** a per-instance torque multiplier (an `AddVehicleAccelForce` forward force *proportional to throttle × torque deficit*, applied every tick) instead of distance rubberbanding | ★★★★ | S | Low | Feels like a stronger car, not a magnet. Apply on LOD frames too. |
| A4 | Pulse `SetStarterOn` when RPM < 200 and throttle > 0.3 | ★★ | S | Low | Kills the 0-RPM far cops. |
| A5 | Raise `maxPursuitSpeedCmS` per heat: heat 4–5 → 200–240 kph for sedans and interceptors, 180 for Rhinos | ★★★ | S | Low | |

### Tier B — stop wasting 20% of cop time
| # | Idea | Impact | Effort | Risk |
|---|---|---|---|---|
| B1 | **Rolling relocate:** teleport ahead *with* the player's travel direction at 85–100% of player speed (`SetAllLinVel` along the road tangent) plus a new `Driver::OnTeleported(vehicle)` that clears the path, U-turn and stuck timers and forces a replan | ★★★★ | S | Low |
| B2 | **Never reverse-U-turn above 40 kph player speed** if another cop is closer behind. Instead hand the unit a *chord intercept*: route to a node the player will reach (graph search ahead of the player) | ★★★ | M | Med |
| B3 | **OFFROAD_RECOV → road teleport after 4 s when off-screen** (instead of 10 s). On-screen, keep the physical recovery | ★★★ | S | Low |
| B4 | Relevance-based LOD: the closest 3 cops always run full rate; others drop to LOD | ★★ | S | Low |

### Tier C — tactics that actually slow the player (busts become possible at speed)
| # | Idea | Impact | Effort | Risk |
|---|---|---|---|---|
| C1 | **PIT that fires.** Allow Rhinos too (they are the closest units 56–83% of the time), use a speed window of 35–140 kph, and add a PIT geometry check (rear quarter, lateral ≤ 1.5 m, relative speed ≤ +15 kph) with an `AddVehicleAccelForce` lateral nudge on contact | ★★★★★ | M | Med |
| C2 | **Rolling box at speed:** extend boxing to 20–120 kph. A lead slots ahead, flankers go alongside, then a coordinated −3 m/s² decel funnel. The existing box (better tracking, as you noticed) is reused, not rewritten | ★★★★ | M | Med |
| C3 | **Spike strips:** spawn a vanilla `AMTSpikePadBarrier` 250–400 m ahead on the player's predicted road (`PredictAheadNode`). Cops are already immune to spike damage (`SpikePadOverlap` block in `driving_hook.cpp:36`) | ★★★★ | M | Med (multiplayer/ownership) |
| C4 | **Timed roadblock:** two cops parked across the road at a choke node, chosen so arrival time ≥ player ETA + 6 s, and only below 110 kph or with a runoff zone | ★★★ | M | Med |
| C5 | Bust-meter redesign: fill at <25 kph if ≥2 cops within 8 m *and* player decelerating, or if the player is boxed (front and rear assigned within 10 m) | ★★★ | S | Low (balance) |
| C6 | Heat 4–5 pack composition: when the player is above 90 kph for 10 s, spawn interceptors (Zydro, PoliceInterceptor1, Police_C) instead of more Rhinos. Rhinos are held for offroad and box duty | ★★★★ | S | Low |

### Tier D — driving quality (after A and B)
| # | Idea | Impact | Effort |
|---|---|---|---|
| D1 | **Precomputed speed profile** per graph node (§6.2) replacing the LOOKAHEAD, SLIP and CURVATURE caps | ★★★★ | M |
| D2 | **Single edge-safety layer:** merge FearBias and BarrierShield into one CBF *before* the rate limiter | ★★★ | M |
| D3 | **Single allied-avoidance pass** | ★★ | S |
| D4 | Drop ROAD_LIMIT entirely at heat ≥ 2 | ★★★ | S |
| D5 | **Ghost pace:** when following the player's road, use the player's own recorded speed at that spot (×1.05) as the cap above 120 kph, because the player proved the corner is drivable | ★★★ | M |
| D6 | Rubberband gate on `speed < targetSpeed` instead of `throttle > 0.7`, with a smooth steer taper | ★★ | S |

### Tier E — wild but worth considering
- **E1 Drafting:** extra forward force when within 25 m directly behind the player at more than 80 kph. Physically plausible (slipstream), and it makes catching up feel organic.
- **E2 Helicopter "eye in the sky":** there is no heli actor, but the director can keep "spotted" state alive and give perfect ETA prediction for intercepts at heat 5, so you cannot break line of sight to escape.
- **E3 Driver personalities:** per-unit `aggression` and `riskTolerance` sampled at spawn (aLat × 0.9–1.1, PIT eagerness). This makes packs look alive and spreads them out naturally instead of stacking.
- **E4 Learned player model:** `SuspectLearner` already tracks offroad and oncoming habits. Use it to pick intercept roads (players who cut offroad → Rhino chord intercepts).
- **E5 Radio callouts / roadblock telegraphing** via `AMTPolice::MulticastPlayDispatchVoice`. The vanilla dispatch voice already exists and costs zero assets.

---

## 6. Alternative architectures — "is there an easier system than the current one?"

### 6.1 Off-screen spline rider (hybrid physics)
Cops that are **beyond 150 m and not in the camera frustum** stop being physically simulated for steering. Each tick, advance them along the road-graph polyline at `v = min(profile(node), interceptorTopSpeed)`. Write the transform directly; physics can stay on and just be teleported. When they come within 150 m or into view, set real velocity along the road tangent and hand them back to the physical driver.
- **Pros:** solves catch-up completely (cops keep pace by construction). Removes LOD issues, 0-RPM sleep, offroad recovery and relocate churn for far units. It is also CPU-*cheaper*.
- **Cons:** needs a frustum test (the HUD already projects via `Project`). Units can pass through traffic while off-screen (acceptable: nobody sees it). The handover moment must match velocity.
- **Verdict:** the single biggest "make it effortless" lever after the drivetrain fix. Recommended.

### 6.2 Precomputed speed profile (versus pre-simulating the world)
At graph load:

$$v_{\text{curve}}(i)=\sqrt{a_{lat}/\kappa_i}$$

then a backward pass for braking,

$$v_i=\min\left(v_i,\sqrt{v_{i+1}^2+2a_{brk}\,s_i}\right)$$

and a forward pass for acceleration, using the class-specific acceleration. The cost is O(N) on 51,739 nodes, a few ms, done once per class bucket (sedan, Rhino, interceptor). Per tick, `targetSpeed = profile[node]` interpolated along the path. This replaces LOOKAHEAD, SLIP-curvature, CURVATURE and junction caps with one deterministic, debuggable number, and it can learn per node (black spots / clean passes).
- Full "pre-simulation" of the world (simulating cars over the map) is not needed. This profile gives 90% of the value at about 1% of the cost.

### 6.3 Let vanilla's racing driver do low-level driving (experiment)
`AMTVehicleAIController` has `bRacing` and `bUseMeshPath`, and the game ships an `AC_Racer`. Vanilla racers are presumably tuned to drive fast on `TrackCourse` splines. An experiment would be: for `PURSUIT_ROAD` units more than 80 m away, set `bRacing=1` and `TargetActor=player`, and let the vanilla tick run (`handled=false`). The mod's driver keeps the close-range and tactical modes.
- **Unknown:** whether racers follow arbitrary targets or only race tracks. It is cheap to test: one flag write and one return value. [HYPOTHESIS]

### 6.4 Clean-slate driver core (if patching stalls)
Replace the ~3,800-line `police_driver.cpp` decision soup with a small pipeline:
1. **Goal** — from director role: point and desired relative position.
2. **Path** — graph path, or a player-relative slot.
3. **Speed profile** — §6.2.
4. **Pure-pursuit/Stanley steering** with *one* CBF safety filter.
5. **Throttle/brake/gear** — §2.1.
6. **Tactical overlays** — PIT, ram, box as short scripted manoeuvres.

Each layer has one owner and one debug value. Keep the director, road graph, UE bridge and debugger, which are good. The present data (§2.3) says the planner is mostly right below 120 kph, so this is **not** urgent. Do it only if A–D do not reach the goal.

---

## 7. Recommended order (each step = one play session to measure)

| Step | Change | Success metric (from these logs) |
|---|---|---|
| 0 | Logging only: gear/RPM/ratio per frame, all caps per frame, `cMTGameInstance` / pretune status, shift events | — |
| 1 | **A1 shift schedule + A2 pretune fix + A4 starter** | Full-throttle accel at 60–80 kph 1.1–1.5 → **≥ 2.5 m/s²**. Execution gap (§2.3) −22..−26 → **≥ −8 kph** |
| 2 | B1 rolling relocate + B3 faster off-screen recovery + A5 ceilings + D4 no ROAD_LIMIT | `UTURN_REV` + `OFFROAD_RECOV` 20% → **≤ 8%**. Median closest at player 70–100 kph 39–96 m → **≤ 35 m** |
| 3 | §6.1 spline rider for far, off-screen units | Closest cop at player 100+ kph 40–166 m → **≤ 50 m**. 0-RPM far frames → 0 |
| 4 | C1 PIT for all + C6 pack composition + C2 rolling box | PIT frames 0.2% → 2–4%. Busts with player starting above 40 kph become possible |
| 5 | D1 speed profile + D2/D3 consolidation | `SteerOscillation` 7–9 → ≤ 2. `UndersteerRunOff` stays ≤ 3 |
| 6 | C3 spike strips / C4 roadblocks / E-ideas | Fun and variety |

> [!IMPORTANT]
> Decisions I need from you:
> 1. Is a mod-owned gearbox acceptable, or do you prefer the minimal ini-style patch of the instance shift RPM?
> 2. Is the off-screen "spline rider" acceptable? It is invisible cheating, but it is how most pursuit games keep pace.
> 3. Should busts stay "must stop", or may I add forcing tools (PIT for Rhinos, spike strips, rolling box at speed)?
> 4. What is the realism budget for heat 4–5 top speeds (200–240 kph interceptors)?

---

## 8. Data notes and limits
- Cop telemetry is about 16 Hz per cop. Closing speed is derived from consecutive distance samples (dt 0.02–0.5 s).
- "Ghost-of-the-player" matching uses player samples within 6 m in the preceding 90 s while heat > 0 and on road, with player ≥ 30 kph there.
- Acceleration was measured only on straight, full-throttle, no-brake, on-road frames within 150 m (with and without rubberband split). Gear numbers are `gear − neutralGear`. Single-speed EVs report 0.
- Not verified at runtime: the exact meaning of `AutoShiftComportRPM_*`, the `MTGameInstance` lookup result, and `bRacing` behaviour. Each is a one-line log or flag test.
- Analysis was run in memory with inline PowerShell/C#; no scripts or files were written other than this report.

<!-- GOAL_COMPLETE -->
