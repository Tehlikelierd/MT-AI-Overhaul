# PoliceAI V5 High-Speed Pursuit & Full Codebase Audit (`session_20261216_123824`)

> [!IMPORTANT]
> **Strict Read-Only Audit:** Zero source (`.cpp`/`.h`), config (`.ini`), build (`.bat`/`.ps1`), or `.pak` files were modified during this investigation. Every metric, frame count, and code citation below comes directly from `session_20261216_123824`, `2026-12-16_12-38.log`, and direct inspection of `C:\mtmod\mt_plugin_aioverhaul\src\`.

---

## 1. V4 Verification & High-Speed Telemetry Breakdown (`session_20261216_123824`)

- **Session Scope:** ~14 minutes (`12:38:24`–`12:52:14`), runtime log `2026-12-16_12-38.log`, **`26,921` cop frames**, **`13,729` Heat > 0 player frames**.
- **Player Speed Profile (`Heat > 0`, `N = 13,729`):** `avg = 86.8 kph` | `p50 = 98.3 kph` | `p75 = 127.8 kph` | `p90 = 144.5 kph` | `p95 = 154.9 kph` | **`max = 184.9 kph`**.
- **Closest Cop When Player `>= 100 kph` (`N = 3,377`):** `p25 = 81 m` | **`median = 156 m`** | `p75 = 321 m` | `< 60 m = 17.8%` | `< 120 m = 38.5%`.

### V4 Fixes Verified vs. `session_20261216_113058` (46 min)
| Metric | V3 (`session_20261216_113058`) | V4 (`session_20261216_123824`) | Delta | Notes |
|---|---:|---:|---|---|
| `UndersteerRunOff` | `83` | **`3`** | **-96.4%** | Held at `3` even at `184.9 kph`! |
| `StalledOrWedged` | `69` | **`13`** | **-81.2%** | `+32 cm` low-Z probe + `UTurnReverse` lock worked |
| `TELEPORT` | `125` | **`8`** | **-93.6%** | Dramatic drop in unrecoverable wrecks |
| `F10Marker` | `16` | **`1`** | **-93.8%** | — |
| `MissedJunctionBrake` / `SlotThrash` / `PURSUIT_TRAIL` | `0` / `0` / `0` | **`0` / `0` / `0`** | **Stable** | Zero regressions |
| `DefaultCorr` on `onRoad` | `1 / 112,403` | **`0 / 22,868`** | **0.00%** | Road corridor coverage is clean |
| Physical `!onRoad` while player on-road (Rhino) | `13.1%` | **`7.8%`** | **-40.5% rel** | `49` total `1 -> 0` transitions (`28` while player on-road) |
| Physical `!onRoad` while player on-road (Paved) | `15.9%` | **`8.4%`** | **-47.2% rel** | Cut nearly in half despite much higher speeds |
| `SteerOscillation` | `2` | **`7`** | **+250%** | Minor regression from overlapping edge & overtake filters (see §3) |

- **Events (`events.jsonl`):** `DMG_CLEARED: 276`, `MISTAKE_TRIGGERED: 40`, `GC_RELOCATE: 32`, `BOX: 19`, `HEAT: 14`, `RHINO_SPAWN: 8`, `TELEPORT: 8`, `GC_DESPAWN: 6`, `SWARM: 4`, `WORLD_CHANGED: 2`, `F10_MARKER: 1`, `MAP_BOUNDS: 1`.
- **Incidents (`33` total):** `StalledOrWedged: 13`, `CivilianNearMissOrHit: 8`, `SteerOscillation: 7`, `UndersteerRunOff: 3`, `F10Marker: 1`, `OffroadUTurn: 1`.

### Speed Maintenance by Player Speed Band (`session_20261216_123824`)
| Player Speed Band | Frames | Cop Avg | Cop Max | Player Avg | Req Avg | Lookahead | Slip Cap | Throttle | Brake | RB Active | Avg Dist | Closing | Top Limiters |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `0–40 kph` | 8,987 | 23.5 | 97 | 13.0 | 47.2 | 78 | 82 | 0.64 | 0.11 | 8.1% | 85 m | +9.8 | `NONE:35% LOOKAHEAD:14% SLIP:12%` |
| `40–80 kph` | 5,628 | 30.4 | 99 | 62.9 | 57.2 | 71 | 85 | 0.68 | 0.09 | 13.0% | 91 m | -18.8 | `LOOKAHEAD:31% NONE:17% SLIP:12%` |
| `80–120 kph` | 6,386 | 37.5 | 114 | 99.6 | 68.9 | 92 | 98 | 0.71 | 0.09 | 21.9% | 154 m | -35.8 | `LOOKAHEAD:27% SLIP:15% REVERSE:13%` |
| `120–160 kph` | 5,475 | 31.4 | 122 | 133.7 | 73.7 | 94 | 108 | 0.72 | 0.09 | 21.2% | 211 m | -20.4 | `LOOKAHEAD:29% ROAD_LIMIT:19% REVERSE:14%` |
| `160–200 kph` | 444 | 27.5 | 80 | 172.3 | 88.5 | 107 | 121 | 0.69 | 0.14 | 20.9% | 173 m | -11.0 | `ROAD_LIMIT:31% LOOKAHEAD:27% REVERSE:11%` |

### Per-Vehicle-Class Performance & Full-Throttle Acceleration (`50–130 kph` On-Road)
| Vehicle Class | Frames (`%` Share) | Avg Speed | P90 Speed | Max Speed | Full-Throttle RPM | Accel (No RB) | Accel (With RB) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `Muhan_Police_C` | 12,657 (`47.0%`) | 33.0 kph | 68.3 kph | 114 kph | 2,726 | 1.10 m/s² | 1.77 m/s² |
| `Duro_C` | 4,841 (`18.0%`) | 19.1 kph | 47.7 kph | 77 kph | 2,663 | 1.21 m/s² | 1.46 m/s² |
| `Elisa2_Police_C` | 2,308 (`8.6%`) | 29.5 kph | 79.1 kph | 99 kph | 3,436 | 1.37 m/s² | 1.56 m/s² |
| `Elisa_Police_C` | 2,013 (`7.5%`) | 30.3 kph | 64.1 kph | 85 kph | 2,310 | 1.03 m/s² | 1.03 m/s² |
| `Police_C` | 1,889 (`7.0%`) | 44.5 kph | 94.2 kph | 122 kph | 2,288 | 0.85 m/s² | 1.20 m/s² |
| `NukePolice_C` | 1,650 (`6.1%`) | 29.6 kph | 68.5 kph | 86 kph | 2,167 | 0.82 m/s² | 0.92 m/s² |
| `Zydro_Police_C` | 571 (`2.1%`) | 15.5 kph | 55.9 kph | 64 kph | 686 | — | — |

### Distance-Band Degradation & Rubberbanding Gate Blockers
| Distance Band | `0 RPM` Rate | Cop Avg Speed | `|pp| >= 1` Rate |
|---|---:|---:|---:|
| `0–40 m` | `0.0%` | — | — |
| `40–100 m` | `0.0%` | — | — |
| `100–180 m` | `0.1%` | — | — |
| `180–280 m` | `0.3%` | — | — |
| **`280 m+`** | **`49.6%`** | **`16.3 kph`** | **`30.0%`** |

**Why Rubberbanding Was Blocked (`player >= 80 kph`, `N = 12,305`, active on only `21.6%` of frames):**
- `|steer| > 0.24`: **`61.4%`**
- `thr <= 0.70`: **`42.3%`**
- `curv > 0.006`: **`39.5%`**
- `brk > 0.01`: **`20.1%`**
- `|lat| >= 180`: **`11.4%`**
- `!onRoad`: **`10.1%`**
- `dist <= 35 m`: **`7.6%`**

---

## 2. Why PoliceAI Cannot Catch Up at High Speeds (7 Proven Root Causes)

### Root Cause 1 (CRITICAL SMOKING GUN): `ApplyChassisPretuning` Is 100% Silently Dead
> [!CAUTION]
> **Every single police vehicle in the session ran with a stock ~100 HP baseline engine and stock tires** (`0.82–1.37 m/s²` full-throttle acceleration, taking ~30 seconds to reach 150 kph) instead of the intended 320 HP V8 + Stage-1 turbo + KM2/Perf tires + LSD + Sport Suspension!

- In [ue_bridge.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/ue_bridge.cpp#L117), `ResolveCore()` calls:
  ```cpp
  m_off.cMTGameInstance = mt::api->find_object("Class", "MTGameInstance", "/Script/MotorTown");
  ```
- In Motor Town's actual UE4/UE5 reflection (`MotorTown.hpp:15815`), the class is named **`UMotorTownGameInstance`** (reflected name `"MotorTownGameInstance"`, NOT `"MTGameInstance"`), containing `GameResource` (`+0x0258`) -> `UMTGameResource::VehicleParts` (`+0x0868`, `MotorTown.hpp:13356`/`13487`).
- Because `cMTGameInstance == 0`, `m_off.gi_GameResource == -1`, and `EnsurePartCatalogScanned()` returns early at [ue_bridge.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/ue_bridge.cpp#L2798) **100% of the time**.
- **Log Proof:** `2026-12-16_12-38.log` contains **zero** `VehicleParts scanned` or `ApplyChassisPretuning` log lines.

### Root Cause 2 (CRITICAL): LOD-Throttled `AddVehicleAccelForce` Loses 67–83% of Boost
- In [police_driver.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L2014-L2028), units beyond `150 m` run AI logic at `controlIntervalMs = 50 ms` (`>350 m`: `66 ms`). On the skipped frames, `TickUnitImpl` returns early after calling only `WriteVehicleInputs` (`holdThrottle`, `holdBrake`, `holdSteer`) — **completely skipping `AddVehicleAccelForce`**!
- Unreal Chaos resets `AddForce` every physics tick. Consequently, `340 cm/s²` (`3.4 m/s²`) rubberbanding only produced **`+0.00 to +0.67 m/s²`** real acceleration in logs (`Police_C`: `0.85 -> 1.20 m/s²`; `NukePolice_C`: `0.82 -> 0.92 m/s²`; `Elisa_Police_C`: `1.03 -> 1.03 m/s²`), and corner downforce + offroad grip assist were also dropped on 67–83% of frames beyond `150 m`.

### Root Cause 3 (CRITICAL): `GC_RELOCATE` & `TrySpawnRhinoAhead` Head-On 0-kph Death Loop
- Fired **`32` times** in 14 minutes (`events.jsonl`).
- [pursuit_director.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/pursuit_director.cpp#L2068-L2075) teleports lagging cops `150 m` ahead of the player:
  1. Faces them **head-on backwards** (`atan2(-sn.dy, -sn.dx)` — which even points the wrong way if `sn` is already on an oncoming lane!).
  2. Zeroes linear velocity to **`0 kph`** inside [ue_bridge.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/ue_bridge.cpp#L2475) (`SetAllLinVel(0,0,0)`).
  3. **Never calls `PolicePursuitDriver::ResetSlotPath`**, leaving 400 m-old stale path waypoints (`rem<=1 = 13.3%`, `|pp|>=1.09 = 22.7%`).
- **Result at `150 kph`:** The player blasts past the stationary cop in `3.6 s`. `dotToPlayer` flips to `-1`, triggering `BrakeToReverse -> UTURN_REV` (**`13–14%` of all high-speed frames!**), immediately stranding the cop `> 250 m` behind again.

### Root Cause 4: Heavy-Truck Pack Composition (`71%` Trucks/SUVs) & Hard Speed Ceilings
- Pack frame share in `session_20261216_123824`: `Muhan_Police_C` (`47.0%`), `Duro_C` (`18.0%`), `NukePolice_C` (`6.1%`) = **`71.1%` heavy trucks/SUVs**!
- Even before physics limits, `maxPursuitSpeedCmS` in [police_driver.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L125-L158) hard-caps `NukePolice_C` at `136.8 kph`, `Muhan_Police_C` at `145.8 kph`, `Duro_C` at `149.4 kph`, and `Police_C` at `167.4 kph` — making it mathematically impossible to close on a `155–185 kph` player.

### Root Cause 5: `ROAD_LIMIT` Speed Leash (`31%` at `160–200 kph`, `19%` at `120–160 kph`)
- The `1.85x` road speed limit with a `100.8 kph` (`2800 cm/s`) floor caps Heat 3–5 interceptors to `100.8 kph` on 50 kph rural/highway segments even when `LOOKAHEAD`, `SLIP`, and `CBF` allow `150+ kph`.

### Root Cause 6: Over-Conservative `LOOKAHEAD`/`SLIP` & Rubberbanding Gate Starvation
- `LOOKAHEAD` (`27–31%`) and `SLIP` (`15%`) dominate high-speed limiting due to conservative `aLatMaxMs2` (`5.6–6.0 m/s²` Rhinos, `7.35` sedans, `0.82x` extra penalty on `Zydro`), `sharpOrJunction` hard clamp (`<= 33 kph`), and `ComputeSlipAwareSpeedLimitCmS` applying `steerKappa = (absSteer - 0.22) * 0.024` during normal highway lane-keeping.
- Meanwhile, the rubberbanding gate `|steer| > 0.24` blocked assist on **`61.4%`** of frames at `>= 80 kph`.

### Root Cause 7: `> 280 m` Engine Sleep (`49.6%` `0 RPM`)
- `WakeDistantVehicle` ([ue_bridge.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/ue_bridge.cpp#L2404), [police_driver.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L1898)) re-enables physics and component tick on `EngineComp`/`TransComp` every `2 s`, **but never pulses `SetStarterOn(true)`** when Motor Town's LOD2/LOD3 has killed the engine to `0 RPM` (`49.6%` of frames past `280 m`!).

---

## 3. Complete Codebase Audit: Bugs, Overlaps & Anomalies (`src\`)

| # | Severity | Category | Location | Issue & Verified Impact | Recommended Fix |
|---|---|---|---|---|---|
| **1** | **CRITICAL** | Bug | [ue_bridge.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/ue_bridge.cpp#L117), [L2798](file:///C:/mtmod/mt_plugin_aioverhaul/src/ue_bridge.cpp#L2798) | `"MTGameInstance"` lookup fails (`UMotorTownGameInstance` in `MotorTown.hpp:15815`). 100% of `ApplyChassisPretuning` is silently skipped. | Fix class name to `"MotorTownGameInstance"` and log warning if `cMTGameInstance == 0`. |
| **2** | **CRITICAL** | Bug | [police_driver.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L2014-L2028) | Early return on LOD-skipped frames skips `AddVehicleAccelForce`, dropping 67–83% of rubberbanding, downforce, and offroad assist past `150 m`. | Cache `holdAccelForceCmS2` & `holdDownforceCmS2` on `UnitSlot` and apply `AddVehicleAccelForce` on every frame. |
| **3** | **CRITICAL** | Bug | [pursuit_director.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/pursuit_director.cpp#L2068-L2075), [ue_bridge.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/ue_bridge.cpp#L2475) | `GC_RELOCATE` teleports head-on (`-sn.dx/-sn.dy`), zeroes velocity (`0 kph`), and never clears `slot->path` (stale waypoints -> `13.3% rem<=1`, `22.7% |pp|>=1.09`). | Align heading with player road tangent, inject `85–100%` player velocity, call `ResetSlotPath`, and bypass replan cooldown. |
| **4** | **HIGH** | Bug | [ue_bridge.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/ue_bridge.cpp#L2404), [police_driver.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L1898) | `WakeDistantVehicle` wakes component ticks but never restarts `0 RPM` engines (`49.6%` `0 RPM` at `> 280 m`). | Pulse `SetStarterOn(true)` when `rpm < 200 && throttle > 0.3f`. |
| **5** | **MEDIUM** | Bug | `2026-12-16_12-38.log:29-34` | `CHASSIS_SPEC` logs `OptSlip=20.00, LimLatG=0.00, COM=(0,0,0)` on all 6 classes — CDO/offset mismatch neutralizes per-vehicle tire slip specs (`optimalSlipDeg` always clamps to `14.0`/`10.5`). | Audit `VehiclePhysicsParams` / `LimLatG` offsets against `MotorTown.hpp` and read from live vehicle instance if CDO is zero. |
| **6** | **HIGH** | **Overlap #1** | [police_driver.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L3255-L3278) vs. [L2115-L2133](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L2115-L2133) | **Dual Allied-Cop Avoidance:** `QueryAheadAlliedCop` (`dbgOvertakeBiasCm ±310 cm`) and `CollectOtherPoliceSamples` TTC (`dbgTrafficBiasCm ±250 cm`) detect the same cop ahead and either stack to `±560 cm` or push in opposite directions (`SteerOscillation: 2 -> 7`). | Merge into one unified allied-avoidance pass; exclude overtakes from TTC lateral bias. |
| **7** | **HIGH** | **Overlap #2** | [police_driver.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L3310) vs. [L3374](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L3374) | **4-Layer Road-Edge Fighting:** `ComputeRoadEdgeFearBias` (`110 cm`, aim shift + `35%` speed cut), `ApplyRoadEdgeBarrierShield` (`130 cm`, hard steer clamp *after* rate limiter + `0.45–0.80` `FORCE_BRAKE`), `ClampLateralOffsetToCorridor`, and `clampAimPointToRoadDeck` fight each other, causing discontinuous steer jumps (`SteerOscillation: 2 -> 7`). | Consolidate `FearBias` + `BarrierShield` into ONE continuous CBF placed *before* the steer rate limiter. |
| **8** | **HIGH** | **Overlap #3** | [police_driver.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L2575), [L2675/3135/3223/3402](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L3402), [L1370](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp#L1370) | **Triple Curvature/Slip Speed Capping:** `ComputeLookaheadBrakeTargetSpeed`, `ComputeSlipAwareSpeedLimitCmS` (**called TWICE per tick** — with `prevSteer` and again with `steer`!), and `ComputeLongitudinalControl` `curvCapCmS` apply three slightly different `aLat` caps (e.g., `Zydro` gets `0.82x` only in Lookahead). | Remove duplicate `SlipAware` call and share one unified `aLatMax` budget across all three. |
| **9** | **MEDIUM** | **Overlap #4** | `UpdateTireGripAwareness` vs. `ComputeEffectiveGripMultiplier` vs. `ComputeCornerDownforce` | `UpdateTireGripAwareness` learns `perceivedMaxLatMs2` from `v * yawRate` (already boosted by physical downforce), then `aLat` multiplies by `gripMult` (`1.25x` Duro, `1.10x` Muhan, `1.00x` Paved) again — double-counting Rhinos while leaving Paved unboosted. | Decouple physical downforce from `perceivedMaxLatMs2` normalization. |
| **10** | **MEDIUM** | **Overlap #5** | `slot->path.Clear()` vs. Replan Budget | V4 invalidates 1-node stubs via `slot->path.Clear()`, leaving `pCnt=0, pCur=0` (`1,052` frames!) until the next `300–700 ms` replan budget opens, dropping cops into the `55 kph` blind fallback. | Grant an immediate replan-cooldown bypass when `slot->path.Clear()` fires on an active pursuit unit. |
| **11** | **MEDIUM** | Anomaly | [ue_bridge.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/ue_bridge.cpp#L3055) | `Zydro_Police_C` is excluded from V8/turbo pretuning (`if (!isZydro)`), penalized `0.82x` in Lookahead, and averaged `15.5 kph` (`FT_RPM = 686`, `RB = 0.7%`). | Include `Zydro_Police_C` in Stage-2/3 turbo + tire/LSD pretuning and remove the `0.82x` Lookahead penalty. |
| **12** | **LOW** | Dead/Redundant | [pursuit_director.h](file:///C:/mtmod/mt_plugin_aioverhaul/src/pursuit_director.h#L102), `SuspectLearner` | `BoxingCoordInput::playerDeepOffroad` is declared but never written or read; `SuspectLearner` fills its 128-sample trail & runs `FindAheadHotspot` every tick even with `EnableBreadcrumbs=0`. | Gate `SuspectLearner` trail/hotspot work behind `enableBreadcrumbs` and remove dead `playerDeepOffroad`. |
| **13** | **LOW** | Redundant | [pursuit_director.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/pursuit_director.cpp#L2071) -> [ue_bridge.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/ue_bridge.cpp#L2439) | Caller runs `LineTraceGroundInfo` right before `TeleportVehicleToRoad`, which repeats the exact same raycast internally. | Pass precomputed ground Z or skip duplicate trace. |
| **14** | **LOW** | Config Drift | `ai_overhaul.ini` vs. [plugin_main.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/plugin_main.cpp#L68-L73) | Deployed `ai_overhaul.ini` still has removed `EnableR2Ambush=1`, `PavedGripBoostPct=0`, and lower `MaxPoliceHeat1..4` (`3/4/5/6`) than code defaults (`4/5/7/9`). | Clean stale key and align Heat 1–4 budgets with intended pursuit scaling. |

---

## 4. Innovative Solutions: Tier 1 (Immediate V5) & Revised Tier 2 (High-Speed Next-Gen)

### Tier 1 — Immediate High-ROI V5 Fixes
1. **Fix `UMotorTownGameInstance` Pretuning + `Zydro` Inclusion + `CHASSIS_SPEC` Offsets:** Unlocks real V8/turbo/tire/LSD mechanical grip and acceleration on all police cars immediately.
2. **Persist `AddVehicleAccelForce` Across LOD-Skipped Ticks:** Apply cached `holdAccelForceCmS2` / `holdDownforceCmS2` every frame regardless of `controlIntervalMs` (`50–66 ms`).
3. **Rolling Forward `GC_RELOCATE` (`85–100%` Player Speed):** Spawn `240–320 m` ahead *facing WITH the player's road tangent*, inject `85–100%` player velocity via `SetAllLinVel`, call `ResetSlotPath`, and bypass replan cooldown — eliminating the `0 kph` head-on `UTURN_REV` death loop.
4. **Lift `ROAD_LIMIT` at `Heat >= 2` & Raise `maxPursuitSpeedCmS` Ceilings:** Let physics (`LOOKAHEAD` + `SLIP` + `CBF`) govern speed during active chases; raise caps to `Police_C` `215 kph`, `Elisa2` `220 kph`, `Zydro` `240 kph`, `Muhan`/`Duro` `180 kph`.
5. **Wake + Starter Pulse at `> 240 m`:** Call `SetStarterOn(true)` whenever `rpm < 200 && throttle > 0.3f` to eliminate the `49.6%` `0 RPM` engine sleep past `280 m`.
6. **Smooth High-Speed Rubberbanding:** Taper `|steer|` gate cleanly across `0.22..0.38` instead of hard-cutting at `0.24`, relax `curv` gate to `<= 0.010`, and target `playerSpeed + 20..30 kph` when `dist > 45 m` and `onRoad`.
7. **Consolidate Overlapping Control Loops:** Merge Dual Allied Avoidance, merge `FearBias` + `BarrierShield` into one pre-rate-limiter CBF, and remove the duplicate `ComputeSlipAwareSpeedLimitCmS` call.

### Revised Tier 2 — High-Speed Next-Gen Architecture (V4 -> V5 Evolution)
| Tier 2 Innovation | V4 Original Concept | V5 High-Speed Revision | Est. CPU Cost | Risk | Expected Impact |
|---|---|---|---|---|---|
| **1. Bicycle MPC Rollout** | Safety backup to stop corner runoffs | **Racing-Line & Velocity Optimizer:** Since V4 CBF already cut `UndersteerRunOff` by `-96.4%`, repurpose 7-trajectory `1.2 s` rollout (`<= 180 m`, `>= 70 kph`) to pick outside-inside-outside apex lines, maximizing $R_\text{eff}$. | `~18–25 us/cop` | Low | **`+15–25 kph`** cornering speed on highway sweeps with zero edge oscillation |
| **2. Pincer / Ahead Intercept** | Static ahead roadblocks | **Rolling-Velocity Highway Leapfrog & Time-Synced Pincer:** Replace `0 kph` head-on roadblocks (`< 90 kph` urban only) with same-direction rolling pace intercepts (`85–100%` player speed) + arrival-time-matched ($t_\text{cop} \approx t_\text{player}$) side-road Rhino merges. | Negligible (director tick) | Low–Med | Eliminates `UTURN_REV` bleed and keeps interceptors ahead at `140–185 kph` |
| **3. Online Corner Grip Memory** | Downward-only `maxSafeEntryKph` black-spot cap | **Bidirectional Grip & Player-Pace Calibration:** If player or cop clears a sweep cleanly at `145 kph` with zero slip/CBF intervention, raise node safe lateral G toward tire limit. | `< 1 us/cop` | Low | Stops premature `LOOKAHEAD` braking on fast highway curves |
| **4. Containment Funnel** | Pre-Box `< 35 kph` transition | **Two-Stage Rolling Highway Funnel (`60–140 kph`) + Pre-Box (`< 35 kph`):** Extends Boxing's superior tracking to highway speeds — `Lead` + `Flankers` match `+12 kph`, slot ahead (`BoxFront`), and apply coordinated `-3.5 m/s^2` deceleration. | Negligible | Med | Converts passive tail-chases into active highway slowdowns & faster busts |
| **5. Physics-True Pack & Aero** *(NEW)* | — | **Heat-Tiered Interceptor Pretuning + $v^2$ Aero Downforce + Speed-Aware Pack Split:** Equip Heat 3–5 interceptors via fixed `VehicleParts` catalog + quadratic downforce ($F_z = -k_\text{aero} v^2$), and cap Rhinos at `<= 2` when player `> 100 kph` (prioritizing `Zydro`/`Elisa2`/`Police_C`). | `< 1 us/cop` | Low | Replaces `71%` heavy trucks with genuine `180–220 kph` pursuit interceptors |

---

## 5. Prioritized V5 Implementation Roadmap (Pending Go-Ahead)

| Phase | Scope | Target Files | Success Targets (`session` Benchmark) |
|---|---|---|---|
| **Phase A: Critical Bugfixes** | Fix `UMotorTownGameInstance` pretuning (+ `Zydro` & `CHASSIS_SPEC` offsets), persist `AddVehicleAccelForce` across LOD frames, rolling forward `GC_RELOCATE` + `ResetSlotPath`, `SetStarterOn` wake pulse at `> 240 m` | [ue_bridge.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/ue_bridge.cpp), [police_driver.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp), [pursuit_director.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/pursuit_director.cpp) | `0 RPM` at `>280 m`: `49.6% -> < 2%`; `VehicleParts` pretune active `100%`; `UTURN_REV` at `>=100 kph`: `13–14% -> < 3%` |
| **Phase B: Control Consolidation & High-Speed Tuning** | Lift `ROAD_LIMIT` at `Heat >= 2`, raise `maxPursuitSpeedCmS` ceilings, smooth `|steer|` rubberbanding taper, unify Allied Avoidance / Edge CBF / Curvature-Slip caps, immediate replan bypass on `path.Clear()`, clean `SuspectLearner` & INI drift | [police_driver.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp), [pursuit_director.h](file:///C:/mtmod/mt_plugin_aioverhaul/src/pursuit_director.h), `ai_overhaul.ini` | Median closest cop at `>= 100 kph`: **`156 m -> < 65 m`**; `SteerOscillation`: `7 -> <= 1`; `UndersteerRunOff <= 3` |
| **Phase C: Selective Tier 2 Upgrades** | Speed-aware pack composition (`<= 2` Rhinos above `100 kph`), $v^2$ aero downforce, Bidirectional Corner-Grip Calibration, 7-trajectory Racing-Line MPC, Rolling Highway Funnel | [pursuit_director.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/pursuit_director.cpp), [police_driver.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/police_driver.cpp), [road_graph.cpp](file:///C:/mtmod/mt_plugin_aioverhaul/src/road_graph.cpp) | Sustained `150–185 kph` pack pursuit with coordinated highway rolling containment |
