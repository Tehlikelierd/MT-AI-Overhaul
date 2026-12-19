#include "driving_hook.h"
#ifndef AI_UNIT_TEST_BUILD
#include "../include/mt_plugin.hpp"
#include "ue_bridge.h"
#include "police_driver.h"
#include "pursuit_director.h"
#include "trace_logger.h"
#include <windows.h>
#endif
#include <cstring>

namespace ai {

VehicleCategory ClassifyVehicleFlags(const ClassificationInput& in) {
    if (!in.hasVehicle) return VehicleCategory::Unknown;
    // Player-possessed vehicles (even if driving a police car!) are NEVER taken over by PoliceAI.
    if (in.isPlayerController) return VehicleCategory::PlayerAutopilot;
    if (in.isPoliceAIController) return VehicleCategory::PoliceAI;
    if (in.isVehicleAIController && in.hasPoliceComponent) return VehicleCategory::PoliceAI;
    if (in.isVehicleAIController) return VehicleCategory::CivilianAI;
    return VehicleCategory::Unknown;
}

bool EvaluateDamageRpcBlock(const DamageRpcBlockInput& in) {
    if (in.category != VehicleCategory::PoliceAI) return false;
    switch (in.kind) {
        case DamageRpcKind::PartDamage:
            return in.newDamage > 0.0f;
        case DamageRpcKind::MulticastCondition:
            return in.condition < in.healthyConditionThreshold;
        case DamageRpcKind::ServerSetParts:
            return !in.applyingPretune;
        case DamageRpcKind::ClientSetState:
        case DamageRpcKind::GenericDamage:
            return true;
        case DamageRpcKind::SpikePadOverlap:
            return in.otherIsSpikePad;
        default:
            return false;
    }
}

void BuildAbsJump14(uint8_t out[14], uint64_t targetAddr) {
    // JMP QWORD PTR [RIP+0] ; <8-byte absolute address>
    out[0] = 0xFF;
    out[1] = 0x25;
    out[2] = 0x00;
    out[3] = 0x00;
    out[4] = 0x00;
    out[5] = 0x00;
    std::memcpy(out + 6, &targetAddr, sizeof(uint64_t));
}

void BuildTrampolineBytes(uint8_t out[29], const uint8_t origPrologue[15], uint64_t resumeAddr) {
    std::memcpy(out, origPrologue, 15);
    BuildAbsJump14(out + 15, resumeAddr);
}

#ifndef AI_UNIT_TEST_BUILD

DrivingHook& DrivingHook::Get() {
    static DrivingHook instance;
    return instance;
}

void __fastcall DrivingHook::DetourThunk(uintptr_t drivingAI, float dt) {
    auto& inst = DrivingHook::Get();
    struct InFlightGuard {
        std::atomic<int>& c;
        explicit InFlightGuard(std::atomic<int>& counter) : c(counter) {
            c.fetch_add(1, std::memory_order_acquire);
        }
        ~InFlightGuard() {
            c.fetch_sub(1, std::memory_order_release);
        }
    } guard(inst.m_inFlight);
    inst.OnDrivingAITick(drivingAI, dt);
}

bool DrivingHook::Install(bool enableCivilianSeam) {
    if (m_installed) return true;
    if (!mt::api) return false;
    m_enableCivilianSeam = enableCivilianSeam;

    auto matches = mt::find_sig(kDrivingAITickSig);
    m_sigMatches = (int)matches.size();
    if (matches.size() != 1) {
        MT_LOG("DrivingHook::Install ABORTED: signature matched %zu sites (expected 1). Game patched? Zero bytes modified.",
               matches.size());
        TraceLogger::Get().Logf("HOOK_ABORT sig_matches=%zu (expected 1)", matches.size());
        return false;
    }

    m_targetAddr = matches[0];
    if (!mt::rd(m_targetAddr, m_origBytes, kPrologueLen)) {
        MT_LOG("DrivingHook::Install FAILED: could not read original 15 bytes at %p", (void*)m_targetAddr);
        return false;
    }

    // Allocate executable trampoline (15 copied prologue bytes + 14-byte jump back to target + 15)
    m_trampolineMem = (uint8_t*)VirtualAlloc(nullptr, 64, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
    if (!m_trampolineMem) {
        MT_LOG("DrivingHook::Install FAILED: VirtualAlloc returned null");
        return false;
    }

    uint8_t trampBytes[29]{};
    BuildTrampolineBytes(trampBytes, m_origBytes, (uint64_t)(m_targetAddr + kPrologueLen));
    std::memcpy(m_trampolineMem, trampBytes, sizeof(trampBytes));
    FlushInstructionCache(GetCurrentProcess(), m_trampolineMem, sizeof(trampBytes));
    m_origFn = reinterpret_cast<DrivingAITickFn>(m_trampolineMem);

    // Arm active flag BEFORE patching so first caller sees valid state
    m_active.store(true, std::memory_order_release);

    uint8_t patch[kPrologueLen]{};
    BuildAbsJump14(patch, (uint64_t)&DrivingHook::DetourThunk);
    patch[14] = 0x90; // NOP padding for clean 15-byte instruction boundary

    if (!mt::api->patch_bytes(m_targetAddr, patch, (int)kPrologueLen)) {
        m_active.store(false, std::memory_order_release);
        MT_LOG("DrivingHook::Install FAILED: api->patch_bytes failed at %p", (void*)m_targetAddr);
        return false;
    }

    m_installed = true;
    uintptr_t rva = m_targetAddr - mt::api->module_base();
    MT_LOG("DrivingHook::Install OK (1/1 sig match) target=%p (RVA=0x%llX) trampoline=%p",
           (void*)m_targetAddr, (unsigned long long)rva, (void*)m_trampolineMem);
    TraceLogger::Get().Logf("HOOK_OK sig=1/1 target=0x%llX RVA=0x%llX",
                            (unsigned long long)m_targetAddr, (unsigned long long)rva);
    return true;
}

void DrivingHook::Uninstall() {
    m_active.store(false, std::memory_order_release);
    if (!m_installed || !m_targetAddr || !mt::api) return;
    mt::api->patch_bytes(m_targetAddr, m_origBytes, (int)kPrologueLen);
    for (int i = 0; i < 500 && m_inFlight.load(std::memory_order_acquire) > 0; ++i) {
        Sleep(1);
    }
    m_installed = false;
    MT_LOG("DrivingHook::Uninstall restored 15 original bytes at %p (inFlight=%d)",
           (void*)m_targetAddr, m_inFlight.load(std::memory_order_relaxed));
    // Intentionally keep m_trampolineMem mapped until process exit to avoid any late-return race.
}

VehicleCategory DrivingHook::ClassifyLive(uintptr_t drivingAI, uintptr_t& outVehicle, uintptr_t& outCtrl) const {
    outVehicle = 0;
    outCtrl = 0;
    const auto& off = UEBridge::Get().Offsets();
    if (!off.coreReady || !drivingAI) return VehicleCategory::Unknown;

    uintptr_t vehicle = mt::get<uintptr_t>(drivingAI + off.drivingAI_Vehicle, 0);
    outVehicle = vehicle;
    if (!vehicle) return VehicleCategory::Unknown;

    ClassificationInput in{};
    in.hasVehicle = true;

    uintptr_t ctrl = mt::get<uintptr_t>(vehicle + off.pawn_Controller, 0);
    outCtrl = ctrl;
    if (ctrl) {
        uintptr_t ctrlClass = mt::classOf(ctrl);
        if (ctrlClass) {
            if (off.cPlayerController && mt::api->is_a(ctrlClass, off.cPlayerController))
                in.isPlayerController = true;
            else if (off.cPoliceAIController && mt::api->is_a(ctrlClass, off.cPoliceAIController))
                in.isPoliceAIController = true;
            else if (off.cVehicleAIController && mt::api->is_a(ctrlClass, off.cVehicleAIController))
                in.isVehicleAIController = true;
        }
    }

    if (off.vehicle_PoliceComp >= 0) {
        in.hasPoliceComponent = (mt::get<uintptr_t>(vehicle + off.vehicle_PoliceComp, 0) != 0);
    }
    if (!in.isPlayerController && PursuitDirector::Get().IsTrackedRhino(vehicle)) {
        in.isPoliceAIController = true;
    }

    return ClassifyVehicleFlags(in);
}

void DrivingHook::RecordActiveVehicle(uintptr_t vehicle, VehicleCategory cat, uint64_t nowMs) {
    if (!vehicle) return;
    auto updateSlots = [&](auto& slots) {
        size_t emptyIdx = slots.size();
        size_t oldestIdx = 0;
        uint64_t oldestMs = UINT64_MAX;
        for (size_t i = 0; i < slots.size(); ++i) {
            if (slots[i].vehicle == vehicle) {
                slots[i].lastMs = nowMs;
                return;
            }
            if (slots[i].vehicle == 0 && emptyIdx == slots.size()) emptyIdx = i;
            if (slots[i].lastMs < oldestMs) {
                oldestMs = slots[i].lastMs;
                oldestIdx = i;
            }
        }
        size_t dst = (emptyIdx < slots.size()) ? emptyIdx : oldestIdx;
        slots[dst].vehicle = vehicle;
        slots[dst].lastMs = nowMs;
    };

    if (cat == VehicleCategory::PoliceAI) updateSlots(m_policeSlots);
    else if (cat == VehicleCategory::CivilianAI) updateSlots(m_civSlots);

    // Periodically recount active vehicles (every 250 ms) — zero heap allocs
    uint64_t prevSweep = m_lastCountSweepMs.load(std::memory_order_relaxed);
    if (nowMs - prevSweep >= 250 &&
        m_lastCountSweepMs.compare_exchange_strong(prevSweep, nowMs, std::memory_order_relaxed)) {
        int pol = 0, civ = 0;
        for (auto& s : m_policeSlots) {
            if (s.vehicle && (nowMs - s.lastMs) <= 1500) ++pol;
            else if (s.vehicle && (nowMs - s.lastMs) > 1500) s.vehicle = 0;
        }
        for (auto& s : m_civSlots) {
            if (s.vehicle && (nowMs - s.lastMs) <= 1500) ++civ;
            else if (s.vehicle && (nowMs - s.lastMs) > 1500) s.vehicle = 0;
        }
        m_activePolice.store(pol, std::memory_order_relaxed);
        m_activeCiv.store(civ, std::memory_order_relaxed);
    }
}

void DrivingHook::OnDrivingAITick(uintptr_t drivingAI, float dt) {
    if (!m_active.load(std::memory_order_acquire) || !mt::api || mt::api->stopping() ||
        !UEBridge::Get().HasWorldAuthority()) {
        if (m_origFn) m_origFn(drivingAI, dt);
        return;
    }

    uintptr_t vehicle = 0;
    uintptr_t ctrl = 0;
    VehicleCategory cat = ClassifyLive(drivingAI, vehicle, ctrl);
    uint64_t nowMs = GetTickCount64();

    switch (cat) {
        case VehicleCategory::PoliceAI: {
            m_policeTicks.fetch_add(1, std::memory_order_relaxed);
            RecordActiveVehicle(vehicle, cat, nowMs);

            // R1: Full Police AI vehicle damage immunity (dirty-only fast check + 100 ms deep sweep)
            if (UEBridge::Get().IsDamageImmunityEnabled()) {
                bool fullSweep = (nowMs - m_lastFullSweepMs) >= 100;
                if (fullSweep) m_lastFullSweepMs = nowMs;
                UEBridge::Get().EnforcePoliceDamageImmunity(vehicle, fullSweep);
            }
            if (UEBridge::Get().IsPretuneEnabled()) {
                UEBridge::Get().ApplyChassisPretuning(vehicle);
            }

            // Phase 2: Native 60 Hz C++ PolicePursuitDriver replaces vanilla DrivingAI cleanly
            // (returns false only if A/B toggled to Vanilla or bridge not ready).
            bool handled = PolicePursuitDriver::Get().TickUnit(drivingAI, vehicle, ctrl, dt);
            if (!handled && m_origFn) {
                m_origFn(drivingAI, dt);
            }

            VehicleInputSnapshot snap{};
            if (UEBridge::Get().ReadVehicleInputs(vehicle, snap)) {
                m_lastPolThrottle.store(snap.throttle, std::memory_order_relaxed);
                m_lastPolBrake.store(snap.brake, std::memory_order_relaxed);
                m_lastPolSteer.store(snap.steer, std::memory_order_relaxed);
                m_lastPolHandBrake.store(snap.handBrake, std::memory_order_relaxed);
                m_lastPolOnRoad.store(snap.onRoad, std::memory_order_relaxed);
            }
            return;
        }
        case VehicleCategory::CivilianAI: {
            m_civilianTicks.fetch_add(1, std::memory_order_relaxed);
            RecordActiveVehicle(vehicle, cat, nowMs);
            // v1: Civilian traffic runs 100% vanilla. v2 seam hooks here when m_enableCivilianSeam is true.
            if (m_origFn) m_origFn(drivingAI, dt);
            return;
        }
        case VehicleCategory::PlayerAutopilot: {
            m_autopilotTicks.fetch_add(1, std::memory_order_relaxed);
            UEBridge::Get().RestoreDamageOnPlayerVehicle(vehicle);
            if (m_origFn) m_origFn(drivingAI, dt);
            return;
        }
        default: {
            m_unknownTicks.fetch_add(1, std::memory_order_relaxed);
            if (m_origFn) m_origFn(drivingAI, dt);
            return;
        }
    }
}

HookStats DrivingHook::SnapshotStats() const {
    HookStats st{};
    st.sigMatches = m_sigMatches;
    st.targetAddr = m_targetAddr;
    st.installed = m_installed && m_active.load(std::memory_order_relaxed);
    st.policeTicks = m_policeTicks.load(std::memory_order_relaxed);
    st.civilianTicks = m_civilianTicks.load(std::memory_order_relaxed);
    st.autopilotTicks = m_autopilotTicks.load(std::memory_order_relaxed);
    st.unknownTicks = m_unknownTicks.load(std::memory_order_relaxed);
    st.activePoliceCount = m_activePolice.load(std::memory_order_relaxed);
    st.activeCivilianCount = m_activeCiv.load(std::memory_order_relaxed);
    st.lastPoliceThrottle = m_lastPolThrottle.load(std::memory_order_relaxed);
    st.lastPoliceBrake = m_lastPolBrake.load(std::memory_order_relaxed);
    st.lastPoliceSteer = m_lastPolSteer.load(std::memory_order_relaxed);
    st.lastPoliceHandBrake = m_lastPolHandBrake.load(std::memory_order_relaxed);
    st.lastPoliceOnRoad = m_lastPolOnRoad.load(std::memory_order_relaxed);
    return st;
}

int DrivingHook::CopyActiveCivVehicles(uintptr_t* outActors, int maxActors, uint64_t nowMs, uint64_t maxAgeMs) const {
    if (!outActors || maxActors <= 0) return 0;
    int written = 0;
    for (const auto& s : m_civSlots) {
        if (!s.vehicle) continue;
        if (nowMs >= s.lastMs && (nowMs - s.lastMs) > maxAgeMs) continue;
        outActors[written++] = s.vehicle;
        if (written >= maxActors) break;
    }
    return written;
}

void DrivingHook::OnWorldChanged() {
    m_policeSlots.fill(ActiveSlot{});
    m_civSlots.fill(ActiveSlot{});
    m_activePolice.store(0, std::memory_order_relaxed);
    m_activeCiv.store(0, std::memory_order_relaxed);
}

#endif // AI_UNIT_TEST_BUILD

} // namespace ai
