// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test for PowerSource.cpp property publication and stale reset.
#include "../../PowerSource.cpp"
#include <assert.h>
#include <stdio.h>

using namespace erhaipower;

static PbmState makeBattery(int32_t vbatUv, int32_t currentUa, bool online) {
    PbmState b = {};
    auto set = [&](int field, int32_t val) {
        b.value[field] = val;
        b.valid |= pagani_bm_bit(field);
    };
    set(PbmStatus, currentUa < 0 ? 1 : 2);
    set(PbmPresent, 1);
    set(PbmCapacity, 8200);
    set(PbmVoltage, vbatUv);
    set(PbmCurrent, currentUa);
    set(PbmTemperature, 3120);
    set(PbmChargeCounter, 9840000);
    set(PbmDesign, 12140000);
    set(PbmFull, 12000000);
    set(PbmUsbOnline, online ? 1 : 0);
    set(PbmUsbVoltage, 5000000);
    set(PbmUsbCurrent, 1500000);
    set(PbmUsbAdapter, 17);
    set(PbmUsbCurrentMax, 2000000);
    set(PbmUsbInputLimit, 1500000);
    return b;
}

static const OSNumber *chargerReason() {
    auto *data = dynamic_cast<const OSDictionary *>(erhaipower::published->psProperty("ChargerData"));
    return data ? dynamic_cast<const OSNumber *>(data->getObject("NotChargingReason")) : nullptr;
}

static void checkReason(uint64_t expected) {
    const OSNumber *nested = chargerReason();
    assert(nested && nested->bits() == 64 && nested->value() == expected);
}

int main() {
    IOService owner;
    Sm8750ChargeContract contract = {};
    ChargeView view;
    view.modelKnown = true;
    view.online = true;
    view.enabled = true;
    view.limitHeld = true;
    PbmState battery = makeBattery(4000000, -1500000, true);

    assert(publish(&owner, battery, contract, view, 10000));
    assert(published && published->isCharging() == false);
    const OSBoolean *full = dynamic_cast<const OSBoolean *>(published->psProperty("FullyCharged"));
    assert(full && full->getValue() == false);
    checkReason(0x01000000u);

    view.limitHeld = false;
    assert(publish(&owner, battery, contract, view, 10000));
    assert(published->isCharging() == true);
    checkReason(0);

    view.limitHeld = true;
    assert(publish(&owner, battery, contract, view, 10000));
    checkReason(0x01000000u);
    invalidate();
    const OSBoolean *valid = dynamic_cast<const OSBoolean *>(published->psProperty("TelemetryValid"));
    assert(valid && valid->getValue() == false);
    checkReason(0);

    PbmState offline = makeBattery(4000000, 1500000, false);
    view.online = false;
    view.limitHeld = true;
    assert(publish(&owner, offline, contract, view, 10000));
    assert(published->isCharging() == false);
    checkReason(0);

    // Steady-state 250 ms PPS pump polling: jitter in voltage, current, pumpMv/pumpMa and
    // firmware TTF minutes must not broadcast updateStatus(), resuming at kStatusNotifyPeriodMs
    // (60 s) or immediately on discrete state transitions.
    view.online = true;
    view.limitHeld = false;
    view.pump = true;
    view.path = PathPps;
    view.pumpMv = 8800;
    view.pumpMa = 3000;
    view.pumpW = 27;
    PbmState pps = makeBattery(4180000, -4200000, true);
    assert(publish(&owner, pps, contract, view, 20000));
    const unsigned baseUpdates = published->statusUpdates;

    // 250 ms later with jittery voltage/current/pumpMv/pumpMa: stays silent.
    pps.value[PbmVoltage] = 4185000;
    pps.value[PbmCurrent] = -4350000;
    view.pumpMv = 8820;
    view.pumpMa = 2960;
    assert(publish(&owner, pps, contract, view, 20250));
    assert(published->statusUpdates == baseUpdates);

    // Still suppressed at 59.75 s elapsed.
    assert(publish(&owner, pps, contract, view, 79750));
    assert(published->statusUpdates == baseUpdates);

    // At 60 s elapsed (kStatusNotifyPeriodMs), regular periodic updateStatus() fires.
    assert(publish(&owner, pps, contract, view, 80000));
    assert(published->statusUpdates == baseUpdates + 1);

    // Discrete SoC percent change fires immediately even 250 ms after last broadcast.
    pps.value[PbmCapacity] = 8300;
    assert(publish(&owner, pps, contract, view, 80250));
    assert(published->statusUpdates == baseUpdates + 2);

    // Pump rated wattage update (27 W -> 68 W) under unchanged adapterKind broadcasts immediately.
    view.pumpW = 68;
    assert(publish(&owner, pps, contract, view, 80500));
    assert(published->statusUpdates == baseUpdates + 3);

    // Pump delivery start/stop with unknown ratedW (pumpW == 0) under unchanged adapterKind broadcasts immediately.
    view.pumpW = 0;
    view.pumpMv = 0;
    view.pumpMa = 0;
    assert(publish(&owner, pps, contract, view, 80550));
    const unsigned pumpStopUpdates = published->statusUpdates;
    assert(pumpStopUpdates == baseUpdates + 4);
    // While view.pump && !pumpDelivering: pumpW changes stay silent, usbLimitMa changes broadcast immediately.
    view.pumpW = 68;
    assert(publish(&owner, pps, contract, view, 80560));
    assert(published->statusUpdates == pumpStopUpdates);
    pps.value[PbmUsbCurrentMax] = 1500000;
    assert(publish(&owner, pps, contract, view, 80570));
    assert(published->statusUpdates == pumpStopUpdates + 1);
    pps.value[PbmUsbCurrentMax] = 2000000;
    view.pumpW = 0;
    view.pumpMv = 8800;
    view.pumpMa = 3000;
    assert(publish(&owner, pps, contract, view, 80600));
    assert(published->statusUpdates == pumpStopUpdates + 2);
    view.pumpW = 68;
    assert(publish(&owner, pps, contract, view, 80650));
    assert(published->statusUpdates == pumpStopUpdates + 3);
    const unsigned afterPumpUpdates = published->statusUpdates;

    // TimeRemaining unknown -> known broadcasts immediately; 1-minute jitter afterwards stays silent.
    pps.value[PbmTimeToFull] = 5820;
    pps.valid |= pagani_bm_bit(PbmTimeToFull);
    assert(publish(&owner, pps, contract, view, 80750));
    assert(published->statusUpdates == afterPumpUpdates + 1);
    pps.value[PbmTimeToFull] = 5760;
    assert(publish(&owner, pps, contract, view, 81000));
    assert(published->statusUpdates == afterPumpUpdates + 1);

    // Raised 9 V path update under unchanged adapterKind broadcasts immediately.
    view.pump = false;
    view.path = PathFixed9;
    assert(publish(&owner, pps, contract, view, 81250));
    const unsigned fixedUpdates = published->statusUpdates;
    view.raised = true;
    view.mv = 9000;
    view.ma = 2000;
    assert(publish(&owner, pps, contract, view, 81500));
    assert(published->statusUpdates == fixedUpdates + 1);

    // Arrival of PbmCycles registers AppleSmartBatteryPack/Bank and broadcasts immediately.
    pps.value[PbmCycles] = 12;
    pps.valid |= pagani_bm_bit(PbmCycles);
    assert(publish(&owner, pps, contract, view, 81750));
    assert(published->statusUpdates == fixedUpdates + 2);
    assert(publish(&owner, pps, contract, view, 82000));
    assert(published->statusUpdates == fixedUpdates + 2);

    // Non-PD USB current-limit settling (500 mA -> 2000 mA) under unchanged adapterKind broadcasts immediately.
    view.raised = false;
    view.path = PathBase;
    PbmState dcp = makeBattery(4180000, -1500000, true);
    dcp.value[PbmCycles] = 12;
    dcp.valid |= pagani_bm_bit(PbmCycles);
    dcp.value[PbmUsbAdapter] = 2;
    dcp.value[PbmUsbCurrentMax] = 500000;
    assert(publish(&owner, dcp, contract, view, 82100));
    const unsigned dcpUpdates = published->statusUpdates;
    dcp.value[PbmUsbCurrentMax] = 2000000;
    assert(publish(&owner, dcp, contract, view, 82150));
    assert(published->statusUpdates == dcpUpdates + 1);

    // Restore PPS state before PD contract arrival check.
    view.path = PathPps;
    view.pump = true;
    assert(publish(&owner, pps, contract, view, 82200));
    const unsigned beforePdUpdates = published->statusUpdates;

    // PD contract arrival broadcasts contractKnown, then PPS RDO stepping during pump delivery stays silent.
    contract.status_valid = true;
    contract.connected = true;
    contract.sink = true;
    contract.pd = true;
    contract.protocol = SM8750_CONTRACT_PPS;
    contract.valid = true;
    contract.updated_ms = 82250;
    contract.mv = 9000;
    contract.ma = 3000;
    assert(publish(&owner, pps, contract, view, 82250));
    assert(published->statusUpdates == beforePdUpdates + 1);
    contract.updated_ms = 82275;
    contract.mv = 9020;
    contract.ma = 2950;
    assert(publish(&owner, pps, contract, view, 82275));
    assert(published->statusUpdates == beforePdUpdates + 1);

    // Non-pump fixed PD contract mv/ma change broadcasts immediately.
    view.pump = false;
    view.raised = false;
    view.path = PathBase;
    contract.protocol = SM8750_CONTRACT_FIXED;
    contract.updated_ms = 82300;
    contract.mv = 5000;
    contract.ma = 3000;
    assert(publish(&owner, pps, contract, view, 82300));
    const unsigned fixedPdUpdates = published->statusUpdates;
    contract.updated_ms = 82350;
    contract.mv = 9000;
    contract.ma = 2000;
    assert(publish(&owner, pps, contract, view, 82350));
    assert(published->statusUpdates == fixedPdUpdates + 1);

    // Repeated critical-level polls broadcast on entry only while kIOPMPowerEmergency still fires on repeats.
    PbmState crit = makeBattery(3500000, 1500000, false);
    crit.value[PbmCapacity] = 200;
    view.online = false;
    view.raised = false;
    view.path = PathBase;
    const unsigned emergBefore = getPMRootDomain()->notifications;
    assert(publish(&owner, crit, contract, view, 82500));
    const unsigned critUpdates = published->statusUpdates;
    assert(critUpdates == fixedPdUpdates + 2);
    assert(getPMRootDomain()->notifications == emergBefore + 1);
    assert(getPMRootDomain()->lastNotification == kIOPMPowerEmergency);
    assert(publish(&owner, crit, contract, view, 82750));
    assert(published->statusUpdates == critUpdates);
    assert(getPMRootDomain()->notifications == emergBefore + 2);

    // invalidate() resets the gate so both stale() and recovery broadcast immediately.
    invalidate();
    assert(published->statusUpdates == critUpdates + 1);
    assert(publish(&owner, crit, contract, view, 83000));
    assert(published->statusUpdates == critUpdates + 2);

    puts("PowerSource: NotChargingReason and StatusGate broadcast throttling passed");
    return 0;
}
