// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for WCD939x-USBSS DisplayPort AUX / SBU switching, settling timing,
// SUPERVOOC mutual exclusion, and mid-sequence I2C error rollback.
#include <cstdio>
#include <cstdlib>
#include <map>
#include <vector>
#include "UsbssSwitch.h"
#include "DpRoute.h"

namespace {

using namespace erhaipump::usbss;

struct MockUsbss {
    std::map<uint16_t, uint8_t> regs;
    std::vector<uint32_t> delays;
    std::vector<std::pair<uint16_t, uint8_t>> writes;
    int failOnWriteIndex = -1;
    int failOnReadReg = -1;
    int failErr = -5;  // -EIO
    int writeCount = 0;
    int corruptReadback = -1, lostWrite = -1;

    MockUsbss()
    {
        // Boot state: USB routed to SoC, RCO_EN enabled in kUsbSsCntl, spare bits set to test RMW.
        regs[kSwitchEnable] = kSwitchDpdmOn;
        regs[kSwitchSelect0] = kSelectSoc;
        regs[kSwitchSelect1] = 0xfe;
        regs[kUsbSsCntl] = kUsbSsUsbModeFull;
        regs[kRegSbu1] = 0xa0;
        regs[kRegSbu2] = 0x50;
        regs[kRegEqualizer1] = 0x05;
        regs[kRegAudioFsmStart] = 0x40;
        regs[kRegDpCtrl0] = 0x13;
        regs[kRegDpCtrl1] = 0xb0;
    }

    void clearTrace()
    {
        delays.clear();
        writes.clear();
        failOnWriteIndex = -1;
        failOnReadReg = -1;
        writeCount = 0;
    }

    UsbssIo io()
    {
        return {this,
            [](void *ctx, uint16_t reg, uint8_t *value) -> int {
                auto *m = static_cast<MockUsbss *>(ctx);
                if (m->failOnReadReg >= 0 && int(reg) == m->failOnReadReg) return m->failErr;
                auto it = m->regs.find(reg);
                *value = it == m->regs.end() ? 0 : it->second;
                if (m->delays.size() == 2 && reg == m->corruptReadback) *value ^= 0xff;
                return 0;
            },
            [](void *ctx, uint16_t reg, uint8_t value) -> int {
                auto *m = static_cast<MockUsbss *>(ctx);
                const int idx = m->writeCount++;
                if (m->failOnWriteIndex >= 0 && idx == m->failOnWriteIndex) return m->failErr;
                if (reg == m->lostWrite && m->writeCount >= 2) return 0;
                m->regs[reg] = value;
                m->writes.push_back({reg, value});
                return 0;
            },
            [](void *ctx, uint32_t us) {
                static_cast<MockUsbss *>(ctx)->delays.push_back(us);
            }};
    }

    bool matchesDpPlan(bool dp, bool usb, unsigned orientation) const
    {
        const sm8750dp::WcdPlan plan = sm8750dp::wcdPlan(dp, usb, orientation);
        return sm8750dp::wcdMatches(plan, [&](uint16_t reg, uint8_t &val) {
            auto it = regs.find(reg);
            val = it == regs.end() ? 0 : it->second;
            return true;
        });
    }
};

static int gFailures = 0;

static void check(bool cond, const char *msg)
{
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++gFailures;
    }
}

static void testNormalToDpAndBack()
{
    MockUsbss m;
    // 1. 4-lane DP, normal orientation (dp=true, usb=true, orientation=0)
    check(applyDpMode(m.io(), true, true, 0, false) == 0, "4-lane DP normal succeeds");
    check(m.delays.size() == 2 && m.delays[0] == 35 && m.delays[1] == 15, "settling delays 35us off / 15us on");
    check(m.matchesDpPlan(true, true, 0), "4-lane DP normal matches Sm8750Dp wcdPlan");
    check(m.regs[kSwitchEnable] == 0xf8, "4-lane DP preserves D+/D-");
    check(m.regs[kSwitchSelect0] == 0x54, "4-lane DP normal selects SBU normal");
    check((m.regs[kUsbSsCntl] & 0x08) == 0x08, "RCO_EN preserved in kUsbSsCntl");
    check((m.regs[kRegSbu1] & 0xf7) == 0xa0 && (m.regs[kRegSbu2] & 0xf7) == 0x50, "RMW preserves SBU spare bits");
    check((m.regs[kRegAudioFsmStart] & 0xff) == 0x41, "AUDIO_FSM_START (0x433 bit 0) triggered preserving upper bits");
    check((m.regs[kSwitchSelect1] & 0xfe) == 0xfe, "RMW preserves kSwitchSelect1 upper bits");

    // 1b. Idempotent re-notification in same DP state performs zero writes and zero delays
    m.clearTrace();
    check(applyDpMode(m.io(), true, true, 0, false) == 0, "idempotent DP re-notification succeeds");
    check(m.writes.empty() && m.delays.empty(), "idempotent DP re-notification performs zero writes/delays");

    // 2. 2-lane DP + USB3, flipped orientation (dp=true, usb=true, orientation=1)
    m.clearTrace();
    check(applyDpMode(m.io(), true, true, 1, false) == 0, "2-lane DP + USB flipped succeeds");
    check(m.delays.size() == 2 && m.delays[0] == 35 && m.delays[1] == 15, "2-lane DP settling delays 35us / 15us");
    check(m.matchesDpPlan(true, true, 1), "2-lane DP + USB flipped matches Sm8750Dp wcdPlan");
    check(m.regs[kSwitchEnable] == 0xf8, "2-lane DP + USB sets DEVICE_ENABLE | DPDM | DP_AUX");
    check(m.regs[kSwitchSelect0] == 0x94, "2-lane DP + USB flipped selects SoC + SBU reverse");

    // 3. Return to normal USB-only mode (dp=false, usb=true, orientation=0)
    m.clearTrace();
    check(applyDpMode(m.io(), false, true, 0, false) == 0, "restore normal USB succeeds");
    check(m.delays.size() == 2 && m.delays[0] == 35 && m.delays[1] == 15, "restore USB settling delays 35us / 15us");
    check(m.matchesDpPlan(false, true, 0), "normal USB matches Sm8750Dp wcdPlan");
    check(m.regs[kSwitchEnable] == kSwitchDpdmOn, "normal USB restores kSwitchDpdmOn");
    check(m.regs[kSwitchSelect0] == kSelectSoc, "normal USB restores kSelectSoc");
}

static void testSupervoocMutualExclusion()
{
    for (auto reg : {kSwitchEnable, kSwitchSelect0, kUsbSsCntl}) {
        MockUsbss m;
        m.regs[kUsbSsCntl] = 0x1d; // standby
        m.lostWrite = reg;
        check(routeDpdm(m.io(), true) == kErrIo, "lost charge-route write must not arm PHY");
    }
    // Case A: DP holds switch -> SUPERVOOC routeDpdm(true) refused with -EBUSY; routeDpdm(false) is no-op.
    {
        MockUsbss m;
        check(applyDpMode(m.io(), true, true, 0, false) == 0, "enter DP + USB");
        m.clearTrace();
        check(routeDpdm(m.io(), true) == kErrBusy, "routeDpdm(true) refused while DP holds switch");
        check(m.writes.empty(), "refused routeDpdm(true) performs zero writes");
        check(routeDpdm(m.io(), false) == 0, "routeDpdm(false) while DP holds switch returns 0");
        check(m.writes.empty(), "routeDpdm(false) while DP holds switch writes nothing");
    }

    // Case B: SUPERVOOC session active flag -> applyDpMode(dp=true) refused with -EBUSY, zero writes.
    {
        MockUsbss m;
        m.clearTrace();
        check(applyDpMode(m.io(), true, false, 0, true) == kErrBusy, "DP refused while supervoocActive=true");
        check(m.writes.empty() && m.delays.empty(), "refused DP performs zero writes and zero delays");
        check(applyDpMode(m.io(), false, true, 0, true) == kErrBusy, "non-DP reset refused while supervoocActive=true");
        check(m.writes.empty(), "refused non-DP reset does not disturb active SUPERVOOC");
    }

    // Case C: Hardware registers show pump routed (0x28) even if flag is stale -> refused with -EBUSY.
    {
        MockUsbss m;
        check(routeDpdm(m.io(), true) == 0, "SUPERVOOC routes D+/D- to pump");
        check(m.regs[kSwitchSelect0] == kSelectPump, "D+/D- routed to pump");
        m.clearTrace();
        check(applyDpMode(m.io(), true, true, 0, false) == kErrBusy, "DP refused when registers show pump routed");
        check(m.writes.empty(), "pump-routed refusal performs zero writes");
        // After SUPERVOOC releases back to SoC, DP succeeds again.
        check(routeDpdm(m.io(), false) == 0, "SUPERVOOC returns D+/D- to SoC");
        check(applyDpMode(m.io(), true, true, 1, false) == 0, "DP succeeds after SUPERVOOC release");
        check(m.matchesDpPlan(true, true, 1), "DP reverse matches wcdPlan after release");
    }
}

static void testErrorAndRollbackPaths()
{
    // Invalid orientation rejected before touching I2C.
    {
        MockUsbss m;
        check(applyDpMode(m.io(), true, false, 2, false) == kErrInval, "orientation 2 rejected with -EINVAL");
        check(m.writes.empty() && m.delays.empty(), "invalid orientation performs zero I2C writes");
    }

    // Read error during initial status probe returns error cleanly without writes.
    {
        MockUsbss m;
        m.failOnReadReg = kSwitchEnable;
        check(applyDpMode(m.io(), true, true, 0, false) == -5, "initial read error propagated");
        check(m.writes.empty(), "initial read error performs zero writes");
    }

    // Mid-sequence write failure triggers rollback to safe SoC USB-only routing.
    {
        MockUsbss m;
        // Write 0 opens switches (0x403=0x80), write 8 is after 35us off delay -> fail write 8, allow rollback writes after.
        m.failOnWriteIndex = 8;
        check(applyDpMode(m.io(), true, true, 0, false) == -5, "mid-sequence write error propagated");
        check(m.regs[kSwitchEnable] == kSwitchDpdmOn, "rollback restores kSwitchDpdmOn");
        check(m.regs[kSwitchSelect0] == kSelectSoc, "rollback restores kSelectSoc");
        check((m.regs[kUsbSsCntl] & kUsbSsModeMask) == kUsbSsModeUsb, "rollback restores USB mode");
        check(m.delays.size() >= 3 && m.delays.back() == 15, "rollback applies 35us off / 15us on settling");
    }
}

static void testRouteLifetime()
{
    using namespace sm8750dp;
    {
        MockUsbss bus;
        SbuOwner owner;
        check(owner.apply(bus.io(), true, 0, true) == kErrBusy, "charge denies claim");
        check(!owner.apply(bus.io(), false, 0, false) && bus.writes.empty(), "unowned detach leaves USB alone");
        check(!owner.apply(bus.io(), true, 0, false), "claim");
        bus.failOnReadReg = kSwitchEnable;
        check(owner.apply(bus.io(), false, 0, false) == -5 && owner.restoreNeeded, "failed park retains obligation");
        bus.clearTrace();
        check(!owner.apply(bus.io(), false, 0, false) && !owner.restoreNeeded, "resume restores USB");
        bus.clearTrace();
        check(!owner.apply(bus.io(), false, 0, false) && bus.writes.empty(), "second park leaves USB alone");
    }
    for (auto reg : {kSwitchEnable, kSwitchSelect0, kUsbSsCntl, kRegDpCtrl1, kRegDpCtrl0}) {
        MockUsbss m;
        m.corruptReadback = reg;
        check(applyDpMode(m.io(), true, true, 0, false) == kErrIo, "inconsistent readback refused");
        check(m.regs[kSwitchEnable] == 0x98 && m.regs[kSwitchSelect0] == 0x14, "restore USB after mismatch");
    }
    MockUsbss m;
    check(!applyDpMode(m.io(), true, true, 0, false), "initial DP");
    m.clearTrace();
    m.regs[kRegDpCtrl0] = 0;
    check(applyDpMode(m.io(), true, true, 0, false) == kErrIo && m.writes.empty(), "fast path verifies AUX");

    uint8_t wire[32] = {0x0c, 0x80, 0, 0, 2, 0, 0, 0, 0x16, 0, 1, 0xff, 0, 0, 3};
    wire[20] = 0x44;
    DpRoute route;
    for (unsigned port = 1; port <= 2; ++port) {
        wire[12] = port;
        check(!route.update(decodePortEvent(wire, 32), 1), "ignore unrelated port");
    }
    wire[12] = 0;
    check(!route.update(decodePortEvent(wire, 31), 1), "short PAN");
    wire[13] = 2;
    check(!route.update(decodePortEvent(wire, 32), 1), "no orientation");
    wire[13] = 0;
    wire[10] = 0;
    check(!route.update(decodePortEvent(wire, 32), 1), "wrong SVID");
    wire[10] = 1;
    auto e = decodePortEvent(wire, 32);
    for (unsigned i = 0; i < 1000; ++i) {
        e.orientation = i & 1;
        e.mux = 3;
        check(route.update(e, 1), "dock inserted");
        const auto old = route.route;
        check(!route.currentSink(route.sink), "no admission before readback");
        e.orientation ^= 1;
        check(route.update(e, 1), "orientation changed while pending");
        route.complete(old, 0);
        check(!route.verified && route.pending, "discard obsolete completion");
        route.complete(route.route, 0);
        auto token = route.sink;
        check(route.currentSink(token), "verified attachment");
        e.irq = true;
        check(!route.update(e, 1) && route.currentSink(token), "IRQ keeps route");
        e.irq = false;
        e.hpd = false;
        check(!route.update(e, 1) && route.verified && !route.currentSink(token), "HDMI alone unplugged");
        e.hpd = true;
        check(!route.update(e, 1) && !route.currentSink(token), "no old EDID on replug");
        route.complete(route.route, kErrBusy);
        check(!route.verified && route.update(e, 1), "fresh notification after sleep");
        const auto awake = route.route;
        e.mux = 0;
        check(route.update(e, 1), "dock unplugged");
        route.complete(awake, 0);
        check(!route.verified && route.pending, "late success cannot re-enable DP");
        route.complete(route.route, 0);
        route.complete(route.route, kErrBusy);
        check(!route.update(e, 1), "historical DP never owns an unrelated USB notification");
    }
}

}  // namespace

int main()
{
    testRouteLifetime();
    testNormalToDpAndBack();
    testSupervoocMutualExclusion();
    testErrorAndRollbackPaths();
    if (gFailures) return 1;
    std::printf("pump-usbss: ok\n");
    return 0;
}
