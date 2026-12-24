// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstring>
#include <map>
#include "UsbDpCombo.h"

using namespace sm8750usbhost;
using namespace sm8750hw;
constexpr uint64_t op = kXhci + 0x20;

struct Model {
  std::map<uint64_t, uint32_t> m{
    {kGcc + kGccUsb3PhyGdsc, 0xfa222800}, {kGcc + kGccUsb3PhyGdsc + kGdscCfgOff, kGdscPowerUpComplete},
    {kGcc + kGccUsb30MockUtmi, 1}, {kGcc + kGccUsb3PhyAux, 1}, {kGcc + kGccUsb3PhyComAux, 1},
    {kGcc + kGccUsb3PhyPipe, 1}, {kTcsrUsb3ClkRef, 1}, {kDwc3 + kGctl, 1 << kGctlPrtcapShift},
    {kQscratch + kQsGeneralCfg, kQsPipeUtmiClkSel | kQsPipe3PhystatusSw},
    {op + kOpUsbSts, 1}, {kQmp, 0x01010101}, {kQmp + kDpComTypec, 0x03030303},
    {kQmp + kPcs + kPcsStart, 0x03030303}, {kQmp + kPcs + kPcsStatus1, 0x86868686}
  };
  unsigned writes = 0, revoke = 0, elapsed = 0, drop = 0;
  bool forbidCombo = false, stuck = false, lost = false, masked = true;
  bool current(uint64_t r) { return r == 1 && (!revoke || writes < revoke); }
  bool glueClocked() { return true; }
  void delayUs(unsigned us) { elapsed += us; }
  uint32_t rd(uint64_t a) {
    if (a >= kQmp && a < kQmp + kQmpBytes)
      assert(!m[kGcc + kUsbPhyBcr] && !m[kGcc + kComboBcr]);
    return m[a];
  }
  void wr(uint64_t a, uint32_t v) {
    assert(!forbidCombo || a != kGcc + kComboBcr);
    if (++writes == drop) return;
    if (a >= kQmp && a < kQmp + kQmpBytes) {
      assert(!m[kGcc + kUsbPhyBcr] && !m[kGcc + kComboBcr] && m[kTcsrUsb3ClkRef]);
      if (a == kQmp + kDpComResetOvrd) {
        assert((v & 0xf0) == (m[a] & 0xf0));
        if (masked) v &= 0xf;
      }
      m[a] = (v & 255) * 0x01010101u;
    } else {
      assert(a == kGcc + kUsbPhyBcr || a == kGcc + kComboBcr);
      if (lost && v) m[kTcsrUsb3ClkRef] = 0;
      if (!(stuck && !v)) m[a] = v;
    }
  }
};

struct Display {
  unsigned releases = 0;
  bool running = false, deny = false;
  void release() { ++releases; }
  int callPlatformFunction(const char *name, bool, void *, void *, void *, void *)
  {
    const bool start = !std::strcmp(name, sm8750dp::kHostReadyFunction);
    assert(start || !std::strcmp(name, sm8750dp::kParkFunction));
    assert(start != running);
    if (deny) return 1;
    running = start;
    return 0;
  }
};

static void handoff(sm8750dp::DpRoute r)
{
  DockDisplay<Display> dock;
  Display dp;
  r.port.hpd = true;
  Display *service = nullptr;
  unsigned calls = 0;
  auto lookup = [&] { ++calls; return service; };
  dock.ready(lookup);
  service = &dp;
  assert(dock.park() && !r.canStream(dp.running));
  dp.deny = true;
  dock.ready(lookup);
  assert(!dock.port && dp.releases == 1 && !r.canStream(dp.running));
  dp.deny = false;
  dock.ready(lookup);
  assert(r.canStream(dp.running));
  r.port.hpd = false;
  assert(!r.resume());
  assert(!r.canStream(dp.running));
  r.port.hpd = true;
  dock.ready(lookup);
  assert(calls == 3);
  const auto token = r.sink;
  assert(r.resume() && !r.currentSink(token));
  assert(!r.currentSink(1) && r.canStream(dp.running));
  r.verified = false;
  assert(!r.resume());
  assert(!r.canStream(dp.running));
  r.verified = true;
  dp.deny = true;
  assert(!dock.park() && dock.port == &dp && dp.releases == 1);
  dp.deny = false;
  assert(dock.park() && !r.canStream(dp.running) && dp.releases == 2);
  dock.ready(lookup);
  assert(r.canStream(dp.running) && dock.park() && dp.releases == 3);
}

int main()
{
  sm8750dp::DpRoute r;
  r.route = r.sink = 1;
  r.verified = r.port.dp = r.port.attached = true;
  r.port.pin = 4;
  r.port.mux = sm8750dp::kMuxUsb3Dp;
  r.port.orientation = 0;
  handoff(r);
  for (unsigned pin : {3u, 5u}) for (unsigned flip : {0u, 1u}) {
    auto four = r;
    four.port.pin = pin;
    four.port.orientation = flip;
    four.port.hpd = true;
    assert(!four.canStream(true));
    four.port.mux = sm8750dp::kMuxDp4;
    assert(four.canStream(true) && four.resume());
    Model bus;
    ComboOwner lease;
    ParkedPhy<Model> phy{bus, op};
    assert(phy.change(lease, four) && lease.installedMode == kPhyModeDp);
    assert(bus.m[kQmp] == 0x02020202 && !(bus.m[kQmp + kPcs + kPcsStart] & 3));
    assert(bus.m[kQmp + kDpComTypec] == (2 + flip) * 0x01010101u);
    assert(sm8750dp::comboMatches(phy, kDpComResetOvrd, sm8750dp::allReset, sm8750dp::usb3Reset));
    const auto writes = bus.writes;
    assert(phy.change(lease, {}) && !lease.installed && bus.m[kQmp] == 0x01010101);
    for (unsigned i = 1; i <= writes; ++i) {
      bus = {};
      bus.revoke = i;
      assert(phy.change(lease, four) && !lease.installed && bus.m[kQmp] == 0x01010101);
    }
  }
  constexpr auto usb = kGcc + kUsbPhyBcr, combo = kGcc + kComboBcr;
  for (bool four : {false, true}) for (unsigned flip : {0u, 1u}) {
    auto cold = r;
    cold.port.orientation = flip;
    if (four) { cold.port.pin = 3; cold.port.mux = sm8750dp::kMuxDp4; }
    Model bus;
    bus.m[usb] = bus.m[combo] = 1;
    bus.m[kQmp + kPcs + kPcsStart] = 0;
    ComboOwner lease;
    ParkedPhy<Model> phy{bus, op};
    assert(phy.change(lease, cold) && lease.installed == 2 + flip && phy.released());
    const auto writes = bus.writes;
    assert(phy.change(lease, {}) && !lease.installed && bus.m[usb] == 1 && bus.m[combo] == 1);
    for (unsigned i = 1; i <= writes; ++i) {
      bus = {};
      bus.m[usb] = bus.m[combo] = 1;
      bus.m[kQmp + kPcs + kPcsStart] = 0;
      bus.revoke = i;
      assert(phy.change(lease, cold) && !lease.installed && bus.m[usb] == 1 && bus.m[combo] == 1);
    }
  }
  for (unsigned edge : {1u, 2u}) {
    Model bus;
    ComboOwner lease;
    ParkedPhy<Model> phy{bus, op};
    bus.m[usb] = bus.m[combo] = 1;
    bus.drop = edge;
    assert(phy.change(lease, r) && !lease.installed && bus.m[usb] == 1 && bus.m[combo] == 1);
    assert(phy.change(lease, r) && lease.cold && phy.released());
    bus.drop = bus.writes + edge;
    assert(!phy.change(lease, {}) && lease.installed);
  }
  // Permanent boot leaves only USB3 PHY in reset. No common BCR writes.
  for (bool four : {false, true}) for (unsigned flip : {0u, 1u}) {
    auto route = r;
    route.port.orientation = flip;
    if (four) { route.port.pin = 3; route.port.mux = sm8750dp::kMuxDp4; }
    Model initial;
    initial.m[usb] = 1;
    initial.m[combo] = 0;
    initial.m[kQmp + kPcs + kPcsStart] = 0;
    if (four) initial.m[kQmp] = 0;
    if (!flip) initial.m[kQmp + kDpComTypec] = 0;
    initial.m[kQmp + kDpComResetOvrd] = 0x03030303;
    initial.m[kQmp + kDpComSwi] = 0x02020202;
    initial.m[kQmp + kDpComSwReset] = 0x01010101;
    initial.m[kQmp + kDpComPowerDown] = 0;
    initial.forbidCombo = true;
    Model bus = initial;
    ComboOwner lease;
    ParkedPhy<Model> phy{bus, op};
    auto restored = [&] {
      assert(!lease.installed && bus.m[usb] == 1 && !bus.m[combo]);
      for (auto off : {kDpComTypec, kDpComPhyMode, kDpComResetOvrd, kDpComSwi, kDpComSwReset, kDpComPowerDown})
        assert(bus.m[kQmp + off] == initial.m[kQmp + off]);
    };
    assert(phy.change(lease, route) && lease.installed == 2 + flip && phy.released());
    auto writes = bus.writes;
    assert(phy.change(lease, {}));
    restored();
    const auto total = bus.writes;
    for (unsigned i = 1; i <= writes; ++i) {
      bus = initial;
      bus.revoke = i;
      assert(phy.change(lease, route));
      restored();
    }
    for (unsigned i = writes + 1; i <= total; ++i) {
      bus = initial;
      lease = {};
      assert(phy.change(lease, route) && lease.installed);
      bus.drop = i;
      if (phy.change(lease, {})) restored();
      else assert(lease.installed);
    }
    for (auto unknown : {0x03030303u, 0x04040404u, UINT32_MAX}) {
      bus = initial;
      lease = {};
      bus.m[kQmp] = unknown;
      assert(phy.change(lease, route) && !lease.installed && bus.writes == 2 && bus.m[usb] == 1);
    }
    bus = initial;
    bus.m[op + kOpUsbCmd] = kUsbCmdRun;
    assert(phy.change(lease, route) && !bus.writes && !lease.installed);
    bus = initial;
    bus.m[kQmp + kDpComTypec] = 0x04040404;
    assert(phy.change(lease, route) && !lease.installed && bus.writes == 2);
    bus = initial;
    bus.drop = 1;
    assert(phy.change(lease, route));
    restored();
  }
  {
    Model bus;
    ComboOwner lease;
    ParkedPhy<Model> phy{bus, op};
    bus.m[combo] = 1;
    assert(phy.change(lease, r) && !lease.installed && !bus.writes);
  }
  ComboOwner owner;
  Model h;
  ParkedPhy<Model> p{h, op};
  h.m[op + kOpUsbCmd] = kUsbCmdRun;
  assert(p.change(owner, r) && !h.writes && !owner.installed);
  h = {};
  for (auto a : {op + kOpUsbCmd, op + kOpUsbSts, kGcc + kUsbPhyBcr, kGcc + kGccUsb30MockUtmi,
                 kTcsrUsb3ClkRef, kQscratch + kQsGeneralCfg, kQmp}) {
    const auto saved = h.m[a];
    h.m[a] = UINT32_MAX;
    assert(p.change(owner, r) && !h.writes);
    h.m[a] = saved;
  }
  r.verified = false;
  assert(p.change(owner, r) && !h.writes);
  r.pending = r.port.hpd = true;
  assert(r.parkedDp() && !r.verifiedDp() && !r.canStream(true));
  r.restoreNeeded = true;
  assert(!r.parkedDp() && p.change(owner, r) && !h.writes);
  r.restoreNeeded = false;
  h.m[op + kOpUsbCmd] = kUsbCmdRun;
  assert(p.change(owner, r) && !h.writes);
  h = {};
  assert(p.change(owner, r) && owner.installed == 2 && !r.canStream(true));
  auto failed = r;
  failed.complete(1, -5);
  assert(!failed.parkedDp() && !failed.canStream(true));
  r.complete(1, 0);
  assert(r.canStream(true));
  assert(p.change(owner, {}) && !owner.installed);
  h = {};
  r.port.hpd = false;
  assert(!r.currentSink(1) && p.change(owner, r) && owner.installed == 2);
  const auto count = h.writes;
  assert(count > 100 && h.m[kQmp] == 0x03030303 && h.m[kQmp + kDpComResetOvrd] == 0);
  r.port.hpd = true;
  assert(r.currentSink(1));
  assert(p.change(owner, {}) && !owner.installed && h.m[kQmp] == 0x01010101);
  assert(h.m[kQmp + kDpComResetOvrd] == 0x03030303);
  h.masked = false;
  h.m[kQmp + kDpComResetOvrd] = 0x30303030;
  r.port.orientation = 1;
  assert(p.change(owner, r) && owner.installed == 3 && p.change(owner, {}));
  assert(h.m[kQmp + kDpComResetOvrd] == 0x33333333);
  h = {};
  h.m[kQmp] = 4;
  assert(p.change(owner, r) && !h.writes);
  for (bool pending : {true, false}) for (unsigned i = 1; i <= count; ++i) {
    r.pending = pending;
    r.verified = !pending;
    h = {};
    h.revoke = i;
    assert(p.change(owner, r) && !owner.installed && p.released());
    assert(h.m[kQmp] == 0x01010101 && h.m[kQmp + kPcs + kPcsStart] == 0x03030303);
  }
  h = {};
  h.lost = true;
  assert(!p.change(owner, r) && p.released());
  h = {};
  h.stuck = true;
  assert(!p.change(owner, r) && !p.released());
  h = {};
  h.m[kQmp + kPcs + kPcsStatus1] = kPcsPhyStatus;
  assert(!p.change(owner, r) && h.elapsed == 20000);
}
