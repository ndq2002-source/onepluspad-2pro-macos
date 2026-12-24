// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, 751a0a12a6169c1af1d1d9f3e2b7ae2a8bd004cb
// SPDX-License-Identifier: BSD-2-Clause-Patent
// Build and run: dp-handoff in tests/host-tests.toml.
// D6 handoff model. AUX, the work loop, scanout, and IOMFB callbacks are simulated.
// DpHotplug supplies the EDID, link training, IRQ recovery, and timing admission.
#include "DpHandoffModel.h"

namespace {
using namespace sm8750dp;
using namespace sm8750dp::test;

void testDebounceAndIrqStorm()
{
  Handoff h;
  const auto panel = h.panel.framebuffer;
  CHECK(h.panel.submit(1) && h.panel.submit(2));
  const Flip panelFlip = h.panel.begin();

  h.signal(true);
  h.advance(Handoff::kDebounceMs - 1);
  CHECK(!h.probes);
  unplug(h); // bounce just before the first deadline
  h.signal(true);
  for (unsigned i = 0; i < 1024; ++i) h.signal(true, true);
  h.advance(Handoff::kDebounceMs - 1);
  CHECK(!h.probes && !h.irqReads && h.notices.empty());
  h.advance(1);
  active(h, kDpHbr2Khz, 4, 1920, 1080, 148500000);
  CHECK(h.probes == 1 && h.phyAttempts == 1 && h.edidReads == 8);

  CHECK(h.external.submit(1) && h.external.submit(2) && h.external.submit(3));
  CHECK(h.vblank(h.external.begin())); // normal completion
  const Flip old = h.external.begin();
  const std::weak_ptr<Framebuffer> retired = h.external.framebuffer;
  for (unsigned turn = 1; turn <= 3; ++turn) {
    for (unsigned i = 0; i < 1024; ++i) h.signal(true, true);
    h.run();
    CHECK(h.irqReads == turn && h.probes == 1 && h.streamStarts == 1 && !h.teardowns);
    CHECK(h.external.pending == old && h.notices.size() == 1 && h.port.lastIrq().linkHealthy);
  }

  for (unsigned i = 0; i < 1024; ++i) h.signal(true, true);
  h.signal(false, true); // HPD-low wins over the queued IRQ and the in-flight external flip
  CHECK(!h.vblank(old));
  h.run();
  parked(h);
  CHECK(h.irqReads == 3 && h.teardowns == 1 && h.notices.size() == 2 && retired.expired());
  CHECK((h.notices.back() == Notice{old.generation, false, kPanelPath, false, false, false, 0}));
  CHECK((h.external.completed == std::vector<Completion>{
      {{old.generation, 1}, true}, {old, false}, {{old.generation, 3}, false}}));
  CHECK(!h.vblank(old) && !h.external.submit(4));
  CHECK(h.panel.framebuffer == panel && h.panel.pending == panelFlip && h.panel.completed.empty());
  CHECK(h.panel.present(panelFlip) && h.panel.present(h.panel.begin()) && panel->lastSwap == 2);

  for (unsigned i = 0; i < 1024; ++i) h.signal(false, true);
  h.run();
  CHECK(h.teardowns == 1 && h.notices.size() == 2 && h.external.completed.size() == 3);
  plug(h);
  CHECK(h.external.submit(old.swap));
  const Flip fresh = h.external.begin();
  CHECK(fresh.generation != old.generation && !h.vblank(old) && h.vblank(fresh));

  // A storm with lost alignment still services one IRQ and makes one fresh link.
  h.healthy = false;
  CHECK(h.external.submit(4));
  const Flip interrupted = h.external.begin();
  for (unsigned i = 0; i < 1024; ++i) h.signal(true, true);
  h.run();
  active(h, kDpHbr2Khz, 4, 1920, 1080, 148500000);
  CHECK(h.irqReads == 4 && h.probes == 3 && h.streamStarts == 3 && h.teardowns == 2);
  CHECK(h.notices.size() == 5 && h.notices[3].generation == interrupted.generation && !h.notices[3].connected);
  CHECK((h.external.completed.back() == Completion{interrupted, false}) && !h.vblank(interrupted));
  CHECK(h.panel.framebuffer == panel && panel->lastSwap == 2 && h.panel.completed.size() == 2);
  unplug(h);
  parked(h);
}

void testTrainingUnplugAndStreamRollback()
{
  for (Pattern phase : {Pattern::Tps1, Pattern::Tps2}) {
    Handoff h;
    CHECK(h.panel.submit(1));
    const Flip panelFlip = h.panel.begin();
    h.unplugDuring = phase;
    plug(h);
    parked(h);
    CHECK(h.probes == 1 && h.edidReads == 8 && h.phyAttempts == 1 && !h.streamStarts);
    CHECK(h.trainingReads == (phase == Pattern::Tps1 ? 0u : 1u) && h.blockedAux == 2);
    CHECK(h.teardowns == 1 && h.notices.empty() && h.external.completed.empty());
    CHECK(h.panel.present(panelFlip));
    plug(h);
    active(h, kDpHbr2Khz, 4, 1920, 1080, 148500000);
    unplug(h);
    parked(h);
  }

  Handoff h;
  constexpr DpuClaims busyIntf{kPanelPath.ctl, kBothPaths.intf, kPanelPath.dsc};
  h.claims = busyIntf; // another client owns INTF0
  plug(h);
  parked(h, Hotplug::StreamFailed, busyIntf);
  unplug(h);
  h.claims = kPanelPath;
  h.failStart = true; // failure after reserving CTL1 and INTF0
  plug(h);
  parked(h, Hotplug::StreamFailed);
  CHECK(h.streamStarts == 2 && h.teardowns == 2 && h.notices.empty() && !h.registrations);
  unplug(h);
  h.failStart = false;
  plug(h);
  active(h, kDpHbr2Khz, 4, 1920, 1080, 148500000);
  unplug(h);
  parked(h);
}

void testModeAdmission()
{
  Handoff h;
  h.sinkEdid = makeEdid(kUhd60, {kCta, displayId()});
  plug(h);
  active(h, kDpHbr2Khz, 4, 3840, 2160, 594000000);
  CHECK(h.port.modes().count == 5); // duplicate UHD60 DTD and VIC share a timing
  unplug(h);

  plug(h, 4); // pin D leaves two lanes for DP
  active(h, kDpHbr2Khz, 2, 3840, 2160, 297000000);
  CHECK(h.port.modes().count == 4 && h.port.modes().modes[0].pixelHz == 241500000);
  CHECK(h.port.modes().modes[1].pixelHz == 148500000 && h.port.modes().modes[2].refresh16_16 == (24u << 16));
  CHECK(h.selected == h.port.modes().modes[3] && h.selected.refresh16_16 == (30u << 16));
  unplug(h);

  h.maxTrainedLanes = 2;
  h.maxTrainedRate = kDpHbrKhz;
  const unsigned attempts = h.phyAttempts;
  plug(h); // four lanes routed, but the sink trains at HBR on two lanes
  active(h, kDpHbrKhz, 2, 1920, 1080, 148500000);
  CHECK(h.phyAttempts == attempts + 5 && h.port.modes().count == 1);
  unplug(h);

  h.maxTrainedRate = kDpHbr2Khz;
  h.sinkEdid = makeEdid(kUhd60, {displayId(1)});
  plug(h, 4);
  active(h, kDpHbr2Khz, 2, 2560, 1440, 241500000);
  CHECK(h.port.modes().count == 1);
  unplug(h);

  const size_t notices = h.notices.size();
  const unsigned starts = h.streamStarts;
  h.sinkEdid = makeEdid(kUhd60);
  plug(h, 4);
  parked(h, Hotplug::NoMode); // preferred timing exceeds the actual budget, with no fallback
  unplug(h);
  h.maxTrainedLanes = 4;
  h.sinkEdid = makeEdid(kHd60, {kCta, displayId(2)});
  plug(h);
  parked(h, Hotplug::NoMode); // multi-tile: reject the entire SST publication, even the 1080p DTD
  CHECK(h.notices.size() == notices && h.streamStarts == starts);
}

void testDockLaneChanges()
{
  Handoff h;
  h.sinkEdid = makeEdid(kUhd60, {kCta});
  const auto panel = h.panel.framebuffer;
  for (uint8_t pin : {3, 4, 5, 6}) {
    plug(h, pin);
    const bool shared = pin == 4 || pin == 6;
    active(h, kDpHbr2Khz, shared ? 2 : 4, 3840, 2160, shared ? 297000000 : 594000000);
    CHECK(h.panel.framebuffer == panel);
    unplug(h);
    parked(h);
  }
}

void testLiveRouteChange()
{
  Handoff h;
  h.sinkEdid = makeEdid(kUhd60, {kCta});
  plug(h);
  active(h, kDpHbr2Khz, 4, 3840, 2160, 594000000);
  CHECK(h.external.submit(1));
  const Flip old = h.external.begin();
  h.signal(true, true);
  h.signal(true, false, 4);
  CHECK(!h.vblank(old));
  h.advance(Handoff::kDebounceMs);
  active(h, kDpHbr2Khz, 2, 3840, 2160, 297000000);
  CHECK(!h.irqReads && h.teardowns == 1 && h.probes == 2);
  unplug(h);
  parked(h);
}

void testDockRouteIdentity()
{
  Handoff h;
  const auto panel = h.panel.framebuffer;
  CHECK(h.panel.submit(1));
  const Flip panelFlip = h.panel.begin();
  plug(h, 4);
  CHECK(h.external.submit(1));
  const Flip old = h.external.begin();
  h.signal(true, true, 4);
  h.signal(true, false, 4, 1, kMuxUsb3Dp);
  CHECK(!h.vblank(old));
  h.advance(Handoff::kDebounceMs - 1);
  parked(h);
  h.signal(true, true, 4, 1, kMuxUsb3Dp); // repeat must not restart debounce
  h.advance(1);
  active(h, kDpHbr2Khz, 2, 1920, 1080, 148500000);
  CHECK(h.probes == 2 && h.teardowns == 1 && !h.irqReads && h.registration != old.generation);
  h.signal(true, false, 4, 1, kMuxUsb3Dp);
  h.advance(Handoff::kDebounceMs);
  CHECK(h.probes == 2 && h.teardowns == 1);

  CHECK(h.external.submit(2));
  const Flip stale = h.external.begin();
  h.signal(true, true, 4, 1, kMuxUsb3);
  h.signal(true, false, 4, 1, kMuxUsb3Dp);
  CHECK(!h.vblank(stale));
  h.run();
  parked(h);
  h.signal(true, false, 4, 1, kMuxUsb3); // cancel the pending replug
  h.advance(Handoff::kDebounceMs);
  parked(h);
  CHECK(h.probes == 2 && !h.irqReads);
  h.signal(true, false, 4, 1, kMuxUsb3Dp);
  h.advance(Handoff::kDebounceMs);
  active(h, kDpHbr2Khz, 2, 1920, 1080, 148500000);

  h.signal(true, false, 4, 2, kMuxUsb3Dp); // unknown orientation
  h.advance(Handoff::kDebounceMs);
  parked(h);
  h.power(Handoff::Sleep::System, true);
  h.power(Handoff::Sleep::System, false);
  h.advance(Handoff::kDebounceMs);
  parked(h);
  CHECK(h.probes == 3 && h.teardowns == 3);
  plug(h, 4);
  active(h, kDpHbr2Khz, 2, 1920, 1080, 148500000);
  CHECK(h.probes == 4 && h.panel.framebuffer == panel && h.panel.present(panelFlip));
  unplug(h);
  parked(h);
}

void testUsb3LaneRelease()
{
  for (uint8_t orientation : {0, 1}) {
    Handoff h;
    CHECK(!h.usb3LanesCompatible());
    // An explicit USB-only notification has no DP SVID or HPD.
    std::array<uint8_t, kNotifyBytes> usb{0x0c, 0x80, 0, 0, 2, 0, 0, 0, 0x16};
    usb[13] = orientation;
    usb[14] = kMuxUsb3;

    h.maxTrainedLanes = 2;
    h.signal(true, false, 3, orientation, kMuxDp4);
    h.advance(Handoff::kDebounceMs);
    active(h, kDpHbr2Khz, 2, 1920, 1080, 148500000);
    CHECK(!h.usb3LanesCompatible()); // trained down, still routed on four
    h.notify(decodePortEvent(usb.data(), usb.size()));
    CHECK(!h.usb3LanesCompatible() && !h.teardowns);
    h.run();
    parked(h);
    CHECK(h.usb3LanesCompatible() && h.teardowns == 1);

    h.signal(true, false, 4, orientation, kMuxUsb3Dp);
    h.advance(Handoff::kDebounceMs);
    active(h, kDpHbr2Khz, 2, 1920, 1080, 148500000);
    CHECK(h.usb3LanesCompatible());
    h.signal(true, false, 6, orientation, kMuxUsb3Dp);
    CHECK(h.usb3LanesCompatible()); // D and F share the same USB lanes
    h.signal(true, false, 6, orientation ^ 1, kMuxUsb3Dp);
    CHECK(!h.usb3LanesCompatible());
    h.signal(true, false, 4, orientation, kMuxUsb3); // contradictory DP notification
    CHECK(!h.usb3LanesCompatible());
    usb[12] = 1;
    h.notify(decodePortEvent(usb.data(), usb.size()));
    CHECK(!h.usb3LanesCompatible()); // another port cannot free this one
    usb[12] = 0;
    h.notify(decodePortEvent(usb.data(), usb.size() - 1)); // truncated event must not replace it
    CHECK(!h.usb3LanesCompatible());
    h.notify(decodePortEvent(usb.data(), usb.size()));
    CHECK(h.usb3LanesCompatible()); // same orientation keeps USB lanes
    usb[13] ^= 1;
    h.notify(decodePortEvent(usb.data(), usb.size()));
    CHECK(!h.usb3LanesCompatible() && h.teardowns == 1);
    h.run();
    parked(h);
    CHECK(h.usb3LanesCompatible() && h.teardowns == 2);
    h.power(Handoff::Sleep::System, true);
    CHECK(!h.usb3LanesCompatible());
    h.power(Handoff::Sleep::System, false);
    CHECK(h.usb3LanesCompatible());
    usb[13] = 2;
    h.notify(decodePortEvent(usb.data(), usb.size()));
    CHECK(!h.usb3LanesCompatible());
    usb[13] = orientation;
    usb[14] = kMuxTunnel;
    h.notify(decodePortEvent(usb.data(), usb.size()));
    CHECK(!h.usb3LanesCompatible());
    usb[14] = kMuxNone;
    h.notify(decodePortEvent(usb.data(), usb.size()));
    CHECK(!h.usb3LanesCompatible());
  }
}

void testUsbHostRestart()
{
  using Step = Handoff::UsbStep;
  using Sleep = Handoff::Sleep;
  Handoff h;
  plug(h, 3);
  CHECK(!h.usb3Ready() && h.hostBound);
  CHECK((h.usbSteps == std::vector{Step::Stop, Step::Configure, Step::Register}));
  h.usbSteps.clear();

  h.bindSucceeds = false;
  h.signal(true, false, 4);
  CHECK(h.usbSteps.empty() && !h.usb3Ready());
  h.run(); // old DP release consumes the notification before the next probe
  parked(h);
  CHECK(h.probes == 1 && h.teardowns == 1 && h.usb3LanesCompatible());
  CHECK(!h.hostBound && !h.usb3Ready());
  CHECK((h.usbSteps == std::vector{Step::Stop, Step::Configure, Step::Register, Step::Remove}));
  h.usbSteps.clear();
  h.run();
  CHECK(h.usbSteps.empty());
  h.advance(Handoff::kDebounceMs);
  active(h, kDpHbr2Khz, 2, 1920, 1080, 148500000);
  CHECK(h.probes == 2 && !h.usb3Ready());
  CHECK((h.usbSteps == std::vector{Step::Register, Step::Remove}));
  h.usbSteps.clear();

  h.bindSucceeds = true;
  h.run();
  CHECK(!h.usb3Ready() && h.usbSteps.empty());
  h.power(Sleep::Display, true); // release alone can finish pending USB recovery
  parked(h);
  CHECK(h.usb3Ready() && (h.usbSteps == std::vector{Step::Register}));
  h.usbSteps.clear();
  h.power(Sleep::Display, false);
  h.advance(Handoff::kDebounceMs);
  const auto generation = h.registration;
  h.signal(true, true, 4);
  h.run();
  CHECK(generation && h.registration == generation && h.irqReads == 1 && h.usbSteps.empty());

  h.signal(true, false, 3);
  h.power(Sleep::System, true);
  h.signal(true, false, 4, 1, kMuxUsb3Dp);
  h.advance(Handoff::kDebounceMs);
  parked(h);
  CHECK(h.usbSteps.empty() && !h.usb3Ready());
  h.power(Sleep::System, false);
  h.run(); // deferred work after system PM allows probing
  CHECK(h.usb3Ready() && h.probes == 3);
  CHECK((h.usbSteps == std::vector{Step::Stop, Step::Configure, Step::Register}));
  h.usbSteps.clear();
  h.advance(Handoff::kDebounceMs);
  active(h, kDpHbr2Khz, 2, 1920, 1080, 148500000);
  CHECK(h.usbSteps.empty() && h.registration != generation);

  std::array<uint8_t, kNotifyBytes> usb{0x0c, 0x80, 0, 0, 2, 0, 0, 0, 0x16};
  usb[13] = 1;
  usb[14] = kMuxUsb3;
  h.notify(decodePortEvent(usb.data(), usb.size()));
  CHECK(h.usb3LanesCompatible() && !h.usb3Ready() && h.usbSteps.empty());
  h.run();
  CHECK(h.usb3Ready() && (h.usbSteps == std::vector{Step::Stop, Step::Configure, Step::Register}));
  parked(h);
}

void testUsbDetachBaseline()
{
  using Step = Handoff::UsbStep;
  Handoff h;
  h.signal(true, false, 4, 1, kMuxUsb3Dp);
  h.advance(Handoff::kDebounceMs);
  CHECK(h.usb3Ready());
  h.usbSteps.clear();

  std::array<uint8_t, kNotifyBytes> wire{0x0c, 0x80, 0, 0, 2, 0, 0, 0, 0x16};
  wire[13] = 2; // no orientation
  wire[14] = kMuxNone;
  h.notify(decodePortEvent(wire.data(), wire.size()));
  h.run();
  parked(h);
  CHECK(!h.usb3Ready());
  CHECK((h.usbSteps == std::vector{Step::Stop, Step::Configure, Step::Register}));
  h.usbSteps.clear();

  wire[13] = 1;
  for (uint8_t mux : {kMuxUsb3, kMuxTunnel, kMuxUsb3}) {
    wire[14] = mux;
    h.notify(decodePortEvent(wire.data(), wire.size()));
    h.run();
    CHECK(h.usb3Ready() == (mux == kMuxUsb3));
    CHECK(h.usbSteps.empty());
  }
}

void testSleepAndWake()
{
  using Sleep = Handoff::Sleep;
  Handoff h;
  const auto panel = h.panel.framebuffer;
  for (Sleep domain : {Sleep::Display, Sleep::System}) {
    h.sinkEdid = makeEdid(kHd60, {kCta});
    plug(h);
    active(h, kDpHbr2Khz, 4, 1920, 1080, 148500000); // admitted base DTD stays preferred over UHD
    CHECK(h.panel.submit(1) && h.external.submit(1) && h.external.submit(2));
    const Flip panelFlip = h.panel.begin();
    const Flip stale = h.external.begin();
    const std::weak_ptr<Framebuffer> retired = h.external.framebuffer;
    const size_t completions = h.external.completed.size();
    h.signal(true, true); // sleep must cancel the pending IRQ
    h.power(domain, true);
    parked(h);
    CHECK(retired.expired() && !h.vblank(stale));
    CHECK((h.notices.back() == Notice{stale.generation, false, kPanelPath, false, false, false, 0}));
    CHECK(h.external.completed.size() == completions + 2);
    CHECK((h.external.completed[completions] == Completion{stale, false}));
    CHECK((h.external.completed.back() == Completion{{stale.generation, 2}, false}));

    const unsigned probes = h.probes, reads = h.edidReads, teardowns = h.teardowns;
    const size_t notices = h.notices.size();
    h.power(Sleep::System, true);
    h.advance(5 * Handoff::kDebounceMs);
    CHECK(h.teardowns == teardowns && h.notices.size() == notices && !h.irqReads);
    if (domain == Sleep::Display) {
      h.power(Sleep::Display, false); // system sleep is still holding the link down
      h.advance(2 * Handoff::kDebounceMs);
      CHECK(h.probes == probes);
    }
    h.sinkEdid = makeEdid(kUhd60, {displayId()});
    h.signal(true, true, 4); // current pin assignment can change while asleep
    h.power(Sleep::System, false);
    h.advance(Handoff::kDebounceMs - 1);
    CHECK(h.probes == probes && h.edidReads == reads && h.notices.size() == notices);
    h.advance(1);
    active(h, kDpHbr2Khz, 2, 2560, 1440, 241500000);
    CHECK(h.probes == probes + 1 && h.edidReads == reads + 16 && !h.irqReads);
    CHECK(h.external.submit(stale.swap));
    const Flip fresh = h.external.begin();
    CHECK(fresh.generation != stale.generation && !h.vblank(stale) && h.vblank(fresh));
    CHECK(h.panel.framebuffer == panel && h.panel.present(panelFlip));
    unplug(h);
    parked(h);
  }

  h.signal(true);
  h.advance(Handoff::kDebounceMs - 1);
  h.power(Sleep::System, true); // sleep cancels a pending plug, too
  h.advance(1);
  h.signal(false, true);
  const unsigned probes = h.probes;
  h.power(Sleep::System, false);
  h.advance(2 * Handoff::kDebounceMs);
  parked(h);
  CHECK(h.probes == probes);

  plug(h);
  h.power(Sleep::Display, true);
  const size_t notices = h.notices.size();
  h.sinkEdid[127] ^= 1; // fresh EDID is corrupt, so the old mode must not reappear
  h.power(Sleep::Display, false);
  h.advance(Handoff::kDebounceMs);
  parked(h, Hotplug::BadEdid);
  CHECK(h.probes == probes + 2 && h.notices.size() == notices);
}
} // namespace

int main()
{
  testDebounceAndIrqStorm();
  testTrainingUnplugAndStreamRollback();
  testModeAdmission();
  testDockLaneChanges();
  testLiveRouteChange();
  testDockRouteIdentity();
  testUsb3LaneRelease();
  testUsbHostRestart();
  testUsbDetachBaseline();
  testSleepAndWake();
  std::puts("Sm8750Dp D6 handoff host tests: passed");
}
