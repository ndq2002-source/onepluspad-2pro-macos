// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <IOKit/IOLocks.h>
#include <Sm8750Irq.h>
#include "DpAuxSession.h"
#include "../display/Sm8750Dpu/DpuSurvey.h"
#include "../usb/Sm8750Dwc3/Sm8750UsbHw.h"

namespace sm8750dp {

// Both providers and the port service are resident. Never replace a
// provider underneath a child IRQ or an outstanding combo clock loan.
struct AuxProvider {
  IOService *service = nullptr;

  bool find(const char *name)
  {
    if (service) return true;
    auto *match = IOService::serviceMatching(name);
    if (!match) return false;
    service = IOService::copyMatchingService(match);
    match->release();
    return service != nullptr;
  }
  IOReturn callPlatformFunction(const char *name, bool wait, void *p, void *, void *, void *)
  {
    return service->callPlatformFunction(name, wait, p, nullptr, nullptr, nullptr);
  }
};

struct AuxSpinGuard {
  IOSimpleLock *lock;
  IOInterruptState saved;
  explicit AuxSpinGuard(IOSimpleLock *l) : lock(l), saved(IOSimpleLockLockDisableInterrupt(l)) {}
  ~AuxSpinGuard() { IOSimpleLockUnlockEnableInterrupt(lock, saved); }
  AuxSpinGuard(const AuxSpinGuard &) = delete;
};

struct AuxBus {
  AuxProvider dpu, usb;
  IOSimpleLock *irq = nullptr, *aux = nullptr;
  IOLock *requests = nullptr;
  struct Request {
    IOLock *lock;
    explicit Request(IOLock *l) : lock(l) { IOLockLock(lock); }
    ~Request() { IOLockUnlock(lock); }
    Request(const Request &) = delete;
  };
  Request lockRequests() { return Request(requests); }
  AuxSpinGuard lockIrq() { return AuxSpinGuard(irq); }
  AuxSpinGuard lockAux() { return AuxSpinGuard(aux); }

  sm8750irq::Waiter waiter{};
  uint32_t seen = 0;
  void armAuxWait() { seen = waiter.now(); }
  void signalAuxIrq() { waiter.kick(); }
  template <class Done> void waitAuxIrq(unsigned ms, Done done)
  {
    // A preceding completion can kick after the next arm. Only the
    // current command's completion counts, under one deadline.
    const auto deadline = sm8750irq::nowMs() + ms;
    while (!done()) {
      const auto now = sm8750irq::nowMs();
      if (now >= deadline || !waiter.wait(seen, unsigned(deadline - now))) break;
      seen = waiter.now();
    }
  }
  void busyWaitUs(unsigned us) { IODelay(us); }
  // Linux dp_ctrl.c:251-265, dp_aux.c:72-89 reset sleeps in milliseconds.
  void sleepUs(unsigned us, unsigned) { IOSleep((us + 999) / 1000); }
  void delayUs(unsigned us) { IODelay(us); }

  // Initialized once on the serialized port worker, never from an IRQ.
  uintptr_t qmp = 0, controller = 0, cc = 0, gccAhb = 0, resets = 0;
  bool hwGatedAhb = false;
  bool prepare()
  {
    using sm8750irq::mapDevice;
    if (!usb.find("Sm8750Dwc3") || !dpu.find("Sm8750Dpu")) return false;
    if (!irq) irq = IOSimpleLockAlloc();
    if (!aux) aux = IOSimpleLockAlloc();
    if (!requests) requests = IOLockAlloc();
    if (!qmp) qmp = mapDevice(sm8750usbhost::kQmp, sm8750usbhost::kQmpBytes);
    if (!controller) controller = mapDevice(kDpAhb, kDpP0 + kDpP0Bytes - kDpAhb);
    if (!cc) cc = mapDevice(sm8750dpu::kDispCc + kCcMdpPage, sm8750dpu::kCcMdssGdsc + 4 - kCcMdpPage);
    if (!gccAhb) hwGatedAhb = sm8750irq::bootArg("sm8750-dpu-ahb-vote", 0) == 1;
    if (!gccAhb) gccAhb = mapDevice(sm8750dpu::kGcc + sm8750dpu::kGccDispAhb, 4);
    if (!resets) resets = mapDevice(sm8750hw::kGcc + sm8750usbhost::kUsbPhyBcr, sm8750usbhost::kComboBcr + 4 - sm8750usbhost::kUsbPhyBcr);
    return irq && aux && requests && qmp && controller && cc && gccAhb && resets;
  }
  static constexpr uint32_t kCcMdpPage = sm8750dpu::kCcMdp & ~0xfffu;
  // gcc-sm8750.c: GCC_USB3_PHY_PRIM_BCR, GCC_USB3_DP_PHY_PRIM_BCR (read only).

  static void store(uintptr_t address, uint32_t value)
  {
    sm8750irq::wr32(address, value);
    sm8750irq::dsb();
  }
  uint32_t readCc(uint32_t o) { return sm8750irq::rd32(cc + o - kCcMdpPage); }
  void writeCc(uint32_t o, uint32_t v) { store(cc + o - kCcMdpPage, v); }
  uint32_t readQmp(uint32_t o) { return sm8750irq::rd32(qmp + o); }
  void writeQmp(uint32_t o, uint32_t v) { store(qmp + o, v); }
  uint32_t readAhb(uint32_t o) { return sm8750irq::rd32(controller + o); }
  void writeAhb(uint32_t o, uint32_t v) { store(controller + o, v); }
  uint32_t readAux(uint32_t o) { return sm8750irq::rd32(controller + (kDpAux - kDpAhb) + o); }
  void writeAux(uint32_t o, uint32_t v) { store(controller + (kDpAux - kDpAhb) + o, v); }

  uint32_t readLink(uint32_t o) { return sm8750irq::rd32(controller + (kDpLink - kDpAhb) + o); }
  void writeLink(uint32_t o, uint32_t v) { store(controller + (kDpLink - kDpAhb) + o, v); }
  uint32_t readP0(uint32_t o) { return sm8750irq::rd32(controller + (kDpP0 - kDpAhb) + o); }
  void writeP0(uint32_t o, uint32_t v) { store(controller + (kDpP0 - kDpAhb) + o, v); }

  // No DPU lease. Both domains must still be available for source shutdown.
  bool teardown() { return coreReady() && phyReady(); }

  DpRoute snapshot{};
  uint64_t liveSink = 0;
  void invalidate() { __atomic_store_n(&liveSink, 0, __ATOMIC_RELEASE); }
  bool routeCurrent(uint64_t route, uint64_t sink)
  {
    return route == snapshot.route && sink && sink == __atomic_load_n(&liveSink, __ATOMIC_ACQUIRE);
  }
  bool allowed = false, routedIrq = false, clean = true;
  void setTransfersAllowed(bool value) { __atomic_store_n(&allowed, value, __ATOMIC_RELEASE); }
  bool transfersAllowed() const { return __atomic_load_n(&allowed, __ATOMIC_ACQUIRE) && routedIrq; }
  // DpAuxSession serializes the actual callback via its routed token.
  void routeIrq(bool on) { routedIrq = on; }

  sm8750usb::PhySample sample{};
  bool sampled = false;
  uint32_t mode = 0, select = 0, overrideBits = 0;
  const char *stage = nullptr;
  bool coreReady()
  {
    using namespace sm8750dpu;
    const auto ahb = sm8750irq::rd32(gccAhb);
    if (!branchOn(ahb) && !(hwGatedAhb && branchHwGated(ahb))) return false;
    const auto domain = readCc(kCcMdssGdsc);
    return gdscOn(domain) && !(domain & sm8750hw::kGdscSwCollapse) &&
           branchOn(readCc(kCcAhb)) && branchOn(readCc(kCcMdp));
  }
  bool phyReady()
  {
    return sampled && !(sm8750irq::rd32(resets) & 1u) &&
           !(sm8750irq::rd32(resets + sm8750usbhost::kComboBcr - sm8750usbhost::kUsbPhyBcr) & 1u);
  }
  bool holdDisplayAndPhy(ComboGrant &grant)
  {
    using namespace sm8750usbhost;
    stage = "usb";
    sampled = usb.service->callPlatformFunction(sm8750usb::kPhySampleFunction, false, &sample,
                                                nullptr, nullptr, nullptr) == kIOReturnSuccess;
    if (!sampled || sample.handoff != sm8750usb::kHoReleased || !(sample.clkref & 1) ||
        sample.clkref == UINT32_MAX || !phyReady() || !routeCurrent(snapshot.route, snapshot.sink)) return false;
    mode = readQmp(kDpComPhyMode);
    select = readQmp(kDpComTypec);
    overrideBits = readQmp(kDpComResetOvrd);
    stage = "pipe";
    if (!(sample.pipe & 1u) || sample.pipe == UINT32_MAX) return false;
    stage = "display";
    if (!coreReady() || !dpVideoBranchesOff(*this)) return false;
    const auto branch = readCc(kCcDpAux);
    if (branch == UINT32_MAX || (branch & 1u) || dpBranchRunning(branch)) return false;
    stage = "shared-com";
    grant = {snapshot, true, false};
    return true;
  }
  void releaseDisplayAndPhy(bool ok) { clean = ok; }
};
}
