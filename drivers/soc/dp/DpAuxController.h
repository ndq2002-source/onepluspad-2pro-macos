// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8750 AUX transaction sequence. linux-sm8750 e8702034, drivers/gpu/drm/msm/dp.
// holdDisplayAndPhy pins DISPCC, MDSS, AHB, PIPE, rails and exclusive DP0/PHY.
// COM must either be stable and shared or freshly reset and exclusive.
// Release never resets shared USB. Last owner resets before dropping rails.
// The owner keeps each window stable through synchronous use and blocks reuse
// after releaseDisplayAndPhy(false) until recovered. routeIrq(false) drains callbacks.
// The host owns HPD and video interrupts (STATUS2).
// armAuxWait captures completion even before waitAuxIrq starts. waitAuxIrq
// invokes its callback synchronously until true or the single deadline expires.
// A wake is only a hint. lockAux is a separate IRQ-safe guard, never held
// while waiting. signalAuxIrq must latch a wake without blocking.
#pragma once
#include "DpAux.h"
#include "DpQmpPhy.h"
#include "DpCombo.h"

namespace sm8750dp {

template <class Io>
class DpAuxController : public Io {
 public:
  using Io::Io;
  DpAuxController() = default;
  DpAuxController(const DpAuxController &) = delete;
  DpAuxController &operator=(const DpAuxController &) = delete;

  // dp_display.c:385-409, dp_ctrl.c:301-319, dp_aux.c:90-110,520-549.
  // One successful start requires one stop. A repeated start only checks readiness.
  bool initAux()
  {
    if (initialized) return ready();
    grant = {};
    if (!this->holdDisplayAndPhy(grant)) return false;
    if (!this->coreReady() || !this->phyReady() || !dpVideoBranchesOff(*this)) {
      this->releaseDisplayAndPhy(true);
      return false;
    }

    const auto combo = prepareCombo(*this, grant);
    if (combo != ComboResult::ready) {
      this->releaseDisplayAndPhy(combo != ComboResult::dirty);
      return false;
    }

    // dispcc-sm8750.c:1069-1085. Leave an existing enable vote untouched.
    const auto branch = this->readCc(kCcDpAux);
    ownClock = !(branch & 1u);
    if (ownClock) this->writeCc(kCcDpAux, branch | 1u);
    if (!waitClock(true)) {
      releaseClock(true);
      return false;
    }
    resetController();
    const auto ctrl = this->readAux(kAuxCtrl);
    this->writeAux(kAuxTimeoutCount, 0xffff);
    this->writeAux(kAuxLimits, 0xffff);
    this->writeAux(kAuxCtrl, ctrl | 1u);
    if (!currentRoute() || !initQmpAux(*this) || !currentRoute()) {
      shutdown();
      return false;
    }
    this->routeIrq(true);
    initialized = true;
    return true;
  }

  // The session publishes its IRQ token before unmasking and withdraws it
  // after masking if clocked. Serialized with interrupt() by the session lock.
  void enableAuxIrq()
  {
    this->writeAhb(kAhbIntrStatus, kAuxIrqMask);
  }

  void disableAuxIrq()
  {
    if (controllerReady()) this->writeAhb(kAhbIntrStatus, 0);
  }

  // dp_ctrl.c:2784-2786, dp_aux.c:449-498. Acknowledge the level source
  // even when idle. Only the first terminal reply can wake the command.
  bool serviceAuxIrq()
  {
    {
      auto guard = this->lockAux();
      if (!initialized || !controllerReady()) return false;
      const auto bits = takeAuxStatus();
      if (!bits) return false;
      // The timeout owner may already be resetting AUX after retirement.
      if (!busy || complete) return true;
      if (bits & kAuxPhyError) phyError = clearPhyIrq();
      if (!decode(bits, i2c, result)) return true;
      completionBits = bits;
      complete = true;
    }
    this->signalAuxIrq();
    return true;
  }

  bool retireOutput() { return true; } // AUX-only clients own no scanout.

  // dp_display.c:1350-1385. Stop IRQ delivery before resetting the controller.
  bool deinitAux()
  {
    if (!initialized) return true;
    initialized = false;
    this->routeIrq(false);
    return shutdown();
  }

 protected:
  uint32_t completionBits = 0, phyError = 0;

  const PortState *sourcePort()
  {
    return initialized && this->transfersAllowed() && ready() ? &grant.route.port : nullptr;
  }

  // Only DpAuxChannel submits commands. It bounds the FIFO and payload sizes.
  DpAuxStatus transfer(const DpAuxCommand &cmd, DpAuxReply &rx)
  {
    completionBits = phyError = 0;
    rx.count = 0;
    if (!initialized || !this->transfersAllowed() || !ready()) return DpAuxStatus::IoError;

    // dp_aux.c:158-206. Arm before GO so an immediate completion is observable.
    this->armAuxWait();
    for (size_t i = 0; i < cmd.count; ++i) this->writeAux(kAuxData, cmd.words[i]);
    this->writeAux(kAuxTransCtrl, 0);
    {
      auto guard = this->lockAux();
      clearPhyIrq();
      takeAuxStatus();
      i2c = cmd.control & kAuxI2c;
      complete = false;
      busy = true;
      this->writeAux(kAuxTransCtrl, cmd.control);
    }
    this->waitAuxIrq(250, [&] {
      auto guard = this->lockAux();
      return complete;
    });
    bool timedOut;
    {
      auto guard = this->lockAux();
      busy = false;
      timedOut = !complete;
    }
    if (timedOut) {
      // Only expiry of the wait resets AUX (dp_aux.c:72-89,407-436,669-679).
      // Reset also clears HPD interrupts, so skip it when disconnected.
      if (!sourcePort()) return DpAuxStatus::Timeout;
      const auto hpd = this->readAux(kAuxHpdIntStatus);
      if (hpd != UINT32_MAX && (hpd >> 29)) {
        const auto ctrl = this->readAux(kAuxCtrl);
        if ((ctrl & 3u) != 1u) return DpAuxStatus::Timeout;
        this->writeAux(kAuxCtrl, ctrl | 2u);
        this->sleepUs(1000, 1100);
        this->writeAux(kAuxCtrl, ctrl);
        if (this->readAux(kAuxCtrl) != ctrl) return DpAuxStatus::IoError;
      }
      return DpAuxStatus::Timeout;
    }
    if (result != DpAuxStatus::Ack || !(cmd.words[0] & (kAuxReadBit << 8))) return result;

    // dp_aux.c:209-241. Keep the leading entry for the codec. Stop consuming
    // the FIFO at the first unexpected index.
    this->writeAux(kAuxTransCtrl, this->readAux(kAuxTransCtrl) & ~kAuxGo);
    this->writeAux(kAuxData, kAuxIndexWrite | 1u);
    rx.words[rx.count++] = this->readAux(kAuxData);
    const size_t size = (cmd.words[3] >> 8) + 1;
    for (size_t i = 0; i < size; ++i) {
      rx.words[rx.count++] = this->readAux(kAuxData);
      if (!rx.validIndex(i)) return DpAuxStatus::ShortTransfer;
    }
    return result;
  }

 private:
  bool busy = false, complete = false, i2c = false;
  DpAuxStatus result = DpAuxStatus::IoError;
  bool initialized = false, ownClock = false;

  ComboGrant grant{};
  bool currentRoute() { return this->routeCurrent(grant.route.route, grant.route.sink); }
  bool ready() { return currentRoute() && this->phyReady() && controllerReady(); }

  bool controllerReady()
  {
    return this->coreReady() && dpBranchRunning(this->readCc(kCcDpAux));
  }

  bool waitClock(bool enable)
  {
    // clk-branch.c:74-89, BRANCH_HALT.
    for (unsigned i = 0; i < 200; ++i) {
      const auto branch = this->readCc(kCcDpAux);
      if (enable ? dpBranchRunning(branch) : (branch >> 31)) return true;
      this->busyWaitUs(1);
    }
    return false;
  }

  bool shutdown()
  {
    const bool clocked = controllerReady();
    if (clocked) {
      resetController();
      this->writeAux(kAuxCtrl, this->readAux(kAuxCtrl) & ~1u);
    }
    const bool parked = parkQmpAux(*this);
    return releaseClock(clocked && parked);
  }

  bool releaseClock(bool clean)
  {
    if (ownClock && this->coreReady()) {
      this->writeCc(kCcDpAux, this->readCc(kCcDpAux) & ~1u);
      clean = waitClock(false) && clean;
    } else if (ownClock) {
      clean = false;
    }
    ownClock = false;
    this->releaseDisplayAndPhy(clean);
    return clean;
  }

  void resetController()
  {
    // dp_ctrl.c:251-265 and dp_reg.h:17-18. This resets DP0, not the PHY.
    const auto value = this->readAhb(kAhbSwReset);
    this->writeAhb(kAhbSwReset, value | 1u);
    this->sleepUs(1000, 1100);
    this->writeAhb(kAhbSwReset, value & ~1u);
  }

  uint32_t clearPhyIrq()
  {
    // dp_aux.c:64-70. These registers belong to the controller AUX window.
    const auto status = this->readAux(kAuxPhyIrqStatus);
    this->writeAux(kAuxPhyIrqClear, 0x1f);
    this->writeAux(kAuxPhyIrqClear, 0x9f);
    this->writeAux(kAuxPhyIrqClear, 0);
    return status;
  }

  // dp_ctrl.c:272-283. Leave HPD to the display owner.
  uint32_t takeAuxStatus()
  {
    const auto bits = this->readAhb(kAhbIntrStatus) & kAuxIrqSources;
    if (bits) this->writeAhb(kAhbIntrStatus, (bits << 1) | kAuxIrqMask);
    return bits;
  }

  static bool decode(uint32_t bits, bool i2c, DpAuxStatus &result)
  {
    // dp_aux.c:419-436,465-498. Errors can accompany DONE.
    if (bits & kAuxPhyError) {
      result = DpAuxStatus::Nack;
    } else if (bits & (kAuxNackDefer | kAuxWrongAddress)) {
      result = DpAuxStatus::Nack;
    } else if (bits & kAuxTimeout) {
      result = DpAuxStatus::Timeout;
    } else if (i2c && (bits & kAuxI2cNack)) {
      result = DpAuxStatus::Nack;
    } else if (i2c && (bits & kAuxI2cDefer)) {
      result = bits & kAuxDone ? DpAuxStatus::Nack : DpAuxStatus::Defer;
    } else if (bits & kAuxDone) {
      result = DpAuxStatus::Ack;
    } else {
      return false;
    }
    return true;
  }
};

// Keep the FIFO codec single-shot. Only discovery may repeat a rejected
// native capability read. Training has its own timing and write side effects.
template <class Bus>
struct DpReceiverChannel : DpAuxChannel<DpAuxController<Bus>> {
  using Base = DpAuxChannel<DpAuxController<Bus>>;
  using Base::Base;

  struct {
    unsigned address, attempts, firstError, lastError, phyStatus;
    DpAuxStatus status;
  } capRead{};

  DpAuxStatus auxRead(uint32_t address, uint8_t *bytes, size_t size)
  {
    using namespace dp_train_detail;
    if (size != kDpReceiverCapBytes || (address != kReceiverCaps && address != kExtendedReceiverCaps))
      return Base::auxRead(address, bytes, size);

    // linux-sm8750 e8702034 drm_dp_helper.c:562,611-649. A bridge can
    // assert HPD before accepting native reads. Each GO rechecks the lease.
    if (address == kReceiverCaps) capRead = {};
    capRead.address = address;
    capRead.attempts = capRead.firstError = capRead.lastError = 0;
    for (;;) {
      ++capRead.attempts;
      capRead.status = Base::auxRead(address, bytes, size);
      if (capRead.status == DpAuxStatus::Ack) return capRead.status;
      const auto bits = this->completionBits;
      if (capRead.attempts == 1) capRead.firstError = bits;
      capRead.lastError = bits;
      if (bits & kAuxPhyError) capRead.phyStatus = this->phyError;
      if (capRead.attempts == 32 || capRead.status != DpAuxStatus::Nack ||
          (bits & (kAuxWrongAddress | kAuxTimeout | kAuxPllUnlocked | kAuxWrongCount)) ||
          !(bits & (kAuxNackDefer | kAuxPhyError))) return capRead.status;
      this->sleepUs(500, 600);
    }
  }
};

// A hub can reconnect
// its upstream port while HPD stays high. The worker releases the session
// between probes so that USB park and sleep need not wait for the hub.
struct DpSinkProbe {
  // linux-sm8750 e8702034 dp_display.c:36-43,281-313.
  static constexpr unsigned delayMs = 150, maxRetries = 15;
  uint64_t route = 0, sink = 0;
  uintptr_t serial = 0, pending = 0;
  unsigned retries = 0, firstIrq = 0;
  bool exhausted = false;

  void clear()
  {
    // A delayed callback may outlive the old connection.
    route = sink = pending = retries = firstIrq = 0;
    exhausted = false;
  }

  bool begin(const DpRoute &now, bool hostReady, uintptr_t ticket)
  {
    const bool connected = now.canStream(hostReady);
    const bool same = connected && now.route == route && now.sink == sink;
    if (ticket) {
      if (!same || ticket != pending) return false;
      pending = 0;
      ++retries;
      return true;
    }
    if (!same) clear();
    if (!connected) return true; // regular report must still retire an old stream
    route = now.route;
    sink = now.sink;
    return !pending && !exhausted;
  }

  uintptr_t failed(DpHotplugStatus status, DpAuxStatus caps, unsigned first, unsigned last)
  {
    if (status != DpHotplugStatus::TrainFailed ||
        (caps != DpAuxStatus::Timeout && caps != DpAuxStatus::Nack) ||
        (last & (kAuxWrongAddress | kAuxWrongCount | kAuxPllUnlocked))) return 0;
    if (!retries) firstIrq = first;
    if (retries >= maxRetries) {
      exhausted = true;
      return 0;
    }
    if (!++serial) ++serial;
    return pending = serial;
  }
};

} // namespace sm8750dp
