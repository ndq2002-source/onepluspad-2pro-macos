// SPDX-License-Identifier: BSD-2-Clause-Patent
// One owner serializes start/stop and keeps the channel, locks and this object
// alive until callers have returned. Bind tokens when queuing work or routing
// an IRQ, never by looking up the current connection at delivery time.
#pragma once
#include "DpAuxController.h"
#include "../usb/Sm8750Dwc3/UsbHandoff.h"
#include "../display/Sm8750Dpu/Sm8750DpuDpIrq.h"

namespace sm8750dp {

template <class Channel, class Locks, class Service>
class DpAuxSession {
 public:
  // Keep both services and this session alive while bound(), even when
  // initialization or stop fails. Lifecycle calls have a single owner.
  DpAuxSession(Channel &port, Locks &guards, Service &dpu, Service &dwc3)
      : channel(port), locks(guards), display(dpu), usb(dwc3) {}
  bool bound() const { return claimed; }
  DpAuxSession(const DpAuxSession &) = delete;
  DpAuxSession &operator=(const DpAuxSession &) = delete;

  uint64_t start()
  {
    auto request = locks.lockRequests();
    if (auto token = current()) return token;
    if (claimed) return 0;
    if (!++generation) ++generation; // zero means closed
    // Only the winner may reset AUX. The callback is inert until routed.
    if (!bind(true)) return 0;
    clean = true;
    if (!holdClocks(true) || !channel.initAux()) {
      withdraw();
      return 0;
    }
    {
      auto irq = locks.lockIrq();
      routed = generation;
      channel.enableAuxIrq();
    }
    channel.setTransfersAllowed(true);
    __atomic_store_n(&admitted, generation, __ATOMIC_RELEASE);
    return generation;
  }

  // dp_display.c:489,1350-1361 and dp_aux.c:376-391,502-507. The permission
  // checked on each command is atomic, including between EDID pointer writes.
  bool stop()
  {
    if (!claimed) return clean;
    // Only the lifecycle owner changes routed. A held head must finish
    // retirement before IRQ masking or any clock withdrawal, including retry.
    if (!routed) return withdraw() && clean;
    channel.setTransfersAllowed(false);
    __atomic_store_n(&admitted, 0, __ATOMIC_RELEASE);
    auto request = locks.lockRequests();
    if (!channel.retireOutput()) return false;
    {
      // Let the outstanding command receive its completion before draining
      // the IRQ callback. Neither reset nor clock release runs under this lock.
      auto irq = locks.lockIrq();
      channel.disableAuxIrq();
      routed = 0;
    }
    // No session IRQ lock across the parent lock. Keep the slot exclusive
    // until the old controller has finished shutdown.
    clean = channel.deinitAux();
    return withdraw() && clean;
  }

  // The sleepable request lock covers a whole operation. Do not retain the
  // channel or enter a lifecycle operation from inside the callback.
  template <class Operation>
  DpAuxStatus request(uint64_t token, Operation operation)
  {
    if (!token || current() != token) return DpAuxStatus::IoError;
    auto guard = locks.lockRequests();
    if (current() != token) return DpAuxStatus::IoError;
    return operation(channel);
  }

  // Acknowledge before the shared MDSS handler returns. FIFO reads stay on the worker.
  bool interrupt(uint64_t token)
  {
    auto irq = locks.lockIrq();
    return token && routed == token && channel.serviceAuxIrq();
  }

 private:
  uint64_t current() const { return __atomic_load_n(&admitted, __ATOMIC_ACQUIRE); }

  bool holdClocks(bool acquire)
  {
    sm8750usb::DpClocksRequest r{.owner = this, .generation = generation, .acquire = acquire};
    if (usb.callPlatformFunction(sm8750usb::kDpClocksFunction, false, &r, nullptr, nullptr, nullptr)) return false;
    clocks = acquire;
    return true;
  }

  bool withdraw()
  {
    return (!clocks || holdClocks(false)) && bind(false);
  }

  bool bind(bool attach)
  {
    sm8750dpu::DpIrqRequest request{
      .attach = attach,
      .service = [](void *p, uint64_t token) { return static_cast<DpAuxSession *>(p)->interrupt(token); },
      .context = this, .token = generation};
    if (display.callPlatformFunction(sm8750dpu::kDpIrqFunction, false, &request, nullptr, nullptr, nullptr)) return false;
    claimed = attach;
    return true;
  }

  Channel &channel;
  Locks &locks;
  Service &display, &usb;
  bool claimed = false, clocks = false, clean = true;
  uint64_t generation = 0, admitted = 0, routed = 0;
};

} // namespace sm8750dp
