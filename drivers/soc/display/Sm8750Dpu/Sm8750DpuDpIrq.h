// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace sm8750dpu {
constexpr char kDpIrqFunction[] = "Sm8750DpuDpIrq";

// Kernel clients only. The client retains both the DPU service and the
// callback context through successful withdrawal. Never sleep or reenter
// the DPU in the primary interrupt callback.
struct DpIrqRequest {
  uint32_t size = sizeof(DpIrqRequest);
  uint32_t version = 1;
  bool attach;
  bool (*service)(void *, uint64_t);
  void *context;
  uint64_t token;
};

// Protected by the same lock from the MDSS snapshot through dispatch.
class DpIrqSlot {
 public:
  bool update(const DpIrqRequest &r, bool live)
  {
    if (r.size != sizeof(r) || r.version != 1 || !r.service || !r.context || !r.token) return false;
    if (r.attach) {
      if (!live || active.token) return false;
      active = r;
    } else {
      if (active.context != r.context || active.token != r.token || active.service != r.service) return false;
      active = {};
    }
    return true;
  }
  bool occupied() const { return active.token != 0; }
  bool dispatch() const { return active.token && active.service(active.context, active.token); }

 private:
  DpIrqRequest active{};
};
} // namespace sm8750dpu
