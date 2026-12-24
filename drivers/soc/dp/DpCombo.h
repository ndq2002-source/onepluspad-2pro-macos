// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "DpRoute.h"
#include "DpHw.h"
#include "../usb/host/Sm8750UsbHost/UsbQmpHw.h"

namespace sm8750dp {

// A clock hold alone cannot grant COM access. The owner keeps the windows
// powered and routing serialized through release, including on HPD loss.
struct ComboGrant {
  DpRoute route{};
  bool pipeReady = false;
  bool exclusiveAfterReset = false; // USB idle, rails and bulk reset sequence complete
};

enum class ComboResult { refused, dirty, ready };

// SM8750 USB3 + DP only (PianoUsbHost QmpPhy.h:281-296). Generic Linux
// also asserts USB4, but Erhai read back 0x0f. Preserve unrelated controls.
constexpr uint32_t usb3Reset = kOvrdUsbReset | kOvrdUsbResetMux;
constexpr uint32_t dpReset = kOvrdDpReset | kOvrdDpResetMux;
constexpr uint32_t allReset = usb3Reset | dpReset;

constexpr uint32_t heldReset(uint32_t mode)
{
  using namespace sm8750usbhost;
  return ((mode & kPhyModeUsb3) ? 0 : usb3Reset) | ((mode & kPhyModeDp) ? 0 : dpReset);
}

template <class Io>
bool comboMatches(Io &io, uint32_t reg, uint32_t mask, uint32_t value)
{
  const auto word = io.readQmp(reg);
  if (mask == UINT32_MAX) return qmpByteMatches(word, value);
  return word != UINT32_MAX && (word & mask) == value;
}

// Only the parked owner after both reset lines have been released.
template <class Io, class Current>
ComboResult programCombo(Io &io, uint32_t target, uint32_t select, Current current)
{
  using namespace sm8750usbhost;
  const auto reset = heldReset(target);
  auto set = [&](uint32_t reg, uint32_t mask, uint32_t value) {
    if (!current()) return false;
    const auto old = io.readQmp(reg);
    if (old == UINT32_MAX || !current()) return false;
    io.writeQmp(reg, (old & ~mask) | value);
    return current() && comboMatches(io, reg, mask, value);
  };
  if (!set(kDpComPowerDown, 1, 1) || !set(kDpComResetOvrd, allReset, allReset) ||
      !set(kDpComTypec, UINT32_MAX, select) || !set(kDpComPhyMode, UINT32_MAX, target) ||
      !set(kDpComResetOvrd, allReset, reset) || !set(kDpComSwi, 3, 0) ||
      !set(kDpComSwReset, 1, 0) || !set(kPcs + kPcsPowerDown, 1, 1) || !current())
    return ComboResult::dirty;
  return ComboResult::ready;
}

// linux-sm8750 e8702034 phy-qcom-qmp-combo.c:66-87,264-287,2749-2764,
// 3363-3406,4113-4250. SM8750 V8 has no AON toggle or CC inversion.
// phy-qcom-qmp.h:75-78 SW_PWRDN and SW_RESET are both bit zero.
template <class Io>
ComboResult prepareCombo(Io &io, const ComboGrant &grant)
{
  using namespace sm8750usbhost;
  const auto &r = grant.route;
  const auto plan = plugPlan(r.port);
  auto current = [&] { return io.routeCurrent(r.route, r.sink) && io.phyReady(); };
  if (!grant.pipeReady || !r.route || !r.sink || !r.currentSink(r.sink) || !plan.drive || !current())
    return ComboResult::refused;

  const uint32_t select = kTypecPortSelectMux | (r.port.orientation ? kTypecPortSelectVal : 0);
  const auto mode = io.readQmp(kDpComPhyMode);
  if (!grant.exclusiveAfterReset) {
    // A second owner may only join the exact live configuration.
    return qmpByteMatches(mode, plan.qmpMode) && comboMatches(io, kDpComTypec, UINT32_MAX, select) &&
           comboMatches(io, kDpComResetOvrd, allReset, heldReset(plan.qmpMode)) && comboMatches(io, kDpComPowerDown, 1, 1) &&
           comboMatches(io, kDpComSwi, 3, 0) && comboMatches(io, kDpComSwReset, 1, 0) &&
           comboMatches(io, kPcs + kPcsPowerDown, 1, 1) && current() ? ComboResult::ready : ComboResult::refused;
  }

  // Reject a live DP or USB4 route even if the grant says the block is idle.
  if (mode != 0 && !qmpByteMatches(mode, kPhyModeUsb3)) return ComboResult::refused;
  return programCombo(io, plan.qmpMode, select, current);
}

} // namespace sm8750dp
