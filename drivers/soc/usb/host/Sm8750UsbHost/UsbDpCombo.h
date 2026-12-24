// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "UsbHostHw.h"
#include "UsbDpTables.h"
#include "../../../dp/DpCombo.h"

namespace sm8750usbhost {

// The same resident service must drain before xHCI stops, even when USB
// inherited a mixed PHY and has no COM programming to undo.
template<class Service>
struct DockDisplay {
  Service *port = nullptr;

  template<class Lookup>
  void ready(Lookup lookup)
  {
    if (port) return;
    Service *matched = lookup();
    if (!matched) return;
    if (matched->callPlatformFunction(sm8750dp::kHostReadyFunction, false, nullptr, nullptr, nullptr, nullptr))
      matched->release();
    else
      port = matched; // consume the matching reference
  }

  bool park()
  {
    if (!port) return true;
    if (port->callPlatformFunction(sm8750dp::kParkFunction, false, nullptr, nullptr, nullptr, nullptr)) return false;
    port->release();
    port = nullptr;
    return true;
  }
};

// The USB worker holds the DWC3 clock loan and owns the stopped xHCI.
// Only a session that installed a DP mode may undo it after Apple stops.
struct ComboOwner {
  bool cold = false, keepCommon = false;
  // The six DP_COM controls changed by programCombo, in restoration order.
  struct Field { uint32_t offset, mask, saved = 0; };
  Field common[6] = {{kDpComTypec, UINT32_MAX}, {kDpComPhyMode, UINT32_MAX},
                     {kDpComSwi, 3}, {kDpComSwReset, 1},
                     {kDpComResetOvrd, sm8750dp::allReset}, {kDpComPowerDown, 1}};
  uint32_t previous = 0, installed = 0, installedMode = 0;
};

template<class Hal>
struct ParkedPhy {
  Hal &h;
  uint64_t op;
  bool touched = false, commonDirty = false;
  uint32_t entryPhy = UINT32_MAX, entryCombo = UINT32_MAX;
  static constexpr auto phyReset = sm8750hw::kGcc + kUsbPhyBcr;
  static constexpr auto comboReset = sm8750hw::kGcc + kComboBcr;

  // Erhai can enter with only USB3 held. Preserve the released common
  // block across this lease. Never reset an unknown or active DP route.
  bool saveCommon(ComboOwner &owner, uint64_t route)
  {
    for (auto &f : owner.common) {
      if (!parked() || !released() || !h.current(route)) return false;
      const auto v = readQmp(f.offset);
      if (v == UINT32_MAX || (f.mask == UINT32_MAX && !sm8750dp::qmpByteMatches(v, v & 255))) return false;
      if (f.offset == kDpComPhyMode && v && !sm8750dp::qmpByteMatches(v, kPhyModeUsb3)) return false;
      if (f.offset == kDpComTypec && (v & 255) > 3) return false;
      f.saved = f.mask == UINT32_MAX ? v & 255 : v & f.mask;
    }
    return true;
  }

  bool restoreCommon(const ComboOwner &owner)
  {
    auto put = [&](uint32_t offset, uint32_t mask, uint32_t bits) {
      if (!parked() || !released()) return false;
      const auto word = readQmp(offset);
      if (word == UINT32_MAX || !parked() || !released()) return false;
      writeQmp(offset, (word & ~mask) | bits);
      return parked() && released() && sm8750dp::comboMatches(*this, offset, mask, bits);
    };
    if (!put(kDpComResetOvrd, sm8750dp::allReset, sm8750dp::allReset)) return false;
    for (const auto &f : owner.common)
      if (!put(f.offset, f.mask, f.saved)) return false;
    return true;
  }

  bool restoreCold(ComboOwner &owner)
  {
    if (!parked() || h.rd(phyReset) > 1 || h.rd(comboReset) > 1) return false;
    if (owner.keepCommon && (owner.cold || commonDirty) && !restoreCommon(owner)) return false;
    if (!parked()) return false;
    h.wr(phyReset, 1);
    const bool first = h.rd(phyReset) == 1;
    if (!owner.keepCommon) h.wr(comboReset, 1);
    if (h.rd(comboReset) != (owner.keepCommon ? 0u : 1u) || !first) return false;
    owner = {};
    return true;
  }

  uint32_t readQmp(uint32_t off) { return h.rd(kQmp + off); }
  void writeQmp(uint32_t off, uint32_t v)
  {
    if (off == kDpComPowerDown) commonDirty = true; // First programCombo store.
    h.wr(kQmp + off, v);
  }

  bool parked()
  {
    using namespace sm8750hw;
    auto on = [&](uint32_t off) { return (h.rd(kGcc + off) & (kCbcrClkOff | kCbcrClkEnable)) == kCbcrClkEnable; };
    const auto cfg = h.rd(kGcc + kGccUsb3PhyGdsc + kGdscCfgOff);
    const auto ref = h.rd(kTcsrUsb3ClkRef);
    const auto pipe = h.rd(kGcc + kGccUsb3PhyPipe);
    constexpr auto utmi = kQsPipeUtmiClkSel | kQsPipe3PhystatusSw;
    return h.glueClocked() && on(kGccUsb30MockUtmi) && on(kGccUsb3PhyAux) && on(kGccUsb3PhyComAux) &&
           cfg != UINT32_MAX && (cfg & kGdscPowerUpComplete) && ref != UINT32_MAX && (ref & 1) &&
           pipe != UINT32_MAX && (pipe & kCbcrClkEnable) &&
           (h.rd(kGcc + kGccUsb3PhyGdsc) & (kGdscPwrOn | kGdscSwCollapse)) == kGdscPwrOn &&
           (h.rd(kQscratch + kQsGeneralCfg) & (utmi | kQsPipeUtmiClkDis)) == utmi &&
           (h.rd(kDwc3 + kGctl) & (kGctlPrtcapMask | kGctlCoreSoftReset)) == kPrtcapHost << kGctlPrtcapShift &&
           !(h.rd(op + kOpUsbCmd) & (kUsbCmdRun | kUsbCmdHcrst)) &&
           (h.rd(op + kOpUsbSts) & (kUsbStsHalted | kUsbStsCnr | kUsbStsHce | kUsbStsHse)) == kUsbStsHalted;
  }

  bool released()
  {
    return !((h.rd(sm8750hw::kGcc + kUsbPhyBcr) | h.rd(sm8750hw::kGcc + kComboBcr)) & 1);
  }

  // PianoUsbHost/QmpPhy.h:260-325. Even a revoked route must release
  // every reset asserted here. Never access a PHY held in reset.
  bool restart(uint32_t select, uint64_t route, uint32_t mode, ComboOwner *cold = nullptr)
  {
    using namespace sm8750dp;
    auto valid = [&] { return parked() && (!route || h.current(route)); };
    auto ready = [&] { return valid() && released(); };
    auto pcs = [&](uint32_t off, uint32_t mask, uint32_t bits) {
      if (!ready()) return false;
      const auto old = readQmp(kPcs + off);
      if (old == UINT32_MAX || !ready()) return false;
      touched = true;
      writeQmp(kPcs + off, (old & ~mask) | bits);
      return ready() && comboMatches(*this, kPcs + off, mask, bits);
    };
    if (cold) {
      // phy-qcom-qmp-combo.c:4152-4175. Never touch PCS under reset.
      h.delayUs(20); // QmpPhy.h:261-278
      if (!valid() || h.rd(phyReset) != 1 || h.rd(comboReset) != entryCombo) return false;
      touched = true;
      h.wr(phyReset, 0);
      if (h.rd(phyReset) != 0 || !valid()) return false;
      if (cold->keepCommon) {
        if (!saveCommon(*cold, route)) return false;
      } else h.wr(comboReset, 0);
      if (h.rd(comboReset) != 0 || !ready()) return false;
    } else {
      if (!pcs(kPcsSwReset, 1, 1) || !pcs(kPcsStart, 3, 0) || !pcs(kPcsPowerDown, 1, 0)) return false;
      constexpr auto a = sm8750hw::kGcc + kUsbPhyBcr, b = sm8750hw::kGcc + kComboBcr;
      const auto x = h.rd(a), y = h.rd(b);
      if (!ready()) return false;
      h.wr(a, x | 1);
      const bool second = h.rd(a) == (x | 1) && valid();
      if (second) h.wr(b, y | 1);
      const bool asserted = second && h.rd(b) == (y | 1);
      // Linux qcom reset.c:25-52 flushes each bulk reset edge by readback.
      h.wr(a, x);
      const bool cleared = h.rd(a) == x;
      if (second) h.wr(b, y);
      if (!asserted || !cleared || !ready()) return false;
    }
    if (programCombo(*this, mode, select, ready) != ComboResult::ready) return false;
    // linux-sm8750 e8702034 phy-qcom-qmp-combo.c:4213-4246,4553.
    // C/E keeps UTMI as PIPE. Leave SuperSpeed in reset, including both TX banks.
    if (mode == kPhyModeDp)
      return comboMatches(*this, kPcs + kPcsStart, 3, 0) && ready();
    auto load = [&](uint32_t base, const auto &table, unsigned lane = 0) {
      for (const auto &reg : table) {
        if (reg.lane && reg.lane != lane) continue;
        if (!ready()) return false;
        writeQmp(base + reg.offset, reg.value);
      }
      return true;
    };
    if (!load(0x1000, kQmpUsb3Serdes) || !load(0x1400, kQmpUsb3Tx, 1) || !load(0x1800, kQmpUsb3Tx, 2) ||
        !load(0x1600, kQmpUsb3Rx, 1) || !load(0x1a00, kQmpUsb3Rx, 2) ||
        !load(kPcs, kQmpUsb3Pcs) || !load(0x2100, kQmpUsb3PcsUsb) ||
        !pcs(kPcsSwReset, 1, 0) || !pcs(kPcsStart, 3, 3)) return false;
    for (unsigned elapsed = 0; ready() && elapsed <= 10000; elapsed += 200) {
      if (!(readQmp(kPcs + kPcsStatus1) & kPcsPhyStatus))
        return comboMatches(*this, kDpComPhyMode, UINT32_MAX, mode) &&
               comboMatches(*this, kDpComTypec, UINT32_MAX, select) &&
               comboMatches(*this, kDpComResetOvrd, allReset, heldReset(mode)) && ready();
      if (elapsed < 10000) h.delayUs(200);
    }
    return false;
  }

  bool change(ComboOwner &owner, const sm8750dp::DpRoute &r)
  {
    using sm8750dp::qmpByteMatches;
    touched = commonDirty = false;
    const bool restore = owner.installed != 0;
    if (!restore && (!r.parkedDp() || !h.current(r.route))) return true;
    if (!parked()) return !restore;
    entryPhy = h.rd(phyReset);
    entryCombo = h.rd(comboReset);
    if (!restore && entryPhy == 1 && entryCombo <= 1) {
      const auto target = kTypecPortSelectMux | r.port.orientation;
      const auto mode = sm8750dp::plugPlan(r.port).qmpMode;
      owner.keepCommon = entryCombo == 0;
      if (!restart(target, r.route, mode, &owner)) {
        if (touched) return restoreCold(owner);
        owner = {};
        return true;
      }
      owner.cold = true;
      owner.installedMode = mode;
      owner.installed = target;
      return true;
    }
    if ((entryPhy | entryCombo) & 1u) return !restore;
    const auto mode = readQmp(kDpComPhyMode), select = readQmp(kDpComTypec);
    if (restore) {
      if (!qmpByteMatches(mode, owner.installedMode) || !qmpByteMatches(select, owner.installed)) return false;
      if (owner.cold) return restoreCold(owner);
    } else {
      if (!qmpByteMatches(mode, kPhyModeUsb3) || (!qmpByteMatches(select, 2) && !qmpByteMatches(select, 3))) return true;
      owner.previous = select & 3;
      const auto target = kTypecPortSelectMux | r.port.orientation;
      const auto targetMode = sm8750dp::plugPlan(r.port).qmpMode;
      if (restart(target, r.route, targetMode)) {
        owner.installedMode = targetMode;
        owner.installed = target;
        return true;
      }
    }
    if (!restore && !touched) { owner = {}; return true; }
    if (!restart(owner.previous, 0, kPhyModeUsb3)) return false;
    owner = {};
    return true;
  }
};
}
