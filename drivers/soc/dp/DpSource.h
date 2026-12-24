// SPDX-License-Identifier: GPL-2.0-or-later
// Adapted from UniXNU-xiaomipad8pro db63836a, PianoDp/DpComboPhy.cpp:250-315,
// DpAuxEngine.cpp:259-296 and DpLinkRegs.h:24-34. See UPSTREAM.
#pragma once
#include "DpQmpPhy.h"
#include "DpPort.h"

namespace sm8750dp {

// Serialized under the AUX lease. A lost route cancels training, but the
// provider must keep both windows pinned until shutdown completes. Partial
// clock acquisition also requires release before powering down the PHY.
template <class Transport>
class DpSource : public Transport {
 public:
  using Transport::Transport;

  bool setPhy(uint32_t rate, unsigned lanes, unsigned swing, unsigned pre, const DpReceiverCaps &caps)
  {
    const auto *port = this->sourcePort();
    DpQmpPhySettings settings;
    if (!port || !validDpLink({rate, lanes}) || lanes > plugPlan(*port).lanes ||
        !lookupDpQmpPhy(rate, {swing, pre}, settings)) return false;

    if (rate != active.rateKhz || lanes != active.lanes) {
      if (!stopLink() || !this->sourcePort() || !dpVideoBranchesOff(*this)) return false;
      powered = true;
      if (!powerOn(settings, lanes, port->orientation != 0) || !this->sourcePort()) return false;
      clocks = true;
      if (!this->acquireLinkClocks(settings.rate->link_clk_hz) || !this->sourcePort()) return false;
      const auto control = this->readLink(kLinkMainlinkCtrl);
      if (control == UINT32_MAX || (control & 3)) return false;
      // Progressive RGB8, symbol clock /4. The PHY handles cable reversal.
      const uint32_t config = 7 | (2u << 13) | (1u << 8) | ((lanes - 1) << 4) |
                              (caps.enhancedFraming ? 1u << 6 : 0) |
                              (caps.edpAlternateScrambler ? 1u << 10 : 0);
      this->writeLink(kLinkStateCtrl, 0);
      this->writeLink(kLinkMainlinkCtrl, control);
      this->writeLink(kLinkMainlinkCtrl, control | 2);
      this->writeLink(kLinkMainlinkCtrl, control);
      this->writeLink(kLinkConfigCtrl, config);
      this->writeLink(kLinkLaneMap, 0xe4);
      this->writeLink(kLinkMainlinkCtrl, control | 1 | (1u << 25));
      active = {rate, lanes};
    }
    if (!this->sourcePort()) return false;
    tune(settings);
    return true;
  }

  bool setPattern(DpTrainingPattern pattern)
  {
    if (!active.lanes || !this->linkClocksReady()) return false;
    this->writeLink(kLinkStateCtrl, 0);
    if (pattern == DpTrainingPattern::Disabled) return true;
    if (!this->sourcePort()) return false;
    const uint32_t bit = 1u << (unsigned(pattern) - 1);
    this->writeLink(kLinkStateCtrl, bit);
    // msm dp_ctrl.c:28-29,1471-1490.
    return wait(kLinkMainlinkReady, bit << 3, true);
  }

  // A training-only session owns the transmitter even without a scanout head.
  bool retireOutput() { return teardown(); }

  bool teardown()
  {
    // Transport retires pixels and idles video before mainlink shutdown.
    if (!pixelsRetired && !Transport::teardown()) return false;
    pixelsRetired = true;
    if (!stopLink()) return false;
    pixelsRetired = false;
    return true;
  }

 private:
  DpLink active{};
  bool powered = false, clocks = false, pixelsRetired = false;

  bool stopLink()
  {
    if (active.lanes) {
      if (!this->linkClocksReady()) return false;
      const auto control = this->readLink(kLinkMainlinkCtrl);
      if (control == UINT32_MAX) return false;
      this->writeLink(kLinkStateCtrl, 0);
      this->writeLink(kLinkMainlinkCtrl, control & ~1u);
      if (this->readLink(kLinkMainlinkCtrl) & 1) return false;
      active = {};
    }
    if (clocks && !this->releaseLinkClocks()) return false;
    clocks = false;
    // HPD IRQ retraining can read DPCD again without reopening AUX.
    if (powered && (!parkQmpAux(*this) || (this->sourcePort() && !initQmpAux(*this)))) return false;
    powered = false;
    return true;
  }

  bool wait(uint32_t reg, uint32_t mask, bool link = false)
  {
    const unsigned step = link ? 1000 : 500;
    for (unsigned us = 0; ; us += step) {
      if (!this->sourcePort() || (link && !this->linkClocksReady())) return false;
      const auto value = link ? this->readLink(reg) : this->readQmp(reg);
      if (value == UINT32_MAX) return false;
      if ((value & mask) == mask) return true;
      if (us == 10000) return false;
      this->delayUs(step);
    }
  }

  void tune(const DpQmpPhySettings &settings)
  {
    for (const auto &word : settings.tx) this->writeQmp(word.offset, word.value);
  }

  // linux-sm8750 e8702034 phy-qcom-qmp-combo.c:3363-3401,3636-3694,
  // 3886-4014,4359-4368. SM8750 selects V4 sequencing on the V8 layout.
  bool powerOn(const DpQmpPhySettings &settings, unsigned lanes, bool reverse)
  {
    constexpr auto phy = kQmpDpPhy, pll = kQmpDpSerdes;
    constexpr uint32_t banks[]{kQmpDpTxA, kQmpDpTxB};
    for (const auto &word : sm8750_dp_qmp_serdes_common) this->writeQmp(pll + word.offset, word.value);
    for (unsigned i = 0; i < settings.rate->serdes_count; ++i) {
      const auto &word = settings.rate->serdes[i];
      this->writeQmp(pll + word.offset, word.value);
    }
    for (auto tx : banks)
      for (const auto &word : sm8750_dp_qmp_tx_shared) this->writeQmp(tx + word.offset, word.value);
    tune(settings);
    this->writeQmp(phy + kDpPhyCfg1, 0x0f);
    const auto pair = reverse ? kPdLane01 : kPdLane23;
    this->writeQmp(phy + kDpPhyPdCtl, kPdPwrdn | kPdAux | kPdPll | kPdClamp |
                   (lanes == 4 ? kPdLane01 | kPdLane23 : pair));
    this->writeQmp(phy + kDpPhyMode, reverse ? 0x4c : 0x5c);
    this->writeQmp(phy + kDpPhyAuxCfg0 + 4, 0x13);
    this->writeQmp(phy + kDpPhyAuxCfg0 + 8, 0xa4);
    this->writeQmp(phy + 0x78, 5);
    this->writeQmp(phy + 0x9c, 5);
    this->writeQmp(phy + kDpPhyVcoDiv, settings.rate->vco_div);
    constexpr uint8_t start[]{1, 5, 1, 9};
    for (auto cfg : start) this->writeQmp(phy + kDpPhyCfg, cfg);
    this->writeQmp(pll + 0x118, 0x20);
    if (!wait(pll + kSerdesCReadyStatus, kCReady) || !wait(pll + kSerdesCmnStatus, kCmnFreqDone) ||
        !wait(pll + kSerdesCmnStatus, kCmnPllLocked)) return false;
    this->writeQmp(phy + kDpPhyCfg, 0x19);
    if (!wait(phy + kDpPhyStatus, kPhyTsyncDone) || !wait(phy + kDpPhyStatus, kPhyReady)) return false;

    for (unsigned i = 0; i < 2; ++i) {
      const bool used = lanes == 4 || i == unsigned(!reverse);
      this->writeQmp(banks[i] + 0x58, used && lanes == 1 ? 0x13 : 0x10);
      this->writeQmp(banks[i] + 0x54, used ? (lanes == 1 ? 0x3e : 0x3f) : 0x15);
    }
    this->writeQmp(phy + kDpPhyCfg, 0x18);
    this->delayUs(2000);
    if (!this->sourcePort()) return false;
    this->writeQmp(phy + kDpPhyCfg, 0x19);
    if (!wait(phy + kDpPhyStatus, kPhyReady)) return false;
    for (auto tx : banks) this->writeQmp(tx + 0x5c, 0x0a);
    return true;
  }
};

} // namespace sm8750dp
