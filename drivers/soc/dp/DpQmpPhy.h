// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, 751a0a12a6169c1af1d1d9f3e2b7ae2a8bd004cb
// SPDX-License-Identifier: BSD-2-Clause-Patent
// DP PHY setup and drive selection. dp-phy-tables.py generates DpQmpTables.h.
#pragma once
#include "DpLinkTrain.h"
#include "DpHw.h"
#include "DpQmpTables.h"

namespace sm8750dp {

static_assert(sm8750_dp_qmp_sm8750_max_mbps * 100u == kSm8750DpMaxRateKhz);

// linux-sm8750 e8702034 phy-qcom-qmp-combo.c:2749-2764,3363-3401,3764-3790.
// SM8750 uses the V8 SerDes bias register but the V4 AUX init and interrupt mask.
template <class Io>
bool initQmpAux(Io &io)
{
  static_assert(kQmpDpSerdes == sm8750_dp_qmp_serdes && kQmpDpPhy == sm8750_dp_qmp_dp_phy);
  constexpr auto power = kPdPwrdn | kPdPsr | kPdAux | kPdPll | kPdClamp;
  io.writeQmp(kQmpDpPhy + kDpPhyPdCtl, power);
  // phy-qcom-qmp-qserdes-com-v8.h:51, phy-qcom-qmp-dp-phy-v4.h:10 and dp-phy.h:56-60.
  io.writeQmp(kQmpDpSerdes + 0xdc, 0x17);
  for (const auto &cfg : sm8750_dp_qmp_aux_dp_phy)
    io.writeQmp(kQmpDpPhy + cfg.offset, cfg.value);
  io.writeQmp(kQmpDpPhy + 0x54, 0x1f);
  return qmpByteMatches(io.readQmp(kQmpDpPhy + kDpPhyPdCtl), power);
}

// phy-qcom-qmp-combo.c:4612-4615 parks even an AUX-only PHY before COM reconfiguration.
template <class Io>
bool parkQmpAux(Io &io)
{
  if (!io.phyReady()) return false;
  io.writeQmp(kQmpDpPhy + kDpPhyPdCtl, kPdPoweredOff);
  return qmpByteMatches(io.readQmp(kQmpDpPhy + kDpPhyPdCtl), kPdPoweredOff);
}

struct DpQmpPhySettings {
  const Sm8750DpQmpRate *rate = nullptr;
  // Valid only with rate. TX tuning offsets are relative to the whole QMP combo window.
  Sm8750DpQmpWrite tx[8] = {};
};

constexpr bool lookupDpQmpPhy(uint32_t rateKhz, DpDrive drive, DpQmpPhySettings &out)
{
  out = {};
  if (!validDpLink({rateKhz, 1}) || rateKhz > kSm8750DpMaxRateKhz ||
      drive.swing > 3 || drive.preemphasis > 3 - drive.swing)
    return false;

  const bool highRate = rateKhz >= kDpHbr2Khz;
  const auto &swingTable = highRate ? sm8750_dp_qmp_swing_hbr3_hbr2 : sm8750_dp_qmp_swing_hbr_rbr;
  const auto &preTable = highRate ? sm8750_dp_qmp_pre_emphasis_hbr3_hbr2 : sm8750_dp_qmp_pre_emphasis_hbr_rbr;
  const uint8_t swing = swingTable[drive.swing][drive.preemphasis];
  const uint8_t preemphasis = preTable[drive.swing][drive.preemphasis];
  if (swing > 0x3f || preemphasis > 0x3f) return false;

  for (const auto &rate : sm8750_dp_qmp_rates) {
    if (rate.link_clk_hz != rateKhz * 1000u) continue;
    // linux-sm8750 e8702034 phy-qcom-qmp-combo.c:3820-3832 presets both banks,
    // then :3577-3611 selects register control (bit 5) and tunes one bank at a time.
    constexpr uint16_t swingA = sm8750_dp_qmp_tx_a + sm8750_dp_qmp_tx_swing;
    constexpr uint16_t swingB = sm8750_dp_qmp_tx_b + sm8750_dp_qmp_tx_swing;
    constexpr uint16_t preA = sm8750_dp_qmp_tx_a + sm8750_dp_qmp_tx_pre_emphasis;
    constexpr uint16_t preB = sm8750_dp_qmp_tx_b + sm8750_dp_qmp_tx_pre_emphasis;
    const uint8_t level = swing | 0x20;
    const uint8_t emphasis = preemphasis | 0x20;
    out = {&rate, {
      {swingA, 0x27}, {swingB, 0x27}, {preA, 0x20}, {preB, 0x20},
      {swingA, level}, {preA, emphasis}, {swingB, level}, {preB, emphasis},
    }};
    return true;
  }
  return false;
}

} // namespace sm8750dp
