// SPDX-License-Identifier: GPL-2.0-or-later
// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, db63836ae7da5cd70731462f93905010d8fcd364
// Copyright (c) 2026 Leo Zhang. Adapted from package/PianoDp/DpStream.h:17-97.
// Clock and TU fields: Linux b5100d5f2e0bb80e1191d521a48596674608eb3d,
// drivers/clk/qcom/{dispcc-sm8750,clk-rcg2}.c and drivers/gpu/drm/msm/dp/dp_ctrl.c.
// Only the verified divider families through HBR2 are modeled here.
#pragma once
#include "DpExternalModes.h"
#include "DpHw.h"

namespace sm8750dp {

struct PixelClock {
  uint32_t m, n, d, cfg;
};

struct PixelRatio {
  uint32_t m, n;
};

constexpr PixelRatio pixelRatio(DpLink link, uint32_t hz)
{
  if (!validDpLink(link) || link.rateKhz > kDpHbr2Khz || !hz) return {};
  const uint32_t parent = link.rateKhz * (link.rateKhz == kDpHbr2Khz ? 2500u : 5000u);
  if (hz > parent) return {};
  uint32_t a = hz, b = parent;
  while (b) {
    const uint32_t rem = a % b;
    a = b;
    b = rem;
  }
  uint32_t m = hz / a, n = parent / a;
  if (n > 0xffff) {
    // Choose the closest 16-bit fraction by walking continued-fraction
    // convergents. On the limit, also consider the last partial quotient.
    uint32_t prevM = 0, prevN = 1, nextM = 1, nextN = 0;
    while (n) {
      const uint32_t q = m / n;
      const uint32_t cap = nextN ? (0xffff - prevN) / nextN : q;
      if (q > cap) {
        prevM += cap * nextM;
        prevN += cap * nextN;
        const auto error = [hz, parent](uint32_t num, uint32_t den) {
          const int64_t difference = int64_t(hz) * den - int64_t(parent) * num;
          return uint64_t(difference < 0 ? -difference : difference);
        };
        if (error(prevM, prevN) * nextN < error(nextM, nextN) * prevN) {
          nextM = prevM;
          nextN = prevN;
        }
        break;
      }
      const uint32_t followingM = prevM + q * nextM, followingN = prevN + q * nextN;
      prevM = nextM;
      prevN = nextN;
      nextM = followingM;
      nextN = followingN;
      const uint32_t rest = m % n;
      m = n;
      n = rest;
    }
    m = nextM;
    n = nextN;
  }
  return {m, n};
}

constexpr PixelClock pixelClock(DpLink link, uint32_t hz)
{
  const auto [m, n] = pixelRatio(link, hz);
  if (!m || !n) return {};
  if (m == n) return {0, 0, 0, 0x0201};
  return {m, ~(n - m) & 0xffff, ~n & 0xffff, 0x2201};
}

struct TuWords {
  uint32_t size, boundary, moderation;
};

// The controller repeats upper/lower runs of 1–15 TUs. Round the run's
// payload up by the smallest representable excess, keeping stuffing margin.
constexpr TuWords tuWords(const DpMsaTu &s, DpLink link, uint32_t pixelHz)
{
  if (!validDpLink(link) || link.rateKhz > kDpHbr2Khz || !pixelHz || !s.tuSize ||
      s.validSymbols > s.tuSize || s.validSymbolsNumerator >= s.validSymbolsDenominator) return {};
  uint32_t period = 1, upper = 1;
  if (s.validSymbolsNumerator) {
    for (uint32_t length = 2; length <= 30; ++length) {
      const uint32_t count = uint32_t((uint64_t(s.validSymbolsNumerator) * length +
                                       s.validSymbolsDenominator - 1) / s.validSymbolsDenominator);
      if (count > 15 || length - count > 15 || count * period >= upper * length) continue;
      upper = count;
      period = length;
    }
  }
  const uint32_t lower = period - upper;
  const uint32_t margin = uint32_t((uint64_t(link.rateKhz) * 4000 + pixelHz - 1) / pixelHz);
  const uint32_t delay = s.tuSize - s.validSymbols + (lower ? upper : 0) + margin;
  return {uint32_t(s.tuSize - 1), uint32_t(s.validSymbols) | delay << 16,
          lower ? 1u | uint32_t(s.validSymbolsFloor) << 1 | upper << 16 | lower << 20 : 0};
}

// linux-sm8750 e8702034, msm/dp/dp_ctrl.c:390-401,1359-1362,2666-2704,
// dp_panel.c:692-735 and dp_reg.h:127-194. The bus owns the trained lane
// map, RGB8 source, idle P0 and clock lease. It journals configuration only.
// On any failure hotplug teardown must idle video before undoing the lease.
template <class Io>
bool prepareSstVideo(Io &io, DpLink link, const DpExternalTiming &mode)
{
  const auto &h = mode.horizontal, &v = mode.vertical;
  const auto valid = [](const DpExternalAxis &axis) {
    return unsigned(axis.active) + axis.frontPorch + axis.syncWidth + axis.backPorch == axis.total;
  };
  if (!valid(h) || !valid(v) || mode.pixelHz % 1000) return false;
  const DpTiming timing{mode.pixelHz / 1000,
                        h.active, uint16_t(h.total - h.active), h.frontPorch, h.syncWidth,
                        v.active, uint16_t(v.total - v.active), v.frontPorch, v.syncWidth,
                        h.positiveSync, v.positiveSync};
  DpMsaTu msa;
  if (!computeDpMsaTu(timing, link, msa)) return false;
  // Two pixels per bus cycle. MSA and TU still describe the entire raster.
  const auto clock = pixelClock(link, (timing.pixelKhz / 2) * 1000);
  // linux-sm8750 dp_ctrl.c:2547-2612. MSA uses the full pixel rate.
  // The parent is 5x link rate at RBR/HBR and 2.5x at HBR2.
  const auto ratio = pixelRatio(link, mode.pixelHz);
  if (!ratio.m || !ratio.n) return false;
  const uint32_t scale = ratio.n < kDpNvid ? kDpNvid / ratio.n : 1;
  const uint32_t mvid = ratio.m * 5 * scale;
  const uint32_t nvid = ratio.n * scale * (link.rateKhz == kDpHbr2Khz ? 2 : 1);
  const auto tu = tuWords(msa, link, mode.pixelHz);
  if (!clock.cfg || !tu.size) return false;
  const uint32_t revision = io.beginPixels(clock);
  if (!revision || revision == UINT32_MAX) return false;

  const auto pair = [](uint32_t x, uint32_t y) { return x | (y << 16); };
  const auto write = [&](uint32_t offset, uint32_t value) {
    return io.setPixelReg(kDpLink + offset, UINT32_MAX, value);
  };
  const uint32_t sync = pair(h.syncWidth | (uint32_t(!h.positiveSync) << 15),
                             v.syncWidth | (uint32_t(!v.positiveSync) << 15));
  if (!io.setPixelReg(kDpLink + kLinkMainlinkCtrl, 3u << 23, (revision >= 0x10020000 ? 3u : 1u) << 23) ||
      // Preserve DpSource's synchronous CONFIGURATION_CTRL and match it in MISC0.
      !write(kLinkMisc, msa.misc0 | 1u | (uint32_t(msa.misc1) << 8)) ||
      !write(kLinkTotalHorVer, pair(msa.hTotal, msa.vTotal)) ||
      !write(0x20, pair(msa.hStart, msa.vStart)) ||
      !write(0x24, sync) || !write(kLinkActiveHorVer, pair(h.active, v.active)) ||
      !io.setPixelReg(kDpP0 + kP0IntfConfig, 1u << 4, 1u << 4) ||
      !write(0x10, mvid) || !write(0x18, nvid) ||
      !io.setPixelReg(kDpP0 + kP0DscDto, UINT32_MAX, 0) ||
      !write(0x30, tu.boundary) || !write(kLinkTu, tu.size) || !write(0x34, tu.moderation)) return false;
  return true;
}

// Called exactly once after the external source is staged and INTF0 enabled.
template <class Io>
bool sendSstVideo(Io &io)
{
  if (!io.sendVideo(kDpLink + kLinkStateCtrl, 0x80)) return false;
  const uint32_t ready = io.waitVideoReady();
  return ready != UINT32_MAX && (ready & 1u);
}

} // namespace sm8750dp
