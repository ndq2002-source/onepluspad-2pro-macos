// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, db63836ae7da5cd70731462f93905010d8fcd364
// Adapted from package/PianoDpu by Leo Zhang. See pins/dp.lock.toml.
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include <IOKit/IODeviceMemory.h>
#include <Sm8750Bandwidth.h>
#include "../display/Sm8750Dpu/Sm8750DpFrames.h"
#include "../display/Sm8750Dpu/Sm8750ExternalDisplay.h"
#include "../gpu/Sm8750Gpu/adreno830/platform/sm8750/Sm8750Rpmh.h"

namespace sm8750dpu::dp {
namespace clkread {
constexpr uint32_t kUnread = 0xffffffffu;
constexpr uint64_t kXoHz = 19200000;

struct ClockWords {
  uint32_t cmd, cfg;
  uint32_t pllMode, pllOpMode, pllL, pllAlpha;
};

template <class Load>
ClockWords loadClocks(Load load)
{
  return {load(kDispCc + kCcMdpRcg), load(kDispCc + kCcMdpRcg + 4),
          load(kDispCc), load(kDispCc + 4), load(kDispCc + 0x10), load(kDispCc + 0x14)};
}

inline bool stableClocks(const ClockWords &a, const ClockWords &b)
{
  return a.cmd == b.cmd && a.cfg == b.cfg && a.pllMode == b.pllMode && a.pllOpMode == b.pllOpMode &&
         a.pllL == b.pllL && a.pllAlpha == b.pllAlpha;
}

constexpr unsigned source(uint32_t cfg) { return (cfg >> 8) & 7; }
constexpr unsigned hid(uint32_t cfg) { return cfg & 31; }
constexpr unsigned dividerX2(uint32_t cfg) { return hid(cfg) ? hid(cfg) + 1 : 2; }
constexpr uint64_t pllRate(uint32_t l, uint32_t alpha)
{
  return kXoHz * (l & 0xffff) + ((kXoHz * (alpha & 0xffff)) >> 16);
}

template <class Load>
uint64_t capture(const ClockGate &gate, Load load)
{
  if (!gate.readable) return 0;
  const auto w = loadClocks(load);
  if (!stableClocks(w, loadClocks(load)) || (w.cmd & 0x80000001u) || w.cfg == kUnread || source(w.cfg) > 1)
    return 0;
  uint64_t parent = kXoHz;
  if (source(w.cfg) == 1) {
    if (w.pllMode == kUnread || w.pllOpMode == kUnread || w.pllL == kUnread || w.pllAlpha == kUnread ||
        !(w.pllOpMode & 1) || (w.pllMode & 0x80000001u) != 0x80000001u || !(w.pllL & 0xffff)) return 0;
    parent = pllRate(w.pllL, w.pllAlpha);
  }
  return parent * 2 / dividerX2(w.cfg);
}

constexpr unsigned bcmX(uint32_t word) { return (word >> 14) & Sm8750RpmhBcmVoteMask; }
constexpr unsigned bcmY(uint32_t word) { return word & Sm8750RpmhBcmVoteMask; }
constexpr bool bcmValid(uint32_t word) { return word & (1u << 29); }
constexpr uint64_t bcmDivide(uint64_t value, uint32_t divisor)
{
  return value && value < divisor ? 1 : value / divisor;
}

// qns_mem_noc_hf is two 32-byte channels. The Qualcomm BCM voter divides AB
// across channels and IB by the bus width alone, then scales by command-db unit.
constexpr uint32_t mm0Field(uint32_t kbps, uint32_t unit, uint16_t auxWidth, unsigned channels)
{
  const uint64_t scaled = bcmDivide(uint64_t(kbps) * auxWidth, 32 * channels) * 1000;
  const uint64_t vote = bcmDivide(scaled, unit);
  return vote > Sm8750RpmhBcmVoteMask ? Sm8750RpmhBcmVoteMask : uint32_t(vote);
}

} // namespace clkread

using sm8750irq::dsb;
using sm8750irq::rd32;
using sm8750irq::wr32;
constexpr uint32_t kVbifHaltRequest = 0x200, kVbifHaltStatus = 0x204;
IOMemoryMap *mapRange(uint64_t base, uint32_t bytes)
{
  auto *memory = IODeviceMemory::withRange(base, bytes);
  auto *mapping = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
  OSSafeReleaseNULL(memory);
  return mapping;
}

uintptr_t map(uint64_t base, uint32_t bytes)
{
  auto *mapping = mapRange(base, bytes);
  return mapping ? mapping->getVirtualAddress() : 0; // shared MMIO, held for this boot profile
}

// PianoDpu/DpuDpKernel.cpp:43-47, db63836. Sleep for whole milliseconds.
void delay(void *, unsigned us)
{
  if (us >= 1000) IOSleep(us / 1000);
  if (us % 1000) IODelay(us % 1000);
}

uint32_t rpmhRead(void *base, uint32_t off) { return rd32(uintptr_t(base) + off); }
void rpmhWrite(void *base, uint32_t off, uint32_t value)
{
  wr32(uintptr_t(base) + off, value);
  __asm__ volatile("dsb sy" ::: "memory"); // order RSC IRQ_CLEAR / CONTROL writes before follow-up reads or triggers
}

struct Bandwidth {
  uint32_t addr = 0, unit = 0, saved = 0, target = 0;
  uint16_t width = 0;
  uintptr_t drv = 0;
  bool pending = false;
  bool transportFailed = false;

  int lastRc = 0;
  uint32_t readback = 0;

  bool discover(Acquisition &attempt)
  {
    if (drv) return true;
    auto *mapping = mapRange(0x81c60000, Sm8750CmdDbBytes);
    if (!mapping) return attempt.fail("mm0-db-map");
    const uintptr_t base = mapping->getVirtualAddress();
    auto *db = static_cast<Sm8750CmdDb *>(IOMallocData(sizeof(Sm8750CmdDb)));
    const Sm8750RpmhIo io{reinterpret_cast<void *>(base), rpmhRead, nullptr, nullptr};
    uint8_t vcd;
    unit = width = 0;
    int rc = 0;
    const bool available = base && db;
    if (available) {
      rc = Sm8750CmdDbCopy(&io, db);
      if (!rc) rc = Sm8750CmdDbBcm(db, "MM0", &addr, &unit, &width, &vcd);
    }
    if (db) IOFreeData(db, sizeof(*db));
    mapping->release();
    if (!available) return attempt.fail("mm0-db-buffer");
    if (rc || !unit || !width) return attempt.fail("mm0-db-entry", unit, width, rc);
    drv = map(0x16520000, 0x10000);
    return drv || attempt.fail("mm0-drv-map");
  }

  Sm8750RpmhIo io() const { return {reinterpret_cast<void *>(drv), rpmhRead, rpmhWrite, delay}; }

  void record(int rc, const Sm8750RpmhResult &result, Acquisition *attempt)
  {
    transportFailed |= rc == Sm8750RpmhTimeout || rc == Sm8750RpmhIoError;
    lastRc = rc;
    if (!rc || !attempt) return;
    attempt->step = result.step;
    attempt->reg = result.reg;
    attempt->expect = result.expect;
    attempt->seen = result.value;
  }

  bool read(uint32_t &value, Acquisition *attempt = nullptr)
  {
    const auto bus = io();
    Sm8750RpmhResult result{};
    const int rc = Sm8750RpmhReadActive(&bus, addr, &value, &result);
    record(rc, result, attempt);
    readback = rc ? 0 : value;
    return !rc && value != UINT32_MAX;
  }

  bool set(uint32_t value, Acquisition *attempt = nullptr)
  {
    const auto bus = io();
    const Sm8750RpmhCmd cmd{addr, value | (1u << 30)};
    Sm8750RpmhResult result{};
    const int rc = Sm8750RpmhWriteActive(&bus, &cmd, 1, 1, &result);
    record(rc, result, attempt);
    readback = 0;
    uint32_t actual;
    return !rc && read(actual, attempt) && !((actual ^ value) & 0x3fffffffu);
  }

  bool raise(const Vote &vote, Acquisition &attempt)
  {
    if (transportFailed) return attempt.fail("mm0-transport", 0, 0, lastRc);
    if (!discover(attempt)) return false;
    if (!read(saved, &attempt)) return attempt.fail("mm0-read", 0, readback, lastRc);
    const uint32_t peak = clkread::mm0Field(uint32_t(vote.aggregatePeakBps / 1000), unit, width, 1);
    const uint32_t add = clkread::mm0Field(uint32_t(vote.addedAverageBps / 1000), unit, width, 2);
    const uint32_t floor = clkread::mm0Field(uint32_t(kPanelFloor / 1000), unit, width, 2);
    const uint32_t inherited = clkread::bcmValid(saved) ? clkread::bcmX(saved) : 0;
    const uint32_t inheritedPeak = clkread::bcmValid(saved) ? clkread::bcmY(saved) : 0;
    const uint32_t average = (inherited > floor ? inherited : floor) + add;
    if (!add || !peak || average > Sm8750RpmhBcmVoteMask || peak == Sm8750RpmhBcmVoteMask)
      return attempt.fail("mm0-range", average, peak);
    target = Sm8750BcmCommand(1, 1, average, peak > inheritedPeak ? peak : inheritedPeak);
    pending = true;
    if (!set(target, &attempt)) return attempt.fail("mm0-vote", target, readback, lastRc);
    // MM0 covers the display bus. DRAM already includes the panel. Only add the external plane.
    sm8750_bandwidth(SM8750_BANDWIDTH_DP, uint32_t((vote.addedAverageBps + 999) / 1000), kScanoutPeakKbps);
    const int rc = sm8750_bandwidth_settle();
    return !rc || attempt.fail("dp-ddr", 0, 0, rc);
  }

  bool restore()
  {
    if (!pending) return true;
    // release() only reaches here after the last DMA read, also on acquisition failure.
    sm8750_bandwidth(SM8750_BANDWIDTH_DP, 0, 0);
    if (sm8750_bandwidth_settle()) return false;
    uint32_t actual;
    if (transportFailed || !read(actual)) return false;
    if ((actual ^ saved) & 0x3fffffffu) {
      if (((actual ^ target) & 0x3fffffffu) || !set(saved & 0x3fffffffu)) return false;
    }
    pending = false;
    return true;
  }
};

using Aux = sm8750dp::DpReceiverChannel<sm8750dp::AuxBus>;
struct Live : Aux {
  uint64_t epoch = 0;
  uint64_t nextStreamGeneration() { return ++epoch; }
  Backend scanoutBackend();
  const Pixels *producer = nullptr;
  uintptr_t mdp = 0, vbif = 0, disp = 0, gcc = 0;
  void *frames[kSlotCount]{};
  uint32_t stride = 0, width = 0, height = 0, haltMask = 0;
  bool dmaPinned = false, haltRequested = false, haltAcknowledged = false;
  Bandwidth bandwidth;
  Acquisition acquisition;

  uint32_t clocks(uint64_t reg) const
  {
    if (reg == kGcc + kGccDispAhb) return rd32(gcc);
    if (reg == kGcc + kGccDispHfAxi) return rd32(gcc + kGccDispHfAxi - kGccDispAhb);
    if (reg >= kDispCc && reg < kDispCc + 0xa000) return rd32(disp + reg - kDispCc);
    return UINT32_MAX;
  }

  ClockGate gate() const
  {
    ClockGate g;
    g.gccDispAhb = clocks(kGcc + kGccDispAhb);
    if (!branchOn(g.gccDispAhb) && !branchHwGated(g.gccDispAhb)) return g;
    g.gdsc = clocks(kDispCc + kCcMdssGdsc);
    g.ahb = clocks(kDispCc + kCcAhb);
    g.mdp = clocks(kDispCc + kCcMdp);
    g.readable = gdscOn(g.gdsc) && branchOn(g.ahb) && branchOn(g.mdp);
    return g;
  }

  bool inspect(Budget &budget)
  {
    if (!gcc) {
      const auto base = map(kGcc + (kGccDispAhb & ~4095u), 4096);
      if (base) gcc = base + (kGccDispAhb & 4095u);
    }
    if (!disp) disp = map(kDispCc, 0xa000);
    if (!mdp) mdp = map(kMdp, kMdpBytes);
    if (!vbif) vbif = map(kVbif, 4096);
    if (!mdp || !vbif || !disp || !gcc || !ErhaiDpDmaHealthy()) return false;
    const auto rate = clkread::capture(gate(), [this](uint64_t reg) { return clocks(reg); });
    if (!rate || rate > 575001000) return false;
    // The panel's measured fixed 120 Hz boot mode owns the inherited MDP
    // clock. Allow PLL quantization around the top OPP.
    budget = {kPanelFloor, kPanelFloor,
              uint32_t(rate > 575000000 ? 575000000 : rate), 18900000000ull, 28500000000ull, 575000000};
    // Only DMA2/3 are leased. The cursor may own DMA4 even between flips.
    budget.reservedFetch = ~((1u << kPipes[6].activeBit) | (1u << kPipes[7].activeBit));
    return true;
  }

  bool acquire(const Plan &plan)
  {
    acquisition = {};
    acquisition.attempted = true;
    stride = (plan.width * 4 + 63u) & ~63u;
    width = plan.width;
    height = plan.height;
    haltMask = 0;
    for (unsigned i = 0; i < plan.path.count; ++i) {
      const auto pipe = plan.path.pipe[i];
      if (pipe != 6 && pipe != 7) return acquisition.fail("pipe", pipe);
      haltMask |= 1u << (pipe == 6 ? 9 : 13);
    }
    if (!vbifReady()) return acquisition.fail("vbif-clock");
    const auto halt = rd32(vbif + kVbifHaltRequest), status = rd32(vbif + kVbifHaltStatus);
    if (!acquisition.checkBus(haltMask, halt, status) || !bandwidth.raise(plan.vote, acquisition)) return false;
    dmaPinned = true;
    for (unsigned i = 0; i < kSlotCount; ++i)
      if (const char *error = ErhaiPrepareDpSlot(i, stride * height, frames[i]))
        return acquisition.fail(error, i, stride * height);
    {
      constexpr uint32_t bars[] = {0xffffff, 0xffff00, 0x00ffff, 0x00ff00, 0xff00ff, 0xff0000, 0x0000ff, 0};
      auto *pixels = static_cast<uint32_t *>(frames[0]);
      for (unsigned y = 0; y < height; ++y)
        for (unsigned x = 0; x < width; ++x)
          pixels[y * (stride / 4) + x] = bars[x * 8 / width];
    }
    return true;
  }

  bool prepareFrame(unsigned slot, Frame &frame)
  {
    if (slot >= kSlotCount || !frames[slot]) return false;
    if (producer && !producer->transfer(frames[slot], stride, width, height,
        [](void *dst, const void *src, size_t bytes) { memcpy(dst, src, bytes); })) return false;
    ErhaiCleanDpDma(frames[slot], stride * height);
    frame = {stride, stride * height};
    return true;
  }

  bool vbifReady() const
  {
    const uint32_t branch = clocks(kGcc + kGccDispHfAxi);
    return (branchOn(branch) || branchHwGated(branch)) && gate().readable;
  }

  bool retire()
  {
    if (!vbifReady()) return false;
    const auto reg = vbif + kVbifHaltRequest;
    const auto before = rd32(reg);
    if (before == UINT32_MAX) return false;
    haltRequested = true;
    wr32(reg, before | haltMask);
    dsb();
    const uint32_t requested = rd32(reg);
    if (requested == UINT32_MAX || (requested & haltMask) != haltMask) return false;
    for (unsigned i = 0; i < 100; ++i) {
      const auto status = rd32(vbif + kVbifHaltStatus);
      if (status != UINT32_MAX && (status & haltMask) == haltMask) {
        haltAcknowledged = true;
        return true;
      }
      // PianoDpu/DpuDpKernel.cpp, Live::retire at db63836, VBIF halt polling.
      delay(nullptr, 1000);
    }
    return false;
  }

  bool release(bool wasStaged)
  {
    if (dmaPinned) {
      bool quiescent = !wasStaged;
      if (wasStaged && haltAcknowledged && vbifReady()) {
        const auto request = rd32(vbif + kVbifHaltRequest), status = rd32(vbif + kVbifHaltStatus);
        quiescent = request != UINT32_MAX && status != UINT32_MAX && (request & status & haltMask) == haltMask;
      }
      if (!ErhaiRetireDpDma(quiescent)) return false;
    }
    dmaPinned = false;
    for (auto &p : frames) p = nullptr;
    if (!bandwidth.restore()) return false;
    if (haltRequested) {
      if (!vbifReady()) return false;
      const auto reg = vbif + kVbifHaltRequest;
      const auto before = rd32(reg);
      if (before == UINT32_MAX) return false;
      wr32(reg, before & ~haltMask);
      dsb();
      if ((rd32(reg) | rd32(vbif + kVbifHaltStatus)) & haltMask) return false;
      haltRequested = false;
      haltAcknowledged = false;
    }
    return true;
  }
};

inline Backend Live::scanoutBackend()
{
  return {
  this,
  [](void *p, uint64_t gen) {
    auto &s = *static_cast<Live *>(p);
    return gen == s.epoch && s.routeCurrent(s.snapshot.route, s.snapshot.sink) && ErhaiDpDmaHealthy();
  },
  [](void *p, Occupancy &, Budget &budget) { return static_cast<Live *>(p)->inspect(budget); },
  [](void *p, uint32_t reg, uint32_t &value) {
    auto &s = *static_cast<Live *>(p);
    if (reg >= kMdpBytes || (reg & 3) || !s.gate().readable) return false;
    value = rd32(s.mdp + reg);
    return true;
  },
  [](void *p, uint32_t reg, uint32_t value) {
    auto &s = *static_cast<Live *>(p);
    if (reg >= kMdpBytes || (reg & 3) || !s.gate().readable) return false;
    wr32(s.mdp + reg, value);
    return true;
  },
  [](void *) { dsb(); },
  delay,
  [](void *p, uint64_t, const Plan &plan) { return static_cast<Live *>(p)->acquire(plan); },
  [](void *p, uint64_t, unsigned slot, Frame &frame) { return static_cast<Live *>(p)->prepareFrame(slot, frame); },
  nullptr,
  nullptr,
  [](void *p, uint64_t) { return static_cast<Live *>(p)->retire(); },
  [](void *p, uint64_t, bool wasStaged) { return static_cast<Live *>(p)->release(wasStaged); },
};
}
} // namespace sm8750dpu::dp
