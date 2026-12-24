// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, db63836ae7da5cd70731462f93905010d8fcd364
// Adapted from package/PianoDpu by Leo Zhang. See pins/dp.lock.toml.
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include "Sm8750DpDma.h"
#include <cstdio>
#include <cstdlib>
#include <vector>

constexpr uint64_t kXnuDramBase = 0x880000000ull, kXnuDramEnd = kXnuDramBase + (1ull << 30);
bool sm8750dpu::smmu::managedPage(uint64_t pa) { return pa >= kXnuDramBase && pa < kXnuDramEnd; }
namespace dmacheck {
using namespace sm8750dpu;
using namespace sm8750dpu::dp;
constexpr uint64_t rootPa = kXnuDramBase + 0x100000;
constexpr uint64_t leavesPa = kXnuDramBase + 0x200000;
constexpr uint64_t guardPa = kXnuDramBase + 0x300000;
constexpr uint64_t framePa = kXnuDramBase + 0x400000;
constexpr uint32_t cb = 0x23000;

inline unsigned checks;
#define DMA_CHECK(expr) do { ++checks; if (!(expr)) { std::fprintf(stderr, "%d: %s\n", __LINE__, #expr); std::abort(); } } while (0)

struct Fixture {
  std::vector<uint64_t> root = std::vector<uint64_t>(smmu::kTableBytes / 8);
  std::vector<uint64_t> leaves = std::vector<uint64_t>(kDmaTableBytes / 8, UINT64_MAX);
  smmu::BankPlan bank;
  smmu::Tables primary;
  DmaArena arena;
  std::vector<uint64_t> primarySnapshot;
  unsigned cleans = 0, writes = 0, syncs = 0, delayed = 0;
  bool timeout = false;
  unsigned failSync = 0;

  explicit Fixture(smmu::Stage stage)
  {
    bank.stage = stage;
    bank.ok = true;
    bank.cb = cb;
    primary = {root.data(), rootPa, stage};
    auto clean = [](const void *, size_t) {};
    smmu::buildTables(primary, clean);
    const char *why = nullptr;
    for (unsigned slot = 0; slot < smmu::kSlots; ++slot) {
      const uint64_t panel[] = {framePa + slot * 4096};
      DMA_CHECK(smmu::mapSlot(primary, slot, panel, 1, guardPa, clean, &why));
    }
    const uint64_t cursor[] = {guardPa + 0x10000};
    DMA_CHECK(smmu::mapCursorSlot(primary, smmu::kCursorSlots - 1, cursor, 1, guardPa, clean, &why));
    const auto old = root;
    DMA_CHECK(!arena.reserve(primary, bank, leaves.data(), rootPa, clean));
    DMA_CHECK(!arena.reserve(primary, bank, leaves.data(), leavesPa + 1, clean));
    DMA_CHECK(!arena.reserve(primary, bank, leaves.data(), kXnuDramEnd - 4096, clean));
    auto &l2 = primary.page(smmu::kL2Page)[kSlotBase >> 21];
    l2 = 1;
    DMA_CHECK(!arena.reserve(primary, bank, leaves.data(), leavesPa, clean) && l2 == 1);
    l2 = 0;
    DMA_CHECK(root == old);
    unsigned allCleans = 0;
    DMA_CHECK(arena.reserve(primary, bank, leaves.data(), leavesPa, [&](const void *p, size_t n) {
      if (!allCleans++) DMA_CHECK(p == leaves.data() && n == kDmaTableBytes && l2 == 0);
      else DMA_CHECK(p == &l2 && n == kDmaTables * sizeof(uint64_t) && l2 == smmu::tableDesc(leavesPa));
    }));
    DMA_CHECK(allCleans == 2 && !arena.reserve(primary, bank, leaves.data(), leavesPa, clean));
    const unsigned edge = (kSlotBase >> 21) + 512;
    for (unsigned i = 0; i < old.size(); ++i) {
      const uint64_t expected = i >= edge && i < edge + kDmaTables ?
                                smmu::tableDesc(leavesPa + uint64_t(i - edge) * 4096) : old[i];
      DMA_CHECK(root[i] == expected);
    }
    for (auto pte : leaves) DMA_CHECK(pte == 0);
    primarySnapshot = root;
  }

  Walk lookup(uint32_t iova) const
  {
    SmmuBank b{};
    b.tcr = smmu::kTcrS1;
    b.ttbr0lo = uint32_t(rootPa);
    b.ttbr0hi = uint32_t(rootPa >> 32);
    return walk(b, iova, [&](uint64_t pa) -> uint64_t {
      if (pa >= rootPa && pa - rootPa < smmu::kTableBytes) return root[(pa - rootPa) / 8];
      if (pa >= leavesPa && pa - leavesPa < kDmaTableBytes) return leaves[(pa - leavesPa) / 8];
      DMA_CHECK(false);
      return 0;
    });
  }

  void clean(const void *, size_t) { ++cleans; }
  bool sync(uint32_t bankOffset) { return smmu::tlbSync(*this, bankOffset); }
  void wr(uint32_t reg, uint32_t value)
  {
    DMA_CHECK(value == UINT32_MAX && root == primarySnapshot);
    DMA_CHECK(reg == cb + (writes % 2 ? smmu::kTlbSync : smmu::kTlbiAll));
    if (++writes % 2 == 0) ++syncs;
  }
  uint32_t rd(uint32_t reg)
  {
    DMA_CHECK(reg == cb + smmu::kTlbStatus && !(writes % 2));
    return timeout || syncs == failSync;
  }
  void delayUs(unsigned us) { delayed += us; }
};

} // namespace dmacheck
