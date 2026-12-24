// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, db63836ae7da5cd70731462f93905010d8fcd364
// Adapted from package/PianoDpu by Leo Zhang. See pins/dp.lock.toml.
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include "Sm8750DpScanout.h"

namespace sm8750dpu::dp {

constexpr unsigned kSlotPages = kSlotSize / kDmaPage;
constexpr unsigned kDmaTables = kSlotCount * (kSlotSize >> 21);
constexpr uint32_t kDmaTableBytes = kDmaTables * kDmaPage;

// Erhai bank 3 reads 0x60 before enable and 0x38061 after writing 0x38001.
// TBI0/1 (ArmSmmu4KContext.c) cannot affect the 32-bit SRC0 slot addresses.
// Pin the enabled value exactly, including both bits, for the entire lease.
inline bool sameTcr2(smmu::Stage stage, uint32_t found, uint32_t programmed, uint32_t enabled, uint32_t live)
{
  constexpr uint32_t tbi = 0x60;
  if (live != enabled) return false;
  return enabled == programmed ||
         (stage == smmu::Stage::s1 && (found & tbi) == tbi && enabled == (programmed | tbi));
}

// PianoDpu/DpuFlip.cpp:737-771. Re-read both MDSS nonsecure stream
// matches. The initial survey can be stale by the time the root is built.
inline bool sharedRoute(const SmmuSurvey &before, const SmmuSurvey &live, const smmu::BankPlan &plan)
{
  if (!plan.ok || before.error || live.error || before.more || live.more ||
      before.groups != live.groups || before.pages != live.pages || before.banks != live.banks ||
      plan.pages != live.pages || plan.bank >= live.banks || plan.cb != (live.pages + plan.bank) * kDmaPage)
    return false;
  constexpr uint16_t streams[]{kStreamDpu, uint16_t(kStreamDpu | kStreamDpuMask)};
  for (const auto sid : streams) {
    const SmmuEntry *match = nullptr;
    for (unsigned i = 0; i < before.count; ++i) {
      const auto &e = before.found[i];
      if (!smrCovers(e.smr, sid)) continue;
      if (match || !e.bank.read || ((e.s2cr >> 16) & 3u) || (e.s2cr & 0xffu) != plan.bank ||
          e.bank.cbar != plan.cbar || e.bank.cba2r != plan.cba2r) return false;
      match = &e;
    }
    if (!match || (sid == kStreamDpu && match->group != plan.group)) return false;
    bool seen = false;
    for (unsigned i = 0; i < live.count; ++i) {
      const auto &e = live.found[i];
      if (!smrCovers(e.smr, sid)) continue;
      if (seen || e.group != match->group || e.smr != match->smr || e.s2cr != match->s2cr ||
          e.bank.cbar != plan.cbar || e.bank.cba2r != plan.cba2r) return false;
      seen = true;
    }
    if (!seen) return false;
  }
  return true;
}

// The DPU owns both sets of tables. Reserve before publishing the root.
// The caller serializes operations with panel flips and holds the pins
// until retire succeeds, including when map returns false after a sync.
class DmaArena {
 public:
  DmaArena() = default;
  DmaArena(const DmaArena &) = delete;
  DmaArena &operator=(const DmaArena &) = delete;
  bool ready() const { return leaves != nullptr; }
  bool owns(unsigned slot) const { return slot < kSlotCount && spans[slot].pages; }

  bool usable(unsigned slot) const { return !retiring && owns(slot); }

  // Called during the regular primary B1b table construction, before the
  // root is published. Once installed, these L2 descriptors stay linked.
  template <class Clean>
  bool reserve(const smmu::Tables &primary, const smmu::BankPlan &bank, uint64_t *cpu, uint64_t pa, Clean clean)
  {
    if (ready() || !primary.cpu || !cpu || !bank.ok || !bank.cb || bank.stage != primary.stage ||
        (pa & (kDmaPage - 1)) || (primary.pa & (kDmaPage - 1)) ||
        pa > smmu::kOutMask - kDmaTableBytes + kDmaPage || primary.pa > smmu::kOutMask - smmu::kTableBytes + kDmaPage ||
        (pa < primary.pa + smmu::kTableBytes && primary.pa < pa + kDmaTableBytes)) return false;
    for (unsigned i = 0; i < kDmaTables; ++i)
      if (!smmu::managedPage(pa + i * kDmaPage)) return false;
    auto *root = primary.page(smmu::kL2Page) + (kSlotBase >> 21);
    for (unsigned i = 0; i < kDmaTables; ++i)
      if (root[i]) return false;
    for (unsigned i = 0; i < kSlotCount * kSlotPages; ++i) cpu[i] = 0;
    clean(cpu, kDmaTableBytes);
    for (unsigned i = 0; i < kDmaTables; ++i) root[i] = smmu::tableDesc(pa + i * kDmaPage);
    clean(root, kDmaTables * sizeof(*root));
    leaves = cpu;
    stage = bank.stage;
    cb = bank.cb;
    tables = pa;
    primaryBase = primary.pa;
    return true;
  }

  template <class Io>
  bool map(unsigned slot, const uint64_t *pages, unsigned count, const smmu::BankPlan &bank, Io &io)
  {
    if (retiring || !matches(bank) || slot >= kSlotCount || owns(slot) || !pages || !count || count > kMaxPages) return false;
    for (unsigned i = 0; i < count; ++i)
      if ((pages[i] & (kDmaPage - 1)) || pages[i] > smmu::kOutMask || !smmu::managedPage(pages[i]) ||
          (pages[i] >= primaryBase && pages[i] < primaryBase + smmu::kTableBytes) ||
          (pages[i] >= tables && pages[i] < tables + kDmaTableBytes))
        return false;
    // The first and last PTE in every reservation are permanently invalid.
    auto *pte = first(slot);
    spans[slot].pages = count;
    for (unsigned i = 0; i < count; ++i) pte[i] = smmu::pageDesc(bank.stage, pages[i], false);
    io.clean(pte, count * sizeof(*pte));
    // On timeout the slot still owns the pin until a synchronized detach.
    retiring = !io.sync(cb);
    return !retiring;
  }

  template <class Io>
  bool retire(bool fetchRetired, const smmu::BankPlan &bank, Io &io)
  {
    if (!matches(bank) || !fetchRetired) return false;
    retiring = true;
    for (unsigned slot = 0; slot < kSlotCount; ++slot) {
      auto &span = spans[slot];
      if (!span.pages) continue;
      auto *pte = first(slot);
      if (!span.cleared) {
        for (unsigned i = 0; i < span.pages; ++i) pte[i] = 0;
        io.clean(pte, span.pages * sizeof(*pte));
        span.cleared = true;
      }
      if (!io.sync(cb)) return false;
      span = {};
    }
    retiring = false;
    return true;
  }

 private:
  smmu::Stage stage{};
  bool retiring = false;
  uint32_t cb = 0;
  uint64_t primaryBase = 0, tables = 0;
  bool matches(const smmu::BankPlan &bank) const
  {
    return ready() && bank.ok && bank.stage == stage && bank.cb == cb;
  }
  struct Span { unsigned pages = 0; bool cleared = false; };
  Span spans[kSlotCount];
  uint64_t *leaves = nullptr;
  uint64_t *first(unsigned slot) const { return leaves + size_t(slot) * kSlotPages + 1; }
};

}  // namespace sm8750dpu::dp
