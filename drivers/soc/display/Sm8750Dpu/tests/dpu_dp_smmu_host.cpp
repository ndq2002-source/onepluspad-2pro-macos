// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, db63836ae7da5cd70731462f93905010d8fcd364
// Adapted from package/PianoDpu by Leo Zhang. See pins/dp.lock.toml.
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Sm8750DmaFixture.h"

namespace dmacheck {
void bankReadback()
{
  using smmu::Stage;
  constexpr uint32_t written = smmu::tcr2S1(1), retained = 0x38061;
  DMA_CHECK(written == 0x38001);
  DMA_CHECK(sameTcr2(Stage::s1, 0x60, written, retained, retained));
  DMA_CHECK(sameTcr2(Stage::s1, 0x60, written, written, written));
  DMA_CHECK(!sameTcr2(Stage::s1, 0, written, retained, retained));
  DMA_CHECK(!sameTcr2(Stage::s1, 0x60, written, written, retained));
  DMA_CHECK(!sameTcr2(Stage::s1, 0x60, written, retained, written));
  DMA_CHECK(sameTcr2(Stage::s2, 0x60, 0x60, 0x60, 0x60));
  DMA_CHECK(!sameTcr2(Stage::s2, 0, 0, 0x60, 0x60));
  for (unsigned i = 0; i < 32; ++i) {
    const uint32_t changed = retained ^ (1u << i);
    DMA_CHECK(!sameTcr2(Stage::s1, 0x60, written, retained, changed));
    DMA_CHECK(!sameTcr2(Stage::s1, 0x60, written, changed, changed));
  }
}

void routes()
{
  smmu::BankPlan bank{};
  bank.ok = true;
  bank.pages = 32;
  bank.bank = 3;
  bank.cb = cb;
  bank.cba2r = 1;
  SmmuSurvey s{};
  s.pages = bank.pages;
  s.groups = 8;
  s.banks = 8;
  s.count = 1;
  s.found[0] = {0, 0x80020800, 3, {.cba2r = 1, .read = true}};
  DMA_CHECK(sharedRoute(s, s, bank));
  auto live = s;
  live.found[0].bank.read = false; // only global registers re-read
  DMA_CHECK(sharedRoute(s, live, bank));
  live.found[1] = {1, 0x80000802, 3, s.found[0].bank};
  ++live.count;
  DMA_CHECK(!sharedRoute(s, live, bank));
  live.found[0].smr = 0x80000800;
  DMA_CHECK(!sharedRoute(s, live, bank));
  s = live;
  s.found[0].bank.read = true;
  DMA_CHECK(sharedRoute(s, live, bank));
  for (uint32_t invalid : {4u, 0x10003u, 0x20003u, UINT32_MAX}) {
    auto mismatch = s;
    mismatch.found[1].s2cr = invalid;
    DMA_CHECK(!sharedRoute(mismatch, mismatch, bank));
  }
  ++live.found[0].bank.cbar;
  DMA_CHECK(!sharedRoute(s, live, bank));
  live = s;
  live.found[1].bank.cba2r = 0;
  DMA_CHECK(!sharedRoute(s, live, bank));
  live = s;
  live.more = 1;
  DMA_CHECK(!sharedRoute(s, live, bank));
  --s.count;
  DMA_CHECK(!sharedRoute(s, s, bank));
}

void boundaries(smmu::Stage stage)
{
  Fixture f(stage);
  std::vector<uint64_t> pages(kMaxPages, framePa);
  DMA_CHECK(!f.arena.map(kSlotCount, pages.data(), 1, f.bank, f));
  DMA_CHECK(!f.arena.map(0, nullptr, 1, f.bank, f));
  DMA_CHECK(!f.arena.map(0, pages.data(), 0, f.bank, f));
  DMA_CHECK(!f.arena.map(0, pages.data(), kMaxPages + 1, f.bank, f));
  for (const uint64_t bad : {framePa + 1, rootPa, leavesPa, uint64_t(kXnuDramBase - 4096), uint64_t(kXnuDramEnd)}) {
    pages.back() = bad;
    DMA_CHECK(!f.arena.map(0, pages.data(), kMaxPages, f.bank, f));
  }
  DMA_CHECK(!f.arena.owns(0) && !f.cleans && !f.writes && !f.syncs);
  pages.back() = framePa + 0x1000;

  DMA_CHECK(f.arena.map(0, pages.data(), unsigned(pages.size()), f.bank, f));
  DMA_CHECK(!f.arena.map(0, pages.data(), 1, f.bank, f));
  DMA_CHECK(!f.lookup(slotIova(0) - 1).ok);
  DMA_CHECK(f.lookup(slotIova(0)).pa == framePa);
  DMA_CHECK(f.lookup(slotIova(0) + (kMaxPages - 1) * kDmaPage).pa == pages.back());
  DMA_CHECK(!f.lookup(slotIova(0) + kMaxPages * kDmaPage).ok);
  DMA_CHECK(!f.lookup(slotIova(1) - 1).ok);
  const auto ptes = f.leaves;
  DMA_CHECK(!f.arena.retire(false, f.bank, f) && f.arena.owns(0));
  DMA_CHECK(f.leaves == ptes && f.syncs == 1);
  f.timeout = true;
  DMA_CHECK(!f.arena.retire(true, f.bank, f) && f.arena.owns(0));
  DMA_CHECK(!f.lookup(slotIova(0)).ok && f.delayed == 100000 && f.cleans == 2);
  DMA_CHECK(!f.arena.map(0, pages.data(), 1, f.bank, f));
  f.timeout = false;
  DMA_CHECK(f.arena.retire(true, f.bank, f) && !f.arena.owns(0));
  DMA_CHECK(f.cleans == 2 && f.syncs == 3 && f.root == f.primarySnapshot);
  DMA_CHECK(f.lookup(kSplash).pa == kSplash);
  DMA_CHECK(f.arena.map(0, pages.data(), 1, f.bank, f));
  DMA_CHECK(f.arena.map(1, pages.data(), 1, f.bank, f));
  auto other = f.bank;
  ++other.cb;
  DMA_CHECK(!f.arena.retire(true, other, f));
  f.failSync = f.syncs + 2;
  DMA_CHECK(!f.arena.retire(true, f.bank, f) && !f.arena.owns(0) && f.arena.owns(1));
  DMA_CHECK(!f.arena.map(1, pages.data(), 1, f.bank, f));
  DMA_CHECK(!f.arena.map(0, pages.data(), 1, f.bank, f));
  const auto previous = f.cleans;
  DMA_CHECK(f.arena.retire(true, f.bank, f) && !f.arena.owns(1) && f.cleans == previous);
  DMA_CHECK(f.syncs == f.failSync + 1);
  for (unsigned i = 0; i < smmu::kSlots; ++i) {
    DMA_CHECK(f.lookup(smmu::slotIova(i)).pa == framePa + i * 4096);
    DMA_CHECK(f.lookup(smmu::slotIova(i) + kDmaPage).pa == guardPa);
  }

  // A failed publish also keeps the span until a synchronized cleanup, even
  // when the attempt never reached any fetch pipe.

  f.timeout = true;
  DMA_CHECK(!f.arena.map(1, pages.data(), 1, f.bank, f) && f.arena.owns(1));
  DMA_CHECK(!f.arena.usable(1));
  DMA_CHECK(f.lookup(slotIova(1)).pa == framePa);
  DMA_CHECK(!smmu::descWritable(stage, f.leaves[kSlotPages + 1]));
  DMA_CHECK(!f.lookup(slotIova(1) + kDmaPage).ok);
  f.timeout = false;
  DMA_CHECK(f.arena.retire(true, f.bank, f) && !f.arena.owns(1));
  DMA_CHECK(!f.lookup(slotIova(1)).ok && f.root == f.primarySnapshot);
}
}  // namespace

int main()
{
  dmacheck::bankReadback();
  dmacheck::routes();
  dmacheck::boundaries(sm8750dpu::smmu::Stage::s1);
  dmacheck::boundaries(sm8750dpu::smmu::Stage::s2);
  std::printf("Sm8750Dpu shared MDSS SMMU: %u checks, 0 failures\n", dmacheck::checks);
}
