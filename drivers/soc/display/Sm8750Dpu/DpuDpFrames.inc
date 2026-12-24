// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, db63836ae7da5cd70731462f93905010d8fcd364
// Adapted from package/PianoDpu by Leo Zhang. See pins/dp.lock.toml.
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

// Included inside sm8750dpu in DpuFlip.cpp. The panel owns the root and lock.
namespace dp {
namespace {
IOBufferMemoryDescriptor *gDpFrames[kSlotCount]{};

struct DpSmmuIo {
  uint32_t rd(uint32_t off) { return gHw.smmuRd(off); }
  void delayUs(unsigned us) { IODelay(us); }
  void clean(const void *p, size_t n) { cleanRange(p, n); }
  void wr(uint32_t off, uint32_t v)
  {
    wr32(gHw.bank + (off - gHw.bankOff), v);
    dsb();
  }
  bool sync(uint32_t cb)
  {
    if (!gHw.bank || cb != gHw.bankOff) return false;
    Sm8750AppsSmmuGuard guard(0x44505531u);
    return guard.held && smmu::tlbSync(*this, cb);
  }
};

bool dpBankOwned(DpSmmuIo &io)
{
  const auto &plan = gFlipper.plan;
  if (!gFlipper.smmuOn || !gDpArena.ready() || !gDpFormat || !gHw.bank || plan.cb != gHw.bankOff ||
      !sharedRoute(gDpRoutes, dpRoutes(gDpFormat->getVirtualAddress()), plan)) return false;
  const auto expected = smmu::wantRegs(plan, gFlipper.found, gFlipper.tables.pa);
  const auto live = smmu::readBank(io, plan.cb);
  return live.ttbr0lo == expected.ttbr0lo && live.ttbr0hi == expected.ttbr0hi && live.sctlr == expected.sctlr &&
         live.tcr == expected.tcr &&
         sameTcr2(plan.stage, gFlipper.found.tcr2, expected.tcr2, gFlipper.enabledTcr2, live.tcr2) &&
         live.mair0 == expected.mair0 &&
         live.mair1 == expected.mair1;
}

bool dpBankHealthy(DpSmmuIo &io)
{
  return gFlipper.state == flip::State::ready && gServing && !gPanelPaused &&
         dpBankOwned(io) && !(io.rd(gFlipper.plan.cb + smmu::kFsr) & smmu::kFsrFaults);
}

bool completeDpFrame(unsigned slot)
{
  auto *&memory = gDpFrames[slot];
  if (!memory) return true;
  if (memory->complete(kIODirectionOut) != kIOReturnSuccess) return false;
  memory->release();
  memory = nullptr;
  return true;
}

} // namespace

bool ErhaiDpDmaHealthy()
{
  auto *lock = __atomic_load_n(&gLock, __ATOMIC_ACQUIRE);
  if (!lock) return false;
  IOLockLock(lock);
  DpSmmuIo io;
  const bool ok = dpBankHealthy(io);
  IOLockUnlock(lock);
  return ok;
}

const char *ErhaiPrepareDpSlot(unsigned slot, uint32_t bytes, void *&pixels)
{
  pixels = nullptr;
  if (slot >= kSlotCount || !bytes || bytes > kMaxPages * kDmaPage) return "dma-size";
  auto *lock = flipTransactionLock();
  if (!lock) return "dma-lock";
  const unsigned pages = (bytes + kDmaPage - 1) / kDmaPage;
  const size_t listBytes = pages * sizeof(uint64_t);
  auto *list = static_cast<uint64_t *>(IOMallocData(listBytes));
  const IOOptionBits options = IOOptionBits(kIODirectionOut) | IOOptionBits(kIOMemoryMapperNone);
  auto *memory = list ? IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, options,
                                                                    pages * kDmaPage, kDmaPage) : nullptr;
  void *cpu = memory ? memory->getBytesNoCopy() : nullptr;
  const bool pinned = cpu && memory->prepare(kIODirectionOut) == kIOReturnSuccess;
  const char *failure = !list ? "dma-list" : !memory ? "dma-buffer" : !cpu ? "dma-cpu" : "dma-pin";
  if (pinned) {
    unsigned count = 0;
    const char *why = nullptr;
    const bool listed = listPages(memory, list, pages, &count, &why);
    bzero(cpu, pages * kDmaPage);
    IOLockLock(lock);
    DpSmmuIo io;
    failure = "dma-occupied";
    if (!gDpFrames[slot]) {
      gDpFrames[slot] = memory;
      memory = nullptr;
      if (!listed) failure = why;
      else if (count != pages) failure = "dma-count";
      else if (!dpBankHealthy(io)) failure = "dma-bank";
      else if (!gDpArena.map(slot, list, count, gFlipper.plan, io))
        failure = gDpArena.owns(slot) ? "dma-sync" : "dma-pages";
      else failure = nullptr;
      if (failure && !gDpArena.owns(slot)) completeDpFrame(slot);
    }
    IOLockUnlock(lock);
  }
  if (memory) {
    if (pinned) memory->complete(kIODirectionOut);
    memory->release();
  }
  if (list) IOFreeData(list, listBytes);
  if (!failure) pixels = cpu;
  return failure;
}

bool ErhaiRetireDpDma(bool fetchRetired)
{
  IOLock *lock = flipTransactionLock();
  if (!lock || !fetchRetired) return false;
  IOLockLock(lock);
  DpSmmuIo io;
  bool mapped = false;
  for (unsigned slot = 0; slot < kSlotCount; ++slot) mapped |= gDpArena.owns(slot);
  bool ok = !mapped || (dpBankOwned(io) && gDpArena.retire(fetchRetired, gFlipper.plan, io));
  if (ok)
    for (unsigned slot = 0; slot < kSlotCount; ++slot)
      ok &= completeDpFrame(slot);
  IOLockUnlock(lock);
  return ok;
}

void ErhaiCleanDpDma(const void *p, size_t bytes) { cleanRange(p, bytes); }
} // namespace dp
