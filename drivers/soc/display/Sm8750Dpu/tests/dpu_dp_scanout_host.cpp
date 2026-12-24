// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, db63836ae7da5cd70731462f93905010d8fcd364
// Adapted from package/PianoDpu by Leo Zhang. See pins/dp.lock.toml.
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Sm8750ExternalDisplay.h"
#include "Sm8750DpFrames.h"
#include <cstring>
#include "Sm8750DmaFixture.h"
#include "../../../dp/tests/DpHandoffModel.h"
#undef CHECK
#include <cstdio>
#include <cstdlib>
#include <map>
#include <vector>

using namespace sm8750dpu;
using namespace sm8750dpu::dp;


static unsigned checks;
#define CHECK(expr) do { ++checks; if (!(expr)) { std::fprintf(stderr, "%d: %s\n", __LINE__, #expr); std::abort(); } } while (0)

constexpr Connection mode(sm8750dp::DpExternalAxis h, sm8750dp::DpExternalAxis v, uint32_t clock)
{
  const uint32_t pixels = uint32_t(h.total) * v.total;
  return {{0x4c2d, 0x1234, 527, 296, 12345},
          {h, v, clock, uint32_t(((uint64_t(clock) << 16) + pixels / 2) / pixels)},
          {sm8750dp::kDpHbr2Khz, 4}};
}

constexpr auto hd = mode({2200, 1920, 44, 148, 88, true}, {1125, 1080, 5, 36, 4, true}, 148500000);
constexpr auto qhd = mode({2720, 2560, 32, 80, 48, true}, {1481, 1440, 5, 33, 3, false}, 241500000);
constexpr auto uhd = mode({4400, 3840, 88, 296, 176, true}, {2250, 2160, 10, 72, 8, true}, 594000000);
static_assert(kModes[0].hz == 120);
constexpr Budget budget{kPanelFloor,
                        800000000, 575000000, 10000000000, 4500000000, 575000000, 0};
constexpr Occupancy panel{1, 15, (15u << 16), 15, 3, 6};

static void modesAndReservations()
{
  Plan p;
  CHECK(plan(hd, panel, budget, p) == Result::ok);
  CHECK(p.path.ctl == 1 && p.path.firstLm == 4 && p.path.merge == 2 && p.path.count == 1);
  CHECK(p.path.pipe[0] == 6);
  CHECK(p.width == 1920 && p.height == 1080);
  CHECK(p.vote.activeBps == 497664000 && p.vote.addedAverageBps == 622080000);
  CHECK(p.vote.aggregateAverageBps == budget.reservedAverageBps + 622080000);
  CHECK(p.vote.dpPixelHz == 74250000 && p.vote.minimumMdpHz == 156000000);
  CHECK(p.timing.hsync == (1100u << 16 | 22) && p.timing.period == 1237500 && p.timing.pulse == 5500);
  CHECK(p.timing.hctl == (1099u << 16 | 140) && p.timing.vstart == 49640);
  CHECK(p.timing.vend == 1237499 && p.timing.activeVend == 1237639 && p.timing.polarity == 0);
  CHECK(p.stream.hTotal == 2200 && p.stream.hStart == 192 && p.stream.vStart == 41);
  CHECK(plan(qhd, panel, budget, p) == Result::ok && p.path.count == 1);
  CHECK(p.width == 2560 && p.timing.hsync == (1360u << 16 | 16) && p.timing.polarity == 2);
  CHECK(p.vote.activeBps == 884006832 && p.vote.addedAverageBps == 1091011765);
  CHECK(plan(uhd, panel, budget, p) == Result::ok && p.path.count == 2);
  CHECK(p.path.pipe[0] == 6 && p.path.pipe[1] == 7);
  CHECK(p.vote.activeBps == 1990656000 && p.vote.addedAverageBps == 2488320000);
  CHECK(p.vote.aggregateAverageBps == budget.reservedAverageBps + 2488320000);
  CHECK(p.vote.dpPixelHz == 297000000 && p.timing.hsync == (2200u << 16 | 44) && p.timing.period == 4950000);

  auto limit = budget;
  limit.maxAverageBps = budget.reservedAverageBps + 2488320000;
  CHECK(plan(uhd, panel, limit, p) == Result::ok);
  --limit.maxAverageBps;
  CHECK(plan(uhd, panel, limit, p) == Result::budget && plan(qhd, panel, limit, p) == Result::ok);
  limit = budget;
  limit.reservedAverageBps = UINT64_MAX;
  CHECK(plan(hd, panel, limit, p) == Result::budget);
  limit = budget;
  limit.maxPeakBps = budget.reservedPeakBps - 1;
  CHECK(plan(uhd, panel, limit, p) == Result::budget);
  limit = budget;
  --limit.reservedAverageBps;
  CHECK(plan(hd, panel, limit, p) == Result::budget);
  limit = budget;
  --limit.reservedPeakBps;
  CHECK(plan(hd, panel, limit, p) == Result::budget);
  limit = budget;
  limit.maxMdpHz = budget.inheritedMdpHz - 1;
  CHECK(plan(hd, panel, limit, p) == Result::budget);
  limit = budget;
  limit.inheritedMdpHz = 156000000;
  CHECK(plan(hd, panel, limit, p) == Result::ok && p.vote.minimumMdpHz == 156000000);
  CHECK(plan(qhd, panel, limit, p) == Result::budget && p.vote.minimumMdpHz == 337000000);
  limit.inheritedMdpHz = 337000000;
  CHECK(plan(qhd, panel, limit, p) == Result::ok);
  limit.inheritedMdpHz = 574999999;
  CHECK(plan(uhd, panel, limit, p) == Result::budget);
  limit.inheritedMdpHz = 575000000;
  CHECK(plan(uhd, panel, limit, p) == Result::ok && p.vote.minimumMdpHz == 575000000);
  limit.inheritedMdpHz = 336999999;
  CHECK(plan(qhd, panel, limit, p) == Result::budget);
  limit = budget;
  limit.inheritedMdpHz = limit.maxMdpHz = 575000001;
  CHECK(plan(hd, panel, limit, p) == Result::budget);
  limit = budget;
  limit.reservedAverageBps = 28000000000;
  limit.maxAverageBps = UINT64_MAX;
  CHECK(plan(hd, panel, limit, p) == Result::budget);
  const auto shortBlank = mode(hd.mode.horizontal, {1104, 1080, 5, 15, 4, true}, 145728000);
  CHECK(plan(shortBlank, panel, budget, p) == Result::ok && p.vote.addedAverageBps == 890265600);

  CHECK(supportsTiming(uhd.link, uhd.mode));
  auto bad = uhd;
  bad.link.lanes = 2;
  CHECK(plan(bad, panel, budget, p) == Result::mode);
  bad = hd;
  bad.link.lanes = 2;
  CHECK(plan(bad, panel, budget, p) == Result::ok);
  bad = hd;
  bad.mode.horizontal.syncWidth++;
  bad.mode.horizontal.backPorch--;
  CHECK(!supportsTiming(bad.link, bad.mode));
  CHECK(plan(bad, panel, budget, p) == Result::mode);
  bad = hd;
  bad.mode.vertical.total++;
  CHECK(plan(bad, panel, budget, p) == Result::mode);
  bad = hd;
  const auto fractional = mode(uhd.mode.horizontal, uhd.mode.vertical, 296704000);
  CHECK(plan(fractional, panel, budget, p) == Result::ok);
  CHECK(plan(mode(uhd.mode.horizontal, uhd.mode.vertical, 296000000), panel, budget, p) == Result::mode);
  bad.mode.refresh16_16--;
  CHECK(plan(bad, panel, budget, p) == Result::mode);
  bad = hd;
  bad.mode.pixelHz = UINT32_MAX;
  CHECK(plan(bad, panel, budget, p) == Result::mode);
  bad = hd;
  bad.mode.vertical = {};
  CHECK(plan(bad, panel, budget, p) == Result::mode);
  bad = hd;
  bad.sink.manufacturer = 0;
  CHECK(plan(bad, panel, budget, p) == Result::mode);

  for (auto mask : {1u, 8u}) {
    auto busy = panel;
    busy.intf |= mask;
    CHECK(plan(hd, busy, budget, p) == Result::resources);
  }
  auto busy = panel;
  busy.ctl = 0x3f;
  CHECK(plan(hd, busy, budget, p) == Result::resources);
  busy = panel;
  busy.ctl |= 2;
  busy.pp |= 1u << 5;
  busy.fetch |= 1u << 2;
  CHECK(plan(hd, busy, budget, p) == Result::ok);
  CHECK(p.path.ctl == 2 && p.path.firstLm == 6 && p.path.pipe[0] == 7);
  CHECK(plan(uhd, busy, budget, p) == Result::resources);
  busy.merge |= 1u << 3;
  CHECK(plan(hd, busy, budget, p) == Result::resources);
  busy = panel;
  busy.lm |= 1u << 4 | 1u << 7;
  CHECK(plan(hd, busy, budget, p) == Result::resources);
}

namespace {
constexpr uint32_t ctl1 = kCtlBase + kCtlStride;
struct Board {
  enum Event { acquire, prepare, flush, start, send, idle, stop, retire, reset, release };
  std::map<uint32_t, uint32_t> regs;
  std::vector<Event> events;
  Scanout engine;
  dmacheck::Fixture *mapping = nullptr;
  uint64_t epoch = 1;
  uint32_t ctl = ctl1;
  uint32_t skipStore = UINT32_MAX, ignoreStore = UINT32_MAX;
  uint32_t reserveFetch = 0;   // SSPPs reserved to another owner by configuration (the cursor plane's pipe on the daily line)
  unsigned flushEdges = 0, submissions = 0, pendingTicks = 0, freezeAfter = 0;
  unsigned writes = 0, delays = 0, dropAfter = 0;
  bool vote = false, refuseAcquire = false, refuseFrame = false, refuseSend = false, refuseIdle = false,
       refuseOnce = false, refuseRetire = false, refuseRelease = false, stuckStart = false, stuckFlush = false, stuckStop = false,
       stuckReset = false, malformedFrame = false, collideDuringAcquire = false, inspectDenied = false,
       loseDuringPrepare = false, loseDuringInspect = false, unreadableFrame = false, ignoreUnbind = false, ignoreStop = false,
       unreadableMixer = false, retired = false;

  uint32_t mdpRate = budget.inheritedMdpHz;
  Board()
  {
    regs = {
      {kCtlBase + kCtlIntfActive, 6}, {kCtlBase + kCtlLayerActive, 15}, {kCtlBase + kCtlFetchActive, 15u << 16},
      {kCtlBase + kCtlPipeActive, 15u << 16}, {kCtlBase + kCtlMerge3dActive, 3}, {kCtlBase + kCtlDscActive, 3},
      {kCtlBase + kCtlIntfMaster, 2},
      {kIntfBase + kIntfStride + kIntfEn, 1}, {kIntfBase + 2 * kIntfStride + kIntfEn, 1},
      {kIntfBase + kIntfStride + kIntfStatus, 1}, {kIntfBase + 2 * kIntfStride + kIntfStatus, 1},
      {kIntfBase + 2 * kIntfStride + kIntfMux, 1}, {kIntfBase + kIntfMux, 0x40f},
      {kTopSplitEn, 1}, {kTopIntrEn, 1u << 27}, {kPipes[0].base + kSrc0Addr, 0xfc800000},
      {kPipes[1].base + kSrc0Addr, 0xfc800000}, {kLmBase + kLmBgSrcSel, 0xc040},
      {kDsppBase + kPcc, 1}, {kMerge3dBase[0] + 4, 3}, {kDscBase + kDscEnc[0], 1},
    };
  }

  uint32_t read(uint32_t off) const
  {
    auto it = regs.find(off);
    return it == regs.end() ? 0 : it->second;
  }

  void write(uint32_t off, uint32_t value)
  {
    // Independent write-domain check. Every top, panel, DSPP, DSC, PP,
    // VBIF and SMMU register is outside the fixture's writable region.
    const bool allowed = (off >= ctl && off < ctl + kCtlStride) ||
                         (off >= kIntfBase && off < kIntfBase + kIntfStride) ||
                         (off >= kLmBase + 4 * kLmStride && off < kLmBase + 6 * kLmStride) ||
                         (off >= kPipes[6].base && off <= kPipes[7].base + kOpMode + 0x200) ||
                         (off >= kMerge3dBase[2] && off <= kMerge3dBase[2] + 4);
    CHECK(allowed && vote);
    if (off == ctl + kCtlFlush) events.push_back(flush);
    if (off == ctl + kCtlSwReset) {
      CHECK(retired);
      events.push_back(reset);
    }
    if (off == kIntfBase + kIntfEn) {
      CHECK(value || !retired);
      events.push_back(value ? start : stop);
    }
    if (ignoreStop && off == kIntfBase + kIntfEn && !value) return;
    if (ignoreUnbind && off == kIntfBase + kIntfMux && (value & 0xfu) == 0xfu) return;
    regs[off] = value;
    writes++;
  }

  void tick()
  {
    if (++delays == dropAfter) epoch++;
    if (!stuckStart && read(kIntfBase + kIntfEn)) regs[kIntfBase + kIntfStatus] = 1;
    if (!stuckStop && !read(kIntfBase + kIntfEn)) regs[kIntfBase + kIntfStatus] = 0;
    if (read(kIntfBase + kIntfStatus) && (!freezeAfter || delays <= freezeAfter)) regs[kIntfBase + kIntfFrameCount]++;
    if (pendingTicks)
      --pendingTicks;
    else if (!stuckFlush)
      regs[ctl + kCtlFlush] = 0;
    if (!stuckReset && read(ctl + kCtlSwReset)) {
      regs[ctl + kCtlSwReset] = 0;
      regs[ctl + kCtlFlush] = 0;
    }
  }

  static Board &at(void *p) { return *static_cast<Board *>(p); }

  Backend backend()
  {
    return {this,
      [](void *p, uint64_t g) { return g == at(p).epoch; },
      [](void *p, Occupancy &, Budget &b) {
        auto &board = at(p);
        if (board.loseDuringInspect) ++board.epoch;
        b = budget;
        b.inheritedMdpHz = board.mdpRate;
        b.reservedFetch = board.reserveFetch;
        return !board.inspectDenied;
      },
      [](void *p, uint32_t off, uint32_t &value) {
        auto &b = at(p);
        if (b.unreadableFrame && off == kIntfBase + kIntfFrameCount) return false;
        // A mixer word the lease cannot read is never written back at the unwind: the connect must refuse first.
        if (b.unreadableMixer && off == kLmBase + 4 * kLmStride + lmStage(0) + kLmConstAlpha) return false;
        value = b.read(off);
        return true;
      },
      [](void *p, uint32_t off, uint32_t v) {
        auto &b = at(p);
        if (off == b.skipStore) {
          b.skipStore = UINT32_MAX;
          return false;
        }
        if (off != b.ignoreStore || !v) b.write(off, v);
        if (off == b.ctl + kCtlFlush && v && b.read(kIntfBase + kIntfEn)) {
          ++b.submissions;
          if (b.flushEdges) {
            --b.flushEdges;
            b.tick();
          }
        }
        return true;
      },
      [](void *) {},
      [](void *p, unsigned) { at(p).tick(); },
      [](void *p, uint64_t, const Plan &config) {
        auto &b = at(p);
        b.events.push_back(acquire);
        CHECK(config.vote.aggregateAverageBps > budget.reservedAverageBps);
        b.vote = true;
        b.retired = false;
        b.ctl = kCtlBase + config.path.ctl * kCtlStride;
        if (b.collideDuringAcquire) b.regs[b.ctl + kCtlIntfActive] = 2;
        return !b.refuseAcquire;
      },
      [](void *p, uint64_t, unsigned slot, Frame &frame) {
        auto &b = at(p);
        b.events.push_back(prepare);
        if (b.loseDuringPrepare) ++b.epoch;
        if (b.refuseFrame) return false;
        frame = {b.malformedFrame ? 1u : 16384u, 16384u * 2160};
        if (b.mapping) {
          auto &m = *b.mapping;
          std::vector<uint64_t> pages(frame.mappedBytes / kDmaPage);
          for (size_t i = 0; i < pages.size(); ++i)
            pages[i] = dmacheck::framePa + (slot + 1) * kSlotSize + i * kDmaPage;
          if (!m.arena.owns(slot) && !m.arena.map(slot, pages.data(), pages.size(), m.bank, m)) return false;
          if (!m.arena.usable(slot)) return false;
          CHECK(m.lookup(slotIova(slot)).pa == pages.front() && !m.lookup(slotIova(slot) - 1).ok);
        }
        return true;
      },
      [](void *p, uint64_t) {
        auto &b = at(p);
        b.events.push_back(send);
        CHECK(b.engine.head().generation == 0);
        return !b.refuseSend;
      },
      [](void *p, uint64_t) {
        auto &b = at(p);
        b.events.push_back(idle);
        CHECK(!b.engine.head().generation && !b.retired && b.read(kIntfBase + kIntfEn));
        return !b.refuseIdle;
      },
      [](void *p, uint64_t) {
        auto &b = at(p);
        b.events.push_back(retire);
        CHECK(!b.read(kIntfBase + kIntfEn) && !b.read(kIntfBase + kIntfStatus));
        CHECK(!b.engine.head().generation && b.vote);
        if (b.refuseOnce) { b.refuseOnce = false; return false; }
        if (b.refuseRetire) return false;
        b.retired = true;
        return true;
      },
      [](void *p, uint64_t, bool wasStaged) {
        auto &b = at(p);
        b.events.push_back(release);
        CHECK(!b.engine.head().generation && !b.read(kIntfBase + kIntfStatus));
        CHECK(wasStaged == b.retired);
        if (b.mapping && !b.mapping->arena.retire(!wasStaged || b.retired, b.mapping->bank, *b.mapping)) return false;
        if (!b.refuseRelease) b.vote = false;
        return !b.refuseRelease;
      }, this, [](void *, const Connection &) { return true; }};
  }

  void connect(const Connection &c = hd) { CHECK(engine.connect(epoch, c, backend()) == Result::ok && vote); }
};

// The mixers as an unused pair is found (hotplug): nothing staged, arbitrary blend op, constant alpha and op mode.
constexpr uint32_t kFoundBlend = 0x250, kFoundAlpha = 0x01ff0000, kFoundOpMode[2] = {0x3, 0x80000005};
void seedUnusedMixers(Board &b)
{
  for (unsigned i = 0; i < 2; ++i) {
    const uint32_t m = kLmBase + (4 + i) * kLmStride;
    b.regs[m + kLmBgSrcSel] = 0xc0c0;
    b.regs[m + lmStage(0) + kLmFgSrcSel] = 0xc0c0;
    b.regs[m + lmStage(0) + kLmBlendOp] = kFoundBlend;
    b.regs[m + lmStage(0) + kLmConstAlpha] = kFoundAlpha;
    b.regs[m + kLmOpMode] = kFoundOpMode[i];
  }
}

// While the lease is up each pipe carries the live DMA4 cursor's words (the op-mode override, format, unpack, a zero pixel
// extension whose window is the source size) and sits on its mixer's first numbered stage under the opaque blend; the base stage
// and the stages above blend nothing, and each mixer keeps the op-mode bits it was found with.
void stagedWords(const Board &b, unsigned count, uint32_t width, uint32_t height, unsigned firstPipe = 6)
{
  const uint32_t w = width / count, size = height << 16 | w;
  for (unsigned i = 0; i < count; ++i) {
    const uint32_t s = kPipes[firstPipe + i].base, m = kLmBase + (4 + i) * kLmStride;
    CHECK(b.read(s + kOpMode) == kPipeOpMode && b.read(s + kSrcFormat) == kPipeFormat && b.read(s + kUnpack) == kPipeUnpack);
    CHECK(b.read(s + kSrcSize) == size && b.read(s + kOutSize) == size && b.read(s + kSrcXy) == i * w);
    for (uint32_t ext : kPipePixelExt) CHECK(b.read(s + ext) == 0 && b.read(s + ext + 4) == 0 && b.read(s + ext + 8) == size);
    CHECK(b.read(m + kLmBgSrcSel) == 0xc0c0 && b.read(m + kLmOutSize) == size);
    // DMA2 and DMA3 cover adjacent windows in one plane. Each mixer sees the same pair.
    CHECK(b.read(s + kOutXy) == i * w);
    CHECK(b.read(m + lmStage(0) + kLmFgSrcSel) == (count == 2 ? 0x0302u : 0xc000u | kPipes[firstPipe].id) &&
          b.read(m + lmStage(0) + kLmBlendOp) == kPipeStageBlend && b.read(m + lmStage(0) + kLmConstAlpha) == kPipeStageAlpha);
    for (unsigned stage = 1; stage < kLmStages; ++stage) CHECK(b.read(m + lmStage(stage) + kLmFgSrcSel) == 0xc0c0);
    CHECK(b.read(m + kLmOpMode) == ((i ? 0x80000000u : 0u) | (kFoundOpMode[i] & 0x7fffffffu)));
  }
}

// After the unwind the two source selects are "none" and the other three words are the found ones.
void restoredWords(const Board &b, unsigned count)
{
  for (unsigned i = 0; i < count; ++i) {
    const uint32_t m = kLmBase + (4 + i) * kLmStride;
    CHECK(b.read(m + kLmBgSrcSel) == 0xc0c0 && b.read(m + lmStage(0) + kLmFgSrcSel) == 0xc0c0);
    CHECK(b.read(m + lmStage(0) + kLmBlendOp) == kFoundBlend && b.read(m + lmStage(0) + kLmConstAlpha) == kFoundAlpha &&
          b.read(m + kLmOpMode) == kFoundOpMode[i]);
  }
}

// Reject a missing panel reservation even if every CTL looks free.
void reservedPipe()
{
  Plan p;
  CHECK(plan(hd, panel, Budget{}, p) == Result::resources);
  constexpr uint32_t cursorPipe = 1u << kPipes[6].activeBit;
  Board free;
  free.reserveFetch = 0x33; // DMA0/1 and both cursor pipes parked
  free.connect(uhd);
  CHECK(free.engine.heldPipes() == ((1u << 6) | (1u << 7)));
  CHECK(free.engine.disconnect(1) == Result::ok && free.engine.heldPipes() == 0);
  free.epoch = 2;
  free.connect();
  CHECK(free.engine.heldPipes() == (1u << 6) && free.read(kPipes[6].base + kSrc0Addr) == slotIova(0));
  CHECK(free.engine.disconnect(2) == Result::ok && free.engine.heldPipes() == 0);

  Board wide;
  seedUnusedMixers(wide);
  wide.reserveFetch = cursorPipe;
  CHECK(wide.engine.connect(1, uhd, wide.backend()) == Result::resources && !wide.writes && wide.events.empty() &&
        !wide.engine.ownsLease() && !wide.engine.heldPipes());
  wide.epoch = 2;
  wide.connect();
  CHECK(wide.engine.heldPipes() == (1u << 7) && wide.read(kPipes[7].base + kSrc0Addr) == slotIova(0));
  CHECK(!wide.read(kPipes[6].base + kSrc0Addr) && !wide.read(kPipes[6].base + kSrcFormat) && !wide.read(kPipes[6].base + kOpMode));
  stagedWords(wide, 1, hd.mode.horizontal.active, hd.mode.vertical.active, 7);
  CHECK(wide.engine.disconnect(2) == Result::ok && !wide.engine.heldPipes());
  restoredWords(wide, 1);

  // Hold both fetch clients through a failed release.
  wide.reserveFetch = 0;
  wide.epoch = 3;
  CHECK(wide.engine.connect(3, uhd, wide.backend()) == Result::ok);
  wide.refuseRelease = true;
  CHECK(wide.engine.disconnect(3) == Result::held && wide.engine.heldPipes() == (3u << 6));
  wide.refuseRelease = false;
  CHECK(wide.engine.disconnect(3) == Result::ok && !wide.engine.heldPipes());
  Board publishing;
  publishing.connect();
  publishing.refuseRetire = true;
  CHECK(publishing.engine.disconnect(1) == Result::held && publishing.engine.heldPipes() == (1u << 6));
  publishing.refuseRetire = false;
  CHECK(publishing.engine.disconnect(1) == Result::ok && publishing.engine.heldPipes() == 0);
}

void hotplug()
{
  Board b;
  seedUnusedMixers(b);
  const auto panelRegs = b.regs;
  b.regs[kIntfBase + kIntfFrameCount] = UINT32_MAX - 1;
  b.connect(uhd);
  using E = Board::Event;
  CHECK(b.events == std::vector<E>({E::acquire, E::prepare, E::flush, E::start, E::send}));
  CHECK(b.engine.head().generation == 1 && b.engine.head().frontSlot == 0 && b.engine.head().frame == 0);
  stagedWords(b, 2, uhd.mode.horizontal.active, uhd.mode.vertical.active);
  CHECK(b.read(ctl1 + kCtlIntfActive) == 1 && b.read(ctl1 + kCtlLayerActive) == 0x30);
  CHECK(b.read(ctl1 + kCtlFetchActive) == 0xc && b.read(ctl1 + kCtlMerge3dActive) == 4);
  CHECK(b.read(kIntfBase + kIntfMux) == 0x404 && b.read(kMerge3dBase[2] + 4) == 3);
  CHECK(b.read(kPipes[7].base + kSrcXy) == 1920 && b.read(kPipes[7].base + kSrc0Addr) == slotIova(0));
  CHECK(b.read(kIntfBase + kIntfConfig2) == 0x11);
  CHECK(b.engine.present(0, 1) == Result::stale && b.engine.present(1, 0) == Result::busy);
  b.malformedFrame = true;
  const auto before = b.writes;
  CHECK(b.engine.present(1, 1) == Result::backend && b.writes == before && b.engine.head().frontSlot == 0);
  b.malformedFrame = false;
  CHECK(b.engine.present(1, 1) == Result::ok && b.engine.head().frontSlot == 1);
  CHECK(b.read(kPipes[6].base + kSrc0Addr) == slotIova(1) && b.read(kPipes[7].base + kSrc0Addr) == slotIova(1));
  b.epoch++;
  CHECK(!b.engine.head().generation && b.engine.connect(b.epoch, hd, b.backend()) == Result::busy);
  CHECK(b.engine.disconnect(b.epoch) == Result::stale && b.vote);
  b.events.clear();
  CHECK(b.engine.disconnect(1) == Result::ok && !b.vote);
  CHECK(b.events == std::vector<E>({E::idle, E::stop, E::retire, E::reset, E::release}));
  CHECK(b.engine.disconnect(1) == Result::ok);
  CHECK(b.read(kIntfBase + kIntfMux) == 0x40f && !b.read(ctl1 + kCtlIntfActive));
  CHECK(!b.read(kMerge3dBase[2] + 4) && !b.read(kPipes[7].base + kSrc0Addr));
  restoredWords(b, 2);
  for (auto [reg, value] : panelRegs)
    if (reg != kIntfBase + kIntfMux) CHECK(b.read(reg) == value);
  b.connect();
  stagedWords(b, 1, hd.mode.horizontal.active, hd.mode.vertical.active);
  CHECK(b.engine.present(1, 0) == Result::stale && b.engine.disconnect(1) == Result::stale);
  CHECK(b.engine.head().generation == 2 && b.engine.disconnect(2) == Result::ok);
  restoredWords(b, 1);
  CHECK(b.engine.connect(2, hd, b.backend()) == Result::stale);
}

void failures()
{
  for (const auto &mode : {hd, uhd}) {
    Board b;
    b.connect(mode);
    const unsigned start = b.delays;
    b.regs[kIntfBase + kIntfFrameCount] = UINT32_MAX;
    CHECK(b.engine.present(1, 1) == Result::ok && b.delays == start + 1 && b.engine.head().frame == 0);
    b.pendingTicks = 1;
    CHECK(b.engine.present(1, 0) == Result::ok && b.delays == start + 3);
    // An earlier edge with FLUSH pending cannot retire a slot when the counter then stalls.
    b.pendingTicks = 1;
    b.freezeAfter = b.delays + 1;
    b.refuseRetire = true;
    CHECK(b.engine.present(1, 1) == Result::held && b.vote && !b.engine.head().generation);
    b.refuseRetire = false;
    CHECK(b.engine.disconnect(1) == Result::ok);
  }
  // An edge alone cannot distinguish an accepted flush from an ignored store.
  for (unsigned fault : {0u, 1u, 2u, 3u, 4u}) {
    Board b;
    b.connect(uhd);
    b.regs[kIntfBase + kIntfFrameCount] = UINT32_MAX;
    b.flushEdges = fault == 1 ? 2 : 1;
    if (fault == 2) b.ignoreStore = ctl1 + kCtlFlush;
    if (fault == 3) b.dropAfter = b.delays + 1;
    if (fault == 4) b.unreadableFrame = true;
    b.refuseRetire = true;
    CHECK(b.engine.present(1, 1) == (fault ? Result::held : Result::ok));
    CHECK(b.submissions == (fault >= 3 ? 1u : 2u));
    CHECK(fault ? !b.engine.head().generation : b.engine.head().frontSlot == 1);
    b.refuseRetire = false;
    CHECK(b.engine.disconnect(1) == Result::ok);
  }
  // A running INTF and zero CTL_FLUSH do not prove a skipped flush or a
  // silently ignored source update. Retire before the old slot can be reused.
  for (unsigned failure = 0; failure < 3; ++failure) {
    Board b;
    b.connect(uhd);
    if (failure == 0)
      b.skipStore = ctl1 + kCtlFlush;
    else if (failure == 1)
      b.ignoreStore = ctl1 + kCtlFlush;
    else
      b.ignoreStore = kPipes[7].base + kSrc0Addr;
    b.refuseRetire = true;
    CHECK(b.engine.present(1, 1) == Result::held && b.vote && !b.engine.head().generation);
    CHECK(b.engine.present(1, 0) == Result::offline && b.events.back() == Board::retire);
    b.refuseRetire = false;
    CHECK(b.engine.disconnect(1) == Result::ok && !b.vote);
  }
  {
    Board b;
    b.connect();
    b.skipStore = ctl1 + kCtlSwReset;
    CHECK(b.engine.disconnect(1) == Result::held && b.vote && b.retired);
    CHECK(b.events.back() == Board::retire);
    CHECK(b.engine.disconnect(1) == Result::ok && !b.vote);
  }

  for (auto failure : {&Board::inspectDenied, &Board::refuseAcquire, &Board::refuseFrame,
                        &Board::malformedFrame, &Board::collideDuringAcquire, &Board::stuckStart, &Board::refuseSend}) {
    Board b;
    b.*failure = true;
    const auto result = b.engine.connect(1, hd, b.backend());
    CHECK(result == (failure == &Board::collideDuringAcquire ? Result::resources : Result::backend));
    CHECK(!b.engine.ownsLease() && !b.vote && !b.engine.head().generation);
    if (failure != &Board::stuckStart && failure != &Board::refuseSend) CHECK(!b.writes);
  }

  for (auto failure : {&Board::stuckStop, &Board::refuseIdle, &Board::refuseRetire,
                        &Board::stuckReset, &Board::ignoreUnbind, &Board::refuseRelease}) {
    Board b;
    b.connect();
    b.*failure = true;
    CHECK(b.engine.disconnect(1) == Result::held && b.vote && !b.engine.head().generation);
    const char *step = failure == &Board::stuckStop ? "timing" : failure == &Board::refuseIdle ? "idle" :
                       failure == &Board::refuseRetire ? "vbif" : failure == &Board::refuseRelease ? "release" : "ctl-unbind";
    CHECK(!std::strcmp(b.engine.stopStage(), step));
    if (failure == &Board::stuckStop || failure == &Board::refuseIdle) CHECK(!b.retired);
    if (failure == &Board::refuseIdle || failure == &Board::refuseRetire)
      CHECK(b.read(ctl1 + kCtlIntfActive) == 1 && (b.read(kIntfBase + kIntfMux) & 0xfu) == 4);
    if (failure == &Board::refuseRetire)
      CHECK(!b.retired && b.read(kIntfBase + kIntfEn) == 0 && b.events.back() == Board::retire);
    CHECK(b.engine.present(1, 1) == Result::offline);
    CHECK(b.engine.connect(2, hd, b.backend()) == Result::busy);
    b.*failure = false;
    CHECK(b.engine.disconnect(1) == Result::ok && !b.vote && !b.engine.ownsLease());
  }

  Board b;
  b.connect();
  b.stuckFlush = true;
  b.dropAfter = b.delays + 1;
  CHECK(b.engine.present(1, 1) == Result::stale && !b.vote && !b.engine.head().generation);
  CHECK(b.engine.connect(1, hd, b.backend()) == Result::stale);
  b.stuckFlush = false;
  b.connect();
  CHECK(b.engine.disconnect(2) == Result::ok && !b.vote);

  Board c;
  c.regs[kIntfBase + 3 * kIntfStride + kIntfStatus] = 1;
  CHECK(c.engine.connect(1, hd, c.backend()) == Result::resources && !c.writes);
  c.regs[kIntfBase + 3 * kIntfStride + kIntfStatus] = 0;
  c.regs[kCtlBase + kCtlFlush] = 1u << kPipes[6].flushBit;
  CHECK(c.engine.connect(1, uhd, c.backend()) == Result::resources && !c.writes);
  c.regs[kCtlBase + kCtlFlush] = 0;
  c.regs[kCtlBase + kCtlLayerActive] = UINT32_MAX;
  CHECK(c.engine.connect(1, hd, c.backend()) == Result::backend && !c.writes);

  Board parked;
  parked.regs[kCtlBase + kCtlIntfActive] = 4;
  CHECK(parked.engine.connect(1, hd, parked.backend()) == Result::resources && parked.events.empty());
  Board moved;
  moved.regs[kIntfBase + kIntfStride + kIntfMux] = 4;
  CHECK(moved.engine.connect(1, hd, moved.backend()) == Result::resources && moved.events.empty());
  Board stagedPipe;
  stagedPipe.regs[kLmBase + lmStage(3) + kLmFgSrcSel] = 0xc002;
  CHECK(stagedPipe.engine.connect(1, uhd, stagedPipe.backend()) == Result::resources && stagedPipe.events.empty());

  Board changed;
  changed.loseDuringInspect = true;
  CHECK(changed.engine.connect(1, hd, changed.backend()) == Result::stale && changed.events.empty());
  changed.loseDuringInspect = false;
  changed.connect();
  changed.loseDuringPrepare = changed.refuseFrame = true;
  CHECK(changed.engine.present(2, 1) == Result::stale && !changed.vote && !changed.engine.head().generation);

  Board failedRead;
  failedRead.connect();
  const auto frame = failedRead.engine.head().frame;
  failedRead.unreadableFrame = true;
  CHECK(failedRead.engine.head().generation == 1 && failedRead.engine.head().frame == frame);
  CHECK(failedRead.engine.present(1, 1) == Result::backend && !failedRead.vote);

  Board failedStop;
  failedStop.stuckStart = failedStop.ignoreStop = true;
  CHECK(failedStop.engine.connect(1, hd, failedStop.backend()) == Result::held && failedStop.vote && !failedStop.retired);
  failedStop.ignoreStop = false;
  CHECK(failedStop.engine.disconnect(1) == Result::ok && !failedStop.vote && failedStop.retired);

  // The mixers' found words: one the lease cannot read refuses the connect before anything is staged (nothing is ever written
  // back from an unknown word); a restore store that fails keeps the lease until the retry reads back.
  Board blind;
  blind.unreadableMixer = true;
  CHECK(blind.engine.connect(1, hd, blind.backend()) == Result::backend && !blind.engine.ownsLease() && !blind.vote);
  for (uint32_t word : {kLmBgSrcSel, lmStage(0) + kLmFgSrcSel, lmStage(0) + kLmBlendOp, lmStage(0) + kLmConstAlpha, kLmOpMode}) {
    Board r;
    seedUnusedMixers(r);
    r.connect(uhd);
    r.skipStore = kLmBase + 5 * kLmStride + word;
    CHECK(r.engine.disconnect(1) == Result::held && r.vote && !r.engine.head().generation);
    CHECK(r.engine.disconnect(1) == Result::ok && !r.vote && !r.engine.ownsLease());
    restoredWords(r, 2);
  }
}
}  // namespace

struct Dock : sm8750dp::test::Handoff {
  uint8_t spread = 0xff;
  sm8750dp::DpAuxStatus auxWrite(uint32_t addr, const uint8_t *bytes, size_t size)
  {
    if (addr == 0x107 && size == 2) spread = bytes[0];
    return Handoff::auxWrite(addr, bytes, size);
  }
  Board board;
  std::map<uint32_t, uint32_t> qmp{{0x32f0, 1}, {0x32c8, 3}, {0x3ce4, 3}};
  bool linkOn = false, stall = false, stale = false, keepClock = false;
  unsigned pllStarts = 0, polls = 0;
  Dock() { regs[0xaf55000] = 0; }
  bool phyReady() { return true; }
  void writeQmp(uint32_t reg, uint32_t value)
  {
    CHECK(reg >= 0x3000 && reg < 0x4000);
    if (reg == 0x3118) ++pllStarts;
    qmp[reg] = value;
  }
  uint32_t readQmp(uint32_t reg) { ++polls; return qmp.at(reg); }
  std::map<uint32_t, uint32_t> cc{{0x804c, 1u<<31}, {0x8050, 1u<<31}, {0x8054, 1u<<31},
    {0x8058, 1u<<31}, {0x805c, 1u<<31}, {0x8060, 1u<<31}, {0x8208, 0x400}, {0x81ec, 1}};
  uint32_t ignored = 0, stuck = 0, irq = 0x124;
  bool noIdle = false, noReady = false, sticky = false, dropRestore = false;
  unsigned idleCommands = 0, videoCommands = 0;
  bool coreReady() { return true; }
  uint32_t readCc(uint32_t reg) { return cc[reg]; }
  void busyWaitUs(unsigned us) { CHECK(us == 10); }
  void sleepUs(unsigned lo, unsigned hi) { CHECK(lo == 1000 && lo <= hi); }
  void writeCc(uint32_t reg, uint32_t value)
  {
    if (ignored == reg) return;
    if (reg == 0x81e8 || reg == 0x8204) {
      cc[reg] = reg == stuck ? value : (value & ~1u);
      return;
    }
    if (reg == 0x804c || reg == 0x8054 || reg == 0x805c) {
      const bool on = value & 1;
      if (reg == 0x804c) {
        if (on) {
          CHECK(qmp.at(0x3c10) == 0x19 && qmp.at(0x3118) == 0x20 && cc[0x81ec] == 0x101);
          const auto div = qmp.at(0x3c70);
          phy.rateKhz = div == 2 ? 540000 : qmp.at(0x303c) == 5 ? 162000 : 270000;
        } else {
          CHECK(!clockOwned && !(regs.at(0xaf55000) & 1));
          if (keepClock) return;
        }
        linkOn = on;
      }
      if (reg == 0x805c) {
        CHECK(linkOn && cc[0x8054] == 1);
        clockOwned = on;
        if (on) divider = {cc[0x820c], cc[0x8210], cc[0x8214], cc[0x8208]};
      }
      cc[reg] = on ? 1u : 1u<<31;
    } else cc[reg] = value;
  }
  uint32_t readP0(uint32_t reg) { CHECK(clockOwned); return regs[0xaf56000 + reg]; }
  void writeP0(uint32_t reg, uint32_t value)
  {
    CHECK(clockOwned);
    if (ignored != 0xaf56000 + reg) regs[0xaf56000 + reg] = value;
  }
  uint32_t readAhb(uint32_t reg) { CHECK(!reg || reg == 0x24); return reg ? irq : pixelRevision; }
  void writeAhb(uint32_t reg, uint32_t value)
  {
    CHECK(reg == 0x24 && (value & 0x100));
    if (dropRestore && (value & 0x124) == 0x124) return;
    irq = (value & 0x124) | ((irq & 9) & ~(sticky ? 0u : value >> 1));
  }
  void delayUs(unsigned us)
  {
    if (stale && us == 2000) signal(false);
    Handoff::delayUs(us);
  }
  uint32_t readLink(uint32_t reg)
  {
    CHECK(linkOn);
    if (reg == 0x40 && videoSent) { ++waits; return readyWord; }
    if (reg == 0x40) return stall ? 0 : regs.at(0xaf55004) << 3;
    return regs[0xaf55000 + reg];
  }
  void writeLink(uint32_t reg, uint32_t value)
  {
    CHECK(linkOn);
    if (ignored == 0xaf55000 + reg) return;
    regs[0xaf55000 + reg] = value;
    if (reg == 4 && value == 0x80) {
      CHECK(board.vote && board.read(kIntfBase + kIntfEn) && board.events.back() == Board::start);
      CHECK(clockOwned && !videoSent && !(irq & 5));
      board.events.push_back(Board::send);
      ++videoCommands;
      videoSent = true;
      if (!noReady) irq |= 1;
      return;
    }
    if (reg == 4 && value == 0x100) {
      CHECK(clockOwned && !(irq & 0x28));
      CHECK(!board.retired && board.vote && board.read(kIntfBase + kIntfEn));
      board.events.push_back(Board::idle);
      ++idleCommands;
      if (!noIdle) { irq |= 8; videoSent = false; }
      return;
    }
    if (reg == 8) phy.lanes = 1 + ((value >> 4) & 3);
    if (reg == 4) pattern = sm8750dp::DpTrainingPattern(value ? __builtin_ctz(value) + 1 : 0);
  }
  uint64_t nextStreamGeneration() { return board.epoch; }
  Backend scanoutBackend() { return board.backend(); }

};

static void desktop()
{
  using Status = sm8750dp::DpHotplugStatus;
  for (unsigned failure : {0u, 1u, 2u}) {
    using namespace sm8750dp;
    DpSource<Sm8750DpVideo<Dock>> dock;
    dock.signal(true, false, 4);
    dock.run();
    DpReceiverCaps caps{};
    EdidInfo edid{};
    CHECK(DpHotplug::readSink(dock, caps, edid) == Status::Active);
    caps.maxRateKhz = kDpHbr3Khz;
    caps.downspread = true;
    if (failure == 1) dock.ignored = 0x8054;
    if (failure == 2) dock.signal(false);
    const auto result = DpHotplug::train(dock, 2, caps, DpHotplug::Output::Board);
    CHECK(result.status == (failure ? DpTrainStatus::PhyError : DpTrainStatus::Trained));
    CHECK(result.link.rateKhz == kDpHbr2Khz && result.link.lanes == 2);
    if (!failure) CHECK(!result.downspread && dock.spread == 0);
    CHECK(dock.retireOutput() && !dock.linkOn && !dock.clockOwned && !dock.videoCommands);
    CHECK(dock.cc.at(0x81ec) == 1 && dock.teardowns == 1);
  }
  for (unsigned blocked : {0x820cu, 0x805cu, 0xaf56014u, 0xaf55010u}) {
    ExternalDisplay<Dock> dock;
    dock.signal(true);
    dock.run();
    dock.ignored = blocked;
    CHECK(dock.hpd(true, false, 4) == Status::StreamFailed);
    CHECK(!dock.linkOn && !dock.clockOwned && !dock.videoCommands && !dock.head().generation);
    CHECK(dock.cc.at(0x8208) == 0x400 && dock.cc.at(0x81ec) == 1);
  }
  {
    ExternalDisplay<Dock> dock;
    dock.signal(true);
    dock.run();
    dock.ignored = 0x8054;
    dock.keepClock = true;
    CHECK(dock.hpd(true, false, 4) == Status::Held && dock.linkOn);
    CHECK(dock.qmp.at(0x3c18) != 2 && !dock.videoCommands && dock.cc.at(0x81ec) == 0x101);
    dock.keepClock = false;
    CHECK(dock.retireOutput() && !dock.linkOn && dock.cc.at(0x81ec) == 1);
  }
  for (unsigned rcg : {0x81e8u, 0x8204u}) {
    ExternalDisplay<Dock> dock;
    dock.signal(true);
    dock.run();
    dock.stuck = rcg;
    CHECK(dock.hpd(true, false, 4) == Status::Held && !dock.videoCommands);
    CHECK(!dock.retireOutput());
    dock.stuck = dock.cc[rcg] = 0;
    CHECK(dock.retireOutput() && !dock.linkOn && !dock.clockOwned);
    CHECK(dock.cc.at(0x8208) == 0x400 && dock.cc.at(0x81ec) == 1);
  }
  {
    ExternalDisplay<Dock> dock;
    dock.signal(true);
    dock.run();
    dock.cc[0x81ec] = 0x101;
    dock.stuck = 0x81e8;
    CHECK(dock.hpd(true, false, 4) == Status::Held && dock.qmp.at(0x3c18) != 2);
    CHECK(!dock.retireOutput());
    dock.stuck = dock.cc[0x81e8] = 0;
    CHECK(dock.retireOutput() && !dock.linkOn);
  }
  for (bool timeout : {true, false}) {
    ExternalDisplay<Dock> dock;
    dock.signal(true);
    dock.run();
    dock.dropRestore = true;
    dock.noReady = timeout;
    CHECK(dock.hpd(true, false, 4) == Status::Held && dock.clockOwned && !(dock.irq & 4));
    CHECK(!dock.retireOutput() && !dock.idleCommands && dock.linkOn);
    dock.dropRestore = false;
    CHECK(dock.retireOutput() && dock.irq == 0x124 && dock.idleCommands == 1);
  }
  for (bool sticky : {false, true}) {
    ExternalDisplay<Dock> dock;
    dock.signal(true);
    dock.run();
    dock.irq |= 1;
    dock.sticky = sticky;
    dock.noReady = true;
    CHECK(dock.hpd(true, false, 4) == (sticky ? Status::Held : Status::StreamFailed) && !dock.head().generation);
    if (sticky) {
      dock.sticky = false;
      CHECK(dock.retireOutput());
    }
    CHECK(dock.videoCommands == !sticky && dock.idleCommands == !sticky);
    CHECK(!dock.linkOn && !dock.clockOwned && (dock.irq & 0x124) == 0x124);
  }
  {
    ExternalDisplay<Dock> dock;
    dock.signal(true);
    dock.run();
    CHECK(dock.hpd(true, false, 4) == Status::Active);
    CHECK(dock.discovery().edid.modeCount && dock.discovery().training.attempts);
    dock.noIdle = true;
    dock.irq |= 8;
    CHECK(!dock.retireOutput() && dock.clockOwned && dock.linkOn && dock.videoSent);
    dock.noIdle = false;
    CHECK(dock.retireOutput() && !dock.linkOn && !dock.clockOwned && dock.idleCommands == 2);
    CHECK(dock.regs.at(0xaf56014) == 2 && dock.irq == 0x124);
    // Next AUX claim failed, no call into activate for this sink.
    const auto &next = dock.discovery();
    CHECK(!next.edid.modeCount && !next.training.attempts && !next.report.version && !next.receiver.revision);
  }
  for (unsigned fault : {0u, 1u, 2u, 3u}) {
    ExternalDisplay<Dock> dock;
    dock.signal(true);
    dock.run();
    if (!fault) dock.qmp[0x32c8] = 1;
    if (fault == 1) dock.stall = true;
    if (fault == 2) dock.stale = true;
    if (fault == 3) dock.qmp[0x3ce4] = UINT32_MAX;
    CHECK(dock.hpd(true, false, 4) == Status::TrainFailed);
    // PLL timeout reads C_READY, CMN twice (1 + 21 polls), park and AUX restore.
    CHECK(dock.pllStarts == 1 && dock.polls == (fault == 0 ? 25u : fault == 1 ? 8u : 6u) && !dock.linkOn && !dock.head().generation);
    CHECK(!dock.videoSent && dock.qmp.at(0x3c18) == (dock.stale ? 2u : 0x67u));
  }
  {
    ExternalDisplay<Dock> dock;
    dock.signal(true);
    dock.run();
    dock.maxTrainedLanes = 2;
    CHECK(dock.hpd(true, false, 4) == Status::Active && dock.pllStarts == 4);
    dock.keepClock = true;
    CHECK(!dock.retireOutput() && dock.linkOn);
    CHECK(dock.hpd(true, false, 4) == Status::Held && dock.pllStarts == 4);
    dock.keepClock = false;
    CHECK(dock.hpd(false, false, 0) == Status::Disconnected && !dock.linkOn);
  }
  for (unsigned lanes : {2u, 4u}) for (unsigned reverse : {0u, 1u}) {
    ExternalDisplay<Dock> dock;
    auto interlaced = sm8750dp::test::kHd60;
    interlaced[17] |= 0x80;
    // 4096x2160 is a valid DP raster but exceeds this scanout. The other
    // three modes exercise link budget and selection after DPU filtering.
    dock.sinkEdid = sm8750dp::test::makeEdid(interlaced, {{2, 3, 9, 0, 0x44, 16, 95, 97, 102}});
    dock.signal(true, false, lanes == 2 ? 4 : 3, reverse, lanes == 2 ? 3 : 2);
    dock.run();
    CHECK(dock.hpd(true, false, lanes) == Status::Active);
    const auto head = dock.head();
    CHECK(head.mode.horizontal.active == 3840 && head.mode.vertical.active == 2160);
    CHECK(head.mode.pixelHz == (lanes == 2 ? 297000000u : 594000000u));
    CHECK(dock.linkOn && dock.pllStarts == 1 && dock.qmp.at(0x3c1c) == (reverse ? 0x4cu : 0x5cu));
    CHECK(dock.qmp.at(0x3454) == (lanes == 4 || reverse ? 0x3fu : 0x15u));
    CHECK(dock.qmp.at(0x3854) == (lanes == 4 || !reverse ? 0x3fu : 0x15u));
    CHECK(dock.regs.at(0xaf55038) == 0xe4 && (dock.regs.at(0xaf55008) & 0x40));
    CHECK(head.timingId == (lanes == 2 ? 1001u : 1002u));
    CHECK(dock.hpd(false, false, 0) == Status::Disconnected);
  }
  for (bool failRead : {true, false}) {
    struct Sleeping : Dock {
      bool rejectRead;
      sm8750dp::DpAuxStatus auxRead(uint32_t addr, uint8_t *bytes, size_t size) {
        if (addr == 0x600 && rejectRead) return sm8750dp::DpAuxStatus::Nack;
        return Dock::auxRead(addr, bytes, size);
      }
      sm8750dp::DpAuxStatus auxWrite(uint32_t addr, const uint8_t *bytes, size_t size) {
        if (addr == 0x600) return sm8750dp::DpAuxStatus::Timeout;
        return Dock::auxWrite(addr, bytes, size);
      }
    };
    ExternalDisplay<Sleeping> dock;
    dock.rejectRead = failRead;
    dock.signal(true);
    dock.run();
    CHECK(dock.hpd(true, false, 4) == Status::PowerFailed);
    CHECK(dock.discovery().training.status == sm8750dp::DpTrainStatus::NotStarted);
    CHECK(dock.discovery().training.auxStatus == (failRead ? sm8750dp::DpAuxStatus::Nack : sm8750dp::DpAuxStatus::Timeout));
    CHECK(!dock.edidReads && !dock.pllStarts && !dock.board.writes && !dock.linkOn);
  }
  for (unsigned lanes : {2u, 4u}) for (bool exact : {false, true}) {
    // Prefer UHD30 in the base block. Second DTD is CTA UHD60 at
    // 594 MHz / 1.001 rounded to the EDID 10 kHz clock unit.
    ExternalDisplay<Dock> dock;
    auto slow = sm8750dp::test::kUhd60;
    slow[0] = uint8_t(29700);
    slow[1] = 29700 >> 8;
    dock.sinkEdid = sm8750dp::test::makeEdid(slow, {{2, 3, 6, 0, 0x41, uint8_t(exact ? 97 : 16)}});
    auto fractional = sm8750dp::test::kUhd60;
    fractional[0] = uint8_t(59341);
    fractional[1] = 59341 >> 8;
    sm8750dp::test::Block base{};
    std::copy_n(dock.sinkEdid.begin(), base.size(), base.begin());
    std::copy(fractional.begin(), fractional.end(), base.begin() + 72);
    sm8750dp::test::checksum(base, 0, 127);
    std::copy(base.begin(), base.end(), dock.sinkEdid.begin());
    dock.signal(true, false, lanes == 2 ? 4 : 3, 1, lanes == 2 ? 3 : 2);
    dock.run();
    CHECK(dock.hpd(true, false, lanes) == Status::Active);
    CHECK(dock.head().mode.pixelHz == (lanes == 2 ? 297000000u : exact ? 594000000u : 593410000u));
    CHECK(dock.head().timingId == (lanes == 2 ? 1000u : exact ? 1002u : 1001u));
    CHECK(dock.retireOutput());
  }
  for (unsigned rate : {575000000u, 156000000u, 1u}) {
    ExternalDisplay<Dock> dock;
    dock.board.mdpRate = rate;
    dock.sinkEdid = sm8750dp::test::makeEdid(sm8750dp::test::kHd60, {{2, 3, 6, 0, 0x41, 97}});
    dock.signal(true, false, 3, 0, 2);
    dock.run();
    const auto status = dock.hpd(true, false, 4);
    const auto first = dock.admission();
    CHECK(first.timingId && first.inheritedMdpHz == rate && first.minimumMdpHz == 575000000);
    CHECK(first.result == (rate == 575000000 ? Result::ok : Result::budget));
    if (rate == 1) {
      CHECK(status == Status::StreamFailed && dock.startResult == Result::budget && !dock.videoCommands);
      CHECK(!dock.board.writes && !dock.head().generation);
    } else {
      CHECK(status == Status::Active && dock.videoCommands == 1);
      const auto &table = dock.discovery().modes();
      CHECK(dock.head().timingId == table.timingId(table.selected));
      CHECK(dock.head().mode.pixelHz == (rate == 575000000 ? 594000000u : 148500000u));
    }
    CHECK(dock.retireOutput());
    CHECK(!dock.admission().timingId);
  }
  for (bool lostVideo : {false, true}) for (bool held : {false, true}) {
    ExternalDisplay<Dock> dock;
    dock.sinkEdid = sm8750dp::test::makeEdid(sm8750dp::test::kUhd60);
    dock.signal(true);
    dock.run();
    CHECK(dock.hpd(true, false, 4) == Status::Active);
    dock.board.malformedFrame = true;
    CHECK(dock.present(1, 1) == Result::backend && dock.hpd(true, false, 4) == Status::Active);
    dock.board.malformedFrame = false;
    if (lostVideo) dock.readyWord = 0;
    else dock.board.skipStore = ctl1 + kCtlFlush;
    dock.board.refuseRetire = held;
    CHECK(dock.present(1, 1) == (held ? Result::held : Result::backend));
    CHECK(!dock.head().generation && dock.clockOwned == held && dock.board.vote == held);
    CHECK(dock.hpd(true, false, 4) == (held ? Status::Held : Status::StreamFailed));
    CHECK(dock.discovery().edid.modeCount && dock.discovery().training.attempts);
    dock.board.refuseRetire = false;
    CHECK(dock.hpd(false, false, 0) == Status::Disconnected && !dock.clockOwned);
  }
  for (bool fail : {false, true}) {
    ExternalDisplay<Dock> dock;
    dock.sinkEdid = sm8750dp::test::makeEdid(sm8750dp::test::kUhd60);
    dock.signal(true);
    dock.run();
    dock.board.reserveFetch = 0x33;
    dmacheck::Fixture mapping(smmu::Stage::s1);
    dock.board.mapping = &mapping;
    dock.board.refuseOnce = fail;
    dock.readyWord = fail ? 0 : 1;
    CHECK(dock.hpd(true, false, 4) == (fail ? Status::Held : Status::Active));
    CHECK(dock.videoSent == !fail && dock.idleCommands == unsigned(fail) && dock.waits == (fail ? 11u : 1u) && dock.divider.m == 11 && dock.divider.d == 0xffcd);
    CHECK(dock.board.read(ctl1 + kCtlFetchActive) == 12);
    CHECK(dock.board.read(kPipes[7].base + kSrcXy) == 1920);
    CHECK(mapping.arena.owns(0));
    if (fail) {
      CHECK(!dock.head().generation && dock.board.vote && dock.clockOwned);
      CHECK(!dock.board.refuseOnce);
      dock.board.refuseRetire = true;
      CHECK(dock.hpd(true, true, 4) == Status::Held && dock.waits == 11);
      CHECK(dock.hpd(false, false, 0) == Status::Held && dock.clockOwned);
      CHECK(mapping.arena.owns(0));
      dock.board.refuseRetire = false;
    } else {
      const auto head = dock.head();
      CHECK(head.generation == 1 && head.sink.manufacturer == 0x5274);
      CHECK(head.mode.horizontal.active == 3840 && head.mode.vertical.active == 2160);
      CHECK(dock.present(1, 1) == Result::ok && dock.head().frontSlot == 1);
      CHECK(mapping.arena.owns(1));
      CHECK(dock.present(2, 0) == Result::stale);
      CHECK(dock.board.read(kPipes[6].base + kSrc0Addr) == slotIova(1));
      dock.readyWord = UINT32_MAX;
      CHECK(!dock.head().generation);
      dock.readyWord = 0;
      CHECK(dock.present(1, 0) == Result::backend);
      CHECK(!dock.head().generation && !dock.clockOwned && !dock.board.vote);
    }
    CHECK(dock.hpd(false, false, 0) == Status::Disconnected);
    CHECK(!mapping.arena.owns(0) && !mapping.arena.owns(1) && mapping.root == mapping.primarySnapshot);
    CHECK(!dock.head().generation && !dock.clockOwned && !dock.board.vote);
  }
}

static void desktopPixels()
{
  for (unsigned width : {1366u, 1920u, 3840u}) {
    const unsigned height = width == 3840 ? 2160 : 768;
    const unsigned stride = width * 4, pitch = (stride + 63) & ~63u;
    std::vector<uint8_t> src(stride * height), dst(pitch * height + 1, 0xfe);
    for (unsigned i = 0; i < src.size(); ++i) src[i] = uint8_t(i * 17 + i / stride);
    sm8750dp::DpExternalTiming mode{};
    mode.horizontal.active = width;
    mode.vertical.active = height;
    Pixels frame{src.data(), stride, src.size()};
    CHECK(frame.valid(mode));
    CHECK(frame.transfer(dst.data(), pitch, width, height, std::memcpy));
    for (unsigned y = 0; y < height; ++y) {
      CHECK(!std::memcmp(&src[y * stride], &dst[y * pitch], stride));
      if (pitch > stride) CHECK(dst[y * pitch + stride] == 0xfe);
    }
    CHECK(dst.back() == 0xfe);
    CHECK(!frame.transfer(dst.data(), stride - 1, width, height, std::memcpy));
    --frame.bytes;
    CHECK(!frame.valid(mode) && !frame.transfer(dst.data(), pitch, width, height, std::memcpy));
  }
}

static void acquisitionFailures()
{
  FirstAcquireFailure first;
  Acquisition attempt{};
  attempt.attempted = true;
  CHECK(attempt.checkBus(2, 1, 1));
  CHECK(!attempt.checkBus(2, 2, 0) && !std::strcmp(attempt.failure, "vbif-request"));
  first.update(1, 2, attempt);
  CHECK(!attempt.checkBus(2, 0, 2) && !std::strcmp(attempt.failure, "vbif-status"));
  first.update(1, 2, attempt);
  first.update(1, 2, {}); // later AUX timeout
  CHECK(!std::strcmp(first.error.failure, "vbif-request") && first.error.observed == 2);
  CHECK(!attempt.checkBus(2, UINT32_MAX, 0) && !std::strcmp(attempt.failure, "vbif-read"));
  first.update(1, 3, {});
  CHECK(!first.error.failure);
  attempt.fail("mm0-vote", 44, 33, -5);
  attempt.reg = 0xd04;
  attempt.seen = 1;
  first.update(1, 3, attempt);
  attempt = {};
  attempt.attempted = true;
  CHECK(first.error.reg == 0xd04 && first.error.seen == 1);
  attempt.fail("dma-sync", 1);
  CHECK(first.error.rc == -5 && first.error.detail == 44 && first.error.observed == 33);
  first.update(2, 3, attempt);
  CHECK(!std::strcmp(first.error.failure, "dma-sync") && first.error.detail == 1);
  Acquisition success{};
  success.attempted = true;
  first.update(2, 3, success);
  CHECK(!first.error.failure);
  first.update(2, 3, attempt);
  first.update(0, 0, {});
  CHECK(!first.error.failure);
}

int main()
{
  Connector offline{};
  offline.head.mode = offlineCanvas();
  CHECK(!offline.live() && offline.head.mode == hd.mode);
  CHECK(offline.bytes() == 1920 * 1080 * 4);
  const auto panel = renderLimits(nullptr);
  CHECK(panel.width == kRenderMaxWidth && panel.height == kRenderMaxHeight);
  for (const auto *mode : {&hd.mode, &uhd.mode}) {
    const auto limits = renderLimits(mode);
    CHECK(limits.width >= 2 * 2560 && limits.height >= 2 * 1440);
    CHECK(limits.pixels() == panel.pixels());
  }
  CHECK(renderLimits(&offline.head.mode).width == renderLimits(&uhd.mode).width);
  Connector connected{{1, hd.sink, hd.mode}, 1};
  CHECK(connected.live() && !connected.matches(offline));
  CHECK(connected.bytes() == 1920 * 1080 * 4);
  auto next = connected;
  ++next.token;
  CHECK(!connected.matches(next));
  next = connected;
  ++next.head.generation;
  CHECK(!connected.matches(next));
  next.head.mode = uhd.mode;
  CHECK(next.bytes() == 3840 * 2160 * 4);
  next.head.mode.vertical.active = UINT16_MAX;
  CHECK(!next.bytes());
  acquisitionFailures();
  desktopPixels();
  desktop();
  modesAndReservations();
  reservedPipe();
  hotplug();
  failures();
  std::printf("Sm8750Dpu DP scanout: %u checks, 0 failures\n", checks);
}
