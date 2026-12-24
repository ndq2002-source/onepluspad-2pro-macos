// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, db63836ae7da5cd70731462f93905010d8fcd364
// Adapted from package/PianoDpu by Leo Zhang. See pins/dp.lock.toml.
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include "DpuHw.h"
#include "DpuSmmu.h"
#include "../../dp/DpExternalModes.h"

namespace sm8750dpu::dp {

// The Erhai cursor windows occupy the original Piano DP range. Require the
// backend to own distinct, guarded mappings above both internal pools.
constexpr unsigned kSlotCount = 2, kDmaPage = 4096;
constexpr uint32_t kSlotSize = smmu::kSlotBytes;
constexpr unsigned kMaxPages = kSlotSize / kDmaPage - 2;
constexpr uint32_t kSlotBase = smmu::cursorSlotIova(smmu::kCursorSlots);
constexpr uint32_t slotIova(unsigned slot) { return kSlotBase + slot * kSlotSize + kDmaPage; }
static_assert(kSlotBase + kSlotCount * kSlotSize <= (1u << 30));
static_assert(!(kSlotBase & ((1u << 21) - 1)));

// Same bandwidth floor as the reference, using the actual Erhai geometry.
constexpr uint64_t kPanelFloor = uint64_t(kPanelWidth) * 4 * modeVtotal(kModes[0]) * kModes[0].hz * 120 / 100;

// From the validated sink EDID. Generation is a nonzero, increasing session
// number, including after retrain on the same attachment. Timing ID is local
// to this generation. The first publisher exposes one admitted RGB8 SST mode.
struct Sink {
  uint16_t manufacturer = 0, product = 0, widthMm = 0, heightMm = 0;
  uint32_t serial = 0;
  uint8_t week = 0;
  uint16_t year = 0;
  struct Name {
    char text[14]{};
    constexpr bool operator==(const Name &) const = default;
  } name{};
  constexpr bool operator==(const Sink &) const = default;
};

struct Head {
  uint64_t generation = 0;
  Sink sink;
  sm8750dp::DpExternalTiming mode{};
  uint32_t timingId = 0;
  uint32_t frame = 0;    // INTF_0 counter, modulo 2^32
  uint8_t frontSlot = 0; // only the other slot may be written by the producer
};

enum class Result : uint32_t { offline, ok, stale, busy, mode, resources, budget, backend, held };

constexpr unsigned kDpIntf = 0;
constexpr unsigned kMaxMixerWidth = 2560;

// A DP pipe is staged on a mixer's first numbered stage under an opaque blend; the base stage blends nothing. The reference never
// blends at a base stage (its stage offset refuses DPU_STAGE_BASE; maxblendstages excludes the base layer) and the panel's live
// paths stage their pipes the same way. The lease saves these mixer words before staging and restores them on the unwind.
constexpr uint32_t kMixerSavedRegs[] = {kLmBgSrcSel, lmStage(0) + kLmFgSrcSel, lmStage(0) + kLmBlendOp, lmStage(0) + kLmConstAlpha,
                                        kLmOpMode};
constexpr unsigned kMixerWords = sizeof kMixerSavedRegs / sizeof kMixerSavedRegs[0];
// A DMA pipe's linear opaque RGB words: SRC_FORMAT (8 bits per component, four unpacked elements, 32 bpp, linear), the B,G,R,X
// unpack pattern, SRC_OP_MODE's pixel-extension override, and the three SW pixel-extension groups (left/right, top/bottom, requested
// pixels). The same words run the panel's cursor on DMA4 (DpuCursorPlan.h); the reference sets the override in every format setup
// and programs the pixel extension for all pipes.
constexpr uint32_t kPipeFormat = 0x236ff, kPipeUnpack = 0x03020001, kPipeOpMode = 1u << 31;
constexpr uint32_t kPipePixelExt[] = {0x100, 0x110, 0x120};
// The stage's blend: the pipe's pixels, none of what is behind them (the panel's overlay base layer's words, DpuOverlayPlan.h).
constexpr uint32_t kPipeStageBlend = 0x100, kPipeStageAlpha = 0x03ff0000;

struct Occupancy {
  uint32_t ctl = 0, lm = 0, fetch = 0, pp = 0, merge = 0, intf = 0;
  // fetch uses the CTL_FETCH_PIPE_ACTIVE bit numbering.
};

struct Budget {
  // Current non-DP requirements, including the protected panel floor.
  uint64_t reservedAverageBps = 0, reservedPeakBps = 0;
  uint32_t inheritedMdpHz = 0; // actual core rate, pinned for the lease
  uint64_t maxAverageBps = 0, maxPeakBps = 0;
  uint32_t maxMdpHz = 0;
  // SSPPs another owner holds by configuration, not by a CTL bit (the CTL_FETCH_PIPE_ACTIVE numbering): never chosen for a pipe.
  uint32_t reservedFetch = UINT32_MAX; // fail closed until the panel owner accounts for parked pipes
};

struct Vote {
  uint64_t activeBps = 0, addedAverageBps = 0, aggregateAverageBps = 0, aggregatePeakBps = 0;
  uint32_t minimumMdpHz = 0, dpPixelHz = 0;
};

struct Connection {
  Sink sink;
  sm8750dp::DpExternalTiming mode;
  sm8750dp::DpLink link;
  uint32_t timingId = sm8750dp::DpExternalModes::kFirstTimingId;
};

struct Pipeline {
  unsigned ctl = 0, firstLm = 0, merge = 0, count = 0, pipe[2]{};
};

struct Timing {
  uint32_t hsync = 0, period = 0, pulse = 0, hctl = 0, vstart = 0, vend = 0, activeVend = 0, polarity = 0;
};

struct Admission {
  uint32_t timingId = 0;
  Result result = Result::offline;
  uint32_t inheritedMdpHz = 0, minimumMdpHz = 0;
};

struct Plan {
  Pipeline path;
  Vote vote;
  Timing timing;
  sm8750dp::DpMsaTu stream;
  uint32_t width = 0, height = 0;
};

struct Frame {
  uint32_t stride = 0, mappedBytes = 0;  // contiguous mapping starting at slotIova(slot), excluding guard pages
};

bool supportsTiming(sm8750dp::DpLink, const sm8750dp::DpExternalTiming &);
Result plan(const Connection &, const Occupancy &, const Budget &, Plan &);

// Synchronous worker callbacks. The owner holds the backend and serializes all
// transactions for this engine. The provider keeps MMIO accessible until release
// succeeds, even after HPD drops. No callback may enter this engine recursively.
struct Backend {
  void *context = nullptr;
  bool (*current)(void *, uint64_t) = nullptr;
  // Supply the protected resource reservations and the concurrent vote ceiling.
  // Also attest that MDSS MMIO can be safely read for the subsequent snapshot.
  bool (*inspect)(void *, Occupancy &, Budget &) = nullptr;
  bool (*read)(void *, uint32_t, uint32_t &) = nullptr; // MDP-relative; false on unavailable read
  bool (*write)(void *, uint32_t, uint32_t) = nullptr; // false if the store was skipped
  void (*barrier)(void *) = nullptr;
  void (*delayUs)(void *, unsigned) = nullptr;

  // Reserve the path, including the sibling LM/PP and shared MERGE_3D. The
  // shared vote owner adds the bandwidth contribution. Preserve the inherited
  // MDP rate and the panel's clocks and votes through release. Pin the established
  // SMMU context and map the dedicated slots without changing the panel's
  // translations. The encoder configures PIXEL0 and P0 after acquire. Always
  // keep mainlink trained. Release must also handle a partial acquire.
  bool (*acquire)(void *, uint64_t, const Plan &) = nullptr;
  // Pin a mapped slot, fence its producer and clean pixels before returning.
  bool (*prepareFrame)(void *, uint64_t, unsigned, Frame &) = nullptr;
  bool (*sendVideo)(void *, uint64_t) = nullptr;
  // Encoder callback like sendVideo. Idempotent idle request, also when sendVideo partially failed or HPD fell.
  // Keep PIXEL0 running to allow INTF_0 to stop at the next frame.
  bool (*idle)(void *, uint64_t) = nullptr;
  // After timing stops, halt the external fetch clients and prove they
  // have drained. Keep fetch halted through route removal.
  bool (*retireFrames)(void *, uint64_t) = nullptr;
  // Retire pins and mappings, release clocks and vote. False for a staged
  // generation unless its fetch was acknowledged halted and routes removed.
  bool (*release)(void *, uint64_t, bool wasStaged) = nullptr;

  void *encoder = nullptr;
  bool (*configure)(void *, const Connection &) = nullptr;
  bool valid() const;
};

class Scanout {
 public:
  bool ownsLease() const { return state != State::free; }
  // The SSPPs reserved from staging through successful release (one bit per kPipes index): what the cursor plane's request path must not take.
  uint32_t heldPipes() const
  {
    if (state == State::free || state == State::acquired) return 0;
    uint32_t mask = 0;
    for (unsigned i = 0; i < active.path.count; ++i) mask |= 1u << active.path.pipe[i];
    return mask;
  }
  const char *stopStage() const
  {
    if (state == State::staged) return videoAttempted ? "idle" : "timing";
    if (state == State::stopped) return "vbif";
    if (state == State::retired) return "ctl-unbind";
    return ownsLease() ? "release" : "source-or-aux";
  }
  Result connect(uint64_t generation, Connection, const Backend &, sm8750dp::DpExternalModes *choices = nullptr);
  const char *startStage() const { return stageName; }
  Admission admission() const { return initial; }
  uint32_t attemptedId() const { return attempted; }
  Result present(uint64_t generation, unsigned slot);
  Result disconnect(uint64_t generation);
  Head head();
  void revoke() { if (state == State::online) state = State::staged; }

 private:
  enum class State : uint8_t { free, acquired, staged, online, stopped, retired, unbound };
  State state = State::free;
  const char *stageName = "offline";
  Admission initial{};
  uint32_t attempted = 0;
  bool videoAttempted = false;
  bool writeFailed = false;
  uint64_t epoch = 0;
  uint32_t muxFlags = 0;
  Backend io;
  Plan active;
  Head info;
  // Each mixer's base source select, first numbered stage (source, blend op, constant alpha) and op mode as found before the
  // lease staged the pipe (UINT32_MAX: the word could not be read, which refuses the connect before anything is staged). The
  // unwind ends the two selects at "none" and writes the other three back word for word.
  uint32_t mixer[2][kMixerWords]{};

  bool current() const { return io.current(io.context, epoch); }
  Result unwind(Result error);
  uint32_t read(uint32_t reg) const
  {
    uint32_t value;
    return io.read(io.context, reg, value) ? value : UINT32_MAX;
  }
  void write(uint32_t reg, uint32_t value) { writeFailed |= !io.write(io.context, reg, value); }
  Result inspect(Occupancy &) const;
  void saveMixers();
  void stage();
  void restoreMixers();
  void route(bool enable);
  void stageFrame(unsigned slot, const Frame &);
  bool flush(bool full);
  bool latch(unsigned slot, const Frame &, uint32_t &frame) const;
  bool stopTiming() const;
};

}  // namespace sm8750dpu::dp
