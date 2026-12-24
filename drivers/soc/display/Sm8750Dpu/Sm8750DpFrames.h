// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, db63836ae7da5cd70731462f93905010d8fcd364
// Adapted from package/PianoDpu by Leo Zhang. See pins/dp.lock.toml.
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include "Sm8750DpScanout.h"

namespace sm8750dpu::dp {
// One result per acquisition. Release may perform further RPMh operations
// before the port worker can report the original error.
struct Acquisition {
  const char *failure = nullptr;
  uint32_t detail = 0, observed = 0;
  int rc = 0;
  uint32_t step = 0, reg = 0, expect = 0, seen = 0;
  bool attempted = false;

  bool fail(const char *reason, uint32_t expected = 0, uint32_t actual = 0, int error = 0)
  {
    failure = reason;
    detail = expected;
    observed = actual;
    rc = error;
    return false;
  }

  bool checkBus(uint32_t mask, uint32_t request, uint32_t status)
  {
    if (request == UINT32_MAX || status == UINT32_MAX) return fail("vbif-read", request, status);
    if (request & mask) return fail("vbif-request", mask, request);
    if (status & mask) return fail("vbif-status", mask, status);
    return true;
  }
};

struct FirstAcquireFailure {
  uint64_t route = 0, sink = 0;
  Acquisition error{};

  void update(uint64_t r, uint64_t s, const Acquisition &attempt)
  {
    if (route != r || sink != s || (attempt.attempted && !attempt.failure)) *this = {};
    if (attempt.failure && !error.failure) *this = {r, s, attempt};
  }
};

struct Pixels {
  const void *address;
  uint32_t stride;
  size_t bytes;

  bool valid(const sm8750dp::DpExternalTiming &mode) const
  {
    return address && stride && stride == mode.horizontal.active * 4u && bytes &&
           bytes == uint64_t(stride) * mode.vertical.active && bytes <= kMaxPages * kDmaPage;
  }

  template<class Copy>
  bool transfer(void *target, uint32_t pitch, uint32_t width, uint32_t height, Copy copy) const
  {
    if (!address || !target || !height || !width || uint64_t(width) * 4 != stride ||
        pitch < stride || uint64_t(pitch) * height > kMaxPages * kDmaPage ||
        uint64_t(stride) * height != bytes) return false;
    if (pitch == stride) copy(target, address, bytes);
    else for (unsigned y = 0; y < height; ++y)
      copy(static_cast<uint8_t *>(target) + y * pitch, static_cast<const uint8_t *>(address) + y * stride, stride);
    return true;
  }
};
// Scratch geometry for the disconnected IOMFB default surface only.
constexpr sm8750dp::DpExternalTiming offlineCanvas()
{
  constexpr auto t = sm8750dp::edid_detail::vicTiming(16);
  constexpr uint16_t w = t.hActive + t.hBlank, h = t.vActive + t.vBlank;
  return {{w, t.hActive, t.hSyncWidth, uint16_t(t.hBlank - t.hSyncOffset - t.hSyncWidth), t.hSyncOffset, t.hSyncPositive},
          {h, t.vActive, t.vSyncWidth, uint16_t(t.vBlank - t.vSyncOffset - t.vSyncWidth), t.vSyncOffset, t.vSyncPositive},
          t.pixelKhz * 1000, uint32_t((uint64_t(t.pixelKhz) * 1000 << 16) / (w * h))};
}

// The physical connector outlives the AUX session and its scanout slots.
// A retrain can reuse the same geometry, so compare both identities.
struct Connector {
  Head head{};
  uint64_t token = 0;

  bool live() const { return token && head.generation; }
  bool matches(const Connector &other) const {
    return token == other.token && head.generation == other.head.generation;
  }
  size_t bytes() const {
    const auto &m = head.mode;
    const auto n = uint64_t(m.horizontal.active) * m.vertical.active * 4;
    return m.refresh16_16 && n <= kMaxPages * kDmaPage ? n : 0;
  }
};

// SkyLight reported the offline 1080p limit on an attached UHD display.
// Publish the compositor input budget independently of the sink and DMA slots.
// 2560x1440 at 2x uses the same pixel count as the 4608x3200 panel budget.
struct RenderLimits {
  uint32_t width, height;
  constexpr uint64_t pixels() const { return uint64_t(width) * height; }
};

constexpr RenderLimits renderLimits(const sm8750dp::DpExternalTiming *external)
{
  return external ? RenderLimits{5120, 2880} : RenderLimits{kRenderMaxWidth, kRenderMaxHeight};
}

constexpr auto kWatchHead = "ErhaiDpWatch";
constexpr auto kHeadQuery = "ErhaiDpHead";
constexpr auto kFrameSubmit = "ErhaiDpSubmit";

extern "C" {
bool ErhaiDpDmaHealthy();
const char *ErhaiPrepareDpSlot(unsigned slot, uint32_t bytes, void *&pixels);
bool ErhaiRetireDpDma(bool drained);
void ErhaiCleanDpDma(const void *, size_t);
}
}
