// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include "Sm8750DpScanout.h"
#include "../../dp/DpHotplug.h"
#include "../../dp/DpSource.h"
#include "../../dp/Sm8750DpVideo.h"

namespace sm8750dpu::dp {

// One serialized worker and stable transport per connector. Transport provides
// the AUX channel and clock leases, powered DP register windows and a DPU backend. Its
// epoch advances for every new stream, including a retrain on the same cable.
template <class Transport>
class ExternalDisplay : public sm8750dp::DpSource<sm8750dp::Sm8750DpVideo<Transport>> {
  using Source = sm8750dp::DpSource<sm8750dp::Sm8750DpVideo<Transport>>;
 public:
  using Source::Source;
  sm8750dp::DpHotplugStatus hpd(bool high, bool irq, unsigned lanes)
  {
    const auto status = port.hpd(*this, high, irq, lanes);
    if (status != sm8750dp::DpHotplugStatus::Active && status != sm8750dp::DpHotplugStatus::StreamFailed &&
        status != sm8750dp::DpHotplugStatus::Held) startResult = Result::offline;
    return status;
  }

  const char *stopStage() const { return scanout.stopStage(); }
  bool retireOutput() { return hpd(false, false, 0) == sm8750dp::DpHotplugStatus::Disconnected; }

  const sm8750dp::DpHotplug &discovery() const { return port; }
  Result startResult = Result::offline;
  const char *startStage() const { return startResult == Result::offline ? "offline" : scanout.startStage(); }
  uint32_t attemptedId() const { return startResult == Result::offline ? 0 : scanout.attemptedId(); }
  Admission admission() const { return startResult == Result::offline ? Admission{} : scanout.admission(); }
  Head head()
  {
    const auto current = scanout.head();
    return current.generation && this->videoReady() ? current : Head{};
  }
  Result present(uint64_t epoch, unsigned slot)
  {
    auto result = scanout.present(epoch, slot);
    // Failed video is source loss, not an unplug. Preserve discovery
    // while the report worker reads it outside the frame request lock.
    if (result == Result::ok && !this->videoReady())
      result = scanout.disconnect(epoch) == Result::ok ? Result::backend : Result::held;
    if (port.status() == sm8750dp::DpHotplugStatus::Active &&
        (result == Result::held || !scanout.ownsLease())) {
      const bool held = result == Result::held || !Source::teardown();
      port.sourceLost(held);
      if (held) return Result::held;
    }
    return result;
  }

 private:
  friend class sm8750dp::DpHotplug;
  sm8750dp::DpHotplug port{sm8750dp::DpHotplug::Output::Board, supportsTiming};
  Scanout scanout;
  uint64_t generation = 0;

  bool startBoardStream(sm8750dp::DpLink link, sm8750dp::DpExternalModes &modes,
                        const sm8750dp::EdidInfo &edid)
  {
    // Prefer advertised UHD60 on a capable link, even if the base DTD is UHD30.
    // drm_modes.c:1287-1308 rounds for comparison only. Keep the EDID
    // pixel clock and prefer exact 60 over fractional 59.94 when both fit.
    uint32_t bestRefresh = 0;
    for (size_t i = 0; i < modes.count; ++i) {
      const auto &m = modes.modes[i];
      if (m.horizontal.active == 3840 && m.vertical.active == 2160 && m.refresh16_16 > bestRefresh &&
          ((m.refresh16_16 + (1u << 15)) >> 16) == 60) {
        modes.selected = i;
        bestRefresh = m.refresh16_16;
      }
    }
    const auto &mode = modes.modes[modes.selected];
    Sink sink{edid.vendorCode, edid.productCode, edid.widthMm, edid.heightMm, edid.serial, edid.week, edid.year};
    for (unsigned i = 0; i < sizeof(sink.name.text); ++i) sink.name.text[i] = edid.name[i];
    const Connection connection{sink, mode, link, modes.timingId(modes.selected)};
    startResult = Result::offline;
    generation = this->nextStreamGeneration();
    if (!generation) return false;
    auto io = this->scanoutBackend();
    io.encoder = this;
    io.configure = [](void *p, const Connection &c) {
      return sm8750dp::prepareSstVideo(*static_cast<ExternalDisplay *>(p), c.link, c.mode);
    };
    io.sendVideo = [](void *p, uint64_t) {
      return sm8750dp::sendSstVideo(*static_cast<ExternalDisplay *>(p));
    };
    io.idle = [](void *p, uint64_t) { return static_cast<ExternalDisplay *>(p)->idleVideo(); };
    startResult = scanout.connect(generation, connection, io, &modes);
    return startResult == Result::ok;
  }

  // This owner always uses the board path. Do not bypass scanout.
  bool startStream(sm8750dp::DpLink, const sm8750dp::DpExternalTiming &) { return false; }

  bool teardown()
  {
    if (scanout.ownsLease()) {
      // connect already tried to retire. Only a subsequent disconnect may retry.
      if (port.status() == sm8750dp::DpHotplugStatus::StreamFailed) return false;
      if (scanout.disconnect(generation) != Result::ok) return false;
    }
    return Source::teardown();
  }
};

} // namespace sm8750dpu::dp
