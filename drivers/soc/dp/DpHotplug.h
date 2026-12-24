// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, 751a0a12a6169c1af1d1d9f3e2b7ae2a8bd004cb
// SPDX-License-Identifier: BSD-2-Clause-Patent
// Hotplug state machine for one routed SST sink. Events are serialized.
#pragma once
#include "DpStream.h"

namespace sm8750dp {

enum class DpHotplugStatus : uint8_t {
  Disconnected, Active, InvalidPinLanes, EdidAuxError, BadEdid, TrainFailed, NoMode, StreamFailed,
  NoSink, UnsupportedTopology, Held, PowerFailed,
};

struct EdidReport {
  EdidFailure failure{};
  DpAuxStatus aux = DpAuxStatus::Ack;
  uint8_t version = 0, revision = 0;
  const char *result = "unread";

  void record(EdidStatus status)
  {
    switch (status) {
      case EdidStatus::Ok: result = "ok"; break;
      case EdidStatus::InvalidSize: result = "size"; break;
      case EdidStatus::BadHeader: result = "header"; break;
      case EdidStatus::BadChecksum: result = "checksum"; break;
      case EdidStatus::UnsupportedVersion: result = "version"; break;
      case EdidStatus::BadManufacturer: result = "vendor"; break;
      case EdidStatus::BadTiming: result = "timing"; break;
      case EdidStatus::BadExtension: result = "extension"; break;
    }
  }
};

constexpr uint32_t kDpSinkCount = 0x200;
constexpr size_t kDpHpdIrqBytes = 8; // DPCD 0x200–0x207
constexpr size_t kDpEdidAuxChunk = 16;
static_assert(kEdidBlockBytes % kDpEdidAuxChunk == 0);
constexpr unsigned kDpEdidAuxAttempts = 4, kDpEdidAuxRetryDelayUs = 400;

constexpr unsigned dpSinkCount(uint8_t byte, uint8_t revision)
{
  return (byte & 0x3f) | (revision >= 0x12 ? (byte & 0x80) >> 1 : 0);
}

struct DpHpdIrq {
  unsigned sinkCount = 0;
  uint8_t serviceVector = 0;
  bool contentProtectionReady = false, downstreamChanged = false, linkStatusUpdated = false, linkHealthy = false;
};

inline bool parseDpHpdIrq(const uint8_t *bytes, size_t length, uint8_t revision, unsigned lanes, DpHpdIrq &irq)
{
  irq = {};
  if (!bytes || length < kDpHpdIrqBytes || !validDpLaneCount(lanes)) return false;
  irq.sinkCount = dpSinkCount(bytes[0], revision);
  irq.serviceVector = bytes[1] & (revision >= 0x12 ? 0x7f : 0x4f);
  irq.contentProtectionReady = bytes[0] & 0x40;
  irq.downstreamChanged = bytes[4] & 0x40;
  irq.linkStatusUpdated = bytes[4] & 0x80;
  irq.linkHealthy = dp_train_detail::linkEqualized(bytes + 2, lanes);
  return true;
}

// Io supplies the trainDpLink callbacks plus readEdid(offset, bytes, size),
// startStream(link, timing) and teardown(). readEdid maps a linear EDID offset
// to a complete I2C-over-AUX read; Ack promises the full chunk. teardown clears
// adapter state after any attempted plug. False pins the whole lease until a
// later disconnect drains hardware. Board start owns source and transmitter.
class DpHotplug {
 public:
  // The initial board path only has clock programming through HBR2.
  enum class Output { Board, Protocol };
  using ModeFilter = bool (*)(DpLink, const DpExternalTiming &);
  explicit DpHotplug(Output output = Output::Board, ModeFilter filter = nullptr) : output_(output), filter_(filter) {}
  DpHotplug(const DpHotplug &) = delete;
  DpHotplug &operator=(const DpHotplug &) = delete;

  EdidInfo edid{};
  EdidReport report{};
  DpTrainResult training{};
  DpReceiverCaps receiver{};
  DpHotplugStatus status() const { return status_; }
  // A failed flip can revoke the source between HPD notifications.
  // Preserve pinLanes_ so a repeated high cannot resurrect a dead stream.
  void sourceLost(bool held)
  {
    link_ = {};
    modes_ = {};
    caps_ = {};
    status_ = held ? DpHotplugStatus::Held : DpHotplugStatus::StreamFailed;
  }
  DpLink link() const { return link_; }
  const DpExternalModes &modes() const { return modes_; }
  // The service vector is diagnostic. This model handles topology and link status.
  const DpHpdIrq &lastIrq() const { return lastIrq_; }

  template <typename Io>
  DpHotplugStatus hpd(Io &io, bool high, bool irq, unsigned pinLanes)
  {
    if (!high) {
      disconnect(io);
      // A replacement can fail before AUX starts, with no activate() call.
      training = {};
      edid = {};
      receiver = {};
      report = {};
      lastIrq_ = {};
      return status_;
    }
    if (pinLanes_ != pinLanes) lastIrq_ = {};
    if (status_ != DpHotplugStatus::Disconnected && pinLanes_ == pinLanes) {
      if (!irq) return status_;
      if (status_ == DpHotplugStatus::Active && readIrq(io)) {
        if (caps_.hasSinkCount() && lastIrq_.sinkCount != 1) {
          if (!disconnect(io)) return status_;
          pinLanes_ = pinLanes;
          return status_ = branchStatus(lastIrq_.sinkCount);
        }
        if (lastIrq_.linkHealthy && !(caps_.hasSinkCount() && lastIrq_.downstreamChanged)) return status_;
      }
    }

    if (!disconnect(io)) return status_;
    pinLanes_ = pinLanes;
    if (!validDpLaneCount(pinLanes)) return status_ = DpHotplugStatus::InvalidPinLanes;

    status_ = activate(io);
    if (status_ != DpHotplugStatus::Active && !io.teardown()) status_ = DpHotplugStatus::Held;
    return status_;
  }

 private:
  const Output output_;
  const ModeFilter filter_;
  DpHotplugStatus status_ = DpHotplugStatus::Disconnected;
  unsigned pinLanes_ = 0;
  DpLink link_{};
  DpExternalModes modes_{};
  DpReceiverCaps caps_{};
  DpHpdIrq lastIrq_{};

  static constexpr DpHotplugStatus branchStatus(unsigned sinks)
  {
    if (!sinks) return DpHotplugStatus::NoSink;
    return sinks == 1 ? DpHotplugStatus::Active : DpHotplugStatus::UnsupportedTopology;
  }

  template <typename Io>
  bool disconnect(Io &io)
  {
    const bool release = status_ == DpHotplugStatus::Active || status_ == DpHotplugStatus::Held;
    link_ = {};
    modes_ = {};
    caps_ = {};
    status_ = DpHotplugStatus::Disconnected;
    pinLanes_ = 0;
    if (release && !io.teardown()) status_ = DpHotplugStatus::Held;
    return status_ != DpHotplugStatus::Held;
  }

  template <typename Io>
  bool readIrq(Io &io)
  {
    lastIrq_ = {};
    uint8_t bytes[kDpHpdIrqBytes]{};
    return io.auxRead(kDpSinkCount, bytes, sizeof bytes) == DpAuxStatus::Ack &&
           parseDpHpdIrq(bytes, sizeof bytes, caps_.revision, link_.lanes, lastIrq_);
  }

 public:
  template <typename Io>
  static DpTrainResult train(Io &io, unsigned lanes, DpReceiverCaps &caps, Output output)
  {
    if (output == Output::Board) {
      if (caps.maxRateKhz > kDpHbr2Khz) caps.maxRateKhz = kDpHbr2Khz;
      // Our QMP sequence does not enable SSC. Match OnePlus dp_ctrl.c:552-568.
      caps.downspread = false;
    }
    return dp_train_detail::trainWithCaps(io, lanes, caps);
  }

  // Share the receiver and EDID transaction with the AUX-only port worker.
  template <typename Io>
  static DpHotplugStatus readSink(Io &io, DpReceiverCaps &caps, EdidInfo &edid, EdidReport *report = nullptr)
  {
    if (report) *report = {};
    edid = {};
    DpAuxStatus discarded;
    auto &aux = report ? report->aux : discarded;
    if (!dp_train_detail::readReceiverCaps(io, caps, aux)) return DpHotplugStatus::TrainFailed;
    // OnePlusOSS SM8750 cc463675 dp_link.c:1543-1576. DPCD 1.1+
    // receivers can answer AUX while the video path is still asleep.
    if (caps.revision >= 0x11) {
      uint8_t power;
      if ((aux = io.auxRead(0x600, &power, 1)) != DpAuxStatus::Ack) return DpHotplugStatus::PowerFailed;
      if ((power & 7) != 1) {
        power = (power & ~7u) | 1;
        if ((aux = io.auxWrite(0x600, &power, 1)) != DpAuxStatus::Ack) return DpHotplugStatus::PowerFailed;
        io.delayUs(1000);
      }
    }
    if (caps.hasSinkCount()) {
      uint8_t count = 0;
      if ((aux = io.auxRead(kDpSinkCount, &count, 1)) != DpAuxStatus::Ack) return DpHotplugStatus::TrainFailed;
      const DpHotplugStatus topology = branchStatus(dpSinkCount(count, caps.revision));
      if (topology != DpHotplugStatus::Active) return topology;
    }

    uint8_t bytes[kEdidMaxBytes]{};
    size_t length = kEdidBlockBytes;
    for (size_t offset = 0; offset < length; offset += kDpEdidAuxChunk) {
      for (unsigned attempt = 1;; ++attempt) {
        aux = io.readEdid(offset, bytes + offset, kDpEdidAuxChunk);
        if (aux == DpAuxStatus::Ack) break;
        if (attempt == kDpEdidAuxAttempts || (aux != DpAuxStatus::Defer && aux != DpAuxStatus::Timeout))
          return DpHotplugStatus::EdidAuxError;
        io.delayUs(kDpEdidAuxRetryDelayUs);
      }
      if (offset + kDpEdidAuxChunk == kEdidBlockBytes) {
        const auto base = edid_detail::checkBase(bytes);
        if (report) {
          report->version = bytes[18];
          report->revision = bytes[19];
          if (base != EdidStatus::Ok) report->record(base);
        }
        if (base != EdidStatus::Ok) return DpHotplugStatus::BadEdid;
        length = (size_t(bytes[126]) + 1) * kEdidBlockBytes;
      }
    }

    const auto status = parseEdid(bytes, length, edid, report ? &report->failure : nullptr);
    if (report) report->record(status);
    return status == EdidStatus::Ok ? DpHotplugStatus::Active : DpHotplugStatus::BadEdid;
  }

 private:
  template <typename Io>
  DpHotplugStatus activate(Io &io)
  {
    training = {};
    receiver = {};
    report = {};
    const auto discovery = readSink(io, receiver, edid, &report);
    auto caps = receiver;
    if (discovery != DpHotplugStatus::Active) {
      training.auxStatus = report.aux;
      return discovery;
    }
    training = train(io, pinLanes_, caps, output_);
    if (training.status != DpTrainStatus::Trained) return DpHotplugStatus::TrainFailed;

    DpExternalModes modes = buildDpExternalModes(edid, training.link, DpPixelFormat::Rgb8, filter_);
    if (!modes.count) return DpHotplugStatus::NoMode;
    const bool started = output_ == Output::Board
      ? io.startBoardStream(training.link, modes, edid)
      : io.startStream(training.link, modes.modes[modes.selected]);
    if (!started) return DpHotplugStatus::StreamFailed;
    link_ = training.link;
    modes_ = modes;
    caps_ = caps;
    return DpHotplugStatus::Active;
  }
};

} // namespace sm8750dp
