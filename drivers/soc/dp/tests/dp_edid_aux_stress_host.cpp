// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, 751a0a12a6169c1af1d1d9f3e2b7ae2a8bd004cb
// SPDX-License-Identifier: BSD-2-Clause-Patent
// Build and run: dp-handoff in tests/host-tests.toml.
#include "DpHandoffModel.h"
#include "DpQmpPhy.h"
#include "DpAuxSession.h"
#include "../../usb/Sm8750Dwc3/UsbSleep.h"
#include "DpStream.h"
#include "DpRoute.h"
#include "DpuFlip.h"

#include <atomic>
#include <cstring>
#include <latch>
#include <mutex>
#include <map>
#include <span>
#include <thread>

namespace {
using namespace sm8750dp;
using namespace sm8750dp::test;

constexpr size_t kChecksum = kEdidBlockBytes - 1;
constexpr Descriptor kVga60{0xd5, 0x09, 0x80, 160, 0x20, 0xe0, 45, 0x10, 16, 96, 0xa2, 0, 0, 0, 0, 0, 0, 0x18};

// CTA native 1080p, UHD60 and an HDMI VSDB advertising all four HDMI VICs.
constexpr Block kCtaWithHdmi{
    2, 3, 23, 0, 0x43, 0x90, 97, 95, 0x6e, 3, 0x0c, 0, 0x10, 0, 0, 0, 0x20, 0, 0x80, 1, 2, 3, 4,
};

void setDisplayIdClock(Block &block, uint32_t pixelKhz)
{
  const uint32_t wire = (block[1] == 0x13 ? pixelKhz / 10 : pixelKhz) - 1;
  for (unsigned i = 0; i < 3; ++i) block[8 + i] = uint8_t(wire >> (8 * i));
  checksum(block, 1, 5 + block[2]);
}

Block displayId13(unsigned columns = 0)
{
  Block block = displayId(columns);
  block[1] = 0x13;
  block[5] = 0x03;
  block[6] = 0;
  if (columns) block[28] = 0x12;
  setDisplayIdClock(block, 241500);
  return block;
}

std::vector<uint8_t> fourBlockEdid(bool type7, const Descriptor &preferred = kHd60)
{
  Block first = type7 ? displayId() : displayId13();
  first[4] = 1;
  checksum(first, 1, 5 + first[2]);
  Block second = first;
  second[3] = second[4] = 0;
  setDisplayIdClock(second, 233000);
  return makeEdid(preferred, {kCtaWithHdmi, first, second});
}

void expectInvalid(std::span<const uint8_t> bytes, EdidStatus expected)
{
  static const auto valid = fourBlockEdid(true);
  EdidInfo info;
  CHECK(parseEdid(valid.data(), valid.size(), info) == EdidStatus::Ok);
  CHECK(parseEdid(bytes.data(), bytes.size(), info) == expected);
  CHECK(!info.modeCount && !info.extensionCount && !info.manufacturer[0] && !info.hdmiVicBits);
  CHECK(!info.hasVic(16) && !info.nativeVic(16) && !info.tile.columns && !info.modes[0].timing.pixelKhz);
  CHECK(!buildDpExternalModes(info, {kDpHbr2Khz, 4}, DpPixelFormat::Rgb8).count);
}

void testEdidFraming()
{
  for (bool type7 : {false, true}) {
    const Block did = type7 ? displayId() : displayId13();
    const std::array fixtures{makeEdid(kHd60), makeEdid(kHd60, {kCtaWithHdmi}),
                              makeEdid(kHd60, {kCtaWithHdmi, did}), fourBlockEdid(type7)};
    constexpr std::array<size_t, 4> modeCounts{1, 7, 8, 9};
    for (size_t i = 0; i < fixtures.size(); ++i) {
      const auto &bytes = fixtures[i];
      EdidInfo info;
      CHECK(parseEdid(bytes.data(), bytes.size(), info) == EdidStatus::Ok);
      CHECK(info.extensionCount == i && info.modeCount == modeCounts[i]);
      CHECK(info.modes[0].timing.pixelKhz == 148500);
      if (i >= 1) {
        CHECK(info.nativeVic(16) && info.hasVic(97) && info.hdmiVicBits == 0x0f);
        CHECK(info.hasVic(93) && info.hasVic(94) && info.hasVic(95) && info.hasVic(98));
      }
      if (i >= 2) CHECK(info.modes[7].timing.pixelKhz == 241500);
      if (i == 3) CHECK(info.modes[8].timing.pixelKhz == 233000);

      for (size_t length = 0; length < bytes.size(); ++length) {
        // Allocate only the supplied bytes so ASan can catch reads beyond the input.
        const std::vector<uint8_t> shortEdid(bytes.begin(), bytes.begin() + length);
        expectInvalid(shortEdid, EdidStatus::InvalidSize);
      }

      for (size_t block = 0; block <= i; ++block) {
        auto corrupt = bytes;
        corrupt[block * kEdidBlockBytes + kChecksum] ^= 1;
        expectInvalid(corrupt, EdidStatus::BadChecksum);
      }
    }

    auto badHeader = fixtures.back();
    badHeader[1] ^= 1;
    ++badHeader[kChecksum]; // retain a valid checksum
    expectInvalid(badHeader, EdidStatus::BadHeader);

    Block missingSection = did;
    missingSection[4] = 1;
    checksum(missingSection, 1, 5 + missingSection[2]);
    expectInvalid(makeEdid(kHd60, {kCtaWithHdmi, missingSection}), EdidStatus::BadExtension);

    Block badInnerChecksum = did;
    badInnerChecksum[5 + did[2]] ^= 1;
    expectInvalid(makeEdid(kHd60, {kCtaWithHdmi, badInnerChecksum}), EdidStatus::BadChecksum);

    // Reseal each truncated data-block collection, including sub-header sizes.
    for (size_t length = 1; length < did[2]; ++length) {
      Block truncated = did;
      truncated[2] = uint8_t(length);
      std::fill(truncated.begin() + 5 + length, truncated.end(), 0);
      checksum(truncated, 1, 5 + length);
      expectInvalid(makeEdid(kHd60, {kCtaWithHdmi, truncated}), EdidStatus::BadExtension);
    }

    for (size_t active : {12, 20}) {
      Block badTiming = did;
      badTiming[active] = badTiming[active + 1] = 0xff; // decode would exceed a uint16_t
      checksum(badTiming, 1, 5 + did[2]);
      expectInvalid(makeEdid(kHd60, {badTiming}), EdidStatus::BadTiming);
    }
  }
}

void testCtaFraming()
{
  for (size_t length = 1; length < kHd60.size(); ++length) {
    const size_t start = kChecksum - length;
    Block cta{2, 3, uint8_t(start)};
    std::copy_n(kHd60.begin(), length, cta.begin() + start);
    expectInvalid(makeEdid(kHd60, {cta}), EdidStatus::BadExtension);
  }

  for (uint8_t length = 0; length < 31; ++length) {
    Block cta{2, 3, uint8_t(5 + length), 0, uint8_t(0x40 | (length + 1))};
    std::fill_n(cta.begin() + 5, length, 16);
    expectInvalid(makeEdid(kHd60, {cta}), EdidStatus::BadExtension);
  }

  const Block full = kCtaWithHdmi;
  for (size_t length : {1, 2, 3, 4, 8, 9, 10, 11, 12, 13}) {
    Block cta = full;
    cta[2] = uint8_t(9 + length);
    cta[8] = uint8_t(0x60 | length);
    std::fill(cta.begin() + cta[2], cta.end(), 0);
    expectInvalid(makeEdid(kHd60, {cta}), EdidStatus::BadExtension);
  }

  Descriptor bad = kHd60;
  bad[0] = bad[1] = 0;
  expectInvalid(makeEdid(bad), EdidStatus::BadTiming);
  bad = kHd60;
  bad[2] = 0;
  bad[4] &= 0x0f;
  expectInvalid(makeEdid(bad), EdidStatus::BadTiming);
  bad = kHd60;
  bad[5] = 0;
  bad[7] &= 0x0f;
  expectInvalid(makeEdid(bad), EdidStatus::BadTiming);
}

void testAdmission()
{
  constexpr DpLink fullLink{kDpHbr2Khz, 4};
  for (bool type7 : {false, true}) {
    for (unsigned columns : {1u, 2u, 16u}) {
      const auto bytes = makeEdid(kHd60, {kCtaWithHdmi, type7 ? displayId(columns) : displayId13(columns)});
      EdidInfo info;
      CHECK(parseEdid(bytes.data(), bytes.size(), info) == EdidStatus::Ok);
      CHECK(info.tile.columns == columns && info.tile.rows == 1 && info.modeCount == 8);
      CHECK(info.tile.multiTile() == (columns != 1));
      CHECK((buildDpExternalModes(info, fullLink, DpPixelFormat::Rgb8).count != 0) == (columns == 1));
    }
  }

  // HBR2 payload and the two framing symbols per TU give different ceilings.
  for (unsigned lanes : {1u, 2u, 4u}) {
    const DpLink link{kDpHbr2Khz, lanes};
    const uint32_t payloadCeiling = 180000 * lanes, tuCeiling = 174375 * lanes;
    for (uint32_t clock : {tuCeiling - 1, tuCeiling, tuCeiling + 1, payloadCeiling - 1,
                           payloadCeiling, payloadCeiling + 1}) {
      Block did = displayId();
      setDisplayIdClock(did, clock);
      const auto bytes = makeEdid(kUhd60, {did});
      EdidInfo info;
      CHECK(parseEdid(bytes.data(), bytes.size(), info) == EdidStatus::Ok && info.modeCount == 2);
      const DpTiming &timing = info.modes[1].timing;
      CHECK(timing.pixelKhz == clock && edidModeFits(timing, link) == (clock <= payloadCeiling));
      DpMsaTu msa;
      CHECK(computeDpMsaTu(timing, link, msa) == (clock <= tuCeiling));
      if (clock == tuCeiling)
        CHECK(msa.validSymbols == 62 && msa.validSymbolsFloor == 62 && msa.validSymbolsNumerator == 0);
      if (lanes < 4) {
        const auto modes = buildDpExternalModes(info, link, DpPixelFormat::Rgb8);
        CHECK(modes.count == (clock <= tuCeiling ? 1u : 0u));
        if (modes.count) CHECK(modes.modes[0].pixelHz == clock * 1000u);
      }
    }
  }

  const auto uhd = makeEdid(kUhd60);
  EdidInfo info;
  CHECK(parseEdid(uhd.data(), uhd.size(), info) == EdidStatus::Ok);
  CHECK(buildDpExternalModes(info, fullLink, DpPixelFormat::Rgb8).count == 1);
  ++info.modes[0].timing.pixelKhz;
  CHECK(dpStreamFits(info.modes[0].timing, fullLink));
  for (uint32_t rate : {kDpHbr2Khz, kDpHbr3Khz}) {
    const auto modes = buildDpExternalModes(info, {rate, 4}, DpPixelFormat::Rgb8);
    CHECK(modes.count == 1 && modes.modes[0].pixelHz == 594001000);
    CHECK(!buildDpExternalModes(info, {rate, 2}, DpPixelFormat::Rgb8).count);
  }
}

enum class Training { Connect, Fallback, Oscillate };
enum class FaultAt { None, Caps, PatternWrite, StatusRead, PatternStop };

constexpr std::array<DpLink, 12> kFallback{{
    {kDpHbr3Khz, 4}, {kDpHbr2Khz, 4}, {kDpHbrKhz, 4}, {kDpRbrKhz, 4},
    {kDpHbr3Khz, 2}, {kDpHbr2Khz, 2}, {kDpHbrKhz, 2}, {kDpRbrKhz, 2},
    {kDpHbr3Khz, 1}, {kDpHbr2Khz, 1}, {kDpHbrKhz, 1}, {kDpRbrKhz, 1},
}};

struct TrainingAttempt {
  DpLink link;
  DpDrive drive{};
  unsigned crPolls = 0, eqPolls = 0, driveChanges = 0, stops = 0;
};

struct StressTransport : PixelBus {
  explicit StressTransport(Training training = Training::Connect) : training(training) {}

  const Training training;
  DpDrive request{};
  FaultAt faultAt = FaultAt::None;
  Aux fault = Aux::Ack;
  std::span<const uint8_t> edid;
  std::span<const Aux> burst;
  std::optional<size_t> burstOffset; // absent means repeat the burst at each chunk
  size_t edidOffset = 0, burstReplies = 0;
  uint32_t expectedPixelHz = 148500000;
  unsigned edidReads = 0, retryDelays = 0, probeReads = 0, nativeCalls = 0, statusDelays = 0;
  unsigned starts = 0, teardowns = 0;
  bool streaming = false;
  Pattern pattern = Pattern::Disabled;
  std::vector<TrainingAttempt> attempts;

  // Decode the submitted FIFO, including pointer writes, independently of
  // the linear offsets and native requests expected by the scripted receiver.
  unsigned segments = 0, offsets = 0;
  uint8_t segment = 0;
  std::optional<uint8_t> low;
  uint32_t failPointer = 0;

  Aux transfer(const DpAuxCommand &cmd, DpAuxReply &rx)
  {
    CHECK(cmd.count >= 4 && cmd.count <= 20);
    std::array<uint8_t, 20> tx{};
    for (size_t i = 0; i < cmd.count; ++i) {
      CHECK((cmd.words[i] & ~0xff00u) == (i ? 0 : 0x80000000u));
      tx[i] = uint8_t(cmd.words[i] >> 8);
    }
    CHECK(!(tx[0] & 0xe0));
    const bool read = tx[0] & 0x10;
    const uint32_t address = ((tx[0] & 15) << 16) | (tx[1] << 8) | tx[2];
    const size_t size = tx[3] + 1;
    CHECK(size <= 16 && cmd.count == (read ? 4 : 4 + size));
    std::array<uint8_t, 16> bytes{};
    Aux result;
    if (cmd.control == 0x200) {
      if (!read) return nativeWrite(address, tx.data() + 4, size);
      result = nativeRead(address, bytes.data(), size);
    } else if (!read) {
      CHECK(cmd.control == 0xf00 && size == 1 && !low);
      if (address == 0x30) {
        CHECK(edidOffset >= 256 && tx[4] == 1);
        ++segments;
      } else {
        CHECK(address == 0x50 && tx[4] == uint8_t(edidOffset));
        ++offsets;
      }
      if (edidOffset == 256 && address == failPointer) {
        failPointer = 0;
        return Aux::Defer;
      }
      if (address == 0x30) segment = tx[4];
      else low = tx[4];
      return Aux::Ack;
    } else {
      CHECK(cmd.control == 0x700 && address == 0x50 && low);
      const size_t position = 256u * segment + *low;
      segment = 0;
      low.reset();
      result = edidRead(position, bytes.data(), size);
    }
    if (result != Aux::Ack && result != Aux::ShortTransfer) return result;
    rx.count = size + (result == Aux::Ack);
    for (size_t i = 0; i + 1 < rx.count; ++i)
      rx.words[i + 1] = uint32_t(i << 16) | (uint32_t(bytes[i]) << 8);
    return Aux::Ack;
  }

  Aux edidRead(size_t offset, uint8_t *bytes, size_t size)
  {
    CHECK(++edidReads <= 128);
    CHECK(probeReads == 1 && attempts.empty() && size == 16 && offset == edidOffset);
    CHECK(offset + size <= edid.size());
    const Aux reply = !burstOffset || offset == *burstOffset ? burstAtOffset() : Aux::Ack;
    if (reply == Aux::Ack || reply == Aux::ShortTransfer)
      std::copy_n(edid.data() + offset, reply == Aux::Ack ? size : size - 1, bytes);
    if (reply == Aux::Ack) {
      edidOffset += size;
      chunkReplies = 0;
    }
    return reply;
  }

  Aux nativeRead(uint32_t address, uint8_t *bytes, size_t size)
  {
    if (address == 0x600 && size == 1) { *bytes = 1; return Aux::Ack; }
    CHECK(++nativeCalls <= 512);
    if (address == 0) {
      CHECK(size == 16 && ++probeReads == 1 && attempts.empty());
      const std::array<uint8_t, 16> caps{0x14, 0x1e, 0x84, 0, 0, 0, 1}; // HBR3 sink, TPS2, 4 lanes
      return readReply(FaultAt::Caps, caps, bytes);
    }

    CHECK(address == 0x202 && size == 6 && !attempts.empty());
    CHECK(pattern == Pattern::Tps1 || pattern == Pattern::Tps2);
    auto &attempt = attempts.back();
    std::array<uint8_t, 6> status{};
    if (pattern == Pattern::Tps1) {
      CHECK(++attempt.crPolls <= 16);
      if (training == Training::Oscillate) status[4] = uint8_t(attempt.crPolls % 2);
      else status[0] = status[1] = 0x11;
    } else {
      CHECK(++attempt.eqPolls <= 6);
      status[0] = status[1] = 0x11;
      status[4] = uint8_t(request.swing | (request.preemphasis << 2));
      if (training == Training::Connect ||
          (training == Training::Fallback && attempts.size() == kFallback.size() && attempt.eqPolls == 6)) {
        status[0] = status[1] = 0x77;
        status[2] = 1;
      }
    }
    return readReply(FaultAt::StatusRead, status, bytes);
  }

  Aux nativeWrite(uint32_t address, const uint8_t *bytes, size_t size)
  {
    CHECK(++nativeCalls <= 512 && !attempts.empty());
    auto &attempt = attempts.back();
    const DpDrive drive = attempt.drive;
    const uint8_t laneSet = uint8_t(drive.swing | (drive.preemphasis << 3) |
                                    (drive.swing == 3 ? 4 : 0) | (drive.swing + drive.preemphasis == 3 ? 32 : 0));
    switch (address) {
      case 0x100:
        CHECK(pattern == Pattern::Disabled && size == 2);
        CHECK(bytes[0] * 27000u == attempt.link.rateKhz && bytes[1] == (attempt.link.lanes | 0x80));
        return Aux::Ack;
      case 0x107:
        CHECK(pattern == Pattern::Disabled && size == 2 && bytes[0] == 0 && bytes[1] == 1);
        return Aux::Ack;
      case 0x102:
        CHECK(pattern == Pattern::Tps1 || pattern == Pattern::Tps2);
        if (size == 1) {
          CHECK(!bytes[0] && ++attempt.stops == 1);
          // A different cleanup fault must not overwrite the original status-read error.
          if (faultAt == FaultAt::StatusRead) return Aux::IoError;
          return faultAt == FaultAt::PatternStop ? fault : Aux::Ack;
        }
        CHECK(size == 1 + attempt.link.lanes && bytes[0] == (pattern == Pattern::Tps1 ? 0x21 : 0x22));
        CHECK(std::all_of(bytes + 1, bytes + size, [laneSet](uint8_t byte) { return byte == laneSet; }));
        return faultAt == FaultAt::PatternWrite ? fault : Aux::Ack;
      default:
        CHECK(address == 0x103 && pattern != Pattern::Disabled && size == attempt.link.lanes);
        CHECK(std::all_of(bytes, bytes + size, [laneSet](uint8_t byte) { return byte == laneSet; }));
        return Aux::Ack;
    }
  }

  bool setPhy(uint32_t rate, unsigned lanes, unsigned swing, unsigned preemphasis, const DpReceiverCaps &)
  {
    CHECK(probeReads == 1 && edidOffset == edid.size());
    if (pattern == Pattern::Disabled) {
      CHECK(attempts.size() < kFallback.size() && !swing && !preemphasis);
      CHECK(attempts.empty() || attempts.back().stops == 1);
      attempts.push_back({{rate, lanes}});
    } else {
      CHECK(!attempts.empty() && ++attempts.back().driveChanges <= 15);
      CHECK(attempts.back().link.rateKhz == rate && attempts.back().link.lanes == lanes);
    }
    auto &attempt = attempts.back();
    attempt.drive = {swing, preemphasis};
    DpQmpPhySettings settings;
    CHECK(lookupDpQmpPhy(rate, attempt.drive, settings));
    const bool high = rate == kDpHbr2Khz || rate == kDpHbr3Khz;
    const auto &swingTable = high ? sm8750_dp_qmp_swing_hbr3_hbr2 : sm8750_dp_qmp_swing_hbr_rbr;
    const auto &preTable = high ? sm8750_dp_qmp_pre_emphasis_hbr3_hbr2 : sm8750_dp_qmp_pre_emphasis_hbr_rbr;
    CHECK(settings.rate->link_clk_hz == rate * 1000u);
    for (unsigned bank : {4u, 6u}) {
      CHECK(settings.tx[bank].value == (swingTable[swing][preemphasis] | 0x20));
      CHECK(settings.tx[bank + 1].value == (preTable[swing][preemphasis] | 0x20));
    }
    return true;
  }

  bool setPattern(Pattern next) { pattern = next; return true; }

  void delayUs(unsigned us)
  {
    switch (pattern) {
      case Pattern::Disabled:
        CHECK(us == 400 && ++retryDelays <= 96);
        break;
      case Pattern::Tps1:
      case Pattern::Tps2:
        CHECK(us == (pattern == Pattern::Tps1 ? 100u : 400u) && ++statusDelays <= 198);
        break;
      default:
        CHECK(false);
    }
  }

  bool startBoardStream(DpLink link, const DpExternalModes &modes, const EdidInfo &)
  {
    return prepareSstVideo(*this, link, modes.modes[modes.selected]) &&
           startStream(link, modes.modes[modes.selected]) && sendSstVideo(*this);
  }

  bool startStream(DpLink link, const DpExternalTiming &mode)
  {
    CHECK(!streaming && ++starts == 1 && pattern == Pattern::Disabled);
    CHECK(!attempts.empty() && link.rateKhz == attempts.back().link.rateKhz && link.lanes == attempts.back().link.lanes);
    CHECK(mode.pixelHz == expectedPixelHz);
    streaming = true;
    return true;
  }

  bool teardown()
  {
    endPixels();
    CHECK(++teardowns == 1 && pattern == Pattern::Disabled);
    streaming = false;
    return true;
  }

 private:
  size_t chunkReplies = 0;

  Aux burstAtOffset()
  {
    if (burst.empty()) return Aux::Ack;
    CHECK(chunkReplies < burst.size());
    ++burstReplies;
    return burst[chunkReplies++];
  }

  template <size_t N>
  Aux readReply(FaultAt at, const std::array<uint8_t, N> &reply, uint8_t *bytes) const
  {
    const Aux status = at == faultAt ? fault : Aux::Ack;
    if (status == Aux::Ack || status == Aux::ShortTransfer)
      std::copy_n(reply.begin(), status == Aux::Ack ? N : N - 1, bytes);
    return status;
  }
};

using StressSink = DpAuxChannel<StressTransport>;

void testReceiverDiscovery()
{
  auto bytes = fourBlockEdid(true);
  StressSink sink;
  sink.edid = bytes;
  DpReceiverCaps caps{};
  EdidInfo info{};
  StressSink missing;
  missing.faultAt = FaultAt::Caps;
  missing.fault = Aux::Nack;
  EdidReport report;
  CHECK(DpHotplug::readSink(missing, caps, info, &report) == Hotplug::TrainFailed && !missing.edidReads);
  CHECK(!std::strcmp(report.result, "unread"));
  CHECK(DpHotplug::readSink(sink, caps, info, &report) == Hotplug::Active && info.modeCount && caps.maxLanes);
  CHECK(report.version == 1 && report.revision == 4 && !std::strcmp(report.result, "ok"));
  CHECK(!sink.starts && sink.attempts.empty());
  StressSink bad;
  bytes[127] ^= 1;
  bad.edid = bytes;
  CHECK(DpHotplug::readSink(bad, caps, info, &report) == Hotplug::BadEdid && bad.edidReads == 8);
  CHECK(!info.modeCount && !std::strcmp(report.result, "checksum"));
  StressSink malformed;
  const auto malformedBytes = makeEdid(kHd60, {kCta, Block{2, 3, 6, 0, 0x42, 16}});
  malformed.edid = malformedBytes;
  CHECK(DpHotplug::readSink(malformed, caps, info, &report) == Hotplug::BadEdid);
  CHECK(!info.modeCount && report.failure.block == 2 && report.failure.tag == 2 &&
        !std::strcmp(report.failure.section, "bounds") && report.failure.offset == 4);
  StressSink legacy;
  const auto legacyBytes = makeEdid(kHd60, {Block{2, 2, 8, 0, 1}});
  legacy.edid = legacyBytes;
  CHECK(DpHotplug::readSink(legacy, caps, info, &report) == Hotplug::BadEdid);
  CHECK(!info.modeCount && report.failure.block == 1 && report.failure.tag == 2 &&
        !std::strcmp(report.failure.section, "layout") && report.failure.offset == 4);
  StressSink mixed;
  const auto mixedBytes = makeEdid(kHd60, {Block{2, 3, 8, 0, 0x43, 0x90, 0, 97}});
  mixed.edid = mixedBytes;
  CHECK(DpHotplug::readSink(mixed, caps, info, &report) == Hotplug::Active);
  CHECK(info.modeCount == 3 && info.nativeVic(16) && info.hasVic(97) && !info.hasVic(0));
  CHECK(!report.failure.block && !std::strcmp(report.failure.section, "none"));
}

void testPointerRetries()
{
  const auto edid = fourBlockEdid(true);
  for (uint32_t failed : {0x30, 0x50}) {
    DpHotplug port(DpHotplug::Output::Protocol);
    StressSink sink;
    sink.edid = edid;
    sink.failPointer = failed;
    CHECK(port.hpd(sink, true, false, 4) == Hotplug::Active);
    CHECK(sink.retryDelays == 1 && sink.edidReads == 32 && sink.edidOffset == 512);
    CHECK(sink.segments == 17 && sink.offsets == (failed == 0x30 ? 32u : 33u));
    CHECK(port.hpd(sink, false, false, 0) == Hotplug::Disconnected);
  }
}

struct FifoProbe {
  std::vector<DpAuxCommand> sent;
  DpAuxReply reply{};
  Aux transfer(const DpAuxCommand &command, DpAuxReply &rx)
  {
    sent.push_back(command);
    rx = reply;
    return Aux::Ack;
  }
};

// Synthetic register bus. Peer is either the existing scripted receiver or
// a fixed FIFO reply. Check that the wait is armed before GO.
template <class Peer>
struct RegisterBus : Peer {
  struct Op {
    char kind;
    uint32_t offset, value;
    bool operator==(const Op &) const = default;
  };
  std::vector<Op> trace;
  std::vector<uint32_t> interrupts{8};
  uint32_t ctrl = 0x40, trans = 0, hpd = 2u << 29, irq = 0;
  bool powered = true, allowed = true, armed = false, receiving = false;
  std::mutex aux;
  auto lockAux() { return std::unique_lock(aux); }
  unsigned wakes = 0;
  void signalAuxIrq() { ++wakes; }
  uint32_t onGo = 0;
  unsigned fifoReads = 0, resets = 0, clears = 0;
  DpAuxCommand tx{};
  DpAuxReply response{};
  size_t next = 0;

  bool held = false, routed = false, interfaceOn = true;
  uint32_t cbcr = 0x80000040, swReset = 0x80;
  unsigned startLag = 0, stopLag = 0, delays = 0, changes = 0;

  bool phyOn = true, cleanRelease = true, failInit = false, failPark = false;
  bool replicated = false;
  uint32_t power = 2;

  ComboGrant offer = [] {
    ComboGrant g{};
    auto &r = g.route;
    r.route = r.sink = 1;
    r.verified = r.port.dp = r.port.hpd = r.port.attached = r.port.seen = true;
    r.port.orientation = 0;
    r.port.pin = 4;
    r.port.mux = 3;
    g.pipeReady = true;
    return g;
  }();
  std::map<uint32_t, uint32_t> com{{0, 3}, {4, 0}, {8, 1}, {12, 0}, {16, 2}, {28, 0x30}, {0x1e40, 1}};
  std::vector<Op> comboWrites;
  unsigned drop = 0, revoke = 0, lastOwnerResets = 0;
  void coldCombo()
  {
    offer.exclusiveAfterReset = true;
    com = {{0, 0}, {4, 1}, {8, 0}, {12, 3}, {16, 0}, {28, 0x80}, {0x1e40, 0}};
  }
  bool routeCurrent(uint64_t route, uint64_t sink) const
  {
    return route == offer.route.route && offer.route.currentSink(sink);
  }
  bool phyReady() const { return held && phyOn; }
  void writeQmp(uint32_t offset, uint32_t value)
  {
    CHECK(phyReady() && !routed);
    if (offset < 0x3000) {
      CHECK(offer.exclusiveAfterReset && !changes);
      comboWrites.push_back({'C', offset, value});
      if (comboWrites.size() != drop) com.at(offset) = value;
      if (comboWrites.size() == revoke) ++offer.route.sink;
      return;
    }
    if (offset == 0x3c18 && !(value == 2 ? failPark : failInit)) power = value;
    trace.push_back({'P', offset, value});
  }
  uint32_t readQmp(uint32_t offset)
  {
    CHECK(phyReady() && !routed);
    auto read = [&](uint32_t v) { return replicated ? (v & 0xffu) * 0x01010101u : v; };
    if (offset < 0x3000) return read(com.at(offset));
    CHECK(offset == 0x3c18);
    trace.push_back({'p', offset, power});
    return read(power);
  }

  bool holdDisplayAndPhy(ComboGrant &out)
  {
    CHECK(!held);
    if (!powered || !cleanRelease) return false;
    held = true;
    out = offer;
    trace.push_back({'H', 0, 1});
    return true;
  }

  void releaseDisplayAndPhy(bool clean)
  {
    cleanRelease = clean;
    CHECK(held && !routed);
    if (offer.exclusiveAfterReset) ++lastOwnerResets;
    trace.push_back({'H', 0, 0});
    held = false;
  }

  bool coreReady() const { return held && powered && interfaceOn; }

  bool accessible() const
  {
    return coreReady() && (cbcr & 1) && ((cbcr >> 31) == 0 || (cbcr >> 28) == 10);
  }

  uint32_t inherited = 0;
  uint32_t readCc(uint32_t offset)
  {
    if (offset >= 0x804c && offset <= 0x8060) {
      CHECK(coreReady());
      return offset == inherited ? 1u : 0x80000000u;
    }
    CHECK(coreReady() && offset == 0x8064);
    if ((cbcr & 1) && !startLag) cbcr &= 0x7fffffff;
    if (!(cbcr & 1) && !stopLag) cbcr |= 0x80000000;
    trace.push_back({'c', offset, cbcr});
    return cbcr;
  }

  void writeCc(uint32_t offset, uint32_t value)
  {
    CHECK(coreReady() && !routed && offset == 0x8064 && (cbcr ^ value) == 1);
    ++changes;
    trace.push_back({'C', offset, value});
    cbcr = value;
  }

  void busyWaitUs(unsigned us)
  {
    CHECK(held && us == 1);
    auto &lag = (cbcr & 1) ? startLag : stopLag;
    CHECK(lag);
    --lag;
    ++delays;
  }

  void routeIrq(bool enable)
  {
    CHECK(held && !armed && routed != enable);
    if (enable) CHECK(accessible() && (ctrl & 1) && phyReady() && power == 0x67);
    trace.push_back({'I', 0, enable});
    routed = enable;
  }

  bool transfersAllowed() const { return allowed; }

  void armAuxWait()
  {
    CHECK(accessible() && routed && allowed && !armed);
    armed = true;
    receiving = false;
    tx = {};
    response = {};
    next = 0;
    trace.push_back({'A', 0, 0});
  }

  void writeAux(uint32_t offset, uint32_t value)
  {
    CHECK(accessible() && offset < 0xc0);
    trace.push_back({'W', offset, value});
    if (offset == 0x30 && !(stuckReset && (ctrl & 2))) ctrl = value;
    if (offset == 0x4c && value == 0x9f) ++clears;
    if (offset == 0x34) {
      if (value == 0x80000001) {
        CHECK(!armed && !(trans & 0x200));
        receiving = true;
      } else {
        CHECK(armed && tx.count < 20);
        tx.words[tx.count++] = value;
      }
    }
    if (offset == 0x38) {
      trans = value;
      if (value & 0x200) {
        CHECK(armed && tx.count >= 4);
        irq |= onGo;
        tx.control = value;
        CHECK(Peer::transfer(tx, response) == Aux::Ack);
      }
    }
  }

  uint32_t readAux(uint32_t offset)
  {
    CHECK(accessible());
    trace.push_back({'R', offset, 0});
    switch (offset) {
      case 0x04: return hpd;
      case 0x30: return ctrl;
      case 0x38: return trans;
      case 0xbc: return phyStatus;
      case 0x34:
        CHECK(receiving && next < response.count);
        ++fifoReads;
        return response.words[next++];
      default: CHECK(false);
    }
  }

  uint32_t readAhb(uint32_t offset)
  {
    CHECK(accessible() && (offset == 0x20 || offset == 0x10));
    trace.push_back({'r', offset, 0});
    return offset == 0x10 ? swReset : irq;
  }
  void writeAhb(uint32_t offset, uint32_t value)
  {
    CHECK(accessible() && (offset == 0x20 || offset == 0x10));
    if (offset == 0x10) {
      CHECK(!routed);
      swReset = value;
    } else {
      irq &= ~((value >> 1) & (kAuxIrqSources | 1u));
    }
    trace.push_back({'w', offset, value});
  }

  template <class Handler>
  bool waitAuxIrq(unsigned ms, Handler handle)
  {
    CHECK(ms == 250 && armed && (trans & 0x200));
    trace.push_back({'T', ms, 0});
    armed = false;
    auto &controller = *static_cast<DpAuxController<RegisterBus> *>(this);
    if (irq & kAuxIrqSources) {
      CHECK(controller.serviceAuxIrq());
      if (handle()) return true;
    }
    CHECK(!handle()); // a stale wake alone must never complete a command
    for (auto status : interrupts) {
      irq |= status;
      CHECK(controller.serviceAuxIrq() == bool(status & kAuxIrqSources));
      if (handle()) return true;
    }
    return false;
  }

  unsigned capSleeps = 0;
  uint32_t phyStatus = 0;
  bool loseDuringReset = false, stuckReset = false;
  bool detachOnSleep = false;
  std::vector<uint32_t> afterSleep;
  void sleepUs(unsigned low, unsigned high)
  {
    if (low == 500 && high == 600) {
      ++capSleeps;
      if (detachOnSleep) allowed = false;
      if (!afterSleep.empty()) interrupts = afterSleep;
      return;
    }
    CHECK(low == 1000 && high == 1100);
    if (swReset == 0x81) {
      trace.push_back({'S', low, high});
      return;
    }
    CHECK(ctrl == 0x43);
    ++resets;
    if (loseDuringReset) allowed = false;
  }
};

// Standalone probes have no session token. Bind IRQs for the powered interval.
template <class Peer>
struct Probe : DpReceiverChannel<RegisterBus<Peer>> {
  using Base = DpReceiverChannel<RegisterBus<Peer>>;
  bool initAux()
  {
    const bool wasRouted = this->routed;
    if (!Base::initAux()) return false;
    if (!wasRouted) this->enableAuxIrq();
    return true;
  }
  bool deinitAux()
  {
    if (this->routed) this->disableAuxIrq();
    return Base::deinitAux();
  }
};
using ControllerProbe = Probe<FifoProbe>;

void testCombo()
{
  for (unsigned reg = 0x804c; reg <= 0x8060; reg += 4) {
    ControllerProbe busy;
    busy.coldCombo();
    busy.inherited = reg;
    CHECK(!busy.initAux() && !busy.held && busy.comboWrites.empty() && !busy.changes);
  }
  for (bool cold : {false, true}) {
    ControllerProbe qmp;
    qmp.replicated = true;
    if (cold) {
      qmp.coldCombo();
      qmp.com[0] = 1;
    }
    CHECK(qmp.initAux() && qmp.deinitAux() && qmp.power == 2);
    CHECK(qmp.comboWrites.empty() == !cold);
  }
  for (auto word : {0x01010101u, 0x04040404u, 0x03030307u, 0x03020303u, UINT32_MAX}) {
    ControllerProbe mismatch;
    mismatch.com[0] = word;
    CHECK(!mismatch.initAux() && mismatch.comboWrites.empty());
  }
  ControllerProbe shared;
  CHECK(shared.initAux());
  ++shared.offer.route.sink;
  uint8_t byte{};
  CHECK(shared.auxRead(0, &byte, 1) == Aux::IoError && !shared.armed);
  CHECK(shared.deinitAux() && shared.comboWrites.empty() && !shared.lastOwnerResets);
  for (unsigned reg : {0, 4, 8, 12, 16, 28, 0x1e40}) {
    ControllerProbe mismatch;
    mismatch.com.at(reg) ^= 1;
    CHECK(!mismatch.initAux() && mismatch.cleanRelease && !mismatch.held && mismatch.comboWrites.empty());
  }
  for (unsigned failure = 0; failure < 6; ++failure) {
    ControllerProbe b;
    b.coldCombo();
    if (failure == 0) b.offer.pipeReady = false;
    if (failure == 1) b.offer.route.verified = false;
    if (failure == 2) b.com[0] = 4;
    if (failure == 3) b.com[0] = UINT32_MAX;
    if (failure == 4) b.offer.route.port.orientation = 2;
    if (failure == 5) b.com[0] = 3;
    CHECK(!b.initAux() && !b.held && !b.changes && b.comboWrites.empty() && b.cleanRelease);
  }
  for (unsigned step = 1; step <= 8; ++step) {
    for (bool stale : {false, true}) {
      ControllerProbe b;
      b.coldCombo();
      (stale ? b.revoke : b.drop) = step;
      CHECK(!b.initAux() && !b.cleanRelease && !b.held && !b.changes);
      CHECK(b.comboWrites.size() == step && b.lastOwnerResets == 1 && !b.initAux());
    }
  }
  ControllerProbe fail;
  fail.coldCombo();
  fail.cbcr = 0x90000041;
  fail.startLag = 200;
  CHECK(!fail.initAux() && fail.cleanRelease && !fail.held && fail.lastOwnerResets == 1);
  CHECK(fail.comboWrites.size() == 8 && !fail.routed);
}

void testAuxRegisters()
{
  ControllerProbe io;
  uint8_t byte = 0;
  CHECK(io.auxRead(0, &byte, 1) == Aux::IoError);
  io.powered = false;
  CHECK(!io.initAux() && io.trace.empty());
  io.powered = true;
  CHECK(io.initAux());
  io.allowed = false;
  CHECK(io.auxRead(0, &byte, 1) == Aux::IoError);
  io.allowed = true;
  io.powered = false;
  CHECK(io.auxWrite(0, &byte, 1) == Aux::IoError);
  io.powered = true;
  io.reply = {{0xdeadbeef, 0x1400}, 2};
  CHECK(io.auxRead(0, &byte, 1) == Aux::Ack && byte == 0x14);
  io.deinitAux();
  CHECK(io.auxRead(0, &byte, 1) == Aux::IoError);
  const std::vector<ControllerProbe::Op> expected{
    {'H', 0, 1}, {'c', 0x8064, 0x80000040}, {'C', 0x8064, 0x80000041}, {'c', 0x8064, 0x41},
    {'r', 0x10, 0}, {'w', 0x10, 0x81}, {'S', 1000, 1100}, {'w', 0x10, 0x80},
    {'R', 0x30, 0}, {'W', 0x3c, 0xffff}, {'W', 0x40, 0xffff}, {'W', 0x30, 0x41},
    {'P', 0x3c18, 0x67}, {'P', 0x30dc, 0x17},
    {'P', 0x3c20, 0}, {'P', 0x3c24, 0x13}, {'P', 0x3c28, 0xa4}, {'P', 0x3c2c, 0},
    {'P', 0x3c30, 0x0a}, {'P', 0x3c34, 0x26}, {'P', 0x3c38, 0x0a}, {'P', 0x3c3c, 3},
    {'P', 0x3c40, 0xb7}, {'P', 0x3c44, 3}, {'P', 0x3c54, 0x1f}, {'p', 0x3c18, 0x67},
    {'I', 0, 1}, {'w', 0x20, 0x24924920}, {'c', 0x8064, 0x41},
    {'A', 0, 0}, {'W', 0x34, 0x80001000}, {'W', 0x34, 0}, {'W', 0x34, 0}, {'W', 0x34, 0},
    {'W', 0x38, 0}, {'R', 0xbc, 0}, {'W', 0x4c, 0x1f}, {'W', 0x4c, 0x9f}, {'W', 0x4c, 0},
    {'r', 0x20, 0}, {'W', 0x38, 0x200}, {'T', 250, 0}, {'c', 0x8064, 0x41}, {'r', 0x20, 0}, {'w', 0x20, 0x24924930},
    {'R', 0x38, 0}, {'W', 0x38, 0}, {'W', 0x34, 0x80000001}, {'R', 0x34, 0}, {'R', 0x34, 0},
    {'c', 0x8064, 0x41}, {'w', 0x20, 0}, {'I', 0, 0}, {'c', 0x8064, 0x41},
    {'r', 0x10, 0}, {'w', 0x10, 0x81}, {'S', 1000, 1100}, {'w', 0x10, 0x80},
    {'R', 0x30, 0}, {'W', 0x30, 0x40}, {'P', 0x3c18, 2}, {'p', 0x3c18, 2},
    {'c', 0x8064, 0x41}, {'C', 0x8064, 0x40}, {'c', 0x8064, 0x80000040}, {'H', 0, 0},
  };
  CHECK(io.trace == expected);
}

void testAuxClock()
{
  ControllerProbe io;
  io.interfaceOn = false;
  CHECK(!io.initAux() && !io.held && !io.changes);
  io.interfaceOn = true;
  io.startLag = 200;
  CHECK(!io.initAux() && !io.held && !io.routed && io.delays == 200 && io.changes == 2);
  CHECK(io.cbcr == 0x80000040);

  io.delays = io.changes = 0;
  io.startLag = io.stopLag = 199;
  CHECK(io.initAux() && io.delays == 199);
  auto count = io.trace.size();
  CHECK(io.initAux() && io.trace.size() == count + 1);
  io.cbcr |= 0x100;
  io.delays = 0;
  CHECK(io.deinitAux() && !io.held && !io.routed && io.cbcr == 0x80000140 && io.delays == 199);
  count = io.trace.size();
  CHECK(io.deinitAux() && io.trace.size() == count && io.changes == 2);

  // Pre-enabled, CLK_OFF still set. Only FSM ON qualifies.
  io.delays = io.changes = 0;
  io.cbcr = 0xa0000041;
  io.startLag = 200;
  CHECK(io.initAux() && io.changes == 0 && io.delays == 0);
  CHECK(io.deinitAux() && io.cbcr == 0xa0000041 && io.changes == 0 && !io.held);
  io.cbcr = 0x90000041;
  CHECK(!io.initAux() && !io.changes && io.delays == 200 && !io.held);

  io.delays = 0;
  io.cbcr = 0x80000040;
  io.stopLag = 200;
  CHECK(io.initAux());
  CHECK(!io.deinitAux() && !io.held && !io.routed && io.delays == 200 && !(io.cbcr & 1));

  CHECK(!io.cleanRelease);
  io.cleanRelease = true; // owner recovered the failed clock shutdown

  // Losing clock readiness blocks transactions and unclocked reset.
  CHECK(io.initAux());
  io.cbcr = 0x80000041;
  io.startLag = 200;
  CHECK(!io.initAux() && io.held && io.routed);
  uint8_t byte = 0;
  CHECK(io.auxRead(0, &byte, 1) == Aux::IoError);
  io.irq = kAuxDone;
  CHECK(!io.serviceAuxIrq() && io.irq == kAuxDone);
  CHECK(!io.deinitAux() && !io.held && !io.routed && !(io.cbcr & 1));
}

void testPendingAuxStatus()
{
  ControllerProbe io;
  CHECK(io.initAux());
  uint8_t byte = 0x55;
  io.interrupts.clear();
  CHECK(io.auxWrite(0x102, &byte, 1) == Aux::Timeout);
  // A late DONE while idle cannot acknowledge the next training write.
  io.irq = kAuxDone | 1u;
  CHECK(io.serviceAuxIrq() && io.irq == 1 && !io.wakes);
  CHECK(!io.serviceAuxIrq() && !io.wakes);
  const auto clears = io.clears;
  io.irq |= kAuxPhyError;
  CHECK(io.serviceAuxIrq() && io.irq == 1 && !io.wakes && io.clears == clears);
  io.irq |= kAuxDone;
  CHECK(io.auxWrite(0x102, &byte, 1) == Aux::Timeout);
  CHECK(io.irq == 1 && io.resets == 2 && !io.fifoReads);

  // A new completion may be latched at GO, before the waiter starts.
  io.irq |= kAuxWrongAddress;
  io.onGo = kAuxDone;
  io.reply = {{0, 0x1400}, 2};
  CHECK(io.auxRead(0, &byte, 1) == Aux::Ack && byte == 0x14);
  CHECK(io.irq == 1 && io.fifoReads == 2 && io.wakes == 1);
  io.irq |= kAuxDone;
  CHECK(io.serviceAuxIrq() && io.wakes == 1 && io.irq == 1);
  io.irq |= kAuxDone;
  io.onGo = kAuxTimeout;
  CHECK(io.auxRead(0, &byte, 1) == Aux::Timeout && io.fifoReads == 2);
  CHECK(io.irq == 1 && io.resets == 2);
  CHECK(io.deinitAux());
}

void testCapabilityReads()
{
  ControllerProbe io;
  CHECK(io.initAux());
  uint8_t bytes[16]{};
  io.reply.count = 17;
  for (unsigned i = 0; i < 16; ++i) io.reply.words[i + 1] = (i << 16) | 0x1400;
  io.interrupts = {kAuxNackDefer | kAuxDone};
  io.afterSleep = {kAuxDone};
  CHECK(io.auxRead(0, bytes, 16) == Aux::Ack && bytes[0] == 0x14);
  CHECK(io.capRead.attempts == 2 && io.capSleeps == 1 && io.sent.size() == 2);
  CHECK(io.capRead.firstError == (kAuxNackDefer | kAuxDone));
  io.capSleeps = 0;
  io.afterSleep.clear();
  io.interrupts = {kAuxPhyError};
  CHECK(io.auxRead(0x2200, bytes, 16) == Aux::Nack);
  CHECK(io.capRead.address == 0x2200 && io.capRead.attempts == 32 && io.capSleeps == 31);
  CHECK(io.auxWrite(0x102, bytes, 1) == Aux::Nack);
  CHECK(io.readEdid(0, bytes, 16) == Aux::Nack);
  CHECK(io.capSleeps == 31 && io.sent.size() == 36 && io.capRead.lastError == kAuxPhyError);
  io.afterSleep = {kAuxWrongAddress | kAuxNackDefer};
  CHECK(io.auxRead(0, bytes, 16) == Aux::Nack && io.capRead.attempts == 2);
  CHECK(io.capRead.firstError == kAuxPhyError && io.capRead.lastError == io.afterSleep[0]);
  io.interrupts.clear();
  CHECK(io.auxRead(0, bytes, 16) == Aux::Timeout && !io.capRead.lastError && io.capRead.attempts == 1);
  io.interrupts = {kAuxNackDefer};
  io.detachOnSleep = true;
  const auto count = io.sent.size();
  CHECK(io.auxRead(0, bytes, 16) == Aux::IoError && io.sent.size() == count + 1);
  CHECK(!io.capRead.lastError && io.capRead.firstError == kAuxNackDefer);
  CHECK(io.deinitAux());
}

void testBridgeReset()
{
  for (unsigned orientation : {0u, 1u}) {
    ControllerProbe io;
    auto &route = io.offer.route;
    route.port.orientation = orientation;
    io.coldCombo();
    DpSinkProbe probe;
    CHECK(probe.begin(route, true, 0));
    CHECK(io.initAux());
    uint8_t data[16]{};
    io.phyStatus = 0x10;
    io.interrupts = {kAuxPhyError};
    io.afterSleep = {0};
    io.hpd = 0; // PAN is high even when controller HPD is not available
    CHECK(io.auxRead(0, data, sizeof data) == Aux::Timeout);
    CHECK(io.sent.size() == 2 && !io.resets && io.capRead.phyStatus == 0x10);
    CHECK(io.deinitAux() && !io.held && !io.routed);
    const auto ticket = probe.failed(Hotplug::TrainFailed, io.capRead.status,
                                     io.capRead.firstError, io.capRead.lastError);
    CHECK(ticket && probe.firstIrq == kAuxPhyError && !probe.begin(route, true, 0));
    CHECK(probe.begin(route, true, ticket) && !probe.begin(route, true, ticket));
    Probe<StressTransport> recovered;
    recovered.offer.route = route;
    recovered.coldCombo();
    const auto monitor = makeEdid(kHd60);
    recovered.edid = monitor;
    recovered.irq = kAuxDone; // stale completion at reacquisition
    CHECK(recovered.initAux());
    DpHotplug port;
    CHECK(port.hpd(recovered, true, false, plugPlan(route.port).lanes) == Hotplug::Active);
    CHECK(recovered.streaming && recovered.videoSent && recovered.probeReads == 1);
    CHECK(port.hpd(recovered, false, false, 0) == Hotplug::Disconnected);
    CHECK(recovered.deinitAux());
  }
  enum Fault { unplug, pending, revoked, stuck, timeoutIrq };
  for (auto fault : {unplug, pending, revoked, stuck, timeoutIrq}) {
    ControllerProbe io;
    CHECK(io.initAux());
    io.interrupts = {kAuxPhyError};
    io.afterSleep = {fault == timeoutIrq ? kAuxTimeout : 0u};
    if (fault == unplug) io.hpd = 0;
    if (fault == pending) io.hpd = 1u << 29;
    io.loseDuringReset = fault == revoked;
    io.stuckReset = fault == stuck;
    uint8_t data[16]{};
    CHECK(io.auxRead(0, data, sizeof data) == (fault == stuck ? Aux::IoError : Aux::Timeout));
    CHECK(io.sent.size() == 2);
    CHECK(io.resets == (fault == unplug || fault == timeoutIrq ? 0u : 1u));
    io.stuckReset = false;
    CHECK(io.deinitAux());
  }
}

void testSinkProbe()
{
  DpSinkProbe probe;
  auto route = ControllerProbe{}.offer.route;
  CHECK(probe.begin(route, true, 0));
  auto reject = [&] { return probe.failed(Hotplug::TrainFailed, Aux::Nack, kAuxPhyError, kAuxPhyError); };
  for (unsigned i = 0; i < 15; ++i) {
    const auto ticket = reject();
    CHECK(ticket && !probe.begin(route, true, 0));
    CHECK(probe.begin(route, true, ticket) && probe.retries == i + 1);
  }
  CHECK(!reject() && !probe.begin(route, true, 0));
  ++route.sink;
  CHECK(probe.begin(route, true, 0) && !probe.retries);
  const auto stale = reject();
  CHECK(stale && !probe.begin(route, false, stale));
  probe.clear(); // USB park
  CHECK(probe.begin(route, true, 0));
  const auto next = reject();
  CHECK(next && !probe.begin(route, true, stale));
  auto other = route;
  ++other.route;
  CHECK(!probe.begin(other, true, next));
  CHECK(route.resume() && !probe.begin(route, true, next));
  CHECK(probe.begin(route, true, 0));
  const auto unplug = reject();
  route.port.hpd = false;
  CHECK(!probe.begin(route, true, unplug) && probe.begin(route, true, 0));
  route.port.hpd = true;
  CHECK(probe.begin(route, true, 0) && !probe.begin(route, true, unplug));
  for (auto status : {Hotplug::BadEdid, Hotplug::EdidAuxError, Hotplug::Held, Hotplug::UnsupportedTopology,
                      Hotplug::PowerFailed, Hotplug::Active, Hotplug::StreamFailed})
    CHECK(!probe.failed(status, Aux::Timeout, 0, 0));
  for (auto aux : {Aux::Ack, Aux::IoError, Aux::ShortTransfer})
    CHECK(!probe.failed(Hotplug::TrainFailed, aux, 0, 0));
  CHECK(!probe.failed(Hotplug::TrainFailed, Aux::Nack, kAuxWrongAddress, kAuxWrongAddress));
}

void testAuxInterrupts()
{
  ControllerProbe io;
  CHECK(io.initAux());
  uint8_t bytes[16]{0x55};
  for (const auto &test : {
         std::pair{0x08000008u, Aux::Nack}, std::pair{0x1208u, Aux::Nack},
         std::pair{0x48u, Aux::Nack}, std::pair{0x208u, Aux::Timeout}}) {
    io.interrupts = {test.first};
    CHECK(io.auxRead(0, bytes, 1) == test.second);
  }
  CHECK(io.clears == 5 && !io.resets && !io.fifoReads && bytes[0] == 0x55);
  for (const auto &test : {
         std::pair{0x40008u, Aux::Nack}, std::pair{0x200000u, Aux::Defer},
         std::pair{0x200008u, Aux::Nack}, std::pair{0x200200u, Aux::Timeout}}) {
    io.interrupts = {test.first};
    CHECK(io.readEdid(0, bytes, 16) == test.second);
  }
  CHECK(!io.resets && !io.fifoReads);
  // Neither HPD, PLL unlock, wrong count nor I2C-only errors complete a native write.
  io.interrupts = {1, 0x1000000, 0x8000, 0x40000, 0x200000, 8};
  io.trace.clear();
  CHECK(io.auxWrite(0x102, bytes, 1) == Aux::Ack && !io.fifoReads);
  std::vector<uint32_t> acks;
  for (auto op : io.trace) if (op.kind == 'w') acks.push_back(op.value);
  CHECK((acks == std::vector<uint32_t>{0x26924920, 0x24934920, 0x249a4920, 0x24d24920, 0x24924930}));

  io.interrupts.clear();
  for (unsigned state : {0, 1, 2}) {
    io.hpd = state << 29;
    CHECK(io.auxRead(0, bytes, 1) == Aux::Timeout);
    CHECK(io.resets == state && io.ctrl == 0x41 && !io.fifoReads);
  }
  io.interrupts = {8};
  io.reply = {{0, 0x1200, 0x21200, 0x31200}, 4};
  CHECK(io.auxRead(0, bytes, 3) == Aux::ShortTransfer);
  CHECK(io.fifoReads == 3 && bytes[0] == 0x55);
  io.deinitAux();
}

// Hold an admitted command and its interrupt at separate boundaries.
struct SessionBus : RegisterBus<FifoProbe> {
  std::atomic<bool> permitted{false};
  std::atomic<bool> *watch = nullptr;
  std::latch submitted{1}, signaled{1}, finishIrq{1};

  void setTransfersAllowed(bool value) { permitted.store(value); }
  bool transfersAllowed() const { return permitted.load() && allowed; }

  void signalAuxIrq()
  {
    CHECK(routed && held && armed);
    CHECK(!(irq & kAuxIrqSources));
    watch->store(true);
    signaled.count_down();
    finishIrq.wait();
  }

  template <class Handler>
  bool waitAuxIrq(unsigned ms, Handler handle)
  {
    CHECK(ms == 250 && armed && !handle());
    submitted.count_down();
    signaled.wait();
    armed = false;
    return handle();
  }
};

struct DisplayService {
  std::mutex parent;
  sm8750dpu::DpIrqSlot slot;
  bool live = true, refuseDetach = false;
  sm8750dpu::DpIrqRequest last{};
  sm8750usb::DpClockHold clocks;
  bool refuseRelease = false;
  uint32_t tcsrUsb3() const { return 1; }
  void tcsrUsb3Write(uint32_t) { CHECK(false); }
  void udelay(unsigned) { CHECK(false); }
  uint32_t gcc(uint32_t reg) const
  {
    using namespace sm8750hw;
    if (reg == kGccUsb3PhyGdsc + kGdscCfgOff) return kGdscPowerUpComplete;
    if (reg == kGccUsb3PhyGdsc) return kGdscPwrOn;
    CHECK(reg == kGccUsb3PhyAux || reg == kGccUsb3PhyComAux);
    return kCbcrClkEnable;
  }

  int callPlatformFunction(const char *name, bool wait, void *data, void *, void *, void *)
  {
    std::lock_guard guard(parent);
    if (!std::strcmp(name, sm8750usb::kDpClocksFunction)) {
      auto &r = *static_cast<sm8750usb::DpClocksRequest *>(data);
      if (!r.acquire && refuseRelease) return -1;
      return clocks.update(r, *this, live, sm8750usb::kHoReleased, sm8750usb::kAskState) ? 0 : -1;
    }
    CHECK(!wait && !std::strcmp(name, sm8750dpu::kDpIrqFunction));
    auto &r = *static_cast<sm8750dpu::DpIrqRequest *>(data);
    if ((!r.attach && refuseDetach) || !slot.update(r, live)) return -1;
    last = r;
    return 0;
  }
};

struct SessionLocks {
  std::mutex requests, interrupts;
  std::latch parked{1}, resume{1}, closing{1}, draining{1};
  std::atomic<bool> parkNext{false}, watchClose{false}, watchDrain{false};

  auto lockRequests()
  {
    if (parkNext.exchange(false)) {
      parked.count_down();
      resume.wait();
    }
    if (watchClose.exchange(false)) closing.count_down();
    return std::unique_lock(requests);
  }

  auto lockIrq()
  {
    if (watchDrain.exchange(false)) draining.count_down();
    return std::unique_lock(interrupts);
  }
};

void testPhyLifecycle()
{
  ControllerProbe io;
  io.phyOn = false;
  CHECK(!io.initAux() && !io.changes && !io.held);
  io.phyOn = true;
  io.failInit = true;
  CHECK(!io.initAux() && !io.held && !io.routed && io.cleanRelease);
  CHECK(io.ctrl == 0x40 && io.cbcr == 0x80000040 && io.power == 2);
  io.failInit = false;
  CHECK(io.initAux());
  io.failPark = true;
  CHECK(!io.deinitAux() && !io.cleanRelease && !io.held && !io.routed);
  CHECK(!io.initAux());

  for (bool losePhy : {true, false}) {
    DpAuxChannel<DpAuxController<SessionBus>> bus;
    SessionLocks locks;
    DisplayService display, usb;
    DpAuxSession session(bus, locks, display, usb);
    const auto token = session.start();
    CHECK(token);
    bus.phyOn = !losePhy;
    bus.interfaceOn = losePhy;
    CHECK(!bus.initAux() && session.start() == token);
    uint8_t byte;
    CHECK(session.request(token, [&](auto &port) { return port.auxRead(0, &byte, 1); }) == Aux::IoError);
    CHECK(!bus.armed && bus.sent.empty());
    CHECK(!session.stop() && !bus.held && !bus.routed && !bus.cleanRelease);
    CHECK(!session.start());
    if (losePhy) {
      CHECK(bus.ctrl == 0x40 && bus.cbcr == 0x80000040);
      bool masked = false;
      for (auto op : bus.trace) if (op == SessionBus::Op{'w', 0x20, 0}) masked = true;
      CHECK(masked);
    } else {
      CHECK(bus.power == 2 && bus.changes == 1);
    }
  }
}

struct ParkBus : SessionBus {
  std::latch closing{1}, resume{1};
  void releaseDisplayAndPhy(bool clean)
  {
    closing.count_down();
    resume.wait();
    SessionBus::releaseDisplayAndPhy(clean);
  }
};

void testSnapshotOwner()
{
  DisplayService display;
  uint64_t received = 0;
  sm8750dpu::DpIrqRequest r{
    .attach = true,
    .service = [](void *p, uint64_t token) { *static_cast<uint64_t *>(p) = token; return true; },
    .context = &received, .token = 1};
  CHECK(display.slot.update(r, true));
  std::latch captured{1}, attempted{1};
  std::thread replace([&] {
    captured.wait();
    CHECK(!display.parent.try_lock());
    attempted.count_down();
    std::lock_guard guard(display.parent);
    r.attach = false;
    CHECK(display.slot.update(r, false));
    r.attach = true;
    ++r.token;
    CHECK(display.slot.update(r, true));
  });
  {
    std::lock_guard guard(display.parent);
    const auto result = sm8750dpu::flip::serviceIrq([&](uint64_t) {
      captured.count_down();
      attempted.wait();
      return sm8750dpu::flip::kMdssIntrDp;
    }, [](uint64_t, uint32_t) { CHECK(false); },
    {[](void *p) { return static_cast<DisplayService *>(p)->slot.dispatch(); }, &display});
    CHECK(result.dpHandled && !result.dpu && received == 1);
  }
  replace.join();
  CHECK(display.slot.dispatch() && received == 2);
}

void testIrqOwnership()
{
  DisplayService display, usb;
  SessionLocks first, second;
  struct HeldOutput : DpAuxChannel<DpAuxController<ParkBus>> {
    bool heldHead = true;
    bool retireOutput() { return !heldHead; }
  } bus;
  DpAuxChannel<DpAuxController<SessionBus>> other;
  DpAuxSession session(bus, first, display, usb);
  DpAuxSession contender(other, second, display, usb);
  display.live = false;
  CHECK(!session.start() && !session.bound() && bus.trace.empty());
  display.live = true;
  usb.live = false;
  CHECK(!session.start() && !session.bound() && bus.trace.empty());
  usb.live = true;
  CHECK(session.start() && usb.clocks.held());
  CHECK(!session.stop() && session.bound() && !session.start());
  CHECK(bus.held && bus.routed && usb.clocks.held() && !bus.transfersAllowed());
  bus.heldHead = false;
  auto stale = display.last;
  stale.attach = false;
  CHECK(!contender.start() && other.trace.empty());
  display.refuseDetach = true;
  std::thread stop([&] { CHECK(!session.stop()); });
  bus.closing.wait();
  CHECK(usb.clocks.held());
  CHECK(!contender.start() && other.trace.empty() && !display.slot.dispatch());
  bus.resume.count_down();
  stop.join();
  CHECK(!usb.clocks.held());
  const auto count = bus.trace.size();
  CHECK(session.bound() && !session.start() && !contender.start() && !bus.held);
  display.refuseDetach = false;
  display.live = false;
  CHECK(session.stop() && !session.bound() && bus.trace.size() == count);
  display.live = true;
  CHECK(session.start() && !display.slot.update(stale, true));
  CHECK(session.stop() && contender.start());
  CHECK(!display.slot.update(stale, true));
  usb.refuseRelease = true;
  CHECK(!contender.stop() && contender.bound() && usb.clocks.held() && !other.held);
  const auto afterShutdown = other.trace.size();
  usb.refuseRelease = false;
  CHECK(contender.stop() && !usb.clocks.held() && other.trace.size() == afterShutdown);
  other.powered = false;
  display.refuseDetach = true;
  CHECK(!contender.start() && contender.bound() && !display.slot.dispatch());
  display.refuseDetach = false;
  CHECK(contender.stop() && !contender.bound() && !usb.clocks.held());
}

void testAuxSession()
{
  DpAuxChannel<DpAuxController<SessionBus>> io;
  SessionLocks locks;
  io.watch = &locks.watchDrain;
  DisplayService display, usb;
  DpAuxSession session(io, locks, display, usb);
  io.powered = false;
  CHECK(!session.start() && !session.interrupt(0));
  io.powered = true;
  const auto first = session.start();
  CHECK(first && session.start() == first);
  auto reject = [](auto &) { CHECK(false); return Aux::Ack; };

  // Pause after admission but before locking. Even an open replacement
  // connection must reject this queued request.
  locks.parkNext = true;
  std::thread stale([&] { CHECK(session.request(first, reject) == Aux::IoError); });
  locks.parked.wait();
  CHECK(session.stop());
  const auto token = session.start();
  CHECK(token && token != first && !session.interrupt(first));
  locks.resume.count_down();
  stale.join();

  // Disconnect after the segment write. Its IRQ must still wake the worker,
  // but the offset write and data read must never reach the controller.
  uint8_t bytes[16]{};
  std::thread worker([&] {
    CHECK(session.request(token, [&](auto &port) { return port.readEdid(256, bytes, sizeof bytes); }) == Aux::IoError);
  });
  io.submitted.wait();
  display.live = false; // panel pause bars admission, outstanding AUX must still pin MDSS
  CHECK(display.slot.occupied());
  io.irq = kAuxDone;
  locks.watchClose = true;
  std::thread stop([&] { CHECK(session.stop()); });
  locks.closing.wait();
  CHECK(!io.permitted && session.request(token, reject) == Aux::IoError);
  std::thread irq([&] {
    std::lock_guard guard(display.parent);
    CHECK(display.slot.dispatch());
  });
  io.signaled.wait();
  worker.join();
  locks.draining.wait();
  CHECK(io.sent.size() == 1 && io.sent[0].words[2] == 0x3000 && !io.fifoReads);
  CHECK(io.held && io.routed);
  io.finishIrq.count_down();
  irq.join();
  stop.join();
  CHECK(!io.held && !io.routed && !session.interrupt(token) && session.stop());
  CHECK(!display.slot.occupied() && !session.start());
}


namespace flip = sm8750dpu::flip;

struct SharedBus : RegisterBus<StressTransport> {
  DisplayService display, usb;
  unsigned panels = 0;

  void setTransfersAllowed(bool value) { allowed = value; }

  flip::MdssResult dispatch()
  {
    std::lock_guard guard(display.parent);
    flip::DpIrq child{[](void *ctx) { return static_cast<DisplayService *>(ctx)->slot.dispatch(); }, &display};
    return flip::serviceIrq([&](uint64_t pa) {
      using namespace sm8750dpu;
      if (pa == kMdss + kMdssIntrStatus) return 0x1001u;
      CHECK(pa == kMdp + kTopIntrStatus || pa == kMdp + kTopIntrEn);
      return flip::kVsyncIntf1;
    }, [&](uint64_t pa, uint32_t bits) {
      using namespace sm8750dpu;
      CHECK(pa == kMdp + flip::kTopIntrClear && bits == flip::kVsyncIntf1);
      ++panels;
    }, child);
  }

  template <class Handler>
  void waitAuxIrq(unsigned ms, Handler done)
  {
    CHECK(ms == 250 && armed && !done());
    const unsigned before = wakes;
    irq = 1; // HPD alone is not an AUX completion
    CHECK(!dispatch().dpHandled && irq == 1 && !done());
    irq |= kAuxDone;
    CHECK(dispatch().dpHandled && irq == 1 && done());
    irq |= kAuxTimeout; // duplicate must not replace a terminal result
    CHECK(dispatch().dpHandled && irq == 1 && done() && wakes == before + 1);
    armed = false;
  }
};

void testSharedDisplay()
{
  for (uint8_t pin : {3, 4, 5, 6}) {
    for (uint8_t orientation : {0, 1}) {
      const bool shared = pin == 4 || pin == 6;
      const uint8_t wire[32] = {0x0c, 0x80, 0, 0, 2, 0, 0, 0, 0x16, 0, 1, 0xff, 0, orientation,
                                uint8_t(shared ? 3 : 2), 0, 0, 0, 0, 0, uint8_t(pin | 0x40)};
      auto event = decodePortEvent(wire, sizeof wire);
      DpRoute route;
      CHECK(route.update(event, 1));
      const auto sink = route.sink;
      CHECK(!route.currentSink(sink));
      route.complete(route.route, 0);
      CHECK(route.currentSink(sink));
      const auto bytes = makeEdid(kUhd60, {kCta, displayId()});
      DpAuxChannel<DpAuxController<SharedBus>> io;
      io.edid = bytes;
      io.coldCombo();
      io.offer.route = route;
      io.expectedPixelHz = shared ? 297000000 : 594000000;
      SessionLocks locks;
      DpAuxSession session(io, locks, io.display, io.usb);
      const auto token = session.start();
      CHECK(token);
      const std::vector<SharedBus::Op> writes{
        {'C', 8, 1}, {'C', 28, 0x8f}, {'C', 16, 2u + orientation}, {'C', 0, shared ? 3u : 2u},
        {'C', 28, shared ? 0x80u : 0x8cu}, {'C', 12, 0}, {'C', 4, 0}, {'C', 0x1e40, 1}};
      CHECK(io.comboWrites == writes);
      ControllerProbe reuse;
      reuse.com = io.com;
      reuse.offer.route = route;
      CHECK(reuse.initAux() && reuse.deinitAux() && reuse.comboWrites.empty() && !reuse.lastOwnerResets);
      DpHotplug port;
      CHECK(session.request(token, [&](auto &channel) {
        CHECK(port.hpd(channel, true, false, plugPlan(route.port).lanes) == Hotplug::Active);
        return Aux::Ack;
      }) == Aux::Ack);
      const auto &mode = port.modes().modes[port.modes().selected];
      CHECK(mode.horizontal.active == 3840 && mode.vertical.active == 2160);
      CHECK(mode.refresh16_16 == ((shared ? 30u : 60u) << 16));
      CHECK(io.regs.at(0xaf55028) == (2160u << 16 | 3840) && io.regs.at(0xaf55000) == 0x3800001);
      CHECK(io.divider.m == 11 && (~io.divider.d & 65535) == (shared ? 100u : 50u));
      CHECK(io.edidOffset == bytes.size() && io.wakes && io.panels == 3 * io.wakes);
      event.hpd = false;
      CHECK(!route.update(event, 1) && !route.currentSink(sink) && route.verified);
      CHECK(port.hpd(io, false, false, 0) == Hotplug::Disconnected);
      CHECK(session.stop() && !io.held && !io.routed && !io.streaming);
      const auto panels = io.panels;
      CHECK(!io.dispatch().dpHandled && io.panels == panels + 1);
    }
  }
}

void testDockStream()
{
  for (const bool hd : {false, true}) {
    DpRoute route;
    const uint8_t wire[32] = {0x0c, 0x80, 0, 0, 2, 0, 0, 0, 0x16, 0, 1, 0xff, 0, 1, 3, 0, 0, 0, 0, 0, 0x44};
    CHECK(route.update(decodePortEvent(wire, sizeof wire), 1));
    const auto sink = route.sink;
    route.complete(route.route, 0);
    CHECK(route.currentSink(sink));
    Probe<StressTransport> io;
    const auto bytes = hd ? makeEdid(kHd60) : makeEdid(kUhd60);
    io.edid = bytes;
    DpHotplug port;
    CHECK(io.initAux());
    const auto result = port.hpd(io, true, false, plugPlan(route.port).lanes);
    if (hd) {
      CHECK(result == Hotplug::Active && io.streaming && port.modes().count == 1);
      const auto link = port.link();
      CHECK(link.lanes == 2 && link.rateKhz == kDpHbr2Khz);
      const auto hz = port.modes().modes[0].pixelHz;
      CHECK(io.videoSent && io.waits == 1);
      const auto clock = io.divider;
      CHECK(clock.m == 11 && clock.n == 0xff42 && clock.d == 0xff37);
      DpMsaTu msa;
      CHECK(computeDpMsaTu(edid_detail::vicTiming(16), link, msa));
      const auto words = tuWords(msa, link, hz);
      CHECK(words.size == 63 && (words.boundary & 0xffff) == 27 && words.moderation);
    } else {
      CHECK(result == Hotplug::NoMode && !io.streaming && !io.starts);
    }
    CHECK(port.hpd(io, false, false, 0) == Hotplug::Disconnected);
    CHECK(io.deinitAux() && !io.held && !io.routed);
  }
}

void testVideoCommit()
{
  const auto bytes = makeEdid(kHd60);
  for (unsigned failure = 0; failure <= 19; ++failure) {
    Probe<StressTransport> io;
    io.edid = bytes;
    const auto before = io.regs;
    if (failure <= 14) io.failWrite = failure;
    if (failure == 15) io.pixelRevision = 0;
    if (failure == 16) io.pixelRevision = UINT32_MAX;
    if (failure == 17) io.readyWord = 0;
    if (failure == 18) io.readyWord = 2;
    if (failure == 19) io.readyWord = UINT32_MAX;
    DpHotplug port;
    CHECK(io.initAux());
    if (!failure) {
      io.pixelRevision = 0x10010000;
      CHECK(port.hpd(io, true, false, 2) == Hotplug::Active);
      CHECK(io.regs.at(0xaf55000) == 0x2800001 && io.regs.at(0xaf55008) == 0x4157);
      CHECK(io.regs.at(0xaf56014) == 18 && io.regs.at(0xaf55010) == 17985 && io.regs.at(0xaf55018) == 65400);
      CHECK(io.regs.at(0xaf5501c) == (1125u << 16 | 2200) && io.regs.at(0xaf55020) == (41u << 16 | 192));
      CHECK(io.regs.at(0xaf55024) == (5u << 16 | 44) && io.regs.at(0xaf55028) == (1080u << 16 | 1920));
      CHECK(io.regs.at(0xaf5502c) == 33 && io.regs.at(0xaf5504c) == 63 && (io.regs.at(0xaf55030) & 65535) == 27);
      CHECK(io.regs.at(0xaf5607c) == 0);
      CHECK(io.regs.at(0xaf55034) && io.videoSent && io.clockOwned);
      CHECK(port.hpd(io, false, false, 0) == Hotplug::Disconnected);
    } else {
      CHECK(port.hpd(io, true, false, 2) == Hotplug::StreamFailed);
      CHECK(!port.modes().count && !port.link().lanes);
      CHECK(io.waits == unsigned(failure >= 17));
      if (failure <= 14) CHECK(io.pixelWrites == failure);
    }
    CHECK(io.teardowns == 1 && !io.streaming && !io.clockOwned && !io.videoSent && io.regs == before);
    CHECK(io.deinitAux());
  }

  StressTransport sink;
  sink.attempts.push_back({{kDpHbr2Khz, 2}});
  DpExternalTiming mode{{2200, 1920, 44, 148, 88, false}, {1125, 1080, 5, 36, 4, false}, 148501000, 0};
  sink.expectedPixelHz = mode.pixelHz;
  CHECK(prepareSstVideo(sink, {kDpHbr2Khz, 2}, mode) && sendSstVideo(sink));
  CHECK(sink.divider.m == 11 && sink.divider.d == 0xff37 && sink.regs.at(0xaf55024) == 0x8005802c);
  sink.teardown();

  mode.pixelHz = 148500000;
  for (auto rate : {kDpRbrKhz, kDpHbrKhz}) {
    sm8750dp::test::PixelBus bus;
    const auto original = bus.regs;
    CHECK(prepareSstVideo(bus, {rate, 4}, mode));
    CHECK(uint64_t(bus.regs.at(0xaf55010)) * rate == uint64_t(bus.regs.at(0xaf55018)) * 148500);
    CHECK(bus.regs.at(0xaf5502c) == 33 && bus.regs.at(0xaf5607c) == 0);
    bus.endPixels();
    CHECK(bus.regs == original);
  }
}

void testBoardTimings()
{
  // A non-progressive base forces admission from the actual Video Data Block.
  Descriptor base = kHd60;
  base[17] |= 0x80;
  struct Mode { uint8_t vic; unsigned width, height, refresh, khz; };
  constexpr Mode cases[] = {
    {4, 1280, 720, 60, 74250}, {19, 1280, 720, 50, 74250},
    {16, 1920, 1080, 60, 148500}, {31, 1920, 1080, 50, 148500},
    {32, 1920, 1080, 24, 74250}, {33, 1920, 1080, 25, 74250}, {34, 1920, 1080, 30, 74250},
    {93, 3840, 2160, 24, 297000}, {94, 3840, 2160, 25, 297000}, {95, 3840, 2160, 30, 297000},
    {96, 3840, 2160, 50, 594000}, {97, 3840, 2160, 60, 594000},
    {98, 4096, 2160, 24, 297000}, {99, 4096, 2160, 25, 297000}, {100, 4096, 2160, 30, 297000},
    {101, 4096, 2160, 50, 594000}, {102, 4096, 2160, 60, 594000},
    {103, 3840, 2160, 24, 297000}, {104, 3840, 2160, 25, 297000}, {105, 3840, 2160, 30, 297000},
    {106, 3840, 2160, 50, 594000}, {107, 3840, 2160, 60, 594000},
  };
  static_assert(std::size(cases) + 4 + 6 * (kEdidMaxBlocks - 1) == EdidInfo::kMaxModes);
  for (unsigned lanes : {2u, 4u}) {
    for (auto c : cases) {
      const auto bytes = makeEdid(base, {Block{2, 3, 6, 0, 0x41, c.vic}});
      Probe<StressTransport> io;
      io.edid = bytes;
      io.expectedPixelHz = c.khz * 1000;
      DpHotplug port;
      CHECK(io.initAux());
      const auto result = port.hpd(io, true, false, lanes);
      if (lanes == 2 && c.khz == 594000) {
        CHECK(result == Hotplug::NoMode && !io.starts && !port.modes().count);
      } else {
        CHECK(result == Hotplug::Active && io.streaming && port.modes().count == 1);
        const auto link = port.link();
        CHECK(link.rateKhz == kDpHbr2Khz && link.lanes == lanes);
        const auto &mode = port.modes().modes[port.modes().selected];
        CHECK(mode.horizontal.active == c.width && mode.vertical.active == c.height);
        CHECK(mode.refresh16_16 == c.refresh << 16 && mode.pixelHz == io.expectedPixelHz);
        CHECK(uint64_t(io.regs.at(0xaf55010)) * link.rateKhz == uint64_t(io.regs.at(0xaf55018)) * c.khz);
        const auto clk = io.divider;
        CHECK(clk.m && (uint64_t(clk.m) * 2700000000 == uint64_t(mode.pixelHz) * (~clk.d & 0xffff)));
        DpMsaTu msa;
        CHECK(computeDpMsaTu(edid_detail::vicTiming(c.vic), link, msa));
        const auto words = tuWords(msa, link, mode.pixelHz);
        CHECK(words.size == 63 && (words.boundary & 0xffff) == (c.khz * 24 * 64 + lanes * 4320000 - 1) / (lanes * 4320000));
      }
      CHECK(port.hpd(io, false, false, 0) == Hotplug::Disconnected);
      CHECK(io.deinitAux() && !io.held && !io.routed);
    }
  }
}

void testControllerTraining()
{
  Probe<StressTransport> io;
  const auto edid = fourBlockEdid(true);
  io.edid = edid;
  DpHotplug port(DpHotplug::Output::Protocol);
  CHECK(io.initAux());
  CHECK(port.hpd(io, true, false, 4) == Hotplug::Active);
  CHECK(io.streaming && io.edidReads == 32 && io.segments == 16 && io.offsets == 32);
  CHECK(port.link().rateKhz == kDpHbr3Khz && port.link().lanes == 4);
  CHECK(port.hpd(io, false, false, 0) == Hotplug::Disconnected);
  CHECK(io.teardowns == 1 && !io.streaming);
  CHECK(io.deinitAux() && !io.held && !io.routed && io.cbcr == 0x80000040);
}

void testAuxFifo()
{
  DpAuxChannel<FifoProbe> io;
  std::array<uint8_t, 16> data{};
  data.fill(0x55);
  const auto original = data;
  CHECK(io.auxRead(0x100000, data.data(), 1) == Aux::IoError);
  CHECK(io.auxRead(0, data.data(), 17) == Aux::IoError);
  CHECK(io.auxRead(0, nullptr, 1) == Aux::IoError);
  CHECK(io.auxWrite(0, nullptr, 1) == Aux::IoError);
  CHECK(io.auxWrite(0, data.data(), 0) == Aux::IoError);
  CHECK(io.auxWrite(0, data.data(), 17) == Aux::IoError);
  CHECK(io.readEdid(1, data.data(), 16) == Aux::IoError);
  CHECK(io.readEdid(512, data.data(), 16) == Aux::IoError);
  CHECK(io.readEdid(SIZE_MAX, data.data(), 16) == Aux::IoError);
  CHECK(io.readEdid(0, data.data(), 15) == Aux::IoError);
  CHECK(io.readEdid(0, nullptr, 16) == Aux::IoError);
  CHECK(io.sent.empty());

  const uint8_t link[]{0x14, 0x82};
  CHECK(io.auxWrite(0x100, link, 2) == Aux::Ack);
  auto check = [&](size_t i, uint32_t ctrl, std::initializer_list<uint32_t> fifo) {
    CHECK(i < io.sent.size());
    const auto &cmd = io.sent[i];
    CHECK(cmd.control == ctrl && cmd.count == fifo.size());
    CHECK(std::equal(fifo.begin(), fifo.end(), cmd.words));
  };
  check(0, 0x200, {0x80000000, 0x100, 0, 0x100, 0x1400, 0x8200});
  CHECK(io.auxWrite(0xffff0, data.data(), 16) == Aux::Ack);
  CHECK(io.sent[1].count == 20 && io.sent[1].words[19] == 0x5500);
  io.reply.words[0] = 0xdeadbeef; // leading FIFO word is discarded
  for (unsigned i = 0; i < 16; ++i) io.reply.words[i + 1] = (i << 16) | ((i + 1) << 8);
  for (unsigned count : {0, 1, 16, 18}) {
    io.reply.count = count;
    CHECK(io.auxRead(0xabcde, data.data(), 16) == Aux::ShortTransfer && data == original);
  }
  io.reply.count = 17;
  io.reply.words[16] ^= 1u << 16;
  CHECK(io.auxRead(0xabcde, data.data(), 16) == Aux::ShortTransfer && data == original);
  io.reply.words[16] ^= 1u << 16;
  CHECK(io.auxRead(0xabcde, data.data(), 16) == Aux::Ack);
  check(io.sent.size() - 1, 0x200, {0x80001a00, 0xbc00, 0xde00, 0xf00});
  for (unsigned i = 0; i < 16; ++i) CHECK(data[i] == i + 1);

  for (unsigned offset : {0, 128, 256, 384, 496}) {
    io.sent.clear();
    CHECK(io.readEdid(offset, data.data(), 16) == Aux::Ack);
    size_t i = 0;
    if (offset >= 256) check(i++, 0xf00, {0x80000000, 0, 0x3000, 0, 0x100});
    check(i++, 0xf00, {0x80000000, 0, 0x5000, 0, (offset % 256) * 256});
    check(i++, 0x700, {0x80001000, 0, 0x5000, 0xf00});
    CHECK(io.sent.size() == i);
  }
}

void testEdidRetries()
{
  const auto edid = fourBlockEdid(true);
  const size_t chunks = edid.size() / 16;
  unsigned cases = 0;
  for (size_t chunk = 0; chunk < chunks; ++chunk) {
    for (Aux terminal : {Aux::Ack, Aux::Nack, Aux::ShortTransfer, Aux::Defer, Aux::Timeout}) {
      for (unsigned prefix : {0u, 1u, 3u}) {
        if ((terminal == Aux::Defer || terminal == Aux::Timeout) && prefix != 3) continue;
        std::array<Aux, 4> script{Aux::Defer, Aux::Timeout, Aux::Defer, Aux::Ack};
        if (chunk % 2) script = {Aux::Timeout, Aux::Defer, Aux::Timeout, Aux::Ack};
        script[prefix] = terminal;
        StressSink sink;
        sink.edid = edid;
        sink.burstOffset = chunk * 16;
        sink.burst = script;
        DpHotplug port(DpHotplug::Output::Protocol);
        const bool success = terminal == Aux::Ack;
        const auto expected = success ? Hotplug::Active : Hotplug::EdidAuxError;
        CHECK(port.hpd(sink, true, false, 4) == expected);
        CHECK(sink.burstReplies == prefix + 1 && sink.retryDelays == prefix);
        CHECK(sink.edidReads == (success ? chunks + prefix : chunk + prefix + 1));
        CHECK(sink.edidOffset == (success ? edid.size() : *sink.burstOffset));
        CHECK(sink.streaming == success && sink.starts == unsigned(success));
        CHECK(sink.attempts.size() == unsigned(success) && sink.teardowns == unsigned(!success));
        CHECK((port.modes().count > 0) == success);
        CHECK(port.hpd(sink, false, false, 0) == Hotplug::Disconnected);
        CHECK(!sink.streaming && sink.teardowns == 1 && !port.link().lanes && !port.modes().count);
        ++cases;
      }
    }
  }
  CHECK(cases == 352);
}

void testNativeAuxErrors()
{
  for (Aux reply : {Aux::Defer, Aux::Timeout, Aux::Nack, Aux::ShortTransfer, Aux::IoError}) {
    for (FaultAt stage : {FaultAt::Caps, FaultAt::PatternWrite, FaultAt::StatusRead, FaultAt::PatternStop}) {
      StressSink sink;
      sink.faultAt = stage;
      sink.fault = reply;
      const auto result = trainDpLink(sink, 4);
      CHECK(result.status == DpTrainStatus::AuxError && result.auxStatus == reply);
      CHECK(sink.pattern == Pattern::Disabled && sink.probeReads == 1 && !sink.retryDelays);
      const bool probed = stage != FaultAt::Caps;
      CHECK(sink.attempts.size() == unsigned(probed) && result.attempts == unsigned(probed));
      if (probed) {
        const auto &attempt = sink.attempts.front();
        CHECK(attempt.stops == 1 && attempt.link.rateKhz == kDpHbr3Khz && attempt.link.lanes == 4);
        CHECK(attempt.crPolls == unsigned(stage != FaultAt::PatternWrite));
        CHECK(attempt.eqPolls == unsigned(stage == FaultAt::PatternStop));
      }
    }
  }
}

void checkFallback(const StressSink &sink)
{
  CHECK(sink.attempts.size() == kFallback.size());
  CHECK(sink.probeReads == 1 && sink.pattern == Pattern::Disabled);
  for (size_t i = 0; i < kFallback.size(); ++i) {
    const auto &attempt = sink.attempts[i];
    CHECK(attempt.link.rateKhz == kFallback[i].rateKhz && attempt.link.lanes == kFallback[i].lanes);
    CHECK(attempt.stops == 1);
  }
}

void testFallbackAndQmp()
{
  // Every EDID chunk reaches the last permitted attempt before the EQ fallback matrix runs.
  const auto edid = fourBlockEdid(true, kVga60);
  constexpr std::array burst{Aux::Defer, Aux::Timeout, Aux::Defer, Aux::Ack};
  for (unsigned swing = 0; swing <= 3; ++swing) {
    for (unsigned preemphasis = 0; preemphasis <= 3 - swing; ++preemphasis) {
      StressSink sink(Training::Fallback);
      sink.request = {swing, preemphasis};
      sink.edid = edid;
      sink.burst = burst;
      sink.expectedPixelHz = 25170000;
      DpHotplug port(DpHotplug::Output::Protocol);
      CHECK(port.hpd(sink, true, false, 4) == Hotplug::Active);
      CHECK(port.link().rateKhz == kDpRbrKhz && port.link().lanes == 1 && port.modes().count == 1);
      CHECK(sink.edidReads == 128 && sink.burstReplies == 128 && sink.retryDelays == 96 && sink.edidOffset == edid.size());
      checkFallback(sink);
      for (const auto &attempt : sink.attempts) {
        CHECK(attempt.crPolls == 1 && attempt.eqPolls == 6 && attempt.drive == sink.request);
        CHECK(attempt.driveChanges == unsigned(swing || preemphasis));
      }
      CHECK(sink.statusDelays == 7 * kFallback.size());
      CHECK(port.hpd(sink, false, false, 0) == Hotplug::Disconnected && sink.teardowns == 1 && !sink.streaming);
    }
  }

  StressSink oscillating(Training::Oscillate);
  const auto result = trainDpLink(oscillating, 4);
  CHECK(result.status == DpTrainStatus::ClockRecoveryFailed && result.auxStatus == Aux::Ack);
  CHECK(result.attempts == kFallback.size() && result.link.rateKhz == kDpRbrKhz && result.link.lanes == 1);
  checkFallback(oscillating);
  for (const auto &attempt : oscillating.attempts)
    CHECK(attempt.crPolls == 16 && !attempt.eqPolls && attempt.driveChanges == 15);
  CHECK(oscillating.statusDelays == 16 * kFallback.size());
}

void testHpdStorm()
{
  constexpr unsigned cycles = 256;
  Handoff h;
  CHECK(h.panel.submit(100) && h.panel.present(h.panel.begin()));
  CHECK(h.panel.submit(101) && h.panel.submit(102) && h.panel.submit(103));
  const auto panel = h.panel.framebuffer;
  const Framebuffer framebuffer = *panel;
  const Flip panelFlip = h.panel.begin();
  const auto panelQueue = h.panel.queued;
  const auto panelCompletions = h.panel.completed;
  const auto checkPanel = [&] {
    CHECK(h.panel.framebuffer == panel && panel->generation == framebuffer.generation);
    CHECK(panel->width == framebuffer.width && panel->height == framebuffer.height && panel->lastSwap == framebuffer.lastSwap);
    CHECK(h.panel.pending == panelFlip && h.panel.queued == panelQueue && h.panel.completed == panelCompletions);
    CHECK((h.claims.ctl & kPanelPath.ctl) == kPanelPath.ctl && (h.claims.intf & kPanelPath.intf) == kPanelPath.intf);
    CHECK(h.claims.dsc == kPanelPath.dsc);
  };
  std::optional<Flip> stale;
  for (unsigned i = 0; i < cycles; ++i) {
    const uint8_t pin = i % 2 ? 4 : 3;
    h.sinkEdid = i % 2 ? fourBlockEdid(i % 4 == 1) : makeEdid(kHd60);
    const unsigned probes = h.probes, attempts = h.phyAttempts, starts = h.streamStarts, irqs = h.irqReads;
    const unsigned trainingReads = h.trainingReads;

    for (unsigned pulse = 0; pulse < 3; ++pulse) {
      h.signal(true, true, pin);
      h.advance(Handoff::kDebounceMs - 1);
      h.signal(false, true, pin);
      h.run();
      parked(h);
    }
    CHECK(h.probes == probes && h.teardowns == 2 * i);
    checkPanel();

    h.maxTrainedLanes = 4;
    h.maxTrainedRate = kDpHbr2Khz;
    h.unplugDuring = i % 2 ? Pattern::Tps2 : Pattern::Tps1;
    plug(h, pin);
    parked(h);
    CHECK(h.probes == probes + 1 && h.phyAttempts == attempts + 1 && h.streamStarts == starts);
    CHECK(h.trainingReads == trainingReads + i % 2 && h.blockedAux == 2 * (i + 1));
    CHECK(h.teardowns == 2 * i + 1 && h.notices.size() == 2 * i);
    checkPanel();

    // The following high level trains afresh, falling back to two HBR lanes.
    h.maxTrainedLanes = 2;
    h.maxTrainedRate = kDpHbrKhz;
    plug(h, pin);
    active(h, kDpHbrKhz, 2, 1920, 1080, 148500000);
    CHECK(h.probes == probes + 2 && h.phyAttempts == attempts + (pin == 3 ? 6u : 3u));
    CHECK(h.streamStarts == starts + 1 && h.notices.size() == 2 * i + 1);
    CHECK(h.external.submit(1) && h.vblank(h.external.begin()));
    CHECK(h.external.submit(2) && h.external.submit(3));
    const Flip pending = h.external.begin();
    CHECK(!stale || (pending.generation != stale->generation && !h.vblank(*stale)));
    CHECK(h.external.framebuffer->lastSwap == 1 && h.external.pending == pending);
    checkPanel();

    for (unsigned irq = 0; irq < 16; ++irq) h.signal(true, true, pin);
    h.run();
    CHECK(h.irqReads == irqs + 1 && h.external.pending == pending);
    for (unsigned irq = 0; irq < 16; ++irq) h.signal(true, true, pin);
    const std::weak_ptr<Framebuffer> retired = h.external.framebuffer;
    h.signal(false, true, pin);
    CHECK(!h.vblank(pending)); // low HPD gates a late completion before the work loop runs
    h.run();
    parked(h);
    CHECK(h.irqReads == irqs + 1 && h.teardowns == 2 * (i + 1));
    CHECK(retired.expired() && !h.vblank(pending) && !h.external.submit(4));
    CHECK(h.notices.size() == 2 * (i + 1) && h.registrations == i + 1);
    CHECK((h.notices.back() == Notice{pending.generation, false, kPanelPath, false, false, false, 0}));
    const auto &completed = h.external.completed;
    CHECK(completed.size() == 3 * (i + 1));
    CHECK((completed[3 * i] == Completion{{pending.generation, 1}, true}));
    CHECK((completed[3 * i + 1] == Completion{pending, false}));
    CHECK((completed.back() == Completion{{pending.generation, 3}, false}));
    checkPanel();
    stale = pending;
  }
}

} // namespace

int main()
{
  testEdidFraming();
  testCtaFraming();
  testAdmission();
  testAuxFifo();
  testPendingAuxStatus();
  testCombo();
  testAuxRegisters();
  testAuxClock();
  testPhyLifecycle();
  testCapabilityReads();
  testBridgeReset();
  testSinkProbe();
  testAuxInterrupts();
  testSnapshotOwner();
  testIrqOwnership();
  testAuxSession();
  testSharedDisplay();
  testDockStream();
  testBoardTimings();
  testVideoCommit();
  testControllerTraining();
  testReceiverDiscovery();
  testPointerRetries();
  testEdidRetries();
  testNativeAuxErrors();
  testFallbackAndQmp();
  testHpdStorm();
  std::puts("Sm8750Dp EDID/AUX stress: passed (352 EDID retry scripts, 20 native AUX faults, 40 QMP settings, 256 HPD cycles)");
}
