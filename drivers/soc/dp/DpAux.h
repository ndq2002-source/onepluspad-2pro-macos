// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8750 AUX FIFO codec for DPCD and EDID. No register access.
// Reference: linux-sm8750 e8702034 drivers/gpu/drm/msm/dp/{dp_aux.c,dp_reg.h}.
#pragma once
#include "DpHotplug.h"

namespace sm8750dp {

// dp_aux.c:125-186,349-368. Native payloads and our EDID chunks both fit 16 bytes.
constexpr size_t kDpAuxPayload = 16;
static_assert(kDpEdidAuxChunk <= kDpAuxPayload);

struct DpAuxCommand {
  uint32_t words[4 + kDpAuxPayload]{};
  size_t count = 0;
  uint32_t control = 0; // final TRANS_CTRL word after FIFO loading and interrupt clearing
};

struct DpAuxReply {
  uint32_t words[1 + kDpAuxPayload]{};
  size_t count = 0; // includes the leading word discarded on reads

  bool validIndex(size_t i) const { return uint8_t(words[i + 1] >> 16) == i; }
};

// Transport supplies synchronous transfer(command, reply) returning DpAuxStatus,
// plus the remaining link and stream callbacks. It owns clocks, HPD and IRQs.
template <class Transport>
class DpAuxChannel : public Transport {
 public:
  using Transport::Transport;

  DpAuxStatus auxRead(uint32_t address, uint8_t *bytes, size_t size)
  {
    return exchange(address, nullptr, bytes, size, false);
  }

  DpAuxStatus auxWrite(uint32_t address, const uint8_t *bytes, size_t size)
  {
    return exchange(address, bytes, nullptr, size, false);
  }

  DpAuxStatus readEdid(size_t offset, uint8_t *bytes, size_t size)
  {
    if (!bytes || size != kDpEdidAuxChunk || offset >= kEdidMaxBytes || offset % kDpEdidAuxChunk)
      return DpAuxStatus::IoError;

    // drm_edid.c:2195-2237 and dp_aux.c:243-337. Reads send STOP, so restore
    // the pointers for every chunk. Propagate setup errors to the hotplug retry
    // loop: an ACK on a read at the previous pointer cannot satisfy this chunk.
    const uint8_t segment = uint8_t(offset >> 8), low = uint8_t(offset);
    if (segment) {
      const auto status = exchange(0x30, &segment, nullptr, 1, true);
      if (status != DpAuxStatus::Ack) return status;
    }
    const auto status = exchange(0x50, &low, nullptr, 1, true);
    if (status != DpAuxStatus::Ack) return status;
    return exchange(0x50, nullptr, bytes, size, true);
  }

 private:
  DpAuxStatus exchange(uint32_t address, const uint8_t *src, uint8_t *dst, size_t size, bool i2c)
  {
    if ((!src && !dst) || !size || size > kDpAuxPayload || address > 0xfffff)
      return DpAuxStatus::IoError;

    // dp_reg.h:100-112, dp_aux.c:149-184,399-405. FIFO data occupies bits
    // 15:8. I2C suppresses the address phase and holds STOP only for writes.
    DpAuxCommand cmd;
    cmd.words[0] = kAuxIndexWrite | (((address >> 16) | (dst ? kAuxReadBit : 0u)) << 8);
    cmd.words[1] = address & 0xff00;
    cmd.words[2] = (address & 0xff) << 8;
    cmd.words[3] = uint32_t(size - 1) << 8;
    cmd.count = 4;
    if (src)
      for (size_t i = 0; i < size; ++i) cmd.words[cmd.count++] = uint32_t(src[i]) << 8;
    cmd.control = kAuxGo;
    if (i2c) cmd.control |= kAuxI2c | 0x400 | (src ? 0x800 : 0);

    DpAuxReply reply;
    const auto status = this->transfer(cmd, reply);
    if (status != DpAuxStatus::Ack || !dst) return status;
    // dp_aux.c:209-241. Validate all returned indices before exposing any bytes.
    if (reply.count != size + 1) return DpAuxStatus::ShortTransfer;
    for (size_t i = 0; i < size; ++i)
      if (!reply.validIndex(i)) return DpAuxStatus::ShortTransfer;
    for (size_t i = 0; i < size; ++i) dst[i] = uint8_t(reply.words[i + 1] >> 8);
    return DpAuxStatus::Ack;
  }
};

} // namespace sm8750dp
