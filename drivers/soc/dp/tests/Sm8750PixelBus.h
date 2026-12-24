// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "DpStream.h"
#include <map>
#include <cstdlib>

namespace sm8750dp::test {
struct PixelBus {
  PixelClock divider{};
  uint32_t pixelRevision = 0x10020000, readyWord = 1;
  unsigned pixelWrites = 0, failWrite = 0, waits = 0;
  bool clockOwned = false, videoSent = false;
  std::map<uint64_t, uint32_t> regs{{0xaf55000, 0x2000001}, {0xaf55008, 0x4157}, {0xaf56014, 2}, {0xaf5607c, 1}}, saved;

  uint32_t beginPixels(PixelClock c)
  {
    if (clockOwned) std::abort();
    saved = regs;
    divider = c;
    clockOwned = true;
    return pixelRevision;
  }

  bool setPixelReg(uint64_t address, uint32_t mask, uint32_t value)
  {
    if (!clockOwned || videoSent || (value & ~mask) || address == 0xaf55004) std::abort();
    if (++pixelWrites == failWrite) return false;
    regs[address] = (regs[address] & ~mask) | value;
    return true;
  }

  bool sendVideo(uint64_t address, uint32_t command)
  {
    if (!clockOwned || videoSent || address != 0xaf55004 || command != 0x80) std::abort();
    if (++pixelWrites == failWrite) return false;
    videoSent = true;
    return true;
  }

  uint32_t waitVideoReady()
  {
    if (!videoSent) std::abort();
    ++waits;
    return readyWord;
  }

  void endPixels()
  {
    if (!clockOwned) return;
    videoSent = false;
    regs = saved;
    clockOwned = false;
  }
};
}
