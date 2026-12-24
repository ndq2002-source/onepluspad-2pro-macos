// SPDX-License-Identifier: GPL-2.0-or-later
// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, db63836ae7da5cd70731462f93905010d8fcd364
// Copyright (c) 2026 Leo Zhang. Adapted from DpSm8750.cpp:82-131,420-475
// and DpAuxEngine.cpp:416-444. The AUX lease pins the windows and grants
// exclusive ownership of STATUS2, P0 and the link through retirement.
#pragma once
#include "DpStream.h"

namespace sm8750dp {

template <class Bus>
class Sm8750DpVideo : public Bus {
 public:
  using Bus::Bus;

  bool acquireLinkClocks(uint32_t hz)
  {
    if (hz != kDpRbrKhz * 1000 && hz != kDpHbrKhz * 1000 && hz != kDpHbr2Khz * 1000) return false;
    return idleRcg(kCcDpLinkRcg) &&
           change(link, kCcDpLinkRcg + kRcgCfg, rcgMask, 0x101) && latch(link, kCcDpLinkRcg) &&
           enable(link, kCcDpLink) && enable(link, kCcDpLinkIntf);
  }

  bool linkClocksReady()
  {
    return this->coreReady() && running(kCcDpLink) && running(kCcDpLinkIntf);
  }

  bool releaseLinkClocks()
  {
    return !pixel.count && !pixel.pending && !stream.count && !video && restoreClock(link, kCcDpLinkRcg);
  }

  uint32_t beginPixels(PixelClock c)
  {
    constexpr auto base = kCcDpPixel0Rcg;
    if (pixel.count || !this->sourcePort() || !linkClocksReady() || !off(kCcDpPixel0) ||
        !idleRcg(base) || !change(pixel, base + kRcgM, 0xffff, c.m) ||
        !change(pixel, base + kRcgN, 0xffff, c.n) || !change(pixel, base + kRcgD, 0xffff, c.d) ||
        !change(pixel, base + kRcgCfg, rcgMask, c.cfg) || !latch(pixel, base) ||
        !enable(pixel, kCcDpPixel0) || !this->sourcePort() ||
        (this->readP0(kP0BistEnable) & 1) || (this->readP0(kP0TimingEngineEn) & 1)) return 0;
    return this->readAhb(kAhbHwVersion);
  }

  bool setPixelReg(uint64_t reg, uint32_t mask, uint32_t value)
  {
    const bool valid = reg == kDpP0 + kP0IntfConfig ||
        (reg == kDpP0 + kP0DscDto && mask == UINT32_MAX && value == 0) ||
        (reg >= kDpLink && reg <= kDpLink + kLinkTu && reg != kDpLink + kLinkStateCtrl);
    return valid && !video && pixel.count && this->sourcePort() && linkClocksReady() &&
           running(kCcDpPixel0) && change(stream, uint32_t(reg), mask, value);
  }

  bool sendVideo(uint64_t reg, uint32_t command)
  {
    if (reg != kDpLink + kLinkStateCtrl || command != 0x80 || video || !stream.count ||
        !this->sourcePort() || !linkClocksReady() || !running(kCcDpPixel0)) return false;
    return issue(command, 1, 500);
  }

  // The initial VIDEO_READY can precede the first completed DPU flush.
  // Sample once after latch, without another wait on the producer path.
  bool videoReady()
  {
    if (!video || !this->sourcePort() || !linkClocksReady() || !running(kCcDpPixel0)) return false;
    const auto word = this->readLink(kLinkMainlinkReady);
    return word != UINT32_MAX && (word & 1u);
  }

  uint32_t waitVideoReady()
  {
    for (unsigned i = 0; i <= 10; ++i) {
      if (!this->sourcePort() || !linkClocksReady()) return 0;
      const auto word = this->readLink(kLinkMainlinkReady);
      if (word == UINT32_MAX || (word & 1)) return word;
      if (i < 10) this->sleepUs(1000, 1000);
    }
    return 0;
  }

  bool idleVideo()
  {
    if (!restoreMasks()) return false;
    return !video || (linkClocksReady() && running(kCcDpPixel0) && issue(0x100, 8, 30));
  }

  bool teardown()
  {
    // Scanout must have confirmed idle before disabling INTF0.
    if (video || !restoreMasks()) return false;
    if (stream.count && (!linkClocksReady() || !running(kCcDpPixel0) || !restore(stream))) return false;
    return restoreClock(pixel, kCcDpPixel0Rcg) && Bus::teardown();
  }

 private:
  // DISPCC offsets are below the absolute LINK and P0 addresses from DpStream.
  struct Change { uint32_t reg, mask, saved; };
  template <unsigned N>
  struct Journal { Change entries[N]; unsigned count = 0; };
  template <unsigned N>
  struct ClockJournal : Journal<N> { bool pending = false; };
  ClockJournal<3> link{};    // CFG, LINK and INTF
  ClockJournal<5> pixel{};   // M/N/D, CFG and PIXEL0
  Journal<13> stream{}; // prepareSstVideo configuration, never STATE_CTRL
  bool video = false;
  static constexpr uint32_t rcgMask = 0x371f;

  uint32_t read(uint32_t reg)
  {
    if (reg >= kDpP0) return this->readP0(reg - kDpP0);
    if (reg >= kDpLink) return this->readLink(reg - kDpLink);
    return this->readCc(reg);
  }

  bool write(uint32_t reg, uint32_t mask, uint32_t value, uint32_t old)
  {
    if (old == UINT32_MAX) return false;
    if ((old & mask) == value) return true;
    const auto next = (old & ~mask) | value;
    if (reg >= kDpP0) this->writeP0(reg - kDpP0, next);
    else if (reg >= kDpLink) this->writeLink(reg - kDpLink, next);
    else this->writeCc(reg, next);
    const auto actual = read(reg);
    return actual != UINT32_MAX && (actual & mask) == value;
  }

  template <unsigned N>
  bool change(Journal<N> &j, uint32_t reg, uint32_t mask, uint32_t value)
  {
    const auto old = read(reg);
    if (old == UINT32_MAX || (value & ~mask)) return false;
    if ((old & mask) == value) return true;
    if (j.count == N) return false;
    j.entries[j.count++] = {reg, mask, old & mask};
    return write(reg, mask, value, old);
  }

  bool running(uint32_t reg)
  {
    const auto word = this->readCc(reg);
    return (word & 1) && dpBranchRunning(word);
  }

  bool off(uint32_t reg)
  {
    const auto word = this->readCc(reg);
    return !(word & 1) && !dpBranchRunning(word);
  }

  template <class Ready>
  bool waitClock(Ready ready)
  {
    for (unsigned i = 0; i < 100; ++i) {
      if (ready()) return true;
      this->busyWaitUs(10);
    }
    return false;
  }

  bool idleRcg(uint32_t reg)
  {
    return waitClock([&] { return !(this->readCc(reg) & 1); });
  }

  bool update(uint32_t reg)
  {
    const auto word = this->readCc(reg);
    if (word & 1) return false;
    this->writeCc(reg, word | 1);
    return idleRcg(reg);
  }

  template <unsigned N>
  bool enable(Journal<N> &j, uint32_t reg)
  {
    return off(reg) && change(j, reg, 1, 1) && waitClock([&] { return running(reg); });
  }

  template <unsigned N>
  bool restore(Journal<N> &j)
  {
    while (j.count) {
      const auto &c = j.entries[j.count - 1];
      if (!write(c.reg, c.mask, c.saved, read(c.reg))) return false;
      if ((c.reg == kCcDpPixel0 || c.reg == kCcDpLink || c.reg == kCcDpLinkIntf) &&
          !waitClock([&] { return off(c.reg); })) return false;
      --j.count;
    }
    return true;
  }

  template <unsigned N>
  bool latch(ClockJournal<N> &j, uint32_t reg)
  {
    // UPDATE may still be pending even when every saved field matched.
    j.pending = !update(reg);
    return !j.pending;
  }

  template <unsigned N>
  bool restoreClock(ClockJournal<N> &j, uint32_t reg)
  {
    if (!j.count && !j.pending) return true;
    if (!this->coreReady() || !idleRcg(reg) || !restore(j)) return false;
    return latch(j, reg);
  }

  static constexpr uint32_t maskBits = 0x24924924u;
  uint32_t savedMasks = 0, pendingAck = 0;

  bool restoreMasks()
  {
    if (!pendingAck) return true;
    if (!this->coreReady()) return false;
    this->writeAhb(kAhbIntrStatus2, savedMasks | (pendingAck << 1));
    if ((this->readAhb(kAhbIntrStatus2) & (maskBits | pendingAck)) != savedMasks) return false;
    pendingAck = 0;
    return true;
  }

  // Linux dp_ctrl.c:28-29,404-435,1369. Clear stale completion before
  // issuing each command. Keep the source pinned even on a SEND timeout.
  bool issue(uint32_t command, uint32_t bit, unsigned timeoutMs)
  {
    constexpr auto status = kAhbIntrStatus2;
    const auto irq = this->readAhb(status);
    if (irq == UINT32_MAX) return false;
    savedMasks = irq & maskBits;
    pendingAck = bit;
    const auto muted = savedMasks & ~(bit << 2);
    this->writeAhb(status, muted | (bit << 1));
    const auto armed = this->readAhb(status);
    bool done = false;
    if ((armed & (maskBits | bit)) == muted && (command != 0x80 || this->sourcePort())) {
      video = true;
      this->writeLink(kLinkStateCtrl, command);
      for (unsigned ms = 0; ms <= timeoutMs; ++ms) {
        if (!linkClocksReady() || (command == 0x80 && !this->sourcePort())) break;
        const auto word = this->readAhb(status);
        if (word == UINT32_MAX) break;
        if (word & bit) { done = true; break; }
        if (ms < timeoutMs) this->sleepUs(1000, 1000);
      }
    }
    if (done && command == 0x100) video = false;
    return restoreMasks() && done;
  }
};

} // namespace sm8750dp
