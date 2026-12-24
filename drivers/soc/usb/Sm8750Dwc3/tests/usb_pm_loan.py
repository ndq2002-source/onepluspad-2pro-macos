# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Drive the native PM callback with a stalled USB worker and deterministic interleavings."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
src = (root / "Sm8750Dwc3.cpp").read_text()
unit = r'''
#include "UsbSleep.h"
#include "UsbHandoff.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
using namespace sm8750usb;
namespace sm8750power { constexpr int kOff=0, kAckNow=0; }
using IOReturn = int;
#include <cstring>
extern int lock;
unsigned resumes = 0, releases = 0;
struct IOService {
  static IOService *serviceMatching(const char *name) {
    assert(!lock && !std::strcmp(name, "Sm8750Dp"));
    static IOService service;
    return &service;
  }
  static IOService *copyMatchingService(IOService *service) { return service; }
  void callPlatformFunction(const char *name, bool wait, void *, void *, void *, void *) {
    assert(!lock && !wait && !std::strcmp(name, kDpResumeFunction));
    ++resumes;
  }
  void release() { ++releases; }
};
void OSSafeReleaseNULL(IOService *&service) { service->release(); service = nullptr; }
struct Sm8750Dwc3 { int setPowerState(unsigned long, IOService *); };
constexpr int kMillisecondScale=1, THREAD_UNINT=2, THREAD_TIMED_OUT=3;
int lock, *gSleepLock=&lock;
bool gRunning = true;
volatile uint32_t gHandoffState=kHoDevice, gHandoffAsk=kAskRelease;
unsigned kicks=0;
void IOLockLock(int *l) { assert(!*l); *l=1; }
void IOLockUnlock(int *l) { assert(*l); *l=0; }
void IOLockSleep(int *, void *, int) { assert(false); }
void IOLockWakeup(int *l, void *, bool) { assert(*l); }
void clock_interval_to_deadline(int,int,uint64_t *) {}
int IOLockSleepDeadline(int *l, void *, uint64_t, int) { assert(*l); return THREAD_TIMED_OUT; }
void usbKick() { assert(!lock); ++kicks; }
void note(const char *, ...) {}
'''
unit += src[src.index("UsbSleep gSleep;"):src.index("bool qsWrite(")]
unit += src[src.index("void waitAwake("):src.index("\n}", src.index("void waitAwake("))+2] + "\n"
unit += src[src.index("bool loanAwake()"):src.index("bool handoffRelease()")]
unit += src[src.index("IOReturn Sm8750Dwc3::setPowerState("):]
unit += r'''
struct Hal {
  unsigned reads=0;
  uint32_t gcc(uint32_t off) { ++reads; return off; }
  uint32_t tcsrUsb3() { ++reads; return 9; }
};
int main() {
  Hal hw;
  PhySample sample{};
  assert(samplePhy(hw,sample) && sample.handoff == kHoDevice && hw.reads == 5);
  assert(sample.gdsc == 0x50018 && sample.aux == 0x39064 && sample.comAux == 0x39068);
  assert(sample.pipe == 0x3906c && sample.clkref == 9);
  Sm8750Dwc3 usb;
  usb.setPowerState(0,nullptr);
  assert(gHandoffAsk == kAskState && !loanAwake() && !samplePhy(hw,sample) && hw.reads == 5);
  assert(gSleepAsk == kAskOff && kicks == 1 && !lock);
  usb.setPowerState(1,nullptr);
  assert(gSleepAsk == kAskNone && kicks == 1 && !lock);
  usb.setPowerState(0,nullptr);
  gSleepAsk = kAskNone;
  assert(gSleep.off(true));
  usb.setPowerState(1,nullptr);
  assert(gSleepAsk == kAskOn && kicks == 3 && !lock);
  assert(!loanAwake() && !samplePhy(hw,sample));
  gSleepAsk = kAskNone;
  assert(gSleep.on(true).reconnect);
  for (auto parked : {kHoReleased, kHoUnsafe, kHoFailed}) {
    gHandoffAsk = kAskState;
    gHandoffState = kHoReleasing;
    assert(!samplePhy(hw,sample));
    usb.setPowerState(0,nullptr); // during halt, before parking
    assert(gSleepAsk == kAskOff && !loanAwake());
    gHandoffState = parked;
    workerRunning(false);
    assert(gSleepDone == gSleepSeq && gSleepAsk == kAskNone && !gRunning && !lock);
    assert(gSleep.state() == SleepState::early && !samplePhy(hw,sample));
    usb.setPowerState(1,nullptr);
    usb.setPowerState(1,nullptr); // duplicate wake
    assert(resumes == 1 && releases == 2);
    assert(loanAwake() && gSleepAsk == kAskNone);
    assert(samplePhy(hw,sample) == (parked == kHoReleased));
    gHandoffAsk = kAskReclaim;
    usb.setPowerState(0,nullptr); // already parked
    assert(gHandoffAsk == kAskReclaim);
    assert(gSleep.state() == SleepState::early && !loanAwake());
    usb.setPowerState(1,nullptr);
    assert(resumes == 1 && releases == 2);
    waitAwake(true);
    assert(gRunning && !lock);
    usb.setPowerState(0,nullptr);  // after reclaim admission, before the first MMIO
    assert(gSleepAsk == kAskOff && gSleep.state() == SleepState::awake);
    workerRunning(false); // failed takeover completes the pending off
    assert(gSleepDone == gSleepSeq && gSleep.state() == SleepState::early);
    usb.setPowerState(1,nullptr);
    waitAwake(true);
  }
  assert(hw.reads == 10 && !lock);
  puts("PM timeout, consumed off, park completion and clock sample passed");
}
'''
with tempfile.TemporaryDirectory() as d:
    exe = Path(d) / "test"
    subprocess.run(["c++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-I", root, "-x", "c++", "-", "-o", exe], input=unit, text=True, check=True)
    subprocess.run([exe], check=True)
