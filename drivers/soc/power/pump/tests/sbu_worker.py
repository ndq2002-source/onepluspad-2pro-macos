# SPDX-License-Identifier: BSD-2-Clause-Patent
# Compile the actual worker methods with a blocking fake I2C bus and host mutex.
# No XNU headers or real device access. Fail if the method boundaries move.
from pathlib import Path
import subprocess,tempfile
src=Path('drivers/soc/power/pump/ErhaiPump.cpp').read_text()
mock=Path('drivers/soc/power/pump/tests/usbss.cpp').read_text()
unit = mock[:mock.index('static int gFailures')] + r'''
}
#include <mutex>
#include <cassert>
#include <latch>
#include <thread>
#include "ErhaiUsbss.h"
using namespace erhaipump;
enum class PumpStatus { Running, Idle };
enum class PumpWant { Svooc };
void IOLockLock(std::mutex *m) { m->lock(); }
void IOLockUnlock(std::mutex *m) { m->unlock(); }
using IOReturn = int;
struct IOService {};
namespace sm8750power { constexpr int kOff=0, kAckNow=0; }
constexpr int kSleepAckUs=5000000;
struct ErhaiPump {
    bool powerSeenOn=false;
    unsigned acks=0;
    void acknowledgeSetPowerState() { ++acks; }
    int setPowerState(unsigned long, IOService *);
    bool wakePass() {
        IOLockLock(lock);
''' + src[src.index('        const bool leaving = quit, resume'):src.index('        if (modelWoke) stepDue')] + r'''
        IOLockUnlock(lock);
        return !leaving && resume;
    }
    void finishSleep() {
        parkDp(usbss::kErrBusy);
        IOLockLock(lock);
''' + src[src.index('    const bool ack = sleepPending;'):src.index('IOReturn ErhaiPump::setPowerState')] + r'''

    std::mutex mu, *lock = &mu;
    struct { PumpStatus end=PumpStatus::Idle; } status;
    PumpWant activeKind=PumpWant::Svooc;
    bool held=false, resumed=false, hostWoke=false, switchPresent=true, sleepPending=false, quit=false, finished=false;
    uint32_t restoreErrno = 0;
    void setProperty(const char *, uint32_t err, int) { restoreErrno=err; }
    usbss::SbuOwner sbuOwner{};
    ErhaiSbuRequest sbu{};
    bool sbuPending=false;
    MockUsbss mock;
    unsigned wakes=0;
    std::latch written{1}, resume{1};
    void kick() { ++wakes; }
    int switchRead(uint16_t reg,uint8_t *v) { return mock.io().read(&mock,reg,v); }
    usbss::UsbssIo usbssIo() {
        return {this,
            [](void *p,uint16_t r,uint8_t *v){ return static_cast<ErhaiPump *>(p)->switchRead(r,v); },
            [](void *p,uint16_t r,uint8_t v){
                auto &m=static_cast<ErhaiPump *>(p)->mock;
                return m.io().write(&m,r,v);
            },
            [](void *p,uint32_t us){
                auto &self=*static_cast<ErhaiPump *>(p);
                if (us==15 && self.mock.delays.size()==1 && !self.resume.try_wait()) { self.written.count_down(); self.resume.wait(); }
                self.mock.delays.push_back(us);
            }};
    }
    void parkDp(int);
    void hostWake();
    int restoreDp();
    void handleDpRequest();
    void publishSwitch();
    int queueDpLocked(const ErhaiSbuRequest &);
    int requestDp(const ErhaiSbuRequest &);
};
static ErhaiPump *gUsbssOwner;
static uint32_t gUsbssCalls;
''' + src[src.index('void ErhaiPump::parkDp'):src.index('extern "C" void erhai_usbss_host_wake')] + r'''
''' + src[src.index('IOReturn ErhaiPump::setPowerState'):src.index("// ErhaiPower's worker, when")] + r'''
int main(){
  for (int scenario=0;scenario<6;scenario++) {
    gBootSbu={};
    gUsbssOwner=nullptr;
    ErhaiPump boot;
    boot.resume.count_down();
    sm8750dp::DpRoute route;
    uint8_t data[32]={0x0c,0x80,0,0,2,0,0,0,0x16,0,1,0xff,0,0,3,0,0,0,0,0,4};
    auto send = [&] {
      if (!route.update(sm8750dp::decodePortEvent(data,32),1)) return false;
      ErhaiSbuRequest req{&route, [](void *v,uint64_t gen,int err,bool restore){
        static_cast<sm8750dp::DpRoute *>(v)->complete(gen,err,restore);
      },route.route,sm8750dp::plugPlan(route.port).drive,route.port.orientation};
      assert(!erhai_usbss_request(&req));
      return true;
    };
    assert(send());
    data[20]=0x44;
    assert(!send() && route.port.hpd && route.parkedDp() && !route.canStream(true));
    if (scenario==1) { assert(!failSwitchStart() && route.error==-19 && !route.pending); continue; }
    if (scenario==2) boot.switchPresent=false;
    if (scenario==3) boot.sleepPending=true;
    if (scenario>=4) {
      data[14]=0;
      assert(send() && !route.parkedDp());
      if (scenario==5) {
        data[14]=3;
        data[13]=1;
        assert(send() && !route.parkedDp());
      }
    }
    boot.publishSwitch();
    boot.handleDpRequest();
    assert(!route.pending);
    if (scenario==2) assert(route.error==-19);
    if (scenario==3) assert(route.error==-16);
    if (scenario==4) assert(boot.mock.delays.empty());
    assert(route.canStream(true)==(scenario==0 || scenario==5));
  }
  for (int i=0;i<500;i++) {
    gBootSbu={};
    gUsbssOwner=nullptr;
    ErhaiPump boot;
    ErhaiSbuRequest r{&boot, [](void*,uint64_t,int,bool){assert(false);},1,true,0};
    assert(!erhai_usbss_request(&r));
    std::thread start([&]{boot.publishSwitch();});
    r.generation=2;
    r.dp=false;
    assert(!erhai_usbss_request(&r));
    start.join();
    assert(boot.sbuPending && boot.sbu.generation==2 && !boot.sbu.dp);
    gUsbssOwner=nullptr;
    assert(erhai_usbss_request(&r)==usbss::kErrNoDev);
  }
  puts("Boot PAN, HPD, detach, replug, start failure and 500 switch handovers: PASS");
  ErhaiPump pm;
  pm.setPowerState(1,nullptr);
  assert(!pm.wakePass());
  pm.setPowerState(0,nullptr);
  pm.setPowerState(1,nullptr);
  assert(!pm.wakePass() && pm.resumed && pm.sleepPending);
  const auto before = pm.wakes;
  pm.finishSleep();
  assert(pm.acks==1 && pm.wakes==before+1 && pm.held);
  assert(pm.wakePass() && !pm.held && !pm.wakePass());
  pm.setPowerState(0,nullptr);
  pm.finishSleep();
  pm.hostWake();
  assert(pm.held && pm.hostWoke && !pm.wakePass());
  pm.setPowerState(1,nullptr);
  pm.setPowerState(0,nullptr);
  assert(!pm.resumed && !pm.hostWoke);
  pm.finishSleep();
  assert(pm.held && !pm.wakePass());

  for(unsigned n=0;n<1000;n++){
    ErhaiPump p;
    struct Result { int calls=0, error=0; uint64_t gen=0; } result;
    ErhaiSbuRequest req{&result,[](void *v,uint64_t gen,int err,bool){
        auto &r=*static_cast<Result *>(v); r.calls++; r.error=err; r.gen=gen;
    },1,true,0};
    assert(!p.requestDp(req));
    if(n%4==0){ req.generation++; req.orientation=1; assert(!p.requestDp(req)); }
    std::thread worker([&]{p.handleDpRequest();});
    p.written.wait();
    if(n%4==1 || n%4==2){ req.generation++; req.dp=n%4==2; req.orientation=req.dp; assert(!p.requestDp(req)); }
    if(n%4==3){std::lock_guard guard(p.mu);p.sleepPending=true;}
    p.resume.count_down(); worker.join();
    if(n%4)assert(!result.calls);
    if(n%4==3){p.parkDp(-16); assert(p.requestDp(req)==-16);}
    else p.handleDpRequest();
    assert(result.calls==1 && result.gen==req.generation && result.error==(n%4==3?-16:0));
    bool dp=!(n%2);
    assert(p.mock.regs[0x403]==(dp?0xf8:0x98));
    assert(p.mock.regs[0x404]==(dp?0x94:0x14));
  }
  for (bool hostFirst : {false, true}) for (bool sleepAgain : {false, true}) {
    ErhaiPump pump;
    pump.resume.count_down();
    unsigned calls=0;
    ErhaiSbuRequest fresh{&calls, [](void *v,uint64_t gen,int,bool){
      assert(gen==3);
      ++*static_cast<unsigned *>(v);
    },2,true,0};
    pump.held=true;
    assert(pump.requestDp(fresh)==usbss::kErrBusy);
    if (hostFirst) pump.hostWake();
    else pump.resumed=true;
    assert(pump.hostWoke==hostFirst && pump.held && !pump.sbuPending);
    assert(!pump.requestDp(fresh));
    ++fresh.generation;
    assert(!pump.requestDp(fresh));
    pump.handleDpRequest();
    assert(!calls && pump.sbuPending && pump.mock.delays.empty());
    pump.held=pump.resumed=false;
    pump.sleepPending=sleepAgain;
    pump.handleDpRequest();
    if (sleepAgain) {
      assert(!calls && pump.mock.delays.empty());
      pump.parkDp(usbss::kErrBusy);
      pump.hostWake();
      assert(!pump.hostWoke);
    }
    assert(calls==1 && !pump.sbuPending);
    pump.quit=true;
    pump.held=true;
    pump.hostWoke=false;
    pump.hostWake();
    assert(!pump.hostWoke);
    assert(pump.requestDp(fresh)==usbss::kErrNoDev);
  }
  // A lost detach write must be recoverable without replugging a DP sink.
  ErhaiPump p;
  p.resume.count_down();
  sm8750dp::DpRoute route;
  uint8_t data[32] = {0x0c,0x80,0,0,2,0,0,0,0x16,0,1,0xff,0,0,3,0,0,0,0,0,0x44};
  auto notify = [&] {
    if (!route.update(sm8750dp::decodePortEvent(data,32),1)) return false;
    ErhaiSbuRequest req{&route, [](void *v,uint64_t gen,int err,bool restore){
      static_cast<sm8750dp::DpRoute *>(v)->complete(gen,err,restore);
    },route.route,sm8750dp::plugPlan(route.port).drive,0};
    if (const int err = p.requestDp(req)) route.rejected(req.generation, err);
    else p.handleDpRequest();
    return true;
  };
  assert(notify() && route.verified);
  data[14]=0;
  p.mock.failOnReadReg=usbss::kSwitchEnable;
  assert(notify() && route.error && !route.verified && route.restoreNeeded);
  assert(p.mock.regs[0x403]==0xf8);
  p.mock.clearTrace();
  data[14]=1;
  data[10]=data[11]=0;
  assert(notify() && !route.restoreNeeded && !p.restoreErrno && p.mock.regs[0x403]==0x98);
  assert(!notify());
  data[14]=3;
  data[10]=1;
  data[11]=0xff;
  assert(notify() && route.verified);
  p.mock.failOnReadReg=usbss::kSwitchEnable;
  p.parkDp(-16);
  assert(route.restoreNeeded && !route.verified);
  data[14]=1;
  data[10]=data[11]=0;
  assert(notify() && route.error==-16 && route.restoreNeeded);
  p.held=false;
  assert(p.restoreDp()==-5 && p.restoreErrno==5);
  p.mock.clearTrace();
  assert(notify() && !route.restoreNeeded && !p.restoreErrno && p.mock.regs[0x403]==0x98);
  assert(!notify());
  puts("Failed sleep release, rejected PAN, failed resume release, bus recovery: PASS");
  assert(!usbss::routeDpdm(p.usbssIo(),true));
  puts("Detach read fault, fresh USB PAN, release and charging: PASS");
  puts("1000 real pump method interleavings with mocked I2C and OS locks passed");
}
'''
with tempfile.TemporaryDirectory() as t:
 out=Path(t)/'check'
 subprocess.run(['c++','-x','c++','-std=c++20','-pthread','-fsanitize=address,undefined','-fno-sanitize-recover=all','-Idrivers/soc/dp','-Idrivers/soc/power/pump','-','-o',str(out)],input=unit,text=True,check=True)
 subprocess.run([out],check=True,timeout=30)
