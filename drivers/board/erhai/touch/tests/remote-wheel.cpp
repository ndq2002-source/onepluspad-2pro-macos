// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../../../../../userland/pointer/ErhaiPointer.h"
#include "RemoteWheel.h"
#include "Wheel.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
using namespace erhaitouch;
int main() {
    constexpr int w=erhaitouchboard::panel_width,h=erhaitouchboard::panel_height;
    for(auto angle:{0u,90u,180u,270u}) {
        auto point=[&](int x,int y,uint8_t id=1) {
            auto p=pat_unrotate(angle,x,y,w,h);
            return NativeContact{id,false,p.x,p.y};
        };
        // Compare the exact reports the helper sees against the physical gate.
        for (int dx : {0,8,15}) for (int dy : {-12,11,12,16}) {
            RemoteWheel gate;
            NativeRouter router{};
            erhaipointer::Gesture g{erhaipointer::Gesture::Idle,.25,5,10};
            bool portrait=angle==90 || angle==270;
            g.layout(angle,portrait ? erhaipointer::Point{1067,1508} : erhaipointer::Point{1508,1067});
            for (int i=0;i<2;++i) {
                auto sample=point(500+i*dx,800+i*dy);
                NativeOut out;
                nativeUpdate(router,&sample,1,w,h,out);
                assert(out.count==1);
                g.input(out.report[0],kScreenReportBytes,i*.02);
                gate.frame(&sample,1,angle,1+i,i*20);
            }
            assert(gate.claim(1,2,21)==(g.action==erhaipointer::Gesture::Wheel));
        }
        NativeContact a=point(500,500),b=point(500,400),c=point(500,300);
        NativeContact group[]={b,point(600,300,2),point(700,200,3)};
        RemoteWheel r;
        auto down=[&](){r.frame(&a,1,angle,1,0);};
        auto lift=[&](){r.frame(nullptr,0,angle,5,500);};
        // Claim and first cancellation may be separated by a long frame gap.
        for (unsigned ms : {249u,250u,60000u}) {
            down(); r.frame(&b,1,angle,2,20); assert(r.claim(1,2,21));
            r.frame(&c,1,angle,3,ms);
            assert(r.suppress()==(ms<250));
            if (ms>=250) assert(!r.token && !r.owner && !r.pending);
            lift();
        }
        // A corrupt frame must neither poison idle nor preserve a claim.
        assert(!r.invalidate());
        down(); r.frame(&b,1,angle,2,20); assert(r.claim(1,2,21));
        assert(r.invalidate() && !r.suppress());
        r.frame(&c,1,angle,3,30); assert(!r.suppress() && !r.take(1,2)); lift();
        down(); r.frame(&b,1,angle,2,20); assert(r.claim(1,2,21));
        r.frame(&c,1,angle,3,30); r.phase=RemoteWheel::Captured;
        assert(r.pending && r.invalidate() && !r.invalidate());
        assert(!r.pending && !r.token && !r.owner && !r.take(1,2));
        r.frame(&c,1,angle,4,40); assert(r.suppress()); lift();
        // A long successful scroll is not subject to the initial deadline.
        down(); r.frame(&b,1,angle,2,20); assert(r.claim(1,2,21));
        r.frame(&c,1,angle,3,30); r.phase=RemoteWheel::Captured;
        for (unsigned j=0;j<6000;++j) {
            assert(r.take(1,2)!=0);
            r.frame(j%2 ? &c : &b,1,angle,4+j,40+j*10);
        }
        lift();
        // No more takes from the owner. A lost all-up must not swallow a new contact.
        for (bool overlap : {false,true}) {
            down(); r.frame(&b,1,angle,2,20); assert(r.claim(1,2,21));
            r.frame(&c,1,angle,3,30); assert(r.phase==RemoteWheel::Cancel);
            r.phase=RemoteWheel::Captured;
            r.frame(&c,1,angle,4,60000); assert(r.suppress());
            if (overlap) {
                r.frame(group,2,angle,5,60010); assert(r.suppress());
                r.frame(group+1,1,angle,6,60020); assert(r.suppress());
            }
            r.frame(group+2,1,angle,7,60030);
            assert(!r.suppress() && r.token==7 && !r.take(1,2));
            lift();
        }
        for(int i=0;i<100;i++) {
            down();r.frame(&b,1,angle,2,20);assert(!r.claim(1,2,250));lift();
            down();assert(!r.claim(1,2,21));lift();
            down();r.frame(&b,1,angle,2,250);assert(!r.claim(1,2,21));lift();
            down();r.frame(group,3,angle,2,20);assert(!r.claim(1,2,21)&&!r.suppress());lift();
            down();r.frame(&b,1,angle,2,20);assert(!r.claim(99,2,21)&&r.claim(1,2,21));
            r.frame(group,3,angle,3,25);assert(!r.suppress());lift();
            down();r.frame(&b,1,angle,2,20);assert(r.claim(1,2,21)&&!r.claim(1,3,21));
            r.frame(&c,1,angle,3,30);assert(r.phase==RemoteWheel::Cancel&&!r.take(1,2));
            NativeRouter router{}; NativeOut out{};
            nativeUpdate(router,&a,1,w,h,out);nativeCancel(router,out);
            assert(out.count==2 && (out.report[0][1]&kSlotUntouch) && out.report[1][1]==kSlotValid);
            r.phase=RemoteWheel::Captured;
            assert(!r.take(2,2)&&!r.take(1,3)&&r.take(1,2)<0&&!r.take(1,2));
            r.frame(&a,1,angle,4,40);assert(r.take(1,2)>0);
            r.frame(&c,1,angle,5,50);r.frame(group,3,angle,6,60);
            assert(!r.take(1,2)&&r.suppress());lift();assert(!r.suppress());
            down();r.frame(&b,1,angle,2,20);assert(r.claim(1,2,21));r.frame(&c,1,angle,3,30);
            r.abandon();assert(!r.take(1,2)&&r.suppress());lift();
            down();r.frame(&b,1,angle,2,20);r.frame(group+1,1,angle,3,30);
            assert(!r.claim(1,2,21));lift();
            down();r.frame(&b,1,(angle+90)%360,2,20);assert(!r.claim(1,2,21));lift();
            down();r.frame(&b,1,angle,2,20);assert(r.claim(1,2,21));r.frame(&c,1,angle,3,30);
            r.phase=RemoteWheel::Captured;lift();r.frame(&a,1,angle,8,501);
            assert(!r.take(1,2)&&!r.claim(1,2,21));lift();
        }
    }
    for (int delta : {-300,-128,-127,-1,0,1,127,128,300}) {
    int steps=0;
    assert(wheelReports(delta,[&](const auto &p){
        assert(sizeof(p)==7&&!p[0]&&!p[1]&&!p[2]&&!p[3]&&!p[4]&&!p[6]);
        steps+=int8_t(p[5]);return true;
    })&&steps==delta);
    }
    int attempts=0;
    assert(!wheelReports(300,[&](const auto &){ return ++attempts!=2; }));
    assert(attempts==2);
    puts("remote physical wheel tests PASS");
}
