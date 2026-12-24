// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../ErhaiPointer.h"
#include <cassert>
#include <cstdio>
#include <vector>
using namespace erhaipointer;
int main() {
    Gesture g{Gesture::Idle,.5,4,1};
    std::vector<int> output;
    auto send = [&](double t,ScreenSlot a,ScreenSlot b={},ScreenSlot c={},ScreenSlot d={}) {
        ScreenSlot slots[kScreenSlots]={a,b,c,d};
        uint8_t raw[kScreenReportBytes];
        screenReport(slots,raw);
        int delta = g.input(raw,sizeof raw,t);
        if (delta) output.push_back(delta);
    };
    auto check = [&](std::vector<int> expected){assert(output==expected);output.clear();};
    ScreenSlot a{7,1,0,0}, b{7,2,0,0}, lift{4,1,0,0}, corner{7,1,32767,32767};
    const Point landscape{1508,1067}, portrait{1067,1508};
    ScreenSlot tr{7,1,32767,0}, bl{7,1,0,32767};
    ScreenSlot samples[] = {a,tr,corner,bl,{7,1,4681,9362}};
    struct Case { unsigned angle; Point extent, expected[5]; };
    const Case cases[] = {
        {90,portrait,{{1066,0},{1066,1507},{0,1507},{0,0},{5330./7,1507./7}}},
        {270,portrait,{{0,1507},{0,0},{1066,0},{1066,1507},{2132./7,9042./7}}},
        {0,landscape,{{0,0},{1507,0},{1507,1066},{0,1066},{1507./7,2132./7}}},
        {180,landscape,{{1507,1066},{0,1066},{0,0},{1507,0},{9042./7,5330./7}}}
    };
    for (auto &test : cases) {
        g.layout(test.angle,test.extent);
        for (unsigned i=0; i<5; ++i) {
            send(1,samples[i]);
            assert(g.origin.x==test.expected[i].x && g.origin.y==test.expected[i].y);
            send(1.1,lift);send(1.2,samples[i]);send(1.3,lift);
            check({});
        }
        send(2,a);send(2.1,test.angle%180 ? tr : bl);send(2.2,lift);
        int height = int(test.extent.y)-1;
        check({test.angle >= 180 ? -height : height});
    }
    g.layout(0,landscape);
    send(3,a);send(3.1,tr);send(3.2,corner);send(3.3,lift);check({});
    send(4,a);send(4.6,bl);send(4.7,lift);check({});
    send(5,a);send(5.1,{15,1,0,0});send(5.2,bl);send(5.3,lift);check({});
    send(6,a);send(6.1,{0x80,1,0,0});send(6.2,bl);send(6.3,lift);check({});
    send(7,a);send(7.1,lift,b);send(7.2,{},{7,2,0,32767});send(7.3,{});check({});
    send(8,a);send(8.1,bl);send(8.2,a);send(8.3,lift);check({1066,-1066});
    send(9,a);g.cancel();send(9.1,bl);send(9.2,lift);check({});
    send(10,a);g.layout(90,portrait);send(10.1,tr);send(10.2,lift);check({});
    g.layout(0,landscape);
    for (int i=0; i<100; ++i) {
        send(10.4,a,b,{7,3,0,0});send(10.5,bl,b);send(10.6,a);send(10.7,bl);send(10.8,lift);check({});
        send(11,a);send(11.1,bl,b);send(11.2,corner,b,{7,3,0,0});
        send(11.3,a,b,{7,3,0,0},{7,4,0,0});send(11.4,bl,b);send(11.5,a);send(11.6,lift);
        check({});
        send(12,a);send(12.1,bl);send(12.2,a,b,{7,3,0,0});send(12.3,bl);send(12.4,lift);
        check({1066});
        send(13,a);send(13.1,bl);send(13.2,lift);check({1066});
    }
    send(14,a);send(14.1,{7,1,1,2});
    assert(output.empty());
    send(14.2,bl);
    assert(output.size()==1 && output[0]==1066);
    send(14.3,bl,b);send(14.4,a);
    assert(output.size()==1);
    send(14.5,lift);check({1066});
    send(15,a,b);send(15.1,bl,b);
    assert(output.empty());
    send(15.2,bl);send(15.3,a);
    assert(output.empty());
    send(15.4,lift);send(16,a);send(16.5,bl);
    assert(output.empty());
    send(16.6,lift);send(17,bl);send(17.1,a);
    assert(output.size()==1 && output.front()==-1066);
    g.cancel();send(17.2,bl);
    assert(output.size()==1);
    send(17.3,lift);check({-1066});
    send(18,a);send(18.1,{7,1,0,32768});send(18.2,bl);
    assert(output.empty());
    send(18.3,lift);send(19,a);send(19.1,{7,2,0,32767});
    assert(output.empty());
    send(19.2,lift);send(20,{},b);send(20.1,{},{7,2,0,32767});
    assert(output.size()==1 && output[0]==1066);
    send(20.2,{},{4,2,0,0});check({1066});
    send(21,a);send(21.1,bl);g.layout(0,{1200,900});send(21.2,a);
    assert(output.size()==1);
    send(21.3,lift);check({1066});
    send(22,a);send(22.1,bl);
    assert(output.size()==1 && output[0]==899);
    send(22.2,lift);check({899});
    send(23,a,b,{7,3,0,0});send(23.1,bl,b,{7,3,0,32767});
    assert(output.empty());
    send(23.2,lift);send(24,a);send(24.1,bl);
    assert(output.size()==1 && output[0]==899);
    send(24.2,lift);check({899});
    g.pointsPerLine=10;
    g.layout(0,{1200,32768});
    send(25,a);send(25.1,{7,1,0,7});check({});
    send(25.2,{7,1,0,13});check({1});assert(g.action==Gesture::Wheel);

    send(25.3,{7,1,0,21});send(25.4,a);check({1,-2});assert(g.action==Gesture::Wheel);
    send(25.5,{7,1,0,9});send(25.6,lift);check({});
    send(26,a);send(26.1,{7,1,0,6});check({});assert(g.action==Gesture::Wheel);
    send(26.2,{7,1,0,10});check({1});
    assert(remoteClient("com.microsoft.rdc.macos"));
    assert(remoteClient("com.p5sys.jump.mac.viewer"));
    assert(remoteClient("com.youqu.ios.ToDesk"));
    assert(remoteClient("com.oray.sunlogin.controlclient"));
    assert(!remoteClient("") && !remoteClient("com.microsoft.rdc.macos.helper"));
    assert(needsMouseClick("com.p5sys.jump.mac.viewer"));
    assert(!needsMouseClick("com.microsoft.rdc.macos") && !needsMouseClick(""));
    WheelCounts counts;
    assert(!counts.record(0,0));
    assert(!counts.record(41,42));
    assert(counts.observed==2 && counts.own==0);
    assert(counts.record(42,42));
    assert(!counts.record(42,42));
    assert(counts.observed==4 && counts.own==2);
    Retirement retirement;
    int first = 1, replacement = 2;
    assert(!retirement.begin(&first,&replacement));
    assert(retirement.begin(&first,&first));
    assert(!retirement.begin(&first,&first));
    assert(!retirement.accepts(&first,&first));
    assert(!retirement.complete(&replacement,&first));
    assert(retirement.accepts(&replacement,&replacement));
    assert(retirement.begin(&replacement,&replacement));
    assert(!retirement.complete(&replacement,&first));
    assert(retirement.complete(&replacement,&replacement));
    assert(!retirement.complete(&replacement,&replacement));
    send(26.3,lift);assert(g.state==Gesture::Idle && g.action==Gesture::Wheel);
    assert(acceptStroke(1,1,true,42,42,g.action));
    assert(!acceptStroke(1,2,true,42,42,g.action));
    assert(!acceptStroke(1,1,false,42,42,g.action));
    assert(!acceptStroke(1,1,true,42,43,g.action));
    send(27,a);assert(acceptStroke(2,2,true,42,42,g.action));
    send(27.1,lift);assert(g.action==Gesture::Click);
    send(28,a);send(28.1,tr);assert(g.action==Gesture::Native);send(28.2,lift);
    send(29,a);send(29.6,bl);assert(g.action==Gesture::Native);send(29.7,lift);
    send(30,a);send(30.1,a,b);send(30.2,lift);assert(g.action==Gesture::Cancel);
    send(31,a);g.cancel();assert(!acceptStroke(3,3,true,42,42,g.action) && g.action==Gesture::Cancel);
    send(31.1,lift);
    // Without allowRightClick (Windows App), stationary hold followed by movement stays Native.
    send(32.0,a);send(32.6,a);assert(g.state==Gesture::Tracking && g.action==Gesture::Click);
    send(32.7,bl);assert(g.action==Gesture::Native && g.state==Gesture::Blocked);send(32.8,lift);
    // With allowRightClick (Jump Desktop), stationary hold triggers RightClick once and blocks.
    auto sendClick=[&](double t,ScreenSlot s0){
        ScreenSlot slots[kScreenSlots]={s0};uint8_t raw[kScreenReportBytes];
        screenReport(slots,raw);return g.input(raw,sizeof raw,t,true);
    };
    sendClick(33.0,a);sendClick(33.6,a);assert(g.action==Gesture::RightClick && g.state==Gesture::Blocked);
    assert(acceptStroke(4,4,true,42,42,g.action));
    sendClick(33.7,bl);assert(g.action==Gesture::RightClick);
    sendClick(33.8,lift);assert(g.state==Gesture::Idle);
    // Stationary hold lifting at >= hold without an intermediate frame also resolves to RightClick.
    sendClick(34.0,a);sendClick(34.6,lift);assert(g.action==Gesture::RightClick && g.state==Gesture::Idle);
    Session session;
    assert(session.canPost(42,42,true));
    assert(!session.canPost(42,42,false));
    assert(!session.canPost(42,43,true));
    assert(!session.canPost(0,0,true));
    assert(!session.wantsPanel(false));
    for (unsigned bits=1;bits<8;++bits) {
        session = {bool(bits&1),bool(bits&2),bool(bits&4)};
        assert(!session.canPost(42,42,true));
    }
    session = {};
    assert(session.canPost(42,42,true));
    puts("Shared touch, vertical scroll, focus and rotations PASS");
}
