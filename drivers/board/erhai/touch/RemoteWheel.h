// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "TouchNative.h"
#include "TouchRotation.h"

namespace erhaitouch {
// Screen coordinates follow the measured 1508 x 1067 built-in mode. The
// helper also checks AppKit's drag radius, long press and line resolution.
struct RemoteWheel {
    // c263246 RemoteWheel::claim: apply the same cutoff to the first cancellation.
    static constexpr unsigned decisionMs = 250;
    enum Phase { Idle, Candidate, Vertical, Native, Cancel, Captured, Drain } phase = Idle;
    uint64_t token = 0, startMs = 0;
    uint32_t angle = 0;
    int owner = 0, x = 0, y = 0, anchor = 0, pending = 0;
    uint8_t finger = 0;
    unsigned contactMask = 0;

    bool claim(uint64_t stamp, int pid,uint64_t ms) {
        if (!stamp || token!=stamp || owner || pid<=0 || ms-startMs>=decisionMs || phase!=Vertical) return false;
        owner=pid;
        return true;
    }
    int take(uint64_t stamp, int pid) {
        if (!stamp || token!=stamp || owner!=pid || pid<=0 || phase!=Captured) return 0;
        int n=pending;
        pending=0;
        return n;
    }
    void abandon() {
        unsigned draining = suppress() ? contactMask : 0;
        *this=RemoteWheel{};
        contactMask=draining;
        phase=draining ? Drain : Native;
    }
    // An unreadable report can hide a lift. Revoke only an active stroke;
    // never synthesize a new down for a finger already cancelled.
    bool invalidate() {
        if (!token) return false;
        abandon();
        return true;
    }
    void frame(const NativeContact *c,unsigned n,unsigned degrees,uint64_t stamp,uint64_t ms) {
        if (!n) { *this=RemoteWheel{}; return; }
        if (phase==Native) return;
        // processContacts validates IDs 1..10. A lost empty frame must not
        // extend cancellation to a new set, or restart a still-held finger.
        unsigned current=0;
        for (unsigned i=0;i<n;++i) current |= 1u << (c[i].id-1);
        if (suppress() && !(current & contactMask)) *this=RemoteWheel{};
        contactMask=current;
        if (phase==Drain) return;
        if (n!=1 || c->palm || (phase!=Idle && (c->id!=finger || angle!=degrees))) {
            abandon();
            return;
        }
        auto p=pat_rotate(degrees,c->x,c->y,erhaitouchboard::panel_width,erhaitouchboard::panel_height);
        bool portrait=degrees==90 || degrees==270;
        // Match Gesture::input before rounding to whole desktop points.
        auto hid=pat_rotate(degrees,screenScale(c->x,erhaitouchboard::panel_width),
            screenScale(c->y,erhaitouchboard::panel_height),kScreenMax+1,kScreenMax+1);
        int py=p.y*(portrait?1507:1066)/(p.height-1);
        if (phase==Idle) {
            token=stamp; startMs=ms; angle=degrees; finger=c->id;
            x=hid.x; y=hid.y; anchor=py; phase=Candidate;
            return;
        }
        // A grant is provisional until the worker actually cancels native input.
        if ((phase==Candidate || phase==Vertical) && ms-startMs>=decisionMs) {
            abandon();
            return;
        }
        if (phase==Candidate) {
            int64_t dx=(hid.x-x)*(portrait?1066:1507);
            int64_t dy=(hid.y-y)*(portrait?1507:1066);
            if (dx*dx+dy*dy<=25LL*kScreenMax*kScreenMax) return;
            if (dx*dx>=dy*dy) { abandon(); return; }
            phase=Vertical;
        }
        if (phase==Vertical && owner) phase=Cancel;
        if (phase==Cancel || phase==Captured) {
            int delta=(py-anchor)/10;
            pending+=delta;
            anchor+=delta*10;
        }
    }
    bool suppress() const { return phase==Cancel || phase==Captured || phase==Drain; }
};
}
