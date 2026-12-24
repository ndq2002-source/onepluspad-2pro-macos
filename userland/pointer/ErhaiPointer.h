// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <string_view>
#include "../../drivers/board/erhai/touch/TouchScreenHid.h"
#include "../../drivers/board/erhai/touch/TouchRotation.h"

namespace erhaipointer {
using namespace erhaitouch;
struct Point { double x, y; };
inline bool remoteClient(std::string_view id) {
    return id == "com.microsoft.rdc.macos" || id == "com.p5sys.jump.mac.viewer" ||
           id == "com.youqu.ios.ToDesk" || id == "com.oray.sunlogin.controlclient";
}
inline bool needsMouseClick(std::string_view id) {
    return id == "com.p5sys.jump.mac.viewer";
}

struct WheelCounts {
    unsigned observed = 0, own = 0;
    bool record(int64_t tag,int pid) {
        ++observed;
        return pid > 0 && tag == pid && ++own == 1;
    }
};

struct Retirement {
    const void *pending = nullptr;
    bool accepts(const void *active, const void *sender) const {
        return active && sender == active && !pending;
    }
    bool begin(const void *active, const void *sender) {
        if (!accepts(active,sender)) return false;
        pending = sender;
        return true;
    }
    bool complete(const void *active, const void *sender) {
        if (!sender || pending != sender) return false;
        pending = nullptr;
        return active == sender;
    }
};

struct Session {
    bool systemAsleep = false, displayAsleep = false, inactive = false;
    bool wantsPanel(bool remote) const {
        return remote && !systemAsleep && !displayAsleep && !inactive;
    }
    bool canPost(int target, int front, bool active) const {
        return wantsPanel(active) && target > 0 && target == front;
    }
};

// Keep the decision through lift while the first contact is being validated.
struct Gesture {
    enum State { Idle, Tracking, Scrolling, Blocked } state = Idle;
    double hold, radius, pointsPerLine;
    enum Action { Click, Wheel, RightClick, Native, Cancel } action = Cancel;
    double start = 0, lastY = 0;
    Point origin{}, extent{};
    unsigned finger = 0, angle = 0;

    void cancel() {
        action = Cancel;
        if (state != Idle) state = Blocked;
    }
    void layout(unsigned degrees, Point size) {
        if (angle != degrees || extent.x != size.x || extent.y != size.y) cancel();
        angle = degrees;
        extent = size;
    }
    int input(const uint8_t *data, unsigned bytes, double time, bool allowRightClick = false) {
        if (bytes != kScreenReportBytes || data[0] != kScreenReportId) {
            action = Cancel;
            state = Blocked;
            return 0;
        }
        unsigned contact = 0;
        bool lifted = false;
        Point pos{};
        for (unsigned i = 0; i < kScreenSlots; ++i) {
            auto p = data + 1 + i*kScreenSlotBytes;
            if (!p[0] && !p[1]) continue;
            if (p[0] == kSlotValid && p[1] == i+1) { lifted = true; continue; }
            unsigned x = p[2] | p[3]<<8, y = p[4] | p[5]<<8;
            if (contact || p[1] != i+1 || p[0] != (kSlotValid|kSlotTip|kSlotInRange) ||
                x > kScreenMax || y > kScreenMax) {
                action = Cancel;
                state = Blocked;
                return 0;
            }
            contact = i+1;
            auto q = pat_rotate(angle,x,y,kScreenMax+1,kScreenMax+1);
            pos = {q.x*(extent.x-1)/kScreenMax, q.y*(extent.y-1)/kScreenMax};
        }
        if (!contact) {
            if (allowRightClick && state == Tracking && time - start >= hold) action = RightClick;
            state = Idle;
            return 0;
        }
        if (lifted || (state != Idle && contact != finger)) { action = Cancel; state = Blocked; }
        if (state == Blocked) return 0;
        if (state == Idle) {
            state = Tracking;
            finger = contact;
            start = time;
            action = Click;
            origin = pos;
            lastY = pos.y;
            return 0;
        }
        if (state == Tracking) {
            double dx = pos.x-origin.x, dy = pos.y-origin.y;
            if (dx*dx + dy*dy <= radius*radius) {
                if (allowRightClick && time-start >= hold) {
                    action = RightClick;
                    state = Blocked;
                }
                return 0;
            }
            if (time-start >= hold || dy*dy <= dx*dx) {
                action = Native;
                state = Blocked;
                return 0;
            }
            action = Wheel;
            state = Scrolling;
        }
        int delta = int((pos.y-lastY)/pointsPerLine);
        lastY += delta*pointsPerLine;
        return delta;
    }
};
inline bool acceptStroke(unsigned ticket,unsigned generation,bool opened,int pid,int target,Gesture::Action action) {
    return ticket == generation && opened && pid == target &&
           (action == Gesture::Click || action == Gesture::Wheel || action == Gesture::RightClick);
}
}
