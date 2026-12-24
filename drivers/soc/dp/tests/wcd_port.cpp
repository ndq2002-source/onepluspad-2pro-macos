// SPDX-License-Identifier: GPL-2.0-only
#include "DpPort.h"
#include <assert.h>
#include <stdio.h>
using namespace sm8750dp;

int main() {
    uint8_t raw[32] = {0x0c, 0x80, 0, 0, 2, 0, 0, 0, 0x16, 0, 1, 0xff};
    unsigned accepted = 0;
    for (unsigned orientation = 0; orientation < 2; ++orientation)
        for (unsigned pin = 3; pin <= 6; ++pin)
            for (unsigned mux = 0; mux <= 255; ++mux) {
                raw[13] = orientation;
                raw[14] = mux;
                raw[20] = 0x40 | pin;
                auto event = decodePortEvent(raw, sizeof raw);
                PortState state;
                const auto changes = portStep(state, event).changes;
                const bool shared = pin == 4 || pin == 6;
                const bool allowed = mux == (shared ? 3 : 2);
                const auto plan = plugPlan(state);
                assert(plan.drive == allowed);
                assert(bool(changes & kChPinMuxMismatch) == (mux && !allowed));
                if (!allowed) continue;
                ++accepted;
                assert(plan.usb3 == shared && plan.lanes == (shared ? 2 : 4));
                assert(plan.switchEnable == 0xf8);
                assert(plan.switchSelect == (orientation ? 0x94 : 0x54));
                auto wcd = wcdPlan(true, true, orientation);
                uint8_t regs[0x500]{};
                for (unsigned i = 0; i < wcd.count; ++i) {
                    const auto r = wcd.registers[i];
                    regs[r.address] = (regs[r.address] & ~r.mask) | r.value;
                }
                auto read = [&](unsigned a, uint8_t &v) { v = regs[a]; return true; };
                assert(wcdMatches(wcd, read));
                regs[0x404] ^= 0x80;
                assert(!wcdMatches(wcd, read));
                assert(changes & kChHpdUp);
                event.irq = true;
                assert(portStep(state, event).changes & kChIrqHpd);
                event.mux = kMuxNone;
                event.dp = false;
                assert(portStep(state, event).changes & kChHpdDown);
            }
    assert(accepted == 8);
    assert(!wcdPlan(true, true, 2).valid);
    puts("2048 pin/mux/orientation combinations, 8 valid routes: PASS");
}
