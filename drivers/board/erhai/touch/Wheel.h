// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace erhaitouch {
// UsbHidDescriptors.h kPointerDescriptor: buttons, X16, Y16, wheel, pan.
// Only called with bounded panel deltas. Never retry a partially sent batch.
template<typename Emit>
bool wheelReports(int steps, Emit emit) {
    while (steps) {
        int count = steps < -127 ? -127 : steps > 127 ? 127 : steps;
        const uint8_t report[7] = {0,0,0,0,0,uint8_t(count),0};
        if (!emit(report)) return false;
        steps -= count;
    }
    return true;
}
}
