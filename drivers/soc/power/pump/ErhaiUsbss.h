// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

// Single resident DP client. A newer target supersedes any pending target.
// Completion runs unlocked on the pump thread (on the starter if worker creation fails). A committed route is revoked
// on sleep/stop, even if HDMI remains plugged into the dock.
struct ErhaiSbuRequest {
    void *owner;
    void (*complete)(void *, uint64_t, int, bool restoreNeeded);
    uint64_t generation;
    bool dp;
    uint8_t orientation;
};

// Released host resumed. Allows queuing a new PAN, never switch I/O.
extern "C" void erhai_usbss_host_wake();

// Zero means queued, never permission to use AUX.
extern "C" int erhai_usbss_request(const ErhaiSbuRequest *);
