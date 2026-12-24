// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "DpPort.h"

namespace sm8750dp {
constexpr char kHostReadyFunction[] = "sm8750-dp-host-ready";
constexpr char kParkFunction[] = "sm8750-dp-park";
constexpr char kRouteFunction[] = "sm8750-dp-route";
// Serialized by the DP service. An HDMI unplug changes only the sink.
// Route generations must also change on detach/replug of the same dock.
struct DpRoute {
    PortState port{};
    uint64_t route = 0, sink = 0;
    bool pending = false, verified = false, restoreNeeded = false;
    int error = 0;

    bool update(const PortEvent &event, unsigned connector) {
        if (!event.valid || event.port + 1u != connector) return false;
        const auto old = plugPlan(port);
        const auto step = portStep(port, event);
        const auto plan = plugPlan(port);
        const bool changed = old.drive != plan.drive ||
            (plan.drive && (step.changes & (kChPin | kChOrientation | kChMux)));
        if (changed || (step.changes & (kChHpdUp | kChHpdDown))) ++sink;
        // A new PAN after a failed request can supply a fresh witness. Never
        // start a USB-only transaction for an unrelated USB peripheral.
        if (!changed && !(error && !pending && (plan.drive || restoreNeeded))) return false;
        // A superseded in-flight request may already have touched hardware.
        // Only a response from the owner can discharge that obligation.
        restoreNeeded |= pending;
        ++route;
        pending = true;
        verified = false;
        error = 0;
        return true;
    }

    void rejected(uint64_t token, int result) {
        complete(token, result, restoreNeeded);
    }

    void complete(uint64_t token, int result, bool restore = false) {
        if (token != route) return;
        if (verified && result) ++sink;
        pending = false;
        error = result;
        restoreNeeded = restore;
        verified = !result && plugPlan(port).drive;
    }

    // The PAN assigns QMP lanes. WCD939x verifies the separate AUX
    // switch asynchronously. Only the stopped host can prepare lanes
    // before that readback, never the stream or the live USB controller.
    bool parkedDp() const {
        const auto plan = plugPlan(port);
        return route && !error && port.attached && plan.drive &&
               (verified || (pending && !restoreNeeded));
    }

    bool verifiedDp() const { return verified && parkedDp(); }

    bool canStream(bool hostReady) const {
        return hostReady && verifiedDp() && sink && currentSink(sink);
    }

    // HPD may stay high across suspend. Expire the old stream and its
    // requests without manufacturing a new Type-C attachment.
    bool resume() {
        if (!verifiedDp() || !port.hpd) return false;
        ++sink;
        return true;
    }

    bool currentSink(uint64_t token) const {
        return verified && port.hpd && token == sink;
    }
};
}
