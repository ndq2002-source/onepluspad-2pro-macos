// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOInterruptEventSource.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
#include <Sm8750AdspContract.h>
#include "Sm8750DpAux.h"
#include "DpSource.h"
#include "Sm8750DpVideo.h"
#include "../display/Sm8750Dpu/Sm8750DpScanout.h"
#include "../usb/Sm8750Dwc3/UsbHandoff.h"
#include "ErhaiUsbss.h"
#include "Sm8750DpLive.h"

static_assert(ERHAI_UCSI_CONNECTOR >= 1 && ERHAI_UCSI_CONNECTOR <= sm8750dp::kPorts);

namespace scan = sm8750dpu::dp;
class Sm8750Dp;

// One physical connector, including while the cable is unplugged.
class ErhaiDpPort : public IOService {
    OSDeclareDefaultStructors(ErhaiDpPort)
public:
    Sm8750Dp *owner = nullptr; // resident port service
    IOLock *guard = nullptr; // owned by the resident DP service
    scan::Connector current{};
    IOInterruptEventSource *watch = nullptr;
    bool registered = false;

    void update(const scan::Connector &next) {
        IOLockLock(guard);
        const bool changed = !current.matches(next);
        current = next;
        if (changed && watch) watch->interruptOccurred(nullptr, nullptr, 0);
        IOLockUnlock(guard);
        if (changed) setProperty("StreamGeneration", next.head.generation, 64);
    }

    static bool panel(void *context, void *, IOService *service, IONotifier *) {
        auto *port = static_cast<ErhaiDpPort *>(context);
        if (service->getProperty("sm8750-display-power-messages") &&
            !__atomic_exchange_n(&port->registered, true, __ATOMIC_ACQ_REL))
            port->registerService();
        return true;
    }
    IOReturn callPlatformFunction(const OSSymbol *, bool, void *, void *, void *, void *) override;
};

class Sm8750Dp : public IOService {
    OSDeclareDefaultStructors(Sm8750Dp)
    sm8750dp::DpRoute state{};
    IOLock *lock = nullptr;
    IOLock *lifecycle = nullptr;
    bool hostReady = false; // lifecycle lock, never inferred from an HPD event
    thread_call_t publish = nullptr, reprobe = nullptr;
    sm8750dp::DpSinkProbe probe{}; // lifecycle lock

    using Channel = scan::ExternalDisplay<scan::Live>;
    Channel channel{};
    scan::FirstAcquireFailure failure{};

    void recordAcquisition(uint64_t route, uint64_t sink, const scan::Acquisition &attempt) {
        const bool hadError = failure.error.failure;
        failure.update(route, sink, attempt);
        const auto &error = failure.error;
        if (!error.failure) {
            if (hadError) removeProperty("DpAcquireFailure");
            return;
        }
        if (hadError) return;
        char text[256];
        snprintf(text, sizeof text, "route=%llu sink=%llu reason=%s detail=%u observed=%u rc=%d"
                 " step=%u reg=%x expect=%x seen=%x",
                 (unsigned long long)route, (unsigned long long)sink, error.failure,
                 error.detail, error.observed, error.rc, error.step, error.reg, error.expect, error.seen);
        setProperty("DpAcquireFailure", text);
    }
    ErhaiDpPort *port = nullptr;
    uint64_t active = 0;
    uint32_t irqs = 0;
    sm8750dp::DpAuxSession<Channel, sm8750dp::AuxBus, sm8750dp::AuxProvider>
        session{channel, channel, channel.dpu, channel.usb};

    void unpublish() {
        if (port) port->update({});
    }

    bool advertise(const scan::Head &head) {
        if (!port) return false;
        port->update({head, active});
        return true;
    }

    void reportStopFailure() {
        setProperty("DpStopStage", channel.stopStage());
        setProperty("DpDiscovery", "shutdown-failed");
    }

    void clearDiscovery() {
        removeProperty("DpStopStage");
        removeProperty("UsbPhySample");
        removeProperty("DpDiscovery");
        removeProperty("DpTraining");
    }

    void discover(const sm8750dp::DpRoute &snapshot) {
        using namespace sm8750dp;
        const auto plan = plugPlan(snapshot.port);
        const bool attached = snapshot.canStream(hostReady);
        if (active && (!attached || !channel.routeCurrent(snapshot.route, snapshot.sink))) {
            active = 0;
            unpublish();
        }
        if (!active && session.bound() && !session.stop()) {
            reportStopFailure();
            return;
        }
        if (!attached) return;
        if (!active) {
            if (!channel.clean || session.bound() || !channel.prepare()) {
                setProperty("DpDiscovery", "unavailable");
                return;
            }
            IOLockLock(lock);
            const bool current = state.route == snapshot.route && state.currentSink(snapshot.sink);
            if (current) {
                channel.snapshot = snapshot;
                __atomic_store_n(&channel.liveSink, snapshot.sink, __ATOMIC_RELEASE);
            }
            IOLockUnlock(lock);
            if (!current) return;

            channel.stage = "irq-or-clocks";
            channel.sampled = false;
            channel.mode = channel.select = channel.overrideBits = UINT32_MAX;
            channel.capRead = {};
            active = session.start();
            irqs = snapshot.port.irqs;
        }
        scan::Head head{};
        scan::Admission first{};
        scan::Acquisition attempt{};
        auto status = DpHotplugStatus::Disconnected;
        if (active) {
            session.request(active, [&](Channel &io) {
                io.acquisition = {};
                status = io.hpd(true, irqs != snapshot.port.irqs, plan.lanes);
                attempt = io.acquisition;
                first = io.admission();
                irqs = snapshot.port.irqs;
                if (status == DpHotplugStatus::Active) head = io.head();
                return head.generation ? DpAuxStatus::Ack : DpAuxStatus::IoError;
            });
        }
        if (channel.routeCurrent(snapshot.route, snapshot.sink))
            recordAcquisition(snapshot.route, snapshot.sink, attempt);
        const auto &details = channel.discovery();
        const auto &training = details.training;
        // session.stop() retires the head and clears its discovery report.
        const auto caps = details.receiver;
        const auto modeCount = details.edid.modeCount;
        const auto report = details.report;
        if (active) channel.stage = head.generation ? "latched" : "stream-offline";
        const bool online = head.generation && channel.routeCurrent(snapshot.route, snapshot.sink) && advertise(head);
        if (!online && head.generation) channel.stage = "publish-failed";
        char line[384];
        snprintf(line, sizeof line, "hpd=%u train=%u aux=%u rate_khz=%u lanes=%u attempts=%u selected=%ux%u hz16=%u frame=%u stage=%s result=%u timing=%u first_id=%u first_result=%u mdp_hz=%u first_min_hz=%u",
                 unsigned(status), unsigned(training.status), unsigned(training.auxStatus),
                 training.link.rateKhz, training.link.lanes, training.attempts, head.mode.horizontal.active,
                 head.mode.vertical.active, head.mode.refresh16_16, head.frame,
                 channel.startStage(), unsigned(channel.startResult), channel.attemptedId(),
                 first.timingId, unsigned(first.result), first.inheritedMdpHz, first.minimumMdpHz);
        setProperty("DpTraining", line);
        if (channel.sampled) {
            const auto &s = channel.sample;
            snprintf(line, sizeof line, "route=%llu sink=%llu handoff=%u gdsc=%08x aux=%08x com_aux=%08x pipe=%08x ref=%08x",
                     (unsigned long long)snapshot.route, (unsigned long long)snapshot.sink, s.handoff,
                     s.gdsc, s.aux, s.comAux, s.pipe, s.clkref);
            setProperty("UsbPhySample", line);
        }
        const auto &read = channel.capRead;
        if (!online) {
            active = 0;
            unpublish();
            if (!session.stop() || !channel.clean) {
                reportStopFailure();
                return;
            }
            if (channel.routeCurrent(snapshot.route, snapshot.sink)) {
                const auto ticket = probe.failed(status, read.status, read.firstError, read.lastError);
                if (ticket) {
                    uint64_t deadline;
                    clock_interval_to_deadline(probe.delayMs, kMillisecondScale, &deadline);
                    thread_call_enter1_delayed(reprobe, reinterpret_cast<thread_call_param_t>(ticket), deadline);
                }
            }
        }
        snprintf(line, sizeof line, "%s mode=%08x typec=%08x override=%08x rev=%x lanes=%u rate_khz=%u modes=%u edid=%u.%u check=%s block=%u tag=%x section=%s offset=%u cap_addr=%x cap_tries=%u cap_first=%x cap_last=%x cap_status=%u cap_phy=%x probe_retries=%u probe_first=%x probe_pending=%u",
                 channel.stage, channel.mode, channel.select, channel.overrideBits, caps.revision,
                 caps.maxLanes, caps.maxRateKhz, unsigned(modeCount),
                 unsigned(report.version), unsigned(report.revision), report.result, report.failure.block,
                 report.failure.tag, report.failure.section, report.failure.offset,
                 read.address, read.attempts, read.firstError, read.lastError, unsigned(read.status),
                 read.phyStatus, probe.retries, probe.firstIrq, unsigned(probe.pending != 0));
        if (channel.routeCurrent(snapshot.route, snapshot.sink)) setProperty("DpDiscovery", line);
        else {
            removeProperty("UsbPhySample");
            removeProperty("DpTraining");
        }
    }

    static void report(thread_call_param_t ctx, thread_call_param_t token) {
        auto *self = static_cast<Sm8750Dp *>(ctx);
        IOLockLock(self->lifecycle);
        IOLockLock(self->lock);
        const auto snapshot = self->state;
        const bool accepted = self->probe.begin(snapshot, self->hostReady, reinterpret_cast<uintptr_t>(token));
        IOLockUnlock(self->lock);
        if (!accepted) {
            IOLockUnlock(self->lifecycle);
            return;
        }
        if (self->hostReady) {
            self->clearDiscovery();
            // A later training timeout on this sink must not erase the first
            // failed acquisition. Real sink changes expire the old evidence.
            if (snapshot.canStream(true)) self->recordAcquisition(snapshot.route, snapshot.sink, {});
            else self->recordAcquisition(0, 0, {});
        }
        self->setProperty("UsbHostReady", self->hostReady ? kOSBooleanTrue : kOSBooleanFalse);
        const auto &port = snapshot.port;
        const auto plan = sm8750dp::plugPlan(port);
        self->setProperty("HPD", port.hpd ? kOSBooleanTrue : kOSBooleanFalse);
        self->setProperty("AltMode", port.dp ? kOSBooleanTrue : kOSBooleanFalse);
        self->setProperty("LaneCount", plan.lanes, 32);
        self->setProperty("Orientation", port.orientation, 32);
        self->setProperty("SBUPlanValid", plan.drive ? kOSBooleanTrue : kOSBooleanFalse);
        self->setProperty("SBUVerified", snapshot.verified ? kOSBooleanTrue : kOSBooleanFalse);
        self->setProperty("SBUPending", snapshot.pending ? kOSBooleanTrue : kOSBooleanFalse);
        self->setProperty("SBUErrno", uint32_t(-snapshot.error), 32);
        self->setProperty("RouteGeneration", snapshot.route, 64);
        self->setProperty("SinkGeneration", snapshot.sink, 64);
        if (self->hostReady) self->discover(snapshot);
        IOLockUnlock(self->lifecycle);
    }

    static void done(void *ctx, uint64_t token, int result, bool restore) {
        auto *self = static_cast<Sm8750Dp *>(ctx);
        IOLockLock(self->lock);
        self->state.complete(token, result, restore);
        if (!self->state.currentSink(self->channel.snapshot.sink)) self->channel.invalidate();
        IOLockUnlock(self->lock);
        thread_call_enter(self->publish);
    }

    static void event(void *ctx, const Sm8750PortEvent *raw) {
        auto *self = static_cast<Sm8750Dp *>(ctx);
        const auto e = sm8750dp::decodePortEvent(raw->data, raw->length);
        if (!e.valid || e.port + 1u != ERHAI_UCSI_CONNECTOR) return;
        IOLockLock(self->lock);
        auto &state = self->state;
        const bool submit = state.update(e, ERHAI_UCSI_CONNECTOR);
        if (state.route != self->channel.snapshot.route || !state.currentSink(self->channel.snapshot.sink))
            self->channel.invalidate();
        const bool dp = sm8750dp::plugPlan(state.port).drive;
        const ErhaiSbuRequest request{self, done, state.route, dp, uint8_t(dp ? e.orientation : 0)};
        IOLockUnlock(self->lock);
        // ErhaiPower serializes notifications. The pump only queues here.
        if (submit) {
            const int err = erhai_usbss_request(&request);
            if (err) {
                IOLockLock(self->lock);
                state.rejected(request.generation, err);
                IOLockUnlock(self->lock);
            }
        }
        thread_call_enter(self->publish);
    }
public:
    IOReturn submit(uint64_t token, uint64_t epoch, const scan::Pixels &pixels) {
        bool lost = false;
        const auto status = session.request(token, [&](Channel &io) {
            const auto head = io.head();
            if (!head.generation) lost = true;
            if (head.generation != epoch || !pixels.valid(head.mode)) return sm8750dp::DpAuxStatus::IoError;
            io.producer = &pixels;
            const auto result = io.present(epoch, head.frontSlot ^ 1u);
            io.producer = nullptr;
            lost = result != scan::Result::ok;
            return lost ? sm8750dp::DpAuxStatus::IoError : sm8750dp::DpAuxStatus::Ack;
        });
        if (lost) thread_call_enter(publish);
        return status == sm8750dp::DpAuxStatus::Ack ? kIOReturnSuccess : kIOReturnOffline;
    }

    IOReturn callPlatformFunction(const OSSymbol *name, bool wait, void *out, void *size,
                                  void *param, void *arg) override {
        if (name && name->isEqualTo(sm8750usb::kDpResumeFunction)) {
            // USB may wake before the pump. Do not replay the old SBU target.
            erhai_usbss_host_wake();
            IOLockLock(lock);
            const bool refresh = state.resume();
            if (refresh) channel.invalidate();
            IOLockUnlock(lock);
            if (refresh) thread_call_enter(publish);
            return kIOReturnSuccess;
        }
        if (name && name->isEqualTo(sm8750dp::kHostReadyFunction)) {
            IOLockLock(lifecycle);
            hostReady = true;
            IOLockUnlock(lifecycle);
            thread_call_enter(publish);
            return kIOReturnSuccess;
        }
        // USB calls before stopping Apple xHCI, outside its clock lock.
        // No new request can start until the next successful mixed handoff.
        if (name && name->isEqualTo(sm8750dp::kParkFunction)) {
            IOLockLock(lifecycle);
            hostReady = false;
            probe.clear();
            setProperty("UsbHostReady", kOSBooleanFalse);
            clearDiscovery();
            recordAcquisition(0, 0, {});
            channel.invalidate();
            active = 0;
            const bool drained = session.stop() && channel.clean;
            if (drained) setProperty("DpDiscovery", "parked");
            else reportStopFailure();
            unpublish();
            IOLockUnlock(lifecycle);
            return drained ? kIOReturnSuccess : kIOReturnBusy;
        }
        if (!name || !name->isEqualTo(sm8750dp::kRouteFunction))
            return IOService::callPlatformFunction(name, wait, out, size, param, arg);
        if (!out || uintptr_t(size) != sizeof(state)) return kIOReturnBadArgument;
        IOLockLock(lock);
        *static_cast<sm8750dp::DpRoute *>(out) = state;
        IOLockUnlock(lock);
        return kIOReturnSuccess;
    }

    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        lock = IOLockAlloc();
        if (!lock) return false;
        lifecycle = IOLockAlloc();
        if (!lifecycle) {
            IOLockFree(lock);
            return false;
        }
        publish = thread_call_allocate_with_options(report, this, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
        reprobe = thread_call_allocate_with_options(report, this, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
        static const Sm8750PortClient client = {event};
        if (!publish || !reprobe || sm8750_port_events(&client, this) < 0) {
            if (reprobe) thread_call_free(reprobe);
            if (publish) thread_call_free(publish);
            IOLockFree(lifecycle);
            IOLockFree(lock);
            return false;
        }
        retain(); // PortEvents has no unregister API; callbacks are resident.
        // Match only after the internal display so first-display consumers
        // (touch, power and sensors) keep their original provider.
        auto *match = IOService::serviceMatching("NativeGopDisplay");
        auto *connector = new ErhaiDpPort;
        if (match && connector && connector->init() && connector->attach(this)) {
            connector->owner = this;
            connector->guard = lock;
            IOLockLock(lifecycle);
            port = connector;
            IOLockUnlock(lifecycle);
            if (!IOService::addMatchingNotification(gIOPublishNotification, match, ErhaiDpPort::panel, connector, nullptr))
                setProperty("DpPortError", "panel-notifier");
        } else {
            OSSafeReleaseNULL(connector);
            setProperty("DpPortError", "connector");
        }
        OSSafeReleaseNULL(match);
        registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(Sm8750Dp, IOService)

OSDefineMetaClassAndStructors(ErhaiDpPort, IOService)

IOReturn ErhaiDpPort::callPlatformFunction(const OSSymbol *name, bool wait, void *data, void *size,
                                           void *a, void *b) {
    if (isInactive()) return kIOReturnOffline;
    if (name && name->isEqualTo(scan::kWatchHead)) {
        auto *event = static_cast<IOInterruptEventSource *>(data);
        if (!event) return kIOReturnBadArgument;
        IOLockLock(guard);
        const bool ok = !watch || watch == event;
        if (ok) watch = size ? event : nullptr;
        if (ok && watch) watch->interruptOccurred(nullptr, nullptr, 0);
        IOLockUnlock(guard);
        return ok ? kIOReturnSuccess : kIOReturnBusy;
    }
    IOLockLock(guard);
    const auto snapshot = current;
    IOLockUnlock(guard);
    if (name && name->isEqualTo(scan::kHeadQuery)) {
        if (!data || uintptr_t(size) != sizeof(snapshot)) return kIOReturnBadArgument;
        *static_cast<scan::Connector *>(data) = snapshot;
        return kIOReturnSuccess;
    }
    if (name && name->isEqualTo(scan::kFrameSubmit)) {
        if (!data || uintptr_t(size) != sizeof(scan::Pixels) || !a || uintptr_t(b) != sizeof(snapshot))
            return kIOReturnBadArgument;
        if (!snapshot.live() || !snapshot.matches(*static_cast<scan::Connector *>(a))) return kIOReturnOffline;
        return owner->submit(snapshot.token, snapshot.head.generation, *static_cast<scan::Pixels *>(data));
    }
    return IOService::callPlatformFunction(name, wait, data, size, a, b);
}
