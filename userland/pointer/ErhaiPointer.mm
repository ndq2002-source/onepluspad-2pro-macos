// SPDX-License-Identifier: BSD-2-Clause-Patent
#import <Cocoa/Cocoa.h>
#import <ApplicationServices/ApplicationServices.h>
#import <IOKit/hid/IOHIDDevice.h>
#include "ErhaiPointer.h"
#import <IOKit/IOMessage.h>
using namespace erhaipointer;

static IOHIDDeviceRef screen;
static uint8_t report[kScreenReportBytes];
static Gesture gesture{};
static NSStatusItem *item;
static bool opened;
static Session session;
static Retirement retirement;
static IONotificationPortRef port;
static io_iterator_t matches;
@interface ErhaiPointer : NSObject <NSApplicationDelegate>
- (void)syncFocus:(NSNotification *)note;
@end
static pid_t targetPID;
static void releasePanel(NSString *status);

static bool updatePanel() {
    CGDirectDisplayID display = CGMainDisplayID();
    if (!display || !CGDisplayIsBuiltin(display)) return false;
    CGRect bounds = CGDisplayBounds(display);
    double angle = CGDisplayRotation(display);
    if (CGRectIsEmpty(bounds) || !CGPointEqualToPoint(bounds.origin,CGPointZero) ||
        !(angle >= 0 && angle < 360) || angle != unsigned(angle) || !pat_valid(unsigned(angle)))
        return false;
    bool portrait=angle==90 || angle==270;
    if (bounds.size.width!=(portrait?1067:1508) || bounds.size.height!=(portrait?1508:1067)) return false;
    gesture.layout(unsigned(angle),{bounds.size.width,bounds.size.height});
    return true;
}
// IOHIDDeviceClass still owns its callback lock until we return to the run loop.
static void retire(void *sender, NSString *status, bool removed) {
    if (!retirement.begin(screen,sender)) return;
    gesture.cancel();
    IOHIDDeviceRef old = screen;
    CFRetain(old);
    dispatch_async(dispatch_get_main_queue(), ^{
        if (retirement.complete(screen,old)) {
            releasePanel(status);
            if (removed) [(ErhaiPointer *)NSApp.delegate syncFocus:nil];
        }
        CFRelease(old);
    });
}
static id boundWindow;
static unsigned generation;
static io_service_t provider;
static io_object_t interest;
static uint64_t token, claimed;
static CGPoint anchor;
static unsigned claimCount, failures, lostTarget, movedCursor, completed, interrupted, clickCount;
static bool reverseWheel, strokeNeedsClick, targetNeedsClick;
static double lastTapTime;
static CGPoint lastTapPoint;
static CGWindowID lastTapWindow;
static int64_t lastTapClicks;
static unsigned pendingClickTicket;
static bool pendingClickRight;
static CGPoint pendingClickPoint;
static uint64_t activeToken() {
    if (!provider) return 0;
    NSNumber *value = CFBridgingRelease(IORegistryEntryCreateCFProperty(provider,CFSTR("ErhaiStroke"),nullptr,0));
    return [value isKindOfClass:NSNumber.class] ? value.unsignedLongLongValue : 0;
}
static CGWindowID strokeWindow;
static CGRect strokeBounds;

static id attribute(id element, NSString *key) {
    CFTypeRef value = nullptr;
    if (!element || AXUIElementCopyAttributeValue((__bridge AXUIElementRef)element,
            (__bridge CFStringRef)key,&value) != kAXErrorSuccess) return nil;
    return CFBridgingRelease(value);
}
static id focused(pid_t pid) {
    id app = CFBridgingRelease(AXUIElementCreateApplication(pid));
    return attribute(app,@"AXFocusedWindow");
}
static CGRect frame(id element) {
    id p = attribute(element,@"AXPosition"), s = attribute(element,@"AXSize");
    CGRect r{};
    if (!p || !s || !AXValueGetValue((__bridge AXValueRef)p,kAXValueTypeCGPoint,&r.origin) ||
        !AXValueGetValue((__bridge AXValueRef)s,kAXValueTypeCGSize,&r.size)) return CGRectNull;
    return r;
}
// Probed on Windows App (_NS:10 / _NS:95; Connection Center has _NS:54 / AXSplitGroup)
// and Jump Desktop 10.15.46 (_NS:8 / _NS:16 RemoteScreenWindow; MainWindow has AXSplitGroup).
enum class ClientKind { Other, Microsoft, Jump };
static ClientKind clientKind(NSString *bundle) {
    if ([bundle isEqual:@"com.microsoft.rdc.macos"]) return ClientKind::Microsoft;
    if ([bundle isEqual:@"com.p5sys.jump.mac.viewer"]) return ClientKind::Jump;
    return ClientKind::Other;
}
static bool hasRole(id w, NSString *role) {
    for (id child in attribute(w,@"AXChildren")) {
        if ([attribute(child,@"AXRole") isEqual:role]) return true;
    }
    return false;
}
static bool sessionWindow(id w, ClientKind kind, id manual, CGRect bounds) {
    if (!w) return false;
    if (![attribute(w,@"AXSubrole") isEqual:@"AXStandardWindow"]) return false;
    if ([w isEqual:manual]) {
        if (kind == ClientKind::Microsoft && ![attribute(w,@"AXIdentifier") isEqual:@"_NS:10"]) return false;
        if (kind == ClientKind::Jump && (![attribute(w,@"AXIdentifier") isEqual:@"_NS:8"] || hasRole(w,@"AXSplitGroup"))) return false;
        return true;
    }
    if (kind == ClientKind::Microsoft) {
        if (![attribute(w,@"AXFullScreen") boolValue] ||
            ![attribute(w,@"AXIdentifier") isEqual:@"_NS:10"]) return false;
        for (id child in attribute(w,@"AXChildren")) {
            if ([attribute(child,@"AXRole") isEqual:@"AXScrollArea"] &&
                [attribute(child,@"AXIdentifier") isEqual:@"_NS:95"] &&
                CGRectEqualToRect(bounds,frame(child))) return true;
        }
        return false;
    }
    if (kind == ClientKind::Jump) {
        if (![attribute(w,@"AXIdentifier") isEqual:@"_NS:8"] || hasRole(w,@"AXSplitGroup")) return false;
        bool full = [attribute(w,@"AXFullScreen") boolValue];
        for (id child in attribute(w,@"AXChildren")) {
            if (![attribute(child,@"AXRole") isEqual:@"AXScrollArea"] ||
                ![attribute(child,@"AXIdentifier") isEqual:@"_NS:16"]) continue;
            CGRect r = frame(child);
            if (CGRectIsNull(r) || CGRectIsEmpty(r)) continue;
            if (full && CGRectEqualToRect(bounds,r)) return true;
            if (!full && CGRectContainsRect(bounds,r)) return true;
        }
        return false;
    }
    return false;
}
static CGWindowID hit(pid_t pid, CGPoint point, CGRect &bounds) {
    NSArray *windows = CFBridgingRelease(CGWindowListCopyWindowInfo(
        kCGWindowListOptionOnScreenOnly | kCGWindowListExcludeDesktopElements,kCGNullWindowID));
    for (NSDictionary *w in windows) {
        if ([w[(__bridge NSString *)kCGWindowLayer] intValue] != 0 ||
            !CGRectMakeWithDictionaryRepresentation((__bridge CFDictionaryRef)w[(__bridge NSString *)kCGWindowBounds],&bounds) ||
            !CGRectContainsPoint(bounds,point)) continue;
        if ([w[(__bridge NSString *)kCGWindowOwnerPID] intValue] != pid) return 0;
        return [w[(__bridge NSString *)kCGWindowNumber] unsignedIntValue];
    }
    return 0;
}
static AXObserverRef observer;
static unsigned contacts, matched, wheels, vertical, direct, gestures, mouse;
static WheelCounts atTap;
static CFMachPortRef monitor;
static AXError focusResult = kAXErrorFailure;
static void snapshot() {
    [NSUserDefaults.standardUserDefaults setObject:@{
        @"contacts":@(contacts), @"matched":@(matched), @"vertical":@(vertical),
        @"completed":@(completed), @"targetLost":@(lostTarget), @"cursorMoved":@(movedCursor),
        @"interrupted":@(interrupted), @"reverse":@(reverseWheel),
        @"claims":@(claimCount), @"clicks":@(clickCount), @"errors":@(failures), @"consumed":@(wheels), @"wheelAtTap":@(atTap.observed), @"tagAtTap":@(atTap.own),
        @"direct":@(direct), @"gesture":@(gestures), @"mouse":@(mouse),
        @"listening":@(monitor && CGEventTapIsEnabled(monitor)), @"focusResult":@(focusResult)
    } forKey:@"RouteCounts"];
}
static CGEventRef observe(CGEventTapProxy,CGEventType type,CGEventRef event,void *) {
    if (!opened || !event) return event;
    switch (unsigned(type)) {
        case NSEventTypeDirectTouch: ++direct; break;
        case NSEventTypeGesture: ++gestures; break;
        case kCGEventLeftMouseDown: case kCGEventLeftMouseDragged:
            if (CGEventGetIntegerValueField(event,kCGEventSourceUserData) != NSProcessInfo.processInfo.processIdentifier) {
                ++mouse;
                lastTapClicks = 0;
            }
            break;
        case kCGEventScrollWheel:
            if (atTap.record(CGEventGetIntegerValueField(event,kCGEventSourceUserData),
                             NSProcessInfo.processInfo.processIdentifier))
                dispatch_async(dispatch_get_main_queue(), ^{ snapshot(); });
            break;
        default: break;
    }
    return event;
}
static void invalidateStroke() {
    if (claimed) ++interrupted;
    ++generation;
    strokeWindow = 0;
    strokeNeedsClick = false;
    pendingClickTicket = 0;
    lastTapClicks = 0;
    claimed = token = 0;
    gesture.cancel();
}
static void focusChanged(AXObserverRef sender,AXUIElementRef,CFStringRef,void *) {
    if (sender == observer) invalidateStroke();
}
static bool surface(pid_t pid, CGPoint xy, CGRect bounds, ClientKind kind, id manual) {
    id w = focused(pid);
    if (!CGRectEqualToRect(frame(w),bounds) || !sessionWindow(w,kind,manual,bounds)) return false;
    id system = CFBridgingRelease(AXUIElementCreateSystemWide());
    AXUIElementRef element = nullptr;
    if (!system || AXUIElementCopyElementAtPosition((__bridge AXUIElementRef)system,
            xy.x,xy.y,&element) != kAXErrorSuccess) return false;
    id target = CFBridgingRelease(element);
    if (kind == ClientKind::Jump) {
        if (![attribute(target,@"AXWindow") isEqual:w]) return false;
        return [attribute(target,@"AXRole") isEqual:@"AXScrollArea"] &&
               [attribute(target,@"AXIdentifier") isEqual:@"_NS:16"];
    }
    if ([target isEqual:w]) return true;
    if (![attribute(target,@"AXWindow") isEqual:w]) return false;
    if (kind == ClientKind::Microsoft) return [attribute(target,@"AXRole") isEqual:@"AXScrollArea"] &&
        [attribute(target,@"AXIdentifier") isEqual:@"_NS:95"];
    return [attribute(target,@"AXRole") isEqual:@"AXGroup"] ||
           [attribute(target,@"AXRole") isEqual:@"AXScrollArea"];
}
static bool validTarget(CGPoint xy) {
    NSRunningApplication *front = NSWorkspace.sharedWorkspace.frontmostApplication;
    CGRect bounds;
    CGDirectDisplayID display = CGMainDisplayID();
    CGRect panel = CGDisplayBounds(display);
    return opened && session.canPost(targetPID,front.processIdentifier,front.active) &&
        CGDisplayIsBuiltin(display) && CGDisplayRotation(display)==gesture.angle &&
        panel.size.width==gesture.extent.x && panel.size.height==gesture.extent.y &&
        strokeWindow && hit(targetPID,xy,bounds)==strokeWindow && CGRectEqualToRect(bounds,strokeBounds) &&
        !(CGEventSourceFlagsState(kCGEventSourceStateCombinedSessionState) &
          (kCGEventFlagMaskShift|kCGEventFlagMaskControl|kCGEventFlagMaskAlternate|kCGEventFlagMaskCommand)) &&
        !CGEventSourceButtonState(kCGEventSourceStateCombinedSessionState,kCGMouseButtonLeft) &&
        !CGEventSourceButtonState(kCGEventSourceStateCombinedSessionState,kCGMouseButtonRight) &&
        !CGEventSourceButtonState(kCGEventSourceStateCombinedSessionState,kCGMouseButtonCenter) &&
        CGPreflightPostEventAccess();
}
static bool atAnchor() {
    CGEventRef cursor=CGEventCreate(nullptr);
    if (!cursor) return false;
    CGPoint p=CGEventGetLocation(cursor);
    CFRelease(cursor);
    return fabs(p.x-anchor.x)<1 && fabs(p.y-anchor.y)<1;
}
static void consume(void *,io_service_t service,natural_t type,void *) {
    if (type!=kIOMessageServicePropertyChange || !claimed || !provider || !service) return;
    if (activeToken()!=claimed) {
        ++completed;
        claimed=0;
        snapshot();
        return;
    }
    if (!validTarget(anchor)) ++lostTarget;
    else if (!atAnchor()) ++movedCursor;
    else {
        CFStringRef key=reverseWheel ? CFSTR("ErhaiWheelTakeReversed") : CFSTR("ErhaiWheelTake");
        IOReturn rc=IORegistryEntrySetCFProperty(provider,key,(__bridge CFTypeRef)@(claimed));
        if (rc==kIOReturnSuccess) { ++wheels; return; }
        if (rc==kIOReturnNotReady) return;
        ++failures;
    }
    invalidateStroke();
    snapshot();
}
static void claim(unsigned ticket) {
    if (generation!=ticket || claimed || !token || !strokeWindow ||
        gesture.state!=Gesture::Scrolling || gesture.action!=Gesture::Wheel) return;
    anchor=CGPointMake(gesture.origin.x,gesture.origin.y);
    if (NSProcessInfo.processInfo.systemUptime-gesture.start>=gesture.hold ||
        !validTarget(anchor) || activeToken()!=token) return;
    if (CGWarpMouseCursorPosition(anchor)!=kCGErrorSuccess || !atAnchor() || !validTarget(anchor)) return;
    IOReturn rc=IORegistryEntrySetCFProperty(provider,CFSTR("ErhaiWheelClaim"),(__bridge CFTypeRef)@(token));
    if (rc==kIOReturnSuccess) { claimed=token; ++claimCount; }
    else { ++failures; invalidateStroke(); }
    snapshot();
}
static void postClick(unsigned ticket, bool right, CGPoint pt) {
    if (generation != ticket || claimed || !strokeNeedsClick || !strokeWindow) return;
    if (!validTarget(pt)) return;
    CGEventSourceRef src = CGEventSourceCreate(kCGEventSourceStateHIDSystemState);
    if (!src) return;
    double now = NSProcessInfo.processInfo.systemUptime;
    int64_t clicks = 1;
    if (!right) {
        double dx = pt.x - lastTapPoint.x, dy = pt.y - lastTapPoint.y;
        if (lastTapClicks > 0 && lastTapWindow == strokeWindow &&
            now - lastTapTime <= NSEvent.doubleClickInterval &&
            dx*dx + dy*dy <= gesture.radius*gesture.radius)
            clicks = lastTapClicks + 1;
    }
    int64_t tag = NSProcessInfo.processInfo.processIdentifier;
    CGEventRef move = CGEventCreateMouseEvent(src, kCGEventMouseMoved, pt, kCGMouseButtonLeft);
    CGEventRef down = CGEventCreateMouseEvent(src, right ? kCGEventRightMouseDown : kCGEventLeftMouseDown,
                                              pt, right ? kCGMouseButtonRight : kCGMouseButtonLeft);
    CGEventRef up = CGEventCreateMouseEvent(src, right ? kCGEventRightMouseUp : kCGEventLeftMouseUp,
                                            pt, right ? kCGMouseButtonRight : kCGMouseButtonLeft);
    if (move && down && up) {
        CGEventSetIntegerValueField(down, kCGEventSourceUserData, tag);
        CGEventSetIntegerValueField(up, kCGEventSourceUserData, tag);
        CGEventSetIntegerValueField(down, kCGMouseEventClickState, clicks);
        CGEventSetIntegerValueField(up, kCGMouseEventClickState, clicks);
        CGEventPost(kCGHIDEventTap, move);
        CGEventPost(kCGHIDEventTap, down);
        CGEventPost(kCGHIDEventTap, up);
        ++clickCount;
        if (!right) {
            lastTapTime = now;
            lastTapPoint = pt;
            lastTapWindow = strokeWindow;
            lastTapClicks = clicks;
        } else {
            lastTapClicks = 0;
        }
    } else {
        ++failures;
        lastTapClicks = 0;
    }
    if (move) CFRelease(move);
    if (down) CFRelease(down);
    if (up) CFRelease(up);
    CFRelease(src);
    snapshot();
}
static void beginStroke(uint64_t stamp) {
    ++contacts;
    unsigned ticket = ++generation;
    strokeWindow = 0;
    strokeNeedsClick = false;
    pendingClickTicket = 0;
    claimed = 0;
    token = activeToken();
    if (token > stamp) token = 0;
    pid_t pid = targetPID;
    NSString *bundle = [NSRunningApplication runningApplicationWithProcessIdentifier:pid].bundleIdentifier;
    ClientKind kind = clientKind(bundle);
    bool clickClient = bundle && needsMouseClick(bundle.UTF8String);
    // Quick taps can lift and clear kernel ErhaiStroke before userland reads it; clicks do not need ErhaiWheelClaim.
    if (!token && !clickClient) return;
    CGPoint xy = CGPointMake(gesture.origin.x,gesture.origin.y);
    CGRect bounds;
    CGWindowID initial = hit(pid,xy,bounds);
    if (!initial) return;
    id manual = boundWindow;
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED,0), ^{
        if (!surface(pid,xy,bounds,kind,manual)) return;
        dispatch_async(dispatch_get_main_queue(), ^{
            if (!acceptStroke(ticket,generation,opened,pid,targetPID,gesture.action)) return;
            ++matched;
            strokeWindow = initial;
            strokeBounds = bounds;
            strokeNeedsClick = clickClient;
            claim(ticket);
            if (pendingClickTicket == ticket) {
                bool right = pendingClickRight;
                CGPoint pt = pendingClickPoint;
                pendingClickTicket = 0;
                postClick(ticket, right, pt);
            }
        });
    });
}
static void receive(void *,IOReturn result,void *sender,IOHIDReportType type,uint32_t idNumber,uint8_t *data,CFIndex size,uint64_t stamp) {
    if (!opened || !retirement.accepts(screen,sender)) return;
    if (result || type != kIOHIDReportTypeInput || idNumber != kScreenReportId || size != kScreenReportBytes ||
        !data || data[0] != kScreenReportId || !CGPreflightPostEventAccess() ||
        (gesture.state == Gesture::Idle && !updatePanel())) {
        retire(sender,@"滚动待重试",false);
        return;
    }
    auto previous = gesture.state;
    gesture.input(data,unsigned(size),NSProcessInfo.processInfo.systemUptime,targetNeedsClick);
    if (previous == Gesture::Idle && gesture.state == Gesture::Tracking) beginStroke(stamp);
    if (previous == Gesture::Tracking && gesture.state == Gesture::Scrolling) {
        lastTapClicks = 0;
        ++vertical;
        unsigned ticket=generation;
        dispatch_async(dispatch_get_main_queue(), ^{ claim(ticket); });
    }
    if (targetNeedsClick && previous == Gesture::Tracking && gesture.action == Gesture::RightClick) {
        unsigned ticket = generation;
        CGPoint pt = CGPointMake(gesture.origin.x, gesture.origin.y);
        dispatch_async(dispatch_get_main_queue(), ^{
            if (generation != ticket) return;
            if (strokeWindow) postClick(ticket, true, pt);
            else { pendingClickTicket = ticket; pendingClickRight = true; pendingClickPoint = pt; }
        });
    }
    if (targetNeedsClick && previous == Gesture::Tracking && gesture.state == Gesture::Idle && gesture.action == Gesture::Click) {
        unsigned ticket = generation;
        CGPoint pt = CGPointMake(gesture.origin.x, gesture.origin.y);
        dispatch_async(dispatch_get_main_queue(), ^{
            if (generation != ticket) return;
            if (strokeWindow) postClick(ticket, false, pt);
            else { pendingClickTicket = ticket; pendingClickRight = false; pendingClickPoint = pt; }
        });
    }
    if (gesture.action == Gesture::Native || gesture.action == Gesture::Cancel) lastTapClicks = 0;
    if (previous != Gesture::Idle && gesture.state == Gesture::Idle) {
        dispatch_async(dispatch_get_main_queue(), ^{
            snapshot();
            item.button.toolTip = [NSString stringWithFormat:@"触摸 %u · 命中 %u · 滚轮 %u · 点击 %u",contacts,matched,wheels,clickCount];
        });
    }
}
static void removed(void *,IOReturn,void *sender) {
    retire(sender,@"滚动待重试",true);
}
static void closePanel() {
    invalidateStroke();
    if (monitor) {
        CFMachPortInvalidate(monitor);
        CFRelease(monitor);
        monitor = nullptr;
    }
    if (observer) {
        CFRunLoopRemoveSource(CFRunLoopGetMain(),AXObserverGetRunLoopSource(observer),kCFRunLoopCommonModes);
        CFRelease(observer);
        observer = nullptr;
    }
    if (interest) { IOObjectRelease(interest); interest=0; }
    if (provider) { IOObjectRelease(provider); provider=0; }
    if (!screen) return;
    retirement.pending = nullptr;
    if (opened) {
        opened = false;
        gesture.cancel();
        IOHIDDeviceUnscheduleFromRunLoop(screen,CFRunLoopGetMain(),kCFRunLoopCommonModes);
        IOHIDDeviceClose(screen,kIOHIDOptionsTypeNone);
    }
    CFRelease(screen);
    screen = nullptr;
}
static void releasePanel(NSString *status) {
    closePanel();
    item.button.title = status;
    item.button.toolTip = nil;
}
static NSString *start() {
    if (!CGPreflightPostEventAccess()) {
        static dispatch_once_t once;
        dispatch_once(&once, ^{ CGRequestPostEventAccess(); });
        return @"请在系统设置的“隐私与安全性 → 辅助功能”中允许 ErhaiPointer，然后切回远程桌面。";
    }
    auto matching = IOServiceMatching("ErhaiTouchScreenHID");
    if (!matching) return @"无法查询内屏触控设备。";
    auto service = IOServiceGetMatchingService(kIOMainPortDefault,matching);
    if (!service) return @"未找到内屏触控设备。";
    if (IORegistryEntryGetParentEntry(service,kIOServicePlane,&provider)!=KERN_SUCCESS ||
        !IOObjectConformsTo(provider,"ErhaiTouchHID") ||
        IOServiceAddInterestNotification(port,provider,kIOGeneralInterest,consume,nullptr,&interest)!=KERN_SUCCESS) {
        IOObjectRelease(service);
        return @"触摸驱动不可用";
    }
    screen = IOHIDDeviceCreate(kCFAllocatorDefault,service);
    IOObjectRelease(service);
    if (!screen) return @"无法打开触控设备。";
    NSDictionary *identity = @{@"VendorID":@(kScreenVendorId),@"ProductID":@(kScreenProductId),
        @"LocationID":@(kScreenLocationId),@"Transport":@"SPI",@"Built-In":@YES,
        @"Product":@"NT36536 Touch Screen",@"PrimaryUsagePage":@(kPageDigitizer),@"PrimaryUsage":@(kUsageTouchScreen)};
    for (NSString *key in identity)
        if (![identity[key] isEqual:(__bridge id)IOHIDDeviceGetProperty(screen,(__bridge CFStringRef)key)])
            return @"触控设备身份不匹配。";
    NSPressGestureRecognizer *press = [NSPressGestureRecognizer new];
    CGEventRef unit = CGEventCreateScrollWheelEvent(nullptr,kCGScrollEventUnitLine,1,1);
    if (!unit) return @"无法创建滚轮事件。";
    double points = CGEventGetIntegerValueField(unit,kCGScrollWheelEventPointDeltaAxis1);
    CFRelease(unit);
    if (points <= 0) return @"无法读取滚轮步长。";
    gesture = Gesture{Gesture::Idle,press.minimumPressDuration,press.allowableMovement,points};
    if (!updatePanel()) return @"请确认内屏是主显示器，且屏幕方向有效。";
    if (IOHIDDeviceOpen(screen,kIOHIDOptionsTypeNone) != kIOReturnSuccess)
        return @"无法读取触屏，请检查输入监控权限或设备占用。";
    opened = true;
    monitor = CGEventTapCreateForPid(targetPID,kCGTailAppendEventTap,kCGEventTapOptionListenOnly,
        NSEventMaskDirectTouch | NSEventMaskGesture | NSEventMaskScrollWheel |
        NSEventMaskLeftMouseDown | NSEventMaskLeftMouseDragged,observe,nullptr);
    if (monitor) {
        auto source = CFMachPortCreateRunLoopSource(nullptr,monitor,0);
        if (source) {
            CFRunLoopAddSource(CFRunLoopGetMain(),source,kCFRunLoopCommonModes);
            CFRelease(source);
        } else {
            CFMachPortInvalidate(monitor);
            CFRelease(monitor);
            monitor = nullptr;
        }
    }
    focusResult = AXObserverCreate(targetPID,focusChanged,&observer);
    if (focusResult == kAXErrorSuccess) {
        AXUIElementRef app = AXUIElementCreateApplication(targetPID);
        if (app) {
            focusResult = AXObserverAddNotification(observer,app,kAXFocusedWindowChangedNotification,nullptr);
            CFRelease(app);
        }
        CFRunLoopAddSource(CFRunLoopGetMain(),AXObserverGetRunLoopSource(observer),kCFRunLoopCommonModes);
    }
    snapshot();
    IOHIDDeviceRegisterRemovalCallback(screen,removed,nullptr);
    IOHIDDeviceRegisterInputReportWithTimeStampCallback(screen,report,sizeof report,receive,nullptr);
    IOHIDDeviceScheduleWithRunLoop(screen,CFRunLoopGetMain(),kCFRunLoopCommonModes);
    return nil;
}
static void appeared(void *context,io_iterator_t iterator) {
    while (io_service_t service = IOIteratorNext(iterator)) IOObjectRelease(service);
    if (context) [(__bridge ErhaiPointer *)context syncFocus:nil];
}
@implementation ErhaiPointer
- (void)applicationDidChangeScreenParameters:(NSNotification *)note {
    if (!item.menu || retirement.pending) return;
    if (opened && !updatePanel()) releasePanel(@"滚动待重试");
    else if (!screen) [self syncFocus:note];
}
- (void)stopCapture {
    [NSWorkspace.sharedWorkspace.notificationCenter removeObserver:self];
    if (matches) { IOObjectRelease(matches); matches = IO_OBJECT_NULL; }
    if (port) { IONotificationPortDestroy(port); port = nullptr; }
    closePanel();
}
- (void)applicationWillTerminate:(NSNotification *)note { [self stopCapture]; }
- (void)forget:(id)sender {
    [NSUserDefaults.standardUserDefaults setBool:NO forKey:@"RememberRemoteClients"];
    [self unbindRemote:nil];
    [self stopCapture];
    [self disabledMenu];
}
- (void)confirm:(id)sender {
    [NSApp activate];
    NSAlert *ask = [NSAlert new];
    ask.messageText = @"为远程桌面开启触摸滚动？";
    ask.informativeText = @"仅在 Windows App、Jump Desktop、ToDesk 或向日葵位于前台时将内屏单指纵向滑动转为滚轮（Jump Desktop 同步将单指轻点与长按转为鼠标左/右键），多指手势由系统处理。";
    [ask addButtonWithTitle:@"开启并记住"];
    [ask addButtonWithTitle:@"取消"];
    BOOL enabled = ask.runModal == NSAlertFirstButtonReturn;
    [NSUserDefaults.standardUserDefaults setBool:enabled forKey:@"RememberRemoteClients"];
    if (enabled) [self enable];
}
- (void)applicationDidFinishLaunching:(NSNotification *)note {
    item = [NSStatusBar.systemStatusBar statusItemWithLength:NSVariableStatusItemLength];
    [self disabledMenu];
    NSNumber *choice = [NSUserDefaults.standardUserDefaults objectForKey:@"RememberRemoteClients"];
    if (!choice) [self confirm:nil];
    else if (choice.boolValue) [self enable];
}
- (void)disabledMenu {
    item.button.title = @"滚动停用";
    item.button.toolTip = nil;
    item.menu = [NSMenu new];
    [item.menu addItemWithTitle:@"开启触摸滚动…" action:@selector(confirm:) keyEquivalent:@""].target = self;
}
- (void)toggleDirection:(NSMenuItem *)sender {
    invalidateStroke();
    reverseWheel=!reverseWheel;
    sender.state=reverseWheel ? NSControlStateValueOn : NSControlStateValueOff;
    [NSUserDefaults.standardUserDefaults setBool:!reverseWheel forKey:@"OriginalWheelDirection"];
}
- (void)enable {
    session = {};
    port = IONotificationPortCreate(kIOMainPortDefault);
    if (port) {
        IONotificationPortSetDispatchQueue(port,dispatch_get_main_queue());
        if (IOServiceAddMatchingNotification(port,kIOFirstMatchNotification,
                IOServiceMatching("ErhaiTouchScreenHID"),appeared,(__bridge void *)self,&matches) == KERN_SUCCESS)
            appeared(nullptr,matches);
    }
    [item.menu removeAllItems];
    reverseWheel=![NSUserDefaults.standardUserDefaults boolForKey:@"OriginalWheelDirection"];
    NSMenuItem *direction=[item.menu addItemWithTitle:@"反转滚动方向" action:@selector(toggleDirection:) keyEquivalent:@""];
    direction.target=self;
    direction.state=reverseWheel ? NSControlStateValueOn : NSControlStateValueOff;
    [item.menu addItemWithTitle:@"绑定当前远程窗口" action:@selector(bindRemote:) keyEquivalent:@""].target = self;
    [item.menu addItemWithTitle:@"解除窗口绑定" action:@selector(unbindRemote:) keyEquivalent:@""].target = self;
    [item.menu addItemWithTitle:@"恢复或重试" action:@selector(resume:) keyEquivalent:@""].target = self;
    [item.menu addItemWithTitle:@"停用触摸滚动" action:@selector(forget:) keyEquivalent:@""].target = self;
    NSDictionary *current = CFBridgingRelease(CGSessionCopyCurrentDictionary());
    session.inactive = ![current[(__bridge NSString *)kCGSessionOnConsoleKey] boolValue];
    session.displayAsleep = CGDisplayIsAsleep(CGMainDisplayID());
    for (NSString *name in @[NSWorkspaceWillSleepNotification,NSWorkspaceDidWakeNotification,
                             NSWorkspaceScreensDidSleepNotification,NSWorkspaceScreensDidWakeNotification,
                             NSWorkspaceSessionDidResignActiveNotification,NSWorkspaceSessionDidBecomeActiveNotification,
                             NSWorkspaceActiveSpaceDidChangeNotification,NSWorkspaceDidActivateApplicationNotification,
                             NSWorkspaceDidDeactivateApplicationNotification,NSWorkspaceDidTerminateApplicationNotification])
        [NSWorkspace.sharedWorkspace.notificationCenter addObserver:self selector:@selector(syncFocus:) name:name object:nil];
    [self syncFocus:nil];
}
- (void)unbindRemote:(id)sender {
    invalidateStroke();
    boundWindow = nil;
    if (opened) item.button.title = @"触摸滚动";
}
- (void)bindRemote:(id)sender {
    [self unbindRemote:nil];
    NSRunningApplication *front = NSWorkspace.sharedWorkspace.frontmostApplication;
    if (!opened || !session.canPost(targetPID,front.processIdentifier,front.active)) return;
    id w = focused(targetPID);
    ClientKind kind = clientKind(front.bundleIdentifier);
    if ([attribute(w,@"AXSubrole") isEqual:@"AXStandardWindow"] &&
        (kind != ClientKind::Microsoft || [attribute(w,@"AXIdentifier") isEqual:@"_NS:10"]) &&
        (kind != ClientKind::Jump || ([attribute(w,@"AXIdentifier") isEqual:@"_NS:8"] && !hasRole(w,@"AXSplitGroup"))))
        boundWindow = w;
    item.button.title = boundWindow ? @"已绑定" : @"未绑定";
}
- (void)resume:(id)sender {
    [self syncFocus:nil];
}
- (void)syncFocus:(NSNotification *)note {
    if (![NSUserDefaults.standardUserDefaults boolForKey:@"RememberRemoteClients"]) return;
    NSString *name = note.name;
    if ([name isEqual:NSWorkspaceWillSleepNotification]) session.systemAsleep = true;
    if ([name isEqual:NSWorkspaceDidWakeNotification]) session.systemAsleep = false;
    if ([name isEqual:NSWorkspaceScreensDidSleepNotification]) session.displayAsleep = true;
    if ([name isEqual:NSWorkspaceScreensDidWakeNotification]) session.displayAsleep = false;
    if ([name isEqual:NSWorkspaceSessionDidResignActiveNotification]) session.inactive = true;
    if ([name isEqual:NSWorkspaceSessionDidBecomeActiveNotification]) session.inactive = false;
    if ([name isEqual:NSWorkspaceDidDeactivateApplicationNotification] ||
        [name isEqual:NSWorkspaceDidTerminateApplicationNotification]) {
        NSRunningApplication *app = note.userInfo[NSWorkspaceApplicationKey];
        if (!app || app.processIdentifier != targetPID) return;
        invalidateStroke();
    }
    NSRunningApplication *front = NSWorkspace.sharedWorkspace.frontmostApplication;
    const char *bundle = front.bundleIdentifier.UTF8String;
    BOOL remote = bundle && front.active && !front.terminated && remoteClient(bundle);
    if (!session.wantsPanel(remote)) {
        releasePanel(@"滚动待命");
        return;
    }
    if (retirement.pending || targetPID != front.processIdentifier)
        releasePanel(@"滚动待命");
    if (screen) {
        if ([name isEqual:NSWorkspaceActiveSpaceDidChangeNotification]) invalidateStroke();
        return;
    }
    targetPID = front.processIdentifier;
    targetNeedsClick = needsMouseClick(bundle);
    NSString *error = start();
    if (error) {
        releasePanel(@"滚动待重试");
        item.button.toolTip = error;
        return;
    }
    item.button.title = @"触摸滚动";
    item.button.toolTip = nil;
}
@end
int main(int argc, char **argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--check") @autoreleasepool {
        NSRunningApplication *front = NSWorkspace.sharedWorkspace.frontmostApplication;
        if (!front.bundleIdentifier || !remoteClient(front.bundleIdentifier.UTF8String)) return 1;
        pid_t pid = front.processIdentifier;
        id w = focused(pid);
        CGRect r = frame(w);
        ClientKind kind = clientKind(front.bundleIdentifier);
        if (!sessionWindow(w,kind,nil,r)) return 2;
        CGPoint xy = CGPointMake(CGRectGetMidX(r),CGRectGetMidY(r));
        CGWindowID number = hit(pid,xy,r);
        if (!number) return 3;

        if (!surface(pid,xy,r,kind,nil)) return 6;
        fprintf(stderr,"verified session window=%u\n",number);
        return 0;
    }
    if (argc!=1) return 64;
    @autoreleasepool {
        ErhaiPointer *delegate = [ErhaiPointer new];
        [NSApplication sharedApplication];
        NSApp.delegate = delegate;
        [NSApp run];
        [delegate self];
    }
    return 0;
}
