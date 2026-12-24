// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

static constexpr uint32_t USBC_PAN_OWNER = 0x800cu;
// Budget one ErhaiPower inbox batch. This is a memory bound, not a
// firmware limit. Queue each indication, including repeated port zero
// during PAN_EN (Linux pmic_glink_altmode.c:364,471-489).
static constexpr unsigned kPowerInboxSlots = 32;
struct UsbcPanState {
    bool enable, in_flight;
    uint8_t ports[kPowerInboxSlots];
    unsigned head, count, dropped;
};
enum { UsbcPanIgnored, UsbcPanNotified };
static inline uint32_t usbc_pan_read(const uint8_t *b) {
    return uint32_t(b[0]) | uint32_t(b[1]) << 8 | uint32_t(b[2]) << 16 | uint32_t(b[3]) << 24;
}
static inline int usbc_pan_receive(UsbcPanState *s, const uint8_t *b, unsigned size) {
    if (size < 12 || usbc_pan_read(b) != USBC_PAN_OWNER) return UsbcPanIgnored;
    const uint32_t type = usbc_pan_read(b + 4), op = usbc_pan_read(b + 8);
    if (type == 2 && (op & 0xffu) == 0x16u && size >= 16) {
        if (s->count == kPowerInboxSlots) ++s->dropped;
        else s->ports[(s->head + s->count++) % kPowerInboxSlots] = b[12];
        return UsbcPanNotified;
    }
    if (type == 1 && op == 0x15u) s->in_flight = 0;
    return UsbcPanIgnored;
}
// Only the worker mutates this queue. A failed GLINK send has not
// consumed the command. Replies are untagged, so serialize all sends.
template<class Send>
static inline void usbc_pan_send(UsbcPanState *s, Send send) {
    if (s->in_flight || (!s->count && !s->enable)) return;
    const uint32_t words[] = {USBC_PAN_OWNER, 1u, 0x15u, s->count ? 0x11u : 0x10u,
                              s->count ? uint32_t(s->ports[s->head]) : 0u, 0u};
    uint8_t bytes[sizeof words];
    for (unsigned i = 0; i < sizeof words / sizeof words[0]; ++i)
        for (unsigned j = 0; j < 4; ++j) bytes[4*i+j] = uint8_t(words[i] >> (8*j));
    if (send(bytes, sizeof bytes)) return;
    if (s->count) {
        s->head = (s->head + 1) % kPowerInboxSlots;
        --s->count;
    } else s->enable = false;
    s->in_flight = true;
}
