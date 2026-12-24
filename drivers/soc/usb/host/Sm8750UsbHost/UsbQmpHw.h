// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace sm8750usbhost {
// ------------------------------------------------------------------------------------ QMP USB3/DP combo PHY (DT, LNX v8 layout)
// phy@88e8000 (qcom,sm8750-qmp-usb3-dp-phy), 16 KiB, power domain USB3_PHY_GDSC (GCC 0x50018), clocks aux 0x39064, com_aux 0x39068,
// usb3_pipe 0x3906c, ref = TCSR USB3 clkref. Linux's sm8750 configuration uses the v8 offsets: DP_COM at +0 (the Type-C mux
// registers), USB3 serdes +0x1000, PCS +0x1e00, PCS_USB +0x2100, DP PHY +0x3c00. No reset values are in the sources.
constexpr uint32_t kUsbPhyBcr = 0x50000, kComboBcr = 0x50008; // GCC offsets
constexpr uint64_t kQmp = 0x088e8000;
constexpr uint32_t kQmpBytes = 0x4000;
constexpr uint32_t kDpComPhyMode = 0x00, kDpComSwReset = 0x04, kDpComPowerDown = 0x08, kDpComSwi = 0x0c, kDpComTypec = 0x10,
                   kDpComTypecPwrdn = 0x14, kDpComResetOvrd = 0x1c;
constexpr uint32_t kPhyModeUsb3 = 1u << 0, kPhyModeDp = 1u << 1;            // 1 USB3 only, 2 DP only (4 lanes), 3 USB3 + DP 2 lanes
constexpr uint32_t kTypecPortSelectVal = 1u << 0, kTypecPortSelectMux = 1u << 1, kTypecInvertCc = 1u << 2;   // VAL 1 = reverse
constexpr uint32_t kPcs = 0x1e00, kPcsSwReset = 0x00, kPcsStatus1 = 0x14, kPcsPowerDown = 0x40, kPcsStart = 0x44;
constexpr uint32_t kPcsPhyStatus = 1u << 6;                                 // PCS_STATUS1 bit 6: the PHY is not (yet) ready
constexpr uint32_t kDpPhy = 0x3c00, kDpPhyPdCtl = 0x18, kDpPhyMode = 0x1c;   // DP_PHY_MODE 0x5c normal, 0x4c reverse (LNX)
} // namespace sm8750usbhost
