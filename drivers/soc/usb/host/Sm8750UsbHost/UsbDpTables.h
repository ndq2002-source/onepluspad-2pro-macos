// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro, db63836ae7da5cd70731462f93905010d8fcd364
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include <stdint.h>
namespace sm8750usbhost {
// The SM8750 USB3 word lists (the Linux sm8750_usb3_* tables read as a specification: the same offset/value list in our own type,
// with each register named once). A QmpReg's lane: 0 both lane banks (single-block tables), 1 the first (tx 0x1400 / rx 0x1600),
// 2 the second (tx 0x1800 / rx 0x1a00). The tx lane tables differ only in PI_QEC_CTRL (0x21 lane 1, 0x05 lane 2).
struct QmpReg {
  uint32_t offset, value;
  uint8_t lane;
};
constexpr QmpReg kQmpUsb3Serdes[] = {
  {0x000, 0xc0, 0}, {0x004, 0x01, 0},   // SSC_STEP_SIZE 1/2 MODE1
  {0x010, 0x02, 0}, {0x014, 0x16, 0}, {0x018, 0x36, 0},   // CP_CTRL / PLL_RCTRL / PLL_CCTRL MODE1
  {0x01c, 0x04, 0},                       // CORECLK_DIV_MODE1
  {0x020, 0x16, 0}, {0x024, 0x41, 0},   // LOCK_CMP 1/2 MODE1
  {0x028, 0x41, 0}, {0x02c, 0x00, 0},   // DEC_START MODE1 / MSB
  {0x030, 0x55, 0}, {0x034, 0x75, 0}, {0x038, 0x01, 0},   // DIV_FRAC_START 1-3 MODE1
  {0x03c, 0x01, 0},                       // HSCLK_SEL_1 (mode 1)
  {0x048, 0x25, 0}, {0x04c, 0x02, 0},   // VCO_TUNE 1/2 MODE1
  {0x050, 0x5c, 0}, {0x054, 0x0f, 0},   // BIN_VCOCAL_CMP_CODE 1/2 MODE1
  {0x058, 0x5c, 0}, {0x05c, 0x0f, 0},   // BIN_VCOCAL_CMP_CODE 1/2 MODE0
  {0x060, 0xc0, 0}, {0x064, 0x01, 0},   // SSC_STEP_SIZE 1/2 MODE0
  {0x070, 0x02, 0}, {0x074, 0x16, 0}, {0x078, 0x36, 0},   // CP_CTRL / PLL_RCTRL / PLL_CCTRL MODE0
  {0x080, 0x08, 0}, {0x084, 0x1a, 0},   // LOCK_CMP 1/2 MODE0
  {0x088, 0x41, 0}, {0x08c, 0x00, 0},   // DEC_START MODE0 / MSB
  {0x090, 0x55, 0}, {0x094, 0x75, 0}, {0x098, 0x01, 0},   // DIV_FRAC_START 1-3 MODE0
  {0x0a8, 0x25, 0}, {0x0ac, 0x02, 0},   // VCO_TUNE 1/2 MODE0
  {0x0bc, 0x0a, 0},                       // BG_TIMER
  {0x0c0, 0x01, 0},                       // SSC_EN_CENTER
  {0x0cc, 0x62, 0}, {0x0d0, 0x02, 0},   // SSC_PER 1/2
  {0x0e8, 0x0c, 0},                       // SYSCLK_BUF_ENABLE
  {0x110, 0x1a, 0},                       // SYSCLK_EN_SEL
  {0x124, 0x14, 0},                       // LOCK_CMP_CFG
  {0x140, 0x04, 0},                       // VCO_TUNE_MAP
  {0x170, 0x20, 0},                       // CORE_CLK_EN
  {0x174, 0x16, 0},                       // CMN_CONFIG_1
  {0x1a4, 0xb6, 0}, {0x1a8, 0x4a, 0}, {0x1ac, 0x36, 0},   // AUTO_GAIN_ADJ_CTRL 1-3
  {0x1b4, 0x0c, 0},                       // ADDITIONAL_MISC
};
constexpr QmpReg kQmpUsb3Tx[] = {
  {0x034, 0x00, 0}, {0x038, 0x00, 0},   // RES_CODE_LANE_TX / RX
  {0x03c, 0x1f, 0}, {0x040, 0x09, 0},   // RES_CODE_LANE_OFFSET_TX / RX
  {0x084, 0xf5, 0}, {0x08c, 0x11, 0}, {0x090, 0x31, 0}, {0x094, 0x5f, 0},   // LANE_MODE 1/3/4/5
  {0x0a4, 0x12, 0},                       // RCV_DETECT_LVL_2
  {0x0e4, 0x21, 1}, {0x0e4, 0x05, 2},   // PI_QEC_CTRL, per lane
};
constexpr QmpReg kQmpUsb3Rx[] = {
  {0x008, 0x0a, 0}, {0x014, 0x06, 0},   // UCDR_FO_GAIN / SO_GAIN
  {0x030, 0x2f, 0}, {0x034, 0x7f, 0},   // UCDR_FASTLOCK_FO_GAIN / SO_SATURATION_AND_ENABLE
  {0x03c, 0xff, 0}, {0x040, 0x0f, 0},   // UCDR_FASTLOCK_COUNT LOW/HIGH
  {0x044, 0x99, 0},                       // UCDR_PI_CONTROLS
  {0x04c, 0x08, 0}, {0x050, 0x08, 0},   // UCDR_SB2_THRESH 1/2
  {0x054, 0x00, 0}, {0x058, 0x0a, 0},   // UCDR_SB2_GAIN 1/2
  {0x060, 0x20, 0},                       // AUX_DATA_TCOARSE_TFINE
  {0x0d4, 0x54, 0}, {0x0d8, 0x0f, 0},   // VGA_CAL_CNTRL 1/2
  {0x0dc, 0x13, 0},                       // GM_CAL
  {0x0ec, 0x0e, 0}, {0x0f0, 0x4a, 0}, {0x0f4, 0x0a, 0},   // RX_EQU_ADAPTOR_CNTRL 2-4
  {0x0f8, 0x07, 0}, {0x0fc, 0x00, 0},   // RX_IDAC_TSETTLE LOW/HIGH
  {0x110, 0x27, 0},                       // RX_EQ_OFFSET_ADAPTOR_CNTRL1
  {0x118, 0x0c, 0}, {0x11c, 0x04, 0}, {0x124, 0x0e, 0},   // SIGDET_ENABLES / CNTRL / DEGLITCH_CNTRL
  {0x15c, 0x3f, 0}, {0x160, 0xbf, 0}, {0x164, 0xff, 0}, {0x168, 0xdf, 0}, {0x16c, 0xed, 0},   // RX_MODE_00 bank
  {0x170, 0x19, 0}, {0x174, 0x09, 0}, {0x178, 0x91, 0}, {0x17c, 0xb7, 0}, {0x180, 0xaa, 0},   // RX_MODE_01 bank
  {0x1a0, 0x04, 0},                       // DFE_EN_TIMER
  {0x1a4, 0x38, 0},                       // DFE_CTLE_POST_CAL_OFFSET
  {0x1a8, 0x0c, 0},                       // DCC_CTRL1
  {0x1b0, 0x10, 0},                       // VTH_CODE
  {0x1e4, 0x14, 0},                       // SIGDET_CAL_CTRL1
  {0x1f8, 0x08, 0},                       // SIGDET_CAL_TRIM
};
constexpr QmpReg kQmpUsb3Pcs[] = {
  {0x0c4, 0xc4, 0}, {0x0c8, 0x89, 0}, {0x0cc, 0x20, 0}, {0x0d8, 0x13, 0},   // LOCK_DETECT_CONFIG 1/2/3/6
  {0x0dc, 0x21, 0},                       // REFGEN_REQ_CONFIG1
  {0x188, 0x55, 0},                       // RX_SIGDET_LVL
  {0x190, 0xe7, 0}, {0x194, 0x03, 0},   // RCVR_DTCT_DLY_P1U2 L/H
  {0x1b0, 0x0a, 0},                       // CDR_RESET_TIME
  {0x1c0, 0x88, 0}, {0x1c4, 0x13, 0},   // ALIGN_DETECT_CONFIG 1/2
  {0x1d0, 0x0c, 0},                       // PCS_TX_RX_CONFIG
  {0x1dc, 0x4b, 0}, {0x1ec, 0x10, 0},   // EQ_CONFIG 1/5
};
constexpr QmpReg kQmpUsb3PcsUsb[] = {
  {0x018, 0xf8, 0},                       // LFPS_DET_HIGH_COUNT_VAL
  {0x03c, 0x07, 0},                       // RXEQTRAINING_DFE_TIME_S2
  {0x040, 0x40, 0}, {0x044, 0x00, 0},   // RCVR_DTCT_DLY_U3 L/H
};
}
