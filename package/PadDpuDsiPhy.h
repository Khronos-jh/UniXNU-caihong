// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8650 (pineapple) 4nm DSI PHY v5.2, shared DSI_PLL0, and DSI_CTRL v2.8
// bring-up & teardown. Follows Linux dsi_phy_7nm.c (dsi_phy_4nm_8650_cfgs) and
// snapshots/restores live UEFI state with calibrated OPD2404 silicon defaults
// (from out/v393-verify/dpu-dump.txt) for cold boot independent of UEFI GOP.
#pragma once
#include <stdint.h>

namespace pad_dpu::dsi {

// PHY MMIO bases: PHY0 = 0x0ae95000, PHY1 = 0x0ae97000 (CMN +0x0, LN +0x200, PLL +0x500).
// CTRL MMIO bases: DSI0 = 0x0ae94000, DSI1 = 0x0ae96000.
constexpr uint32_t kCmnClkCfg0      = 0x010u;
constexpr uint32_t kCmnClkCfg1      = 0x014u;
constexpr uint32_t kCmnGlblCtrl     = 0x018u;
constexpr uint32_t kCmnRbufCtrl     = 0x01cu;
constexpr uint32_t kCmnVregCtrl0    = 0x020u;
constexpr uint32_t kCmnCtrl0        = 0x024u;
constexpr uint32_t kCmnCtrl2        = 0x02cu;
constexpr uint32_t kCmnCtrl3        = 0x030u;
constexpr uint32_t kCmnLaneCfg0     = 0x034u;
constexpr uint32_t kCmnLaneCfg1     = 0x038u;
constexpr uint32_t kCmnPllCntrl     = 0x03cu;
constexpr uint32_t kCmnLaneCtrl0    = 0x0a0u;
constexpr uint32_t kCmnTiming0      = 0x0b4u;
constexpr uint32_t kCmnHstxStr0     = 0x0ecu;
constexpr uint32_t kCmnRescodeTop   = 0x0f4u;
constexpr uint32_t kCmnRescodeBot   = 0x0f8u;
constexpr uint32_t kCmnLptxStr      = 0x100u;
constexpr uint32_t kCmnPemph0       = 0x104u;
constexpr uint32_t kCmnStrSwiCal    = 0x10cu;
constexpr uint32_t kCmnVregCtrl1    = 0x110u;
constexpr uint32_t kCmnCtrl4        = 0x114u;
constexpr uint32_t kCmnSpare4       = 0x128u;
constexpr uint32_t kCmnPhyStatus    = 0x140u;
constexpr uint32_t kCmnSpare10      = 0x1acu;

constexpr uint32_t kLnBase          = 0x200u;
constexpr uint32_t kLnStride        = 0x080u;
constexpr uint32_t kPllBase         = 0x500u;

struct RegPair { uint16_t off; uint32_t val; };

// Live OPD2404 v393 silicon defaults for DSI_CTRL0/1 (1500x2120x2 DSC 1.2 @ 120 Hz).
static constexpr RegPair kDefaultCtrlRegs[] = {
    {0x010u, 0x02009130u}, // DSI_VIDEO_MODE_CTRL (widebus BIT25, non-burst sync event)
    {0x014u, 0x31211101u}, // DSI_VIDEO_MODE_SYNC_DATATYPE
    {0x018u, 0x3e2e1e0eu}, // DSI_VIDEO_MODE_PIXEL_DATATYPE
    {0x01cu, 0x00001900u}, // DSI_VIDEO_MODE_BLANKING_DATATYPE
    {0x020u, 0x00000000u}, // DSI_VIDEO_MODE_DATA_CTRL
    {0x024u, 0x026c0078u}, // DSI_VIDEO_MODE_ACTIVE_H (120..620)
    {0x028u, 0x091a00d2u}, // DSI_VIDEO_MODE_ACTIVE_V (210..2330)
    {0x02cu, 0x093302e1u}, // DSI_VIDEO_MODE_TOTAL (738-1, 2356-1)
    {0x030u, 0x00140000u}, // DSI_VIDEO_MODE_HSYNC (hpw=20)
    {0x034u, 0x00000000u}, // DSI_VIDEO_MODE_VSYNC
    {0x038u, 0x00020000u}, // DSI_VIDEO_MODE_VSYNC_VPOS (vpw=2)
    {0x03cu, 0x14000000u}, // DSI_COMMAND_MODE_DMA_CTRL
    {0x040u, 0x06100008u}, // DSI_COMMAND_MODE_MDP_CTRL
    {0x044u, 0x00013c2cu}, // DSI_COMMAND_MODE_MDP_DCS_CMD_CTRL
    {0x054u, 0x00000900u}, // DSI_DMA_NULL_PACKET_DATA
    {0x07cu, 0x22211211u}, // DSI_RDBK_DATATYPE0
    {0x080u, 0x001c1a02u}, // DSI_RDBK_DATATYPE1
    {0x084u, 0x80000004u}, // DSI_TRIG_CTRL
    {0x0acu, 0x01000000u}, // DSI_LANE_CTRL (HS clock keep-alive)
    {0x0b0u, 0x00000000u}, // DSI_LANE_SWAP_CTRL
    {0x0b8u, 0xffffffffu}, // DSI_LP_TIMER_CTRL
    {0x0bcu, 0x0004ea60u}, // DSI_HS_TIMER_CTRL
    {0x0c4u, 0x00000000u}, // DSI_CLKOUT_TIMING_CTRL
    {0x0c8u, 0x010f0f08u}, // DSI_EOT_PACKET
    {0x0ccu, 0x00000001u}, // DSI_EOT_PACKET_CTRL
    {0x10cu, 0x7ffffbffu}, // DSI_ERR_INT_MASK0
    {0x11cu, 0x0000023fu}, // DSI_CLK_CTRL
    {0x1b8u, 0x00110006u}, // DSI_COMMAND_MODE_MDP_CTRL2
    {0x1ccu, 0x00000007u}, // DSI_VBIF_CTRL
    {0x1e8u, 0x00000000u}, // DSI_TIMING_DB_MODE
    // Live v394 OPD2404 DSC video compression (1 packet x 1500B = 0x05dc); overwritten by live capture.
    {0x2a0u, 0x05dc0b01u}, // DSI_VIDEO_COMPRESSION_MODE_CTRL
    {0x2a4u, 0x00000000u}, // DSI_VIDEO_COMPRESSION_MODE_CTRL2
    {0x2a8u, 0x39003900u}, // DSI_COMMAND_COMPRESSION_MODE_CTRL
    {0x2b8u, 0x3e2e0600u}, // DSI_COMMAND_COMPRESSION_MODE_CTRL2
    {0x2d8u, 0x00000000u}, // DSI_CPHY_MODE_CTRL
    {0x310u, 0x00008421u}, // DSI_LOGICAL_LANE_SWAP_CTRL
    {0x330u, 0x33531000u}, // DSI_SPLIT_LINK
};

struct Snapshot {
    bool captured;
    uint32_t clkCfg0[2];
    uint32_t clkCfg1[2];
    uint32_t vreg0, vreg1, resTop, resBot, hstxStr, lptxStr;
    uint32_t timing[14];
    uint32_t lnCfg2[5], lnTxDctrl[5];
    uint32_t decDiv, fracLo, fracMid, fracHi;
    uint32_t analog5_1, vcoCfg1, clkInv1, cmode1, perfOpt;
    uint32_t ctrlVals[2][sizeof(kDefaultCtrlRegs) / sizeof(kDefaultCtrlRegs[0])];
    uint32_t ctrlReg[2];
};

inline void initDefault(Snapshot &s) {
    s = {};
    s.clkCfg0[0] = 0x31u; s.clkCfg0[1] = 0x31u;
    s.clkCfg1[0] = 0x31u; s.clkCfg1[1] = 0x34u;
    s.vreg0 = 0x44u; s.vreg1 = 0x19u;
    s.resTop = 0x3du; s.resBot = 0x38u;
    s.hstxStr = 0x88u; s.lptxStr = 0x55u;
    // Live v393 OPD2404 D-PHY timings (0x0b4..0x0e8) for 1,251.86 Mbps/lane.
    static constexpr uint32_t kT[14] = {
        0x00u, 0x29u, 0x0au, 0x0bu, 0x1bu, 0x25u, 0x0bu,
        0x0bu, 0x0au, 0x02u, 0x04u, 0x00u, 0x21u, 0x10u,
    };
    for (unsigned i = 0; i < 14u; ++i) s.timing[i] = kT[i];
    static constexpr uint32_t kC2[5] = {0x0au, 0x0au, 0x0au, 0x0au, 0x8au};
    static constexpr uint32_t kTd[5] = {0x40u, 0x40u, 0x40u, 0x46u, 0x41u};
    for (unsigned i = 0; i < 5u; ++i) { s.lnCfg2[i] = kC2[i]; s.lnTxDctrl[i] = kTd[i]; }
    // Live v393 shared DSI_PLL0 VCO dividers (1,251.86 MHz).
    s.decDiv = 0x20u; s.fracLo = 0x03u; s.fracMid = 0x67u; s.fracHi = 0x02u;
    s.analog5_1 = 0x01u; s.vcoCfg1 = 0x08u; s.clkInv1 = 0x20u; s.cmode1 = 0x10u; s.perfOpt = 0x22u;
    constexpr unsigned n = sizeof(kDefaultCtrlRegs) / sizeof(kDefaultCtrlRegs[0]);
    for (unsigned i = 0; i < n; ++i) {
        s.ctrlVals[0][i] = kDefaultCtrlRegs[i].val;
        s.ctrlVals[1][i] = kDefaultCtrlRegs[i].val;
    }
    s.ctrlReg[0] = 0x000001f7u;
    s.ctrlReg[1] = 0x000001f7u;
}

template <class RdDsi, class RdPhy>
inline void capture(Snapshot &s, RdDsi rdDsi, RdPhy rdPhy) {
    initDefault(s);
    if ((rdPhy(0u, kCmnPllCntrl) & 1u) == 0u || (rdDsi(0u, 0x004u) & 1u) == 0u) return;
    for (unsigned i = 0; i < 2u; ++i) {
        s.clkCfg0[i] = rdPhy(i, kCmnClkCfg0);
        s.clkCfg1[i] = rdPhy(i, kCmnClkCfg1);
        s.ctrlReg[i] = rdDsi(i, 0x004u);
    }
    s.vreg0 = rdPhy(0u, kCmnVregCtrl0);
    s.vreg1 = rdPhy(0u, kCmnVregCtrl1);
    s.resTop = rdPhy(0u, kCmnRescodeTop);
    s.resBot = rdPhy(0u, kCmnRescodeBot);
    s.hstxStr = rdPhy(0u, kCmnHstxStr0);
    s.lptxStr = rdPhy(0u, kCmnLptxStr);
    for (unsigned i = 0; i < 14u; ++i) s.timing[i] = rdPhy(0u, kCmnTiming0 + i * 4u);
    for (unsigned i = 0; i < 5u; ++i) {
        s.lnCfg2[i] = rdPhy(0u, kLnBase + i * kLnStride + 0x08u);
        s.lnTxDctrl[i] = rdPhy(0u, kLnBase + i * kLnStride + 0x18u);
    }
    s.decDiv = rdPhy(0u, kPllBase + 0x0e0u);
    s.fracLo = rdPhy(0u, kPllBase + 0x0e4u);
    s.fracMid = rdPhy(0u, kPllBase + 0x0e8u);
    s.fracHi = rdPhy(0u, kPllBase + 0x0ecu);
    s.analog5_1 = rdPhy(0u, kPllBase + 0x258u);
    s.vcoCfg1 = rdPhy(0u, kPllBase + 0x240u);
    s.clkInv1 = rdPhy(0u, kPllBase + 0x248u);
    s.cmode1 = rdPhy(0u, kPllBase + 0x250u);
    s.perfOpt = rdPhy(0u, kPllBase + 0x260u);
    constexpr unsigned n = sizeof(kDefaultCtrlRegs) / sizeof(kDefaultCtrlRegs[0]);
    for (unsigned i = 0; i < 2u; ++i)
        for (unsigned k = 0; k < n; ++k)
            s.ctrlVals[i][k] = rdDsi(i, kDefaultCtrlRegs[k].off);
    s.captured = true;
}

template <class RdPhy, class WrPhy, class DelayUs>
inline bool enableOnePhy(const Snapshot &s, unsigned idx, RdPhy rdPhy, WrPhy wrPhy, DelayUs delayUs) {
    // Request REFGEN READY (DSI PHY v5.2 / SM8650).
    wrPhy(idx, kCmnSpare10, 0x01u);
    delayUs(500u);
    bool refOk = false;
    for (unsigned t = 0; t < 400u; ++t) {
        if (rdPhy(idx, kCmnPhyStatus) & 1u) { refOk = true; break; }
        delayUs(5u);
    }
    if (!refOk) return false;

    // De-assert digital and PLL power-down, assert PLL reset, disable resync FIFO.
    wrPhy(idx, kCmnCtrl0, (1u << 6) | (1u << 5));
    wrPhy(idx, kCmnPllCntrl, 0x00u);
    wrPhy(idx, kCmnRbufCtrl, 0x00u);
    wrPhy(idx, kCmnCtrl4, 0x04u); // minor_ver 2 / v5.2
    wrPhy(idx, kCmnLaneCfg0, 0x21u);
    wrPhy(idx, kCmnLaneCfg1, 0x84u);
    wrPhy(idx, kCmnVregCtrl0, s.vreg0);
    wrPhy(idx, kCmnVregCtrl1, s.vreg1);
    wrPhy(idx, kCmnCtrl3, 0x00u);
    wrPhy(idx, kCmnStrSwiCal, 0x00u);
    wrPhy(idx, kCmnHstxStr0, s.hstxStr);
    wrPhy(idx, kCmnPemph0, 0x00u);
    wrPhy(idx, kCmnRescodeTop, s.resTop);
    wrPhy(idx, kCmnRescodeBot, s.resBot);
    wrPhy(idx, kCmnLptxStr, s.lptxStr);
    // Remove power-down from all blocks, enable all 5 lanes, full-rate mode.
    wrPhy(idx, kCmnCtrl0, 0x7fu);
    wrPhy(idx, kCmnLaneCtrl0, 0x1fu);
    wrPhy(idx, kCmnCtrl2, 0x40u);
    // Usecase: PHY0 = master (BITCLK_SEL=0), PHY1 = slave (BITCLK_SEL=1).
    wrPhy(idx, kCmnClkCfg0, s.clkCfg0[idx]);
    wrPhy(idx, kCmnClkCfg1, s.clkCfg1[idx] & ~0x30u); // keep CLK_EN/SEL off until PLL locks
    for (unsigned i = 0; i < 14u; ++i) wrPhy(idx, kCmnTiming0 + i * 4u, s.timing[i]);
    // Lane settings (LPRX/CDRX only on lane 0).
    for (unsigned i = 0; i < 5u; ++i) {
        const uint32_t lb = kLnBase + i * kLnStride;
        wrPhy(idx, lb + 0x14u, i == 0u ? 0x03u : 0x00u);
        wrPhy(idx, lb + 0x10u, 0x00u);
        wrPhy(idx, lb + 0x00u, 0x00u);
        wrPhy(idx, lb + 0x04u, 0x00u);
        wrPhy(idx, lb + 0x08u, s.lnCfg2[i]);
        wrPhy(idx, lb + 0x18u, s.lnTxDctrl[i]);
    }
    return true;
}

template <class RdPhy, class WrPhy, class DelayUs>
inline bool enableSharedPll0(const Snapshot &s, RdPhy rdPhy, WrPhy wrPhy, DelayUs delayUs,
                             uint32_t *outStatus = nullptr) {
    // Enable PLL bias on master + slave.
    for (unsigned i = 0; i < 2u; ++i) {
        wrPhy(i, kCmnCtrl0, rdPhy(i, kCmnCtrl0) | (1u << 5));
        wrPhy(i, kPllBase + 0x028u, 0xc0u); // SYSTEM_MUXES
    }
    delayUs(1u);
    // Program PLL0 dividers & rate-dependent registers (dsi_pll_commit).
    wrPhy(0u, kPllBase + 0x0bcu, 0x12u); // CORE_INPUT_OVERRIDE
    wrPhy(0u, kPllBase + 0x0e0u, s.decDiv);
    wrPhy(0u, kPllBase + 0x0e4u, s.fracLo);
    wrPhy(0u, kPllBase + 0x0e8u, s.fracMid);
    wrPhy(0u, kPllBase + 0x0ecu, s.fracHi);
    wrPhy(0u, kPllBase + 0x158u, 0x40u); // LOCKDET_RATE_1
    wrPhy(0u, kPllBase + 0x194u, 0x06u); // LOCK_DELAY
    wrPhy(0u, kPllBase + 0x250u, s.cmode1);
    wrPhy(0u, kPllBase + 0x248u, s.clkInv1);
    // Hz-independent registers (dsi_pll_config_hzindep_reg, v5.2).
    wrPhy(0u, kPllBase + 0x258u, s.analog5_1);
    wrPhy(0u, kPllBase + 0x240u, s.vcoCfg1);
    wrPhy(0u, kPllBase + 0x018u, 0x01u); // ANALOG_CONTROLS_FIVE
    wrPhy(0u, kPllBase + 0x004u, 0x03u); // ANALOG_CONTROLS_TWO
    wrPhy(0u, kPllBase + 0x010u, 0x00u); // ANALOG_CONTROLS_THREE
    wrPhy(0u, kPllBase + 0x020u, 0x00u); // DSM_DIVIDER
    wrPhy(0u, kPllBase + 0x024u, 0x4eu); // FEEDBACK_DIVIDER
    wrPhy(0u, kPllBase + 0x044u, 0x40u); // CALIBRATION_SETTINGS
    wrPhy(0u, kPllBase + 0x068u, 0xbau); // BAND_SEL_CAL_SETTINGS_THREE
    wrPhy(0u, kPllBase + 0x078u, 0x0cu); // FREQ_DETECT_SETTINGS_ONE
    wrPhy(0u, kPllBase + 0x0a8u, 0x00u); // OUTDIV
    wrPhy(0u, kPllBase + 0x0b8u, 0x00u); // CORE_OVERRIDE
    wrPhy(0u, kPllBase + 0x0c8u, 0x08u); // PLL_DIGITAL_TIMERS_TWO
    wrPhy(0u, kPllBase + 0x160u, 0x0au); // PROP_GAIN_RATE_1
    wrPhy(0u, kPllBase + 0x168u, 0xc0u); // BAND_SEL_RATE_1
    wrPhy(0u, kPllBase + 0x170u, 0x84u);
    wrPhy(0u, kPllBase + 0x170u, 0x82u); // INT_GAIN_IFILT_BAND_1
    wrPhy(0u, kPllBase + 0x178u, 0x4cu); // FL_INT_GAIN_PFILT_BAND_1
    wrPhy(0u, kPllBase + 0x190u, 0x80u); // LOCK_OVERRIDE
    wrPhy(0u, kPllBase + 0x090u, 0x29u);
    wrPhy(0u, kPllBase + 0x090u, 0x2fu); // PFILT
    wrPhy(0u, kPllBase + 0x094u, 0x2au);
    wrPhy(0u, kPllBase + 0x094u, 0x3fu); // IFILT
    wrPhy(0u, kPllBase + 0x260u, s.perfOpt ? s.perfOpt : 0x22u); // PERF_OPTIMIZE
    wrPhy(1u, kPllBase + 0x260u, s.perfOpt ? s.perfOpt : 0x22u);

    // Start PLL0 and wait for lock (COMMON_STATUS_ONE bit 0).
    wrPhy(0u, kCmnPllCntrl, 0x01u);
    bool locked = false;
    uint32_t st = 0;
    for (unsigned t = 0; t < 100u; ++t) {
        st = rdPhy(0u, kPllBase + 0x1b0u);
        if (st & 1u) { locked = true; break; }
        delayUs(100u);
    }
    if (outStatus) *outStatus = st;
    if (!locked) return false;

    // Digital domain reset, then enable global clock + resync FIFO on both PHYs.
    for (unsigned i = 0; i < 2u; ++i) {
        wrPhy(i, kCmnSpare4, 0x01u);
        delayUs(1u);
        wrPhy(i, kCmnSpare4, 0x00u);
        delayUs(1u);
        wrPhy(i, kCmnCtrl3, 0x04u);
        wrPhy(i, kCmnClkCfg0, s.clkCfg0[i]);
        wrPhy(i, kCmnClkCfg1, s.clkCfg1[i] | 0x30u);
        wrPhy(i, kCmnRbufCtrl, 0x01u);
    }
    return true;
}

template <class RdPhy, class WrPhy, class DelayUs>
inline void disablePhyAndPll(RdPhy rdPhy, WrPhy wrPhy, DelayUs delayUs) {
    // Gate global clocks, stop PLL0, drop bias & RBUF.
    for (unsigned i = 0; i < 2u; ++i)
        wrPhy(i, kCmnClkCfg1, rdPhy(i, kCmnClkCfg1) & ~(1u << 5));
    wrPhy(0u, kCmnPllCntrl, 0x00u);
    for (unsigned i = 0; i < 2u; ++i) {
        wrPhy(i, kCmnRbufCtrl, 0x00u);
        wrPhy(i, kPllBase + 0x028u, 0x00u);
        wrPhy(i, kCmnCtrl0, rdPhy(i, kCmnCtrl0) & ~(1u << 5));
    }
    delayUs(1u);
    // Disable PHY lanes and drop REFGEN vote.
    for (unsigned i = 0; i < 2u; ++i) {
        wrPhy(i, kLnBase + 0x14u, 0x00u);
        wrPhy(i, kCmnSpare10, 0x00u);
        delayUs(2u);
        wrPhy(i, kCmnCtrl0, rdPhy(i, kCmnCtrl0) & ~0x1fu);
        wrPhy(i, kCmnLaneCtrl0, 0x00u);
        wrPhy(i, kCmnCtrl0, 0x00u);
    }
}

// Stock dsi_ctrl_hw_cmn.c:26 DSI_CTRL_DYNAMIC_FORCE_ON (0x23F|BIT8|BIT9|BIT11|BIT21).
constexpr uint32_t kDynamicForceOn = 0x00200bffu;

// Pulse DSI_PHY_SW_RESET (0x12c) before enabling DSI PHY (dsi_ctrl_hw_cmn_phy_sw_reset).
template <class WrDsi, class DelayUs>
inline void resetPhys(WrDsi wrDsi, DelayUs delayUs) {
    for (unsigned i = 0; i < 2u; ++i) {
        wrDsi(i, 0x12cu, (1u << 24) | 1u);
        delayUs(1000u);
        wrDsi(i, 0x12cu, 0u);
        delayUs(100u);
    }
}

// Toggle PHY resync FIFO after DISPCC byte/pixel link clocks are enabled (dsi_display.c:4217).
template <class WrPhy, class DelayUs>
inline void toggleResyncFifo(WrPhy wrPhy, DelayUs delayUs) {
    for (unsigned i = 0; i < 2u; ++i) {
        wrPhy(i, kCmnRbufCtrl, 0x00u);
        delayUs(1u);
        wrPhy(i, kCmnRbufCtrl, 0x01u);
    }
}

// Program DSI_CTRL0/1 static configuration and enable host/cmd engines with dynamic
// force-on clocks (dsi_ctrl_hw_cmn_host_setup + dsi_ctrl_hw_cmn_ctrl_en).
template <class RdDsi, class WrDsi, class DelayUs>
inline void initAndEnableHosts(const Snapshot &s, RdDsi, WrDsi wrDsi, DelayUs delayUs, bool enableVideo) {
    constexpr unsigned n = sizeof(kDefaultCtrlRegs) / sizeof(kDefaultCtrlRegs[0]);
    for (unsigned i = 0; i < 2u; ++i) {
        wrDsi(i, 0x004u, 0x00000000u);
        for (unsigned k = 0; k < n; ++k)
            wrDsi(i, kDefaultCtrlRegs[k].off, s.ctrlVals[i][k]);
        // Clear TPG reset default (0x4) and pulse CMD DMA FIFO reset.
        wrDsi(i, 0x15cu, 0x00000000u);
        wrDsi(i, 0x1ecu, 0x00000001u);
        delayUs(2u);
        wrDsi(i, 0x1ecu, 0x00000000u);
        // Enable lanes first, then wrap DSI_EN (| CMD/VIDEO when enableVideo) in kDynamicForceOn.
        // Leave CMD_MODE_EN=0 during prepare/soft-reset (dsi_display.c:9028); padSendDcs toggles it.
        const uint32_t laneMask = s.ctrlReg[i] & ~0x7u;
        const uint32_t finalCtrl = laneMask | (enableVideo ? 0x7u : 0x1u);
        wrDsi(i, 0x004u, laneMask);
        wrDsi(i, 0x11cu, kDynamicForceOn);
        wrDsi(i, 0x004u, finalCtrl);
        wrDsi(i, 0x11cu, 0x0000023fu);
        wrDsi(i, 0x110u, 0x01010101u);
    }
}

// Perform DSI_SOFT_RESET with DSI_CTRL_DYNAMIC_FORCE_ON after DISPCC link clocks are running
// (dsi_display.c:9049 -> dsi_ctrl_hw_cmn_soft_reset), then clear TPG/FIFO/IRQ sticky status.
template <class RdDsi, class WrDsi, class DelayUs>
inline void softResetHosts(RdDsi rdDsi, WrDsi wrDsi, DelayUs delayUs) {
    for (unsigned i = 0; i < 2u; ++i) {
        const uint32_t ctrl = rdDsi(i, 0x004u);
        const uint32_t clk = rdDsi(i, 0x11cu);
        wrDsi(i, 0x004u, ctrl & ~0x7u);
        wrDsi(i, 0x11cu, clk | kDynamicForceOn);
        wrDsi(i, 0x118u, 0x00000001u);
        delayUs(2u);
        wrDsi(i, 0x118u, 0x00000000u);
        delayUs(2u);
        wrDsi(i, 0x15cu, 0x00000000u);
        wrDsi(i, 0x1ecu, 0x00000001u);
        delayUs(2u);
        wrDsi(i, 0x1ecu, 0x00000000u);
        // Clear W1C FIFO overflow/underflow, INTERLEAVE_OP_CONTENTION, lane-0 PHY errors, and IRQs.
        if (rdDsi(i, 0x008u) & 0x80000000u) wrDsi(i, 0x008u, 0x80000000u);
        const uint32_t fifo = rdDsi(i, 0x00cu) & 0xcccc0480u;
        if (fifo) wrDsi(i, 0x00cu, fifo);
        const uint32_t phyErr = rdDsi(i, 0x0b4u);
        if (phyErr & 0x011111u) wrDsi(i, 0x0b4u, phyErr);
        wrDsi(i, 0x110u, 0x01010101u);
        // Restore DSI_CLK_CTRL before re-enabling DSI_CTRL (dsi_ctrl_hw_cmn.c:331-335).
        wrDsi(i, 0x11cu, clk ? clk : 0x0000023fu);
        wrDsi(i, 0x004u, ctrl);
    }
}

template <class RdDsi, class WrDsi, class DelayUs>
inline void programHosts(const Snapshot &s, RdDsi rdDsi, WrDsi wrDsi, DelayUs delayUs, bool enableVideo) {
    initAndEnableHosts(s, rdDsi, wrDsi, delayUs, enableVideo);
    softResetHosts(rdDsi, wrDsi, delayUs);
}

template <class RdDsi, class WrDsi>
inline void setHostsVideo(const Snapshot &s, RdDsi, WrDsi wrDsi, bool enableVideo) {
    for (unsigned i = 0; i < 2u; ++i) {
        // Keep CMD_MODE_EN (bit 2) clear here (dsi_ctrl_hw_cmn_video_engine_en):
        // setting CMD_MODE_EN before CTL_START/INTF_EN latches CMD_MODE_MDP_BUSY (0x4)
        // and blocks subsequent DCS DMA transfers. padSendDcs toggles bit 2 per transfer.
        const uint32_t baseCtrl = (s.ctrlReg[i] & ~0x7u) | 0x1u;
        wrDsi(i, 0x004u, enableVideo ? (baseCtrl | 0x2u) : baseCtrl);
    }
}

template <class RdDsi, class WrDsi>
inline void disableHosts(RdDsi rdDsi, WrDsi wrDsi) {
    for (unsigned i = 0; i < 2u; ++i)
        wrDsi(i, 0x004u, rdDsi(i, 0x004u) & ~0x7u);
}

} // namespace pad_dpu::dsi
