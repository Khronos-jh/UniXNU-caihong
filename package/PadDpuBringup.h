// SPDX-License-Identifier: BSD-2-Clause-Patent
// Full SM8650 DPU 10.0 core bring-up from reset/power-collapse without relying
// on a live UEFI GOP handoff. Matches out/v393-verify/dpu-dump.txt verbatim.
#pragma once
#include <stdint.h>
#include "PadDpuDsc.h"

namespace pad_dpu::bringup {

struct Timing {
    uint32_t hpw, hbp, hfp, vpw, vbp, vfp, width, height;
    uint32_t line() const { return 500u + hpw + hbp + hfp; }
    uint32_t lines() const { return height + vpw + vbp + vfp; }
    uint32_t fetchStart() const { return (lines() - 24u) * line() + 1u; }
};

// Programs MDSS_TOP UBWC, LM0..3, PP0..3, DSC_CMN + DSC0..3, VIG0..3, INTF1/2
// (timing engines left disabled so caller can finish LP11 panel DCS init first),
// and CTL0 + initial flush.
template <class Write>
inline void programCore(Write wr, const dsc::Lane (&dscLanes)[4], const Timing &m,
                        uint32_t splashPa, uint32_t ubwcStatic, uint32_t fmt, uint32_t pat,
                        uint32_t vig0FetchCfg) {
    // 1. MDSS_TOP UBWC 4.3 decoder config (HBB=16, bank XOR).
    wr(0x144u, ubwcStatic);
    wr(0x150u, 3u);
    wr(0x154u, 1u);

    // 2. Mask all MDP interrupts cleanly; vblank/underrun will be re-armed by caller.
    wr(0x1010u, 0u);
    wr(0x1018u, 0xffffffffu);

    // 3. Layer Mixers LM0..3 (four 750x2120 mixers, split-left/right on odd indices).
    const uint32_t sliceW = m.width / 4u;
    const uint32_t sliceSz = (m.height << 16) | sliceW;
    for (unsigned i = 0; i < 4u; ++i) {
        const uint32_t lm = 0x45000u + i * 0x1000u;
        wr(lm + 0x00u, (i & 1u) ? 0x80000000u : 0x00000000u); // SPLIT_LEFT_RIGHT
        wr(lm + 0x04u, sliceSz);
        wr(lm + 0x08u, 0u); // LM_BORDER_COLOR_0
        wr(lm + 0x10u, 0u); // LM_BORDER_COLOR_1
        for (unsigned st = 0; st < 11u; ++st) {
            const uint32_t off = lm + 0x20u + st * 0x18u;
            wr(off + 0x04u, 0x00ff0000u); // CONST_ALPHA: fg=0xff, bg=0x00
            // Stages 4..10 (CTL stages 6..12) = premultiplied alpha-over; 0..3 opaque.
            wr(off + 0x00u, st >= 4u ? 0x00000600u : 0x00000400u);
        }
        // PingPong PP0..3: direct to DSC, dither enabled.
        const uint32_t pp = 0x6a000u + i * 0x1000u;
        wr(pp + 0x00u, 0u);
        wr(pp + 0x0cu, 0u);
        wr(pp + 0xd0u, 0u);
        wr(pp + 0xe0u, 1u);
    }

    // 4. MERGE_3D_0..1 (bypass; DSC dual-core multiplex merges inside wrapper).
    wr(0x4f000u, 0u); wr(0x4f004u, 0u);
    wr(0x50000u, 0u); wr(0x50004u, 0u);

    // 5. DSC 1.2 common & four encoder lanes (750x20 slices, 8 bpc, 8 bpp).
    for (unsigned i = 0; i < 4u; ++i)
        dsc::program(wr, i, dscLanes[i]);

    // 6. VIG0..3 initial scanout pointing at the boot splash/blank buffer (750px slices).
    for (unsigned i = 0; i < 4u; ++i) {
        const uint32_t p = 0x5000u + i * 0x2000u;
        wr(p + 0x00u, sliceSz);
        wr(p + 0x08u, i * sliceW);
        wr(p + 0x0cu, sliceSz);
        wr(p + 0x10u, (i & 1u) ? sliceW : 0u); // src-split pair x offset
        wr(p + 0x14u, splashPa);
        wr(p + 0x18u, 0u);
        wr(p + 0x1cu, 0u);
        wr(p + 0x20u, 0u);
        wr(p + 0x24u, m.width * 4u);
        wr(p + 0x28u, 0u);
        wr(p + 0x30u, fmt);
        wr(p + 0x34u, pat);
        wr(p + 0x38u, 0x80000000u); // PE_OVERRIDE
        wr(p + 0x44u, 0u);
        wr(p + 0x48u, vig0FetchCfg ? vig0FetchCfg : 0x87u);
        wr(p + 0x100u, 0u); wr(p + 0x104u, 0u); wr(p + 0x108u, sliceSz);
        wr(p + 0x110u, 0u); wr(p + 0x114u, 0u); wr(p + 0x118u, sliceSz);
        wr(p + 0x120u, 0u); wr(p + 0x124u, 0u); wr(p + 0x128u, sliceSz);
        wr(p + 0x330u, 0x4u);
        wr(p + 0xa04u, 0u); // QSEED4 off
        wr(p + 0x1a00u, 0u); // CSC10 off
    }

    // 7. INTF1 (left DSI0) & INTF2 (right DSI1) video timing engines (keep EN=0 for now).
    // Match sde_hw_setup_split_pipe (sde_hw_top.c:138-179, SDE_MDP_PERIPH_TOP_0_REMOVED):
    // enable dual-DSI split display so master INTF1 gates INTF2 cleanly.
    wr(0x1028u, 0u); // SSPP_SPARE
    wr(0x13f0u, 0u); // SPLIT_DISPLAY_LOWER_PIPE_CTRL
    wr(0x12f8u, 0u); // SPLIT_DISPLAY_UPPER_PIPE_CTRL
    wr(0x12f4u, 1u); // SPLIT_DISPLAY_EN
    const uint32_t line = m.line(), lines = m.lines(), first = m.hpw + m.hbp;
    const uint32_t vstart = m.vpw + m.vbp, vend = vstart + m.height;
    // Widebus + DSC 1.2 compressed active span (matches live INTF1/2 0x64=0x01710078 when first=120).
    const uint32_t comprSpan = 249u; // 0x171 - 0x78 = 0xf9 = 249 (250 dual-pixel transfers)
    for (unsigned i = 0; i < 2u; ++i) {
        const uint32_t itf = 0x36000u + i * 0x1000u;
        wr(itf + 0x00u, 0u);
        wr(itf + 0x04u, 0x80800000u);
        wr(itf + 0x08u, (line << 16) | m.hpw);
        wr(itf + 0x0cu, line * lines);
        wr(itf + 0x10u, 0u);
        wr(itf + 0x14u, line * m.vpw);
        wr(itf + 0x18u, 0u);
        wr(itf + 0x1cu, line * vstart);
        wr(itf + 0x20u, 0u);
        wr(itf + 0x24u, line * vend - 1u);
        wr(itf + 0x3cu, ((first + 499u) << 16) | first);
        wr(itf + 0x40u, 0u);
        wr(itf + 0x60u, 0x00001111u);
        wr(itf + 0x64u, ((first + comprSpan) << 16) | first);
        wr(itf + 0x68u, 0u);
        wr(itf + 0x8cu, 0x00000011u);
        wr(itf + 0x90u, 0x00002100u);
        wr(itf + 0xa8u, 0x00000003u); // INTF_FRAME_LINE_COUNT_EN
        wr(itf + 0x170u, m.fetchStart());
        wr(itf + 0x25cu, i == 0u ? 0x000f0000u : 0x000f0002u); // INTF_MUX -> DSC0/1, DSC2/3
        wr(itf + 0x294u, 0u);
    }

    // 8. CTL0 active-CTL topology (VIG0..3 -> LM0..3 -> DSC0..3 -> INTF1/2).
    wr(0x16014u, 0xf0000000u); // CTL_TOP: ACTIVE_CTL
    wr(0x160e0u, 0x00000001u);
    wr(0x160e4u, 0u);          // CTL_MERGE_3D_ACTIVE
    wr(0x160e8u, 0x0000000fu); // CTL_DSC_ACTIVE (DSC0..3)
    wr(0x160ecu, 0u);          // CTL_WB_ACTIVE
    wr(0x160f0u, 0u);          // CTL_CWB_ACTIVE
    wr(0x160f4u, 0x00000006u); // CTL_INTF_ACTIVE (INTF1|INTF2)
    wr(0x160f8u, 0u);
    wr(0x160fcu, 0x000f0000u); // CTL_FETCH_PIPE_ACTIVE (VIG0..3)
    wr(0x16134u, 0x00000002u); // CTL_INTF_MASTER (INTF1)
    wr(0x16138u, 0u);
    wr(0x16000u, 0x0100002du); // LM0: BORDER | VIG0@5 | VIG1@5
    wr(0x16004u, 0x0100002du); // LM1: BORDER | VIG0@5 | VIG1@5
    wr(0x16008u, 0x15000140u); // LM2: BORDER | VIG2@5 | VIG3@5
    wr(0x1600cu, 0x15000140u); // LM3: BORDER | VIG2@5 | VIG3@5
    for (unsigned i = 0; i < 4u; ++i) {
        wr(0x16040u + i * 4u, 0u);
        wr(0x16070u + i * 4u, 0u);
        wr(0x160a0u + i * 4u, 0u);
        wr(0x160b8u + i * 4u, 0u);
    }
    wr(0x16100u, 0u);
    wr(0x16104u, 0x0000000fu); // CTL_DSC_FLUSH
    wr(0x16110u, 0x00000006u); // CTL_INTF_FLUSH
    // CTL_PERIPH_FLUSH is only used for INTF_DP (sde_encoder_phys_vid.c:856), not DSI.
    // Video mode never writes CTL_START (sde_encoder_phys_vid_init_ops leaves
    // trigger_start == NULL); CTL_FLUSH + INTF_TIMING_ENGINE_EN starts scanout.
    // Writing CTL_START in video mode leaves CTL_STATUS=0x30 (instead of 0x01)
    // and breaks the first post-collapse CWB frame on WB_0.
    wr(0x16018u, (1u << 31) | (1u << 22) | (1u << 18) | (1u << 17) | 0x3c7u);
}

} // namespace pad_dpu::bringup
