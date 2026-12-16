// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdint>
#include <cstdio>
#include "PadDpuRm.h"

using pad_dpu::Geometry;
using pad_dpu::Video;
using namespace pad_dpu::rm;

int main() {
    // 1. Verify encodeStage against sde_hw_ctl.c:228-240 (including stage >= 8 sec_bit_mask).
    {
        uint32_t e[5]{};
        e[0] = 1u << 24;
        encodeStage(0, 0, 5, e); // VIG0 REC0 @ 5
        encodeStage(1, 0, 5, e); // VIG1 REC0 @ 5
        encodeStage(4, 0, 6, e); // DMA0 REC0 @ 6
        assert(e[0] == 0x0118002du && e[1] == 0u && e[2] == 0u && e[3] == 0u && e[4] == 0u);
    }
    {
        uint32_t e[5]{};
        encodeStage(0, 0, 8, e);  // VIG0 @ 8 -> low 3 bits = 0, EXT1 BIT(0)
        encodeStage(3, 0, 9, e);  // VIG3 @ 9 -> low 3 bits = 1<<26, EXT1 BIT(6)
        encodeStage(4, 0, 10, e); // DMA0 @ 10 -> low 3 bits = 2<<18, EXT1 BIT(16)
        encodeStage(8, 0, 7, e);  // DMA4 REC0 @ 7 -> EXT4[3:0]
        encodeStage(9, 1, 11, e); // DMA5 REC1 @ 11 -> EXT4[15:12]
        encodeStage(5, 1, 12, e); // DMA1 REC1 @ 12 -> EXT2[15:12]
        encodeStage(2, 1, 6, e);  // VIG2 REC1 @ 6 -> EXT3[11:8]
        assert(e[0] == ((1u << 26) | (2u << 18)));
        assert(e[1] == ((1u << 0) | (1u << 6) | (1u << 16)));
        assert(e[2] == (12u << 12));
        assert(e[3] == (6u << 8));
        assert(e[4] == (7u | (11u << 12)));
    }

    // 2. Verify border & dim color packing (GBR+A).
    {
        uint32_t c0 = 1, c1 = 1, a = 0;
        packBorderColor(0xff000000u, c0, c1);
        assert(c0 == 0u && c1 == 0u);
        packBorderColor(0xff112233u, c0, c1);
        assert(c0 == (0x222u | (0x333u << 16)) && c1 == (0x111u | (0xfffu << 16)));
        packDimColor(0x80ff0080u, c0, c1, a);
        assert(a == 0x80u && c0 == (0x000u | (0x808u << 16)) && c1 == (0xfffu | (0x800u << 16)));
    }

    // 3. Fullscreen layer 0 -> VIG0..3 local, no borrow, no MR.
    {
        bool act[4] = {true};
        Geometry g[4] = {{0, 0, 3000, 2120, 0, 0, 3000, 2120}};
        Video v[4]{};
        LayerCaps caps[4] = {{true}};
        Plan p{};
        assert(allocate(act, g, v, caps, true, true, p));
        assert(p.count == 4 && !p.borrowed && !p.usesDma45 && !p.usesMr && p.pipeMask == 0xfu);
    }

    // 4. 3 overlapping unscaled layers in slice 0 only -> VIG0, DMA0, borrow DMA1 (no DMA4/5).
    {
        bool act[4] = {true, true, true, false};
        Geometry g[4] = {
            {0, 0, 500, 500, 0, 0, 500, 500},
            {0, 0, 400, 400, 50, 50, 400, 400},
            {0, 0, 300, 300, 100, 100, 300, 300},
        };
        Video v[4]{};
        LayerCaps caps[4] = {{true}, {true}, {true}};
        Plan p{};
        assert(allocate(act, g, v, caps, true, true, p));
        assert(p.count == 3 && p.borrowed && !p.usesDma45 && !p.usesMr);
    }

    // 5. Fullscreen base + 4x fullscreen overlay = 8 pipes + 2 overlapping badges in slice 0 -> borrows DMA4/5!
    {
        bool act[4] = {true, true, true, true};
        Geometry g[4] = {
            {0, 0, 3000, 2120, 0, 0, 3000, 2120},
            {0, 0, 3000, 2120, 0, 0, 3000, 2120},
            {0, 0, 200, 200, 10, 10, 200, 200},
            {0, 0, 200, 200, 20, 20, 200, 200},
        };
        Video v[4]{};
        LayerCaps caps[4] = {{true}, {true}, {true}, {true}};
        Plan p{};
        assert(allocate(act, g, v, caps, true, true, p));
        assert(p.count == 10 && p.usesDma45 && !p.usesMr);
        // When DP owns DMA4/5, overlapping slice-0 4-layer stack cannot use DMA4/5 or MR -> returns false!
        Plan pNoDp{};
        assert(!allocate(act, g, v, caps, false, true, pNoDp));
    }

    // 6. SmartDMA v2.5 TIME_MX & PARALLEL when all 8 pipes busy (DP owns DMA4/5).
    {
        bool act[4] = {true, true, true, true};
        Geometry g[4] = {
            {0, 0, 3000, 2120, 0, 0, 3000, 2120},
            {0, 0, 3000, 2120, 0, 0, 3000, 2120},
            {0, 0, 100, 100, 0, 0, 100, 100},     // slice 0, y=0..100
            {0, 0, 100, 100, 0, 200, 100, 100},   // slice 0, y=200..300 (gap >= 2 vs layer 2)
        };
        // Wait: layers 0 and 1 span y=0..2120 across all 4 slices; make layer 2 only overlap 0/1:
        // Replace layer 1 with top banner (y=0..100) so layer 3 at y=200..300 shares TIME_MX with layer 1!
        g[1] = {0, 0, 3000, 100, 0, 0, 3000, 100};
        Video v[4]{};
        LayerCaps caps[4] = {{true}, {true}, {true}, {true}};
        Plan p{};
        // Full 4-slice layer 0 (4) + 4-slice layer 1 (4) + slice-0 layer 2 (1) -> layer 2 fails against y=0..100;
        // Put layer 2 at y=500..600 (TIME_MX with layer 1 on slice 0) and layer 3 at x=800, y=500..600 (slice 1)!
        g[2] = {0, 0, 100, 100, 10, 500, 100, 100};
        g[3] = {0, 0, 100, 100, 800, 500, 100, 100};
        assert(allocate(act, g, v, caps, false, true, p));
        assert(p.count == 10 && !p.usesDma45 && p.usesMr);
    }

    // 7. 26C5035r underlay ordering: video in slot 2 goes below UI in slot 1.
    {
        bool act[4] = {false, true, true, false};
        Geometry g[4] = {{}, {0, 0, 64, 64, 100, 100, 64, 64}, {0, 0, 1920, 1080, 0, 0, 1920, 1080}, {}};
        Video v[4]{};
        v[2].uvPitch = 1920; v[2].matrix = 709;
        LayerCaps caps[4] = {{}, {true}, {false}, {}};
        Plan p{};
        assert(allocate(act, g, v, caps, true, true, p));
        bool sawVid = false, sawUi = false;
        for (unsigned i = 0; i < p.count; ++i) {
            if (p.items[i].layer == 2) { assert(p.items[i].stage == 5 && isVig(p.items[i].pipe)); sawVid = true; }
            if (p.items[i].layer == 1) { assert(p.items[i].stage == 6); sawUi = true; }
        }
        assert(sawVid && sawUi);
    }

    std::puts("pad_dpu_rm: OK");
    return 0;
}
