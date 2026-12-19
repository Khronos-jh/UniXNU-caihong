// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8650 (pineapple) DPU 10.0 dynamic SSPP/LM Resource Manager, SmartDMA v2.5
// Multi-Rect planner, CTL_LAYER_EXT0..4 stage encoder (sde_hw_ctl.c:228-240),
// and LM border/dim color helpers (sde_hw_lm.c:101-237, stock-fdt.dts).
#pragma once
#include <stdint.h>
#include "PadDpuPlanes.h"

namespace pad_dpu::rm {

constexpr unsigned kNumPipes = 10u; // 0..3 = VIG0..3, 4..9 = DMA0..5
constexpr unsigned kMaxAssign = 16u;
constexpr unsigned kPairWidth = 2u * slice; // 1500 px per split-LM pair (LM0/1, LM2/3)
constexpr unsigned kMaxPipeWidth = 5120u;   // qcom,sde-sspp-linewidth = 0x1400

enum MrMode : uint8_t { kSolo = 0, kParallel = 1, kTimeMx = 2 };

inline bool isVig(unsigned p) { return p < 4u; }
inline bool isDma45(unsigned p) { return p == 8u || p == 9u; }

// SM8650 (pineapple) stock FDT qcom,sde-sspp-smart-dma-priority:
//   VIG0..3 (pipes 0..3) = 7..10, DMA0..5 (pipes 4..9) = 1..6.
// Under SPLIT_LEFT_RIGHT (src_split), when two pipes share a blend stage
// inside a split-LM pair (LM0/LM1 or LM2/LM3), hardware requires the left
// pipe (smaller ox0) to have strictly lower priority than the right pipe.
inline uint8_t pipePriority(unsigned p) {
    static constexpr uint8_t kPrio[kNumPipes] = {7, 8, 9, 10, 1, 2, 3, 4, 5, 6};
    return p < kNumPipes ? kPrio[p] : 255u;
}

inline uint32_t ssppBase(unsigned p) {
    return p < 4u ? (0x5000u + p * 0x2000u) : (0x25000u + (p - 4u) * 0x2000u);
}

// sde_hw_ctl.c:99 sspp_tbl[SSPP_MAX] (VIG0..3, DMA0..5).
inline uint32_t ctlFlushBit(unsigned p) {
    static constexpr uint8_t kBits[kNumPipes] = {0, 1, 2, 18, 11, 12, 24, 25, 13, 14};
    return p < kNumPipes ? (1u << kBits[p]) : 0u;
}

// sde_hw_ctl.c:147 fetch_tbl[SSPP_MAX] (CTL_FETCH_PIPE_ACTIVE @ +0xfc).
inline uint32_t fetchActiveBit(unsigned p) {
    return p < 4u ? (1u << (16u + p)) : (p < kNumPipes ? (1u << (p - 4u)) : 0u);
}

// Encode a single (pipe 0..9, rect 0..1) at CTL blend stage (2..12) into ext[0..4]
// matching sde_hw_ctl.c:228-240 sspp_reg_cfg_tbl verbatim.
inline void encodeStage(unsigned p, unsigned rect, unsigned stage, uint32_t ext[5]) {
    if (p >= kNumPipes || rect > 1u || stage == 0u || stage > 12u) return;
    struct Map { uint8_t reg, start, bits; uint32_t secMask; };
    static constexpr Map kTbl[kNumPipes][2] = {
        {{0,  0, 3, 1u <<  0}, {3,  0, 4, 0u}}, // VIG0
        {{0,  3, 3, 1u <<  2}, {3,  4, 4, 0u}}, // VIG1
        {{0,  6, 3, 1u <<  4}, {3,  8, 4, 0u}}, // VIG2
        {{0, 26, 3, 1u <<  6}, {3, 12, 4, 0u}}, // VIG3
        {{0, 18, 3, 1u << 16}, {2,  8, 4, 0u}}, // DMA0
        {{0, 21, 3, 1u << 18}, {2, 12, 4, 0u}}, // DMA1
        {{2,  0, 4, 0u},       {2, 16, 4, 0u}}, // DMA2
        {{2,  4, 4, 0u},       {2, 20, 4, 0u}}, // DMA3
        {{4,  0, 4, 0u},       {4,  8, 4, 0u}}, // DMA4
        {{4,  4, 4, 0u},       {4, 12, 4, 0u}}, // DMA5
    };
    const Map &m = kTbl[p][rect];
    const uint32_t mask = (1u << m.bits) - 1u;
    ext[m.reg] &= ~(mask << m.start);
    ext[m.reg] |= (stage & mask) << m.start;
    if (m.secMask) {
        if (stage & (1u << m.bits)) ext[1] |= m.secMask;
        else ext[1] &= ~m.secMask;
    }
}

// Pack 0xAARRGGBB into LM_BORDER_COLOR_0/1 (GBR+A, 12-bit per channel).
// Pure black (RGB == 0) emits (0, 0) to match boot handoff state.
inline void packBorderColor(uint32_t argb, uint32_t &c0, uint32_t &c1) {
    if ((argb & 0x00ffffffu) == 0u) { c0 = 0u; c1 = 0u; return; }
    auto e12 = [](uint32_t c) -> uint32_t { return ((c & 0xffu) << 4) | ((c & 0xffu) >> 4); };
    const uint32_t a = e12(argb >> 24), r = e12(argb >> 16), g = e12(argb >> 8), b = e12(argb);
    c0 = g | (b << 16);
    c1 = r | (a << 16);
}

// Pack 0xAARRGGBB into LM_FG_COLOR_FILL_COLOR_0/1 (GBR+A, 12-bit, sde_hw_lm.c:213-220).
inline void packDimColor(uint32_t argb, uint32_t &c0, uint32_t &c1, uint32_t &alpha) {
    alpha = (argb >> 24) & 0xffu;
    auto e12 = [](uint32_t c) -> uint32_t { return ((c & 0xffu) << 4) | ((c & 0xffu) >> 4); };
    const uint32_t r = e12(argb >> 16), g = e12(argb >> 8), b = e12(argb);
    c0 = g | (b << 16);
    c1 = r | ((alpha << 4) << 16);
}

struct Assign {
    uint8_t pipe;   // 0..9
    uint8_t rect;   // 0 or 1
    uint8_t layer;  // 0..3
    uint8_t slice;  // 0..3 (pair = slice / 2)
    uint8_t stage;  // CTL stage (5..8)
    uint8_t mrMode; // MrMode
    uint16_t ox0, ox1; // global X span [ox0, ox1)
    uint16_t oy0, oy1; // global Y span [oy0, oy1)
};

struct Plan {
    Assign items[kMaxAssign];
    uint8_t count;
    uint32_t activeMask;
    uint32_t pipeMask;   // bits 0..9 used
    uint32_t mrPipeMask; // bits 0..9 using REC1
    uint8_t mrMode[kNumPipes];
    bool borrowed;
    bool usesDma45;
    bool usesMr;
};

struct LayerCaps {
    bool mrEligible; // linear, unscaled, non-YUV, single-plane RGB, no FP16/UCSC, no flip
};

inline bool canShareMr(const Assign &a, const Assign &b, MrMode &outMode) {
    if (a.slice != b.slice) return false;
    // Vertically disjoint with >= 2 line guard band -> TIME_MX (preferred, shares line buffer).
    if (a.oy1 + 2u <= b.oy0 || b.oy1 + 2u <= a.oy0) {
        outMode = kTimeMx;
        return true;
    }
    // Horizontally disjoint inside the same LM pair -> PARALLEL.
    const unsigned wa = a.ox1 - a.ox0, wb = b.ox1 - b.ox0;
    if ((a.ox1 <= b.ox0 || b.ox1 <= a.ox0) && wa + wb <= kMaxPipeWidth) {
        outMode = kParallel;
        return true;
    }
    return false;
}

inline bool allocate(const bool *active, const Geometry *geom, const Video *video,
                     const LayerCaps *caps, bool allowDma45, bool allowMr, Plan &out) {
    out = {};
    // Preserve 26C5035r underlay ordering: detached opaque video in slot 2 goes below cursor/UI slot 1.
    const bool underlay = !active[0] && active[1] && active[2] && !video[1].enabled() && video[2].enabled();
    unsigned order[maxLayers]{}, nOrd = 0u;
    for (unsigned k = 0; k < maxLayers; ++k) {
        const unsigned l = underlay && (k == 1u || k == 2u) ? (3u - k) : k;
        if (!active[l]) continue;
        const auto &g = geom[l];
        if (!g.sw || !g.sh || g.sx > 16384u || g.sw > 16384u - g.sx ||
            g.sy > 16384u || g.sh > 16384u - g.sy || !g.dw || !g.dh ||
            g.dx >= lanes * slice || g.dw > lanes * slice - g.dx || g.dy >= 2120u || g.dh > 2120u - g.dy ||
            g.dw > g.sw * 4u || g.sw > g.dw * 4u || g.dh > g.sh * 4u || g.sh > g.dh * 4u)
            return false;
        out.activeMask |= (1u << l);
        order[nOrd++] = l;
    }
    if (!nOrd) return true;

    struct Req {
        uint8_t layer, slice, stage;
        bool needVig, mrOk;
        uint16_t ox0, ox1, oy0, oy1;
        int8_t pipe;
        uint8_t rect;
    };
    Req reqs[kMaxAssign]{};
    unsigned nReq = 0u;
    for (unsigned oi = 0; oi < nOrd; ++oi) {
        const unsigned l = order[oi];
        const auto &g = geom[l];
        const bool needVig = video[l].enabled() || g.scaled();
        const bool mrOk = allowMr && !needVig && caps && caps[l].mrEligible;
        const unsigned s0 = g.dx / slice, s1 = (g.dx + g.dw - 1u) / slice;
        for (unsigned s = s0; s <= s1; ++s) {
            if (nReq >= kMaxAssign) return false;
            const uint32_t lx0 = s * slice, lx1 = lx0 + slice;
            const uint16_t ox0 = static_cast<uint16_t>(g.dx > lx0 ? g.dx : lx0);
            const uint16_t ox1 = static_cast<uint16_t>((g.dx + g.dw) < lx1 ? (g.dx + g.dw) : lx1);
            reqs[nReq++] = {uint8_t(l), uint8_t(s), uint8_t(5u + oi), needVig, mrOk,
                            ox0, ox1, uint16_t(g.dy), uint16_t(g.dy + g.dh), -1, 0u};
        }
    }

    uint32_t used = 0u;
    // Pass 1: reserve VIG pipes for every scaled or YUV requirement (prefer local VIG[slice]).
    for (unsigned r = 0; r < nReq; ++r) {
        if (!reqs[r].needVig) continue;
        const unsigned s = reqs[r].slice;
        int pick = -1;
        if (!(used & (1u << s))) pick = int(s);
        else {
            for (unsigned p = 0; p < 4u; ++p) if (!(used & (1u << p))) { pick = int(p); break; }
        }
        if (pick < 0) return false;
        reqs[r].pipe = int8_t(pick);
        used |= (1u << pick);
        if (unsigned(pick) != s) out.borrowed = true;
    }

    // Pass 2: assign unscaled RGB requirements to local VIG[s] or local DMA[s].
    // Under src_split (allowMr), keep each split-LM pair's blend stage homogeneous
    // by preferring DMA[s] for overlay stages (>= 6) or when Pass 1 already took
    // a local VIG on any slice of the same (stage, pair).
    const uint32_t pass1Used = used;
    uint8_t sliceAssigned = 0u;
    for (unsigned r = 0; r < nReq; ++r) {
        if (reqs[r].pipe >= 0) sliceAssigned |= uint8_t(1u << reqs[r].slice);
    }
    const uint8_t pass1Slices = sliceAssigned;
    for (unsigned r = 0; r < nReq; ++r) {
        if (reqs[r].pipe >= 0) continue;
        const unsigned s = reqs[r].slice;
        bool preferDma = allowMr && reqs[r].stage >= 6u;
        if (!preferDma && allowMr) {
            const unsigned pair = s / 2u;
            for (unsigned o = 0; o < nReq; ++o) {
                if (reqs[o].stage == reqs[r].stage && (reqs[o].slice / 2u) == pair &&
                    ((pass1Slices & (1u << reqs[o].slice)) || (pass1Used & (1u << reqs[o].slice)))) {
                    preferDma = true;
                    break;
                }
            }
        }
        if (preferDma) {
            if (!(used & (1u << (4u + s)))) {
                reqs[r].pipe = int8_t(4u + s);
                used |= (1u << (4u + s));
                sliceAssigned |= uint8_t(1u << s);
            } else if (!(sliceAssigned & (1u << s)) && !(used & (1u << s))) {
                reqs[r].pipe = int8_t(s);
                used |= (1u << s);
                sliceAssigned |= uint8_t(1u << s);
            }
        } else {
            if (!(sliceAssigned & (1u << s)) && !(used & (1u << s))) {
                reqs[r].pipe = int8_t(s);
                used |= (1u << s);
                sliceAssigned |= uint8_t(1u << s);
            } else if (!(used & (1u << (4u + s)))) {
                reqs[r].pipe = int8_t(4u + s);
                used |= (1u << (4u + s));
                sliceAssigned |= uint8_t(1u << s);
            }
        }
    }

    // Pass 3: borrow idle DMA0..3, then DMA4..5 (if allowed), then idle VIG0..3.
    const unsigned maxDma = allowDma45 ? 10u : 8u;
    for (unsigned r = 0; r < nReq; ++r) {
        if (reqs[r].pipe >= 0) continue;
        int pick = -1;
        for (unsigned p = 4u; p < maxDma; ++p) if (!(used & (1u << p))) { pick = int(p); break; }
        if (pick < 0) {
            for (unsigned p = 0; p < 4u; ++p) if (!(used & (1u << p))) { pick = int(p); break; }
        }
        if (pick >= 0) {
            reqs[r].pipe = int8_t(pick);
            used |= (1u << pick);
            out.borrowed = true;
            if (isDma45(unsigned(pick))) out.usesDma45 = true;
        }
    }

    // Enforce SM8650 src_split pipe-order invariant across every split-LM pair:
    // same-stage siblings belong to the same layer (identical needVig), so
    // swapping inverted left/right pipes is always valid.
    if (allowMr) {
        for (unsigned a = 0; a < nReq; ++a) {
            if (reqs[a].pipe < 0) continue;
            for (unsigned b = a + 1u; b < nReq; ++b) {
                if (reqs[b].pipe < 0 || reqs[a].stage != reqs[b].stage ||
                    (reqs[a].slice / 2u) != (reqs[b].slice / 2u)) continue;
                const unsigned left = reqs[a].ox0 <= reqs[b].ox0 ? a : b;
                const unsigned right = left == a ? b : a;
                if (pipePriority(unsigned(reqs[left].pipe)) > pipePriority(unsigned(reqs[right].pipe))) {
                    const int8_t tmp = reqs[left].pipe;
                    reqs[left].pipe = reqs[right].pipe;
                    reqs[right].pipe = tmp;
                    out.borrowed = true;
                }
            }
        }
    }

    // Pass 4: fold remaining MR-eligible requests into REC1 of an assigned MR-eligible pipe
    // (stock smart-dma-priority prefers DMA0..5 before VIG0..3).
    static constexpr uint8_t kMrOrder[kNumPipes] = {4, 5, 6, 7, 8, 9, 0, 1, 2, 3};
    for (unsigned r = 0; r < nReq; ++r) {
        if (reqs[r].pipe >= 0) continue;
        if (!reqs[r].mrOk) return false;
        const Assign cand{0, 1, reqs[r].layer, reqs[r].slice, reqs[r].stage, kSolo,
                          reqs[r].ox0, reqs[r].ox1, reqs[r].oy0, reqs[r].oy1};
        bool placed = false;
        for (unsigned pi = 0; pi < kNumPipes && !placed; ++pi) {
            const unsigned p = kMrOrder[pi];
            if (!(used & (1u << p)) || (out.mrPipeMask & (1u << p))) continue;
            bool orderOk = true;
            for (unsigned k = 0; k < nReq; ++k) {
                if (reqs[k].pipe < 0 || reqs[k].stage != reqs[r].stage ||
                    (reqs[k].slice / 2u) != (reqs[r].slice / 2u) || unsigned(reqs[k].pipe) == p) continue;
                const uint8_t pr = pipePriority(p), pk = pipePriority(unsigned(reqs[k].pipe));
                if ((reqs[r].ox0 < reqs[k].ox0 && pr >= pk) || (reqs[k].ox0 < reqs[r].ox0 && pk >= pr)) {
                    orderOk = false;
                    break;
                }
            }
            if (!orderOk) continue;
            // Find the single REC0 request currently owning pipe p.
            for (unsigned h = 0; h < nReq; ++h) {
                if (reqs[h].pipe != int8_t(p) || reqs[h].rect != 0u) continue;
                if (!reqs[h].mrOk) break;
                const Assign host{uint8_t(p), 0, reqs[h].layer, reqs[h].slice, reqs[h].stage, kSolo,
                                  reqs[h].ox0, reqs[h].ox1, reqs[h].oy0, reqs[h].oy1};
                MrMode mode = kSolo;
                if (canShareMr(host, cand, mode)) {
                    reqs[r].pipe = int8_t(p);
                    reqs[r].rect = 1u;
                    out.mrPipeMask |= (1u << p);
                    out.mrMode[p] = mode;
                    out.usesMr = true;
                    placed = true;
                }
                break;
            }
        }
        if (!placed) return false;
    }

    if (allowMr) {
        for (unsigned a = 0; a < nReq; ++a) {
            for (unsigned b = a + 1u; b < nReq; ++b) {
                if (reqs[a].stage != reqs[b].stage || (reqs[a].slice / 2u) != (reqs[b].slice / 2u) ||
                    reqs[a].pipe == reqs[b].pipe) continue;
                const unsigned left = reqs[a].ox0 <= reqs[b].ox0 ? a : b;
                const unsigned right = left == a ? b : a;
                if (pipePriority(unsigned(reqs[left].pipe)) >= pipePriority(unsigned(reqs[right].pipe)))
                    return false;
            }
        }
    }

    out.pipeMask = used;
    out.count = uint8_t(nReq);
    for (unsigned r = 0; r < nReq; ++r) {
        const uint8_t p = uint8_t(reqs[r].pipe);
        out.items[r] = {p, reqs[r].rect, reqs[r].layer, reqs[r].slice, reqs[r].stage,
                        (out.mrPipeMask & (1u << p)) ? out.mrMode[p] : uint8_t(kSolo),
                        reqs[r].ox0, reqs[r].ox1, reqs[r].oy0, reqs[r].oy1};
    }
    return true;
}

} // namespace pad_dpu::rm
