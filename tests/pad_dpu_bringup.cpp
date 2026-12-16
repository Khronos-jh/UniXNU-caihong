// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <map>
#include "PadDpuBringup.h"
#include "PadDpuDsiPhy.h"

int main() {
    // 1. Verify PadDpuDsc + PadDpuBringup against live v393 OPD2404 baseline.
    pad_dpu::dsc::Lane lanes[4]{};
    const auto cfg = pad_dpu::dsc::defaultOpd2404Config();
    for (unsigned i = 0; i < 4; ++i) {
        assert(pad_dpu::dsc::compute(cfg, i, lanes[i]));
        assert(lanes[i].swap == 0x0002c688u);
    }
    const pad_dpu::bringup::Timing m120{20, 100, 118, 2, 208, 26, 3000, 2120};
    assert(m120.line() == 738u);
    assert(m120.lines() == 2356u);
    assert(m120.fetchStart() == 0x001a42b9u);

    std::map<uint32_t, uint32_t> regs;
    auto wr = [&](uint32_t off, uint32_t v) { regs[off] = v; };
    pad_dpu::bringup::programCore(wr, lanes, m120, 0xd5100000u, 0x103eu, 0x237ffu, 0x03020001u, 0x87u);
    assert(regs[0x144u] == 0x103eu);
    assert(regs[0x150u] == 3u && regs[0x154u] == 1u);
    assert(regs[0x81000u] == 0x83u && regs[0x82000u] == 0x83u);
    assert(regs[0x81f08u] == 0x0002c688u);
    assert(regs[0x36000u] == 0u && regs[0x37000u] == 0u); // INTF stays disabled until LP11 DCS finishes
    assert(regs[0x36008u] == 0x02e20014u);
    assert(regs[0x3600cu] == 0x001a87e8u);
    assert(regs[0x3601cu] == 0x00025d64u);
    assert(regs[0x36024u] == 0x001a3cf3u);
    assert(regs[0x3603cu] == 0x026b0078u);
    assert(regs[0x36064u] == 0x01710078u);
    assert(regs[0x360a8u] == 3u && regs[0x370a8u] == 3u);
    assert(regs[0x36170u] == 0x001a42b9u);
    assert(regs[0x3625cu] == 0x000f0000u && regs[0x3725cu] == 0x000f0002u);
    assert(regs[0x16014u] == 0xf0000000u);
    assert(regs[0x160e8u] == 0xfu && regs[0x160f4u] == 6u && regs[0x160fcu] == 0xf0000u);
    assert(regs[0x16000u] == 0x0100002du && regs[0x16008u] == 0x15000140u);
    assert(regs.find(0x16128u) == regs.end());
    assert(!(regs[0x16018u] & (1u << 30)));
    assert(regs.count(0x1601cu) == 0u);
    assert(regs[0x12f4u] == 1u);

    // 2. Verify PadDpuDsiPhy bring-up & teardown ordering on fake MMIO.
    std::map<uint32_t, uint32_t> dsi[2], phy[2];
    auto rdDsi = [&](unsigned i, uint32_t o) { return dsi[i][o]; };
    auto wrDsi = [&](unsigned i, uint32_t o, uint32_t v) { dsi[i][o] = v; };
    auto rdPhy = [&](unsigned i, uint32_t o) { return phy[i][o]; };
    auto wrPhy = [&](unsigned i, uint32_t o, uint32_t v) {
        phy[i][o] = v;
        if (o == pad_dpu::dsi::kCmnSpare10 && (v & 1u)) phy[i][pad_dpu::dsi::kCmnPhyStatus] = 1u;
        if (i == 0u && o == pad_dpu::dsi::kCmnPllCntrl && (v & 1u)) phy[0][pad_dpu::dsi::kPllBase + 0x1b0u] = 1u;
    };
    auto delayUs = [](unsigned) {};
    pad_dpu::dsi::Snapshot s{};
    pad_dpu::dsi::initDefault(s);
    assert(pad_dpu::dsi::enableOnePhy(s, 0u, rdPhy, wrPhy, delayUs));
    assert(pad_dpu::dsi::enableOnePhy(s, 1u, rdPhy, wrPhy, delayUs));
    uint32_t st = 0;
    assert(pad_dpu::dsi::enableSharedPll0(s, rdPhy, wrPhy, delayUs, &st) && (st & 1u));
    assert((phy[0][pad_dpu::dsi::kCmnClkCfg1] & 0x30u) == 0x30u);
    assert(phy[1][pad_dpu::dsi::kCmnClkCfg1] == 0x34u);
    uint32_t seenPhyRst = 0, seenDynClk = 0;
    auto wrDsiTrack = [&](unsigned i, uint32_t o, uint32_t v) {
        if (o == 0x12cu && v == 0x01000001u) seenPhyRst |= (1u << i);
        if (o == 0x11cu && v == pad_dpu::dsi::kDynamicForceOn) seenDynClk |= (1u << i);
        dsi[i][o] = v;
    };
    pad_dpu::dsi::resetPhys(wrDsiTrack, delayUs);
    assert(seenPhyRst == 3u && dsi[0][0x12cu] == 0u && dsi[1][0x12cu] == 0u);
    dsi[0][0x15cu] = 4u; dsi[1][0x15cu] = 4u; // simulate SM8650 reset default TPG_CTRL
    pad_dpu::dsi::initAndEnableHosts(s, rdDsi, wrDsiTrack, delayUs, false);
    pad_dpu::dsi::toggleResyncFifo(wrPhy, delayUs);
    dsi[0][0x008u] = 0x80000000u; dsi[1][0x008u] = 0x80000000u;
    uint32_t clearedCont = 0;
    auto wrDsiTrack2 = [&](unsigned i, uint32_t o, uint32_t v) {
        if (o == 0x008u && (v & 0x80000000u)) { clearedCont |= (1u << i); dsi[i][o] &= ~v; return; }
        wrDsiTrack(i, o, v);
    };
    pad_dpu::dsi::softResetHosts(rdDsi, wrDsiTrack2, delayUs);
    assert(clearedCont == 3u && !(dsi[0][0x008u] & 0x80000000u) && !(dsi[1][0x008u] & 0x80000000u));
    assert(seenDynClk == 3u && dsi[0][0x11cu] == 0x23fu && dsi[1][0x11cu] == 0x23fu);
    assert(dsi[0][0x15cu] == 0u && dsi[1][0x15cu] == 0u);
    assert(dsi[0][0x2a0u] == 0x05dc0b01u && dsi[0][0x310u] == 0x8421u);
    assert((dsi[0][0x004u] & 7u) == 1u && (dsi[1][0x004u] & 7u) == 1u);
    pad_dpu::dsi::setHostsVideo(s, rdDsi, wrDsi, true);
    assert(dsi[0][0x004u] == 0x1f3u && dsi[1][0x004u] == 0x1f3u);
    pad_dpu::dsi::setHostsVideo(s, rdDsi, wrDsi, false);
    assert(dsi[0][0x004u] == 0x1f1u && dsi[1][0x004u] == 0x1f1u);
    pad_dpu::dsi::Snapshot cap{};
    pad_dpu::dsi::capture(cap, rdDsi, rdPhy);
    assert(cap.captured && cap.decDiv == 0x20u && cap.perfOpt == 0x22u);
    pad_dpu::dsi::disableHosts(rdDsi, wrDsi);
    pad_dpu::dsi::disablePhyAndPll(rdPhy, wrPhy, delayUs);
    assert(phy[0][pad_dpu::dsi::kCmnPllCntrl] == 0u);
    assert(phy[0][pad_dpu::dsi::kCmnCtrl0] == 0u && phy[1][pad_dpu::dsi::kCmnCtrl0] == 0u);
    std::puts("pad_dpu_bringup: OK");
    return 0;
}
