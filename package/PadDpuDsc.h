// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace pad_dpu::dsc {
// SM8650 DSC 1.2, two compression cores per wrapper. The four cores
// split two 1500x2120 DSI links into 750x20 slices. RC programming can be
// computed directly from the VESA DSC 1.2 specification (matching Qualcomm's
// sde_dsc_helper.c / sde_hw_dsc_1_2.c) without requiring a live UEFI snapshot.
constexpr unsigned cmn(unsigned i) { return 0x81000+(i/2)*0x1000; }
constexpr unsigned core(unsigned i) { return 0x81100+(i/2)*0x1000+(i%2)*0x100; }
constexpr unsigned wrapper(unsigned i) { return 0x81f00+(i/2)*0x1000+(i%2)*0x80; }
constexpr unsigned mask=15, count=4;
struct Config {
    uint16_t picWidth, picHeight, sliceWidth, sliceHeight;
    uint8_t bpc, bpp; // integer bpp (e.g. 8); hardware field uses bpp * 16
    bool blockPred, splitPanel, multiplex, video, native422;
    uint8_t initialLines;
    bool fullIchPrec;
};
constexpr Config defaultOpd2404Config() {
    return {1500, 2120, 750, 20, 8, 8, true, true, true, true, true, 2, true};
}
struct Lane {
    uint32_t cmnMain;
    uint32_t dataFlow;
    uint32_t mux, config, swap, merge, alignment;
    uint32_t fields[27]; // DSC_MAIN_CONF through DSC_RC_RANGE_BPG_OFFSETS_2
    uint32_t field(unsigned off) const { return fields[(off-0x30)/4]; }
};
struct Packet {
    uint32_t header;
    uint8_t pps[128];
};
static_assert(sizeof(Packet)==132);
inline bool compute(const Config &cfg, unsigned index, Lane &out) {
    if (index>=count || cfg.bpc!=8 || cfg.bpp!=8 || !cfg.sliceWidth || cfg.sliceHeight<2 ||
        !cfg.picWidth || !cfg.picHeight) return false;
    auto divUp=[](uint32_t a,uint32_t b){ return (a+b-1u)/b; };
    out = {};
    constexpr uint32_t minor=2u, rcModel=8192u, muxW=48u;
    const uint32_t bpc=cfg.bpc, bpp=cfg.bpp, bppX16=bpp*16u, lbd=bpc+1u;
    uint32_t flBpg=15u;
    if (cfg.sliceHeight<8) flBpg=2u*(cfg.sliceHeight-1u);
    else if (cfg.sliceHeight<20) flBpg=12u;
    else if (cfg.sliceHeight<=30) flBpg=13u;
    else if (cfg.sliceHeight<42) flBpg=14u;
    const uint32_t uncompBpg=(3u*bpp+2u)*3u;
    if (flBpg>uncompBpg-3u*bpp) flBpg=uncompBpg-3u*bpp;
    constexpr uint32_t rcEdge=6u, tgtHi=3u, tgtLo=3u;
    constexpr uint32_t lim0=11u, lim1=11u, initOff=6144u, initXmit=512u;
    constexpr uint32_t flatMin=3u, flatMax=12u;
    const uint32_t detThresh=2u<<(bpc-8u);
    const uint32_t gpl=divUp(cfg.sliceWidth,3u);
    const uint32_t chunk=divUp(cfg.sliceWidth*bpp,8u);
    const uint32_t minRbs=rcModel-initOff+initXmit*bpp+gpl*flBpg;
    const uint32_t hrd=divUp(minRbs,bpp);
    const uint32_t initDec=hrd-initXmit;
    const uint32_t initScale=(8u*rcModel)/(rcModel-initOff);
    const uint32_t sliceBits=8u*chunk*cfg.sliceHeight;
    const uint32_t gTot=gpl*cfg.sliceHeight;
    const uint32_t nflBpg=divUp(flBpg*2048u,cfg.sliceHeight-1u);
    const uint32_t preExtra=3u*(muxW+(4u*bpc+4u)-2u);
    const uint32_t extra=preExtra-(muxW-((sliceBits-preExtra)%muxW));
    const uint32_t sliceBpg=divUp(2048u*(rcModel-initOff+extra),gTot);
    const uint32_t finalOff=rcModel-initXmit*bpp+extra;
    const uint32_t finalScale=(8u*rcModel)/(rcModel-finalOff);
    if (finalScale<=9u || !(nflBpg+sliceBpg) || initScale<=8u) return false;
    const uint32_t sii=(2048u*finalOff)/((finalScale-9u)*(nflBpg+sliceBpg));
    const uint32_t sdi=gpl/(initScale-8u);
    static constexpr uint8_t thresh[14]={0x0e,0x1c,0x2a,0x38,0x46,0x54,0x62,0x69,0x70,0x77,0x79,0x7b,0x7d,0x7e};
    static constexpr uint8_t minQp[15]={0,0,1,1,3,3,3,3,3,3,5,5,5,9,12};
    static constexpr uint8_t maxQp[15]={4,4,5,6,7,7,7,8,9,10,10,11,11,12,13};
    static constexpr int8_t bpgOff[15]={2,0,0,-2,-4,-6,-8,-8,-8,-10,-10,-12,-12,-12,-12};
    const uint32_t obMax=cfg.native422 ? 1199u : 2399u;
    out.cmnMain=(cfg.splitPanel?1u:0u) | (cfg.multiplex?2u:0u) | (1u<<7);
    out.dataFlow=(cfg.initialLines&0xffu) | ((cfg.video?1u:0u)<<9) |
                 ((cfg.fullIchPrec?1u:0u)<<12) | (obMax<<18);
    out.mux=index;
    out.config=1u | (1u<<11) | (cfg.splitPanel?(1u<<12):0u) | (cfg.multiplex?(1u<<13):0u);
    out.swap=0x0002c688u;
    out.fields[0]=(minor<<28) | ((cfg.blockPred?1u:0u)<<20) | (bppX16<<10) | (lbd<<6) | (1u<<4) | bpc;
    out.fields[1]=(uint32_t(cfg.picHeight)<<16) | cfg.picWidth;
    out.fields[2]=(uint32_t(cfg.sliceHeight)<<16) | cfg.sliceWidth;
    out.fields[3]=chunk;
    out.fields[4]=initXmit | (initDec<<16);
    out.fields[5]=initScale;
    out.fields[6]=sii | (sdi<<16);
    out.fields[7]=flBpg;
    out.fields[8]=nflBpg | (sliceBpg<<16);
    out.fields[9]=initOff | (finalOff<<16);
    out.fields[10]=0u;
    out.fields[11]=flatMin | (flatMax<<5) | (detThresh<<10);
    out.fields[12]=rcModel;
    out.fields[13]=rcEdge | (lim0<<8) | (lim1<<13) | (tgtHi<<20) | (tgtLo<<24);
    for (unsigned i=0;i<14;++i) out.fields[14+i/4]|=uint32_t(thresh[i])<<(8*(i%4));
    for (unsigned i=0;i<15;++i) {
        out.fields[18+i/5]|=uint32_t(minQp[i]&31u)<<(5*(i%5));
        out.fields[21+i/5]|=uint32_t(maxQp[i]&31u)<<(5*(i%5));
        out.fields[24+i/5]|=uint32_t(uint8_t(bpgOff[i])&63u)<<(6*(i%5));
    }
    return true;
}
template<class Read>
inline Lane snapshot(Read rd, unsigned index) {
    Lane v{};
    unsigned enc=core(index), ctl=wrapper(index);
    v.cmnMain=rd(cmn(index));
    v.dataFlow=rd(enc);
    v.mux=rd(ctl);
    v.config=rd(ctl+4);
    v.swap=rd(ctl+8);
    v.merge=rd(ctl+0x10);
    v.alignment=rd(ctl+0x14);
    for (unsigned i=0;i<27;++i) v.fields[i]=rd(enc+0x30+4*i);
    return v;
}

template<class Write>
inline void program(Write wr, unsigned index, const Lane &s) {
    unsigned enc=core(index), ctl=wrapper(index);
    if ((index&1u)==0u) wr(cmn(index),s.cmnMain);
    wr(enc,s.dataFlow);
    for (unsigned i=0;i<27;++i) wr(enc+0x30+4*i,s.fields[i]);
    wr(ctl,s.mux);
    wr(ctl+8,s.swap);
    wr(ctl+0x14,s.alignment);
    wr(ctl+0x10,s.merge);
    wr(ctl+4,s.config);
}
inline bool makePacket(const Lane &s, Packet &packet) {
    const uint32_t cfg=s.field(0x30), picture=s.field(0x34);
    if (!(s.config&1) || !s.dataFlow || (cfg>>28)!=2 || (cfg&15)!=8 || !(cfg&(1u<<4)) ||
        (cfg&((1u<<21)|(1u<<22))) || ((cfg>>10)&1023)!=128 || (picture>>16)!=2120 ||
        ((picture&65535)!=750 && (picture&65535)!=1500 && (picture&65535)!=3000) ||
        s.field(0x38)!=((20u<<16)|750u) || (s.field(0x3c)&65535)!=750 ||
        !s.field(0x40) || s.field(0x60)!=8192) return false;
    packet = {};
    packet.header=0xc00a0080; // Last, long, DSI PPS, 128-byte payload.
    auto *p=packet.pps;
    auto be=[&](unsigned at,uint32_t word){p[at]=uint8_t(word>>8);p[at+1]=uint8_t(word);};
    p[0]=0x12;
    p[3]=uint8_t((cfg&15)<<4 | ((cfg>>6)&15));
    p[4]=uint8_t((((cfg>>20)&1)<<5) | (cfg&16) | ((cfg>>18)&3));
    p[5]=uint8_t(cfg>>10);
    be(6,2120);
    be(8,1500);
    be(10,s.field(0x38)>>16);
    be(12,s.field(0x38));
    be(14,s.field(0x3c));
    be(16,s.field(0x40)&0x3ff);
    be(18,s.field(0x40)>>16);
    p[21]=s.field(0x44)&63;
    be(22,s.field(0x48));
    be(24,(s.field(0x48)>>16)&0xfff);
    p[27]=s.field(0x4c)&31;
    be(28,s.field(0x50));
    be(30,s.field(0x50)>>16);
    be(32,s.field(0x54));
    be(34,s.field(0x54)>>16);
    p[36]=s.field(0x5c)&31;
    p[37]=(s.field(0x5c)>>5)&31;
    be(38,s.field(0x60));
    const uint32_t rc=s.field(0x64);
    p[40]=rc&15;
    p[41]=(rc>>8)&31;
    p[42]=(rc>>13)&31;
    p[43]=uint8_t(((rc>>16)&0xf0) | ((rc>>24)&15));
    for (unsigned i=0;i<14;++i) {
        p[44+i]=uint8_t(s.field(0x68+(i/4)*4)>>(8*(i%4)));
        if (i && p[44+i]<=p[43+i]) return false;
    }
    for (unsigned i=0;i<15;++i) {
        unsigned off=(i/5)*4, n=i%5;
        unsigned lo=(s.field(0x78+off)>>(5*n))&31;
        unsigned hi=(s.field(0x84+off)>>(5*n))&31;
        unsigned bpg=(s.field(0x90+off)>>(6*n))&63;
        if (lo>hi) return false;
        be(58+2*i,(lo<<11)|(hi<<6)|bpg);
    }
    p[89]=(s.field(0x4c)>>5)&31;
    be(90,s.field(0x58));
    be(92,s.field(0x58)>>16);
    return true;
}
} // namespace pad_dpu::dsc
