// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "PadDpuDsc.h"
#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>
using namespace pad_dpu::dsc;
int main(int argc,char **argv) {
    Lane s{};
    s.dataFlow=1; s.config=1;
    if (argc==2) {
        FILE *f=fopen(argv[1],"r"); assert(f);
        for (auto &v:s.fields) assert(fscanf(f,"%x",&v)==1);
        fclose(f);
    } else {
        s.fields[0]=0x20120258; s.fields[1]=2120u<<16|1500;
        s.fields[2]=20u<<16|750; s.fields[3]=750;
        s.fields[4]=0x02340200;
        s.fields[12]=8192;
        for (unsigned i=0;i<14;++i) s.fields[14+i/4]|=(i+1)<<((i%4)*8);
    }
    Packet pkt{};
    assert(makePacket(s,pkt));
    assert(pkt.header==0xc00a0080 && pkt.pps[0]==0x12 && pkt.pps[3]==0x89);
    assert(pkt.pps[4]==0x30 && pkt.pps[5]==128);
    auto word=[&](unsigned i) { return unsigned(pkt.pps[i])*256+pkt.pps[i+1]; };
    assert(word(6)==2120 && word(8)==1500 && word(10)==20 && word(12)==750 && word(14)==750);
    assert(word(16)==(s.fields[4]&1023) && word(18)==s.fields[4]>>16);
    assert(word(38)==8192);
    for (unsigned i=0;i<15;++i) {
        unsigned limit=word(58+2*i);
        assert((limit>>11)==((s.fields[18+i/5]>>(5*(i%5)))&31));
        assert(((limit>>6)&31)==((s.fields[21+i/5]>>(5*(i%5)))&31));
        assert((limit&63)==((s.fields[24+i/5]>>(6*(i%5)))&63));
    }
    for (unsigned i=94;i<128;++i) assert(!pkt.pps[i]);
    static std::array<uint32_t,0x84000/4> reg{};
    for (unsigned i=0;i<count;++i) {
        s.mux=i;
        program([&](unsigned a,uint32_t v){reg.at(a/4)=v;},i,s);
    }
    for (unsigned i=0;i<count;++i) {
        Lane read=snapshot([&](unsigned a){return reg.at(a/4);},i);
        s.mux=i;
        assert(!memcmp(&read,&s,sizeof(s)));
    }
    for (unsigned i : {0u,1u,2u,3u,4u,12u,14u}) {
        Lane invalid=s;
        invalid.fields[i]=0;
        assert(!makePacket(invalid,pkt));
    }
    // Verify standalone VESA DSC 1.2 RC calculator matches live OPD2404 silicon (27/27 words).
    static constexpr uint32_t kLive[27] = {
        0x20120258u,0x084805dcu,0x001402eeu,0x000002eeu,0x02970200u,0x00000020u,
        0x000a021eu,0x0000000du,0x03aa057au,0x10f01800u,0x00000000u,0x00000983u,
        0x00002000u,0x03316b06u,0x382a1c0eu,0x69625446u,0x7b797770u,0x00007e7du,
        0x00308400u,0x00318c63u,0x00c494a5u,0x00731484u,0x00a4a0e7u,0x00d62d6au,
        0x3cf80002u,0x36e38e3au,0x34d34d36u
    };
    for (unsigned i=0;i<count;++i) {
        Lane c{};
        assert(compute(defaultOpd2404Config(),i,c));
        assert(c.mux==i && c.config==0x3801u && c.dataFlow==0x12bc1202u && c.cmnMain==0x83u && c.swap==0x2c688u);
        assert(!memcmp(c.fields,kLive,sizeof(kLive)));
        Packet cp{};
        assert(makePacket(c,cp) && cp.pps[0]==0x12 && cp.pps[3]==0x89 && cp.pps[27]==13);
    }
    puts("DSC 1.2 profile, dual-link PPS, RC calculator (27/27 exact) and four-encoder reprogramming OK");
}
