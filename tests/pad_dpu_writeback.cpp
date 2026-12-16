// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "PadDpuWriteback.h"
#include <array>
#include <cassert>
#include <cstdio>
#include <vector>
int main() {
    using namespace pad_dpu::wb;
    static std::array<uint32_t,0x84000/4> reg{};
    for (unsigned i=0;i<reg.size();++i) reg[i]=i*13+1;
    reg[0x160ec/4]=reg[0x160f0/4]=0;
    reg[0x160e4/4]=3;
    const auto old=reg;
    auto read=[&](unsigned off){ return reg.at(off/4); };
    auto write=[&](unsigned off,uint32_t val){ assert(!(off%4)); reg.at(off/4)=val; };
    for (unsigned t=0;t<2;++t) {
        Backup state{};
        setup(read,write,state,0x28000000,t);
        assert(read(0x160e4)==3 && read(0x160f0)==15 && read(0x160ec)==6);
        assert(!(flush & (1u<<23)));
        for (unsigned h=0;h<2;++h) {
            assert(read(engine(h)+0xc)==0x28000000+h*halfBytes);
            assert(read(engine(h)+0x74)==geometry && read(engine(h)+0x1c)==pitch);
            assert(read(merge(h)+4)==3);
            for(unsigned j=0;j<2;++j) {
                assert(read(select(h,j))==2*h+j && read(select(h,j)+4)==t);
            }
        }
        disable(write);
        assert(!read(0x160ec) && !read(0x160f0) && read(0x160e4)==3);
        restore(write,state);
        assert(reg==old);
    }
    for (unsigned y=0;y<height;++y) {
        assert(offset(1499,y)+4<=halfBytes && offset(1500,y)==halfBytes+y*pitch);
        assert(offset(2999,y)+4<=bytes);
    }
    std::vector<uint32_t> image(bytes/4,0x80102030);
    auto hash=[&](unsigned h){return frameHash(reinterpret_cast<const uint8_t *>(image.data()),h);};
    const auto base=hash(0);
    assert(hash(1)==base);
    image[width]^=1; // line padding
    image[(halfBytes-4)/4]^=1;
    assert(hash(0)==base);
    image[offset(1499,2119)/4]^=1;
    assert(hash(0)!=base && hash(1)==base);
    image[offset(1511,71)/4]^=1;
    assert(hash(1)!=base);
    auto *data=reinterpret_cast<uint8_t *>(image.data());
    uint16_t reduced[4]{};
    seed(data);
    auto frame=readFrame(data,true,reduced,2,2);
    assert(!frame.coverage && !frame.full[0] && !frame.full[1]);
    for (unsigned y=0;y<height;++y)
        for (unsigned x=0;x<width*2;++x)
            image[offset(x,y)/4]=x<width ? 0xffff0000 : 0xff0000ff;
    frame=readFrame(data,true,reduced,2,2);
    assert(frame.coverage==4*height && frame.full[0]==hash(0) && frame.full[1]==hash(1));
    assert(reduced[0]==0xf800 && reduced[1]==31 && reduced[2]==0xf800 && reduced[3]==31);
    image[offset(2999,2119)/4]=marker;
    reduced[0]=255;
    frame=readFrame(data,true,reduced,2,2);
    assert(frame.coverage==4*height-1 && !frame.full[0] && !frame.full[1] && reduced[0]==255);
    assert(rgb565(0xff0000)==0xf800 && rgb565(0x00ff00)==0x7e0 && rgb565(0x0000ff)==31);
    puts("DCWB paired geometry, DMA bounds, independent taps and register restoration OK");
}
