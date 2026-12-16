// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace pad_dpu::wb {
// Four 750x2120 mixers, two independent horizontal merges. A single
// allocation contains both padded XRGB8888 images. Padding isolates the
// two DMA streams even on a native 16 KiB page boundary.
constexpr unsigned width = 1500, height = 2120, pitch = (width*4+63)&~63u;
constexpr unsigned halfBytes = (pitch*height + 16383)&~16383u;
constexpr unsigned bytes = 2*halfBytes;
static_assert(bytes < (32u<<20) && !(halfBytes & 16383));
constexpr unsigned engine(unsigned half) { return 0x65000+0x1000*half; }
constexpr unsigned pp(unsigned half) { return half ? 0x7f000 : 0x67000; }
constexpr unsigned select(unsigned half, unsigned side) { return pp(half)+0x200+0x400*side; }
constexpr unsigned merge(unsigned half) { return pp(half)+0x700; }
constexpr unsigned offset(unsigned x, unsigned y) {
    return (x>=width ? halfBytes : 0) + y*pitch + (x%width)*4;
}
constexpr uint32_t marker=0x5ac37e91;
inline void seed(uint8_t *data) {
    for (unsigned y=0;y<height;++y) for (unsigned x=0;x<2*width;x+=750) {
        *reinterpret_cast<uint32_t *>(data+offset(x,y))=marker;
        *reinterpret_cast<uint32_t *>(data+offset(x+749,y))=marker;
    }
}
struct Frame {
    uint32_t coverage, checksum;
    uint64_t full[2];
};
// Compare both active rectangles, excluding the untouched line padding
// and the 16 KiB alignment gap between the two writeback engines.
inline uint64_t frameHash(const uint8_t *data, unsigned half) {
    uint64_t hash=14695981039346656037ull;
    for (unsigned y=0;y<height;++y) {
        const auto *row=reinterpret_cast<const uint32_t *>(data+offset(half*width,y));
        for (unsigned x=0;x<width;++x) hash=(hash^row[x])*1099511628211ull;
    }
    return hash;
}
constexpr uint16_t rgb565(uint32_t pixel) {
    return uint16_t(((pixel>>8)&0xf800) | ((pixel>>5)&0x7e0) | ((pixel>>3)&31));
}
// Run only after both writeback engines are detached and the CPU cache
// has been invalidated. The caller holds the buffer until this returns.
inline Frame readFrame(const uint8_t *data, bool whole, uint16_t *pixels, unsigned w, unsigned h) {
    auto pixel=[&](unsigned x, unsigned y) {
        return *reinterpret_cast<const uint32_t *>(data+offset(x,y));
    };
    Frame frame{0,2166136261u,{}};
    for (unsigned y=0;y<height;++y) {
        for (unsigned x=0;x<2*width;x+=750)
            if (pixel(x,y)!=marker && pixel(x+749,y)!=marker) ++frame.coverage;
        if (!(y&15u)) for (unsigned x=0;x<2*width;x+=17)
            frame.checksum=(frame.checksum^pixel(x,y))*16777619u;
    }
    if (frame.coverage!=4*height) return frame;
    if (pixels) for (unsigned y=0;y<h;++y)
        for (unsigned x=0;x<w;++x)
            pixels[y*w+x]=rgb565(pixel(x*2*width/w,y*height/h));
    if (whole) for (unsigned i=0;i<2;++i) frame.full[i]=frameHash(data,i);
    return frame;
}
constexpr uint32_t done = (1u<<1) | (1u<<4);
constexpr uint32_t wbMask=6u, tapMask=15u;
// SM8650 has three independent MERGE_3D flush bits. The other two
// merge blocks are embedded in DCWB0/1. They are latched by CWB_FLUSH,
// not CTL_MERGE_3D_FLUSH[4:3] (which leaves CTL_FLUSH[23] stuck).
constexpr uint32_t flush=(1u<<16) | (1u<<28) | (1u<<17);
constexpr uint32_t geometry = (height<<16) | width;
struct Backup {
    static constexpr uint32_t regs[] = {
        0x00,0x04,0x08,0x0c,0x10,0x14,0x18,0x1c,0x20,0x48,0x74,0x78,
        0x144,0x150,0x154,0x158,0x2b0,0x2b4,0x2c0,0x2c4
    };
    uint32_t wb[2][sizeof(regs)/sizeof(regs[0])];
    uint32_t source[4], mode[4], mergeOp[2];
};

template<class Read, class Write>
void setup(Read rd, Write wr, Backup &s, uint32_t iova, unsigned tap) {
    for (unsigned h=0; h<2; ++h) {
        const unsigned b=engine(h);
        unsigned k=0;
        for (unsigned r: Backup::regs) s.wb[h][k++]=rd(b+r);
        s.mergeOp[h]=rd(merge(h)+4);
        // WB_DST_FORMAT: linear XRGB8888, alpha replaced with 0xff.
        wr(b,0x277ff); wr(b+4,0); wr(b+8,0x03020001);
        wr(b+0x0c,iova+h*halfBytes); wr(b+0x10,0); wr(b+0x14,0); wr(b+0x18,0);
        wr(b+0x1c,pitch); wr(b+0x20,0);
        wr(b+0x48,0); wr(b+0x74,geometry); wr(b+0x78,0xff);
        wr(b+0x144,0); wr(b+0x150,h ? 0xb : 0xd);
        wr(b+0x154,0); wr(b+0x158,0);
        wr(b+0x2b0,0); wr(b+0x2b4,0);
        wr(b+0x2c0,geometry); wr(b+0x2c4,0);
        for (unsigned j=0;j<2;++j) {
            const unsigned i=2*h+j, c=select(h,j);
            s.source[i]=rd(c); s.mode[i]=rd(c+4);
            wr(c,i); wr(c+4,tap);
        }
        wr(merge(h)+4,3); // Enable, horizontal row interleave.
    }
    wr(0x160f0,tapMask);
    wr(0x160ec,wbMask);
}

template<class Write>
void disable(Write wr) {
    wr(0x160ec,0);
    wr(0x160f0,0);
    for (unsigned h=0; h<2; ++h) {
        wr(engine(h)+0x150,0xf);
        wr(merge(h)+4,0);
        for (unsigned j=0;j<2;++j) {
            wr(select(h,j),0xf);
            wr(select(h,j)+4,0);
        }
    }
}

template<class Write>
void restore(Write wr, const Backup &s) {
    for (unsigned h=0; h<2; ++h) {
        unsigned k=0;
        for (unsigned r: Backup::regs) wr(engine(h)+r,s.wb[h][k++]);
        wr(merge(h)+4,s.mergeOp[h]);
        for (unsigned j=0;j<2;++j) {
            wr(select(h,j),s.source[h*2+j]);
            wr(select(h,j)+4,s.mode[h*2+j]);
        }
    }
}
} // namespace pad_dpu::wb
