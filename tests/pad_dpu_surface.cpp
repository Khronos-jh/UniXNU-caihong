// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "PadDpuSurface.h"
#include <array>
#include <cassert>
#include <cstdio>
#include <vector>

using namespace pad_dpu;
int main() {
    ProofCache cache{};
    cache.remember(0);
    assert(!cache.contains(0));
    for (uint64_t i=1;i<=8;++i) cache.remember(i);
    for (uint64_t i=1;i<=8;++i) assert(cache.contains(i));
    cache.remember(9);
    assert(!cache.contains(1) && cache.contains(9));
    cache.invalidate();
    for (uint64_t i=1;i<=9;++i) assert(!cache.contains(i));
    RecoveryDrain drain{};
    assert(drain.ready(0,20,15));
    assert(!drain.ready(1,22,17));
    assert(!drain.ready(1,25,21));
    assert(drain.ready(1,28,22));
    assert(drain.ready(1,30,22));
    assert(!drain.ready(2,31,30));
    assert(!drain.ready(3,33,31));
    assert(drain.ready(3,34,33));
    assert(drain.ready(4,35,35));
    assert(!drain.ready(5,3,UINT32_MAX));
    assert(drain.ready(5,6,3));
    static PageIndex writes{};
    struct Span { uint64_t offset,physical,bytes; };
    // 1024x724, a full native 3000-pixel stride, 32 MiB, and the 64 MiB SMMU limit.
    for (unsigned pages : {1u,4u,724u,6277u,8192u,16384u}) {
        std::vector<uint64_t> pte(16384);
        auto phys=[](unsigned i) {return 0x120000000ull+((i*3331u)&16383u)*4096ull;};
        for (unsigned i=0;i<pages;++i) pte[i]=phys(i)|(3ull<<53)|0x4c3;
        PadDpuSurface s{phys(0),phys(pages/2),phys(pages-1),0x10000000,pages,pages};
        assert(writes.build(s,pte.data()));
        Span spans[]={{0,0x300000000,8192},{8192,phys(pages/4),4096},{12288,0x300003000,4096}};
        assert(!writes.overlaps(spans,3,0,8192));
        assert(writes.overlaps(spans,3,4096,8192));
        assert(writes.overlaps(spans,3,8192,4096));
        assert(!writes.overlaps(spans,3,12288,4096));
        assert(writes.overlaps(spans,3,12288,8192));
        assert(writes.overlaps(spans,3,UINT64_MAX,1));
        for (unsigned i=0;i<pages;++i) {
            const Span single{0,phys(i),4096};
            assert(writes.overlaps(&single,1,0,4096));
        }
        uint64_t overlap=0;
        PageProof conflict=Mixed;
        auto check=[&]() {
            return checkSurfacePages(s,pte.data(),[&](uint64_t pfn) {
                return pfn==overlap ? conflict : Disjoint;
            });
        };
        assert(check()==Disjoint);
        for (unsigned i : {0u,pages/4,pages/2,pages-1}) {
            overlap=phys(i)>>12;
            for (auto ambiguity : {Mixed,DifferentExtent,NoProof}) {
                conflict=ambiguity;
                assert(check()==ambiguity);
            }
            overlap=0;
            const auto orig=pte[i];
            pte[i]=0;
            assert(check()==NoProof);
            pte[i]=orig;
        }
        s.middle+=4096;
        assert(check()==NoProof);
        s.middle-=4096;
        if (pages<16384) {
            pte[pages]=0x400003;
            assert(check()==NoProof);
            pte[pages]=0;
        }
        s.pages=0;
        assert(check()==NoProof);
        s.pages=16385;
        assert(check()==NoProof);
        assert(checkSurfacePages(s,nullptr,[](uint64_t){return Disjoint;})==NoProof);
    }
    puts("DPU alias scope: unrelated, interior, different extent, unmapped and malformed slot OK");
}
