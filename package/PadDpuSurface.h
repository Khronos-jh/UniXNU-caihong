// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

// Private kernel-to-kernel interface. The display gate keeps the slot
// mapped from the validation of its IOSurface through the fence query.
struct PadDpuSurface {
    uint64_t first, middle, last;
    uint32_t iova, pages;
    uint64_t mapping=0;
};
namespace pad_dpu {
// recovery_epoch is a generation, not a permanent fault indication. After
// each restart wait for the completed prefix across *both* rings through
// the first post-restart snapshot, including any jobs replayed on ring 0.
struct RecoveryDrain {
    uint32_t epoch, through;
    bool pending;
    bool ready(uint32_t current, uint32_t issued, uint32_t retired) {
        if (current!=epoch) {
            epoch=current;
            through=issued;
            pending=true;
        }
        if (pending && int32_t(retired-through)>=0) pending=false;
        return !pending;
    }
};
// Mapping serials identify complete, pinned PTE lists. A new GPU import
// (even one that covers only an interior page) invalidates every proof.
// A zero serial opts out, e.g. the independent DP slot allocator.
struct ProofCache {
    uint64_t serials[8]{};
    unsigned next=0;
    void invalidate() { for (auto &s:serials) s=0; }
    bool contains(uint64_t id) const {
        if (!id) return false;
        for (auto s:serials) if (s==id) return true;
        return false;
    }
    void remember(uint64_t id) {
        if (id) serials[next++%8]=id;
    }
};

// Only used for potentially overlapping imports. The GPU submit lock
// serializes the scratch index, including rebuilds on a different mapping.
// Half load at the maximum 64 MiB slot size (16384 4 KiB pages) guarantees an empty sentinel.
constexpr unsigned kMaxSlotPages = 16384u;
struct PageIndex {
    static constexpr unsigned mask=32768-1;
    uint32_t page[mask+1];
    uint64_t serial;
    static unsigned bucket(uint32_t pfn) {
        return (pfn*2654435761u)>>17;
    }
    bool build(const PadDpuSurface &s, const uint64_t *leaves) {
        if (!s.mapping || !leaves || !s.pages || s.pages>kMaxSlotPages) return false;
        if (serial==s.mapping) return true;
        serial=0;
        for (auto &p:page) p=0;
        for (unsigned i=0;i<s.pages;++i) {
            const auto leaf=__atomic_load_n(leaves+i,__ATOMIC_ACQUIRE);
            const uint32_t pfn=uint32_t(leaf>>12)&0xffffffu;
            if (!pfn || (leaf&3)!=3) return false;
            unsigned at=bucket(pfn);
            while (page[at] && page[at]!=pfn) at=(at+1)&mask;
            page[at]=pfn;
        }
        serial=s.mapping;
        return true;
    }
    template<class Span>
    bool overlaps(const Span *spans, unsigned count, uint64_t offset, uint64_t bytes) const {
        if (!spans || !count || !bytes || offset>UINT64_MAX-bytes) return true;
        const uint64_t end=offset+bytes;
        for (unsigned i=0;i<count && offset<end;++i) {
            const auto &sp=spans[i];
            if (sp.offset>offset || !sp.physical || sp.physical>=(1ull<<36) ||
                sp.bytes>(1ull<<36)-sp.physical) return true;
            const auto skip=offset-sp.offset;
            if (skip>=sp.bytes) continue;
            const auto left=sp.bytes-skip;
            const uint64_t n=left<end-offset ? left : end-offset;
            const uint64_t first=sp.physical+skip;
            const auto last=uint32_t((first+n-1)>>12);
            for (uint32_t pfn=uint32_t(first>>12);pfn<=last;++pfn) {
                for (unsigned at=bucket(pfn);page[at];at=(at+1)&mask)
                    if (page[at]==pfn) return true;
            }
            offset+=n;
        }
        return offset!=end;
    }
};
enum PageProof : unsigned { Disjoint, Mixed, DifferentExtent, NoProof, Cached };
template<class Lookup>
PageProof checkSurfacePages(const PadDpuSurface &s, const uint64_t *ptes, Lookup lookup) {
    if (!ptes || !s.pages || s.pages > kMaxSlotPages || !s.first || !s.middle || !s.last) return NoProof;
    // The inherited display CB4 uses 4 KiB leaves for physical addresses
    // below 2^36. Check the actual leaves, including interior pages not
    // represented in the three-point producer signature.
    constexpr uint64_t addressMask=(1ull<<36)-4096;
    auto read=[&](unsigned i){return __atomic_load_n(ptes+i,__ATOMIC_ACQUIRE);};
    if ((read(0)&addressMask)!=s.first || (read(s.pages/2)&addressMask)!=s.middle ||
        (read(s.pages-1)&addressMask)!=s.last ||
        (s.pages<kMaxSlotPages && (read(s.pages)&1))) return NoProof;
    bool different=false;
    for (unsigned i=0; i<s.pages; ++i) {
        const uint64_t leaf=read(i), pa=leaf&addressMask;
        if (!pa || (leaf&3)!=3) return NoProof;
        const auto proof=lookup(pa>>12);
        if (proof==Mixed || proof==NoProof) return proof;
        different |= proof==DifferentExtent;
    }
    return different ? DifferentExtent : Disjoint;
}
} // namespace pad_dpu
