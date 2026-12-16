// SPDX-License-Identifier: BSD-2-Clause-Patent
// Compiled in NativeAdrenoPublish.cpp. One scheduler snapshot covers all
// planes. No IOMemoryDescriptor calls and no display locks under g.lock.
// The GPU ABI numbers fences globally across rings. Waiting for the prefix
// through the latest possible producer is conservative even on preemption.
#include "PadDpuSurface.h"
static pad_dpu::RecoveryDrain padRecoveryDrain{};
// One board scheduler, allocated in the storage driver. Keep the shared
// NativeAdrenoSubmit and GlobalImportIndex class sizes unchanged.
pad_dpu::ProofCache padDpuProofs{};
extern "C" { uint32_t opd2404_dpu_proofs[3]; }
extern "C" const uint64_t *native_ufs_dpu_scanout_leaves(uint32_t) __attribute__((weak_import));
extern "C" unsigned opd2404_scanout_keys(PadDpuSurface *) __attribute__((weak_import));
extern "C" { uint32_t opd2404_alias_writes[2]; }
static pad_dpu::PageIndex padWriterPages{};

// Called while resolving validated VM handles under g.lock. A uniform
// import proof implies that any overlap has the very same physical key.
// For a partial import, check just its writable range, including interior
// pages in scattered spans. Return the live slot's key for the latch wait.
extern "C" uint64_t opd2404_scanout_writer(const NativeAdrenoMemory &memory,
                                             uint64_t offset, uint64_t bytes) {
    if (!opd2404_scanout_busy || !memory.spanCount()) return 0;
    const auto first=memory.spans()[0].physical;
    if (opd2404_scanout_busy(first)) return first;
    if (!opd2404_scanout_keys || !g.submit) return 0;
    PadDpuSurface active[8];
    const auto n=opd2404_scanout_keys(active);
    for (unsigned i=0;i<n;++i) {
        const auto &k=active[i];
        if (padDpuProofs.contains(k.mapping)) continue;
        auto *ptes=native_ufs_dpu_scanout_leaves ? native_ufs_dpu_scanout_leaves(k.iova) : nullptr;
        const auto proof=g.submit->padCheckScanout(k,ptes);
        if (proof==pad_dpu::Disjoint || proof==pad_dpu::Cached) continue;
        __atomic_fetch_add(opd2404_alias_writes,1u,__ATOMIC_RELAXED);
        if (padWriterPages.build(k,ptes) &&
            !padWriterPages.overlaps(memory.spans(),memory.spanCount(),offset,bytes)) continue;
        if (opd2404_scanout_busy(k.first)) {
            __atomic_fetch_add(opd2404_alias_writes+1,1u,__ATOMIC_RELAXED);
            return k.first;
        }
    }
    return 0;
}

extern "C" bool opd2404_surface_fences(const PadDpuSurface *keys, unsigned count,
                                       uint32_t *issued, uint32_t *retired, uint32_t *status)
{
    if (!keys || !count || count > 4 || !issued || !retired || !status) return false;
    *status = 5;
    if (!g.published || !g.submit) return false;
    if (!IOLockTryLock(g.lock)) { *status=3; return false; }
    bool ok = false;
    if (!g.submit->preemptDead() && !g.submit->poisoned()) {
        const bool mixed=g.submit->hasPartialImportedAlias();
        const auto aliases=g.submit->partialImportedAliasPages();
        NativeAdrenoSurfaceFenceInfo sample{};
        uint32_t latest = 0;
        for (unsigned i = 0; i < count; ++i) {
            const auto &k=keys[i];
            if (!k.first || !k.middle || !k.last) { *status=6; break; }
            // A single partial import can be the only GPU mapping for a
            // CPU-owned scanout. The global mixed-page count is then zero.
            const auto *ptes=native_ufs_dpu_scanout_leaves ? native_ufs_dpu_scanout_leaves(k.iova) : nullptr;
            const auto overlap=g.submit->padCheckScanout(k,ptes);
            __atomic_fetch_add(opd2404_dpu_proofs+(overlap==pad_dpu::Cached ? 0 : 1),1u,__ATOMIC_RELAXED);
            if (overlap!=pad_dpu::Disjoint && overlap!=pad_dpu::Cached) {
                const unsigned reason=overlap==pad_dpu::Mixed ? 4 : overlap==pad_dpu::DifferentExtent ? 9 : 10;
                if (!mixed) __atomic_fetch_add(opd2404_dpu_proofs+2,1u,__ATOMIC_RELAXED);
                *status=reason | (uint32_t(aliases>0xffffff ? 0xffffff : aliases)<<8);
                break;
            }
            if (!g.submit->surfaceFenceProgress(k.first,k.middle,k.last,&sample)) break;
            if (sample.flags & 1u) { *status=7; break; }
            if (!i) {
                const bool changed=sample.recovery_epoch!=padRecoveryDrain.epoch;
                const bool check=changed || padRecoveryDrain.pending;
                if (changed) __atomic_fetch_add(opd2404_scanout_waits+5,1u,__ATOMIC_RELAXED);
                if (!padRecoveryDrain.ready(sample.recovery_epoch,sample.global_submitted,sample.global_retired)) {
                    *status=8;
                    break;
                }
                if (check) __atomic_fetch_add(opd2404_scanout_waits+6,1u,__ATOMIC_RELAXED);
            }
            if (!i) latest = sample.global_retired;
            for (unsigned ring = 0; ring < 2; ++ring) {
                const uint32_t f = sample.surf_target[ring];
                if (f && int32_t(f - latest) > 0) latest = f;
            }
            if (i + 1 == count) {
                *retired = sample.global_retired;
                *issued = int32_t(latest - *retired) > 0 ? latest : *retired;
                *status = int32_t(sample.global_submitted - *issued) > 0 ? 2u : 1u;
                if (mixed) *status |= 0x100u;
                ok = true;
            }
        }
    }
    IOLockUnlock(g.lock);
    return ok;
}
