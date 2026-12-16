// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included inside the board's NativeAdrenoGlobalImportIndex view.
// The GPU scheduler lock covers both the index and its proof cache.
pad_dpu::PageProof padCheckScanout(const PadDpuSurface &s, const uint64_t *ptes) const {
    if (degraded_ || !ptes || (live_imports_ && (!cells_ || !size_))) return pad_dpu::NoProof;
    if (padDpuProofs.contains(s.mapping)) return pad_dpu::Cached;
    const uint64_t expected=signatureHash({s.first,s.middle,s.last,uint64_t(s.pages)*4096});
    const size_t mask=size_-1;
    const auto proof=pad_dpu::checkSurfacePages(s,ptes,[&](uint64_t pfn) {
        if (!live_imports_) return pad_dpu::Disjoint;
        for (size_t i=home(pfn),n=0; n<size_; i=(i+1)&mask,++n) {
            const auto &cell=cells_[i];
            if (!cell.pfn_and_count) return pad_dpu::Disjoint;
            if (pfnOf(cell.pfn_and_count)!=pfn) continue;
            if (!cell.sig_hash) return pad_dpu::Mixed;
            return cell.sig_hash==expected ? pad_dpu::Disjoint : pad_dpu::DifferentExtent;
        }
        return pad_dpu::NoProof;
    });
    if (proof==pad_dpu::Disjoint) padDpuProofs.remember(s.mapping);
    return proof;
}
