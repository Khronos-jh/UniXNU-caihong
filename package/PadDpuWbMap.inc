// SPDX-License-Identifier: BSD-2-Clause-Patent
// Never turn a compositor slot into a DMA destination. Accept only
// a wired, kernel-owned buffer. The caller keeps it resident until
// the controller has drained and the invalidation has completed.
static constexpr size_t kDpuL3BaseWords = 3u * 512u; // after L1 + L2[0] + L2[1]

extern "C" uint32_t native_ufs_dpu_writeback(IOBufferMemoryDescriptor *memory)
{
    if (!gDpuTables || !gDpuLock || !gDpuCb) return 0;
    constexpr unsigned slot = 12;
    constexpr unsigned limit = kDpuSlotBytes / 4096;
    const uint64_t length = memory ? memory->getLength() : 0;
    if (memory && (!length || length > kDpuSlotBytes || (length & 16383))) return 0;
    uint64_t *l3 = gDpuTables + kDpuL3BaseWords + size_t(slot) * limit;
    constexpr uint64_t attrs = (3ull<<53) | (1u<<10) | (1u<<6) | 3u;
    const size_t tableBytes = size_t(kDpuSlotTables) * 4096u;
    // Build the entire new translation before publishing any writable PTE.
    auto *table = static_cast<uint64_t *>(IOMallocData(tableBytes));
    if (!table) return 0;
    bzero(table, tableBytes);
    for (unsigned i=0; i<length/4096; ++i) {
        IOByteCount n = 0;
        const auto pa=memory->getPhysicalSegment(i*4096,&n,kIOMemoryMapperNone);
        if (n < 4096 || !pa || (pa & 4095) || pa >= (1ull<<36)) {
            IOFreeData(table, tableBytes);
            return 0;
        }
        table[i] = pa | attrs;
    }
    IOLockLock(gDpuLock);
    memcpy(l3, table, tableBytes);
    dpuClean(l3, tableBytes);
    const bool synced = dpuTlbFlush(gDpuCb);
    gDpuSlotPages[slot] = uint32_t(length / 4096);
    IOLockUnlock(gDpuLock);
    IOFreeData(table, tableBytes);
    return synced ? kDpuWindow+slot*kDpuSlotBytes : 0;
}

// The display workloop owns the selected slot during the query. Never
// expose the writeback, PPS, scratch or firmware mappings to this check.
extern "C" const uint64_t *native_ufs_dpu_scanout_leaves(uint32_t iova)
{
    if (!gDpuTables || iova<kDpuWindow || (iova-kDpuWindow)%kDpuSlotBytes) return nullptr;
    const unsigned slot=(iova-kDpuWindow)/kDpuSlotBytes;
    if (slot>=kDpuSlots || slot==11 || slot==12 || slot==13 || slot==14) return nullptr;
    return gDpuTables + kDpuL3BaseWords + size_t(slot)*kDpuSlotTables*512u;
}

// Verify or re-arm the display SMMU context bank after a cold reset or power cycle.
extern "C" bool native_ufs_dpu_smmu_rearm(void)
{
    if (!gDpuSmmuBase || !gDpuCb || !gDpuTables || !gDpuL1Pa || !gDpuLock) return false;
    IOLockLock(gDpuLock);
    const uint32_t smr = read32(gDpuSmmuBase, 0x800 + gDpuSmrSlot * 4);
    const uint32_t s2cr = read32(gDpuSmmuBase, 0xc00 + gDpuSmrSlot * 4);
    const uint32_t sctlr = read32(gDpuCb, 0x0);
    const uint32_t ttbrLo = read32(gDpuCb, 0x20);
    bool ok = (smr == 0x80021c00u && (s2cr & 0x300ffu) == gDpuBank &&
               (sctlr & 1u) && ttbrLo == uint32_t(gDpuL1Pa));
    if (!ok) {
        write32(gDpuSmmuBase, 0x1800 + gDpuBank * 4, 1u);       // CBA2R: VA64
        write32(gDpuSmmuBase, 0x1000 + gDpuBank * 4, 1u << 16); // CBAR: S1_TRANS_S2BYPASS
        write32(gDpuSmmuBase, 0xc00 + gDpuSmrSlot * 4, gDpuBank);
        write32(gDpuSmmuBase, 0x800 + gDpuSmrSlot * 4, 0x80021c00u);
        write32(gDpuCb, 0x20, uint32_t(gDpuL1Pa));
        write32(gDpuCb, 0x24, uint32_t(gDpuL1Pa >> 32));
        write32(gDpuCb, 0x10, gDpuOutputSize | (7u << 15));
        write32(gDpuCb, 0x30, 32u | (1u << 23));
        write32(gDpuCb, 0x38, 0x44u);
        __asm__ volatile("dsb sy" ::: "memory");
        const uint32_t fsr = read32(gDpuCb, 0x58);
        if (fsr & (1u << 30)) write32(gDpuCb, 0x8, 1u);
        if (fsr & kDpuFaults) write32(gDpuCb, 0x58, fsr);
        (void)dpuTlbFlush(gDpuCb);
        write32(gDpuCb, 0x0, 1u | (1u << 5) | (1u << 6));
        __asm__ volatile("dsb sy; isb" ::: "memory");
        ok = (read32(gDpuCb, 0x0) & 1u) != 0u &&
             read32(gDpuCb, 0x20) == uint32_t(gDpuL1Pa);
        if (ok) ++gDpuTlbStats[2];
    }
    IOLockUnlock(gDpuLock);
    return ok;
}

extern "C" void native_ufs_dpu_smmu_info(uint32_t out[6])
{
    if (!out) return;
    out[0] = kDpuSlots;
    out[1] = kDpuSlotBytes;
    out[2] = gDpuColdBind ? 1u : 0u;
    out[3] = gDpuTlbStats[0]; // range TLBIVA count
    out[4] = gDpuTlbStats[1]; // full TLBIALL count
    out[5] = gDpuTlbStats[2]; // rearm count
}
