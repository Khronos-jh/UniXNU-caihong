// SPDX-License-Identifier: BSD-2-Clause-Patent
// Stage-1 tables for the SM8650 display SMMU domain (SID 0x1c00 mask 2).
// 20 x 64 MiB slots spanning 0x10000000..0x60000000 (L1[0] and L1[1]):
//   - slots 0..7   : internal CTL0 scanout (read-only)
//   - slots 8..11  : external CTL1 DP scanout / scratch (read-only)
//   - slot  12     : kernel-owned concurrent writeback destination (read-write)
//   - slot  13     : read-only DSC PPS DMA packet (single 4 KiB page)
//   - slots 14..19 : expanded internal CTL0 scanout pool (read-only)
// Keeps the firmware splash reservation (0xd5100000..0xd7c00000) identity-mapped
// in L1[3]. Supports both firmware-inherited and cold-bound (smrSlot, bank).
static_assert(kDpuSlots == 20 && kDpuSlotBytes == (64u << 20) && kDpuSlotTables == 32);
static_assert(uint64_t(kDpuWindow) + uint64_t(kDpuSlots) * kDpuSlotBytes <= 0x80000000ull);
constexpr unsigned kDpuL3StartPage = 3; // page 0 = L1, page 1 = L2[0], page 2 = L2[1]
constexpr uint32_t splash = 0xd5100000, splashEnd = 0xd7c00000;
constexpr uint32_t large = 1u << 21, splashAligned = splash & ~(large - 1);
constexpr unsigned splashBlocks = (splashEnd - splashAligned + large - 1) / large;
constexpr unsigned splashL2 = kDpuL3StartPage + kDpuSlots * kDpuSlotTables;
constexpr size_t bytes = (splashL2 + 1 + splashBlocks) * 4096;
const uint32_t groups = read32(smmu, 0x20) & 255, id1 = read32(smmu, 0x24);
const uint32_t id2 = read32(smmu, 0x28), outputSize = (id2 >> 4) & 15;
const uint32_t banks = id1 & 255;
const unsigned smrSlot = gDpuSmrSlot < groups ? gDpuSmrSlot : 4u;
if (!groups || groups > 128 || (id1 & (1u << 31)) || bank >= banks || outputSize > 5 ||
    !(id2 & (1u << 12)) || read32(smmu, 0x800 + smrSlot * 4) != 0x80021c00 ||
    (read32(smmu, 0xc00 + smrSlot * 4) & 0x300ff) != bank ||
    !(read32(smmu, 0x1800 + bank * 4) & 1) ||
    (oldSctlr & 1u) || (read32(cb, 0x58) & kDpuFaults)) {
    native_ufs_dpu_state = 0xdead0010; return;
}
for (unsigned i = 0; i < groups; ++i) {
    if (i == smrSlot) continue;
    const uint32_t smr = read32(smmu, 0x800 + i * 4), route = read32(smmu, 0xc00 + i * 4);
    if (!(smr & (1u << 31))) continue;
    const uint32_t compare = ~(smr >> 16) & 0x7fff;
    if (((route & 0x300ff) == bank) || !((smr ^ 0x1c00) & compare) || !((smr ^ 0x1c02) & compare)) {
        native_ufs_dpu_state = 0xdead0011; return;
    }
}
IOBufferMemoryDescriptor *tables = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
    static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryMapperNone),
    bytes, 16384);
if (!tables) { native_ufs_dpu_state = 0xdead0002; return; }
uint64_t *l1 = static_cast<uint64_t *>(tables->getBytesNoCopy());
auto page = [&](unsigned index) -> uint64_t {
    IOByteCount length = 0;
    const uint64_t pa = tables->getPhysicalSegment(index * 4096, &length, kIOMemoryMapperNone);
    return length >= 4096 && !(pa & 4095) && pa < (1ull << 36) ? pa : 0;
};
bool valid = l1 != nullptr;
for (unsigned i = 0; valid && i < bytes / 4096; ++i) valid = page(i) != 0;
gDpuLock = valid ? IOLockAlloc() : nullptr;
if (!gDpuLock) { tables->release(); native_ufs_dpu_state = 0xdead0012; return; }
bzero(l1, bytes);
const uint64_t pa = page(0);
l1[0] = page(1) | 3;
l1[1] = page(2) | 3;
for (unsigned i = 0; i < kDpuSlots * kDpuSlotTables; ++i) {
    const uint32_t va = kDpuWindow + i * large;
    const unsigned l1Idx = va >> 30;
    const unsigned l2Idx = (va >> 21) & 511u;
    l1[(1u + l1Idx) * 512u + l2Idx] = page(kDpuL3StartPage + i) | 3;
}
l1[splash >> 30] = page(splashL2) | 3;
uint64_t *identity = l1 + 512 * splashL2;
for (unsigned i = 0; i < splashBlocks; ++i) {
    const unsigned index = splashL2 + 1 + i;
    identity[((splashAligned >> 21) & 511) + i] = page(index) | 3;
    for (unsigned j = 0; j < 512; ++j) {
        const uint64_t phys = splashAligned + uint64_t(i) * large + j * 4096;
        if (phys >= splash && phys < splashEnd)
            l1[index * 512 + j] = phys | (3ull << 53) | (1u << 10) | (3u << 6) | 3;
    }
}
gDpuSmmuBase = smmu;
gDpuBank = bank;
gDpuSmrSlot = smrSlot;
gDpuL1Pa = pa;
gDpuOutputSize = outputSize;
