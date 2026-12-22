// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included by this board's build of ShengUfs, after the unchanged transport.
static constexpr uint64_t kPadBootBlocks = 262144;
static constexpr uint64_t kPadRootBlocks = 4456448;
static constexpr uint64_t kPadMinDataBlocks = 21495808;
static constexpr uint64_t kPadDataLast = 123785983;

// Zero-copy pipelined PRD DMA path directly from IOMemoryDescriptor physical segments.
// Returns blocks completed (> 0) on success, 0 if the buffer cannot use zero-copy
// (caller falls back to bounce), or -1 on hardware I/O error.
extern "C" vm_offset_t phystokv (uint64_t pa);
extern "C" boolean_t pmap_valid_address (uint64_t physical);
extern "C" volatile int opd2404_ufs_zerocopy_enable = 1;
extern "C" volatile int opd2404_ufs_coherent_enable = 0;
extern "C" volatile int opd2404_ufs_coherent_probed = 0;
extern "C" volatile int opd2404_ufs_async_enable = 1;
extern "C" volatile int opd2404_ufs_unmap_enable = 1;
extern "C" volatile uint64_t opd2404_ufs_pipe_waves = 0;
extern "C" volatile uint64_t opd2404_ufs_pipe_cmds = 0;
extern "C" volatile uint64_t opd2404_ufs_async_ops = 0;
extern "C" volatile uint64_t opd2404_ufs_async_errs = 0;
extern "C" volatile uint64_t opd2404_ufs_async_rescues = 0;
extern "C" volatile uint64_t opd2404_ufs_fua_ops = 0;
extern "C" volatile uint64_t opd2404_ufs_unmap_ops = 0;
extern "C" volatile uint64_t opd2404_ufs_unmap_extents = 0;
extern "C" volatile uint64_t opd2404_ufs_unmap_blocks = 0;
extern "C" volatile uint64_t opd2404_ufs_unmap_errs = 0;
static volatile uint64_t gPadUfsLastIoTick = 0;
// Per-slot PRD tables in static BSS (32 KiB) so dataIo() uses < 300 bytes of kernel stack
// inside deep APFS -> IOBlockStorageDriver call chains (prevents 16 KiB stack overflow).
static UfsPrd gPadSlotPrds[kSlots][kMaxPrds];

static void padCacheCleanOnly (const void *start, size_t length)
{
  uintptr_t address = reinterpret_cast<uintptr_t> (start) & ~uintptr_t (63);
  uintptr_t end = reinterpret_cast<uintptr_t> (start) + length;
  for (; address < end; address += 64) {
    __asm__ volatile ("dc cvac, %0" :: "r" (address) : "memory");
  }
  __asm__ volatile ("dsb sy" ::: "memory");
}

static bool padCacheOpPhysical (uint64_t pa, uint32_t bytes, unsigned op)
{
  // op: 0 = CIVAC (read pre-DMA), 1 = IVAC (read post-DMA), 2 = CVAC (write pre-DMA)
  uint64_t at = pa;
  uint32_t rem = bytes;
  while (rem) {
    const uint32_t pageOff = static_cast<uint32_t> (at & 16383ULL);
    uint32_t chunk = 16384U - pageOff;
    if (chunk > rem) chunk = rem;
    if (!pmap_valid_address (at)) return false;
    const uintptr_t kv = phystokv (at);
    if (!kv) return false;
    if (op == 1) {
      cacheInvalidate (reinterpret_cast<const void *> (kv), chunk);
    } else if (op == 2) {
      padCacheCleanOnly (reinterpret_cast<const void *> (kv), chunk);
    } else {
      cacheCivac (reinterpret_cast<const void *> (kv), chunk);
    }
    at += chunk;
    rem -= chunk;
  }
  return true;
}

static bool padBuildBufferPrds (IOMemoryDescriptor *buffer, uint64_t offset, uint64_t totalBytes,
                                bool needPhysValid, UfsPrd *prd, unsigned *outCount)
{
  unsigned count = 0;
  for (uint64_t at = 0; at < totalBytes; ) {
    IOByteCount segLen = 0;
    const addr64_t phys = buffer->getPhysicalSegment (offset + at, &segLen, kIOMemoryMapperNone);
    if (!phys || (phys & 4095) || segLen < 4096 || phys >= gDmaLimit) return false;
    uint64_t avail = totalBytes - at;
    if (segLen < avail) avail = segLen;
    if (gDmaLimit - phys < avail) avail = gDmaLimit - phys;
    avail &= ~4095ULL;
    if (!avail) return false;
    uint64_t cur = phys;
    uint64_t rem = avail;
    while (rem) {
      const uint32_t piece = static_cast<uint32_t> (rem > kPrdMax ? kPrdMax : rem);
      if (needPhysValid) {
        for (uint32_t off = 0; off < piece; ) {
          const uint32_t pageOff = static_cast<uint32_t> ((cur + off) & 16383ULL);
          uint32_t step = 16384U - pageOff;
          if (step > piece - off) step = piece - off;
          if (!pmap_valid_address (cur + off) || !phystokv (cur + off)) return false;
          off += step;
        }
      }
      if (count && prd[count - 1].addr + prd[count - 1].bytes == cur &&
          prd[count - 1].bytes + piece <= kPrdMax) {
        prd[count - 1].bytes += piece;
      } else {
        if (count == kMaxPrds) return false;
        prd[count].addr = cur;
        prd[count].bytes = piece;
        ++count;
      }
      cur += piece;
      rem -= piece;
    }
    at += avail;
  }
  if (!count) return false;
  *outCount = count;
  return true;
}

static bool padSlotTryTake (UfsSlot *out, uint32_t busyCap)
{
  if (gHostPanic || !gSlotLock) return false;
  IOLockLock (gSlotLock);
  if (!gSlotFree || gSlotsBusy >= busyCap) {
    IOLockUnlock (gSlotLock);
    return false;
  }
  const unsigned index = static_cast<unsigned> (__builtin_ctz (gSlotFree));
  gSlotFree &= ~(1U << index);
  if (++gSlotsBusy > gSlotsPeak) gSlotsPeak = gSlotsBusy;
  IOLockUnlock (gSlotLock);
  *out = ufsSlot (index);
  return true;
}

// Generous SCSI timeouts matching Linux ufshcd flash-GC headroom (prevents
// false transport poison during high-temperature UFS 4.0 NAND GC / SLC flush).
static constexpr uint32_t kPadReadTimeoutUs = 10000000U;
static constexpr uint32_t kPadWriteTimeoutUs = 15000000U;

static int padDataDirectIoSingle (IOMemoryDescriptor *buffer, uint64_t offset, uint64_t rel, uint32_t blocks,
                                  bool write, bool fua = false, const PadSlotCrypto *crypto = nullptr)
{
  if (!gHost.ready || !gZeroCopy || !__atomic_load_n (&opd2404_ufs_zerocopy_enable, __ATOMIC_ACQUIRE) ||
      !gStoreRegionBlocks || !blocks || blocks > kXferMax / 4096 ||
      rel >= gStoreRegionBlocks || blocks > gStoreRegionBlocks - rel) return 0;
  const uint64_t lba = gStoreRegionFirst + rel;
  if (lba > 0xffffffffULL - (blocks - 1)) return 0;
  const bool coherent = __atomic_load_n (&opd2404_ufs_coherent_enable, __ATOMIC_ACQUIRE) != 0;
  const uint64_t totalBytes = static_cast<uint64_t> (blocks) * 4096ULL;

  bool pooled;
  const UfsSlot slot = hostSlotTake (&pooled);
  UfsPrd *prd = gPadSlotPrds[slot.index];
  unsigned count = 0;
  if (!padBuildBufferPrds (buffer, offset, totalBytes, !coherent, prd, &count)) {
    hostSlotGive (slot, pooled);
    return 0;
  }

  const uint64_t t0 = mach_absolute_time ();
  __atomic_store_n (&gPadUfsLastIoTick, t0, __ATOMIC_RELAXED);
  if (coherent) {
    if (write) __asm__ volatile ("dsb ishst" ::: "memory");
  } else {
    for (unsigned i = 0; i < count; ++i) {
      if (!padCacheOpPhysical (prd[i].addr, prd[i].bytes, write ? 2U : 0U)) {
        hostSlotGive (slot, pooled);
        return 0;
      }
    }
  }
  gRootDiagnostic.lba = lba;
  __atomic_fetch_add (&gDirectCommands, 1, __ATOMIC_RELAXED);
  if (write && fua) __atomic_fetch_add (&opd2404_ufs_fua_ops, 1, __ATOMIC_RELAXED);
  if (crypto && crypto->enabled) {
    gPadSlotCrypto[slot.index] = *crypto;
  }
  uint8_t cdb[10] = { uint8_t (write ? 0x2a : 0x28), uint8_t (write && fua ? 0x08 : 0),
                      uint8_t (lba >> 24), uint8_t (lba >> 16), uint8_t (lba >> 8), uint8_t (lba),
                      0, uint8_t (blocks >> 8), uint8_t (blocks), 0 };
  uint32_t scsi = 0;
  IOReturn status;
  for (unsigned attempt = 0;; ++attempt) {
    status = hostScsiDir (slot, 0, cdb, 10, write ? 1U : 2U, static_cast<uint32_t> (totalBytes),
                          write ? kPadWriteTimeoutUs : kPadReadTimeoutUs, &scsi, prd, count, kUfsExternalCache);
    if (!hostRetryable (status, scsi, attempt)) break;
  }
  gPadSlotCrypto[slot.index].enabled = false;
  if (!write && status == kIOReturnSuccess) {
    if (coherent) {
      __asm__ volatile ("dsb ish" ::: "memory");
    } else {
      for (unsigned i = 0; i < count; ++i) {
        padCacheOpPhysical (prd[i].addr, prd[i].bytes, 1U);
      }
    }
  }
  hostSlotGive (slot, pooled);
  storeAccount (write ? &native_ufs_store_wr_ops : &native_ufs_store_rd_ops,
                write ? &native_ufs_store_wr_ticks : &native_ufs_store_rd_ticks, t0, write ? 'w' : 'r', blocks);
  return status == kIOReturnSuccess ? static_cast<int> (blocks) : -1;
}

// Multi-slot pipelined zero-copy transfer for requests > 256 KiB: splits into 256 KiB chunks
// and issues up to 4 concurrent UFS slots in parallel using non-blocking padSlotTryTake()
// for extra slots (deadlock-free) and per-slot BSS PRD tables (tiny ~200 B stack frame).
static int padDataDirectIo (IOMemoryDescriptor *buffer, uint64_t offset, uint64_t rel, uint64_t totalBlocks,
                            bool write, bool fua = false, const PadSlotCrypto *crypto = nullptr)
{
  if (!gHost.ready || !gZeroCopy || !__atomic_load_n (&opd2404_ufs_zerocopy_enable, __ATOMIC_ACQUIRE) ||
      !gStoreRegionBlocks || !totalBlocks || rel >= gStoreRegionBlocks || totalBlocks > gStoreRegionBlocks - rel) {
    return 0;
  }
  constexpr uint32_t kPipeChunkBlocks = 64;   // 256 KiB per pipelined UFS command
  constexpr unsigned kMaxPipe = 4;            // up to 4 concurrent slots (1 MiB wave)
  if (totalBlocks <= kPipeChunkBlocks) {
    return padDataDirectIoSingle (buffer, offset, rel, static_cast<uint32_t> (totalBlocks), write, fua, crypto);
  }
  const bool coherent = __atomic_load_n (&opd2404_ufs_coherent_enable, __ATOMIC_ACQUIRE) != 0;
  unsigned wanted = static_cast<unsigned> ((totalBlocks + kPipeChunkBlocks - 1) / kPipeChunkBlocks);
  if (wanted > kMaxPipe) wanted = kMaxPipe;

  struct PipeCmd {
    unsigned prdCount;
    uint32_t blocks;
    uint64_t lba;
    uint32_t bytes;
    UfsSlot slot;
    bool pooled;
    bool issued;
    uint64_t deadline;
  };
  PipeCmd cmds[kMaxPipe];

  // Acquire slot 0 (blocking) and up to wanted-1 extra slots (non-blocking -> zero deadlock risk).
  // Cap pipelining depth (16 for reads, 12 for writes) so heavy APFS write bursts cannot fill
  // all 32 slots and starve system reads or amplify NAND GC tail latency.
  const uint32_t pipeBusyCap = write ? 12U : 16U;
  cmds[0].slot = hostSlotTake (&cmds[0].pooled);
  cmds[0].issued = false;
  unsigned acquired = 1;
  for (unsigned i = 1; i < wanted; ++i) {
    if (padSlotTryTake (&cmds[i].slot, pipeBusyCap)) {
      cmds[i].pooled = true;
      cmds[i].issued = false;
      ++acquired;
    } else {
      break;
    }
  }

  unsigned active = 0;
  uint64_t curOff = offset;
  uint64_t curRel = rel;
  uint64_t remBlocks = totalBlocks;
  for (unsigned i = 0; i < acquired && remBlocks; ++i) {
    const uint32_t blk = remBlocks > kPipeChunkBlocks ? kPipeChunkBlocks : static_cast<uint32_t> (remBlocks);
    const uint64_t lba = gStoreRegionFirst + curRel;
    if (lba > 0xffffffffULL - (blk - 1)) break;
    const uint32_t bytes = blk * 4096U;
    unsigned prdCount = 0;
    if (!padBuildBufferPrds (buffer, curOff, bytes, !coherent, gPadSlotPrds[cmds[i].slot.index], &prdCount)) break;
    cmds[i].prdCount = prdCount;
    cmds[i].blocks = blk;
    cmds[i].lba = lba;
    cmds[i].bytes = bytes;
    cmds[i].deadline = 0;
    ++active;
    curOff += bytes;
    curRel += blk;
    remBlocks -= blk;
  }
  for (unsigned i = active; i < acquired; ++i) {
    hostSlotGive (cmds[i].slot, cmds[i].pooled);
  }
  if (!active) return 0;

  const uint64_t t0 = mach_absolute_time ();
  __atomic_store_n (&gPadUfsLastIoTick, t0, __ATOMIC_RELAXED);
  uint32_t totalDoneBlocks = 0;
  if (coherent) {
    if (write) __asm__ volatile ("dsb ishst" ::: "memory");
  } else {
    for (unsigned i = 0; i < active; ++i) {
      UfsPrd *prd = gPadSlotPrds[cmds[i].slot.index];
      for (unsigned p = 0; p < cmds[i].prdCount; ++p) {
        if (!padCacheOpPhysical (prd[p].addr, prd[p].bytes, write ? 2U : 0U)) {
          for (unsigned j = 0; j < active; ++j) hostSlotGive (cmds[j].slot, cmds[j].pooled);
          return 0;
        }
      }
    }
  }

  // Phase 1: issue all active slots back-to-back to saturate UFS multi-die parallelism.
  IOReturn overall = kIOReturnSuccess;
  uint64_t chunkBlockOff = 0;
  for (unsigned i = 0; i < active; ++i) {
    UfsPrd *prd = gPadSlotPrds[cmds[i].slot.index];
    if (crypto && crypto->enabled) {
      gPadSlotCrypto[cmds[i].slot.index] = { true, crypto->keyslot, crypto->dun + chunkBlockOff };
    }
    chunkBlockOff += cmds[i].blocks;
    uint8_t cdb[10] = { uint8_t (write ? 0x2a : 0x28), uint8_t (write && fua ? 0x08 : 0),
                        uint8_t (cmds[i].lba >> 24), uint8_t (cmds[i].lba >> 16),
                        uint8_t (cmds[i].lba >> 8), uint8_t (cmds[i].lba),
                        0, uint8_t (cmds[i].blocks >> 8), uint8_t (cmds[i].blocks), 0 };
    uint32_t scsi = 0;
    IOReturn st = hostScsiIssue (cmds[i].slot, 0, cdb, 10, write ? 1U : 2U, cmds[i].bytes,
                                 write ? kPadWriteTimeoutUs : kPadReadTimeoutUs, &cmds[i].deadline, &scsi,
                                 prd, cmds[i].prdCount, kUfsExternalCache);
    if (st == kIOReturnSuccess) {
      cmds[i].issued = true;
      __atomic_fetch_add (&gDirectCommands, 1, __ATOMIC_RELAXED);
      if (write && fua) __atomic_fetch_add (&opd2404_ufs_fua_ops, 1, __ATOMIC_RELAXED);
    } else {
      gPadSlotCrypto[cmds[i].slot.index].enabled = false;
      overall = st;
      break;
    }
  }

  // Phase 2: await EVERY issued slot (even on partial failure so no doorbell leaks), retry if BUSY.
  for (unsigned i = 0; i < active; ++i) {
    if (!cmds[i].issued) continue;
    UfsPrd *prd = gPadSlotPrds[cmds[i].slot.index];
    uint32_t scsi = 0;
    IOReturn st = hostScsiAwait (cmds[i].slot, 0, cmds[i].bytes, cmds[i].deadline, &scsi,
                                 kUfsExternalCache, write ? 1U : 2U);
    if (st != kIOReturnSuccess) {
      uint8_t cdb[10] = { uint8_t (write ? 0x2a : 0x28), uint8_t (write && fua ? 0x08 : 0),
                          uint8_t (cmds[i].lba >> 24), uint8_t (cmds[i].lba >> 16),
                          uint8_t (cmds[i].lba >> 8), uint8_t (cmds[i].lba),
                          0, uint8_t (cmds[i].blocks >> 8), uint8_t (cmds[i].blocks), 0 };
      for (unsigned attempt = 0; hostRetryable (st, scsi, attempt); ++attempt) {
        st = hostScsiDir (cmds[i].slot, 0, cdb, 10, write ? 1U : 2U, cmds[i].bytes,
                          write ? kPadWriteTimeoutUs : kPadReadTimeoutUs, &scsi,
                          prd, cmds[i].prdCount, kUfsExternalCache);
      }
    }
    if (st == kIOReturnSuccess) {
      if (!write && !coherent) {
        for (unsigned p = 0; p < cmds[i].prdCount; ++p) {
          padCacheOpPhysical (prd[p].addr, prd[p].bytes, 1U);
        }
      }
      totalDoneBlocks += cmds[i].blocks;
    } else if (overall == kIOReturnSuccess) {
      overall = st;
    }
  }
  if (!write && coherent && overall == kIOReturnSuccess) {
    __asm__ volatile ("dsb ish" ::: "memory");
  }
  for (unsigned i = 0; i < active; ++i) {
    gPadSlotCrypto[cmds[i].slot.index].enabled = false;
    hostSlotGive (cmds[i].slot, cmds[i].pooled);
  }
  if (active > 1) {
    __atomic_fetch_add (&opd2404_ufs_pipe_waves, 1, __ATOMIC_RELAXED);
    __atomic_fetch_add (&opd2404_ufs_pipe_cmds, active, __ATOMIC_RELAXED);
  }
  storeAccount (write ? &native_ufs_store_wr_ops : &native_ufs_store_rd_ops,
                write ? &native_ufs_store_wr_ticks : &native_ufs_store_rd_ticks,
                t0, write ? 'w' : 'r', totalDoneBlocks);
  return overall == kIOReturnSuccess ? static_cast<int> (totalDoneBlocks) : -1;
}

// Read-only hardware IO-coherence proof on SM8650 UFS (stock FDT declares `dma-coherent` on 1d84000.ufshc).
// Reads immutable LUN 0 LBA 1 ("EFI PART") into dirty CPU L1 lines WITHOUT DC CIVAC or DC IVAC across
// 3 distinct fill patterns; enables coherent fast path ONLY if all 3 x 4096 bytes match byte-for-byte.
static void padProbeUfsCoherence (void)
{
  uint8_t *ref = static_cast<uint8_t *> (IOMalloc (4096));
  if (!ref) return;
  if (hostRead4k (0, 1, 1, ref) != kIOReturnSuccess || memcmp (ref, "EFI PART", 8) != 0) {
    IOFree (ref, 4096);
    opd2404_ufs_coherent_probed = -2;
    return;
  }
  IOBufferMemoryDescriptor *dma = IOBufferMemoryDescriptor::inTaskWithOptions (
    kernel_task, static_cast<IOOptionBits> (kIODirectionInOut) | static_cast<IOOptionBits> (kIOMemoryPhysicallyContiguous) |
    static_cast<IOOptionBits> (kIOMemoryMapperNone), 4096, 4096);
  if (!dma) {
    IOFree (ref, 4096);
    opd2404_ufs_coherent_probed = -3;
    return;
  }
  uint8_t *probe = static_cast<uint8_t *> (dma->getBytesNoCopy ());
  IOByteCount segLen = 0;
  const uint64_t phys = dma->getPhysicalSegment (0, &segLen, kIOMemoryMapperNone);
  bool ok = (probe && phys && !(phys & 4095) && segLen >= 4096 && phys < gDmaLimit);
  const uint8_t fills[3] = { 0x5A, 0xA5, 0x3C };
  for (unsigned r = 0; ok && r < 3; ++r) {
    // Dirty every 64-byte cache line in CPU L1 without cleaning to RAM.
    memset (probe, fills[r], 4096);
    __asm__ volatile ("dsb ishst" ::: "memory");
    UfsPrd prd = { phys, 4096U };
    bool pooled = false;
    const UfsSlot slot = hostSlotTake (&pooled);
    uint8_t cdb[10] = { 0x28, 0, 0, 0, 0, 1, 0, 0, 1, 0 };
    uint32_t scsi = 0;
    const IOReturn st = hostScsiDir (slot, 0, cdb, 10, 2U, 4096U, 1000000U, &scsi,
                                     &prd, 1U, kUfsExternalCache);
    hostSlotGive (slot, pooled);
    __asm__ volatile ("dsb ish" ::: "memory");
    if (st != kIOReturnSuccess || memcmp (probe, ref, 4096) != 0) {
      ok = false;
    }
  }
  dma->release ();
  IOFree (ref, 4096);
  opd2404_ufs_coherent_probed = ok ? 1 : -1;
  if (ok) {
    __atomic_store_n (&opd2404_ufs_coherent_enable, 1, __ATOMIC_RELEASE);
  }
}

// ---- Generalized pooled-slot UFS Query Engine (JESD220F) --------------------------------------------------------
// Supports READ DESCRIPTOR (0x01), READ ATTRIBUTE (0x03), WRITE ATTRIBUTE (0x04),
// READ FLAG (0x05), SET FLAG (0x06), and CLEAR FLAG (0x07) concurrently with normal I/O.
static IOReturn padUfsQuery (uint8_t queryFunc, uint8_t opcode, uint8_t idn, uint8_t index, uint8_t selector,
                             uint32_t *valInOut, uint8_t *descBuf, uint16_t descLen, uint16_t *descOutLen,
                             uint8_t *respCodeOut = nullptr)
{
  if (!gHost.ready || gHost.poisoned || gHostPanic) return kIOReturnNotReady;
  if (descLen > 255) descLen = 255;
  bool pooled = false;
  const UfsSlot slot = hostSlotTake (&pooled);
  if (!hostClearUcd (slot)) {
    hostSlotGive (slot, pooled);
    return kIOReturnNotReady;
  }
  const uint8_t tag = static_cast<uint8_t> (slot.entry);
  uint8_t *ucd = slot.ucd;
  ucd[0] = 0x16;                        // QUERY REQUEST
  ucd[3] = tag;
  ucd[5] = queryFunc;                   // 0x01 standard read, 0x81 standard write
  ucd[12] = opcode;
  ucd[13] = idn;
  ucd[14] = index;
  ucd[15] = selector;
  if (opcode == 0x01) {                 // READ DESCRIPTOR
    ucd[18] = static_cast<uint8_t> (descLen >> 8);
    ucd[19] = static_cast<uint8_t> (descLen & 0xff);
  } else if (opcode == 0x04 && valInOut) { // WRITE ATTRIBUTE
    putBe32 (ucd + 20, *valInOut);
  }
  uint32_t ocs = 0xf;
  IOReturn status = hostSubmit (slot, 0, 0, 1000000, &ocs);
  if (status != kIOReturnSuccess) {
    hostSlotGive (slot, pooled);
    return status;
  }
  status = hostResponseHeader (slot, 0x36, 0, tag);
  if (status != kIOReturnSuccess) {
    hostSlotGive (slot, pooled);
    return status;
  }
  const uint8_t *rsp = ucd + kRspOffset;
  const uint8_t qresp = rsp[6];
  if (respCodeOut) *respCodeOut = qresp;
  if (qresp != 0) {
    // Non-zero Query Response (e.g. parameter not readable/writable) is a soft error; do NOT poison transport.
    hostSlotGive (slot, pooled);
    return kIOReturnError;
  }
  if (rsp[12] != opcode || rsp[13] != idn) {
    hostSlotGive (slot, pooled);
    return kIOReturnError;
  }
  if (opcode == 0x01) {
    const uint16_t segLen = static_cast<uint16_t> ((uint16_t (rsp[10]) << 8) | rsp[11]);
    const uint16_t copyLen = segLen < descLen ? segLen : descLen;
    if (descBuf && copyLen) memcpy (descBuf, rsp + 32, copyLen);
    if (descOutLen) *descOutLen = copyLen;
  } else if (opcode == 0x03 || opcode == 0x04) {
    if (valInOut) *valInOut = loadBe32 (rsp + 20);
  } else if (opcode == 0x05 || opcode == 0x06 || opcode == 0x07) {
    if (valInOut) *valInOut = rsp[23];
  }
  hostSlotGive (slot, pooled);
  return kIOReturnSuccess;
}

// ---- UFS 4.0 WriteBooster (SLC Cache + Explicit Idle Flush) -----------------------------------------------------
struct PadUfsWbState {
  bool probed;
  bool supported;
  bool enabled;
  bool flushActive;
  bool flusherStarted;
  uint8_t wbType;             // 0 = LU-dedicated, 1 = shared
  uint8_t preserveUserSpace;
  uint8_t lun0ProvType;       // Unit Descriptor 0x17: 0x02=TPRZ, 0x03=thin
  uint8_t availPct10;         // 0..10 (10% increments)
  uint8_t lifetimeEst;        // 1..10 normal, >=11 exhausted
  uint8_t flushStatus;        // 0=idle, 1=in progress, 2=stopped, 3=completed
  uint8_t lastQresp;
  uint32_t extFeatures;
  uint32_t allocUnits;
  uint32_t curBufUnits;
  uint32_t auSizeMiB;         // Allocation Unit size in MiB (from Geometry Descriptor)
  uint64_t flushStarts;
  uint64_t flushStops;
  uint64_t pollTicks;
};
static PadUfsWbState gPadWb = {};

static void padUfsWbSampleLive (void)
{
  if (!gHost.ready || gHost.poisoned || gHostPanic || !gPadWb.supported) return;
  const uint8_t idx = 0; // Shared WB uses 0; LU-dedicated LUN 0 also uses 0
  uint32_t v = 0;
  if (padUfsQuery (0x01, 0x03, 0x1c, idx, 0, &v, nullptr, 0, nullptr) == kIOReturnSuccess)
    gPadWb.flushStatus = static_cast<uint8_t> (v & 0xff);
  if (padUfsQuery (0x01, 0x03, 0x1d, idx, 0, &v, nullptr, 0, nullptr) == kIOReturnSuccess)
    gPadWb.availPct10 = static_cast<uint8_t> (v & 0xff);
  if (padUfsQuery (0x01, 0x03, 0x1e, idx, 0, &v, nullptr, 0, nullptr) == kIOReturnSuccess)
    gPadWb.lifetimeEst = static_cast<uint8_t> (v & 0xff);
  if (padUfsQuery (0x01, 0x03, 0x1f, idx, 0, &v, nullptr, 0, nullptr) == kIOReturnSuccess)
    gPadWb.curBufUnits = v;
}

static void padUfsWbFlusherThread (void *, wait_result_t)
{
  // Stock OPD2404 FDT sets qcom,broken-ahit-wa (no Auto-Hibern8), so explicitly drive
  // fWriteBoosterBufferFlushEn (0x0F) during host idle when SLC headroom drops <= 40%.
  for (;;) {
    IOSleep (5000);
    if (!gHost.ready || gHost.poisoned || gHostPanic || !gPadWb.enabled) continue;
    ++gPadWb.pollTicks;
    padUfsWbSampleLive ();
    if (gPadWb.lifetimeEst >= 0x0b) {
      uint32_t v = 0;
      if (gPadWb.flushActive) {
        (void) padUfsQuery (0x81, 0x07, 0x0f, 0, 0, &v, nullptr, 0, nullptr);
        gPadWb.flushActive = false;
      }
      (void) padUfsQuery (0x81, 0x07, 0x0e, 0, 0, &v, nullptr, 0, nullptr);
      gPadWb.enabled = false;
      continue;
    }
    const uint64_t now = mach_absolute_time ();
    const uint64_t last = __atomic_load_n (&gPadUfsLastIoTick, __ATOMIC_RELAXED);
    uint64_t idleNs = 0;
    if (now > last) absolutetime_to_nanoseconds (now - last, &idleNs);
    const uint64_t idleMs = idleNs / 1000000ULL;
    const bool busIdle = (__atomic_load_n (&gSlotsBusy, __ATOMIC_RELAXED) == 0U);
    if (!gPadWb.flushActive) {
      if (gPadWb.availPct10 <= 4U && idleMs >= 1000ULL && busIdle) {
        uint32_t v = 0;
        if (padUfsQuery (0x81, 0x06, 0x0f, 0, 0, &v, nullptr, 0, nullptr) == kIOReturnSuccess) {
          gPadWb.flushActive = true;
          ++gPadWb.flushStarts;
        }
      }
    } else {
      if (gPadWb.availPct10 >= 8U || gPadWb.flushStatus == 3U || !busIdle || idleMs < 500ULL) {
        uint32_t v = 0;
        if (padUfsQuery (0x81, 0x07, 0x0f, 0, 0, &v, nullptr, 0, nullptr) == kIOReturnSuccess) {
          gPadWb.flushActive = false;
          ++gPadWb.flushStops;
        }
      }
    }
  }
}

static void padUfsWbInit (void)
{
  if (gPadWb.probed) return;
  gPadWb.probed = true;
  uint32_t wbArg = 1;
  PE_parse_boot_argn ("opd2404-ufs-wb", &wbArg, sizeof (wbArg));
  uint32_t unmapArg = 1;
  if (PE_parse_boot_argn ("opd2404-ufs-unmap", &unmapArg, sizeof (unmapArg))) {
    __atomic_store_n (&opd2404_ufs_unmap_enable, unmapArg ? 1 : 0, __ATOMIC_RELEASE);
  }
  uint8_t desc[128] = {};
  uint16_t descLen = 0;
  uint8_t qresp = 0;
  // 1. Read Device Descriptor (idn=0x00, 0x59 bytes on UFS 3.1/4.0).
  if (padUfsQuery (0x01, 0x01, 0x00, 0, 0, nullptr, desc, 0x59, &descLen, &qresp) == kIOReturnSuccess &&
      descLen >= 0x59) {
    gPadWb.extFeatures = loadBe32 (desc + 0x4f);
    gPadWb.preserveUserSpace = desc[0x53];
    gPadWb.wbType = desc[0x54];
    gPadWb.allocUnits = loadBe32 (desc + 0x55);
    gPadWb.supported = (gPadWb.extFeatures & (1U << 8)) != 0;
  } else {
    gPadWb.lastQresp = qresp;
  }
  // 2. Read LUN 0 Unit Descriptor (idn=0x02, idx=0) for bProvisioningType (0x17) and LU WB alloc units (0x29).
  uint8_t unitDesc[64] = {};
  uint16_t unitLen = 0;
  if (padUfsQuery (0x01, 0x01, 0x02, 0, 0, nullptr, unitDesc, 0x2d, &unitLen) == kIOReturnSuccess &&
      unitLen >= 0x18) {
    gPadWb.lun0ProvType = unitDesc[0x17];
    if (gPadWb.wbType == 0 && unitLen >= 0x2d && !gPadWb.allocUnits) {
      gPadWb.allocUnits = loadBe32 (unitDesc + 0x29);
    }
  }
  // 3. Read Geometry Descriptor (idn=0x07) for dSegmentSize (0x0d, 512B units) & bAllocationUnitSize (0x11).
  uint8_t geoDesc[64] = {};
  uint16_t geoLen = 0;
  if (padUfsQuery (0x01, 0x01, 0x07, 0, 0, nullptr, geoDesc, 0x20, &geoLen) == kIOReturnSuccess &&
      geoLen >= 0x12) {
    const uint32_t segSize512 = loadBe32 (geoDesc + 0x0d);
    const uint32_t auSegs = geoDesc[0x11];
    if (segSize512 && auSegs) {
      gPadWb.auSizeMiB = static_cast<uint32_t> ((static_cast<uint64_t> (segSize512) * auSegs) >> 11);
    }
  }
  if (!gPadWb.supported) return;
  padUfsWbSampleLive ();
  if (!wbArg || gPadWb.lifetimeEst >= 0x0b || (!gPadWb.allocUnits && !gPadWb.curBufUnits)) return;
  uint32_t flagVal = 0;
  if (padUfsQuery (0x81, 0x06, 0x0e, 0, 0, &flagVal, nullptr, 0, nullptr, &qresp) == kIOReturnSuccess) {
    (void) padUfsQuery (0x81, 0x06, 0x10, 0, 0, &flagVal, nullptr, 0, nullptr); // FlushDuringHibernate
    uint32_t verifyEn = 0;
    if (padUfsQuery (0x01, 0x05, 0x0e, 0, 0, &verifyEn, nullptr, 0, nullptr) == kIOReturnSuccess && verifyEn) {
      gPadWb.enabled = true;
      thread_t th = nullptr;
      if (kernel_thread_start (padUfsWbFlusherThread, nullptr, &th) == KERN_SUCCESS) {
        gPadWb.flusherStarted = true;
        thread_deallocate (th);
      }
    }
  } else {
    gPadWb.lastQresp = qresp;
  }
}

extern "C" unsigned opd2404_ufs_wb_report (char *out, size_t size)
{
  if (!out || !size) return 0;
  padUfsWbSampleLive ();
  const uint64_t totalMiB = static_cast<uint64_t> (gPadWb.allocUnits) * gPadWb.auSizeMiB;
  const uint64_t curMiB = static_cast<uint64_t> (gPadWb.curBufUnits) * gPadWb.auSizeMiB;
  int n = snprintf (out, size,
                    "OPD2404 UFS WriteBooster: supported=%u enabled=%u type=%u(%s) preserve=%u "
                    "ext_feat=%08x alloc=%u(%lluMiB) cur=%u(%lluMiB) au=%uMiB "
                    "avail=%u0%% life=%u flush_st=%u flush_en=%u flushes=%llu/%llu polls=%llu "
                    "lun0_prov=%u qresp=%02x\n",
                    gPadWb.supported ? 1U : 0U, gPadWb.enabled ? 1U : 0U,
                    gPadWb.wbType, gPadWb.wbType == 1 ? "shared" : "lu",
                    gPadWb.preserveUserSpace, gPadWb.extFeatures,
                    gPadWb.allocUnits, static_cast<unsigned long long> (totalMiB),
                    gPadWb.curBufUnits, static_cast<unsigned long long> (curMiB),
                    gPadWb.auSizeMiB, gPadWb.availPct10, gPadWb.lifetimeEst,
                    gPadWb.flushStatus, gPadWb.flushActive ? 1U : 0U,
                    static_cast<unsigned long long> (gPadWb.flushStarts),
                    static_cast<unsigned long long> (gPadWb.flushStops),
                    static_cast<unsigned long long> (gPadWb.pollTicks),
                    gPadWb.lun0ProvType, gPadWb.lastQresp);
  return n > 0 ? static_cast<unsigned> (n < static_cast<int> (size) ? n : static_cast<int> (size - 1)) : 0;
}

// ---- True Non-Blocking Async dataIo() + IRQ Completion Thread ---------------------------------------------------
// Keeps APFS / IOBlockStorageDriver caller threads non-blocking: submit acquires a UFS slot,
// builds PRDs, rings UTRLDBR, and returns kIOReturnSuccess immediately; hostInterrupt() claims
// completed slots (verifying both !UTRLDBR and UTRD.OCS != 0x0F to eliminate any pre-doorbell race)
// and wakes padUfsCompletionThread once per IRQ to dispatch IOStorageCompletion callbacks.
struct PadAsyncReq {
  volatile uint32_t state;    // 0=idle, 1=in_flight, 2=done_pending
  UfsSlot slot;
  IOMemoryDescriptor *buffer;
  uint64_t lba;
  uint64_t t0;
  uint64_t deadline;
  uint32_t blocks;
  uint32_t bytes;
  unsigned prdCount;
  uint8_t retries;
  bool write;
  bool fua;
  PadSlotCrypto crypto;
  IOStorageCompletion completion;
};
static PadAsyncReq gPadAsyncReqs[kSlots] = {};
static volatile uint32_t gPadAsyncDoneMask = 0;
static volatile uint32_t gPadAsyncInFlight = 0;
static volatile uint32_t gPadAsyncPeak = 0;
static volatile bool gPadAsyncNeedWake = false;
static volatile bool gPadAsyncReady = false;
static constexpr uint32_t kPadAsyncBusyCap = 24U; // Reserve 7/31 slots for urgent sync/root/flush/query ops

static inline uint32_t padUfsReadOcs (const UfsSlot &slot)
{
  if (padMcqActive ()) {
    return padMcqSlotOcs (slot.index);
  }
  __asm__ volatile ("dsb sy" ::: "memory");
  if (!gListUncached) {
    cacheInvalidate (reinterpret_cast<const uint8_t *> (reinterpret_cast<uintptr_t> (slot.utrd) & ~uintptr_t (63)), 64);
  }
  return *reinterpret_cast<volatile uint32_t *> (slot.utrd + 8) & 0xffU;
}

extern "C" bool padUfsAsyncIrqClaimMcq (unsigned slotIdx)
{
  if (slotIdx >= kSlots) return false;
  PadAsyncReq &req = gPadAsyncReqs[slotIdx];
  const uint32_t st = __atomic_load_n (&req.state, __ATOMIC_ACQUIRE);
  if (st == 0U) return false;
  if (st != 1U) return true;
  uint32_t expected = 1U;
  if (__atomic_compare_exchange_n (&req.state, &expected, 2U, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
    __atomic_or_fetch (&gPadAsyncDoneMask, 1U << slotIdx, __ATOMIC_RELEASE);
    __atomic_store_n (&gPadAsyncNeedWake, true, __ATOMIC_RELEASE);
  }
  return true;
}

extern "C" bool padUfsAsyncIrqClaim (unsigned slotIdx, uint32_t entryBit)
{
  if (slotIdx >= kSlots) return false;
  PadAsyncReq &req = gPadAsyncReqs[slotIdx];
  const uint32_t st = __atomic_load_n (&req.state, __ATOMIC_ACQUIRE);
  if (st == 0U) return false; // Normal synchronous slot
  if (st != 1U) return true;  // Already claimed by completion thread or earlier IRQ
  // Guard against the narrow window where hostIssue() has set gOutstanding before hostWrite(0x58):
  // UTRD.OCS is strictly 0x0F until the host controller writes the completion status.
  if (padUfsReadOcs (req.slot) == 0x0fU) return true;
  uint32_t expected = 1U;
  if (__atomic_compare_exchange_n (&req.state, &expected, 2U, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
    __atomic_and_fetch (&gOutstanding, ~entryBit, __ATOMIC_RELEASE);
    __atomic_store_n (&gSlotIssuedAt[slotIdx], 0, __ATOMIC_RELAXED);
    __atomic_or_fetch (&gPadAsyncDoneMask, 1U << slotIdx, __ATOMIC_RELEASE);
    __atomic_store_n (&gPadAsyncNeedWake, true, __ATOMIC_RELEASE);
  }
  return true;
}

extern "C" void padUfsAsyncIrqFlushWake (void)
{
  if (__atomic_exchange_n (&gPadAsyncNeedWake, false, __ATOMIC_ACQ_REL)) {
    thread_wakeup ((event_t) (uintptr_t) &gPadAsyncDoneMask);
  }
}

static void padUfsAsyncFinishSlot (unsigned slotIdx, bool timedOut)
{
  PadAsyncReq &req = gPadAsyncReqs[slotIdx];
  const UfsSlot slot = req.slot;
  IOReturn status = kIOReturnIOError;
  uint32_t scsi = 0xffff;
  if (timedOut) {
    gHost.poisoned = true;
    gHost.ready = false;
    status = recordTransport (kIOReturnTimeout, 0x0fU);
  } else {
    const uint32_t ocs = padUfsReadOcs (slot);
    cacheInvalidate (slot.ucd, kPrdtOffset);
    gRootDiagnostic.response = loadBe32 (slot.ucd + kRspOffset);
    status = recordTransport (ocs == 0 ? kIOReturnSuccess : kIOReturnIOError, ocs);
    if (status == kIOReturnSuccess) {
      const uint8_t tag = static_cast<uint8_t> (slot.entry);
      status = hostResponseHeader (slot, 0x21, 0, tag);
      if (status == kIOReturnSuccess) {
        const uint8_t *rsp = slot.ucd + kRspOffset;
        scsi = (uint32_t (rsp[6]) << 8) | rsp[7];
        gRootDiagnostic.scsi = scsi;
        gRootDiagnostic.residual = loadBe32 (rsp + 12);
        const unsigned length = (unsigned (rsp[10]) << 8) | rsp[11];
        if (length) {
          const unsigned senseLength = (unsigned (rsp[32]) << 8) | rsp[33];
          if (length < 2 || senseLength > length - 2) {
            status = hostProtocolError (4);
          } else {
            const uint8_t *sense = rsp + 34;
            if (senseLength >= 14 && ((sense[0] & 0x7f) == 0x70 || (sense[0] & 0x7f) == 0x71))
              gRootDiagnostic.sense = (uint32_t (sense[2] & 15) << 16) | (uint32_t (sense[12]) << 8) | sense[13];
            else if (senseLength >= 4 && ((sense[0] & 0x7f) == 0x72 || (sense[0] & 0x7f) == 0x73))
              gRootDiagnostic.sense = (uint32_t (sense[1] & 15) << 16) | (uint32_t (sense[2]) << 8) | sense[3];
          }
        }
        if (status == kIOReturnSuccess && !scsi && ((rsp[1] & 0x60) || gRootDiagnostic.residual)) {
          status = hostProtocolError (6);
        }
        if (status == kIOReturnSuccess) {
          status = (scsi == 0) ? kIOReturnSuccess : kIOReturnNotReady;
          gRootDiagnostic.result = static_cast<uint32_t> (status);
        }
      }
    }
    // Retryable BUSY (0x08) or TASK SET FULL (0x28): re-issue on same slot using existing PRDs.
    if (status == kIOReturnNotReady && (scsi == 0x08 || scsi == 0x28) && req.retries < kBusyRetries && !gHost.poisoned) {
      __atomic_fetch_add (&gBusyRetries, 1, __ATOMIC_RELAXED);
      const unsigned attempt = req.retries++;
      IODelay (attempt < 4 ? 50U << attempt : 1000U);
      *reinterpret_cast<volatile uint32_t *> (slot.utrd + 8) = 0x0fU;
      __asm__ volatile ("dsb sy" ::: "memory");
      if (!gListUncached) cacheCivac (slot.utrd, 32);
      __atomic_store_n (&req.state, 1U, __ATOMIC_RELEASE);
      uint8_t cdb[10] = { uint8_t (req.write ? 0x2a : 0x28), uint8_t (req.write && req.fua ? 0x08 : 0),
                          uint8_t (req.lba >> 24), uint8_t (req.lba >> 16),
                          uint8_t (req.lba >> 8), uint8_t (req.lba),
                          0, uint8_t (req.blocks >> 8), uint8_t (req.blocks), 0 };
      uint32_t retryScsi = 0;
      const IOReturn reissue = hostScsiIssue (slot, 0, cdb, 10, req.write ? 1U : 2U, req.bytes,
                                              req.write ? kPadWriteTimeoutUs : kPadReadTimeoutUs,
                                              &req.deadline, &retryScsi, gPadSlotPrds[slotIdx],
                                              req.prdCount, kUfsExternalCache);
      if (reissue == kIOReturnSuccess) {
        return; // Back in flight; keep slot & gPadAsyncInFlight
      }
      status = reissue;
    }
  }
  if (!req.write && status == kIOReturnSuccess) {
    __asm__ volatile ("dsb ish" ::: "memory");
  }
  const IOStorageCompletion cb = req.completion;
  IOMemoryDescriptor *buf = req.buffer;
  const uint64_t t0 = req.t0;
  const bool write = req.write;
  const uint32_t blocks = req.blocks;
  const uint32_t bytes = req.bytes;
  const bool hadCrypto = req.crypto.enabled;
  const uint8_t cryptoSlot = req.crypto.keyslot;
  req.crypto.enabled = false;
  gPadSlotCrypto[slot.index].enabled = false;
  req.buffer = nullptr;
  __atomic_store_n (&req.state, 0U, __ATOMIC_RELEASE);
  __atomic_fetch_sub (&gPadAsyncInFlight, 1U, __ATOMIC_ACQ_REL);
  hostSlotGive (slot, true);
  if (hadCrypto) padUfsIceReleaseSlot (cryptoSlot);
  storeAccount (write ? &native_ufs_store_wr_ops : &native_ufs_store_rd_ops,
                write ? &native_ufs_store_wr_ticks : &native_ufs_store_rd_ticks,
                t0, write ? 'w' : 'r', blocks);
  __atomic_fetch_add (&opd2404_ufs_async_ops, 1, __ATOMIC_RELAXED);
  if (status != kIOReturnSuccess) {
    __atomic_fetch_add (&opd2404_ufs_async_errs, 1, __ATOMIC_RELAXED);
  }
  cb.action (cb.target, cb.parameter, status, status == kIOReturnSuccess ? bytes : 0);
  if (buf) buf->release ();
}

static void padUfsCompletionThread (void *, wait_result_t)
{
  for (;;) {
    uint32_t mask = __atomic_exchange_n (&gPadAsyncDoneMask, 0U, __ATOMIC_ACQ_REL);
    while (mask) {
      const unsigned slotIdx = static_cast<unsigned> (__builtin_ctz (mask));
      mask &= mask - 1U;
      padUfsAsyncFinishSlot (slotIdx, false);
    }
    // Safety sweep: rescue any completed command whose IRQ was coalesced, or report timeout cleanly.
    if (__atomic_load_n (&gPadAsyncInFlight, __ATOMIC_ACQUIRE)) {
      if (padMcqActive ()) {
        padMcqPollAllCqs ();
      }
      const uint32_t out = __atomic_load_n (&gOutstanding, __ATOMIC_ACQUIRE);
      const uint32_t db = (!padMcqActive () && gHost.hc) ? read32 (gHost.hc, 0x58) : 0xffffffffU;
      const uint64_t now = mach_absolute_time ();
      for (unsigned s = 0; s < kSlots; ++s) {
        PadAsyncReq &req = gPadAsyncReqs[s];
        if (__atomic_load_n (&req.state, __ATOMIC_ACQUIRE) != 1U) continue;
        const uint32_t bit = req.slot.bit;
        if (!(out & bit)) continue;
        if (!padMcqActive () && !(db & bit) && padUfsReadOcs (req.slot) != 0x0fU) {
          uint32_t expected = 1U;
          if (__atomic_compare_exchange_n (&req.state, &expected, 2U, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            __atomic_and_fetch (&gOutstanding, ~bit, __ATOMIC_RELEASE);
            __atomic_store_n (&gSlotIssuedAt[s], 0, __ATOMIC_RELAXED);
            __atomic_fetch_add (&opd2404_ufs_async_rescues, 1, __ATOMIC_RELAXED);
            padUfsAsyncFinishSlot (s, false);
          }
        } else if (req.deadline && now >= req.deadline) {
          uint32_t expected = 1U;
          if (__atomic_compare_exchange_n (&req.state, &expected, 2U, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            __atomic_and_fetch (&gOutstanding, ~bit, __ATOMIC_RELEASE);
            __atomic_store_n (&gSlotIssuedAt[s], 0, __ATOMIC_RELAXED);
            padUfsAsyncFinishSlot (s, true);
          }
        }
      }
    }
    if (!__atomic_load_n (&gPadAsyncDoneMask, __ATOMIC_ACQUIRE)) {
      const uint32_t waitUs = __atomic_load_n (&gPadAsyncInFlight, __ATOMIC_ACQUIRE) ? 2000U : 100000U;
      assert_wait_timeout ((event_t) (uintptr_t) &gPadAsyncDoneMask, THREAD_UNINT, waitUs, NSEC_PER_USEC);
      if (__atomic_load_n (&gPadAsyncDoneMask, __ATOMIC_ACQUIRE)) {
        clear_wait (current_thread (), THREAD_AWAKENED);
      } else {
        thread_block (THREAD_CONTINUE_NULL);
      }
    }
  }
}

static void padUfsAsyncInit (void)
{
  uint32_t asyncArg = 1;
  if (PE_parse_boot_argn ("opd2404-ufs-async", &asyncArg, sizeof (asyncArg))) {
    __atomic_store_n (&opd2404_ufs_async_enable, asyncArg ? 1 : 0, __ATOMIC_RELEASE);
  }
  if (gPadAsyncReady) return;
  thread_t th = nullptr;
  if (kernel_thread_start (padUfsCompletionThread, nullptr, &th) == KERN_SUCCESS) {
    __atomic_store_n (&gPadAsyncReady, true, __ATOMIC_RELEASE);
    thread_deallocate (th);
  }
}

static bool padDataAsyncSubmit (IOMemoryDescriptor *buffer, uint64_t rel, uint32_t blocks,
                                bool write, bool fua, const PadSlotCrypto *crypto,
                                const IOStorageCompletion *completion)
{
  if (!gHost.ready || gHost.poisoned || gHostPanic || !hostInterruptMode () ||
      !__atomic_load_n (&gPadAsyncReady, __ATOMIC_ACQUIRE) ||
      !__atomic_load_n (&opd2404_ufs_async_enable, __ATOMIC_ACQUIRE) ||
      !__atomic_load_n (&opd2404_ufs_zerocopy_enable, __ATOMIC_ACQUIRE) ||
      !__atomic_load_n (&opd2404_ufs_coherent_enable, __ATOMIC_ACQUIRE) ||
      !gZeroCopy || !gStoreRegionBlocks || !blocks || blocks > kXferMax / 4096 ||
      rel >= gStoreRegionBlocks || blocks > gStoreRegionBlocks - rel) {
    return false;
  }
  const uint64_t lba = gStoreRegionFirst + rel;
  if (lba > 0xffffffffULL - (blocks - 1)) return false;

  UfsSlot slot;
  if (!padSlotTryTake (&slot, kPadAsyncBusyCap)) return false;

  const uint32_t totalBytes = blocks * 4096U;
  unsigned prdCount = 0;
  if (!padBuildBufferPrds (buffer, 0, totalBytes, false, gPadSlotPrds[slot.index], &prdCount)) {
    hostSlotGive (slot, true);
    return false;
  }

  const uint64_t t0 = mach_absolute_time ();
  __atomic_store_n (&gPadUfsLastIoTick, t0, __ATOMIC_RELAXED);
  if (write) __asm__ volatile ("dsb ishst" ::: "memory");

  // Pre-arm OCS = 0x0F before state = 1 so no concurrent IRQ can misread a stale 0x00 OCS.
  if (!padMcqActive ()) {
    *reinterpret_cast<volatile uint32_t *> (slot.utrd + 8) = 0x0fU;
    __asm__ volatile ("dsb sy" ::: "memory");
    if (!gListUncached) cacheCivac (slot.utrd, 32);
  }

  buffer->retain ();
  PadAsyncReq &req = gPadAsyncReqs[slot.index];
  req.slot = slot;
  req.buffer = buffer;
  req.lba = lba;
  req.t0 = t0;
  req.deadline = 0;
  req.blocks = blocks;
  req.bytes = totalBytes;
  req.prdCount = prdCount;
  req.retries = 0;
  req.write = write;
  req.fua = fua;
  if (crypto && crypto->enabled) {
    req.crypto = *crypto;
    gPadSlotCrypto[slot.index] = *crypto;
  } else {
    req.crypto.enabled = false;
    gPadSlotCrypto[slot.index].enabled = false;
  }
  req.completion = *completion;
  __atomic_store_n (&req.state, 1U, __ATOMIC_RELEASE);
  const uint32_t inflight = __atomic_add_fetch (&gPadAsyncInFlight, 1U, __ATOMIC_ACQ_REL);
  uint32_t peak = __atomic_load_n (&gPadAsyncPeak, __ATOMIC_RELAXED);
  while (inflight > peak &&
         !__atomic_compare_exchange_n (&gPadAsyncPeak, &peak, inflight, false, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}

  gRootDiagnostic.lba = lba;
  __atomic_fetch_add (&gDirectCommands, 1, __ATOMIC_RELAXED);
  if (write && fua) __atomic_fetch_add (&opd2404_ufs_fua_ops, 1, __ATOMIC_RELAXED);
  uint8_t cdb[10] = { uint8_t (write ? 0x2a : 0x28), uint8_t (write && fua ? 0x08 : 0),
                      uint8_t (lba >> 24), uint8_t (lba >> 16), uint8_t (lba >> 8), uint8_t (lba),
                      0, uint8_t (blocks >> 8), uint8_t (blocks), 0 };
  uint32_t scsi = 0;
  const IOReturn st = hostScsiIssue (slot, 0, cdb, 10, write ? 1U : 2U, totalBytes,
                                     write ? kPadWriteTimeoutUs : kPadReadTimeoutUs,
                                     &req.deadline, &scsi, gPadSlotPrds[slot.index],
                                     prdCount, kUfsExternalCache);
  if (st != kIOReturnSuccess) {
    // Doorbell was never rung and gOutstanding was not set.
    gPadSlotCrypto[slot.index].enabled = false;
    req.crypto.enabled = false;
    __atomic_store_n (&req.state, 0U, __ATOMIC_RELEASE);
    req.buffer = nullptr;
    __atomic_fetch_sub (&gPadAsyncInFlight, 1U, __ATOMIC_ACQ_REL);
    buffer->release ();
    hostSlotGive (slot, true);
    return false;
  }
  return true;
}

extern "C" unsigned opd2404_ufs_report (char *out, size_t size)
{
  if (!out || !size) return 0;
  uint32_t slots = 0, peak = 0;
  uint64_t waits = 0;
  native_ufs_slot_stats (&slots, &peak, &waits);
  uint32_t rxGear = 0, txGear = 0, rxLanes = 0, txLanes = 0;
  (void) native_ufs_dme_get (0x1583, 0, &rxGear);
  (void) native_ufs_dme_get (0x1568, 0, &txGear);
  (void) native_ufs_dme_get (0x1580, 0, &rxLanes);
  (void) native_ufs_dme_get (0x1560, 0, &txLanes);
  char stats[512] = {};
  native_ufs_stats_text (stats, sizeof (stats));
  uint64_t maxNs = 0;
  absolutetime_to_nanoseconds (__atomic_load_n (&native_ufs_store_max_ticks, __ATOMIC_RELAXED), &maxNs);
  uint32_t ufsCap = 0, ufsMcqCap = 0, ufsVer = 0, ufsCcap = 0, ufsCcap0 = 0, ufsMemCfg = 0;
  if (gHost.hc) {
    ufsCap = read32 (gHost.hc, 0x00);
    ufsMcqCap = read32 (gHost.hc, 0x04);
    ufsVer = read32 (gHost.hc, 0x08);
    ufsCcap = read32 (gHost.hc, 0x100);
    ufsCcap0 = read32 (gHost.hc, 0x104);
    ufsMemCfg = read32 (gHost.hc, 0x300);
  }
  int n = snprintf (out, size,
                    "OPD2404 UFS: slots=%u(peak=%u,waits=%llu) list=%u zerocopy=%d coherent=%d(probed=%d) "
                    "mcq=%u(%s,q=%u) ice=%u(%s,st=%u) "
                    "async=%d(ops=%llu,peak=%u,errs=%llu,resc=%llu) fua=%llu "
                    "unmap=%llu/%llu/%llu(err=%llu) wb=%u(av=%u0%%,life=%u) "
                    "pipe=%llu/%llu max_ms=%llu link=G%u/%u L%u/%u "
                    "cap=%08x mcq=%08x ver=%08x ccap=%08x/%08x mcfg=%08x\n  %s",
                    slots, peak, static_cast<unsigned long long> (waits),
                    static_cast<unsigned> (native_ufs_list_mode),
                    __atomic_load_n (&opd2404_ufs_zerocopy_enable, __ATOMIC_ACQUIRE),
                    __atomic_load_n (&opd2404_ufs_coherent_enable, __ATOMIC_ACQUIRE),
                    __atomic_load_n (&opd2404_ufs_coherent_probed, __ATOMIC_ACQUIRE),
                    padMcqActive () ? 1U : 0U, gPadMcq.statusStr ? gPadMcq.statusStr : "-", kPadMcqQueues,
                    gPadIce.ready ? 1U : 0U, gPadIce.statusStr ? gPadIce.statusStr : "-",
                    gPadIce.selftestPass ? 1U : 0U,
                    __atomic_load_n (&opd2404_ufs_async_enable, __ATOMIC_ACQUIRE),
                    static_cast<unsigned long long> (__atomic_load_n (&opd2404_ufs_async_ops, __ATOMIC_RELAXED)),
                    __atomic_load_n (&gPadAsyncPeak, __ATOMIC_RELAXED),
                    static_cast<unsigned long long> (__atomic_load_n (&opd2404_ufs_async_errs, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (__atomic_load_n (&opd2404_ufs_async_rescues, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (__atomic_load_n (&opd2404_ufs_fua_ops, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (__atomic_load_n (&opd2404_ufs_unmap_ops, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (__atomic_load_n (&opd2404_ufs_unmap_extents, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (__atomic_load_n (&opd2404_ufs_unmap_blocks, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (__atomic_load_n (&opd2404_ufs_unmap_errs, __ATOMIC_RELAXED)),
                    gPadWb.enabled ? 1U : 0U, gPadWb.availPct10, gPadWb.lifetimeEst,
                    static_cast<unsigned long long> (__atomic_load_n (&opd2404_ufs_pipe_waves, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (__atomic_load_n (&opd2404_ufs_pipe_cmds, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (maxNs / 1000000ULL),
                    rxGear, txGear, rxLanes, txLanes,
                    ufsCap, ufsMcqCap, ufsVer, ufsCcap, ufsCcap0, ufsMemCfg, stats);
  if (n > 0 && static_cast<size_t> (n) < size && __atomic_load_n (&gPadPoisonCaptured, __ATOMIC_ACQUIRE) == 2U) {
    const int extra = snprintf (out + n, size - static_cast<size_t> (n),
                                "\n  poison_snap: rc=%x ocs=%u op=%x lba=%llu proto=%u scsi=%x sense=%x "
                                "is=%x hcs=%x db=%x uic=%x/%x/%x/%x/%x fsr=%x far=%llx",
                                gPadPoisonSnap.result, gPadPoisonSnap.ocs, gPadPoisonSnap.opcode,
                                static_cast<unsigned long long> (gPadPoisonSnap.lba),
                                gPadPoisonSnap.protocol, gPadPoisonSnap.scsi, gPadPoisonSnap.sense,
                                gPadPoisonSnap.interrupt, gPadPoisonSnap.hcs, gPadPoisonSnap.doorbell,
                                gPadPoisonSnap.uic[0], gPadPoisonSnap.uic[1], gPadPoisonSnap.uic[2],
                                gPadPoisonSnap.uic[3], gPadPoisonSnap.uic[4],
                                gPadPoisonSnap.fsr, static_cast<unsigned long long> (gPadPoisonSnap.far));
    if (extra > 0) n += extra;
  }
  return n > 0 ? static_cast<unsigned> (n < static_cast<int> (size) ? n : static_cast<int> (size - 1)) : 0;
}

IOReturn NativeUfsBlock::doUnmap (IOBlockStorageDeviceExtent *extents, UInt32 extentsCount, IOStorageUnmapOptions)
{
  if (!dataPartition) return kIOReturnNotWritable;
  if (!online || !gHost.ready || gHost.poisoned || !gStoreRegionBlocks) return kIOReturnNotReady;
  if (!__atomic_load_n (&opd2404_ufs_unmap_enable, __ATOMIC_ACQUIRE)) return kIOReturnUnsupported;
  if (!extents || !extentsCount) return kIOReturnSuccess;
  // Validate every extent strictly inside the writable data partition window before touching hardware.
  for (UInt32 i = 0; i < extentsCount; ++i) {
    const uint64_t start = extents[i].blockStart;
    const uint64_t cnt = extents[i].blockCount;
    if (!cnt) continue;
    if (start >= gStoreRegionBlocks || cnt > gStoreRegionBlocks - start) return kIOReturnBadArgument;
    if (gStoreRegionFirst + start > 0xffffffffULL || cnt > 0xffffffffULL) return kIOReturnBadArgument;
    if (!hostInWindow (gStoreRegionFirst + start, static_cast<uint32_t> (cnt))) return kIOReturnBadArgument;
  }
  constexpr UInt32 kMaxBatch = 16;
  UInt32 idx = 0;
  uint64_t batchExtents = 0, batchBlocks = 0;
  while (idx < extentsCount) {
    uint8_t param[8 + 16 * kMaxBatch] = {};
    UInt32 n = 0;
    uint64_t chunkBlocks = 0;
    while (idx < extentsCount && n < kMaxBatch) {
      const uint64_t start = extents[idx].blockStart;
      const uint64_t cnt = extents[idx].blockCount;
      ++idx;
      if (!cnt) continue;
      const uint64_t lba = gStoreRegionFirst + start;
      uint8_t *d = param + 8 + 16 * n;
      putBe32 (d + 0, static_cast<uint32_t> (lba >> 32));
      putBe32 (d + 4, static_cast<uint32_t> (lba));
      putBe32 (d + 8, static_cast<uint32_t> (cnt));
      ++n;
      chunkBlocks += cnt;
    }
    if (!n) break;
    const uint32_t descBytes = 16U * n;
    const uint32_t paramLen = 8U + descBytes;
    const uint32_t dataLen = paramLen - 2U;
    param[0] = static_cast<uint8_t> (dataLen >> 8);
    param[1] = static_cast<uint8_t> (dataLen & 0xff);
    param[2] = static_cast<uint8_t> (descBytes >> 8);
    param[3] = static_cast<uint8_t> (descBytes & 0xff);

    bool pooled = false;
    const UfsSlot slot = hostSlotTake (&pooled);
    memcpy (slot.data, param, paramLen);
    __atomic_store_n (&gPadUfsLastIoTick, mach_absolute_time (), __ATOMIC_RELAXED);
    uint8_t cdb[10] = { 0x42, 0, 0, 0, 0, 0, 0, static_cast<uint8_t> (paramLen >> 8),
                        static_cast<uint8_t> (paramLen & 0xff), 0 };
    uint32_t scsi = 0;
    IOReturn status;
    for (unsigned attempt = 0;; ++attempt) {
      status = hostScsiDir (slot, 0, cdb, 10, 1U, paramLen, kPadWriteTimeoutUs, &scsi);
      if (!hostRetryable (status, scsi, attempt)) break;
    }
    hostSlotGive (slot, pooled);
    if (status != kIOReturnSuccess) {
      __atomic_fetch_add (&opd2404_ufs_unmap_errs, 1, __ATOMIC_RELAXED);
      // If device reports Check Condition (0x02) on UNMAP, treat softly as unsupported rather than IO error.
      return (status == kIOReturnNotReady && (scsi & 0xff) == 0x02) ? kIOReturnUnsupported : status;
    }
    __atomic_fetch_add (&opd2404_ufs_unmap_ops, 1, __ATOMIC_RELAXED);
    batchExtents += n;
    batchBlocks += chunkBlocks;
  }
  if (batchExtents) {
    __atomic_fetch_add (&opd2404_ufs_unmap_extents, batchExtents, __ATOMIC_RELAXED);
    __atomic_fetch_add (&opd2404_ufs_unmap_blocks, batchBlocks, __ATOMIC_RELAXED);
  }
  return kIOReturnSuccess;
}

IOReturn NativeUfsBlock::dataIo (IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
                                IOStorageAttributes *attributes, IOStorageCompletion *completion)
{
  constexpr uint32_t sector = 4096;
  if (!buffer || !completion || !completion->action || !count || block >= bytes / sector ||
      count > bytes / sector - block || buffer->getLength () < count * sector) return kIOReturnBadArgument;
  if (!online) return kIOReturnNotReady;
  const IODirection direction = buffer->getDirection ();
  if (direction != kIODirectionIn && direction != kIODirectionOut) return kIOReturnBadArgument;
  const bool write = (direction == kIODirectionOut);
  const bool fua = write && attributes && ((attributes->options & kIOStorageOptionForceUnitAccess) != 0);
  PadSlotCrypto crypto = {};
  (void) padUfsIcePrepareFromAttrs (attributes, block, write, &crypto);

  // Fast path: true non-blocking async DMA for single-command coherent requests (<= 1 MiB).
  if (count <= kXferMax / sector &&
      padDataAsyncSubmit (buffer, block, static_cast<uint32_t> (count), write, fua, &crypto, completion)) {
    return kIOReturnSuccess;
  }

  uint8_t *bounce = nullptr;
  uint64_t done = 0;
  IOReturn status = kIOReturnSuccess;
  while (done < count) {
    const uint64_t remaining = count - done;
    PadSlotCrypto stepCrypto = crypto;
    if (stepCrypto.enabled) stepCrypto.dun += done;
    const int direct = padDataDirectIo (buffer, done * sector, block + done, remaining, write, fua, &stepCrypto);
    if (direct > 0) {
      done += static_cast<uint64_t> (direct);
      continue;
    }
    if (direct < 0) {
      status = kIOReturnIOError;
      break;
    }
    if (!bounce) bounce = takeBounce ();
    const uint32_t blocks = static_cast<uint32_t> (remaining < kDataMax / sector ? remaining : kDataMax / sector);
    const size_t length = blocks * sector;
    const uint64_t offset = done * sector;
    __atomic_store_n (&gPadUfsLastIoTick, mach_absolute_time (), __ATOMIC_RELAXED);
    if (stepCrypto.enabled) {
      // Encrypted bounce fallback: route directly through pooled slot with ICE crypto active.
      bool pooled = false;
      const UfsSlot slot = hostSlotTake (&pooled);
      gPadSlotCrypto[slot.index] = stepCrypto;
      const uint64_t lba = gStoreRegionFirst + block + done;
      uint8_t cdb[10] = { uint8_t (write ? 0x2a : 0x28), uint8_t (write && fua ? 0x08 : 0),
                          uint8_t (lba >> 24), uint8_t (lba >> 16), uint8_t (lba >> 8), uint8_t (lba),
                          0, uint8_t (blocks >> 8), uint8_t (blocks), 0 };
      uint32_t scsi = 0;
      IOReturn st = kIOReturnIOError;
      if (!write || buffer->readBytes (offset, slot.data, length) == length) {
        for (unsigned attempt = 0;; ++attempt) {
          st = hostScsiDir (slot, 0, cdb, 10, write ? 1U : 2U, static_cast<uint32_t> (length),
                            write ? kPadWriteTimeoutUs : kPadReadTimeoutUs, &scsi);
          if (!hostRetryable (st, scsi, attempt)) break;
        }
        if (!write && st == kIOReturnSuccess && buffer->writeBytes (offset, slot.data, length) != length) {
          st = kIOReturnIOError;
        }
      }
      gPadSlotCrypto[slot.index].enabled = false;
      hostSlotGive (slot, pooled);
      if (st != kIOReturnSuccess) {
        status = kIOReturnIOError;
        break;
      }
    } else if (write) {
      if (fua) __atomic_fetch_add (&opd2404_ufs_fua_ops, 1, __ATOMIC_RELAXED);
      const int wrote = buffer->readBytes (offset, bounce, length) == length
                          ? (fua ? native_ufs_store_write (block + done, blocks, bounce)
                                 : native_ufs_store_write_cached (block + done, blocks, bounce))
                          : 0;
      if (!wrote) {
        status = kIOReturnIOError;
        break;
      }
    } else if (!native_ufs_store_read (block + done, blocks, bounce) ||
               buffer->writeBytes (offset, bounce, length) != length) {
      status = kIOReturnIOError;
      break;
    }
    done += blocks;
  }
  if (bounce) giveBounce (bounce);
  if (crypto.enabled) padUfsIceReleaseSlot (crypto.keyslot);
  completion->action (completion->target, completion->parameter, status, done * sector);
  return kIOReturnSuccess;
}

extern "C" bool native_ufs_pad_start_data (IOService *provider)
{
  if (!gStoreGeometry.valid || !gPadBootFirst || gPadBootLast < gPadBootFirst ||
      (gPadBootLast - gPadBootFirst + 1) != kPadBootBlocks ||
      gStoreGeometry.first != gPadBootLast + 1 ||
      (gStoreGeometry.last - gStoreGeometry.first + 1) != kPadRootBlocks ||
      gPadDataFirst != gStoreGeometry.last + 1 || gPadDataLast != kPadDataLast ||
      gPadDataLast < gPadDataFirst || storeMode () != 2 || gStoreRegionBlocks) return false;
  const uint64_t blocks = gPadDataLast - gPadDataFirst + 1;
  if (blocks < kPadMinDataBlocks) return false;

  uint8_t *header = static_cast<uint8_t *> (IOMalloc (4096));
  if (!header) return false;
  const uint64_t apfsBlocks = hostRead4k (0, gPadDataFirst, 1, header) == kIOReturnSuccess &&
                              memcmp (header + 32, "NXSB", 4) == 0 && le32 (header + 36) == 4096
                                ? le64 (header + 40)
                                : 0;
  IOFree (header, 4096);
  if (!apfsBlocks || apfsBlocks > blocks) return false;
  padProbeUfsCoherence ();
  padUfsMcqInit ();
  padUfsWbInit ();
  padUfsIceInit ();
  padUfsAsyncInit ();

  NativeUfsBlock *disk = OSTypeAlloc (NativeUfsBlock);
  if (!disk) return false;
  if (!disk->init (static_cast<OSDictionary *> (nullptr)) ||
      !disk->configure ("OPD2404 Data", gPadDataFirst * 4096, blocks * 4096, true) || !disk->attach (provider)) {
    disk->release ();
    return false;
  }
  if (!hostStoreOpen (gPadDataFirst, blocks)) {
    disk->detach (provider);
    disk->release ();
    return false;
  }
  gStoreRegionFirst = gPadDataFirst;
  gStoreRegionBlocks = blocks;
  if (!disk->start (provider)) {
    gStoreRegionFirst = gStoreRegionBlocks = 0;
    gStoreOpen = false;
    gStoreFirst = gStoreBlocks = 0;
    disk->detach (provider);
    disk->release ();
    return false;
  }
  disk->release ();
  return true;
}

extern "C" int native_ufs_pad_volume (const char *uuid, dev_t *device, char *path, size_t size, uint64_t *bytes)
{
  if (!uuid || strlen (uuid) != 36 || !device || !path || size <= 6 || !bytes || !gStoreRegionBlocks) return 0;
  *device = NODEV;
  path[0] = 0;
  *bytes = 0;
  OSDictionary *matching = IOService::serviceMatching ("IOMedia");
  OSDictionary *properties = OSDictionary::withCapacity (1);
  OSString *wanted = OSString::withCString (uuid);
  const bool ready = matching && properties && wanted && properties->setObject ("UUID", wanted) &&
                     matching->setObject ("IOPropertyMatch", properties);
  OSIterator *iterator = ready ? IOService::getMatchingServices (matching) : nullptr;
  OSSafeReleaseNULL (wanted);
  OSSafeReleaseNULL (properties);
  OSSafeReleaseNULL (matching);
  if (!iterator) return 0;

  IOService *media = OSDynamicCast (IOService, iterator->getNextObject ());
  if (!media || iterator->getNextObject ()) {
    iterator->release ();
    return 0;
  }
  OSString *name = OSDynamicCast (OSString, media->getProperty (kIOBSDNameKey));
  OSNumber *majorNumber = OSDynamicCast (OSNumber, media->getProperty (kIOBSDMajorKey));
  OSNumber *minorNumber = OSDynamicCast (OSNumber, media->getProperty (kIOBSDMinorKey));
  if (name && name->getLength () && name->getLength () < size - 5 && majorNumber && minorNumber &&
      majorNumber->unsigned64BitValue () <= 255 && minorNumber->unsigned64BitValue () <= 0xffffff) {
    unsigned depth = 0;
    for (IOService *node = media; node && depth++ < 64; node = node->getProvider ()) {
      NativeUfsBlock *disk = OSDynamicCast (NativeUfsBlock, node);
      if (!disk) continue;
      if (disk->isDataPartition ()) {
        *device = static_cast<dev_t> (makedev (majorNumber->unsigned32BitValue (), minorNumber->unsigned32BitValue ()));
        snprintf (path, size, "/dev/%s", name->getCStringNoCopy ());
        *bytes = gStoreRegionBlocks * 4096;
      }
      break;
    }
  }
  iterator->release ();
  return *bytes != 0;
}
