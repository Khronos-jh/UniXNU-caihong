// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8650 UFS 4.0 Multi-Circular Queue (MCQ) transport layer (UFSHCI 4.0).
// Included before DirectUfsData.inc in the generated NativeUfs.cpp translation unit.

struct PadMcqCqe {
  uint64_t ucdBaseAddr;   // DW 0-1: bits 63:7 UCD physical address, bits 4:0 SQ ID
  uint16_t rspLen;        // DW 2
  uint16_t rspOff;
  uint16_t prdtLen;       // DW 3
  uint16_t prdtOff;
  uint8_t ocs;            // DW 4: Overall Command Status
  uint8_t extErr;
  uint16_t rsv1;
  uint8_t taskTag;        // DW 5
  uint8_t lun;
  uint8_t iid;
  uint8_t rsv2;
  uint32_t rsv3[2];       // DW 6-7
};
static_assert (sizeof (PadMcqCqe) == 32, "UFSHCI 4.0 CQE must be 32 bytes");

static constexpr unsigned kPadMcqQueues = 4;
static constexpr unsigned kPadMcqDepth = 32; // 32 entries * 32B = 1024B per SQ and per CQ
static constexpr uint32_t kPadMcqQcfgStride = 0x40U;
static constexpr uint32_t kPadMcqOprBaseOff = 0x21000U; // 0x1da5000 - 0x1d84000 (stock OPD2404 FDT)
static constexpr uint32_t kPadMcqOprStride = 0x100U;
static constexpr uint32_t kPadMcqCqisVsOff = 0x08U;     // UFS_MEM_CQIS_VS inside 0x1da4000

struct PadMcqHwQueue {
  uint32_t id;
  uintptr_t cfgBase;
  uintptr_t sqdBase;      // OPR_SQD:  +0x0 SQHP, +0x4 SQTP, +0x8 SQRTC, +0xc SQCTI, +0x10 SQRTS
  uintptr_t cqdBase;      // OPR_CQD:  +0x0 CQHP, +0x4 CQTP
  uintptr_t cqisBase;     // OPR_CQIS: +0x0 CQIS, +0x4 CQIE
  uint32_t *sqe;          // kPadMcqDepth * 8 dwords (1024B)
  PadMcqCqe *cqe;         // kPadMcqDepth * 32B (1024B)
  uint64_t sqPhys;
  uint64_t cqPhys;
  uint32_t sqTail;
  uint32_t cqHead;
  IOSimpleLock *sqLock;
  IOSimpleLock *cqLock;
  volatile uint64_t submits;
  volatile uint64_t completes;
  volatile uint64_t irqs;
};

struct PadMcqState {
  bool probed;
  volatile bool active;
  bool coherentRings;
  const char *statusStr;
  OSSharedPtr<IOMemoryMap> cfgMap;
  OSSharedPtr<IOMemoryMap> sqdMap;
  OSSharedPtr<IOMemoryMap> vsMap;
  uintptr_t cfgBase;
  uintptr_t sqdBase;
  uintptr_t vsBase;
  IOBufferMemoryDescriptor *ringDma;
  uint8_t *ringVirt;
  uint64_t ringPhys;
  PadMcqHwQueue q[kPadMcqQueues];
  volatile uint32_t activeMask;
  volatile uint32_t slotOcs[kSlots];
  volatile uint64_t totalIrqs;
  volatile uint64_t totalPolls;
  volatile uint64_t unknownCqe;
  uint32_t nopOcs;
  uint32_t nopResp;
};
static PadMcqState gPadMcq = {};

extern "C" volatile int opd2404_ufs_coherent_enable;
extern "C" bool padUfsAsyncIrqClaimMcq (unsigned slotIdx);
extern "C" void padUfsAsyncIrqFlushWake (void);

extern "C" bool padMcqActive (void)
{
  return __atomic_load_n (&gPadMcq.active, __ATOMIC_ACQUIRE);
}

extern "C" bool padMcqSlotBusy (unsigned slotIdx)
{
  if (slotIdx >= kSlots) return true;
  return (__atomic_load_n (&gPadMcq.activeMask, __ATOMIC_ACQUIRE) & (1U << slotIdx)) != 0U;
}

extern "C" uint32_t padMcqSlotOcs (unsigned slotIdx)
{
  if (slotIdx >= kSlots) return 0x0fU;
  return __atomic_load_n (&gPadMcq.slotOcs[slotIdx], __ATOMIC_ACQUIRE);
}

static int padMcqSlotFromUcdPhys (uint64_t ucdPa)
{
  for (unsigned s = 0; s < gSlotCount; ++s) {
    if (gSlotGeom[s].ucdPhys == ucdPa) return static_cast<int> (s);
  }
  return -1;
}

static unsigned padMcqDrainCq (PadMcqHwQueue &hwq, bool fromIrq)
{
  IOInterruptState istate = IOSimpleLockLockDisableInterrupt (hwq.cqLock);
  const uint32_t cqtpBytes = read32 (hwq.cqdBase, 0x04);
  const uint32_t cqTail = (cqtpBytes >> 5) & (kPadMcqDepth - 1U);
  unsigned drained = 0;
  if (hwq.cqHead != cqTail) {
    __asm__ volatile ("dsb sy" ::: "memory");
    while (hwq.cqHead != cqTail) {
      PadMcqCqe *cqe = &hwq.cqe[hwq.cqHead];
      if (!gPadMcq.coherentRings) {
        cacheInvalidate (reinterpret_cast<const void *> (reinterpret_cast<uintptr_t> (cqe) & ~uintptr_t (63)), 64);
      }
      const uint64_t rawAddr = cqe->ucdBaseAddr;
      const uint8_t ocs = cqe->ocs;
      cqe->ucdBaseAddr = 0;
      if (!gPadMcq.coherentRings) {
        cacheCivac (reinterpret_cast<const void *> (reinterpret_cast<uintptr_t> (cqe) & ~uintptr_t (63)), 64);
      }
      hwq.cqHead = (hwq.cqHead + 1U) & (kPadMcqDepth - 1U);
      ++drained;
      if (!rawAddr) continue;
      const uint64_t ucdPa = rawAddr & ~0x7fULL;
      const int slotIdx = padMcqSlotFromUcdPhys (ucdPa);
      if (slotIdx < 0) {
        __atomic_fetch_add (&gPadMcq.unknownCqe, 1, __ATOMIC_RELAXED);
        continue;
      }
      const unsigned s = static_cast<unsigned> (slotIdx);
      __atomic_store_n (&gPadMcq.slotOcs[s], ocs, __ATOMIC_RELEASE);
      __atomic_and_fetch (&gPadMcq.activeMask, ~(1U << s), __ATOMIC_RELEASE);
      __atomic_and_fetch (&gOutstanding, ~gSlotGeom[s].bit, __ATOMIC_RELEASE);
      __atomic_store_n (&gSlotIssuedAt[s], 0, __ATOMIC_RELAXED);
      if (!padUfsAsyncIrqClaimMcq (s)) {
        if (fromIrq) {
          uint64_t clear = 0;
          __atomic_compare_exchange_n (&gSlotDoneAt[s], &clear, mach_absolute_time (), false, __ATOMIC_RELAXED, __ATOMIC_RELAXED);
        }
        __atomic_add_fetch (&gSlotGen[s], 1, __ATOMIC_RELEASE);
        thread_wakeup ((event_t) (uintptr_t) &gSlotGen[s]);
      }
    }
    __asm__ volatile ("dsb sy" ::: "memory");
    write32 (hwq.cqdBase, 0x00, hwq.cqHead * 32U); // REG_CQHP
    __asm__ volatile ("dsb sy" ::: "memory");
    __atomic_fetch_add (&hwq.completes, drained, __ATOMIC_RELAXED);
  }
  IOSimpleLockUnlockEnableInterrupt (hwq.cqLock, istate);
  return drained;
}

static void padMcqPollAllCqs (void)
{
  if (!padMcqActive ()) return;
  __atomic_fetch_add (&gPadMcq.totalPolls, 1, __ATOMIC_RELAXED);
  for (unsigned i = 0; i < kPadMcqQueues; ++i) {
    (void) padMcqDrainCq (gPadMcq.q[i], false);
  }
  padUfsAsyncIrqFlushWake ();
}

extern "C" uint32_t padMcqPollSlot (unsigned slotIdx)
{
  if (slotIdx >= kSlots) return 0;
  if (!(__atomic_load_n (&gPadMcq.activeMask, __ATOMIC_ACQUIRE) & (1U << slotIdx))) return 0;
  // In panic or polling mode, actively drain our queue's CQ; in IRQ mode just re-read activeMask.
  if (!hostInterruptMode ()) {
    (void) padMcqDrainCq (gPadMcq.q[slotIdx & (kPadMcqQueues - 1U)], false);
  }
  return (__atomic_load_n (&gPadMcq.activeMask, __ATOMIC_ACQUIRE) & (1U << slotIdx)) ? 1U : 0U;
}

extern "C" void padMcqSubmit (unsigned slotIdx, const uint32_t words[8])
{
  PadMcqHwQueue &hwq = gPadMcq.q[slotIdx & (kPadMcqQueues - 1U)];
  __atomic_store_n (&gPadMcq.slotOcs[slotIdx], 0x0fU, __ATOMIC_RELEASE);
  __atomic_or_fetch (&gPadMcq.activeMask, 1U << slotIdx, __ATOMIC_RELEASE);

  IOInterruptState istate = IOSimpleLockLockDisableInterrupt (hwq.sqLock);
  uint32_t *dst = hwq.sqe + hwq.sqTail * 8U;
  for (unsigned i = 0; i < 8; ++i) dst[i] = words[i];
  if (gPadMcq.coherentRings) {
    __asm__ volatile ("dsb sy" ::: "memory");
  } else {
    cacheCivac (dst, 32);
  }
  hwq.sqTail = (hwq.sqTail + 1U) & (kPadMcqDepth - 1U);
  write32 (hwq.sqdBase, 0x04, hwq.sqTail * 32U); // REG_SQTP
  __asm__ volatile ("dsb sy" ::: "memory");
  __atomic_fetch_add (&hwq.submits, 1, __ATOMIC_RELAXED);
  IOSimpleLockUnlockEnableInterrupt (hwq.sqLock, istate);
}

extern "C" bool padMcqInterrupt (void)
{
  if (!__atomic_load_n (&gPadMcq.active, __ATOMIC_ACQUIRE)) return false;
  const uint32_t is = read32 (gHost.hc, 0x20);
  if (!(is & (1U << 20))) {
    if (is & 1U) {
      write32 (gHost.hc, 0x20, 1U);
      __asm__ volatile ("dsb sy" ::: "memory");
    }
    return true;
  }
  __atomic_add_fetch (&gIrqCount, 1, __ATOMIC_RELEASE);
  __atomic_fetch_add (&native_ufs_irqs, 1, __ATOMIC_RELAXED);
  __atomic_fetch_add (&gPadMcq.totalIrqs, 1, __ATOMIC_RELAXED);

  uint32_t cqMask = gPadMcq.vsBase ? read32 (gPadMcq.vsBase, kPadMcqCqisVsOff) : 0U;
  cqMask &= ((1U << kPadMcqQueues) - 1U);
  if (!cqMask) {
    // Fallback if CQIS_VS is masked or clear: check each queue's CQIS directly.
    for (unsigned i = 0; i < kPadMcqQueues; ++i) {
      if (read32 (gPadMcq.q[i].cqisBase, 0x00) & 1U) cqMask |= (1U << i);
    }
  }
  while (cqMask) {
    const unsigned qid = static_cast<unsigned> (__builtin_ctz (cqMask));
    cqMask &= cqMask - 1U;
    PadMcqHwQueue &hwq = gPadMcq.q[qid];
    write32 (hwq.cqisBase, 0x00, 1U); // Clear CQIS.TEPS before draining
    __asm__ volatile ("dsb sy" ::: "memory");
    __atomic_fetch_add (&hwq.irqs, 1, __ATOMIC_RELAXED);
    (void) padMcqDrainCq (hwq, true);
  }
  write32 (gHost.hc, 0x20, 1U << 20); // Clear IS.CQES
  __asm__ volatile ("dsb sy" ::: "memory");
  padUfsAsyncIrqFlushWake ();
  return true;
}

static void padUfsMcqInit (void)
{
  if (gPadMcq.probed) return;
  gPadMcq.probed = true;
  gPadMcq.statusStr = "disabled";

  uint32_t mcqArg = 1;
  PE_parse_boot_argn ("opd2404-ufs-mcq", &mcqArg, sizeof (mcqArg));
  if (!mcqArg) return;
  if (!gHost.ready || gHost.poisoned || !gHost.hc || !gSlotLock || !hostInterruptMode ()) {
    gPadMcq.statusStr = "host-not-ready";
    return;
  }
  const uint32_t cap = read32 (gHost.hc, 0x00);
  const uint32_t mcqCap = read32 (gHost.hc, 0x04);
  const uint32_t ver = read32 (gHost.hc, 0x08);
  const uint32_t maxq = (mcqCap & 0xffU) + 1U;
  const uint32_t qcfgPtr = (mcqCap >> 16) & 0xffU;
  if (ver < 0x400U || !(cap & (1U << 30)) || !(mcqCap & (1U << 8)) || maxq < kPadMcqQueues || !qcfgPtr) {
    gPadMcq.statusStr = "unsupported";
    return;
  }

  // Map MCQ Config (ufs_mem + QCFGPTR * 0x200), SQD/OPR (0x1da5000), and VS (0x1da4000).
  const uint64_t cfgPhys = UFS_HC_BASE + static_cast<uint64_t> (qcfgPtr) * 0x200ULL;
  gPadMcq.cfgBase = mapPhys (cfgPhys, 0x2000, gPadMcq.cfgMap);
  gPadMcq.sqdBase = mapPhys (0x01da5000ULL, 0x2000, gPadMcq.sqdMap);
  gPadMcq.vsBase = mapPhys (0x01da4000ULL, 0x10, gPadMcq.vsMap);
  if (!gPadMcq.cfgBase || !gPadMcq.sqdBase || !gPadMcq.vsBase) {
    gPadMcq.statusStr = "mmio-map-fail";
    return;
  }

  // Allocate one physically contiguous 16 KiB DMA buffer holding 4 SQs (4*1 KiB) + 4 CQs (4*1 KiB).
  const bool wide = (cap & 0x01000000U) != 0U;
  gPadMcq.coherentRings = (__atomic_load_n (&opd2404_ufs_coherent_enable, __ATOMIC_ACQUIRE) != 0);
  gPadMcq.ringDma = hostContiguous (16384, 0, wide, &gPadMcq.ringVirt, &gPadMcq.ringPhys);
  if (!gPadMcq.ringDma) {
    gPadMcq.statusStr = "dma-alloc-fail";
    return;
  }
  for (unsigned i = 0; i < kPadMcqQueues; ++i) {
    PadMcqHwQueue &hwq = gPadMcq.q[i];
    hwq.id = i;
    hwq.cfgBase = gPadMcq.cfgBase + i * kPadMcqQcfgStride;
    hwq.sqdBase = gPadMcq.sqdBase + i * kPadMcqOprStride;
    hwq.cqdBase = gPadMcq.sqdBase + 0x80U + i * kPadMcqOprStride;
    hwq.cqisBase = gPadMcq.sqdBase + 0xc0U + i * kPadMcqOprStride;
    const uint32_t sqOff = i * (kPadMcqDepth * 32U);
    const uint32_t cqOff = 4096U + i * (kPadMcqDepth * 32U);
    hwq.sqe = reinterpret_cast<uint32_t *> (gPadMcq.ringVirt + sqOff);
    hwq.cqe = reinterpret_cast<PadMcqCqe *> (gPadMcq.ringVirt + cqOff);
    hwq.sqPhys = gPadMcq.ringPhys + sqOff;
    hwq.cqPhys = gPadMcq.ringPhys + cqOff;
    hwq.sqTail = 0;
    hwq.cqHead = 0;
    hwq.sqLock = IOSimpleLockAlloc ();
    hwq.cqLock = IOSimpleLockAlloc ();
    if (!hwq.sqLock || !hwq.cqLock) {
      gPadMcq.statusStr = "lock-alloc-fail";
      return;
    }
  }

  // Drain all legacy SDB commands while holding gSlotLock so no new slots can be taken during transition.
  IOLockLock (gSlotLock);
  bool drained = false;
  for (unsigned wait = 0; wait < 2000; ++wait) {
    if (gSlotsBusy == 0U && read32 (gHost.hc, 0x58) == 0U) {
      drained = true;
      break;
    }
    IOLockUnlock (gSlotLock);
    IODelay (250);
    IOLockLock (gSlotLock);
  }
  if (!drained) {
    IOLockUnlock (gSlotLock);
    gPadMcq.statusStr = "sdb-drain-timeout";
    return;
  }

  // Stop legacy SDB request list & mask legacy UTRCE.
  hostWrite (0x24, 0);
  hostWrite (0x60, 0);
  if (!hostWaitRegister (0x60, 1, 0)) {
    hostWrite (0x60, 1);
    hostWrite (0x24, 1);
    IOLockUnlock (gSlotLock);
    gPadMcq.statusStr = "utrl-stop-timeout";
    return;
  }

  // Follow Linux ufshcd.c exact first-enable order:
  // 1. Enable MCQ_MODE_SELECT in REG_UFS_MEM_CFG (0x300) first.
  const uint32_t memCfgBefore = read32 (gHost.hc, 0x300);
  hostWrite (0x300, memCfgBefore | 1U);

  // 2. Program all 4 SQ/CQ pairs (SQLBA/SQUBA/SQDAO/SQISAO/CQLBA/CQUBA/CQDAO/CQISAO/CQIE/CQATTR/SQATTR).
  const uint32_t qsize = kPadMcqDepth * 8U - 1U;
  for (unsigned i = 0; i < kPadMcqQueues; ++i) {
    PadMcqHwQueue &hwq = gPadMcq.q[i];
    write32 (hwq.cfgBase, 0x04, static_cast<uint32_t> (hwq.sqPhys));
    write32 (hwq.cfgBase, 0x08, static_cast<uint32_t> (hwq.sqPhys >> 32));
    write32 (hwq.cfgBase, 0x0c, kPadMcqOprBaseOff + 0x00U + i * kPadMcqOprStride);
    write32 (hwq.cfgBase, 0x10, kPadMcqOprBaseOff + 0x40U + i * kPadMcqOprStride);
    write32 (hwq.cfgBase, 0x24, static_cast<uint32_t> (hwq.cqPhys));
    write32 (hwq.cfgBase, 0x28, static_cast<uint32_t> (hwq.cqPhys >> 32));
    write32 (hwq.cfgBase, 0x2c, kPadMcqOprBaseOff + 0x80U + i * kPadMcqOprStride);
    write32 (hwq.cfgBase, 0x30, kPadMcqOprBaseOff + 0xc0U + i * kPadMcqOprStride);
    write32 (hwq.cqisBase, 0x00, 0xffffffffU); // Clear stale CQIS
    write32 (hwq.cqisBase, 0x04, 1U);          // Enable CQ Tail Entry Push IRQ
    write32 (hwq.cfgBase, 0x20, (1U << 31) | qsize);                // CQATTR: enable CQ
    write32 (hwq.cfgBase, 0x00, (1U << 31) | (i << 16) | qsize);    // SQATTR: enable SQ -> CQ i
    __asm__ volatile ("dsb sy" ::: "memory");
  }

  // 3. Configure MAC = 31 (32 active commands) in REG_UFS_MCQ_CFG (0x380).
  uint32_t mcqCfgReg = read32 (gHost.hc, 0x380);
  mcqCfgReg &= ~(0x1ffU << 8);
  mcqCfgReg |= (31U << 8);
  hostWrite (0x380, mcqCfgReg);

  // 4. Arm gPadMcq.active BEFORE unmasking IE bit 20 so no MCQ IRQ can land in legacy handler.
  __atomic_store_n (&gPadMcq.active, true, __ATOMIC_RELEASE);
  hostWrite (0x20, 0xffffffffU);
  hostWrite (0x24, 1U << 20);

  // 5. Immediate NOP OUT live self-test on SQ0 -> CQ0 while gSlotLock is still held!
  const UfsSlot slot0 = ufsSlot (0);
  bzero (slot0.ucd, kPrdtOffset + 16);
  slot0.ucd[0] = 0x00; // NOP OUT
  slot0.ucd[3] = 0x7a; // test tag
  cacheCivac (slot0.ucd, kPrdtOffset + 16);
  uint32_t w[8] = {};
  w[0] = 0x10000000U | (1U << 24);
  w[2] = 0x0fU;
  w[4] = static_cast<uint32_t> (slot0.ucdPhys);
  w[5] = static_cast<uint32_t> (slot0.ucdPhys >> 32);
  w[6] = (512U >> 2) | ((kRspOffset >> 2) << 16);
  w[7] = ((kPrdtOffset >> 2) << 16);

  padMcqSubmit (0, w);

  bool nopOk = false;
  for (unsigned poll = 0; poll < 50000; ++poll) {
    if (!padMcqSlotBusy (0)) {
      nopOk = true;
      break;
    }
    if ((poll & 0x3f) == 0x3f) (void) padMcqDrainCq (gPadMcq.q[0], false);
    IODelay (2);
  }
  uint32_t ocs = padMcqSlotOcs (0);
  uint32_t rspWord = 0;
  if (nopOk) {
    cacheInvalidate (slot0.ucd, kPrdtOffset);
    const uint8_t *rsp = slot0.ucd + kRspOffset;
    rspWord = loadBe32 (rsp);
    nopOk = (ocs == 0U && rsp[0] == 0x20 && rsp[3] == 0x7a && rsp[6] == 0 && rsp[7] == 0);
  }
  gPadMcq.nopOcs = ocs;
  gPadMcq.nopResp = rspWord;

  if (!nopOk) {
    // Clean rollback to legacy SDB! Mask IE first before clearing active.
    hostWrite (0x24, 0);
    __atomic_store_n (&gPadMcq.active, false, __ATOMIC_RELEASE);
    __atomic_store_n (&gPadMcq.activeMask, 0U, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < kPadMcqQueues; ++i) {
      write32 (gPadMcq.q[i].cfgBase, 0x00, 0);
      write32 (gPadMcq.q[i].cfgBase, 0x20, 0);
      write32 (gPadMcq.q[i].cqisBase, 0x04, 0);
    }
    hostWrite (0x300, memCfgBefore & ~1U);
    hostWrite (0x20, 0xffffffffU);
    hostWrite (0x60, 1);
    (void) hostWaitRegister (0x60, 1, 1);
    hostWrite (0x24, 1);
    gPadMcq.statusStr = "nop-selftest-fail";
    IOLockUnlock (gSlotLock);
    IOLog ("OPD2404 UFS MCQ: NOP selftest failed ocs=%x rsp=%08x, rolled back to SDB\n", ocs, rspWord);
    return;
  }

  gPadMcq.statusStr = "active";
  IOLockUnlock (gSlotLock);
  IOLog ("OPD2404 UFS MCQ: active queues=%u depth=%u mcfg=%08x nop=%08x\n",
         kPadMcqQueues, kPadMcqDepth, read32 (gHost.hc, 0x300), rspWord);
}

extern "C" int opd2404_ufs_mcq_trigger (int mode)
{
  if (mode == 1) {
    gPadMcq.probed = false;
    padUfsMcqInit ();
    return padMcqActive () ? 0 : -5;
  }
  return 0;
}

extern "C" unsigned opd2404_ufs_mcq_report (char *out, size_t size)
{
  if (!out || !size) return 0;
  const uint32_t mcfg = gHost.hc ? read32 (gHost.hc, 0x300) : 0;
  const uint32_t mcqCfg = gHost.hc ? read32 (gHost.hc, 0x380) : 0;
  const uint32_t ie = gHost.hc ? read32 (gHost.hc, 0x24) : 0;
  int n = snprintf (out, size,
                    "OPD2404 UFS MCQ: active=%u status=%s queues=%u depth=%u coh=%u "
                    "mcfg=%08x mcqcfg=%08x ie=%08x nop=(ocs=%x,rsp=%08x) "
                    "irqs=%llu polls=%llu unk=%llu",
                    padMcqActive () ? 1U : 0U,
                    gPadMcq.statusStr ? gPadMcq.statusStr : "none",
                    kPadMcqQueues, kPadMcqDepth, gPadMcq.coherentRings ? 1U : 0U,
                    mcfg, mcqCfg, ie, gPadMcq.nopOcs, gPadMcq.nopResp,
                    static_cast<unsigned long long> (__atomic_load_n (&gPadMcq.totalIrqs, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (__atomic_load_n (&gPadMcq.totalPolls, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (__atomic_load_n (&gPadMcq.unknownCqe, __ATOMIC_RELAXED)));
  for (unsigned i = 0; i < kPadMcqQueues && n > 0 && static_cast<size_t> (n) < size; ++i) {
    const PadMcqHwQueue &hwq = gPadMcq.q[i];
    const uint32_t sqhp = hwq.sqdBase ? read32 (hwq.sqdBase, 0x00) : 0;
    const uint32_t sqtp = hwq.sqdBase ? read32 (hwq.sqdBase, 0x04) : 0;
    const uint32_t cqhp = hwq.cqdBase ? read32 (hwq.cqdBase, 0x00) : 0;
    const uint32_t cqtp = hwq.cqdBase ? read32 (hwq.cqdBase, 0x04) : 0;
    const int w = snprintf (out + n, size - static_cast<size_t> (n),
                            "\n  q%u: sub=%llu cmp=%llu irq=%llu sq=%u/%u cq=%u/%u",
                            i,
                            static_cast<unsigned long long> (__atomic_load_n (&hwq.submits, __ATOMIC_RELAXED)),
                            static_cast<unsigned long long> (__atomic_load_n (&hwq.completes, __ATOMIC_RELAXED)),
                            static_cast<unsigned long long> (__atomic_load_n (&hwq.irqs, __ATOMIC_RELAXED)),
                            sqhp >> 5, sqtp >> 5, cqhp >> 5, cqtp >> 5);
    if (w > 0) n += w;
  }
  if (n > 0 && static_cast<size_t> (n) < size - 1) {
    out[n++] = '\n';
    out[n] = '\0';
  }
  return n > 0 ? static_cast<unsigned> (n < static_cast<int> (size) ? n : static_cast<int> (size - 1)) : 0;
}
