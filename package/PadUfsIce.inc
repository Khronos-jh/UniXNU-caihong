// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8650 UFS Inline Crypto Engine (ICE) hardware AES-XTS offload via Qualcomm SCM ES.
// Included after PadUfsMcq.inc and before DirectUfsData.inc in the generated NativeUfs.cpp.

// Weak imports into XNU's BSD cprotect / bufattr layer (statically linked when CONFIG_PROTECT is active).
extern "C" {
struct cpx;
extern struct cpx *bufattr_cpx (bufattr_t bap) __attribute__((weak_import));
extern uint64_t bufattr_cpoff (bufattr_t bap) __attribute__((weak_import));
extern bool cpx_has_key (const struct cpx *cpx) __attribute__((weak_import));
extern bool cpx_is_sep_wrapped_key (const struct cpx *cpx) __attribute__((weak_import));
extern bool cpx_use_offset_for_iv (const struct cpx *cpx) __attribute__((weak_import));
extern uint16_t cpx_key_len (const struct cpx *cpx) __attribute__((weak_import));
extern void *cpx_key (const struct cpx *cpx) __attribute__((weak_import));
extern const void *g_crypto_funcs __attribute__((weak_import));
}

// Qualcomm SCM Enterprise Security (QCOM_SCM_SVC_ES = 0x10) SMC64 IDs.
static constexpr uint64_t kPadScmEsInvalidateKey = 0x42001003ULL;
static constexpr uint64_t kPadScmEsConfigSetKey  = 0x42001004ULL;
static constexpr uint32_t kPadScmIceCipherAes128Xts = 0U;
static constexpr uint32_t kPadScmIceCipherAes256Xts = 3U;

// SM8650 ICE MMIO window (0x1d88000, size 0x8000 from stock OPD2404 FDT).
static constexpr uint64_t kPadIcePhysBase = 0x01d88000ULL;
static constexpr uint64_t kPadIcePhysSize = 0x8000ULL;
static constexpr uint32_t kPadIceRegControl   = 0x0000U;
static constexpr uint32_t kPadIceRegVersion   = 0x0008U;
static constexpr uint32_t kPadIceRegFuse      = 0x0010U;
static constexpr uint32_t kPadIceRegBist      = 0x0070U;
static constexpr uint32_t kPadIceRegAdvCtrl   = 0x1000U;

static constexpr unsigned kPadIceMaxSlots     = 64;
static constexpr unsigned kPadIceDataSlots    = 63; // 0..62 for live I/O, 63 reserved for self-test

// Per-UFS-slot crypto descriptor (read by hostIssue() via padIceApplyUtrd()).
struct PadSlotCrypto {
  bool enabled;
  uint8_t keyslot;
  uint64_t dun;
};
static PadSlotCrypto gPadSlotCrypto[kSlots] = {};

struct PadIceSlotEntry {
  bool valid;
  uint8_t cipher;
  uint8_t keyLen;
  uint8_t dusize512;
  uint32_t refCount;
  uint64_t lastUsed;
  uint64_t keyHash;
  uint8_t keyRaw[64];
};

struct PadIceState {
  bool probed;
  bool ready;
  bool selftestRun;
  bool selftestPass;
  const char *statusStr;
  OSSharedPtr<IOMemoryMap> iceMap;
  uintptr_t iceBase;
  IOBufferMemoryDescriptor *scmDma;
  uint8_t *scmVirt;
  uint64_t scmPhys;
  IOLock *lock;
  uint32_t version;
  uint32_t fuse;
  uint32_t ctrlBefore;
  uint32_t ctrlAfter;
  uint32_t bist;
  uint32_t hceBefore;
  uint32_t hceAfter;
  uint32_t gccIceBefore;
  uint32_t gccIceAfter;
  uint32_t gccRcgCmd;
  uint32_t gccRcgCfg;
  uint32_t numKeyslots;
  int64_t lastSetRc;
  int64_t lastInvRc;
  uint32_t testPlainW0;
  uint32_t testIceW0;
  uint32_t testSwW0;
  uint32_t testMatchBytes;
  uint64_t keyProgramOps;
  uint64_t keyEvictOps;
  uint64_t keyCacheHits;
  uint64_t keyCacheMisses;
  volatile uint64_t encReads;
  volatile uint64_t encWrites;
  volatile uint64_t sepSkipped;
  uint64_t lruClock;
  PadIceSlotEntry slots[kPadIceMaxSlots];
};
static PadIceState gPadIce = {};

// Qualcomm SMC64 call supporting > 3 arguments (x5 = PA of uint64_t ext[7] holding arg3..arg9).
static PadScmResult padScmCall5 (uint64_t function, uint32_t arginfo,
                                 uint64_t arg0, uint64_t arg1, uint64_t arg2, uint64_t extPhys)
{
  return padScmCall (function, arginfo, arg0, arg1, arg2, extPhys);
}

static uint64_t padIceHashKey (const uint8_t *key, uint32_t len)
{
  uint64_t h = 0xcbf29ce484222325ULL;
  for (uint32_t i = 0; i < len; ++i) {
    h ^= key[i];
    h *= 0x100000001b3ULL;
  }
  return h;
}

// Program raw AES-128-XTS (32B) or AES-256-XTS (64B) key into ICE hardware keyslot via TrustZone SCM.
// Caller must hold gPadIce.lock.
static int64_t padUfsIceProgramSlotLocked (unsigned slot, const uint8_t *rawKey, uint32_t keyLen,
                                           uint32_t cipher, uint32_t dusize512)
{
  if (!gPadIce.scmVirt || (keyLen != 32U && keyLen != 64U) || slot >= gPadIce.numKeyslots) return -22;
  // Qualcomm ICE SCM requires every 32-bit word of the raw key to be big-endian (__cpu_to_be32s).
  uint32_t *dstWords = reinterpret_cast<uint32_t *> (gPadIce.scmVirt);
  const uint32_t *srcWords = reinterpret_cast<const uint32_t *> (rawKey);
  const unsigned wordCount = keyLen / 4U;
  for (unsigned i = 0; i < wordCount; ++i) {
    dstWords[i] = __builtin_bswap32 (srcWords[i]);
  }
  uint64_t *ext = reinterpret_cast<uint64_t *> (gPadIce.scmVirt + 64);
  bzero (ext, 64);
  ext[0] = cipher;
  ext[1] = dusize512;
  cacheCivac (gPadIce.scmVirt, 128);

  // QCOM_SCM_ARGS(5, VAL, RW, VAL, VAL, VAL) = 5 | (2 << 6) = 0x85
  const PadScmResult r = padScmCall5 (kPadScmEsConfigSetKey, 0x85U,
                                      slot, gPadIce.scmPhys, keyLen, gPadIce.scmPhys + 64);
  // Zero sensitive key bytes from DMA page immediately after TrustZone consumes them.
  bzero (gPadIce.scmVirt, 128);
  cacheCivac (gPadIce.scmVirt, 128);

  gPadIce.lastSetRc = r.transport;
  if (r.transport == 0) ++gPadIce.keyProgramOps;
  return r.transport;
}

static int64_t padUfsIceEvictSlotLocked (unsigned slot)
{
  if (slot >= gPadIce.numKeyslots) return -22;
  const PadScmResult r = padScmCall (kPadScmEsInvalidateKey, 1U, slot);
  gPadIce.lastInvRc = r.transport;
  if (r.transport == 0) ++gPadIce.keyEvictOps;
  return r.transport;
}

extern "C" bool padUfsIceReady (void)
{
  return gPadIce.ready;
}

extern "C" void padIceApplyUtrd (unsigned slotIdx, uint32_t words[8])
{
  if (slotIdx >= kSlots) return;
  const PadSlotCrypto &cr = gPadSlotCrypto[slotIdx];
  if (!cr.enabled) return;
  words[0] |= (1U << 23) | static_cast<uint32_t> (cr.keyslot & 0xffU);
  words[1] = static_cast<uint32_t> (cr.dun & 0xffffffffULL);
  words[3] = static_cast<uint32_t> (cr.dun >> 32);
}

static bool padUfsIceAcquireSlot (const uint8_t *rawKey, uint32_t keyLen, uint8_t *outSlot)
{
  if (!gPadIce.ready || !gPadIce.lock || !rawKey || !outSlot) return false;
  if (keyLen != 32U && keyLen != 64U) return false;
  const uint8_t cipher = (keyLen == 64U) ? kPadScmIceCipherAes256Xts : kPadScmIceCipherAes128Xts;
  const uint64_t hash = padIceHashKey (rawKey, keyLen);
  const unsigned maxUsable = gPadIce.numKeyslots > 1U ? gPadIce.numKeyslots - 1U : 0U;
  if (!maxUsable) return false;

  IOLockLock (gPadIce.lock);
  const uint64_t tick = ++gPadIce.lruClock;
  // 1. Fast hit on already-programmed hardware keyslot.
  for (unsigned s = 0; s < maxUsable; ++s) {
    PadIceSlotEntry &e = gPadIce.slots[s];
    if (e.valid && e.keyLen == keyLen && e.cipher == cipher && e.keyHash == hash &&
        memcmp (e.keyRaw, rawKey, keyLen) == 0) {
      ++e.refCount;
      e.lastUsed = tick;
      ++gPadIce.keyCacheHits;
      *outSlot = static_cast<uint8_t> (s);
      IOLockUnlock (gPadIce.lock);
      return true;
    }
  }
  ++gPadIce.keyCacheMisses;

  // 2. Find an empty slot or LRU unreferenced victim.
  int victim = -1;
  uint64_t oldest = ~0ULL;
  for (unsigned s = 0; s < maxUsable; ++s) {
    const PadIceSlotEntry &e = gPadIce.slots[s];
    if (!e.valid) {
      victim = static_cast<int> (s);
      break;
    }
    if (e.refCount == 0U && e.lastUsed < oldest) {
      oldest = e.lastUsed;
      victim = static_cast<int> (s);
    }
  }
  if (victim < 0) {
    IOLockUnlock (gPadIce.lock);
    return false;
  }
  const unsigned vs = static_cast<unsigned> (victim);
  if (gPadIce.slots[vs].valid) {
    (void) padUfsIceEvictSlotLocked (vs);
    bzero (&gPadIce.slots[vs], sizeof (PadIceSlotEntry));
  }
  if (padUfsIceProgramSlotLocked (vs, rawKey, keyLen, cipher, 8U /* 4096B */) != 0) {
    IOLockUnlock (gPadIce.lock);
    return false;
  }
  PadIceSlotEntry &dst = gPadIce.slots[vs];
  dst.valid = true;
  dst.cipher = cipher;
  dst.keyLen = static_cast<uint8_t> (keyLen);
  dst.dusize512 = 8U;
  dst.refCount = 1U;
  dst.lastUsed = tick;
  dst.keyHash = hash;
  memcpy (dst.keyRaw, rawKey, keyLen);
  *outSlot = static_cast<uint8_t> (vs);
  IOLockUnlock (gPadIce.lock);
  return true;
}

static void padUfsIceReleaseSlot (uint8_t slot)
{
  if (!gPadIce.lock || slot >= kPadIceDataSlots) return;
  IOLockLock (gPadIce.lock);
  if (gPadIce.slots[slot].refCount > 0U) --gPadIce.slots[slot].refCount;
  IOLockUnlock (gPadIce.lock);
}

// Inspect macOS IOStorageAttributes->bufattr for a raw AES-XTS cpx key and acquire an ICE keyslot.
static bool padUfsIcePrepareFromAttrs (IOStorageAttributes *attributes, uint64_t relBlock,
                                       bool write, PadSlotCrypto *out)
{
  out->enabled = false;
  out->keyslot = 0;
  out->dun = 0;
  if (!gPadIce.ready || !attributes || !attributes->bufattr) return false;
  if (!&bufattr_cpx || !&cpx_has_key || !&cpx_key_len || !&cpx_key) return false;
  struct cpx *cpx = bufattr_cpx (attributes->bufattr);
  if (!cpx || !cpx_has_key (cpx)) return false;
  if (&cpx_is_sep_wrapped_key && cpx_is_sep_wrapped_key (cpx)) {
    __atomic_fetch_add (&gPadIce.sepSkipped, 1, __ATOMIC_RELAXED);
    return false;
  }
  const uint16_t klen = cpx_key_len (cpx);
  if (klen != 32U && klen != 64U) return false;
  const uint8_t *rawKey = static_cast<const uint8_t *> (cpx_key (cpx));
  if (!rawKey) return false;
  uint8_t keyslot = 0;
  if (!padUfsIceAcquireSlot (rawKey, klen, &keyslot)) return false;
  uint64_t dun = relBlock;
  if (&cpx_use_offset_for_iv && &bufattr_cpoff && cpx_use_offset_for_iv (cpx)) {
    dun = bufattr_cpoff (attributes->bufattr) >> 12;
  }
  out->enabled = true;
  out->keyslot = keyslot;
  out->dun = dun;
  __atomic_fetch_add (write ? &gPadIce.encWrites : &gPadIce.encReads, 1, __ATOMIC_RELAXED);
  return true;
}

// 100% read-only cryptographic proof on reserved keyslot 63:
// Reads LUN 0 LBA 1 ("EFI PART") unencrypted and via ICE hardware AES-256-XTS (DUN=0x1234),
// then compares all 4096 bytes against XNU corecrypto xts_decrypt(). Zero disk writes!
extern "C" int opd2404_ufs_ice_selftest (void)
{
  if (!gPadIce.ready || !gPadIce.lock || !gHost.ready || gHost.poisoned) return -19;
  const unsigned testSlot = gPadIce.numKeyslots - 1U;
  static constexpr uint64_t kTestDun = 0x1234ULL;
  uint8_t testKey[64];
  for (unsigned i = 0; i < 64; ++i) testKey[i] = static_cast<uint8_t> (0x10U + i * 3U);

  uint8_t *plain = static_cast<uint8_t *> (IOMalloc (4096));
  uint8_t *iceDec = static_cast<uint8_t *> (IOMalloc (4096));
  uint8_t *swDec = static_cast<uint8_t *> (IOMalloc (4096));
  if (!plain || !iceDec || !swDec) {
    if (plain) IOFree (plain, 4096);
    if (iceDec) IOFree (iceDec, 4096);
    if (swDec) IOFree (swDec, 4096);
    return -12;
  }

  gPadIce.selftestRun = true;
  gPadIce.selftestPass = false;
  gPadIce.testMatchBytes = 0;

  // 1. Read immutable LUN 0 LBA 1 unencrypted.
  if (hostRead4k (0, 1, 1, plain) != kIOReturnSuccess || memcmp (plain, "EFI PART", 8) != 0) {
    IOFree (plain, 4096); IOFree (iceDec, 4096); IOFree (swDec, 4096);
    return -5;
  }

  // 2. Program testKey into reserved keyslot 63 via TrustZone SCM.
  IOLockLock (gPadIce.lock);
  const int64_t setRc = padUfsIceProgramSlotLocked (testSlot, testKey, 64U, kPadScmIceCipherAes256Xts, 8U);
  IOLockUnlock (gPadIce.lock);
  if (setRc != 0) {
    IOFree (plain, 4096); IOFree (iceDec, 4096); IOFree (swDec, 4096);
    return -22;
  }

  // 3. Read LUN 0 LBA 1 through SM8650 ICE hardware AES-256-XTS decrypt (CE=1, CCI=63, DUN=0x1234).
  bool pooled = false;
  const UfsSlot slot = hostSlotTake (&pooled);
  gPadSlotCrypto[slot.index] = { true, static_cast<uint8_t> (testSlot), kTestDun };
  uint8_t cdb[10] = { 0x28, 0, 0, 0, 0, 1, 0, 0, 1, 0 };
  uint32_t scsi = 0;
  const IOReturn rdSt = hostScsiDir (slot, 0, cdb, 10, 2U, 4096U, 2000000U, &scsi);
  gPadSlotCrypto[slot.index].enabled = false;
  if (rdSt == kIOReturnSuccess) {
    memcpy (iceDec, slot.data, 4096);
  }
  hostSlotGive (slot, pooled);

  // 4. Evict reserved keyslot 63 cleanly.
  IOLockLock (gPadIce.lock);
  (void) padUfsIceEvictSlotLocked (testSlot);
  IOLockUnlock (gPadIce.lock);

  int rc = -5;
  if (rdSt == kIOReturnSuccess) {
    memcpy (&gPadIce.testPlainW0, plain, 4);
    memcpy (&gPadIce.testIceW0, iceDec, 4);
    const bool transformed = (memcmp (iceDec, plain, 4096) != 0);
    if (&g_crypto_funcs && g_crypto_funcs) {
      symmetric_xts *xts = static_cast<symmetric_xts *> (IOMalloc (sizeof (symmetric_xts)));
      if (xts) {
        bzero (xts, sizeof (symmetric_xts));
        uint8_t iv[16] = {};
        for (unsigned b = 0; b < 8; ++b) iv[b] = static_cast<uint8_t> (kTestDun >> (b * 8));
        if (xts_start (0, nullptr, testKey, 32, testKey + 32, 32, 0, 0, xts) == 0 &&
            xts_decrypt (plain, 4096, swDec, iv, xts) == 0) {
          memcpy (&gPadIce.testSwW0, swDec, 4);
          uint32_t matched = 0;
          for (unsigned i = 0; i < 4096; ++i) {
            if (iceDec[i] == swDec[i]) ++matched;
          }
          gPadIce.testMatchBytes = matched;
          if (transformed && matched == 4096U) {
            gPadIce.selftestPass = true;
            rc = 0;
          } else {
            rc = -74; // EBADMSG: mismatch between ICE HW and corecrypto AES-256-XTS
          }
        }
        xts_done (xts);
        IOFree (xts, sizeof (symmetric_xts));
      }
    } else if (transformed) {
      // corecrypto not yet registered; hardware transformation succeeded cleanly.
      rc = 0;
    }
  }
  bzero (testKey, sizeof (testKey));
  IOFree (plain, 4096);
  IOFree (iceDec, 4096);
  IOFree (swDec, 4096);
  return rc;
}

static void padUfsIceInit (void)
{
  if (gPadIce.probed) return;
  gPadIce.probed = true;
  gPadIce.statusStr = "disabled";

  uint32_t iceArg = 1;
  PE_parse_boot_argn ("opd2404-ufs-ice", &iceArg, sizeof (iceArg));
  if (!iceArg) return;
  if (!gHost.ready || gHost.poisoned || !gHost.hc) {
    gPadIce.statusStr = "host-not-ready";
    return;
  }
  const uint32_t cap = read32 (gHost.hc, 0x00);
  if (!(cap & (1U << 28))) {
    gPadIce.statusStr = "no-cap";
    return;
  }
  const uint32_t ccap = read32 (gHost.hc, 0x100);
  uint32_t slots = ((ccap >> 8) & 0xffU) + 1U;
  if (slots > kPadIceMaxSlots) slots = kPadIceMaxSlots;
  gPadIce.numKeyslots = slots;

  // Ensure gcc_ufs_phy_ice_core_clk_src (RCG 0x177080) and branch (CBCR 0x177074) are clocked
  // BEFORE touching 0x1d88000 (an unclocked ICE MMIO read triggers an immediate NoC SError).
  bool iceClockOn = false;
  {
    OSSharedPtr<IOMemoryMap> gccMap;
    uintptr_t gcc = mapPhys (GCC_BASE + 0x77000ULL, 0x1000, gccMap);
    if (gcc) {
      const uint32_t cbcr = read32 (gcc, GCC_UFS_PHY_ICE_CORE_ENABLE - 0x77000U);
      const uint32_t cmd = read32 (gcc, 0x80U);
      const uint32_t cfg = read32 (gcc, 0x84U);
      gPadIce.gccIceBefore = cbcr;
      gPadIce.gccRcgCmd = cmd;
      gPadIce.gccRcgCfg = cfg;
      if ((cmd & 0x80000000U) != 0U || (cfg & 0x700U) == 0U) {
        // Park-safe 100 MHz from GCC_GPLL0_OUT_EVEN (src_sel=6, hid_div=5 -> div 3).
        write32 (gcc, 0x84U, 0x00000605U);
        __asm__ volatile ("dsb sy" ::: "memory");
        write32 (gcc, 0x80U, (cmd & ~0x3U) | 0x3U); // ROOT_EN | UPDATE
        __asm__ volatile ("dsb sy" ::: "memory");
        for (unsigned spin = 0; spin < 200; ++spin) {
          if (!(read32 (gcc, 0x80U) & 1U)) break;
          IODelay (10);
        }
        gPadIce.gccRcgCmd = read32 (gcc, 0x80U);
        gPadIce.gccRcgCfg = read32 (gcc, 0x84U);
      }
      if (!(cbcr & 1U)) {
        write32 (gcc, GCC_UFS_PHY_ICE_CORE_ENABLE - 0x77000U, cbcr | 1U);
        __asm__ volatile ("dsb sy" ::: "memory");
        for (unsigned spin = 0; spin < 200; ++spin) {
          const uint32_t cur = read32 (gcc, GCC_UFS_PHY_ICE_CORE_ENABLE - 0x77000U);
          if (!(cur & 0x80000000U) || (cur & 2U)) break;
          IODelay (10);
        }
      }
      gPadIce.gccIceAfter = read32 (gcc, GCC_UFS_PHY_ICE_CORE_ENABLE - 0x77000U);
      iceClockOn = ((gPadIce.gccIceAfter & 1U) != 0U) && ((gPadIce.gccRcgCmd & 0x80000000U) == 0U);
    }
  }
  if (!iceClockOn) {
    gPadIce.statusStr = "ice-clk-off";
    IOLog ("OPD2404 UFS ICE: clock off cbcr=%08x->%08x rcg=%08x/%08x\n",
           gPadIce.gccIceBefore, gPadIce.gccIceAfter, gPadIce.gccRcgCmd, gPadIce.gccRcgCfg);
    return;
  }

  gPadIce.iceBase = mapPhys (kPadIcePhysBase, kPadIcePhysSize, gPadIce.iceMap);
  if (!gPadIce.iceBase) {
    gPadIce.statusStr = "mmio-map-fail";
    return;
  }
  gPadIce.version = read32 (gPadIce.iceBase, kPadIceRegVersion);
  gPadIce.fuse = read32 (gPadIce.iceBase, kPadIceRegFuse);
  const uint32_t major = (gPadIce.version >> 24) & 0xffU;
  if (major < 3U || (gPadIce.fuse & 0x7U)) {
    gPadIce.statusStr = (major < 3U) ? "bad-version" : "fuse-disabled";
    return;
  }

  // Ensure ICE raw-key Legacy Mode (QCOM_ICE_REG_CONTROL bit 0 = 1) + LP/optimizations + BIST done.
  gPadIce.ctrlBefore = read32 (gPadIce.iceBase, kPadIceRegControl);
  if (!(gPadIce.ctrlBefore & 1U)) {
    write32 (gPadIce.iceBase, kPadIceRegControl, gPadIce.ctrlBefore | 1U);
    __asm__ volatile ("dsb sy" ::: "memory");
  }
  gPadIce.ctrlAfter = read32 (gPadIce.iceBase, kPadIceRegControl);
  {
    uint32_t adv = read32 (gPadIce.iceBase, kPadIceRegAdvCtrl);
    adv |= 0x7000U;
    write32 (gPadIce.iceBase, kPadIceRegAdvCtrl, adv);
    adv |= 0x0d807100U;
    IODelay (5);
    write32 (gPadIce.iceBase, kPadIceRegAdvCtrl, adv);
    IODelay (5);
  }
  for (unsigned spin = 0; spin < 100; ++spin) {
    gPadIce.bist = read32 (gPadIce.iceBase, kPadIceRegBist);
    if (!(gPadIce.bist & 0xf0000000U)) break;
    IODelay (50);
  }
  if (gPadIce.bist & 0xf0000000U) {
    gPadIce.statusStr = "bist-timeout";
    return;
  }

  // Enable UFSHCI HCE.CGE (bit 1 = CRYPTO_GENERAL_ENABLE) while keeping HCE.HCE (bit 0) = 1.
  gPadIce.hceBefore = read32 (gHost.hc, 0x34);
  if ((gPadIce.hceBefore & 1U) && !(gPadIce.hceBefore & 2U)) {
    hostWrite (0x34, gPadIce.hceBefore | 2U);
    IODelay (100);
  }
  gPadIce.hceAfter = read32 (gHost.hc, 0x34);

  gPadIce.lock = IOLockAlloc ();
  const bool wide = (cap & 0x01000000U) != 0U;
  gPadIce.scmDma = hostContiguous (4096, 0, wide, &gPadIce.scmVirt, &gPadIce.scmPhys);
  if (!gPadIce.lock || !gPadIce.scmDma) {
    gPadIce.statusStr = "alloc-fail";
    return;
  }

  // Probe TrustZone ES SCM by invalidating the reserved test keyslot (63).
  IOLockLock (gPadIce.lock);
  const int64_t invRc = padUfsIceEvictSlotLocked (gPadIce.numKeyslots - 1U);
  IOLockUnlock (gPadIce.lock);
  if (invRc != 0) {
    gPadIce.statusStr = "scm-unavailable";
    IOLog ("OPD2404 UFS ICE: SCM unavailable invRc=%lld ver=%08x hce=%08x\n",
           static_cast<long long> (invRc), gPadIce.version, gPadIce.hceBefore);
    return;
  }

  gPadIce.ready = true;
  gPadIce.statusStr = (gPadIce.hceAfter & 2U) ? "ready" : "ready-no-cge";
  if (opd2404_ufs_ice_selftest () == 0 && gPadIce.selftestPass) {
    gPadIce.statusStr = "verified";
  }
  IOLog ("OPD2404 UFS ICE: %s ver=%08x ctrl=%08x->%08x hce=%08x gcc=%08x->%08x st=%u/%u\n",
         gPadIce.statusStr, gPadIce.version, gPadIce.ctrlBefore, gPadIce.ctrlAfter,
         gPadIce.hceBefore, gPadIce.gccIceBefore, gPadIce.gccIceAfter,
         gPadIce.selftestPass ? 1U : 0U, gPadIce.testMatchBytes);
}

extern "C" int opd2404_ufs_ice_trigger (int mode)
{
  if (mode == 1) {
    if (!gPadIce.ready) {
      gPadIce.probed = false;
      padUfsIceInit ();
    }
    return gPadIce.ready ? 0 : -19;
  }
  if (mode == 2) {
    if (!gPadIce.ready) {
      gPadIce.probed = false;
      padUfsIceInit ();
    }
    if (!gPadIce.ready) return -19;
    return opd2404_ufs_ice_selftest ();
  }
  if (mode == 3) {
    if (!gPadIce.ready) {
      gPadIce.probed = false;
      padUfsIceInit ();
    }
    if (!gPadIce.ready) return -19;
    const uint32_t hce = read32 (gHost.hc, 0x34);
    if ((hce & 1U) && !(hce & 2U)) {
      hostWrite (0x34, hce | 2U);
      IODelay (100);
      gPadIce.hceAfter = read32 (gHost.hc, 0x34);
    }
    return opd2404_ufs_ice_selftest ();
  }
  return 0;
}

extern "C" unsigned opd2404_ufs_ice_report (char *out, size_t size)
{
  if (!out || !size) return 0;
  const uint32_t major = (gPadIce.version >> 24) & 0xffU;
  const uint32_t minor = (gPadIce.version >> 16) & 0xffU;
  const uint32_t step = gPadIce.version & 0xffffU;
  int n = snprintf (out, size,
                    "OPD2404 UFS ICE: ready=%u status=%s ver=%u.%u.%u(%08x) slots=%u "
                    "fuse=%08x ctrl=%08x->%08x bist=%08x hce=%08x->%08x gcc=%08x->%08x rcg=%08x/%08x "
                    "smc=(set=%lld,inv=%lld) keys=(prog=%llu,evict=%llu,hit=%llu,miss=%llu) "
                    "io=(rd=%llu,wr=%llu,sep_skip=%llu) "
                    "selftest=(run=%u,pass=%u,match=%u/4096,p=%08x,ice=%08x,sw=%08x)\n",
                    gPadIce.ready ? 1U : 0U,
                    gPadIce.statusStr ? gPadIce.statusStr : "none",
                    major, minor, step, gPadIce.version, gPadIce.numKeyslots,
                    gPadIce.fuse, gPadIce.ctrlBefore, gPadIce.ctrlAfter, gPadIce.bist,
                    gPadIce.hceBefore, gPadIce.hceAfter, gPadIce.gccIceBefore, gPadIce.gccIceAfter,
                    gPadIce.gccRcgCmd, gPadIce.gccRcgCfg,
                    static_cast<long long> (gPadIce.lastSetRc),
                    static_cast<long long> (gPadIce.lastInvRc),
                    static_cast<unsigned long long> (gPadIce.keyProgramOps),
                    static_cast<unsigned long long> (gPadIce.keyEvictOps),
                    static_cast<unsigned long long> (gPadIce.keyCacheHits),
                    static_cast<unsigned long long> (gPadIce.keyCacheMisses),
                    static_cast<unsigned long long> (__atomic_load_n (&gPadIce.encReads, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (__atomic_load_n (&gPadIce.encWrites, __ATOMIC_RELAXED)),
                    static_cast<unsigned long long> (__atomic_load_n (&gPadIce.sepSkipped, __ATOMIC_RELAXED)),
                    gPadIce.selftestRun ? 1U : 0U, gPadIce.selftestPass ? 1U : 0U,
                    gPadIce.testMatchBytes, gPadIce.testPlainW0, gPadIce.testIceW0, gPadIce.testSwW0);
  return n > 0 ? static_cast<unsigned> (n < static_cast<int> (size) ? n : static_cast<int> (size - 1)) : 0;
}
