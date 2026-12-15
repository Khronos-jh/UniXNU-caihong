// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2404 (SM8650) FastRPC reverse-tunnel daemon (in-kernel sscrpcd for ADSP sensorspd).
// Attaches to ADSP SENSORS_PD (pd=2) over GLINK "fastrpcglink-apps-dsp" using Apps SMMU
// compute-cb@4 (SIDs 0x1004/0x80 & 0x1044/0x20 -> stream index 4), registers adsp_listener,
// and serves apps_std file/directory requests for /mnt/vendor/persist/sensors/registry/registry/
// so ADSP sensor_pd initializes tcs3701 (ALS), icm4x607 (IMU), mmc56x3x (Mag), and bu52053nvx (Hall).
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <libkern/c++/OSSharedPtr.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "PadPlatformLock.h"
#include "PadSensorsRegistryData.h"

extern "C" {
typedef void (*Opd2404AdspStateFn)(void *ctx, int up);
typedef void (*Opd2404AdspRxFn)(void *ctx, const uint8_t *data, uint32_t length);
void opd2404_adsp_fastrpc_attach(Opd2404AdspStateFn st, Opd2404AdspRxFn rx, void *ctx) __attribute__((weak_import));
void opd2404_adsp_fastrpc_set_active(bool active) __attribute__((weak_import));
bool opd2404_adsp_fastrpc_is_up(void) __attribute__((weak_import));
int opd2404_adsp_fastrpc_send(const void *data, uint32_t length) __attribute__((weak_import));
}

namespace {

constexpr uint64_t kSmmuBase = 0x15000000ULL;
constexpr size_t kSmmuSize = 0x100000u;
// Contiguous low (<4 GiB) DMA region right after PadAudio (0xB7000000..0xB704FFFF)
constexpr uint64_t kDmaPa = 0xB7080000ULL;
constexpr size_t kDmaBytes = 0x40000u; // 256 KiB
constexpr uint64_t kSidIndex = 4ULL;   // sm8650.dtsi compute-cb@4 (SID 0x1004/0x80, 0x1044/0x20)

constexpr uint32_t kFastrpcAlign = 128u;
constexpr uint32_t kFastrpcPageSize = 4096u; // DSP uses 4 KiB pages even on 16 KiB host XNU
constexpr uint32_t kMaxFdList = 16u;
constexpr uint32_t kMaxCrcList = 64u;
constexpr uint32_t kSensorsPd = 2u; // ROOT_PD=0, USER_PD=1, SENSORS_PD=2
constexpr uint32_t kInitHandle = 1u;
constexpr uint32_t kAdspListenerHandle = 3u;
constexpr uint32_t kAdspListener1Handle = 7u;
constexpr uint32_t kRemotectl1Handle = 8u;
constexpr uint64_t kPdNotifyCtx = 0xABCDABCDULL;
constexpr size_t kDmaSlotBytes = 0x20000u; // 128 KiB per concurrent invoke slot (2 slots = 256 KiB)

constexpr int32_t kAeeEBadsiz = 6;
constexpr int32_t kAeeEBadParm = 2;
constexpr int32_t kAeeEUnsupported = 5;
constexpr int32_t kAeeENoSuch = 39;
constexpr int32_t kErrnoEnoent = 2;
constexpr int32_t kErrnoEbadf = 9;

constexpr uint32_t kListenerBufBytes = 32768u;
constexpr uint32_t kMaxOpenFiles = 32u;
constexpr uint32_t kMaxOpenDirs = 8u;
constexpr uint32_t kMaxRwFiles = 64u;
constexpr uint32_t kRwFileMaxBytes = 16384u;

inline uint32_t fastrpcScalars(uint32_t method, uint32_t inbufs, uint32_t outbufs)
{
    return ((method & 0x1fu) << 24) | ((inbufs & 0xffu) << 16) | ((outbufs & 0xffu) << 8);
}
inline uint32_t scMethod(uint32_t sc) { return (sc >> 24) & 0x1fu; }
inline uint32_t scInBufs(uint32_t sc) { return (sc >> 16) & 0xffu; }
inline uint32_t scOutBufs(uint32_t sc) { return (sc >> 8) & 0xffu; }
inline uint32_t scInHandles(uint32_t sc) { return (sc >> 4) & 0xfu; }
inline uint32_t scOutHandles(uint32_t sc) { return sc & 0xfu; }
inline size_t alignUp(size_t v, size_t a) { return (v + a - 1u) & ~(a - 1u); }

struct __attribute__((packed)) FastrpcMsg {
    int32_t client_id;
    int32_t tid;
    uint64_t ctx;
    uint32_t handle;
    uint32_t sc;
    uint64_t addr;
    uint64_t size;
};

struct __attribute__((packed)) FastrpcRsp {
    uint64_t ctx;
    int32_t retval;
    uint32_t pad;
};

struct FastrpcRemoteBuf {
    uint64_t pv;
    uint64_t len;
};

struct FastrpcInvokeBuf {
    uint32_t num;
    uint32_t pgidx;
};

struct FastrpcPhyPage {
    uint64_t addr;
    uint64_t size;
};

struct RpcArg {
    void *ptr;
    uint32_t len;
};

struct RwFile {
    bool used;
    char name[64];
    uint32_t size;
    uint8_t *data;
};

struct OpenFile {
    bool used;
    bool isRw;
    const uint8_t *roData;
    uint32_t roSize;
    int32_t rwIdx;
    uint32_t pos;
    bool eof;
};

struct OpenDir {
    bool used;
    uint8_t kind; // 1 = persist registry, 2 = odm config
    uint32_t index;
};

struct Region {
    OSSharedPtr<IOMemoryMap> map;
    uintptr_t va = 0;
};

bool mapRegion(uint64_t pa, size_t size, Region &r, IOOptionBits cache = kIOMapInhibitCache)
{
    IODeviceMemory *m = IODeviceMemory::withRange(pa, size);
    if (!m) return false;
    r.map = OSSharedPtr<IOMemoryMap>(m->map(kIOMapAnywhere | cache), OSNoRetain);
    m->release();
    if (!r.map) return false;
    r.va = static_cast<uintptr_t>(r.map->getVirtualAddress());
    return r.va != 0;
}

inline uint32_t rd32(uintptr_t b, uint32_t off)
{
    const uint32_t v = *reinterpret_cast<volatile uint32_t *>(b + off);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

inline void wr32(uintptr_t b, uint32_t off, uint32_t v)
{
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(b + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

void cacheClean(const void *p, size_t n)
{
    const uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~63ULL;
    const uintptr_t e = (reinterpret_cast<uintptr_t>(p) + n + 63ULL) & ~63ULL;
    for (uintptr_t cur = a; cur < e; cur += 64u)
        __asm__ volatile("dc cvac, %0" :: "r"(cur) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

struct PendingCall {
    bool active;
    bool done;
    uint64_t ctx;
    int32_t retval;
};

struct FastRpcState {
    Region smmu, dma;
    uint8_t *dmaVa = nullptr;
    uint64_t dmaDsp = 0;

    IOLock *lock = nullptr;
    IOSimpleLock *rxLock = nullptr;
    volatile uint32_t linkUpEvent = 0;
    volatile uint32_t linkDownEvent = 0;
    PendingCall pending[2]{};
    uint32_t rxMsgs = 0;
    uint32_t rxPdNotify = 0;
    uint32_t rxUnmatched = 0;
    uint32_t txMsgs = 0;
    uint32_t txFails = 0;
    uint32_t seq = 1;

    uint32_t smmuInfo = 0;
    int32_t attachRc = 0;
    int32_t init2Rc = 0;
    int32_t defOpenRc = 0;
    int32_t defRegRc = 0;
    int32_t next2Rc = 0;
    uint32_t listenerHandle = 0;
    uint32_t defHandle = 0;
    uint32_t next2Mid = 6u;

    uint32_t revCalls = 0;
    uint32_t modOpens = 0;
    uint32_t fileOpens = 0;
    uint32_t fileHits = 0;
    uint32_t fileMisses = 0;
    uint32_t fileReads = 0;
    uint32_t fileWrites = 0;
    uint32_t dirOpens = 0;
    uint32_t dirReads = 0;
    uint32_t statCalls = 0;
    uint32_t lastRevHandle = 0;
    uint32_t lastRevMethod = 0;
    char lastMod[32]{};
    char lastPath[64]{};
    char lastMiss[64]{};
    char errLog[192]{};
    char lastOps[128]{};

    RwFile *rwFiles = nullptr;
    uint8_t *rwPool = nullptr;
    OpenFile files[kMaxOpenFiles]{};
    OpenDir dirs[kMaxOpenDirs]{};

    uint8_t *inBuf = nullptr;
    uint8_t *outBuf = nullptr;

    volatile int32_t stage = 0;
};

FastRpcState gRpc;
unsigned gRpcStarted = 0;

void onState(void *, int up)
{
    if (up) __atomic_add_fetch(&gRpc.linkUpEvent, 1u, __ATOMIC_RELEASE);
    else __atomic_add_fetch(&gRpc.linkDownEvent, 1u, __ATOMIC_RELEASE);
    if (gRpc.lock) IOLockWakeup(gRpc.lock, &gRpc.pending, false);
}

void onRx(void *, const uint8_t *data, uint32_t len)
{
    if (!data || len < 12u || !gRpc.rxLock) return;
    FastrpcRsp rsp{};
    memcpy(&rsp, data, len >= sizeof(rsp) ? sizeof(rsp) : 12u);
    if (rsp.ctx == kPdNotifyCtx) {
        gRpc.rxPdNotify++;
        return;
    }
    IOSimpleLockLock(gRpc.rxLock);
    gRpc.rxMsgs++;
    bool matched = false;
    for (unsigned s = 0; s < 2u; ++s) {
        if (gRpc.pending[s].active && gRpc.pending[s].ctx == rsp.ctx) {
            gRpc.pending[s].retval = rsp.retval;
            gRpc.pending[s].done = true;
            matched = true;
            break;
        }
    }
    if (!matched) gRpc.rxUnmatched++;
    IOSimpleLockUnlock(gRpc.rxLock);
    if (gRpc.lock) IOLockWakeup(gRpc.lock, &gRpc.pending, false);
}

// Program Apps SMMU (0x15000000) S1-bypass / S2-bypass context bank for compute-cb@4:
//   Exact SIDs { 0x1004, 0x1084, 0x1044, 0x1064 } (equivalent to 0x1004/0x80 & 0x1044/0x20,
//   matching PadAudio.cpp's exact-match conflict check so SMMU multi-hit is impossible).
bool setupSmmu()
{
    if (!mapRegion(kSmmuBase, kSmmuSize, gRpc.smmu)) {
        gRpc.smmuInfo = 0xee01u;
        return false;
    }
    PadPlatformGuard guard(PadPlatformResource::AppsSmmu);
    if (!guard) {
        gRpc.smmuInfo = 0xee05u;
        return false;
    }
    const uintptr_t base = gRpc.smmu.va;
    const uint32_t idr0 = rd32(base, 0x20u);
    const uint32_t idr1 = rd32(base, 0x24u);
    const uint32_t idr2 = rd32(base, 0x28u);
    const unsigned count = (idr0 & 255u) > 128u ? 128u : (idr0 & 255u);
    const unsigned banks = idr1 & 255u;
    const unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    if (!(idr0 & (1u << 30)) || !(idr2 & (1u << 12)) || (idr1 >> 31) ||
        !count || banks < 4 || banks > 128 || (pages + banks) * 4096u > kSmmuSize) {
        gRpc.smmuInfo = 0xee02u;
        return false;
    }

    bool usedBank[128]{};
    for (unsigned i = 0; i < count; ++i) {
        const uint32_t smr = rd32(base, 0x800u + 4u * i);
        if (!(smr & 0x80000000u)) continue;
        const uint32_t s2cr = rd32(base, 0xc00u + 4u * i);
        if (((s2cr >> 16) & 3u) == 0 && (s2cr & 255u) < banks) usedBank[s2cr & 255u] = true;
    }

    // Search downward from banks - 4 so we never collide with Wi-Fi (banks-1) or Audio (banks-2)
    unsigned bank = banks;
    for (int b = static_cast<int>(banks) - 4; b >= 1; --b) {
        const unsigned ub = static_cast<unsigned>(b);
        if (usedBank[ub]) continue;
        const uint32_t cb = (pages + ub) * 4096u;
        const uint32_t sctlr = rd32(base, cb);
        const uint32_t cbar = rd32(base, 0x1000u + 4u * ub);
        const uint32_t cba2r = rd32(base, 0x1800u + 4u * ub);
        if (!(sctlr & 1u) && cbar == 0 && cba2r == 0) {
            bank = ub;
            break;
        }
    }
    if (bank >= banks) {
        gRpc.smmuInfo = 0xee03u;
        return false;
    }

    const uint32_t cb = (pages + bank) * 4096u;
    wr32(base, cb, 0u);
    wr32(base, 0x1800u + 4u * bank, 1u);       // CBA2R.VA64 = 1
    wr32(base, 0x1000u + 4u * bank, 0x10000u); // CBAR.TYPE = S1_TRANS_S2_BYPASS
    if (rd32(base, cb) != 0u || rd32(base, 0x1800u + 4u * bank) != 1u ||
        rd32(base, 0x1000u + 4u * bank) != 0x10000u) {
        gRpc.smmuInfo = 0xee0400u | bank;
        return false;
    }

    static const uint16_t kSids[4] = { 0x1004u, 0x1084u, 0x1044u, 0x1064u };
    uint32_t mapped = 0;
    uint32_t conflicts = 0;
    for (unsigned s = 0; s < 4; ++s) {
        const uint16_t sid = kSids[s];
        unsigned freeSlot = count;
        bool conflict = false, reused = false;
        for (unsigned i = 0; i < count; ++i) {
            const uint32_t smr = rd32(base, 0x800u + 4u * i);
            if (!(smr & 0x80000000u)) {
                if (freeSlot == count) freeSlot = i;
                continue;
            }
            const uint32_t smrMask = (smr >> 16) & 0x7fffu;
            if (((smr ^ sid) & 0x7fffu & ~smrMask) == 0) {
                const uint32_t s2cr = rd32(base, 0xc00u + 4u * i);
                if (!smrMask && ((s2cr >> 16) & 3u) == 0 && (s2cr & 255u) == bank) {
                    reused = true;
                } else {
                    conflict = true;
                }
                break;
            }
        }
        if (conflict) { conflicts |= (1u << s); continue; }
        if (!reused) {
            if (freeSlot >= count) continue;
            wr32(base, 0xc00u + 4u * freeSlot, bank);
            if (rd32(base, 0xc00u + 4u * freeSlot) != bank) continue;
            wr32(base, 0x800u + 4u * freeSlot, 0x80000000u | sid);
            if (rd32(base, 0x800u + 4u * freeSlot) != (0x80000000u | sid)) continue;
        }
        mapped |= (1u << s);
    }
    gRpc.smmuInfo = (conflicts << 16) | (bank << 8) | mapped;
    return mapped == 0xfu;
}

bool setupDma()
{
    if (!mapRegion(kDmaPa, kDmaBytes, gRpc.dma, kIOMapWriteCombineCache)) return false;
    gRpc.dmaVa = reinterpret_cast<uint8_t *>(gRpc.dma.va);
    gRpc.dmaDsp = kDmaPa | (kSidIndex << 32);
    memset(gRpc.dmaVa, 0, kDmaBytes);
    cacheClean(gRpc.dmaVa, kDmaBytes);
    return true;
}

int32_t fastrpcInvoke(unsigned slot, int32_t clientId, uint32_t pd, uint32_t handle, uint32_t sc,
                      RpcArg *args, uint32_t timeoutMs)
{
    if (slot >= 2u || !opd2404_adsp_fastrpc_send || !gRpc.dmaVa) return -1;
    const uint32_t inbufs = scInBufs(sc);
    const uint32_t outbufs = scOutBufs(sc);
    const uint32_t nscalars = inbufs + outbufs;
    if (nscalars > 16u) return -2;

    uint8_t *slotVa = gRpc.dmaVa + slot * kDmaSlotBytes;
    const uint64_t slotDsp = gRpc.dmaDsp + slot * kDmaSlotBytes;

    const size_t metaSize = (sizeof(FastrpcRemoteBuf) + sizeof(FastrpcInvokeBuf) + sizeof(FastrpcPhyPage)) * nscalars +
                            sizeof(uint64_t) * kMaxFdList + sizeof(uint32_t) * kMaxCrcList + sizeof(uint32_t);
    size_t off = alignUp(metaSize, kFastrpcAlign);
    size_t argOffs[16]{};
    for (uint32_t i = 0; i < nscalars; ++i) {
        if (!args[i].len) continue;
        off = alignUp(off, kFastrpcAlign);
        argOffs[i] = off;
        off += args[i].len;
    }
    const size_t pktSize = alignUp(off, kFastrpcPageSize);
    if (pktSize > kDmaSlotBytes) return -3;

    memset(slotVa, 0, alignUp(metaSize, kFastrpcAlign));
    auto *rpra = reinterpret_cast<FastrpcRemoteBuf *>(slotVa);
    auto *list = reinterpret_cast<FastrpcInvokeBuf *>(rpra + nscalars);
    auto *pages = reinterpret_cast<FastrpcPhyPage *>(list + nscalars);

    for (uint32_t i = 0; i < nscalars; ++i) {
        const uint32_t len = args[i].len;
        rpra[i].len = len;
        if (!len) {
            rpra[i].pv = 0;
            list[i].num = 0;
            list[i].pgidx = i;
            continue;
        }
        const size_t aoff = argOffs[i];
        rpra[i].pv = reinterpret_cast<uint64_t>(slotVa + aoff);
        list[i].num = 1u;
        list[i].pgidx = i;
        const uint64_t startPg = (slotDsp + aoff) & ~static_cast<uint64_t>(kFastrpcPageSize - 1u);
        const uint64_t endPg = (slotDsp + aoff + len - 1u) & ~static_cast<uint64_t>(kFastrpcPageSize - 1u);
        pages[i].addr = startPg;
        pages[i].size = (endPg - startPg) + kFastrpcPageSize;
        if (i < inbufs && args[i].ptr) {
            memcpy(slotVa + aoff, args[i].ptr, len);
        }
    }

    cacheClean(slotVa, pktSize);

    const uint32_t seqNum = __atomic_add_fetch(&gRpc.seq, 1u, __ATOMIC_RELAXED);
    const uint64_t ctxVal = (static_cast<uint64_t>(seqNum) << 16) | (static_cast<uint64_t>(slot + 1u) << 8) | static_cast<uint64_t>(pd);
    FastrpcMsg msg{};
    msg.client_id = clientId;
    msg.tid = static_cast<int32_t>(slot + 1u);
    msg.ctx = ctxVal;
    msg.handle = handle;
    msg.sc = sc;
    msg.addr = slotDsp;
    msg.size = pktSize;

    IOSimpleLockLock(gRpc.rxLock);
    gRpc.pending[slot].ctx = ctxVal;
    gRpc.pending[slot].done = false;
    gRpc.pending[slot].retval = 0;
    gRpc.pending[slot].active = true;
    IOSimpleLockUnlock(gRpc.rxLock);

    // Retry on QcomGlinkAgain (-1): on fastrpcglink-apps-dsp ADSP grants remote RX intents
    // on demand after qcom_glink_send emits QCOM_GLINK_RX_INTENT_REQ.
    int sendRc = -1;
    for (unsigned attempt = 0; attempt < 200; ++attempt) {
        sendRc = opd2404_adsp_fastrpc_send(&msg, sizeof(msg));
        if (sendRc == 0) break;
        if (sendRc != -1) break; // only retry QcomGlinkAgain (-1)
        IOSleep(5);
    }
    if (sendRc != 0) {
        IOSimpleLockLock(gRpc.rxLock);
        gRpc.pending[slot].active = false;
        IOSimpleLockUnlock(gRpc.rxLock);
        __atomic_add_fetch(&gRpc.txFails, 1u, __ATOMIC_RELAXED);
        return sendRc < 0 ? (sendRc - 10) : -4;
    }
    __atomic_add_fetch(&gRpc.txMsgs, 1u, __ATOMIC_RELAXED);

    // Wait for matching response; if waiting indefinitely (timeoutMs == 0), relax GLINK fast-poll after 3s idle
    uint64_t deadline = 0;
    uint64_t relaxDeadline = 0;
    bool relaxed = false;
    const bool hasDeadline = (timeoutMs != 0u);
    if (hasDeadline) clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);
    else clock_interval_to_deadline(3000, kMillisecondScale, &relaxDeadline);

    for (;;) {
        bool got = false;
        int32_t rval = 0;
        IOSimpleLockLock(gRpc.rxLock);
        if (gRpc.pending[slot].done) {
            got = true;
            rval = gRpc.pending[slot].retval;
            gRpc.pending[slot].active = false;
            gRpc.pending[slot].done = false;
        }
        IOSimpleLockUnlock(gRpc.rxLock);
        if (got) {
            if (relaxed && opd2404_adsp_fastrpc_set_active) opd2404_adsp_fastrpc_set_active(true);
            __asm__ volatile("dsb sy" ::: "memory");
            for (uint32_t i = inbufs; i < nscalars; ++i) {
                if (args[i].len && args[i].ptr) {
                    memcpy(args[i].ptr, slotVa + argOffs[i], args[i].len);
                }
            }
            return rval;
        }
        if (hasDeadline && mach_absolute_time() >= deadline) {
            IOSimpleLockLock(gRpc.rxLock);
            gRpc.pending[slot].active = false;
            IOSimpleLockUnlock(gRpc.rxLock);
            return -110;
        }
        if (!hasDeadline && !relaxed && mach_absolute_time() >= relaxDeadline) {
            relaxed = true;
            if (opd2404_adsp_fastrpc_set_active) opd2404_adsp_fastrpc_set_active(false);
        }
        uint64_t stepDeadline = 0;
        clock_interval_to_deadline(relaxed ? 200 : 50, kMillisecondScale, &stepDeadline);
        if (hasDeadline && stepDeadline > deadline) stepDeadline = deadline;
        IOLockLock(gRpc.lock);
        if (!gRpc.pending[slot].done) {
            IOLockSleepDeadline(gRpc.lock, &gRpc.pending, stepDeadline, THREAD_UNINT);
        }
        IOLockUnlock(gRpc.lock);
    }
}

// ---- Virtual filesystem for sensor_pd apps_std ----
const char *pathBasename(const char *path)
{
    const char *p = path;
    for (const char *s = path; *s; ++s) {
        if (*s == '/') p = s + 1;
    }
    return p;
}

bool strContains(const char *hay, const char *needle)
{
    if (!hay || !needle || !needle[0]) return false;
    const size_t nl = strlen(needle);
    for (const char *p = hay; *p; ++p) {
        if (strncmp(p, needle, nl) == 0) return true;
    }
    return false;
}

static const char kSocIdStr[] = "577\n";
static const char kHwPlatformStr[] = "MTP\n";
static const char kSubtypeStr[] = "0\n";
static const char kSubtypeNameStr[] = "Unknown\n";
static const char kPlatVerStr[] = "65536\n";
static const char kRevStr[] = "2.0\n";
static const char kVendorSnsRegCfg[] =
    "version=3\n"
    "file=hw_platform=/sys/devices/soc0/hw_platform\n"
    "file=platform_subtype=/sys/devices/soc0/platform_subtype\n"
    "file=platform_subtype_id=/sys/devices/soc0/platform_subtype_id\n"
    "file=platform_version=/sys/devices/soc0/platform_version\n"
    "file=soc_id=/sys/devices/soc0/soc_id\n"
    "file=input=json.lst\n"
    "file=revision=/sys/devices/soc0/revision\n"
    "file=config=/odm/etc/sensor/config\n"
    "file=output=/mnt/vendor/persist/sensors/registry/registry\n"
    "property=persist.vendor.sensors.enable.property=/mnt/vendor/persist/sensors/registry/file1\n"
    "property=persist.vendor.sensors.enable.property1=/mnt/vendor/persist/sensors/registry/file2\n";

bool lookupTable(const PadSensorRegEntry *tbl, uint32_t count, const char *base,
                 const uint8_t *&roData, uint32_t &roSize, int64_t &mtime)
{
    uint32_t lo = 0, hi = count;
    while (lo < hi) {
        const uint32_t mid = lo + (hi - lo) / 2u;
        const int cmp = strcmp(tbl[mid].name, base);
        if (cmp == 0) {
            roData = kPadSensorRegBlob + tbl[mid].offset;
            roSize = tbl[mid].size;
            mtime = tbl[mid].mtime;
            return true;
        }
        if (cmp < 0) lo = mid + 1u;
        else hi = mid;
    }
    return false;
}

bool lookupVirtualFile(const char *path, const uint8_t *&roData, uint32_t &roSize, int32_t &rwIdx, int64_t &mtime)
{
    roData = nullptr;
    roSize = 0;
    rwIdx = -1;
    mtime = 1785921179LL;
    if (!path || !path[0]) return false;

    if (strcmp(path, "/sys/devices/soc0/soc_id") == 0) {
        roData = reinterpret_cast<const uint8_t *>(kSocIdStr);
        roSize = sizeof(kSocIdStr) - 1u;
        return true;
    }
    if (strcmp(path, "/sys/devices/soc0/hw_platform") == 0) {
        roData = reinterpret_cast<const uint8_t *>(kHwPlatformStr);
        roSize = sizeof(kHwPlatformStr) - 1u;
        return true;
    }
    if (strcmp(path, "/sys/devices/soc0/platform_subtype_id") == 0) {
        roData = reinterpret_cast<const uint8_t *>(kSubtypeStr);
        roSize = sizeof(kSubtypeStr) - 1u;
        return true;
    }
    if (strcmp(path, "/sys/devices/soc0/platform_subtype") == 0) {
        roData = reinterpret_cast<const uint8_t *>(kSubtypeNameStr);
        roSize = sizeof(kSubtypeNameStr) - 1u;
        return true;
    }
    if (strcmp(path, "/sys/devices/soc0/platform_version") == 0) {
        roData = reinterpret_cast<const uint8_t *>(kPlatVerStr);
        roSize = sizeof(kPlatVerStr) - 1u;
        return true;
    }
    if (strcmp(path, "/sys/devices/soc0/revision") == 0) {
        roData = reinterpret_cast<const uint8_t *>(kRevStr);
        roSize = sizeof(kRevStr) - 1u;
        return true;
    }
    // Distinguish /vendor/etc/sensors/sns_reg_config from /mnt/vendor/persist/sensors/registry/registry/sns_reg_config
    if (strcmp(pathBasename(path), "sns_reg_config") == 0 && !strContains(path, "persist") && !strContains(path, "registry/registry")) {
        roData = reinterpret_cast<const uint8_t *>(kVendorSnsRegCfg);
        roSize = sizeof(kVendorSnsRegCfg) - 1u;
        return true;
    }

    const char *base = pathBasename(path);
    if (!base || !base[0]) return false;

    // Check RAM overlay first
    if (gRpc.rwFiles) {
        for (uint32_t i = 0; i < kMaxRwFiles; ++i) {
            if (gRpc.rwFiles[i].used && strcmp(gRpc.rwFiles[i].name, base) == 0) {
                rwIdx = static_cast<int32_t>(i);
                return true;
            }
        }
    }

    // Check ODM /odm/etc/sensor/config/* + persist metadata (sns_reg_version, parsed_file_list.csv, json.lst)
    if (strcmp(base, "json.lst") == 0 && strContains(path, "/odm/")) {
        return false; // /odm/etc/sensor/config/json.lst does not exist on stock OPD2404 (uses json_list)
    }
    if (lookupTable(kPadSensorExtraEntries, kPadSensorExtraCount, base, roData, roSize, mtime)) return true;

    // Any /vendor/etc/sensors/config/*.json listed in json.lst already has its parsed registry in
    // /mnt/vendor/persist/sensors/registry/registry/ with mtime 1785921179.
    if (strContains(path, "/vendor/etc/sensors/config/") && strContains(base, ".json")) {
        static const char kStubJson[] = "{}\n";
        roData = reinterpret_cast<const uint8_t *>(kStubJson);
        roSize = sizeof(kStubJson) - 1u;
        mtime = 1785921179LL;
        return true;
    }

    // Binary search sorted OPD2404 persist sensor registry table (410 files)
    return lookupTable(kPadSensorRegEntries, kPadSensorRegCount, base, roData, roSize, mtime);
}

int32_t openVirtualFile(const char *path, const char *mode, int32_t &fdOut)
{
    gRpc.fileOpens++;
    strlcpy(gRpc.lastPath, path ? path : "", sizeof(gRpc.lastPath));
    const bool wantWrite = (mode && (strchr(mode, 'w') || strchr(mode, 'a') || strchr(mode, '+')));

    const uint8_t *roData = nullptr;
    uint32_t roSize = 0;
    int32_t rwIdx = -1;
    int64_t mtime = 0;
    const bool found = lookupVirtualFile(path, roData, roSize, rwIdx, mtime);

    if (!found && !wantWrite) {
        gRpc.fileMisses++;
        strlcpy(gRpc.lastMiss, path ? path : "", sizeof(gRpc.lastMiss));
        return kErrnoEnoent;
    }
    if (found) gRpc.fileHits++;

    int32_t slot = -1;
    for (uint32_t i = 0; i < kMaxOpenFiles; ++i) {
        if (!gRpc.files[i].used) { slot = static_cast<int32_t>(i); break; }
    }
    if (slot < 0) return kAeeEBadsiz;

    auto &f = gRpc.files[slot];
    memset(&f, 0, sizeof(f));
    if (wantWrite) {
        if (rwIdx < 0 && gRpc.rwFiles) {
            const char *base = pathBasename(path);
            for (uint32_t i = 0; i < kMaxRwFiles; ++i) {
                if (!gRpc.rwFiles[i].used) {
                    rwIdx = static_cast<int32_t>(i);
                    gRpc.rwFiles[i].used = true;
                    strlcpy(gRpc.rwFiles[i].name, base, sizeof(gRpc.rwFiles[i].name));
                    gRpc.rwFiles[i].size = 0;
                    if (roData && roSize && mode && strchr(mode, 'w') == nullptr) {
                        const uint32_t cp = roSize < kRwFileMaxBytes ? roSize : kRwFileMaxBytes;
                        memcpy(gRpc.rwFiles[i].data, roData, cp);
                        gRpc.rwFiles[i].size = cp;
                    }
                    break;
                }
            }
        } else if (rwIdx >= 0 && mode && strchr(mode, 'w')) {
            gRpc.rwFiles[rwIdx].size = 0;
        }
        f.used = true;
        f.isRw = (rwIdx >= 0);
        f.rwIdx = rwIdx;
        f.pos = (f.isRw && mode && strchr(mode, 'a')) ? gRpc.rwFiles[rwIdx].size : 0u;
    } else {
        f.used = true;
        f.isRw = (rwIdx >= 0);
        f.rwIdx = rwIdx;
        f.roData = roData;
        f.roSize = roSize;
        f.pos = 0;
    }
    fdOut = slot + 1;
    return 0;
}

// ---- Listener buffer unpack/pack (exact listener_buf.h layout) ----
struct SBuf {
    uint8_t *base;
    uint8_t *cur;
    uint8_t *end;
};

void sbufAlign(SBuf &b, uintptr_t align)
{
    const uintptr_t off = static_cast<uintptr_t>(b.cur - b.base);
    const uintptr_t aligned = (off + align - 1u) & ~(align - 1u);
    b.cur = b.base + aligned;
}

bool sbufReadU32(SBuf &b, uint32_t &v)
{
    if (b.cur + 4 > b.end) return false;
    memcpy(&v, b.cur, 4);
    b.cur += 4;
    return true;
}

bool sbufWriteU32(SBuf &b, uint32_t v, bool writeMem)
{
    if (writeMem) {
        if (b.cur + 4 > b.end) return false;
        memcpy(b.cur, &v, 4);
    }
    b.cur += 4;
    return true;
}

struct RevArg {
    uint8_t *pv;
    uint32_t len;
};

int32_t dispatchRemotectl(uint32_t sc, RevArg *a)
{
    const uint32_t mid = scMethod(sc);
    if (mid == 0u) { // apps_remotectl_open(name, &handle, dlErrStr, dlErrLen, &dlErr)
        if (scInBufs(sc) != 2u || scOutBufs(sc) != 2u || a[0].len < 8u || a[2].len < 8u) return kAeeEBadParm;
        const char *name = reinterpret_cast<const char *>(a[1].pv);
        gRpc.modOpens++;
        strlcpy(gRpc.lastMod, name ? name : "", sizeof(gRpc.lastMod));
        uint32_t h = 0, dlErr = 0;
        if (name && strcmp(name, "apps_std") == 0) h = 1u;
        else if (name && strcmp(name, "apps_mem") == 0) h = 2u;
        else if (name && strcmp(name, "adspmsgd_apps") == 0) h = 3u;
        else if (name && strcmp(name, "adsp_default_listener") == 0) h = 4u;
        else { dlErr = kAeeENoSuch; }
        memcpy(a[2].pv + 0, &h, 4);
        memcpy(a[2].pv + 4, &dlErr, 4);
        if (a[3].pv && a[3].len) a[3].pv[0] = 0;
        return h ? 0 : kAeeENoSuch;
    }
    if (mid == 1u) { // apps_remotectl_close
        if (scOutBufs(sc) >= 1u && a[scInBufs(sc)].len >= 4u) {
            uint32_t z = 0;
            memcpy(a[scInBufs(sc)].pv, &z, 4);
        }
        return 0;
    }
    return kAeeEUnsupported;
}

int32_t dispatchAppsStd(uint32_t sc, RevArg *a)
{
    uint32_t mid = scMethod(sc);
    const uint32_t inB = scInBufs(sc);
    const uint32_t outB = scOutBufs(sc);
    if (mid == 31u) {
        if (inB < 1u || a[0].len < 4u) return kAeeEBadParm;
        memcpy(&mid, a[0].pv, 4);
    }
    gRpc.lastRevMethod = mid;

    switch (mid) {
    case 0u: { // fopen(name, mode, &fd)
        if (inB != 3u || outB != 1u || a[3].len < 4u) return kAeeEBadParm;
        int32_t fd = 0;
        const int32_t rc = openVirtualFile(reinterpret_cast<const char *>(a[1].pv),
                                           reinterpret_cast<const char *>(a[2].pv), fd);
        if (rc == 0) memcpy(a[3].pv, &fd, 4);
        return rc;
    }
    case 19u: { // fopen_with_env(env, delim, name, mode, &fd)
        if (inB != 5u || outB != 1u || a[5].len < 4u) return kAeeEBadParm;
        int32_t fd = 0;
        const int32_t rc = openVirtualFile(reinterpret_cast<const char *>(a[3].pv),
                                           reinterpret_cast<const char *>(a[4].pv), fd);
        if (rc == 0) memcpy(a[5].pv, &fd, 4);
        return rc;
    }
    case 2u:  // fflush
    case 3u:  // fclose
    case 11u: // rewind
    case 14u: // clearerr
    case 23u: { // fsync
        if (inB != 1u || a[0].len < 4u) return kAeeEBadParm;
        int32_t fd = 0;
        memcpy(&fd, a[0].pv, 4);
        if (fd < 1 || fd > static_cast<int32_t>(kMaxOpenFiles) || !gRpc.files[fd - 1].used) return kErrnoEbadf;
        if (mid == 3u) gRpc.files[fd - 1].used = false;
        else if (mid == 11u) { gRpc.files[fd - 1].pos = 0; gRpc.files[fd - 1].eof = false; }
        else if (mid == 14u) gRpc.files[fd - 1].eof = false;
        return 0;
    }
    case 4u: { // fread(fd, buf, bufLen, &bytesRead, &bEOF)
        if (inB != 1u || outB != 2u || a[0].len < 8u || a[1].len < 8u) return kAeeEBadParm;
        int32_t fd = 0;
        uint32_t reqLen = 0;
        memcpy(&fd, a[0].pv, 4);
        memcpy(&reqLen, a[0].pv + 4, 4);
        if (fd < 1 || fd > static_cast<int32_t>(kMaxOpenFiles) || !gRpc.files[fd - 1].used) return kErrnoEbadf;
        auto &f = gRpc.files[fd - 1];
        const uint8_t *src = f.isRw ? gRpc.rwFiles[f.rwIdx].data : f.roData;
        const uint32_t sz = f.isRw ? gRpc.rwFiles[f.rwIdx].size : f.roSize;
        if (reqLen > a[2].len) reqLen = a[2].len;
        uint32_t avail = (f.pos < sz) ? (sz - f.pos) : 0u;
        uint32_t n = reqLen < avail ? reqLen : avail;
        if (n && src && a[2].pv) memcpy(a[2].pv, src + f.pos, n);
        f.pos += n;
        int32_t eof = (n < reqLen) ? 1 : 0;
        if (eof) f.eof = true;
        int32_t nread = static_cast<int32_t>(n);
        memcpy(a[1].pv + 0, &nread, 4);
        memcpy(a[1].pv + 4, &eof, 4);
        gRpc.fileReads++;
        return 0;
    }
    case 5u: { // fwrite(fd, buf, bufLen, &bytesWritten, &bEOF)
        if (inB != 2u || outB != 1u || a[0].len < 8u || a[2].len < 8u) return kAeeEBadParm;
        int32_t fd = 0;
        uint32_t wlen = 0;
        memcpy(&fd, a[0].pv, 4);
        memcpy(&wlen, a[0].pv + 4, 4);
        if (fd < 1 || fd > static_cast<int32_t>(kMaxOpenFiles) || !gRpc.files[fd - 1].used) return kErrnoEbadf;
        auto &f = gRpc.files[fd - 1];
        if (wlen > a[1].len) wlen = a[1].len;
        if (f.isRw && f.rwIdx >= 0 && gRpc.rwFiles) {
            auto &rw = gRpc.rwFiles[f.rwIdx];
            if (f.pos < kRwFileMaxBytes) {
                uint32_t cp = (f.pos + wlen <= kRwFileMaxBytes) ? wlen : (kRwFileMaxBytes - f.pos);
                if (cp && a[1].pv) memcpy(rw.data + f.pos, a[1].pv, cp);
                f.pos += cp;
                if (f.pos > rw.size) rw.size = f.pos;
            }
        }
        int32_t written = static_cast<int32_t>(wlen);
        int32_t eof = 0;
        memcpy(a[2].pv + 0, &written, 4);
        memcpy(a[2].pv + 4, &eof, 4);
        gRpc.fileWrites++;
        return 0;
    }
    case 8u:  // ftell(fd, &pos)
    case 12u: // feof(fd, &bEOF)
    case 13u: { // ferror(fd, &err)
        if (inB != 1u || outB != 1u || a[0].len < 4u || a[1].len < 4u) return kAeeEBadParm;
        int32_t fd = 0;
        memcpy(&fd, a[0].pv, 4);
        if (fd < 1 || fd > static_cast<int32_t>(kMaxOpenFiles) || !gRpc.files[fd - 1].used) return kErrnoEbadf;
        int32_t val = (mid == 8u) ? static_cast<int32_t>(gRpc.files[fd - 1].pos)
                    : (mid == 12u ? (gRpc.files[fd - 1].eof ? 1 : 0) : 0);
        memcpy(a[1].pv, &val, 4);
        return 0;
    }
    case 9u: { // fseek(fd, offset, whence)
        if (inB != 1u || a[0].len < 12u) return kAeeEBadParm;
        int32_t fd = 0, off = 0, whence = 0;
        memcpy(&fd, a[0].pv + 0, 4);
        memcpy(&off, a[0].pv + 4, 4);
        memcpy(&whence, a[0].pv + 8, 4);
        if (fd < 1 || fd > static_cast<int32_t>(kMaxOpenFiles) || !gRpc.files[fd - 1].used) return kErrnoEbadf;
        auto &f = gRpc.files[fd - 1];
        const int64_t sz = f.isRw ? gRpc.rwFiles[f.rwIdx].size : f.roSize;
        int64_t np = (whence == 0) ? off : ((whence == 1) ? (static_cast<int64_t>(f.pos) + off) : (sz + off));
        if (np < 0) np = 0;
        if (np > sz) np = sz;
        f.pos = static_cast<uint32_t>(np);
        f.eof = false;
        return 0;
    }
    case 10u: { // flen(fd, &len64)
        if (inB != 1u || outB != 1u || a[0].len < 4u || a[1].len < 8u) return kAeeEBadParm;
        int32_t fd = 0;
        memcpy(&fd, a[0].pv, 4);
        if (fd < 1 || fd > static_cast<int32_t>(kMaxOpenFiles) || !gRpc.files[fd - 1].used) return kErrnoEbadf;
        const auto &f = gRpc.files[fd - 1];
        uint64_t sz = f.isRw ? gRpc.rwFiles[f.rwIdx].size : f.roSize;
        memcpy(a[1].pv, &sz, 8);
        return 0;
    }
    case 15u: // print_string
    case 24u: // fremove
    case 29u: // mkdir
    case 30u: // rmdir
        return 0;
    case 16u: { // getenv(name, val, valLen, &valLenReq)
        if (inB != 2u || outB != 2u || a[2].len < 4u) return kAeeEBadParm;
        uint32_t z = 0;
        memcpy(a[2].pv, &z, 4);
        return kErrnoEnoent;
    }
    case 20u: { // fgets(fd, buf, bufLen, &bEOF)
        if (inB != 1u || outB != 2u || a[0].len < 8u || a[1].len < 4u) return kAeeEBadParm;
        int32_t fd = 0;
        uint32_t reqLen = 0;
        memcpy(&fd, a[0].pv, 4);
        memcpy(&reqLen, a[0].pv + 4, 4);
        if (fd < 1 || fd > static_cast<int32_t>(kMaxOpenFiles) || !gRpc.files[fd - 1].used) return kErrnoEbadf;
        auto &f = gRpc.files[fd - 1];
        const uint8_t *src = f.isRw ? gRpc.rwFiles[f.rwIdx].data : f.roData;
        const uint32_t sz = f.isRw ? gRpc.rwFiles[f.rwIdx].size : f.roSize;
        if (reqLen > a[2].len) reqLen = a[2].len;
        uint32_t n = 0;
        while (reqLen > 1u && n + 1u < reqLen && f.pos < sz) {
            uint8_t c = src[f.pos++];
            a[2].pv[n++] = c;
            if (c == '\n') break;
        }
        if (reqLen > 0u && a[2].pv) a[2].pv[n] = 0;
        int32_t eof = (n == 0u && f.pos >= sz) ? 1 : 0;
        if (eof) f.eof = true;
        memcpy(a[1].pv, &eof, 4);
        return 0;
    }
    case 22u: { // fileExists(path, &exists)
        if (inB != 2u || outB != 1u || a[2].len < 1u) return kAeeEBadParm;
        const char *path = reinterpret_cast<const char *>(a[1].pv);
        const uint8_t *ro = nullptr;
        uint32_t roSz = 0;
        int32_t rwIdx = -1;
        int64_t mt = 0;
        uint8_t ex = lookupVirtualFile(path, ro, roSz, rwIdx, mt) ? 1u : 0u;
        a[2].pv[0] = ex;
        return 0;
    }
    case 26u: { // opendir(name, &dir)
        if (inB != 2u || outB != 1u || a[2].len < 8u) return kAeeEBadParm;
        const char *path = reinterpret_cast<const char *>(a[1].pv);
        gRpc.dirOpens++;
        strlcpy(gRpc.lastPath, path ? path : "", sizeof(gRpc.lastPath));
        int32_t slot = -1;
        for (uint32_t i = 0; i < kMaxOpenDirs; ++i) {
            if (!gRpc.dirs[i].used) { slot = static_cast<int32_t>(i); break; }
        }
        if (slot < 0) return kAeeEBadsiz;
        gRpc.dirs[slot].used = true;
        if (path && strContains(path, "registry") && !strContains(path, "config")) gRpc.dirs[slot].kind = 1u;
        else if (path && strContains(path, "/odm/etc/sensor/config")) gRpc.dirs[slot].kind = 2u;
        else gRpc.dirs[slot].kind = 0u;
        gRpc.dirs[slot].index = 0;
        uint64_t h = static_cast<uint64_t>(slot + 1);
        memcpy(a[2].pv, &h, 8);
        return 0;
    }
    case 27u: { // closedir(&dir)
        if (inB != 1u || a[0].len < 8u) return kAeeEBadParm;
        uint64_t h = 0;
        memcpy(&h, a[0].pv, 8);
        if (h >= 1u && h <= kMaxOpenDirs) gRpc.dirs[h - 1u].used = false;
        return 0;
    }
    case 28u: { // readdir(&dir, &dirent(260), &bEOF(4))
        if (inB != 1u || outB != 1u || a[0].len < 8u || a[1].len < 264u) return kAeeEBadParm;
        uint64_t h = 0;
        memcpy(&h, a[0].pv, 8);
        if (h < 1u || h > kMaxOpenDirs || !gRpc.dirs[h - 1u].used) return kErrnoEbadf;
        auto &d = gRpc.dirs[h - 1u];
        memset(a[1].pv, 0, 264u);
        int32_t eof = 1;
        if (d.kind == 1u && d.index < kPadSensorRegCount) {
            int32_t ino = static_cast<int32_t>(d.index + 10u);
            memcpy(a[1].pv, &ino, 4);
            strlcpy(reinterpret_cast<char *>(a[1].pv + 4), kPadSensorRegEntries[d.index].name, 255u);
            d.index++;
            eof = 0;
            gRpc.dirReads++;
        } else if (d.kind == 2u) {
            while (d.index < kPadSensorExtraCount) {
                const char *nm = kPadSensorExtraEntries[d.index++].name;
                if (strContains(nm, ".json") || strcmp(nm, "json_list") == 0) {
                    int32_t ino = static_cast<int32_t>(d.index + 500u);
                    memcpy(a[1].pv, &ino, 4);
                    strlcpy(reinterpret_cast<char *>(a[1].pv + 4), nm, 255u);
                    eof = 0;
                    gRpc.dirReads++;
                    break;
                }
            }
        }
        memcpy(a[1].pv + 260, &eof, 4);
        return 0;
    }
    case 31u: { // stat(name, &apps_std_STAT(96))
        if (inB != 2u || outB != 1u || a[2].len < 96u) return kAeeEBadParm;
        const char *path = reinterpret_cast<const char *>(a[1].pv);
        gRpc.statCalls++;
        strlcpy(gRpc.lastPath, path ? path : "", sizeof(gRpc.lastPath));
        const uint8_t *ro = nullptr;
        uint32_t roSz = 0;
        int32_t rwIdx = -1;
        int64_t mt = 1785921179LL;
        const char *bn = path ? pathBasename(path) : "";
        const bool isDir = (path && ((strContains(path, "/registry") && strcmp(bn, "registry") == 0) ||
                                     (strContains(path, "/config") && strcmp(bn, "config") == 0)));
        if (!isDir && !lookupVirtualFile(path, ro, roSz, rwIdx, mt)) {
            strlcpy(gRpc.lastMiss, path ? path : "", sizeof(gRpc.lastMiss));
            return kErrnoEnoent;
        }
        struct {
            uint64_t tsz, dev, ino;
            uint32_t mode, nlink;
            uint64_t rdev, size;
            int64_t atime, atimensec, mtime, mtimensec, ctime, ctimensec;
        } st{};
        st.tsz = 96u;
        st.ino = 1u;
        st.mode = isDir ? 0040755u : 0100644u;
        st.nlink = 1u;
        st.size = isDir ? 4096u : (rwIdx >= 0 ? gRpc.rwFiles[rwIdx].size : roSz);
        st.atime = st.mtime = st.ctime = mt;
        memcpy(a[2].pv, &st, 96u);
        return 0;
    }
    case 32u: { // ftrunc(fd, pos) — extended method: a[0] = { mid(32), fd, pos }
        if (inB != 1u || a[0].len < 12u) return kAeeEBadParm;
        int32_t fd = 0;
        uint32_t newLen = 0;
        memcpy(&fd, a[0].pv + 4, 4);
        memcpy(&newLen, a[0].pv + 8, 4);
        if (fd < 1 || fd > static_cast<int32_t>(kMaxOpenFiles) || !gRpc.files[fd - 1].used) return kErrnoEbadf;
        auto &f = gRpc.files[fd - 1];
        if (f.isRw && f.rwIdx >= 0 && gRpc.rwFiles) {
            if (newLen > kRwFileMaxBytes) newLen = kRwFileMaxBytes;
            gRpc.rwFiles[f.rwIdx].size = newLen;
            if (f.pos > newLen) f.pos = newLen;
        }
        return 0;
    }
    case 33u: { // frename(oldname, newname)
        if (inB != 3u) return kAeeEBadParm;
        const char *oldBase = pathBasename(reinterpret_cast<const char *>(a[1].pv));
        const char *newBase = pathBasename(reinterpret_cast<const char *>(a[2].pv));
        if (gRpc.rwFiles && oldBase && newBase && oldBase[0] && newBase[0]) {
            // Remove any existing RAM file with newBase
            for (uint32_t i = 0; i < kMaxRwFiles; ++i) {
                if (gRpc.rwFiles[i].used && strcmp(gRpc.rwFiles[i].name, newBase) == 0 &&
                    strcmp(oldBase, newBase) != 0) {
                    gRpc.rwFiles[i].used = false;
                }
            }
            for (uint32_t i = 0; i < kMaxRwFiles; ++i) {
                if (gRpc.rwFiles[i].used && strcmp(gRpc.rwFiles[i].name, oldBase) == 0) {
                    strlcpy(gRpc.rwFiles[i].name, newBase, sizeof(gRpc.rwFiles[i].name));
                    break;
                }
            }
        }
        return 0;
    }
    default:
        return kAeeEUnsupported;
    }
}

// Helper thread running on DMA slot 1 while listener thread serves next2() on slot 0:
// opens "adsp_default_listener" and calls register() so sensorspd routes all apps_std
// reverse-RPC requests to our in-kernel sscrpcd session.
void defaultListenerRegThread(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "opd2404-fastrpc-reg");
    IOSleep(100); // let slot 0 enter next2() first

    static const char kDefName[] = "adsp_default_listener";
    uint32_t openIn0[2] = { static_cast<uint32_t>(sizeof(kDefName)), 64u };
    uint32_t openOut0[2]{};
    char dlErrStr[64]{};
    RpcArg openArgs[4] = {
        { openIn0, sizeof(openIn0) },
        { const_cast<char *>(kDefName), static_cast<uint32_t>(sizeof(kDefName)) },
        { openOut0, sizeof(openOut0) },
        { dlErrStr, sizeof(dlErrStr) },
    };
    // Try remotectl1_open1 (static handle 8, method 2) first, fallback to remotectl_open (handle 0, method 0)
    int32_t rc = fastrpcInvoke(1u, 1, kSensorsPd, kRemotectl1Handle, fastrpcScalars(2u, 2u, 2u), openArgs, 5000u);
    if (rc != 0 || openOut0[1] != 0u) {
        memset(openOut0, 0, sizeof(openOut0));
        rc = fastrpcInvoke(1u, 1, kSensorsPd, 0u, fastrpcScalars(0u, 2u, 2u), openArgs, 5000u);
    }
    gRpc.defOpenRc = (rc == 0 && openOut0[1] != 0u) ? static_cast<int32_t>(openOut0[1]) : rc;
    if (rc == 0 && openOut0[1] == 0u && openOut0[0] != 0u) {
        gRpc.defHandle = openOut0[0];
        // adsp_default_listener_register() = method 0, 0 in, 0 out
        gRpc.defRegRc = fastrpcInvoke(1u, 1, kSensorsPd, gRpc.defHandle, fastrpcScalars(0u, 0u, 0u), nullptr, 5000u);
    }
    thread_terminate(current_thread());
}

void fastrpcThread(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "opd2404-fastrpc");
    unsigned enabled = 1u;
    if (PE_parse_boot_argn("opd2404-fastrpc", &enabled, sizeof(enabled)) && enabled == 0u) {
        gRpc.stage = -99;
        return;
    }
    gRpc.stage = 1;
    // Let Wi-Fi, UFS, Audio, USB, Display, and Camera complete early SMMU/boot setup first.
    IOSleep(8000);
    if (!setupSmmu()) { gRpc.stage = -1; return; }
    if (!setupDma()) { gRpc.stage = -2; return; }

    if (opd2404_adsp_fastrpc_attach) {
        opd2404_adsp_fastrpc_attach(onState, onRx, nullptr);
    }

    // Wait up to 30s for GLINK "fastrpcglink-apps-dsp" channel to come up
    for (unsigned i = 0; i < 600 && !(opd2404_adsp_fastrpc_is_up && opd2404_adsp_fastrpc_is_up()); ++i) {
        IOSleep(50);
    }
    if (!(opd2404_adsp_fastrpc_is_up && opd2404_adsp_fastrpc_is_up())) {
        gRpc.stage = -3;
        return;
    }
    if (opd2404_adsp_fastrpc_set_active) opd2404_adsp_fastrpc_set_active(true);

    // 1. FASTRPC_INIT_ATTACH_SNS (pd = SENSORS_PD = 2, kernel client_id = 0, arg0 = client_id 1)
    int32_t attachCid = 1;
    RpcArg attachArgs[1] = { { &attachCid, sizeof(attachCid) } };
    gRpc.attachRc = fastrpcInvoke(0u, 0, kSensorsPd, kInitHandle, fastrpcScalars(0u, 1u, 0u), attachArgs, 5000u);
    if (gRpc.attachRc != 0) {
        if (opd2404_adsp_fastrpc_set_active) opd2404_adsp_fastrpc_set_active(false);
        gRpc.stage = -4;
        return;
    }
    gRpc.stage = 2;

    // 2. Call static adsp_listener1_init2() (handle=7, mid=5) directly; fallback to adsp_listener_init2() (handle=3, mid=3).
    // Note: adsp_listener / adsp_listener1 are built-in static handles on DSP — never remotectl_open them!
    gRpc.init2Rc = fastrpcInvoke(0u, 1, kSensorsPd, kAdspListener1Handle, fastrpcScalars(5u, 0u, 0u), nullptr, 5000u);
    if (gRpc.init2Rc == 0) {
        gRpc.listenerHandle = kAdspListener1Handle;
        gRpc.next2Mid = 6u;
    } else {
        gRpc.init2Rc = fastrpcInvoke(0u, 1, kSensorsPd, kAdspListenerHandle, fastrpcScalars(3u, 0u, 0u), nullptr, 5000u);
        if (gRpc.init2Rc != 0) {
            if (opd2404_adsp_fastrpc_set_active) opd2404_adsp_fastrpc_set_active(false);
            gRpc.stage = -6;
            return;
        }
        gRpc.listenerHandle = kAdspListenerHandle;
        gRpc.next2Mid = 4u;
    }
    gRpc.stage = 4;

    // 3. Spawn default-listener registration on slot 1 concurrently with our next2() reverse-RPC loop on slot 0
    thread_t regTh = THREAD_NULL;
    if (kernel_thread_start(defaultListenerRegThread, nullptr, &regTh) == KERN_SUCCESS)
        thread_deallocate(regTh);

    // 4. Reverse-RPC listener loop: adsp_listener1_next2 (mid 6) or adsp_listener_next2 (mid 4), 2 in, 2 out
    uint32_t ctx = 0;
    int32_t result = 0;
    uint32_t outBufsLen = 0;
    for (;;) {
        uint32_t primIn[4] = { ctx, static_cast<uint32_t>(result), outBufsLen, kListenerBufBytes };
        uint32_t primOut[4]{};
        RpcArg nextArgs[4] = {
            { primIn, sizeof(primIn) },
            { gRpc.outBuf, outBufsLen },
            { primOut, sizeof(primOut) },
            { gRpc.inBuf, kListenerBufBytes },
        };
        const int32_t rc = fastrpcInvoke(0u, 1, kSensorsPd, gRpc.listenerHandle,
                                         fastrpcScalars(gRpc.next2Mid, 2u, 2u), nextArgs, 0u);
        gRpc.next2Rc = rc;
        if (rc != 0) {
            if (opd2404_adsp_fastrpc_set_active) opd2404_adsp_fastrpc_set_active(false);
            gRpc.stage = -7;
            return;
        }
        gRpc.stage = 5;
        gRpc.revCalls++;
        ctx = primOut[0];
        const uint32_t revHandle = primOut[1];
        const uint32_t revSc = primOut[2];
        const uint32_t inBufsLenReq = primOut[3];
        gRpc.lastRevHandle = revHandle;

        if (inBufsLenReq > kListenerBufBytes || scInHandles(revSc) + scOutHandles(revSc) > 0u) {
            result = kAeeEBadParm;
            outBufsLen = 0;
            continue;
        }
        const uint32_t nIn = scInBufs(revSc);
        const uint32_t nOut = scOutBufs(revSc);
        if (nIn + nOut > 16u) {
            result = kAeeEBadParm;
            outBufsLen = 0;
            continue;
        }

        RevArg rargs[16]{};
        SBuf ib{ gRpc.inBuf, gRpc.inBuf, gRpc.inBuf + kListenerBufBytes };
        bool ok = true;
        for (uint32_t i = 0; i < nIn; ++i) {
            uint32_t l = 0;
            if (!sbufReadU32(ib, l)) { ok = false; break; }
            rargs[i].len = l;
            if (l) {
                sbufAlign(ib, 8u);
                if (ib.cur + l > ib.end) { ok = false; break; }
                rargs[i].pv = ib.cur;
                ib.cur += l;
            }
        }
        for (uint32_t i = 0; ok && i < nOut; ++i) {
            uint32_t l = 0;
            if (!sbufReadU32(ib, l)) { ok = false; break; }
            rargs[nIn + i].len = l;
        }
        if (!ok) {
            result = kAeeEBadParm;
            outBufsLen = 0;
            continue;
        }

        // Pack output buffer headers & reserve output pointers inside gRpc.outBuf
        SBuf ob{ gRpc.outBuf, gRpc.outBuf, gRpc.outBuf + kListenerBufBytes };
        for (uint32_t i = 0; i < nOut; ++i) {
            const uint32_t l = rargs[nIn + i].len;
            if (!sbufWriteU32(ob, l, true)) { ok = false; break; }
            if (l) {
                sbufAlign(ob, 8u);
                if (ob.cur + l > ob.end) { ok = false; break; }
                rargs[nIn + i].pv = ob.cur;
                memset(ob.cur, 0, l);
                ob.cur += l;
            }
        }
        if (!ok) {
            result = kAeeEBadsiz;
            outBufsLen = 0;
            continue;
        }
        outBufsLen = static_cast<uint32_t>(ob.cur - ob.base);

        if (revHandle == 0u) {
            result = dispatchRemotectl(revSc, rargs);
        } else if (revHandle == 1u) {
            result = dispatchAppsStd(revSc, rargs);
        } else if (revHandle == 3u) {
            result = 0; // adspmsgd_apps no-op log sink
        } else {
            result = kAeeEUnsupported;
        }
        {
            char tok[24];
            snprintf(tok, sizeof(tok), "%u.%u=%d ", revHandle, gRpc.lastRevMethod, result);
            const size_t curL = strlen(gRpc.lastOps);
            const size_t addL = strlen(tok);
            if (curL + addL >= sizeof(gRpc.lastOps)) {
                const size_t shift = curL > 64u ? 64u : curL;
                memmove(gRpc.lastOps, gRpc.lastOps + shift, curL - shift + 1u);
            }
            strlcat(gRpc.lastOps, tok, sizeof(gRpc.lastOps));
            if (result != 0) {
                char etok[48];
                snprintf(etok, sizeof(etok), "%u.%u=%d(%s) ", revHandle, gRpc.lastRevMethod, result,
                         pathBasename(gRpc.lastPath));
                if (strlen(gRpc.errLog) + strlen(etok) < sizeof(gRpc.errLog)) {
                    strlcat(gRpc.errLog, etok, sizeof(gRpc.errLog));
                }
            }
        }
        if (result != 0) outBufsLen = 0;
    }
}

} // namespace

extern "C" void opd2404_fastrpc_start(void)
{
    unsigned initial = 0;
    if (!__atomic_compare_exchange_n(&gRpcStarted, &initial, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return;
    gRpc.lock = IOLockAlloc();
    gRpc.rxLock = IOSimpleLockAlloc();
    gRpc.rwFiles = IONewZero(RwFile, kMaxRwFiles);
    gRpc.rwPool = IONewZero(uint8_t, kMaxRwFiles * kRwFileMaxBytes);
    if (gRpc.rwFiles && gRpc.rwPool) {
        for (uint32_t i = 0; i < kMaxRwFiles; ++i) {
            gRpc.rwFiles[i].data = gRpc.rwPool + i * kRwFileMaxBytes;
        }
    } else {
        gRpc.rwFiles = nullptr;
    }
    gRpc.inBuf = IONewZero(uint8_t, kListenerBufBytes);
    gRpc.outBuf = IONewZero(uint8_t, kListenerBufBytes);
    if (!gRpc.lock || !gRpc.rxLock || !gRpc.inBuf || !gRpc.outBuf) {
        gRpc.stage = -10;
        return;
    }
    thread_t th = THREAD_NULL;
    if (kernel_thread_start(fastrpcThread, nullptr, &th) == KERN_SUCCESS)
        thread_deallocate(th);
    else
        gRpc.stage = -11;
}

extern "C" int opd2404_fastrpc_stage(void)
{
    return __atomic_load_n(&gRpc.stage, __ATOMIC_ACQUIRE);
}

extern "C" unsigned opd2404_fastrpc_report(char *out, size_t room)
{
    const int32_t st = __atomic_load_n(&gRpc.stage, __ATOMIC_ACQUIRE);
    if (!st) return 0;
    const int n = snprintf(
        out, room,
        "  fastrpc(sensorspd): stage=%d smmu=0x%x tx=%u/%u rx=%u(pd=%u,unm=%u) rc=(att=%d,i2=%d,dop=%d,dreg=%d,n2=%d) h=(l=%u,d=0x%x) "
        "rev=%u(h=%u,m=%u) mod=%u('%s') files=(op=%u,hit=%u,miss=%u,rd=%u,wr=%u) dirs=(%u/%u) stat=%u last='%s' miss='%s'\n"
        "  fastrpc_log: ops=[%s] errs=[%s]\n",
        st, gRpc.smmuInfo, gRpc.txMsgs, gRpc.txFails, gRpc.rxMsgs, gRpc.rxPdNotify, gRpc.rxUnmatched,
        gRpc.attachRc, gRpc.init2Rc, gRpc.defOpenRc, gRpc.defRegRc, gRpc.next2Rc, gRpc.listenerHandle, gRpc.defHandle,
        gRpc.revCalls, gRpc.lastRevHandle, gRpc.lastRevMethod,
        gRpc.modOpens, gRpc.lastMod,
        gRpc.fileOpens, gRpc.fileHits, gRpc.fileMisses, gRpc.fileReads, gRpc.fileWrites,
        gRpc.dirOpens, gRpc.dirReads, gRpc.statCalls, gRpc.lastPath, gRpc.lastMiss,
        gRpc.lastOps, gRpc.errLog);
    return n > 0 && static_cast<size_t>(n) < room ? static_cast<unsigned>(n) : 0u;
}
