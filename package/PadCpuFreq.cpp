// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2404 / SM8650 4-domain CPU EPSS + L3 DVFS driver.
// Hardware domains from bound OPD2404 stock FDT (qcom,cpufreq-epss):
//   domain 0 (0x17d91000): cpu 0, 1       (2x Cortex-A520, E cluster)
//   domain 1 (0x17d92000): cpu 5, 6       (2x Cortex-A720-low, P cluster)
//   domain 2 (0x17d93000): cpu 7          (1x Cortex-X4, Prime cluster)
//   domain 3 (0x17d94000): cpu 2, 3, 4    (3x Cortex-A720-high, P cluster)
//   L3 EPSS  (0x17d90000): shared-offset vote 0x90, LUT 0x100
// Boot arg `opd2404-cpufreq=<mode>` (default 4):
//   0  disabled
//   1  read-only: map windows, parse LUTs, report live state
//   3  static max non-turbo level on all 4 domains + L3
//   4  16 ms dynamic governor with GPU frame floor + L3 scaling
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <pexpert/pexpert.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <string.h>
#include "PadPlatformLock.h"
#include "QcomRpmh.h"
#include "PadRpmhVote.h"

extern "C" {
extern uint64_t opd2404_cpu_idle_mach(int cpu) __attribute__((weak_import));
extern void opd2404_sched_set_pcore_rotation(uint64_t preferred_bitmask, uint64_t migration_bitmask) __attribute__((weak_import));
extern volatile uint32_t native_adreno_method_stats[22][4] __attribute__((weak_import));
extern volatile uint32_t opd2404_gpu_busy_pct __attribute__((weak_import));
extern uint32_t opd2404_display_cadence[11] __attribute__((weak_import));
extern uint32_t opd2404_direct_latches __attribute__((weak_import));
extern volatile int32_t opd2404_thermal_now[8] __attribute__((weak_import));
extern void opd2404_thermal_sample(void) __attribute__((weak_import));
extern unsigned armcpu_pad_sgi_probe(char *out, unsigned size) __attribute__((weak_import));
}

namespace {
constexpr unsigned kDomains = 4;
constexpr unsigned kCpus = 8;
constexpr uint64_t kDomainBase[kDomains] = {0x17d91000, 0x17d92000, 0x17d93000, 0x17d94000};
constexpr unsigned kDomainCpus[kDomains] = {2, 2, 1, 3};
constexpr unsigned kCpuDomain[kCpus] = {0, 0, 3, 3, 3, 1, 1, 2};
constexpr uint64_t kL3Base = 0x17d90000;
constexpr uint64_t kWindowSize = 0x1000;
constexpr uint32_t kRegEnable = 0x0;
constexpr uint32_t kRegDomainState = 0x20;
constexpr uint32_t kRegL3Vote = 0x90;
constexpr uint32_t kRegDcvsCtrl = 0xb0;
constexpr uint32_t kRegFreqLut = 0x100;
constexpr uint32_t kRegPerfState = 0x320;
constexpr unsigned kLutEntries = 40;
constexpr uint32_t kXoKHz = 19200;
constexpr uint32_t kGpllHalfKHz = 300000;

// SM8650 RPMh BCM voting for CPU-side LLCC (SH0) + LPDDR5X (MC0) + ACV perfmode.
// Addresses/aux come directly from the board's AOP cmd-db (0x81c60000); votes go
// through APSS RSC DRV2 (0x17a20000, TCS 2) serialized by PadPlatformResource::Rpmh.
constexpr uint64_t kRscBase = 0x17a20000ULL;
constexpr uint64_t kRscSize = 0x10000ULL;
constexpr uint32_t kRscTcs = 0xd00u;
constexpr unsigned kOwnedTcs = 2u;
constexpr uint64_t kCmdDbBase = 0x81c60000ULL;
constexpr uint32_t kCmdDbSize = 0x20000u;
constexpr unsigned kDdrLevels = 10u;
constexpr uint32_t kCpuDdrKbps[kDdrLevels] = {
    0u, 2136718u, 3000000u, 6074218u, 6671875u,
    8171875u, 10687500u, 12449218u, 14398437u, 16500000u
};

struct BcmInfo {
    uint32_t addr;
    uint32_t unit;
    uint16_t width;
    uint8_t vcd;
    bool valid;
};

struct CpuDdrVoter {
    IOMemoryMap *rscMap;
    uintptr_t rscVa;
    BcmInfo sh0;
    BcmInfo mc0;
    BcmInfo acv;
    uint32_t addrs[3];
    uint32_t words[kDdrLevels][3];
    unsigned count;
    bool ready;
    unsigned curLevel;
    uint32_t votesOk;
    uint32_t votesFail;
};

CpuDdrVoter gDdr = {};
unsigned gDdrEnable = 1;

struct Window {
    IOMemoryMap *map;
    uintptr_t va;
    int voted;
    uint32_t votedKHz;
    uint32_t preKHz;
    uint32_t minKHz;
    uint32_t maxKHz;
    unsigned rawRows;
    unsigned usableRows;
    uint32_t dcvsCtrl;
};

struct Levels {
    unsigned count;
    uint8_t index[kLutEntries];
    uint32_t khz[kLutEntries];
};

Window gDomain[kDomains], gL3;
Levels gLevels[kDomains], gL3Levels;
unsigned gMode = 4;
uint32_t gCapKHz = 0;
uint32_t gFloorKHz = 0;
unsigned gFrameMs = 300;
unsigned gFramePct = 60;
IOLock *gLock = nullptr;
unsigned gStarted = 0;
volatile uint32_t gStage = 0;
volatile uint32_t gGovChanges[kDomains];
volatile uint32_t gGovMeanMHz[kDomains];
volatile uint32_t gGovMeanBusy[kDomains];
volatile uint32_t gThrottleBusy[kDomains];
volatile uint32_t gThrottleHits[kDomains];
volatile uint32_t gThrottleMinMHz[kDomains];
volatile uint32_t gFrameWindows = 0;
volatile uint32_t gCurBusyPm[kDomains];
volatile uint64_t gRotPrefMask = 0;
volatile uint64_t gRotMigMask = 0;
volatile uint32_t gRotChanges = 0;

inline uint32_t rd32(uintptr_t base, uint32_t reg) {
    return *reinterpret_cast<volatile uint32_t *>(base + reg);
}

inline void wr32(uintptr_t base, uint32_t reg, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(base + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

inline uint32_t lutKHz(uint32_t row) {
    const uint32_t src = row >> 30;
    const uint32_t lval = row & 0xff;
    return src ? kXoKHz * lval : kGpllHalfKHz;
}

inline uint16_t le16p(const uint8_t *p) {
    return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}

inline uint32_t le32p(const uint8_t *p) {
    return static_cast<uint32_t>(le16p(p)) | (static_cast<uint32_t>(le16p(p + 2)) << 16);
}

bool parseCmdDbBcm(const uint8_t *db, size_t bytes, const char *name, bool needUnitWidth, BcmInfo &out) {
    out = {};
    if (!db || bytes < 144u || le32p(db + 4) != QCOM_CMD_DB_MAGIC) return false;
    uint8_t id[8] = {};
    for (unsigned i = 0; i < 8u && name[i]; ++i) id[i] = static_cast<uint8_t>(name[i]);
    for (unsigned s = 0; s < 8u; ++s) {
        const uint8_t *slv = db + 8u + 16u * s;
        const uint16_t slvId = le16p(slv);
        if (!slvId) break;
        if (slvId != 5u) continue;  // BCM slave
        const size_t heads = 144u + le16p(slv + 2);
        const size_t data = 144u + le16p(slv + 4);
        const size_t cnt = le16p(slv + 6);
        if (heads > bytes || cnt * 24u > bytes - heads) return false;
        for (size_t e = 0; e < cnt; ++e) {
            const uint8_t *ent = db + heads + 24u * e;
            bool match = true;
            for (unsigned i = 0; i < 8u; ++i) {
                if (ent[i] != id[i]) { match = false; break; }
            }
            if (!match) continue;
            const uint32_t addr = le32p(ent + 16);
            const size_t auxLen = le16p(ent + 20);
            const size_t auxOff = data + le16p(ent + 22);
            if (!addr || (addr & 3u) || auxLen != 8u || auxOff > bytes || auxLen > bytes - auxOff) return false;
            const uint8_t *aux = db + auxOff;
            const uint32_t unit = le32p(aux);
            const uint16_t width = le16p(aux + 4);
            const uint8_t vcd = aux[6];
            if (needUnitWidth && (!unit || !width)) return false;
            out.addr = addr;
            out.unit = unit;
            out.width = width;
            out.vcd = vcd;
            out.valid = true;
            return true;
        }
    }
    return false;
}

bool initCpuDdrVoter() {
    if (gDdr.ready) return true;
    IODeviceMemory *dbMem = IODeviceMemory::withRange(kCmdDbBase, kCmdDbSize);
    IOMemoryMap *dbMap = dbMem ? dbMem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (dbMem) dbMem->release();
    uint8_t *copy = dbMap ? static_cast<uint8_t *>(IOMallocData(kCmdDbSize)) : nullptr;
    bool ok = false;
    if (dbMap && copy) {
        const uintptr_t dbVa = static_cast<uintptr_t>(dbMap->getVirtualAddress());
        for (uint32_t off = 0; off < kCmdDbSize; off += 4u) {
            const uint32_t w = rd32(dbVa, off);
            memcpy(copy + off, &w, 4u);
        }
        const bool haveSh0 = parseCmdDbBcm(copy, kCmdDbSize, "SH0", true, gDdr.sh0);
        const bool haveMc0 = parseCmdDbBcm(copy, kCmdDbSize, "MC0", true, gDdr.mc0);
        const bool haveAcv = parseCmdDbBcm(copy, kCmdDbSize, "ACV", false, gDdr.acv);
        if (haveSh0 && haveMc0) {
            BcmInfo list[3] = {gDdr.sh0, gDdr.mc0, gDdr.acv};
            const unsigned busw[3] = {16u, 4u, 0u};
            const bool fixed[3] = {false, false, true};
            gDdr.count = haveAcv ? 3u : 2u;
            for (unsigned j = 0; j < gDdr.count; ++j) {
                gDdr.addrs[j] = list[j].addr;
                const bool commit = (j + 1u == gDdr.count) || (list[j].vcd != list[j + 1u].vcd);
                for (unsigned i = 0; i < kDdrLevels; ++i) {
                    uint32_t data = commit ? 0x40000000u : 0u;
                    const uint32_t kbps = kCpuDdrKbps[i];
                    if (kbps) {
                        data |= 0x20000000u;
                        if (fixed[j]) {
                            if (kbps >= 10687500u) data |= 4u;
                        } else {
                            uint64_t peak = (static_cast<uint64_t>(kbps) * list[j].width) / busw[j];
                            peak = (peak * 1000ULL) / list[j].unit;
                            const uint32_t vote = peak > 0x3fffULL ? 0x3fffu : (peak ? static_cast<uint32_t>(peak) : 1u);
                            data |= (vote << 14) | vote;
                        }
                    }
                    gDdr.words[i][j] = data;
                }
            }
            ok = true;
        }
    }
    if (copy) IOFreeData(copy, kCmdDbSize);
    if (dbMap) dbMap->release();
    if (!ok) return false;

    IODeviceMemory *rscMem = IODeviceMemory::withRange(kRscBase, kRscSize);
    gDdr.rscMap = rscMem ? rscMem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (rscMem) rscMem->release();
    gDdr.rscVa = gDdr.rscMap ? static_cast<uintptr_t>(gDdr.rscMap->getVirtualAddress()) : 0;
    gDdr.ready = (gDdr.rscVa != 0);
    gDdr.curLevel = 0;
    return gDdr.ready;
}

bool sendCpuDdrVote(unsigned level) {
    if (!gDdr.ready || !gDdr.rscVa || !gDdr.count || level >= kDdrLevels) return false;
    const QcomRscLayout layout = qcom_rsc_layout(rd32(gDdr.rscVa, 0u));
    const uint32_t bit = 1u << kOwnedTcs;
    const uint32_t own = kRscTcs + kOwnedTcs * layout.tcs_stride;

    PadPlatformGuard guard(PadPlatformResource::Rpmh);
    if (!guard) { ++gDdr.votesFail; return false; }

    const uint32_t irqEn = rd32(gDdr.rscVa, kRscTcs);
    if (irqEn == UINT32_MAX || (rd32(gDdr.rscVa, kRscTcs + layout.irq_status) & bit) ||
        rd32(gDdr.rscVa, own + layout.status) != 1u) {
        ++gDdr.votesFail;
        return false;
    }

    uint32_t merged[4] = {};
    for (unsigned i = 0; i < gDdr.count && i < 4u; ++i)
        merged[i] = opd2404_rpmh_merge_write(OPD2404_RPMH_CLIENT_CPU, gDdr.addrs[i], gDdr.words[level][i]);
    QcomRpmhWrite ops[32];
    unsigned n = qcom_rpmh_active_request(&layout, kOwnedTcs, gDdr.addrs, merged, gDdr.count, ops, 32u);
    if (!n) { ++gDdr.votesFail; return false; }

    wr32(gDdr.rscVa, kRscTcs, irqEn | bit);
    for (unsigned i = 0; i < n; ++i) wr32(gDdr.rscVa, kRscTcs + ops[i].offset, ops[i].value);
    bool done = false;
    for (unsigned i = 0; i < 3000u; ++i) {
        if ((rd32(gDdr.rscVa, kRscTcs + layout.irq_status) & bit) &&
            rd32(gDdr.rscVa, own + layout.status) == 1u) {
            done = true;
            break;
        }
        IODelay(10);
    }
    wr32(gDdr.rscVa, own + layout.control, 1u << 16);
    n = qcom_rpmh_finish(&layout, kOwnedTcs, ops, 32u);
    for (unsigned i = 0; i < n; ++i) wr32(gDdr.rscVa, kRscTcs + ops[i].offset, ops[i].value);
    wr32(gDdr.rscVa, own + layout.wait_for_cmpl, 0u);
    wr32(gDdr.rscVa, kRscTcs, (rd32(gDdr.rscVa, kRscTcs) & ~bit) | (irqEn & bit));

    if (done) {
        gDdr.curLevel = level;
        ++gDdr.votesOk;
    } else {
        ++gDdr.votesFail;
    }
    return done;
}

bool mapWindow(Window &w, uint64_t base) {
    IODeviceMemory *mem = IODeviceMemory::withRange(base, kWindowSize);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0;
    w.voted = -1;
    return w.va != 0;
}

void buildLevels(Window &w, Levels &l, bool filterTurbo) {
    l.count = 0;
    w.rawRows = 0;
    uint32_t prev = 0;
    for (unsigned i = 0; i < kLutEntries; ++i) {
        const uint32_t row = rd32(w.va, kRegFreqLut + i * 4);
        const uint32_t khz = lutKHz(row);
        if (!khz || (i > 0 && khz == prev)) break;
        w.rawRows = i + 1;
        prev = khz;
        if (filterTurbo && ((row >> 16) & 7) == 1) continue;
        if (gCapKHz && khz > gCapKHz) continue;
        unsigned at = l.count;
        while (at > 0 && l.khz[at - 1] > khz) {
            l.khz[at] = l.khz[at - 1];
            l.index[at] = l.index[at - 1];
            --at;
        }
        l.khz[at] = khz;
        l.index[at] = static_cast<uint8_t>(i);
        ++l.count;
    }
    // Fallback if turbo filtering removed every row (e.g., single-core cluster).
    if (!l.count && filterTurbo) {
        buildLevels(w, l, false);
        return;
    }
    if (gFloorKHz && l.count > 1) {
        unsigned first = 0;
        while (first + 1 < l.count && l.khz[first] < gFloorKHz) ++first;
        for (unsigned i = first; i < l.count; ++i) {
            l.khz[i - first] = l.khz[i];
            l.index[i - first] = l.index[i];
        }
        l.count -= first;
    }
    w.usableRows = l.count;
    w.minKHz = l.count ? l.khz[0] : 0;
    w.maxKHz = l.count ? l.khz[l.count - 1] : 0;
}

void setDomainLevel(unsigned d, unsigned at) {
    Window &w = gDomain[d];
    const uint32_t level = gLevels[d].index[at];
    wr32(w.va, kRegPerfState, level);
    const uint32_t dcvs = rd32(w.va, kRegDcvsCtrl);
    w.dcvsCtrl = dcvs;
    if (dcvs & 1) {
        for (unsigned c = 1; c < kDomainCpus[d]; ++c) {
            wr32(w.va, kRegPerfState + c * 4, level);
        }
    }
    w.voted = static_cast<int>(level);
    w.votedKHz = gLevels[d].khz[at];
}

void setL3Level(unsigned at) {
    if (!gL3.va || at >= gL3Levels.count) return;
    const uint32_t level = gL3Levels.index[at];
    if (gL3.voted == static_cast<int>(level)) return;
    wr32(gL3.va, kRegL3Vote, level);
    gL3.voted = static_cast<int>(level);
    gL3.votedKHz = gL3Levels.khz[at];
}

void initEnabledWindows(bool applyStaticVote) {
    for (unsigned d = 0; d < kDomains; ++d) {
        Window &w = gDomain[d];
        if (!w.va || !(rd32(w.va, kRegEnable) & 1)) continue;
        if (!w.usableRows) {
            w.preKHz = (rd32(w.va, kRegDomainState) & 0xff) * kXoKHz;
            w.dcvsCtrl = rd32(w.va, kRegDcvsCtrl);
            // Multi-core clusters skip 1-core-only turbo rows; 1-core Prime cluster keeps all rows.
            buildLevels(w, gLevels[d], kDomainCpus[d] > 1);
        }
        if (applyStaticVote && w.voted < 0 && gLevels[d].count) {
            setDomainLevel(d, gLevels[d].count - 1);
        }
    }
    if (gL3.va && (rd32(gL3.va, kRegEnable) & 1)) {
        if (!gL3.usableRows) {
            buildLevels(gL3, gL3Levels, false);
        }
        if (applyStaticVote && gL3.voted < 0 && gL3Levels.count) {
            setL3Level(gL3Levels.count - 1);
        }
    }
}

void governorThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "caihong-cpufreq");
    if (&armcpu_pad_sgi_probe) {
        armcpu_pad_sgi_probe(nullptr, 0);
    }
    uint64_t lastIdle[kCpus] = {};
    uint64_t lastT = mach_absolute_time();
    for (unsigned c = 0; c < kCpus; ++c) {
        lastIdle[c] = opd2404_cpu_idle_mach ? opd2404_cpu_idle_mach(static_cast<int>(c)) : 0;
    }
    unsigned cur[kDomains] = {};
    unsigned down[kDomains] = {};
    bool ready[kDomains] = {};
    bool l3Ready = false;
    unsigned curL3 = 0;
    unsigned downL3 = 0;
    bool ddrInitTried = false;
    unsigned downDdr = 0;

    uint64_t frameAbs = 0, frameEnd = 0;
    uint64_t gameHoldAbs = 0, gameEnd = 0;
    uint64_t uiBoostHoldAbs = 0, uiBoostEnd = 0;
    nanoseconds_to_absolutetime(static_cast<uint64_t>(gFrameMs) * 1000000ull, &frameAbs);
    nanoseconds_to_absolutetime(600000000ull, &gameHoldAbs);
    nanoseconds_to_absolutetime(200000000ull, &uiBoostHoldAbs);
    uint32_t prevBeforeMiss = &opd2404_display_cadence
        ? __atomic_load_n(&opd2404_display_cadence[6], __ATOMIC_RELAXED) : 0u;
    uint32_t prevUntilMiss = &opd2404_display_cadence
        ? __atomic_load_n(&opd2404_display_cadence[7], __ATOMIC_RELAXED) : 0u;
    uint32_t prevLatches = &opd2404_direct_latches
        ? __atomic_load_n(&opd2404_direct_latches, __ATOMIC_RELAXED) : 0u;
    uint32_t submits = &native_adreno_method_stats
        ? (native_adreno_method_stats[5][0] + native_adreno_method_stats[19][0] + native_adreno_method_stats[21][0])
        : 0;
    uint32_t recent = 0;
    uint64_t subWinNs = 0;
    uint32_t subWinCount = 0;
    uint64_t sustainedGpuNs = 0;
    uint64_t sustainedHighGpuNs = 0;
    uint64_t coolGpuNs = 0;

    uint64_t winNs = 0;
    uint64_t khzNs[kDomains] = {};
    uint64_t busyNs[kDomains] = {};
    uint32_t changes[kDomains] = {};
    bool fastPoll = false;
    unsigned thermTick = 0;
    uint64_t curRotPref = 0ULL;
    uint64_t curRotMig = 0ULL;
    bool d2Avoided = false;
    bool d1Avoided = false;
    unsigned d2EnterTicks = 0u;
    unsigned d2ExitTicks = 0u;
    unsigned d1EnterTicks = 0u;
    unsigned d1ExitTicks = 0u;
    bool rotInit = false;
    uint64_t ewmaBusy[kDomains] = {};
    uint8_t highStreak[kDomains] = {};

    for (;;) {
        IOSleep(fastPoll ? 8 : 16);
        // Refresh TSENS every ~250 ms so CPU thermal throttling responds rapidly before
        // SM8650 hardware critical shutdown (~110-115 C) can pull PS_HOLD low.
        if ((++thermTick & 15u) == 0u && opd2404_thermal_sample) {
            opd2404_thermal_sample();
        }
        int32_t domTempMc[kDomains] = {0, 0, 0, 0};
        int32_t maxCpuTempMc = 0;
        int32_t gpuTempMc = 0;
        if (&opd2404_thermal_now) {
            for (unsigned d = 0; d < kDomains; ++d) {
                const int32_t tmc = __atomic_load_n(&opd2404_thermal_now[d], __ATOMIC_RELAXED);
                if (tmc > 0 && tmc < 150000) {
                    domTempMc[d] = tmc;
                    if (tmc > maxCpuTempMc) maxCpuTempMc = tmc;
                }
            }
            const int32_t cpuss = __atomic_load_n(&opd2404_thermal_now[4], __ATOMIC_RELAXED);
            if (cpuss > maxCpuTempMc && cpuss < 150000) maxCpuTempMc = cpuss;
            const int32_t gtmc = __atomic_load_n(&opd2404_thermal_now[5], __ATOMIC_RELAXED);
            if (gtmc > 0 && gtmc < 150000) gpuTempMc = gtmc;
        }
        const uint64_t t = mach_absolute_time();
        const uint64_t dt = t - lastT;
        lastT = t;
        if (!dt) continue;

        uint64_t ns = 0;
        absolutetime_to_nanoseconds(dt, &ns);
        winNs += ns;

        const uint32_t gpuBusyPct = &opd2404_gpu_busy_pct
            ? __atomic_load_n(&opd2404_gpu_busy_pct, __ATOMIC_RELAXED) : 100u;
        uint32_t submitDelta = 0u;
        if (frameAbs && &native_adreno_method_stats) {
            const uint32_t now = native_adreno_method_stats[5][0] + native_adreno_method_stats[19][0] + native_adreno_method_stats[21][0];
            submitDelta = now - submits;
            recent = ((recent << 1) | (submitDelta != 0u ? 1u : 0u)) & 15u;
            if (submitDelta != 0u) {
                frameEnd = t + frameAbs;
                subWinCount += submitDelta;
            }
            submits = now;
            subWinNs += ns;
            // Classify sustained 3D gaming (thermal-sharing CPU/L3/DDR clamp) quickly enough
            // that Cyberpunk 2077 enters activeGaming during early loading (~1.2 s @ >=75% GPU
            // or >=74 C) BEFORE d2 boils to 90+ C, while short/cool 120 Hz desktop animations
            // (40-65 C, <1.6 s, moderate GPU load) never trip activeGaming. Decay smoothly on
            // brief loading pauses instead of hard-resetting at 500 ms.
            if (t < frameEnd && gpuBusyPct >= 75u) {
                sustainedHighGpuNs += ns;
                sustainedGpuNs += ns;
                coolGpuNs = 0;
            } else if (t < frameEnd && gpuBusyPct >= 55u) {
                sustainedGpuNs += ns;
                sustainedHighGpuNs = (sustainedHighGpuNs > ns / 2u) ? (sustainedHighGpuNs - ns / 2u) : 0;
                coolGpuNs = 0;
            } else if (gpuBusyPct < 40u || t >= frameEnd) {
                coolGpuNs += ns;
                sustainedHighGpuNs = (sustainedHighGpuNs > ns) ? (sustainedHighGpuNs - ns) : 0;
                sustainedGpuNs = (sustainedGpuNs > ns / 2u) ? (sustainedGpuNs - ns / 2u) : 0;
                if (coolGpuNs >= 2500000000ull) {
                    sustainedGpuNs = 0;
                    sustainedHighGpuNs = 0;
                    coolGpuNs = 0;
                }
            }
            if (subWinCount >= 6u &&
                ((sustainedHighGpuNs >= 1200000000ull && gpuBusyPct >= 75u) ||
                 (sustainedGpuNs >= 2200000000ull && gpuBusyPct >= 58u) ||
                 (gpuTempMc >= 88000 && gpuBusyPct >= 58u) ||
                 (maxCpuTempMc >= 74000 && gpuBusyPct >= 62u))) {
                gameEnd = t + gameHoldAbs;
                subWinNs = 0;
                subWinCount = 0;
            } else if (subWinNs >= 250000000ull) {
                subWinNs = 0;
                subWinCount = 0;
            }
        }
        const bool framing = t < frameEnd;
        const bool activeGaming = t < gameEnd;
        if (framing) __atomic_fetch_add(&gFrameWindows, 1u, __ATOMIC_RELAXED);
        const uint32_t curBeforeMiss = &opd2404_display_cadence
            ? __atomic_load_n(&opd2404_display_cadence[6], __ATOMIC_RELAXED) : 0u;
        const uint32_t beforeMissDelta = curBeforeMiss - prevBeforeMiss;
        prevBeforeMiss = curBeforeMiss;
        const uint32_t curUntilMiss = &opd2404_display_cadence
            ? __atomic_load_n(&opd2404_display_cadence[7], __ATOMIC_RELAXED) : 0u;
        const uint32_t untilMissDelta = curUntilMiss - prevUntilMiss;
        prevUntilMiss = curUntilMiss;
        const uint32_t curLatches = &opd2404_direct_latches
            ? __atomic_load_n(&opd2404_direct_latches, __ATOMIC_RELAXED) : 0u;
        const uint32_t latchDelta = curLatches - prevLatches;
        prevLatches = curLatches;

        uint64_t busy[kDomains] = {};
        for (unsigned c = 0; c < kCpus; ++c) {
            const uint64_t idle = opd2404_cpu_idle_mach ? opd2404_cpu_idle_mach(static_cast<int>(c)) : 0;
            const uint64_t di = idle - lastIdle[c];
            lastIdle[c] = idle;
            const uint64_t b = di >= dt ? 0 : (dt - di) * 1000 / dt;
            const unsigned d = kCpuDomain[c];
            if (b > busy[d]) busy[d] = b;
        }
        // Instant 1st-tick boost on 120 Hz desktop animations (!activeGaming) so WindowServer
        // never spends the first 30-50 ms of an animation crawling on a 480-499 MHz cold core.
        if (framing && !activeGaming &&
            (beforeMissDelta >= 1u || untilMissDelta >= 1u ||
             ((latchDelta >= 1u || submitDelta >= 2u) &&
              (busy[1] >= 450u || busy[2] >= 450u || busy[3] >= 450u ||
               ewmaBusy[2] >= 450u || ewmaBusy[3] >= 450u)))) {
            uiBoostEnd = t + uiBoostHoldAbs;
        }
        const bool uiDeadlineBoost = framing && !activeGaming && (t < uiBoostEnd);
        for (unsigned d = 0; d < kDomains; ++d) {
            if (busy[d] >= 880) {
                if (highStreak[d] < 8) ++highStreak[d];
            } else {
                highStreak[d] = 0;
            }
            // PELT-like EWMA utilization (~32-48 ms time constant) ignores single-tick
            // 8-16 ms idle wakeups that previously pinned d3=3.15 GHz, L3=2035 MHz and
            // DDR=16.5 GB/s+ACV, while fast-attacking in ~24-32 ms on sustained 100% CPU load.
            if (highStreak[d] >= 2) {
                ewmaBusy[d] = (ewmaBusy[d] + busy[d] * 3u) / 4u;
            } else {
                ewmaBusy[d] = (ewmaBusy[d] * 3u + busy[d]) / 4u;
            }
        }

        uint64_t maxPBusy = 0;
        for (unsigned d = 1; d < kDomains; ++d) {
            if (ewmaBusy[d] > maxPBusy) maxPBusy = ewmaBusy[d];
        }
        const uint64_t avgPBusy = (ewmaBusy[1] * 2u + ewmaBusy[2] + ewmaBusy[3] * 3u) / 6u;
        const uint64_t blendedPBusy = (avgPBusy > maxPBusy / 2u) ? avgPBusy : (maxPBusy / 2u);
        const bool heavyCpuGaming = activeGaming && (maxPBusy >= 700u || blendedPBusy >= 550u);
        const bool gpuSaturated = activeGaming && (gpuBusyPct >= 94u);
        const bool cpuStarvingGpu = heavyCpuGaming && (gpuBusyPct < 92u);
        // v452: Strict 4-way workload isolation:
        // 1. Pure CPU (!activeGaming && gpuBusyPct < 25%): 100% uncapped turbo + full L3/DDR.
        // 2. Warm GPU+UI compositing (!activeGaming && framing && gpuBusyPct >= 25%):
        //    zero-LMh d3 efficiency plateau (2.59-2.75 GHz) + dynamic P-core rotation.
        // 3. Heavy CPU-bound 3D gaming (activeGaming && heavyCpuGaming && !gpuSaturated):
        //    full v415 kHeavyGameMaxKHz + L3 1747/1555 MHz + DDR lvl 6 (<92 C).
        // 4. GPU-saturated 3D (activeGaming && gpuSaturated):
        //    v415 low-voltage CPU knee (1.21-1.40 GHz) + L3 1152 MHz + DDR lvl 2 so CPU die
        //    heat never pushes Adreno 750 into the 95 C thermal wall.
        const bool warmUiGpu = !activeGaming && framing && (gpuBusyPct >= 25u);
        const unsigned downHold = activeGaming ? 12u : (fastPoll ? 5u : 3u);
        uint32_t domEffCapKHz[kDomains] = {};
        IOLockLock(gLock);
        for (unsigned d = 0; d < kDomains; ++d) {
            const uint64_t effBusy = ewmaBusy[d];
            gCurBusyPm[d] = static_cast<uint32_t>(effBusy);
            Window &w = gDomain[d];
            if (!w.va || !(rd32(w.va, kRegEnable) & 1)) continue;
            Levels &l = gLevels[d];
            if (!ready[d]) {
                if (!w.usableRows) {
                    w.preKHz = (rd32(w.va, kRegDomainState) & 0xff) * kXoKHz;
                    w.dcvsCtrl = rd32(w.va, kRegDcvsCtrl);
                    buildLevels(w, l, kDomainCpus[d] > 1);
                }
                if (!l.count) continue;
                cur[d] = l.count - 1;
                setDomainLevel(d, cur[d]);
                ready[d] = true;
            }
            unsigned effCapIdx = l.count - 1;
            uint32_t obsStateKHz = 0u;

            // Per-cluster independent DVFS at SM8650's low-voltage efficiency knee:
            // Each cluster scales from its own utilization (target ~78%, utilMul=128) so
            // lightly-loaded clusters (e.g. X4 d2 @ 25% busy, d1 @ 42% busy) stay in the
            // ~1.55-1.75 GHz low-voltage band instead of burning ~1.0V at 2.55-2.75 GHz,
            // while any busy cluster ramps immediately up to kGameMaxKHz to lock 60.0 FPS.
            // Pure CPU workloads (!activeGaming) remain completely uncapped.
            unsigned want = l.count - 1;
            const uint64_t effLoad = (uiDeadlineBoost && d > 0 && busy[d] > effBusy) ? busy[d] : effBusy;
            const uint64_t maxJumpBusy = (uiDeadlineBoost && d > 0) ? 620u : 820u;
            if (effLoad < maxJumpBusy) {
                const uint64_t utilMul = activeGaming
                    ? (gpuSaturated ? 118u : ((d == 2) ? 138u : 128u))
                    : ((uiDeadlineBoost && d > 0) ? 160u : ((framing && d > 0) ? 135u : 125u));
                const uint64_t need = static_cast<uint64_t>(l.khz[cur[d]]) * effLoad * utilMul / 100000;
                want = 0;
                while (want + 1 < l.count && l.khz[want] < need) ++want;
            }
            if (effBusy >= 350 && cur[d] < l.count) {
                const uint32_t stateKHz = (rd32(w.va, kRegDomainState) & 0xff) * kXoKHz;
                obsStateKHz = stateKHz;
                if (effBusy >= 500) {
                    gThrottleBusy[d] = gThrottleBusy[d] + 1;
                    if (stateKHz && stateKHz * 5 < l.khz[cur[d]] * 4) {
                        gThrottleHits[d] = gThrottleHits[d] + 1;
                        const uint32_t stateMHz = stateKHz / 1000;
                        if (!gThrottleMinMHz[d] || stateMHz < gThrottleMinMHz[d]) gThrottleMinMHz[d] = stateMHz;
                    }
                }
            }
            if (framing) {
                // During 99% GPU-bound 3D workloads (activeGaming && !cpuStarvingGpu), do not
                // pin idle CPU clusters (especially X4 prime d2) to the 60% framing floor; let
                // them drop to minKHz (~672 MHz, matching stock Android) so CPU die heat does
                // not soak the adjacent GPU. Busy clusters (>=50%) and CPU-bound scenes
                // (cpuStarvingGpu) and 120 Hz desktop animations (!activeGaming) keep full floors.
                const uint32_t baseFloorPct = (activeGaming && !cpuStarvingGpu) ? 0u : gFramePct;
                uint32_t floorKHz = static_cast<uint32_t>(
                    (static_cast<uint64_t>(l.khz[l.count - 1]) * baseFloorPct) / 100u);
                if (activeGaming && cpuStarvingGpu && maxPBusy >= 350) {
                    // SM8650 low-voltage efficiency knee landing pad: ONLY when CPU is actively
                    // starving the GPU (gpuBusyPct < 92%) and only for genuinely busy clusters,
                    // so 99% GPU-bound workloads let idle X4/A720 clusters drop to 480-800 MHz
                    // just like stock Android instead of burning +3-4W of die heat next to GPU.
                    static constexpr uint32_t kGameFloorKHz[kDomains] = {
                        1056000u, 1555200u, 1958400u, 2035200u
                    };
                    if (effBusy >= 350) {
                        if (floorKHz < kGameFloorKHz[d]) floorKHz = kGameFloorKHz[d];
                    }
                } else if (uiDeadlineBoost && d > 0 && (busy[d] >= 350u || effBusy >= 300u)) {
                    // v450/v451: 120 Hz UI/WindowServer deadline pressure: lift active d3 to 88%
                    // (~2.75 GHz efficiency knee, avoiding >1.05V 3.15 GHz LMh bounce), while
                    // keeping hot d2 (>=88 C) out of high-voltage spikes.
                    const uint32_t uiPct = (d == 3)
                        ? 88u
                        : ((d == 2 && domTempMc[2] >= 88000) ? 62u : 78u);
                    const uint32_t uiKHz = static_cast<uint32_t>(
                        (static_cast<uint64_t>(l.khz[l.count - 1]) * uiPct) / 100u);
                    if (floorKHz < uiKHz) floorKHz = uiKHz;
                } else if (uiDeadlineBoost && d > 0) {
                    // Keep all P-core clusters warm (~58%, ~1.8 GHz) across the brief 250 ms
                    // uiDeadlineBoost window so WindowServer, _rtSubmitExecutor, and AppKit
                    // NSResizeMoveHelper never wake onto a cold 480 MHz core between display links.
                    const uint32_t migKHz = static_cast<uint32_t>(
                        (static_cast<uint64_t>(l.khz[l.count - 1]) * 58u) / 100u);
                    if (floorKHz < migKHz) floorKHz = migKHz;
                } else if (uiDeadlineBoost && d == 0 && (busy[0] >= 480u || effBusy >= 420u)) {
                    const uint32_t eUiKHz = static_cast<uint32_t>(
                        (static_cast<uint64_t>(l.khz[l.count - 1]) * 70u) / 100u);
                    if (floorKHz < eUiKHz) floorKHz = eUiKHz;
                } else if (!activeGaming && d > 0 && effBusy >= 320) {
                    // Light interactive 120 Hz framing floor (~55% -> ~1.73 GHz) keeps desktop
                    // scrolling smooth and cool without pinning high-voltage >2.2 GHz bands.
                    const uint32_t preUiKHz = static_cast<uint32_t>(
                        (static_cast<uint64_t>(l.khz[l.count - 1]) * 55u) / 100u);
                    if (floorKHz < preUiKHz) floorKHz = preUiKHz;
                } else if (activeGaming && !gpuSaturated && d > 0 && effBusy >= 500) {
                    const uint32_t midKHz = static_cast<uint32_t>(
                        (static_cast<uint64_t>(l.khz[l.count - 1]) * 45u) / 100u);
                    if (floorKHz < midKHz) floorKHz = midKHz;
                }
                while (want + 1 < l.count && l.khz[want] < floorKHz) {
                    ++want;
                }
            }
            if (activeGaming && l.count > 1) {
                // Keep multi-core A720 clusters (d1/d3) in the efficiency band during 60 FPS
                // capped titles, cap to the SM8650 low-voltage knee when the GPU is saturated
                // (>= 94% busy) so CPU die heat does not push the adjacent GPU into 95 C trip,
                // and lift the ceiling when heavy multi-threaded 3D engines (e.g. Cyberpunk 2077
                // outdoor scenes) are starving the GPU (gpuBusyPct < 92%).
                static constexpr uint32_t kGpuSatMaxKHz[kDomains] = {
                    1804800u, 1209600u, 1401600u, 1209600u
                };
                static constexpr uint32_t kGameMaxKHz[kDomains] = {
                    1804800u, 2553600u, 2745600u, 2553600u
                };
                static constexpr uint32_t kHeavyGameMaxKHz[kDomains] = {
                    2035200u, 2745600u, 3052800u, 2745600u
                };
                const uint32_t capKHz = gpuSaturated
                    ? kGpuSatMaxKHz[d]
                    : (cpuStarvingGpu ? kHeavyGameMaxKHz[d] : kGameMaxKHz[d]);
                unsigned gMax = 0;
                while (gMax + 1 < l.count && l.khz[gMax + 1] <= capKHz) ++gMax;
                if (gMax < effCapIdx) effCapIdx = gMax;
                if (want > gMax) want = gMax;
            }
            // Anti-LMh + GPU thermal-budget-sharing curve aligned with stock OPD2404:
            // During light active 3D gaming or GPU-saturated 3D (>=94% GPU busy), keep CPU in
            // SM8650's peak-efficiency V/F knee above 82-84 C so total SoC stays cool. During
            // heavy CPU-bound 3D gaming (heavyCpuGaming && !gpuSaturated), shift the knee up
            // to 87-89 C so outdoor CPU-bound scenes don't starve Adreno 750.
            // Pure CPU benchmarks (!activeGaming: 7-Zip, Geekbench CPU, llama CPU) keep full turbo <89 C.
            // v445: Widen cross-domain coupling from -4 C to -8 C so a localized X4 Prime hotspot
            // (d2=94 C) doesn't artificially push a cooler A720 cluster (d3=85 C) into the 90 C tier.
            const int32_t effTempMc = (domTempMc[d] > maxCpuTempMc - 8000) ? domTempMc[d] : (maxCpuTempMc - 8000);
            if (l.count > 1) {
                unsigned capPct = 100u;
                if (heavyCpuGaming && !gpuSaturated) {
                    if (d == 2) {
                        if (effTempMc >= 97000) capPct = 38u;
                        else if (effTempMc >= 94000) capPct = 58u;
                        else if (effTempMc >= 91000) capPct = 68u;
                        else if (effTempMc >= 87000) capPct = 78u;
                    } else if (effTempMc >= 89000) {
                        if (effTempMc >= 98000) capPct = 36u;
                        else if (effTempMc >= 95000) capPct = 54u;
                        else if (effTempMc >= 92000) capPct = 68u;
                        else capPct = 80u;
                    }
                } else if (activeGaming) {
                    if (d == 2) {
                        if (effTempMc >= 94000) capPct = 36u;
                        else if (effTempMc >= 90000) capPct = 44u;
                        else if (effTempMc >= 86000) capPct = 52u;
                        else if (effTempMc >= 82000) capPct = 62u;
                    } else if (effTempMc >= 84000) {
                        if (effTempMc >= 98000) { capPct = 32u; }
                        else if (effTempMc >= 94000) { capPct = (d == 0) ? 45u : 48u; }
                        else if (effTempMc >= 90000) { capPct = (d == 0) ? 54u : 56u; }
                        else if (effTempMc >= 87000) { capPct = (d == 0) ? 62u : 64u; }
                        else { capPct = (d == 0) ? 72u : 74u; }
                    }
                } else if (warmUiGpu) {
                    // v451/v452: Sustained warm GPU+UI compositing (e.g. macOS Weather / Liquid Glass,
                    // 25-58% GPU busy, !activeGaming): keep d3 right at SM8650's zero-LMh perf/watt
                    // knee (2.59-2.75 GHz @ 84-90 C) and keep adjacent d0/d1/d2 cool so d3 never
                    // boils into the 93 C hardware LMh cliff. Pure CPU workloads (gpuBusy < 25%)
                    // remain completely uncapped in the else branch.
                    const int32_t domT = (domTempMc[d] > 0) ? domTempMc[d] : effTempMc;
                    if (d == 3) {
                        if (domT >= 94000) capPct = 70u;
                        else if (domT >= 91000) capPct = 78u;
                        else if (domT >= 88000) capPct = 84u;
                        else if (domT >= 84000) capPct = 88u;
                    } else if (d == 2) {
                        if (domT >= 93000) capPct = 42u;
                        else if (domT >= 89000) capPct = 50u;
                        else if (domT >= 85000) capPct = 62u;
                    } else if (d == 1) {
                        if (domT >= 93000) capPct = 52u;
                        else if (domT >= 89000) capPct = 60u;
                        else if (domT >= 85000) capPct = 68u;
                    } else {
                        if (domT >= 90000) capPct = 54u;
                        else if (domT >= 86000) capPct = 62u;
                    }
                } else {
                    if (d == 2) {
                        if (effTempMc >= 99000) capPct = 35u;
                        else if (effTempMc >= 95000) capPct = 55u;
                        else if (effTempMc >= 92000) capPct = 66u;
                        else if (effTempMc >= 89000) capPct = 75u;
                        else if (effTempMc >= 86000) capPct = 82u;
                    } else if (effTempMc >= 89000) {
                        if (effTempMc >= 102000) capPct = 25u;
                        else if (effTempMc >= 99000) capPct = 50u;
                        else if (effTempMc >= 95000) capPct = 70u;
                        else if (effTempMc >= 92000) capPct = 82u;
                        else capPct = 92u;
                    }
                }
                if (capPct < 100u) {
                    const uint32_t capKHz = static_cast<uint32_t>(
                        (static_cast<uint64_t>(l.khz[l.count - 1]) * capPct) / 100u);
                    unsigned maxIdx = 0;
                    while (maxIdx + 1 < l.count && l.khz[maxIdx + 1] <= capKHz) ++maxIdx;
                    if (maxIdx < effCapIdx) effCapIdx = maxIdx;
                    if (want > maxIdx) want = maxIdx;
                }
            }
            uint32_t effCapKHz = l.khz[effCapIdx];
            // Only incorporate live hardware state droop when the domain is genuinely saturated
            // and LMh-throttled (< 88% of voted clock), never idle frequency dips.
            if (obsStateKHz > 0u && effBusy >= 500u && obsStateKHz * 100u < l.khz[cur[d]] * 88u &&
                obsStateKHz < effCapKHz) {
                effCapKHz = obsStateKHz;
            }
            domEffCapKHz[d] = effCapKHz;
            if (want > cur[d]) {
                cur[d] = want;
                down[d] = 0;
                setDomainLevel(d, want);
                ++changes[d];
            } else if (want < cur[d]) {
                if (++down[d] >= downHold) {
                    cur[d] = want;
                    down[d] = 0;
                    setDomainLevel(d, want);
                    ++changes[d];
                }
            } else {
                down[d] = 0;
            }
            khzNs[d] += static_cast<uint64_t>(l.khz[cur[d]]) / 1000 * ns;
            busyNs[d] += busy[d] * ns / 10;
        }
        fastPoll = framing || maxPBusy >= 500;
        // Sustained 1T/8T pure-CPU load (7-Zip -mmt1 / Geekbench / llama CPU), active 120 Hz
        // single-thread UI compositing, and heavy CPU-bound 3D gaming (maxPBusy >= 82%)
        // get full L3/DDR scaling from maxPBusy; idle and light 3D gaming use blendedPBusy.
        const uint64_t busPBusy = ((!activeGaming && (maxPBusy >= 820u ||
                                                      (uiDeadlineBoost && maxPBusy >= 450u) ||
                                                      (framing && maxPBusy >= 600u))) ||
                                   (heavyCpuGaming && maxPBusy >= 820u))
            ? maxPBusy : blendedPBusy;

        // Dynamic L3 scaling: full L3 under sustained heavy P-core load; otherwise scale smoothly.
        if (gL3.va && (rd32(gL3.va, kRegEnable) & 1)) {
            if (!l3Ready) {
                if (!gL3.usableRows) buildLevels(gL3, gL3Levels, false);
                if (gL3Levels.count) {
                    curL3 = gL3Levels.count - 1;
                    setL3Level(curL3);
                    l3Ready = true;
                }
            }
            if (l3Ready && gL3Levels.count) {
                unsigned wantL3 = gL3Levels.count - 1;
                if (busPBusy < 820) {
                    wantL3 = static_cast<unsigned>(busPBusy * (gL3Levels.count - 1) / 820);
                    if (activeGaming && wantL3 < (gL3Levels.count - 1) / 3) {
                        wantL3 = (gL3Levels.count - 1) / 3;
                    }
                }
                if (uiDeadlineBoost && maxPBusy >= 400u) {
                    const int32_t d3T = (domTempMc[3] > 0) ? domTempMc[3] : maxCpuTempMc;
                    const unsigned uiL3Pct = (d3T < 86000) ? 85u : 75u;
                    const unsigned uiL3 = ((gL3Levels.count - 1) * uiL3Pct) / 100u;
                    if (wantL3 < uiL3) wantL3 = uiL3;
                }
                if (warmUiGpu && gL3Levels.count > 8) {
                    // v451/v452: Keep L3 off the 2035 MHz max-voltage rail during warm GPU+UI compositing
                    // (~1.5W saved, keeping d3 below the 93 C LMh cliff).
                    const int32_t d3T = (domTempMc[3] > 0) ? domTempMc[3] : maxCpuTempMc;
                    const uint32_t uiL3CapKHz = (d3T >= 91000) ? 1555200u : ((d3T >= 86000) ? 1651200u : 1747200u);
                    unsigned maxUiL3 = 0;
                    while (maxUiL3 + 1 < gL3Levels.count && gL3Levels.khz[maxUiL3 + 1] <= uiL3CapKHz) {
                        ++maxUiL3;
                    }
                    if (wantL3 > maxUiL3) wantL3 = maxUiL3;
                }
                if (activeGaming && gL3Levels.count > 8) {
                    // During light 3D gaming, cap L3 at 1344 MHz (1152 MHz >= 82 C) for efficiency.
                    // During heavy CPU-bound 3D gaming (Cyberpunk 2077 outdoor scenes, 4-5 active
                    // P-cores), allow L3 up to 1747 MHz (<88 C) / 1555 MHz (<93 C) / 1344 MHz so
                    // cross-cluster cache coherence does not bottleneck draw-call submission.
                    // Pure CPU (!activeGaming) keeps full 2035 MHz.
                    unsigned maxGameL3 = 0;
                    const uint32_t l3CapKHz = gpuSaturated
                        ? 1152000u
                        : (heavyCpuGaming
                            ? (maxCpuTempMc >= 93000 ? 1344000u : (maxCpuTempMc >= 88000 ? 1555200u : 1747200u))
                            : (maxCpuTempMc >= 82000 ? 1152000u : 1344000u));
                    while (maxGameL3 + 1 < gL3Levels.count && gL3Levels.khz[maxGameL3 + 1] <= l3CapKHz) {
                        ++maxGameL3;
                    }
                    if (wantL3 > maxGameL3) wantL3 = maxGameL3;
                }
                if (wantL3 > curL3) {
                    curL3 = wantL3;
                    downL3 = 0;
                    setL3Level(curL3);
                } else if (wantL3 < curL3) {
                    if (++downL3 >= 6) {
                        curL3 = wantL3;
                        downL3 = 0;
                        setL3Level(curL3);
                    }
                } else {
                    downL3 = 0;
                }
            }
        }
        IOLockUnlock(gLock);

        // v449/v450: Thermal-latched dynamic P-core rotation (CLPC-style, zero thrashing).
        // Rotate off X4 Prime (d2 = cpu7) onto A720-high (d3 = cpu2..4) once d2 is hot (>=90 C)
        // or thermally/LMh capped below d3, and require genuine thermal cooldown (<=84 C for ~750 ms)
        // before rotating back to cpu7 so WindowServer never ping-pongs across clusters.
        if (opd2404_sched_set_pcore_rotation && ready[1] && ready[2] && ready[3] &&
            domEffCapKHz[2] > 0u && domEffCapKHz[3] > 0u) {
            constexpr uint64_t kMaskD1 = (1ULL << 5) | (1ULL << 6);
            constexpr uint64_t kMaskD2 = (1ULL << 7);
            constexpr uint64_t kMaskD3 = (1ULL << 2) | (1ULL << 3) | (1ULL << 4);
            const uint64_t d2Score = static_cast<uint64_t>(domEffCapKHz[2]) * 118u / 100u;
            const uint64_t d3Score = static_cast<uint64_t>(domEffCapKHz[3]);
            const bool d2WantAvoid = (domTempMc[2] >= 90000 && domTempMc[3] < domTempMc[2] - 1500) ||
                                     (d2Score + 150000u < d3Score);
            const bool d2CanRecover = (domTempMc[2] <= 84000) && (d2Score >= d3Score);
            if (!d2Avoided) {
                if (d2WantAvoid) {
                    if (++d2EnterTicks >= 4u) {
                        d2Avoided = true;
                        d2EnterTicks = 0u;
                        d2ExitTicks = 0u;
                    }
                } else {
                    d2EnterTicks = 0u;
                }
            } else {
                if (d2CanRecover) {
                    if (++d2ExitTicks >= 48u) {
                        d2Avoided = false;
                        d2EnterTicks = 0u;
                        d2ExitTicks = 0u;
                    }
                } else {
                    d2ExitTicks = 0u;
                }
            }
            const bool d1WantAvoid = (domTempMc[1] >= 91000 && domTempMc[3] < domTempMc[1] - 1500) ||
                                     (domEffCapKHz[1] > 0u &&
                                      static_cast<uint64_t>(domEffCapKHz[1]) * 115u < d3Score * 100u);
            const bool d1CanRecover = (domTempMc[1] <= 85000) &&
                                      (domEffCapKHz[1] == 0u ||
                                       static_cast<uint64_t>(domEffCapKHz[1]) * 110u >= d3Score * 100u);
            if (!d1Avoided) {
                if (d1WantAvoid) {
                    if (++d1EnterTicks >= 4u) {
                        d1Avoided = true;
                        d1EnterTicks = 0u;
                        d1ExitTicks = 0u;
                    }
                } else {
                    d1EnterTicks = 0u;
                }
            } else {
                if (d1CanRecover) {
                    if (++d1ExitTicks >= 48u) {
                        d1Avoided = false;
                        d1EnterTicks = 0u;
                        d1ExitTicks = 0u;
                    }
                } else {
                    d1ExitTicks = 0u;
                }
            }
            const uint64_t wantPref = d2Avoided ? kMaskD3 : kMaskD2;
            uint64_t wantMig = 0ULL;
            if (d2Avoided) wantMig |= kMaskD2;
            if (d1Avoided) wantMig |= kMaskD1;
            if (!rotInit || wantPref != curRotPref || wantMig != curRotMig) {
                rotInit = true;
                curRotPref = wantPref;
                curRotMig = wantMig;
                opd2404_sched_set_pcore_rotation(curRotPref, curRotMig);
                __atomic_store_n(&gRotPrefMask, curRotPref, __ATOMIC_RELAXED);
                __atomic_store_n(&gRotMigMask, curRotMig, __ATOMIC_RELAXED);
                __atomic_fetch_add(&gRotChanges, 1u, __ATOMIC_RELAXED);
            }
        }

        // CPU-side LLCC (SH0) + LPDDR5X (MC0) + ACV RPMh BCM dynamic voting.
        // Without this, pure CPU workloads starve at the GPU DCVS idle floor (231 MHz / 2.1 GB/s).
        if (gDdrEnable) {
            if (!ddrInitTried) {
                ddrInitTried = true;
                initCpuDdrVoter();
            }
            if (gDdr.ready) {
                unsigned wantDdr = 0u;
                if (activeGaming) {
                    // GPU DCVS independently votes DDR bandwidth for GPU traffic via RPMh BCM;
                    // CPU DDR vote covers CPU cache-miss bandwidth (lvl 2..4 normally, up to lvl 6
                    // when heavy multi-threaded 3D gaming is CPU-bound below 92 C).
                    if (gpuSaturated) {
                        wantDdr = 2u;
                    } else if (heavyCpuGaming && busPBusy >= 700u && maxCpuTempMc < 92000) {
                        wantDdr = 6u;
                    } else if (busPBusy >= 700u || (heavyCpuGaming && busPBusy >= 550u)) {
                        wantDdr = 4u;
                    } else if (busPBusy >= 480u) {
                        wantDdr = 3u;
                    } else {
                        wantDdr = 2u;
                    }
                } else if (busPBusy >= 820u) {
                    wantDdr = kDdrLevels - 1u;  // 16.5 GB/s/ch + ACV perfmode (7-Zip / Geekbench / llama CPU)
                } else if (busPBusy >= 220u) {
                    wantDdr = 2u + static_cast<unsigned>((busPBusy - 220u) * (kDdrLevels - 3u) / 600u);
                    if (wantDdr >= kDdrLevels) wantDdr = kDdrLevels - 1u;
                } else if (busPBusy >= 90u || ewmaBusy[0] >= 550u) {
                    wantDdr = 2u;  // 3.0 GB/s/ch light active floor
                }
                if (uiDeadlineBoost && maxPBusy >= 400u && maxCpuTempMc < 86000 && wantDdr < 5u) {
                    wantDdr = 5u;  // mid-band LPDDR5X during heavy 120 Hz UI bursts without pegging max power
                }
                if (warmUiGpu) {
                    // v451/v452: Avoid pinning DDR lvl 8-9 + ACV perfmode during warm GPU+UI compositing
                    // (~1.5-2W CX/MX heat saved while GPU DCVS independently votes 8.8-10 GB/s).
                    const int32_t d3T = (domTempMc[3] > 0) ? domTempMc[3] : maxCpuTempMc;
                    const unsigned uiMaxDdr = (d3T >= 89000) ? 4u : ((d3T >= 84000) ? 5u : 7u);
                    if (wantDdr > uiMaxDdr) wantDdr = uiMaxDdr;
                }
                if (maxCpuTempMc >= 99000 && wantDdr > 4u) wantDdr = 4u;
                else if (maxCpuTempMc >= 95000 && wantDdr > 6u) wantDdr = 6u;

                if (wantDdr > gDdr.curLevel) {
                    downDdr = 0u;
                    sendCpuDdrVote(wantDdr);
                } else if (wantDdr < gDdr.curLevel) {
                    if (++downDdr >= (fastPoll ? 16u : 8u)) {
                        downDdr = 0u;
                        sendCpuDdrVote(wantDdr);
                    }
                } else {
                    downDdr = 0u;
                }
            }
        }

        if (winNs >= 10000000000ull) {
            for (unsigned d = 0; d < kDomains; ++d) {
                gGovChanges[d] = changes[d];
                gGovMeanMHz[d] = static_cast<uint32_t>(khzNs[d] / winNs);
                gGovMeanBusy[d] = static_cast<uint32_t>(busyNs[d] / winNs);
                changes[d] = 0;
                khzNs[d] = 0;
                busyNs[d] = 0;
            }
            winNs = 0;
        }
    }
}
}  // namespace

extern "C" void opd2404_cpufreq_start(void) {
    unsigned expected = 0;
    if (!__atomic_compare_exchange_n(&gStarted, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return;

    unsigned mode = 4, capMHz = 0, minMHz = 0, frameMs = 300, framePct = 35, ddrEn = 1;
    PE_parse_boot_argn("opd2404-cpufreq", &mode, sizeof(mode));
    PE_parse_boot_argn("opd2404-cpufreq-cap", &capMHz, sizeof(capMHz));
    PE_parse_boot_argn("opd2404-cpufreq-min", &minMHz, sizeof(minMHz));
    PE_parse_boot_argn("opd2404-cpufreq-frame-ms", &frameMs, sizeof(frameMs));
    PE_parse_boot_argn("opd2404-cpufreq-frame-pct", &framePct, sizeof(framePct));
    PE_parse_boot_argn("opd2404-cpufreq-ddr", &ddrEn, sizeof(ddrEn));

    gMode = mode;
    gDdrEnable = ddrEn ? 1u : 0u;
    gCapKHz = capMHz * 1000u;
    gFloorKHz = minMHz * 1000u;
    gFrameMs = frameMs;
    gFramePct = framePct > 100 ? 100 : framePct;
    if (!gMode) return;

    gLock = IOLockAlloc();
    if (!gLock) return;
    gStage = 1;
    for (unsigned d = 0; d < kDomains; ++d) mapWindow(gDomain[d], kDomainBase[d]);
    mapWindow(gL3, kL3Base);

    IOLockLock(gLock);
    initEnabledWindows(gMode == 3);
    gStage = 2;
    IOLockUnlock(gLock);

    if (gMode >= 4 && opd2404_cpu_idle_mach) {
        thread_t thread = THREAD_NULL;
        if (kernel_thread_start(governorThread, nullptr, &thread) == KERN_SUCCESS) {
            thread_deallocate(thread);
            gStage = 3;
        }
    }
}

extern "C" unsigned opd2404_cpufreq_report(char *out, size_t room) {
    if (!gLock || !room) return 0;
    IOLockLock(gLock);
    size_t used = 0;
    int n = snprintf(out, room, "OPD2404 cpufreq: mode=%u stage=%u frame_win=%u rot=pref:%#llx,mig:%#llx(chg=%u)\n",
                     gMode, gStage, gFrameWindows,
                     static_cast<unsigned long long>(__atomic_load_n(&gRotPrefMask, __ATOMIC_RELAXED)),
                     static_cast<unsigned long long>(__atomic_load_n(&gRotMigMask, __ATOMIC_RELAXED)),
                     __atomic_load_n(&gRotChanges, __ATOMIC_RELAXED));
    if (n > 0 && static_cast<size_t>(n) < room) used += static_cast<size_t>(n);
    for (unsigned d = 0; d < kDomains && used + 1 < room; ++d) {
        const Window &w = gDomain[d];
        if (!w.va) {
            n = snprintf(out + used, room - used, "  d%u: nomap\n", d);
        } else {
            const uint32_t en = rd32(w.va, kRegEnable) & 1;
            const uint32_t stateMHz = (rd32(w.va, kRegDomainState) & 0xff) * kXoKHz / 1000;
            const uint32_t perf = rd32(w.va, kRegPerfState);
            n = snprintf(out + used, room - used,
                         "  d%u(cpus=%u): en=%u state=%uMHz vote=%d@%uMHz pre=%uMHz lut=%u/%u(%u..%uMHz) perf=%u dcvs=%#x busy=%upm avg=%uMHz/%u%% chg=%u thr=%u/%u(min=%u)\n",
                         d, kDomainCpus[d], en, stateMHz, w.voted, w.votedKHz / 1000, w.preKHz / 1000,
                         w.usableRows, w.rawRows, w.minKHz / 1000, w.maxKHz / 1000, perf, w.dcvsCtrl,
                         gCurBusyPm[d], gGovMeanMHz[d], gGovMeanBusy[d], gGovChanges[d],
                         gThrottleHits[d], gThrottleBusy[d], gThrottleMinMHz[d]);
        }
        if (n > 0 && static_cast<size_t>(n) < room - used) used += static_cast<size_t>(n);
    }
    if (used + 1 < room) {
        if (!gL3.va) {
            n = snprintf(out + used, room - used, "  L3: nomap\n");
        } else {
            const uint32_t en = rd32(gL3.va, kRegEnable) & 1;
            n = snprintf(out + used, room - used, "  L3: en=%u vote=%d@%uMHz lut=%u/%u(%u..%uMHz)\n",
                         en, gL3.voted, gL3.votedKHz / 1000, gL3.usableRows, gL3.rawRows,
                         gL3.minKHz / 1000, gL3.maxKHz / 1000);
        }
        if (n > 0 && static_cast<size_t>(n) < room - used) used += static_cast<size_t>(n);
    }
    if (used + 1 < room) {
        n = snprintf(out + used, room - used,
                     "  DDR/LLCC: en=%u ready=%u cnt=%u lvl=%u/%u kbps=%u votes=%u fail=%u sh0=%#x mc0=%#x acv=%#x\n",
                     gDdrEnable, gDdr.ready ? 1u : 0u, gDdr.count, gDdr.curLevel, kDdrLevels - 1u,
                     gDdr.curLevel < kDdrLevels ? kCpuDdrKbps[gDdr.curLevel] : 0u,
                     gDdr.votesOk, gDdr.votesFail, gDdr.sh0.addr, gDdr.mc0.addr, gDdr.acv.addr);
        if (n > 0 && static_cast<size_t>(n) < room - used) used += static_cast<size_t>(n);
    }
    IOLockUnlock(gLock);
    return static_cast<unsigned>(used);
}
