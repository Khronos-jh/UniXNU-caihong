// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2404 CPS8601 Magnetic Stylus Wireless Charger Driver (QUPv3 I2C Hub SE3 @ 0x0098c000, addr 0x41).
// Supply: PMIC GLINK hboost (MSG_OWNER_HBOOST=32785, OEM_OPCODE_SET_HBOOST_VOLT=0x10007, 5800 mV -> 0x4c).
// Control GPIOs (stock FDT): int=gpio12, sleep=gpio15, scan=gpio85, off_state=gpio111, sw_en=gpio10.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLocks.h>
#include <libkern/c++/OSSharedPtr.h>
#include <libkern/libkern.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include "GeniI2c.h"
#include "PadQupSerialVote.h"

extern "C" bool opd2404_pmic_glink_is_up(void) __attribute__((weak_import));
extern "C" int opd2404_pmic_glink_set_hboost(uint8_t reg_vout) __attribute__((weak_import));

namespace {

constexpr uint64_t kGccBase = 0x00100000ULL;
constexpr uint64_t kTlmmBase = 0x0f100000ULL;
constexpr uint64_t kSeBase = 0x0098c000ULL; // qupv3_hub_i2c3 (SE3)
constexpr uint64_t kSeSize = 0x4000ULL;
constexpr uint8_t kCpsAddr = 0x41u;

// GCC_QUPV3_I2C_S_AHB (BIT 7), CORE (BIT 8), S3 (BIT 13, halt 0x17058, RCG 0x1705c)
constexpr uint32_t kGccVoteOff = 0x52008u;
constexpr uint32_t kGccVoteBits = (1u << 7) | (1u << 8) | (1u << 13);
constexpr uint32_t kGccRcgOff = 0x1705cu;
constexpr uint32_t kGccHalts[3] = { 0x23000u, 0x23004u, 0x17058u };

// GENI I2C Hub 400 kHz timing (verified on OPD2404 PadAudio.cpp / PadSc8547.cpp)
constexpr uint32_t kHubClkCfg = (2u << 4) | 1u;                      // 0x21
constexpr uint32_t kHubSclCounters = (7u << 20) | (10u << 10) | 24u; // 0x00702818

// Stock FDT GPIOs
constexpr unsigned kGpioSwEn = 10u;
constexpr unsigned kGpioInt = 12u;
constexpr unsigned kGpioSleep = 15u;
constexpr unsigned kGpioScan = 85u;
constexpr unsigned kGpioOffState = 111u;

// Stock FDT hboost default 5800 mV -> (5800 - 2000) / 50 = 76 (0x4c)
constexpr uint8_t kHboost5800mV = 76u;

// CPS8601 16-bit register map (from stock oplus_cps8601.c)
constexpr uint16_t kRegChipId   = 0x0000u; // 2B LE (0x8601)
constexpr uint16_t kRegFwVer    = 0x0002u; // 2B LE (e.g. 0x0118)
constexpr uint16_t kRegSysMode  = 0x0004u; // 1B
constexpr uint16_t kRegIntEn    = 0x0005u; // 2B LE
constexpr uint16_t kRegIntFlag  = 0x0007u; // 2B LE
constexpr uint16_t kRegIntClr   = 0x0009u; // 2B LE
constexpr uint16_t kRegOcpTh    = 0x0028u; // 2B LE (500 mA)
constexpr uint16_t kRegOvpTh    = 0x002Au; // 2B LE (12000 mV)
constexpr uint16_t kRegUvpTh    = 0x002Cu; // 2B LE (4000 mV)
constexpr uint16_t kRegFod0Th   = 0x002Fu; // 2B LE (400)
constexpr uint16_t kRegAdcVin   = 0x0034u; // 2B LE (mV)
constexpr uint16_t kRegAdcVrect = 0x0036u; // 2B LE (mV)
constexpr uint16_t kRegAdcIin   = 0x0038u; // 2B LE (mA)
constexpr uint16_t kRegDieTemp  = 0x003Au; // 1B (C)
constexpr uint16_t kRegEptRsn   = 0x003Eu; // 2B LE
constexpr uint16_t kRegPppHdr   = 0x0040u; // 1B
constexpr uint16_t kRegPppCmd   = 0x0041u; // 1B
constexpr uint16_t kRegPppData0 = 0x0042u; // 1B

constexpr uint16_t kTxIntSsp       = (1u << 2);
constexpr uint16_t kTxIntAskPkt    = (1u << 5);
constexpr uint16_t kTxIntRxAttach  = (1u << 9);
constexpr uint16_t kTxIntRxRemoved = (1u << 10);

struct Region {
    OSSharedPtr<IOMemoryMap> keep;
    uintptr_t va = 0;
};

struct PencilState {
    IOLock *lock = nullptr;
    Region gcc17, gcc23, gccVote;
    Region i2cPins[2];
    Region ctrlPins[5]; // [0]=sw_en(10), [1]=int(12), [2]=sleep(15), [3]=scan(85), [4]=off_state(111)
    Region se;
    GeniI2c bus{};
    int stage = 0;
    int hboostRc = -99;
    bool present = false;
    bool penAttached = false;
    uint16_t chipId = 0;
    uint16_t fwVer = 0;
    uint8_t sysMode = 0;
    uint16_t intFlag = 0;
    uint16_t vinMv = 0;
    uint16_t vrectMv = 0;
    uint16_t iinMa = 0;
    uint8_t dieTempC = 0;
    uint16_t eptRsn = 0;
    int8_t penSoc = -1;
    uint32_t polls = 0;
    uint32_t i2cFail = 0;
    uint32_t intLine = 1;
};

PencilState gPen;
uint32_t gPenStarted = 0;

bool mapRegion(uint64_t phys, uint64_t length, Region &region) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, length);
    if (!memory) return false;
    region.keep = OSSharedPtr<IOMemoryMap>(memory->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    memory->release();
    region.va = region.keep ? static_cast<uintptr_t>(region.keep->getVirtualAddress()) : 0;
    return region.va != 0;
}

inline uint32_t rd32(uintptr_t base, uint32_t reg) { return *reinterpret_cast<volatile uint32_t *>(base + reg); }
inline void wr32(uintptr_t base, uint32_t reg, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(base + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t ioRd(void *ctx, uint32_t reg) { return rd32(reinterpret_cast<uintptr_t>(ctx), reg); }
void ioWr(void *ctx, uint32_t reg, uint32_t value) {
    if (reg == GENI_SE_IRQ_EN) value &= ~GENI_SE_M_IRQ_EN;
    wr32(reinterpret_cast<uintptr_t>(ctx), reg, value);
}

int geniPoll(GeniI2c &g) {
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        for (unsigned i = 0; i < 4000; ++i) {
            const int r = geni_i2c_poll(&g);
            if (r == GeniDone) return 0;
            if (r == GeniFailed) { ++gPen.i2cFail; return -1; }
            IODelay(10);
        }
        if (geni_i2c_timeout(&g) == GeniDone) return 0;
    }
    ++gPen.i2cFail;
    return -2;
}

bool cpsReadByte(uint16_t reg, uint8_t &out) {
    const uint8_t addr[2] = { static_cast<uint8_t>((reg >> 8) & 0xffu), static_cast<uint8_t>(reg & 0xffu) };
    if (geni_i2c_start_read_bytes(&gPen.bus, addr, 2u, 1u) != 0) { ++gPen.i2cFail; return false; }
    if (geniPoll(gPen.bus) != 0) return false;
    out = static_cast<uint8_t>(gPen.bus.rx & 0xffu);
    return true;
}

bool cpsReadLe16(uint16_t reg, uint16_t &out) {
    uint8_t lo = 0, hi = 0;
    if (!cpsReadByte(reg, lo) || !cpsReadByte(static_cast<uint16_t>(reg + 1u), hi)) return false;
    out = static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8);
    return true;
}

bool cpsWriteByte(uint16_t reg, uint8_t val) {
    const uint8_t buf[3] = {
        static_cast<uint8_t>((reg >> 8) & 0xffu),
        static_cast<uint8_t>(reg & 0xffu),
        val,
    };
    if (geni_i2c_start_write_bytes(&gPen.bus, buf, 3u) != 0) { ++gPen.i2cFail; return false; }
    return geniPoll(gPen.bus) == 0;
}

bool cpsWriteLe16(uint16_t reg, uint16_t val) {
    return cpsWriteByte(reg, static_cast<uint8_t>(val & 0xffu)) &&
           cpsWriteByte(static_cast<uint16_t>(reg + 1u), static_cast<uint8_t>((val >> 8) & 0xffu));
}

void setGpioOut(unsigned idx, bool high) {
    if (idx >= 5 || !gPen.ctrlPins[idx].va) return;
    wr32(gPen.ctrlPins[idx].va, 4u, high ? 2u : 0u);
    wr32(gPen.ctrlPins[idx].va, 0u, (1u << 9)); // OE=1, func=0 (GPIO), 2mA, no pull
}

uint32_t getGpioIn(unsigned idx) {
    if (idx >= 5 || !gPen.ctrlPins[idx].va) return 1u;
    return rd32(gPen.ctrlPins[idx].va, 4u) & 1u;
}

bool setupPinsAndClocks() {
    const unsigned i2cGpios[2] = { 70u, 71u }; // qupv3_hub_i2c3 SDA/SCL
    for (unsigned i = 0; i < 2; ++i) {
        if (!mapRegion(kTlmmBase + static_cast<uint64_t>(i2cGpios[i]) * 0x1000ULL, 0x1000, gPen.i2cPins[i]))
            return false;
        wr32(gPen.i2cPins[i].va, 0u, (1u << 2) | 3u); // mux 1, 2mA, pull-up
    }

    const unsigned ctrlGpios[5] = { kGpioSwEn, kGpioInt, kGpioSleep, kGpioScan, kGpioOffState };
    for (unsigned i = 0; i < 5; ++i) {
        if (!mapRegion(kTlmmBase + static_cast<uint64_t>(ctrlGpios[i]) * 0x1000ULL, 0x1000, gPen.ctrlPins[i]))
            return false;
    }
    // Configure INT (gpio12) as input pull-up; sleep(15)=0 initially, scan(85)=0, off_state(111)=0 (charge allow).
    wr32(gPen.ctrlPins[1].va, 0u, 3u);
    setGpioOut(2, false);
    setGpioOut(3, false);
    setGpioOut(4, false);

    if (!mapRegion(kGccBase + 0x17000ULL, 0x1000, gPen.gcc17) ||
        !mapRegion(kGccBase + 0x23000ULL, 0x1000, gPen.gcc23) ||
        !mapRegion(kGccBase + 0x52000ULL, 0x1000, gPen.gccVote))
        return false;

    const uint32_t rcgOff = kGccRcgOff & 0xfffu;
    wr32(gPen.gcc17.va, rcgOff + 4u, 0u); // 19.2 MHz BI_TCXO
    wr32(gPen.gcc17.va, rcgOff, rd32(gPen.gcc17.va, rcgOff) | 1u);
    for (unsigned i = 0; i < 1000 && (rd32(gPen.gcc17.va, rcgOff) & 1u); ++i) IODelay(5);

    auto *voteReg = reinterpret_cast<volatile uint32_t *>(gPen.gccVote.va + (kGccVoteOff & 0xfffu));
    if (padUpdateQupSerialVotes(voteReg, kGccVoteBits, kGccVoteBits) == UINT32_MAX) return false;

    bool ok = false;
    for (unsigned i = 0; i < 2000 && !ok; ++i) {
        ok = true;
        for (uint32_t reg : kGccHalts) {
            const uintptr_t page = ((reg >> 12) == 0x23u) ? gPen.gcc23.va : gPen.gcc17.va;
            const uint32_t v = rd32(page, reg & 0xfffu);
            if ((v & (1u << 31)) && !(v & 2u)) ok = false;
        }
        if (!ok) IODelay(10);
    }
    if (!ok) return false;

    if (!mapRegion(kSeBase, kSeSize, gPen.se)) return false;
    wr32(gPen.se.va, GENI_CLK_CFG, kHubClkCfg);
    wr32(gPen.se.va, GENI_SCL_COUNTERS, kHubSclCounters);
    const GeniIo io = { ioRd, ioWr, reinterpret_cast<void *>(gPen.se.va) };
    uint32_t cfg = 0;
    return geni_i2c_prepare(&gPen.bus, &io, kCpsAddr, &cfg) == 0;
}

bool pollTelemetryLocked() {
    uint8_t mode = 0, temp = 0;
    uint16_t irq = 0, vin = 0, vrect = 0, iin = 0, ept = 0;
    if (!cpsReadByte(kRegSysMode, mode)) {
        gPen.intLine = getGpioIn(1);
        ++gPen.polls;
        return false;
    }
    gPen.sysMode = mode;
    if (cpsReadLe16(kRegIntFlag, irq)) {
        gPen.intFlag = irq;
        if (irq & (kTxIntRxAttach | kTxIntSsp)) gPen.penAttached = true;
        if (irq & kTxIntRxRemoved) { gPen.penAttached = false; gPen.penSoc = -1; }
        if (irq & kTxIntAskPkt) {
            uint8_t hdr = 0, cmd = 0, d0 = 0;
            if (cpsReadByte(kRegPppHdr, hdr) && cpsReadByte(kRegPppCmd, cmd) && cpsReadByte(kRegPppData0, d0)) {
                if (hdr == 0x28u && cmd == 0x17u && d0 <= 100u) gPen.penSoc = static_cast<int8_t>(d0);
            }
        }
        if (irq) (void)cpsWriteLe16(kRegIntClr, irq);
    }
    if (cpsReadLe16(kRegAdcVin, vin)) gPen.vinMv = vin;
    if (cpsReadLe16(kRegAdcVrect, vrect)) gPen.vrectMv = vrect;
    if (cpsReadLe16(kRegAdcIin, iin)) gPen.iinMa = iin;
    if (cpsReadByte(kRegDieTemp, temp)) gPen.dieTempC = temp;
    if (cpsReadLe16(kRegEptRsn, ept)) gPen.eptRsn = ept;
    gPen.intLine = getGpioIn(1);
    ++gPen.polls;
    return true;
}

void pencilWorker(void *, wait_result_t) {
    IOSleep(3500);
    IOLockLock(gPen.lock);
    gPen.stage = 1;
    if (!setupPinsAndClocks()) {
        gPen.stage = -1;
        IOLockUnlock(gPen.lock);
        thread_terminate(current_thread());
        return;
    }
    gPen.stage = 2;
    IOLockUnlock(gPen.lock);

    // Wait for PMIC GLINK and request 5800 mV hboost supply (matches oplus_cps8601.c)
    for (unsigned i = 0; i < 60; ++i) {
        if (opd2404_pmic_glink_is_up && opd2404_pmic_glink_is_up()) break;
        IOSleep(250);
    }
    int hrc = -78;
    if (opd2404_pmic_glink_set_hboost) {
        for (unsigned attempt = 0; attempt < 5; ++attempt) {
            hrc = opd2404_pmic_glink_set_hboost(kHboost5800mV);
            if (hrc == 0) break;
            IOSleep(400);
        }
    }
    IOLockLock(gPen.lock);
    gPen.hboostRc = hrc;
    gPen.stage = 3;
    // Enable load switch (wls_sw_en gpio10 HIGH) and wake CPS8601 MCU (wls_sleep gpio15 HIGH, per cps_update_fw).
    setGpioOut(0, true);
    setGpioOut(2, true);
    IOLockUnlock(gPen.lock);
    IOSleep(150);

    bool probed = false;
    for (unsigned attempt = 0; attempt < 8 && !probed; ++attempt) {
        IOLockLock(gPen.lock);
        uint16_t id = 0, fw = 0;
        if (cpsReadLe16(kRegChipId, id) && id == 0x8601u) {
            gPen.chipId = id;
            if (cpsReadLe16(kRegFwVer, fw)) gPen.fwVer = fw;
            gPen.present = true;
            // Apply stock OPD2404 FDT safety thresholds
            (void)cpsWriteLe16(kRegOcpTh, 500u);
            (void)cpsWriteLe16(kRegOvpTh, 12000u);
            (void)cpsWriteLe16(kRegUvpTh, 4000u);
            (void)cpsWriteLe16(kRegFod0Th, 400u);
            (void)cpsWriteLe16(kRegIntEn, 0x07ffu);
            (void)pollTelemetryLocked();
            gPen.stage = 4;
            probed = true;
            // Keep wls_sleep (gpio15) HIGH while awake so CPS8601 remains responsive on I2C
            // and detects magnetic pen attach via INT (gpio12) without NACK storms.
        }
        IOLockUnlock(gPen.lock);
        if (!probed) IOSleep(150);
    }
    if (!probed) {
        IOLockLock(gPen.lock);
        setGpioOut(2, false);
        gPen.stage = -4;
        IOLockUnlock(gPen.lock);
        thread_terminate(current_thread());
        return;
    }

    unsigned idleTicks = 0;
    for (;;) {
        IOSleep(1000);
        IOLockLock(gPen.lock);
        gPen.intLine = getGpioIn(1);
        const bool needPoll = gPen.penAttached || (gPen.intLine == 0u) || (++idleTicks >= 60u);
        if (needPoll) {
            idleTicks = 0;
            (void)pollTelemetryLocked();
        }
        IOLockUnlock(gPen.lock);
    }
}

} // namespace

extern "C" void opd2404_pencil_start(void) {
    unsigned enable = 1u;
    PE_parse_boot_argn("opd2404-pencil", &enable, sizeof(enable));
    if (!enable) return;
    uint32_t expected = 0;
    if (!__atomic_compare_exchange_n(&gPenStarted, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return;
    gPen.lock = IOLockAlloc();
    if (!gPen.lock) return;
    thread_t thr = nullptr;
    if (kernel_thread_start(pencilWorker, nullptr, &thr) == KERN_SUCCESS && thr)
        thread_deallocate(thr);
}

extern "C" size_t opd2404_pencil_report(char *dst, size_t cap) {
    if (!dst || !cap) return 0;
    if (!gPen.lock) {
        const int n = snprintf(dst, cap, "OPD2404 pencil: uninitialized\n");
        return n > 0 ? (static_cast<size_t>(n) < cap ? static_cast<size_t>(n) : cap - 1) : 0;
    }
    IOLockLock(gPen.lock);
    const int n = snprintf(dst, cap,
        "OPD2404 pencil-cps8601: stage=%d present=%u hboost_rc=%d id=0x%04x fw=0x%04x mode=%u "
        "pen=%u soc=%d vin=%umV vrect=%umV iin=%umA temp=%uC irq=0x%04x ept=0x%04x int_gpio=%u polls=%u i2c_fail=%u err=%u/0x%x\n",
        gPen.stage, gPen.present ? 1u : 0u, gPen.hboostRc, gPen.chipId, gPen.fwVer, gPen.sysMode,
        gPen.penAttached ? 1u : 0u, static_cast<int>(gPen.penSoc),
        gPen.vinMv, gPen.vrectMv, gPen.iinMa, gPen.dieTempC, gPen.intFlag, gPen.eptRsn,
        gPen.intLine, gPen.polls, gPen.i2cFail, gPen.bus.error, gPen.bus.error_status);
    IOLockUnlock(gPen.lock);
    return n > 0 ? (static_cast<size_t>(n) < cap ? static_cast<size_t>(n) : cap - 1) : 0;
}
