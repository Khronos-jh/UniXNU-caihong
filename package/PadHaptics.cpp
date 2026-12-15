// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2404 (SM8650 / PM8550B) High-Voltage Linear Resonant Actuator Haptics driver.
// Stock FDT node: qcom,hv-haptics@f000 on PM8550B (SPMI SID 7):
//   HAP_CFG   = 0x7f0 (base 0xf000): type=0x1c, subtype=0x02
//   HAP_VWRKR = 0x7f1 (base 0xf100)
//   HAP_PTN   = 0x7f2 (base 0xf200): type=0x1c, subtype=0x03
//   qcom,vmax-mv = 3600 (driver caps at safe 3000 mV), qcom,lra-period-us = 6667 (150 Hz).
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOLocks.h>
#include <stdint.h>
#include <string.h>

namespace {

constexpr uint64_t kSpmiCoreBase = 0x0c400000ULL;
constexpr uint64_t kSpmiCnfgBase = 0x0c42d000ULL;
constexpr uint64_t kSpmiObsBase  = 0x0c440000ULL;
constexpr uint64_t kSpmiChnBase  = 0x0c500000ULL;

constexpr uint32_t kPpidHapCfg = 0x7f0u; // PM8550B SID 7, 0xf000
constexpr uint32_t kPpidHapPtn = 0x7f2u; // PM8550B SID 7, 0xf200

// HAP_CFG registers (PM8550B HV_HAPTICS_CFG: type=0x15, subtype=0x0a)
constexpr uint8_t kRegPerphType   = 0x04u;
constexpr uint8_t kRegPerphSub    = 0x05u;
constexpr uint8_t kRegFaultStatus = 0x0cu;
constexpr uint8_t kRegIntRtSts    = 0x10u;
constexpr uint8_t kRegEnCtl       = 0x46u;
constexpr uint8_t kRegVmax        = 0x48u;
constexpr uint8_t kRegSpmiPlay    = 0x4cu;
constexpr uint8_t kRegDirectPlay  = 0x4du;
constexpr uint8_t kRegTlraOlHigh  = 0x5cu;
constexpr uint8_t kRegTlraOlLow   = 0x5du;

constexpr uint16_t kTlraOlTicks = 1333u; // 6667 us / 5 us = 0x0535 (150 Hz LRA)
constexpr uint32_t kSafeMaxVmaxMv = 3000u;

struct Window {
    IOMemoryMap *map = nullptr;
    volatile uint32_t *va = nullptr;
};

static bool mapWindow(Window &w, uint64_t pa, uint64_t size)
{
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, size);
    if (!mem) return false;
    w.map = mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    mem->release();
    if (!w.map) return false;
    w.va = reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress());
    return w.va != nullptr;
}

static void unmapWindow(Window &w)
{
    if (w.map) {
        w.map->release();
        w.map = nullptr;
    }
    w.va = nullptr;
}

static inline uint32_t spmiCmd(uint8_t op, uint8_t reg)
{
    return (uint32_t(op) << 27) | (uint32_t(reg) << 4);
}

static bool spmiWait(volatile uint32_t *ch)
{
    for (unsigned i = 0; i < 120u; ++i) {
        const uint32_t st = ch[2];
        if (st) return st == 1u;
        IODelay(10);
    }
    return false;
}

struct HapSpmi {
    Window core, cnfg, obs, chn;
    int cfgApid = -1;
    int ptnApid = -1;
    int cfgOwner = -1;
    int ptnOwner = -1;
};

static bool hapSpmiOpen(HapSpmi &s)
{
    if (!mapWindow(s.core, kSpmiCoreBase, 0x3000u) || !mapWindow(s.cnfg, kSpmiCnfgBase, 0x2000u)) {
        unmapWindow(s.core);
        unmapWindow(s.cnfg);
        return false;
    }
    const uint32_t count = s.core.va[0x4u / 4u] & 0x7ffu;
    for (uint32_t i = 0; i < count && i < 1024u; ++i) {
        const uint32_t ppid = (s.core.va[(0x2000u + 4u * i) / 4u] >> 8) & 0xfffu;
        const int owner = int(s.cnfg.va[i] & 7u);
        if (ppid == kPpidHapCfg && (s.cfgApid < 0 || owner == 0)) {
            s.cfgApid = int(i);
            s.cfgOwner = owner;
        } else if (ppid == kPpidHapPtn && (s.ptnApid < 0 || owner == 0)) {
            s.ptnApid = int(i);
            s.ptnOwner = owner;
        }
    }
    int maxApid = s.cfgApid > s.ptnApid ? s.cfgApid : s.ptnApid;
    if (s.cfgApid < 0 || maxApid < 0 ||
        !mapWindow(s.obs, kSpmiObsBase, 0x20u * uint32_t(maxApid + 1)) ||
        !mapWindow(s.chn, kSpmiChnBase, 0x1000u * uint32_t(maxApid + 1))) {
        unmapWindow(s.core);
        unmapWindow(s.cnfg);
        unmapWindow(s.obs);
        unmapWindow(s.chn);
        return false;
    }
    return true;
}

static void hapSpmiClose(HapSpmi &s)
{
    unmapWindow(s.core);
    unmapWindow(s.cnfg);
    unmapWindow(s.obs);
    unmapWindow(s.chn);
}

static bool spmiRead(const HapSpmi &s, int apid, uint8_t reg, uint8_t *out)
{
    if (apid < 0) return false;
    volatile uint32_t *ch = s.obs.va + (0x20u * uint32_t(apid)) / 4u;
    ch[0] = spmiCmd(1u, reg);
    if (!spmiWait(ch)) return false;
    *out = uint8_t(ch[6]);
    return true;
}

static bool spmiWrite(const HapSpmi &s, int apid, uint8_t reg, uint8_t val)
{
    if (apid < 0) return false;
    volatile uint32_t *ch = s.chn.va + (0x1000u * uint32_t(apid)) / 4u;
    ch[4] = val;
    __asm__ volatile("dsb sy" ::: "memory");
    ch[0] = spmiCmd(0u, reg);
    return spmiWait(ch);
}

struct HapticsState {
    IOLock *lock = nullptr;
    bool probed = false;
    bool present = false;
    int cfgApid = -1;
    int ptnApid = -1;
    int cfgOwner = -1;
    int ptnOwner = -1;
    uint8_t cfgType = 0;
    uint8_t cfgSub = 0;
    uint8_t ptnType = 0;
    uint8_t ptnSub = 0;
    uint8_t initEn = 0;
    uint8_t initVmax = 0;
    uint8_t fault = 0;
    uint8_t intRt = 0;
    uint16_t initTlra = 0;
    uint32_t pulses = 0;
    uint32_t writeErrs = 0;
    uint32_t lastVmaxMv = 0;
    int lastPct = 0;
};

HapticsState gHap;
unsigned gHapStarted = 0;

static void probeLocked()
{
    if (gHap.probed) return;
    gHap.probed = true;
    HapSpmi s{};
    if (!hapSpmiOpen(s)) return;
    gHap.cfgApid = s.cfgApid;
    gHap.ptnApid = s.ptnApid;
    gHap.cfgOwner = s.cfgOwner;
    gHap.ptnOwner = s.ptnOwner;

    uint8_t t = 0, sub = 0, en = 0, vmax = 0, flt = 0, rt = 0, th = 0, tl = 0;
    if (spmiRead(s, s.cfgApid, kRegPerphType, &t) &&
        spmiRead(s, s.cfgApid, kRegPerphSub, &sub)) {
        gHap.cfgType = t;
        gHap.cfgSub = sub;
        (void)spmiRead(s, s.cfgApid, kRegEnCtl, &en);
        (void)spmiRead(s, s.cfgApid, kRegVmax, &vmax);
        (void)spmiRead(s, s.cfgApid, kRegFaultStatus, &flt);
        (void)spmiRead(s, s.cfgApid, kRegIntRtSts, &rt);
        (void)spmiRead(s, s.cfgApid, kRegTlraOlHigh, &th);
        (void)spmiRead(s, s.cfgApid, kRegTlraOlLow, &tl);
        gHap.initEn = en;
        gHap.initVmax = vmax;
        gHap.fault = flt;
        gHap.intRt = rt;
        gHap.initTlra = uint16_t(((th & 0x0fu) << 8) | tl);
        // PM8550B HV_HAPTICS_CFG reports type=0x15 (subtype=0x0a); older PMICs report 0x1c.
        if ((t == 0x15u || t == 0x1cu) && s.cfgOwner == 0) gHap.present = true;
    }
    if (s.ptnApid >= 0) {
        (void)spmiRead(s, s.ptnApid, kRegPerphType, &gHap.ptnType);
        (void)spmiRead(s, s.ptnApid, kRegPerphSub, &gHap.ptnSub);
    }
    hapSpmiClose(s);
}

} // namespace

extern "C" void opd2404_haptics_start(void)
{
    unsigned expected = 0;
    if (!__atomic_compare_exchange_n(&gHapStarted, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return;
    gHap.lock = IOLockAlloc();
    if (!gHap.lock) return;
    IOLockLock(gHap.lock);
    probeLocked();
    IOLockUnlock(gHap.lock);
}

extern "C" int opd2404_haptics_pulse(int pct)
{
    if (!gHap.lock) opd2404_haptics_start();
    if (!gHap.lock) return -1;
    if (pct < 0 || pct > 100) return -22; // EINVAL
    IOLockLock(gHap.lock);
    if (!gHap.probed) probeLocked();
    if (!gHap.present) {
        IOLockUnlock(gHap.lock);
        return -19; // ENODEV
    }
    HapSpmi s{};
    if (!hapSpmiOpen(s)) {
        gHap.writeErrs++;
        IOLockUnlock(gHap.lock);
        return -5; // EIO
    }
    if (pct == 0) {
        (void)spmiWrite(s, s.cfgApid, kRegSpmiPlay, 0x00u);
        (void)spmiWrite(s, s.cfgApid, kRegDirectPlay, 0x00u);
        (void)spmiRead(s, s.cfgApid, kRegFaultStatus, &gHap.fault);
        hapSpmiClose(s);
        gHap.lastPct = 0;
        IOLockUnlock(gHap.lock);
        return 0;
    }

    uint32_t vmaxMv = 500u + (uint32_t(pct) * (kSafeMaxVmaxMv - 500u)) / 100u;
    if (vmaxMv > kSafeMaxVmaxMv) vmaxMv = kSafeMaxVmaxMv;
    const uint8_t vmaxReg = uint8_t(vmaxMv / 50u);

    bool ok = true;
    ok = ok && spmiWrite(s, s.cfgApid, kRegSpmiPlay, 0x00u);
    if (gHap.initTlra == 0u) {
        ok = ok && spmiWrite(s, s.cfgApid, kRegTlraOlHigh, uint8_t((kTlraOlTicks >> 8) & 0x0fu));
        ok = ok && spmiWrite(s, s.cfgApid, kRegTlraOlLow, uint8_t(kTlraOlTicks & 0xffu));
    }
    ok = ok && spmiWrite(s, s.cfgApid, kRegVmax, vmaxReg);
    ok = ok && spmiWrite(s, s.cfgApid, kRegDirectPlay, 0x7fu);
    ok = ok && spmiWrite(s, s.cfgApid, kRegEnCtl, 0x80u);
    // PAT_SRC_DIRECT_PLAY = 1, PLAY_EN = BIT(7) -> 0x81 on APSS-owned HAP_CFG (apid 591)
    ok = ok && spmiWrite(s, s.cfgApid, kRegSpmiPlay, 0x81u);
    if (ok) {
        IOSleep(45);
        (void)spmiWrite(s, s.cfgApid, kRegSpmiPlay, 0x00u);
        (void)spmiWrite(s, s.cfgApid, kRegDirectPlay, 0x00u);
        if (gHap.initVmax) (void)spmiWrite(s, s.cfgApid, kRegVmax, gHap.initVmax);
        gHap.pulses++;
        gHap.lastPct = pct;
        gHap.lastVmaxMv = uint32_t(vmaxReg) * 50u;
    } else {
        (void)spmiWrite(s, s.cfgApid, kRegSpmiPlay, 0x00u);
        (void)spmiWrite(s, s.cfgApid, kRegDirectPlay, 0x00u);
        gHap.writeErrs++;
    }
    (void)spmiRead(s, s.cfgApid, kRegFaultStatus, &gHap.fault);
    (void)spmiRead(s, s.cfgApid, kRegIntRtSts, &gHap.intRt);
    hapSpmiClose(s);
    IOLockUnlock(gHap.lock);
    return ok ? 0 : -5;
}

extern "C" unsigned opd2404_haptics_report(char *out, size_t room)
{
    if (!gHap.probed) return 0;
    int n = snprintf(
        out, room,
        "OPD2404 haptics(PM8550B): present=%u cfg(apid=%d own=%d type=0x%02x sub=0x%02x en=0x%02x vmax=0x%02x tlra=0x%03x)"
        " ptn(apid=%d own=%d type=0x%02x sub=0x%02x) fault=0x%02x rt=0x%02x pulses=%u err=%u last=(%d%%,%umV)\n",
        gHap.present ? 1u : 0u,
        gHap.cfgApid, gHap.cfgOwner, gHap.cfgType, gHap.cfgSub, gHap.initEn, gHap.initVmax, gHap.initTlra,
        gHap.ptnApid, gHap.ptnOwner, gHap.ptnType, gHap.ptnSub,
        gHap.fault, gHap.intRt, gHap.pulses, gHap.writeErrs, gHap.lastPct, gHap.lastVmaxMv);
    return n > 0 && static_cast<size_t>(n) < room ? static_cast<unsigned>(n) : 0u;
}
