// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2404 / SM8650 IOPMrootDomain Platform Sleep (Stage C1):
//   - Registers armcpu_sleep_board with ArmCpu (Hall GPIO 66 via TLMM summary INTID 240,
//     Power Button via SPMI periph_irq PDC pin 1 -> GIC INTID 513).
//   - Strictly skips SM8650 TZ-reserved TLMM GPIOs {36, 37, 38, 39, 74} so EL1 never
//     triggers an XPU/TZ bus fault while saving/masking TLMM interrupts.
//   - Coordinates all 3 watchdog layers (PMK8550 PMIC WDT, Gunyah 28s WDT, Layer 1 timer WDT)
//     via 10-second sleepBootWait() ticks so the tablet can sleep indefinitely without tripping.
//   - Pauses Stage A/B C4/OSI deep idle cleanly across system sleep and resumes on wake.

#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOService.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <libkern/c++/OSSharedPtr.h>
#include <pexpert/pexpert.h>
#include <stdint.h>

// Matches sources/UniXNU/drivers/ArmCpu/ArmCpuSleep.h exactly.
struct armcpu_sleep_board {
    void (*prepare)(void);
    int (*should_wake)(uint32_t intid);
    void (*restore)(void);
    const uint32_t *wake_spis;
    uint32_t wake_spi_count;
    void (*tick)(void);
    uint32_t tick_s;
};
struct armcpu_sleep_stats {
    uint32_t phase, entries, spurious, last_intid, last_reason, cpu_off_failures;
    uint64_t asleep_ticks;
    uint32_t masked, ticks, unarmed;
};
static_assert(sizeof(armcpu_sleep_board) == 56, "armcpu_sleep_board size mismatch");
static_assert(sizeof(armcpu_sleep_stats) == 48, "armcpu_sleep_stats size mismatch");

extern "C" int armcpu_sleep_register(const struct armcpu_sleep_board *) __attribute__((weak_import));
extern "C" volatile struct armcpu_sleep_stats armcpu_sleep_stats __attribute__((weak_import));
extern "C" void armcpu_sleep_set_wake_after(uint32_t seconds) __attribute__((weak_import));
extern "C" uint32_t armcpu_sleep_get_wake_after(void) __attribute__((weak_import));
extern "C" bool armcpu_sleep_is_enabled(void) __attribute__((weak_import));
extern "C" uint32_t opd2404_pmrd_sleep_disabled_get(void) __attribute__((weak_import));
extern "C" int opd2404_power_button_pressed_raw(void) __attribute__((weak_import));
extern "C" void opd2404_wdt_sleep_prepare(void) __attribute__((weak_import));
extern "C" void opd2404_wdt_sleep_tick(void) __attribute__((weak_import));
extern "C" void opd2404_wdt_sleep_resume(void) __attribute__((weak_import));
extern "C" void opd2404_pmic_sw_hard_reset(void) __attribute__((weak_import));
extern "C" void opd2404_cpu_idle_set_sleep_pause(bool pause) __attribute__((weak_import));
extern "C" void opd2404_display_sleep_request(bool sleep) __attribute__((weak_import));
extern "C" bool opd2404_gop_asleep(void) __attribute__((weak_import));
extern "C" void opd2404_rpmh_prepare_sleep_cx(void) __attribute__((weak_import));
extern "C" int opd2404_rpmh_program_sleep_wake(bool enable) __attribute__((weak_import));
extern "C" bool opd2404_rpmh_sleep_stats_read(uint32_t *, uint64_t *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" void opd2404_bcast_sleep_disarm(void) __attribute__((weak_import));
extern "C" volatile uint32_t armcpu_deep_sleep_cold __attribute__((weak_import));
extern "C" volatile uint32_t armcpu_deep_sleep_warm __attribute__((weak_import));
extern "C" volatile int32_t  armcpu_deep_sleep_last_rc __attribute__((weak_import));

namespace {

// Stock OPD2404 FDT constants:
// SM8650 TLMM active GPIO tile sits at 0x0f100000 (pinctrl@f000000 + 0x100000 tile offset).
constexpr uint64_t kTlmmBase = 0x0f100000ULL;
constexpr uint32_t kGpioStride = 0x1000U;
constexpr uint32_t kGpioCount = 210U;
constexpr uint32_t kHallGpio = 66U; // ROHM bu52053nvx Hall sensor
constexpr uint32_t kTlmmSummaryIntid = 32U + 0xd0U; // GIC INTID 240
constexpr uint32_t kSpmiPeriphIntid  = 32U + 0x1e1U; // PDC pin 1 -> SPI 481 -> GIC INTID 513
constexpr uint32_t kBcastVirtIntid   = 32U + 6U;     // CNTBase0 virtual timer -> GIC INTID 38

constexpr uint32_t kRegIo         = 0x04U;
constexpr uint32_t kRegIntrCfg    = 0x08U;
constexpr uint32_t kRegIntrStatus = 0x0cU;

// TLMM INTR_CFG bits (Qualcomm SM8650)
constexpr uint32_t kIntrEnable     = 1U << 0;
constexpr uint32_t kIntrPolHigh    = 1U << 1;
constexpr uint32_t kIntrDetectMask = 3U << 2;
constexpr uint32_t kIntrDetectDual = 3U << 2; // dual-edge (triggers on both lid open and close)
constexpr uint32_t kIntrRawStatus  = 1U << 4;
constexpr uint32_t kIntrTargetMask = 7U << 5;
constexpr uint32_t kIntrTargetApps = 3U << 5; // APSS summary

constexpr IOOptionBits kWakeEventSource = 0x1U; // kIOPMWakeEventSource

constexpr uint32_t kWakeSpis[] = { kTlmmSummaryIntid, kSpmiPeriphIntid, kBcastVirtIntid };

enum PadWakeSource : int32_t {
    kWakeNone = 0,
    kWakeHall = 1,
    kWakePower = 2,
};

OSSharedPtr<IOMemoryMap> gTlmmMap;
uintptr_t gTlmm = 0;
uint32_t gSavedIntrCfg[kGpioCount] = {};
uint32_t gAsleepIntrCfg[kGpioCount] = {};

volatile uint32_t gStartOnce = 0;
volatile int32_t  gStage = 0;
volatile int32_t  gRegRc = -999;
volatile uint32_t gHallRawAtSleep = 1U;
volatile int32_t  gWakeSource = kWakeNone;
volatile uint32_t gSleepCount = 0;
volatile uint32_t gHallWakes = 0;
volatile uint32_t gPowerWakes = 0;
volatile uint32_t gSpuriousHall = 0;
volatile uint32_t gWillSleepMsgs = 0;
volatile uint32_t gHasPoweredOnMsgs = 0;
volatile uint32_t gTickCount = 0;
volatile uint32_t gSystemSleeping = 0;
volatile bool     gDisplayWasAwake = false;
volatile int32_t  gLastRpmhTcsCmds = 0;
uint32_t gPdcVer = 0;
uint32_t gPdcEn0 = 0;

inline bool pinUsable(uint32_t gpio)
{
    // Stock OPD2404 FDT: qcom,gpios-reserved = <0x24 0x25 0x26 0x27 0x4a> (36..39, 74).
    if (gpio >= kGpioCount) return false;
    if (gpio >= 36U && gpio <= 39U) return false;
    if (gpio == 74U) return false;
    return true;
}

inline volatile uint32_t *tlmmReg(uint32_t gpio, uint32_t off)
{
    return reinterpret_cast<volatile uint32_t *>(gTlmm + static_cast<uintptr_t>(gpio) * kGpioStride + off);
}

inline uint32_t readHallRaw()
{
    return gTlmm ? (*tlmmReg(kHallGpio, kRegIo) & 1U) : 1U;
}

void sleepPrepare()
{
    __atomic_store_n(&gWakeSource, kWakeNone, __ATOMIC_RELEASE);
    if (&opd2404_wdt_sleep_prepare) {
        opd2404_wdt_sleep_prepare();
    }
    if (&opd2404_rpmh_program_sleep_wake) {
        __atomic_store_n(&gLastRpmhTcsCmds, opd2404_rpmh_program_sleep_wake(true), __ATOMIC_RELEASE);
    }
    if (gTlmm) {
        const uint32_t curHall = readHallRaw();
        __atomic_store_n(&gHallRawAtSleep, curHall, __ATOMIC_RELEASE);
        for (uint32_t i = 0; i < kGpioCount; ++i) {
            if (!pinUsable(i)) continue;
            const uint32_t cfg = *tlmmReg(i, kRegIntrCfg);
            gSavedIntrCfg[i] = cfg;
            if (i == kHallGpio) {
                // Arm Hall GPIO 66 on dual-edge -> APSS summary so opening or closing lid wakes.
                const uint32_t wakeCfg = (cfg & ~(kIntrDetectMask | kIntrTargetMask | kIntrPolHigh)) |
                                         kIntrEnable | kIntrDetectDual | kIntrRawStatus | kIntrTargetApps;
                gAsleepIntrCfg[i] = wakeCfg;
            } else {
                gAsleepIntrCfg[i] = cfg & ~kIntrEnable;
            }
            if (gAsleepIntrCfg[i] != cfg) {
                *tlmmReg(i, kRegIntrCfg) = gAsleepIntrCfg[i];
            }
        }
        // Clear any stale Hall edge latched prior to entering sleep wait.
        *tlmmReg(kHallGpio, kRegIntrStatus) = 0U;
        __asm__ volatile("dsb sy" ::: "memory");
    }
    __atomic_fetch_add(&gSleepCount, 1U, __ATOMIC_RELAXED);
}

int sleepShouldWake(uint32_t intid)
{
    if (intid == kTlmmSummaryIntid && gTlmm) {
        const uint32_t curHall = readHallRaw();
        const uint32_t st = *tlmmReg(kHallGpio, kRegIntrStatus);
        *tlmmReg(kHallGpio, kRegIntrStatus) = 0U;
        __asm__ volatile("dsb sy" ::: "memory");
        if (curHall != __atomic_load_n(&gHallRawAtSleep, __ATOMIC_ACQUIRE) || (st & 1U)) {
            __atomic_store_n(&gWakeSource, kWakeHall, __ATOMIC_RELEASE);
            return 1;
        }
        __atomic_fetch_add(&gSpuriousHall, 1U, __ATOMIC_RELAXED);
        return 0;
    }
    if (intid == kSpmiPeriphIntid) {
        if (&opd2404_power_button_pressed_raw && opd2404_power_button_pressed_raw() != 0) {
            __atomic_store_n(&gWakeSource, kWakePower, __ATOMIC_RELEASE);
            return 1;
        }
        return 0;
    }
    if (intid == kBcastVirtIntid) {
        if (&opd2404_bcast_sleep_disarm) opd2404_bcast_sleep_disarm();
        return 1;
    }
    return 0;
}

void sleepRestore()
{
    if (&opd2404_bcast_sleep_disarm) {
        opd2404_bcast_sleep_disarm();
    }
    if (&opd2404_rpmh_program_sleep_wake) {
        (void)opd2404_rpmh_program_sleep_wake(false);
    }
    if (gTlmm) {
        for (uint32_t i = 0; i < kGpioCount; ++i) {
            if (!pinUsable(i)) continue;
            if (gAsleepIntrCfg[i] != gSavedIntrCfg[i]) {
                *tlmmReg(i, kRegIntrCfg) = gSavedIntrCfg[i];
            }
        }
        __asm__ volatile("dsb sy" ::: "memory");
    }
    if (&opd2404_wdt_sleep_resume) {
        opd2404_wdt_sleep_resume();
    }
    const int32_t src = __atomic_load_n(&gWakeSource, __ATOMIC_ACQUIRE);
    if (src == kWakeHall) __atomic_fetch_add(&gHallWakes, 1U, __ATOMIC_RELAXED);
    if (src == kWakePower) __atomic_fetch_add(&gPowerWakes, 1U, __ATOMIC_RELAXED);
}

void sleepTick()
{
    __atomic_fetch_add(&gTickCount, 1U, __ATOMIC_RELAXED);
    if (&opd2404_wdt_sleep_tick) {
        opd2404_wdt_sleep_tick();
    }
    if (&opd2404_rpmh_program_sleep_wake) {
        __atomic_store_n(&gLastRpmhTcsCmds, opd2404_rpmh_program_sleep_wake(true), __ATOMIC_RELEASE);
    }
}

const armcpu_sleep_board gBoard = {
    &sleepPrepare,
    &sleepShouldWake,
    &sleepRestore,
    kWakeSpis,
    static_cast<uint32_t>(sizeof(kWakeSpis) / sizeof(kWakeSpis[0])),
    &sleepTick,
    0U, // Watchdogs cleanly paused in prepare() and restored in restore() -> true zero-wakeup S2idle!
};

IOReturn sleepWakeInterest(void *, void *, natural_t message, IOService *, void *, vm_size_t)
{
    IOPMrootDomain *root = IOService::getPMRootDomain();
    switch (message) {
    case kIOMessageSystemWillSleep:
        __atomic_store_n(&gSystemSleeping, 1U, __ATOMIC_RELEASE);
        __atomic_fetch_add(&gWillSleepMsgs, 1U, __ATOMIC_RELAXED);
        gDisplayWasAwake = !(&opd2404_gop_asleep && opd2404_gop_asleep());
        if (&opd2404_cpu_idle_set_sleep_pause) {
            opd2404_cpu_idle_set_sleep_pause(true);
        }
        if (gDisplayWasAwake && &opd2404_display_sleep_request) {
            opd2404_display_sleep_request(true);
        }
        break;
    case kIOMessageSystemWillNotSleep:
        __atomic_store_n(&gSystemSleeping, 0U, __ATOMIC_RELEASE);
        if (&opd2404_wdt_sleep_resume) {
            opd2404_wdt_sleep_resume();
        }
        if (&opd2404_cpu_idle_set_sleep_pause) {
            opd2404_cpu_idle_set_sleep_pause(false);
        }
        if (gDisplayWasAwake && &opd2404_gop_asleep && opd2404_gop_asleep() && &opd2404_display_sleep_request) {
            opd2404_display_sleep_request(false);
        }
        break;
    case kIOMessageSystemWillPowerOn: {
        __atomic_store_n(&gSystemSleeping, 0U, __ATOMIC_RELEASE);
        const int32_t src = __atomic_load_n(&gWakeSource, __ATOMIC_ACQUIRE);
        if (root && src != kWakeNone) {
            root->claimSystemWakeEvent(root, kWakeEventSource,
                                       src == kWakeHall ? "OPD2404 Hall Lid" : "OPD2404 Power Button");
        }
        break;
    }
    case kIOMessageSystemHasPoweredOn: {
        __atomic_store_n(&gSystemSleeping, 0U, __ATOMIC_RELEASE);
        __atomic_fetch_add(&gHasPoweredOnMsgs, 1U, __ATOMIC_RELAXED);
        if (&opd2404_wdt_sleep_resume) {
            opd2404_wdt_sleep_resume();
        }
        if (&opd2404_cpu_idle_set_sleep_pause) {
            opd2404_cpu_idle_set_sleep_pause(false);
        }
        if (&opd2404_display_sleep_request && (!&opd2404_gop_asleep || opd2404_gop_asleep())) {
            opd2404_display_sleep_request(false);
        }
        if (root) {
            const int32_t src = __atomic_load_n(&gWakeSource, __ATOMIC_ACQUIRE);
            root->requestUserActive(root, src == kWakeHall ? "OPD2404 Hall Lid" :
                                         (src == kWakePower ? "OPD2404 Power Button" : "OPD2404 PlatformWake"));
        }
        break;
    }
    default:
        break;
    }
    return kIOReturnSuccess;
}

void initWorker(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "caihong-sleep");

    unsigned enabled = 1U;
    PE_parse_boot_argn("platform-sleep", &enabled, sizeof(enabled));
    if (enabled == 0U) {
        __atomic_store_n(&gStage, -10, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    if (!&armcpu_sleep_register) {
        __atomic_store_n(&gStage, -1, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    OSSharedPtr<IOMemoryDescriptor> desc(
        IOMemoryDescriptor::withPhysicalAddress(
            kTlmmBase, static_cast<IOByteCount>(kGpioCount) * kGpioStride, kIODirectionInOut),
        OSNoRetain);
    if (desc) {
        gTlmmMap = OSSharedPtr<IOMemoryMap>(desc->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    }
    gTlmm = gTlmmMap ? static_cast<uintptr_t>(gTlmmMap->getVirtualAddress()) : 0;
    if (!gTlmm) {
        __atomic_store_n(&gStage, -2, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    int rc = -1;
    for (unsigned i = 0; i <= 240; ++i) {
        rc = armcpu_sleep_register(&gBoard);
        if (rc == 0) break;
        IOSleep(250);
    }
    __atomic_store_n(&gRegRc, rc, __ATOMIC_RELEASE);
    if (rc != 0) {
        __atomic_store_n(&gStage, -3, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    IONotifier *notifier = nullptr;
    for (unsigned i = 0; i <= 240 && !notifier; ++i) {
        if (IOService::getPMRootDomain()) {
            notifier = registerSleepWakeInterest(&sleepWakeInterest, nullptr, nullptr);
        }
        if (!notifier) IOSleep(250);
    }
    if (!notifier) {
        __atomic_store_n(&gStage, -4, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    __atomic_store_n(&gStage, 2, __ATOMIC_RELEASE);

    if (&opd2404_rpmh_prepare_sleep_cx) {
        opd2404_rpmh_prepare_sleep_cx();
    }
    // Note: 0x0b220000 (qcom,pineapple-pdc) is EL2/TZ stage-2 protected under Gunyah;
    // ABL/QTEE already enables PDC pin 1 (SPMI INTID 513) and TLMM wake-up paths.

    // Optional one-shot self-test triggered when boot-arg slp=<sec> or opd2404-sleep-selftest=<sec> is set.
    unsigned selfTestSec = 0U;
    if (!PE_parse_boot_argn("slp", &selfTestSec, sizeof(selfTestSec))) {
        (void)PE_parse_boot_argn("opd2404-sleep-selftest", &selfTestSec, sizeof(selfTestSec));
    }
    if (selfTestSec >= 2U && selfTestSec <= 60U) {
        IOSleep(75000);
        if (&armcpu_sleep_set_wake_after) {
            armcpu_sleep_set_wake_after(selfTestSec);
        }
        if (auto *root = IOService::getPMRootDomain()) {
            root->receivePowerNotification(kIOPMSleepNow);
        }
        IOSleep(45000);
        if (&armcpu_sleep_stats && armcpu_sleep_stats.entries == 0U &&
            __atomic_load_n(&gHasPoweredOnMsgs, __ATOMIC_ACQUIRE) == 0U &&
            &opd2404_pmic_sw_hard_reset) {
            opd2404_pmic_sw_hard_reset();
        }
    }

    thread_terminate(current_thread());
}

} // namespace

extern "C" bool opd2404_system_sleep_in_progress(void)
{
    return __atomic_load_n(&gSystemSleeping, __ATOMIC_ACQUIRE) != 0U;
}

extern "C" void opd2404_sleep_start(void)
{
    uint32_t expected = 0U;
    if (!__atomic_compare_exchange_n(&gStartOnce, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return;
    }
    __atomic_store_n(&gStage, 1, __ATOMIC_RELEASE);
    thread_t thread = THREAD_NULL;
    if (kernel_thread_start(initWorker, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    } else {
        __atomic_store_n(&gStage, -5, __ATOMIC_RELEASE);
    }
}

extern "C" int opd2404_sleep_trigger_timed(int seconds)
{
    if (__atomic_load_n(&gStage, __ATOMIC_ACQUIRE) != 2) return -19;
    if (seconds < 0 || seconds > 3600) return -22;
    if (seconds > 0 && &armcpu_sleep_set_wake_after) {
        armcpu_sleep_set_wake_after(static_cast<uint32_t>(seconds));
    }
    auto *root = IOService::getPMRootDomain();
    if (!root) return -19;
    root->receivePowerNotification(kIOPMSleepNow);
    return 0;
}

extern "C" unsigned opd2404_sleep_report(char *out, size_t size)
{
    if (!out || size == 0) return 0;
    uint64_t hz = 19200000ULL;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
    if (!hz) hz = 19200000ULL;

    const bool armEn = (&armcpu_sleep_is_enabled != nullptr) ? armcpu_sleep_is_enabled() : false;
    const uint32_t wakeAfter = (&armcpu_sleep_get_wake_after != nullptr) ? armcpu_sleep_get_wake_after() : 0U;
    const uint32_t pmrdDis = (&opd2404_pmrd_sleep_disabled_get != nullptr) ? opd2404_pmrd_sleep_disabled_get() : 99U;

    uint32_t phase = 0, entries = 0, spurious = 0, lastInt = 0, lastReason = 0;
    uint32_t cpuOffFail = 0, masked = 0, ticks = 0, unarmed = 0;
    uint64_t asleepMs = 0;
    if (&armcpu_sleep_stats) {
        phase = armcpu_sleep_stats.phase;
        entries = armcpu_sleep_stats.entries;
        spurious = armcpu_sleep_stats.spurious;
        lastInt = armcpu_sleep_stats.last_intid;
        lastReason = armcpu_sleep_stats.last_reason;
        cpuOffFail = armcpu_sleep_stats.cpu_off_failures;
        masked = armcpu_sleep_stats.masked;
        ticks = armcpu_sleep_stats.ticks;
        unarmed = armcpu_sleep_stats.unarmed;
        asleepMs = (armcpu_sleep_stats.asleep_ticks * 1000ULL) / hz;
    }

    uint32_t aosdCnt = 0, cxsdCnt = 0;
    uint64_t aosdMs = 0, cxsdMs = 0;
    if (&opd2404_rpmh_sleep_stats_read) {
        (void)opd2404_rpmh_sleep_stats_read(&aosdCnt, &aosdMs, &cxsdCnt, &cxsdMs);
    }

    const int n = snprintf(out, size,
        "OPD2404 sleep: stage=%d reg_rc=%d armcpu_en=%u pmrd_disabled=%u wake_after_s=%u "
        "will_sleep=%u has_woken=%u prep=%u hall_wakes=%u pwr_wakes=%u spur_hall=%u ticks=%u "
        "rpmh_tcs=%d pdc=(ver=0x%x,en0=0x%x)\n"
        "  armcpu: phase=%u entries=%u asleep_ms=%llu last_intid=%u last_reason=%u "
        "spurious=%u masked=%u ticks=%u unarmed=%u cpu_off_fail=%u "
        "deep=(cold=%u,warm=%u,rc=%d)\n"
        "  rpmh_sleep: aosd(cnt=%u,acc_ms=%llu) cxsd(cnt=%u,acc_ms=%llu)\n",
        __atomic_load_n(&gStage, __ATOMIC_ACQUIRE),
        __atomic_load_n(&gRegRc, __ATOMIC_ACQUIRE),
        armEn ? 1U : 0U,
        pmrdDis,
        wakeAfter,
        __atomic_load_n(&gWillSleepMsgs, __ATOMIC_RELAXED),
        __atomic_load_n(&gHasPoweredOnMsgs, __ATOMIC_RELAXED),
        __atomic_load_n(&gSleepCount, __ATOMIC_RELAXED),
        __atomic_load_n(&gHallWakes, __ATOMIC_RELAXED),
        __atomic_load_n(&gPowerWakes, __ATOMIC_RELAXED),
        __atomic_load_n(&gSpuriousHall, __ATOMIC_RELAXED),
        __atomic_load_n(&gTickCount, __ATOMIC_RELAXED),
        __atomic_load_n(&gLastRpmhTcsCmds, __ATOMIC_ACQUIRE),
        gPdcVer, gPdcEn0,
        phase, entries, static_cast<unsigned long long>(asleepMs),
        lastInt, lastReason, spurious, masked, ticks, unarmed, cpuOffFail,
        (&armcpu_deep_sleep_cold ? __atomic_load_n(&armcpu_deep_sleep_cold, __ATOMIC_RELAXED) : 0U),
        (&armcpu_deep_sleep_warm ? __atomic_load_n(&armcpu_deep_sleep_warm, __ATOMIC_RELAXED) : 0U),
        (&armcpu_deep_sleep_last_rc ? __atomic_load_n(&armcpu_deep_sleep_last_rc, __ATOMIC_RELAXED) : 0),
        aosdCnt, static_cast<unsigned long long>(aosdMs),
        cxsdCnt, static_cast<unsigned long long>(cxsdMs));
    return n > 0 && static_cast<size_t>(n) < size ? static_cast<unsigned>(n) : 0;
}
