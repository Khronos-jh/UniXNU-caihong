// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2404 native macOS brightness slider service (AppleARMBacklight conformance).
// Wraps PadBacklight.cpp's dual-KTZ8866 11-bit I2C driver behind the IOKit interface
// expected by macOS WindowServer / CoreBrightness / DisplayServices.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>
#include <mach/kmod.h>

extern kmod_info_t g_kernel_kmod_info;
extern "C" int opd2404_backlight_get_level(int32_t *outLevel);
extern "C" int opd2404_backlight_set_level(uint32_t level);

// [0] stage (1=init, 3=published, 4=published as AppleARMBacklight, <0=error)
// [1] brightness setProperties requests
// [2] last requested level (0..2047)
// [3] last fade ms
// [4] last raw brightness-nits (16.16)
// [5] last hardware set_level rc
// [6] hardware writes executed
// [7] initial readback level
extern "C" {
volatile int32_t opd2404_backlight_service_stats[8];
}

namespace {
constexpr uint32_t kMinNits = 2u;
constexpr uint32_t kMidNits = 140u;
constexpr uint32_t kMaxNits = 500u;
constexpr uint32_t kMaxLevel = 2047u;
constexpr uint32_t kAndroidMaxManualLevel = 1798u; // sys.oplus.multibrightness (600.2 nits)
constexpr uint32_t kStepMs = 16u;

// Calibrated 1:1 mapping between macOS corebrightnessd brightness-nits (16.16 fixed-point,
// observed with Lmin=2 / Lmid=140 / Lmax=500 across DisplayServices slider 0.00..1.00) and
// OPD2404 stock Android logical bl_lvl (min=2 -> 2.33 nits, normal max=1798 -> 600.22 nits,
// HBM max=2047 -> 846.09 nits) fed into PadBacklight.cpp's KTZ8866 backlight_map[2048].
struct BrightnessKnot {
    uint32_t macNits16;
    uint32_t blLevel;
    uint32_t realMilliNits; // CSOT-NT36532 factory LUT (display_brightness_config_csot-novatek.xml)
};

static constexpr BrightnessKnot kBrightnessCurve[] = {
    { 0x0000000u,    0u,      0u }, // slider 0.00 -> backlight OFF
    { 0x0020000u,    2u,   2330u }, // slider 0.05..0.0625 -> Android min (2.33 nits, ktz=135)
    { 0x002e0ebu,  182u,  23760u }, // slider 0.10 -> Android 10% (23.76 nits, ktz=850)
    { 0x004ad89u,  271u,  32210u }, // slider 0.15 -> Android 15% (32.21 nits, ktz=949)
    { 0x0079a11u,  361u,  41950u }, // slider 0.20 -> Android 20% (41.95 nits, ktz=1036)
    { 0x00c5a78u,  451u,  54430u }, // slider 0.25 -> Android 25% (54.43 nits, ktz=1113)
    { 0x0141330u,  541u,  67350u }, // slider 0.30 -> Android 30% (67.35 nits, ktz=1183)
    { 0x035039bu,  720u,  99720u }, // slider 0.40 -> Android 40% (99.72 nits, ktz=1310)
    { 0x08c0000u,  900u, 142560u }, // slider 0.50 -> Android 50% (142.56 nits, ktz=1425)
    { 0x0a950dbu, 1080u, 195210u }, // slider 0.60 -> Android 60% (195.21 nits, ktz=1533)
    { 0x0cf21a1u, 1259u, 266890u }, // slider 0.70 -> Android 70% (266.89 nits, ktz=1634)
    { 0x0ffe93cu, 1439u, 352650u }, // slider 0.80 -> Android 80% (352.65 nits, ktz=1732)
    { 0x13ed570u, 1618u, 468440u }, // slider 0.90 -> Android 90% (468.44 nits, ktz=1826)
    { 0x1900000u, 1798u, 600224u }, // slider 1.00 -> Android 100% (600.22 nits, ktz=1919)
    { 0x1f40000u, 2047u, 846095u }, // EDR/outdoor boost (500 nits) -> Android HBM max (846.09 nits, ktz=2047)
};
constexpr unsigned kCurveCount = sizeof(kBrightnessCurve) / sizeof(kBrightnessCurve[0]);

volatile uint64_t gRequest = 0;

uint64_t nowAbs() { return mach_absolute_time(); }

uint32_t levelForNits(int32_t fixed) {
    if (fixed <= 0) return 0u;
    const uint32_t raw = static_cast<uint32_t>(fixed);
    if (raw <= kBrightnessCurve[1].macNits16) {
        // Gentle sub-minimum dim while keeping backlight on (>0 -> at least 1).
        const uint64_t v = (static_cast<uint64_t>(raw) * kBrightnessCurve[1].blLevel +
                            kBrightnessCurve[1].macNits16 / 2u) / kBrightnessCurve[1].macNits16;
        return v < 1u ? 1u : static_cast<uint32_t>(v);
    }
    if (raw >= kBrightnessCurve[kCurveCount - 1u].macNits16) {
        return kMaxLevel;
    }
    for (unsigned i = 1u; i + 1u < kCurveCount; ++i) {
        const auto &a = kBrightnessCurve[i];
        const auto &b = kBrightnessCurve[i + 1u];
        if (raw <= b.macNits16) {
            const uint64_t span = b.macNits16 - a.macNits16;
            const uint64_t pos = raw - a.macNits16;
            const uint64_t delta = b.blLevel - a.blLevel;
            return static_cast<uint32_t>(a.blLevel + (pos * delta + span / 2u) / span);
        }
    }
    return kAndroidMaxManualLevel;
}

uint32_t nitsForLevel(uint32_t lvl) {
    if (lvl == 0u) return 0u;
    if (lvl >= kMaxLevel) return kBrightnessCurve[kCurveCount - 1u].macNits16;
    for (unsigned i = 0u; i + 1u < kCurveCount; ++i) {
        const auto &a = kBrightnessCurve[i];
        const auto &b = kBrightnessCurve[i + 1u];
        if (lvl <= b.blLevel) {
            const uint64_t span = b.blLevel - a.blLevel;
            const uint64_t pos = lvl - a.blLevel;
            const uint64_t delta = b.macNits16 - a.macNits16;
            return static_cast<uint32_t>(a.macNits16 + (pos * delta + span / 2u) / span);
        }
    }
    return kBrightnessCurve[kCurveCount - 1u].macNits16;
}

uint32_t realMilliNitsForLevel(uint32_t lvl) {
    if (lvl == 0u) return 0u;
    if (lvl >= kMaxLevel) return kBrightnessCurve[kCurveCount - 1u].realMilliNits;
    for (unsigned i = 0u; i + 1u < kCurveCount; ++i) {
        const auto &a = kBrightnessCurve[i];
        const auto &b = kBrightnessCurve[i + 1u];
        if (lvl <= b.blLevel) {
            const uint64_t span = b.blLevel - a.blLevel;
            const uint64_t pos = lvl - a.blLevel;
            const uint64_t delta = b.realMilliNits - a.realMilliNits;
            return static_cast<uint32_t>(a.realMilliNits + (pos * delta + span / 2u) / span);
        }
    }
    return kBrightnessCurve[kCurveCount - 1u].realMilliNits;
}
} // namespace

class PadBacklightService : public IOService {
    OSDeclareDefaultStructors(PadBacklightService)
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *requestTimer = nullptr;
    IOTimerEventSource *fadeTimer = nullptr;
    uint32_t level = kMaxLevel / 2u;
    uint32_t from = kMaxLevel / 2u;
    uint32_t to = kMaxLevel / 2u;
    uint64_t startTime = 0;
    uint64_t period = 0;

    static inline const OSMetaClass *gAppleClass = nullptr;
    static inline bool gImpersonating = false;

    bool impersonate() {
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleClass) return false;
#if __has_feature(ptrauth_calls)
        __atomic_store_n(&gImpersonating, true, __ATOMIC_RELEASE);
        return true;
#else
        return false;
#endif
    }

    void publishLevel(uint32_t value) {
        OSDictionary *brightness = OSDictionary::withCapacity(3);
        OSDictionary *milliNits = OSDictionary::withCapacity(3);
        OSDictionary *parameters = OSDictionary::withCapacity(2);
        OSNumber *min = OSNumber::withNumber(0ULL, 32);
        OSNumber *max = OSNumber::withNumber(static_cast<uint64_t>(kMaxLevel), 32);
        OSNumber *cur = OSNumber::withNumber(static_cast<uint64_t>(value), 32);
        OSNumber *minMilli = OSNumber::withNumber(2330ULL, 32);
        OSNumber *maxMilli = OSNumber::withNumber(600224ULL, 32);
        OSNumber *curMilli = OSNumber::withNumber(static_cast<uint64_t>(realMilliNitsForLevel(value)), 32);
        const uint32_t curNits16 = nitsForLevel(value);
        if (OSNumber *nitsNum = OSNumber::withNumber(static_cast<uint64_t>(curNits16), 32)) {
            setProperty("brightness-nits", nitsNum);
            nitsNum->release();
        }
        if (brightness && milliNits && parameters && min && max && cur && minMilli && maxMilli && curMilli) {
            brightness->setObject("min", min);
            brightness->setObject("max", max);
            brightness->setObject("value", cur);
            milliNits->setObject("min", minMilli);
            milliNits->setObject("max", maxMilli);
            milliNits->setObject("value", curMilli);
            parameters->setObject("brightness", brightness);
            parameters->setObject("BrightnessMilliNits", milliNits);
            setProperty("IODisplayParameters", parameters);
        }
        OSSafeReleaseNULL(min);
        OSSafeReleaseNULL(max);
        OSSafeReleaseNULL(cur);
        OSSafeReleaseNULL(minMilli);
        OSSafeReleaseNULL(maxMilli);
        OSSafeReleaseNULL(curMilli);
        OSSafeReleaseNULL(brightness);
        OSSafeReleaseNULL(milliNits);
        OSSafeReleaseNULL(parameters);
    }

    void publishCalibration() {
        const int32_t table[3] = {
            static_cast<int32_t>(kMinNits << 16),
            static_cast<int32_t>(kMidNits << 16),
            static_cast<int32_t>(kMaxNits << 16),
        };
        if (OSData *marketing = OSData::withBytes(table, sizeof(table))) {
            setProperty("backlight-marketing-table", marketing);
            marketing->release();
        }
        if (OSData *lmax = OSData::withBytes(&table[2], sizeof(table[2]))) {
            setProperty("LmaxProduct", lmax);
            lmax->release();
        }
        static const struct { const char *key; uint32_t nits; } kProducts[] = {
            { "LminProduct", kMinNits },
            { "LmidProduct", kMidNits },
        };
        for (const auto &p : kProducts) {
            if (OSNumber *v = OSNumber::withNumber(static_cast<uint64_t>(p.nits) << 16, 32)) {
                setProperty(p.key, v);
                v->release();
            }
        }
        OSDictionary *cal = OSDictionary::withCapacity(6);
        if (!cal) return;
        static const struct { const char *key; uint32_t nits; } kFields[] = {
            { "lMinProduct", kMinNits }, { "lMidProduct", kMidNits }, { "lMaxProduct", kMaxNits },
            { "lMinPanel",   kMinNits }, { "lMidPanel",   kMidNits }, { "lMaxPanel",   kMaxNits },
        };
        for (const auto &f : kFields) {
            if (OSNumber *n = OSNumber::withNumber(static_cast<uint64_t>(f.nits) << 16, 32)) {
                cal->setObject(f.key, n);
                n->release();
            }
        }
        setProperty("backlight-calibration-parameters", cal);
        cal->release();
    }

    void applyHardwareLevel(uint32_t next) {
        const int rc = opd2404_backlight_set_level(next);
        opd2404_backlight_service_stats[5] = rc;
        opd2404_backlight_service_stats[6] = opd2404_backlight_service_stats[6] + 1;
        level = next;
    }

    static void fadeStep(OSObject *owner, IOTimerEventSource *sender) {
        // Static cast because getMetaClass() answers AppleARMBacklight once impersonating.
        PadBacklightService *self = static_cast<PadBacklightService *>(owner);
        if (!self) return;
        const uint64_t elapsed = nowAbs() - self->startTime;
        uint32_t next = self->to;
        if (self->period && elapsed < self->period) {
            const int64_t delta = static_cast<int64_t>(self->to) - static_cast<int64_t>(self->from);
            next = static_cast<uint32_t>(static_cast<int64_t>(self->from) +
                                         (delta * static_cast<int64_t>(elapsed)) / static_cast<int64_t>(self->period));
        }
        if (next != self->level) self->applyHardwareLevel(next);
        if (next != self->to) sender->setTimeoutMS(kStepMs);
    }

    void beginFade(uint32_t goal, uint32_t ms) {
        fadeTimer->cancelTimeout();
        from = level;
        to = goal;
        startTime = nowAbs();
        nanoseconds_to_absolutetime(static_cast<uint64_t>(ms) * NSEC_PER_MSEC, &period);
        fadeStep(this, fadeTimer);
    }

    static void requestFired(OSObject *owner, IOTimerEventSource *) {
        PadBacklightService *self = static_cast<PadBacklightService *>(owner);
        if (!self) return;
        const uint64_t req = __atomic_exchange_n(&gRequest, 0ULL, __ATOMIC_ACQUIRE);
        if (req >> 63) {
            const uint32_t goal = static_cast<uint32_t>((req >> 16) & 0xffffu);
            const uint32_t ms = static_cast<uint32_t>(req & 0xffffu);
            self->beginFade(goal, ms);
        }
    }

public:
    bool startBacklightService() {
        loop = IOWorkLoop::workLoop();
        requestTimer = IOTimerEventSource::timerEventSource(this, &PadBacklightService::requestFired);
        fadeTimer = IOTimerEventSource::timerEventSource(this, &PadBacklightService::fadeStep);
        if (!loop || !requestTimer || !fadeTimer) return false;
        if (loop->addEventSource(requestTimer) || loop->addEventSource(fadeTimer)) return false;

        int32_t cur = -1;
        if (opd2404_backlight_get_level(&cur) == 0 && cur >= 0 && cur <= static_cast<int32_t>(kMaxLevel)) {
            level = from = to = static_cast<uint32_t>(cur);
        }
        opd2404_backlight_service_stats[7] = cur;

        uint32_t control = 1u;
        PE_parse_boot_argn("backlight-control", &control, sizeof(control));
        bool impersonated = false;
        if (control == 1u && impersonate()) {
            setProperty("NativeSandboxGrantProcess", "WindowServer,corebrightnessd,backboardd");
            setProperty("backlight-control", true);
            static const uint8_t kForce = 1u;
            if (OSData *force = OSData::withBytes(&kForce, sizeof(kForce))) {
                setProperty("force-brightness-control", force);
                force->release();
            }
            impersonated = true;
        }
        publishCalibration();
        publishLevel(level);
        registerService();
        opd2404_backlight_service_stats[0] = impersonated ? 4 : 3;
        return true;
    }

    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (!dict) return kIOReturnBadArgument;

        uint32_t goal = level;
        uint32_t ms = 0;
        if (OSNumber *nits = OSDynamicCast(OSNumber, dict->getObject("brightness-nits"))) {
            const int32_t raw = static_cast<int32_t>(nits->unsigned32BitValue());
            opd2404_backlight_service_stats[4] = raw;
            goal = levelForNits(raw);
        } else if (OSNumber *brt = OSDynamicCast(OSNumber, dict->getObject("brightness"))) {
            OSNumber *fade = OSDynamicCast(OSNumber, dict->getObject("FadePeriod"));
            const int32_t requested = static_cast<int32_t>(brt->unsigned32BitValue());
            goal = requested < 0 ? 0u : (static_cast<uint32_t>(requested) > kMaxLevel ? kMaxLevel : static_cast<uint32_t>(requested));
            const uint64_t fadeMs = fade ? ((static_cast<uint64_t>(fade->unsigned32BitValue()) * 1000ULL) >> 16) : 0ULL;
            ms = fadeMs > 5000ULL ? 5000u : static_cast<uint32_t>(fadeMs);
        } else {
            return kIOReturnSuccess;
        }

        opd2404_backlight_service_stats[1] = opd2404_backlight_service_stats[1] + 1;
        opd2404_backlight_service_stats[2] = static_cast<int32_t>(goal);
        opd2404_backlight_service_stats[3] = static_cast<int32_t>(ms);
        __atomic_store_n(&gRequest, (1ULL << 63) | (static_cast<uint64_t>(goal) << 16) | ms, __ATOMIC_RELEASE);
        requestTimer->setTimeoutUS(1);
        publishLevel(goal);
        return kIOReturnSuccess;
    }
};

#if __has_feature(ptrauth_calls)
PadBacklightService::MetaClass PadBacklightService::gMetaClass;
const OSMetaClass * const PadBacklightService::metaClass = &PadBacklightService::gMetaClass;
const OSMetaClass * const PadBacklightService::superClass = &IOService::gMetaClass;
PadBacklightService::PadBacklightService(const OSMetaClass *meta) : IOService(meta) {}
PadBacklightService::~PadBacklightService() {}
const OSMetaClass *PadBacklightService::getMetaClass() const {
    return __atomic_load_n(&gImpersonating, __ATOMIC_ACQUIRE) && gAppleClass ? gAppleClass : &gMetaClass;
}
OSMetaClassConstructorInit(PadBacklightService, IOService, )
OSDefineDefaultStructors(PadBacklightService, IOService)
#else
OSDefineMetaClassAndStructors(PadBacklightService, IOService)
#endif

extern "C" void opd2404_backlight_service_start(void) {
    opd2404_backlight_service_stats[0] = 1;
    PadBacklightService *svc = OSTypeAlloc(PadBacklightService);
    if (!svc || !svc->init() || !svc->attach(IOService::getPlatform()) || !svc->startBacklightService()) {
        if (svc) svc->release();
        opd2404_backlight_service_stats[0] = -3;
        return;
    }
    svc->release();
}
