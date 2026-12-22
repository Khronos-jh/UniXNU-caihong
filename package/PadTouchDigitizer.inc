// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2404 NT36532 native built-in Direct Touch IOHIDDevice for macOS 27.
// Publishes physical surface dimensions (250.0 x 177.0 mm), per-contact Width/Height
// (matching 0.1 mm physical units so AppleUserHIDEventDriver computes Major/MinorRadius),
// Relative Scan Time, and the internal display's displayUUID (matching IOMFBUUID) so
// SkyLight's WSHIDDisplayEventListener sets DisplaySupportsTouch=YES and AppKit's
// NSScreen.mainScreen.touchCapabilities reports native Direct Touch support.
#include <IOKit/IODeviceTreeSupport.h>
#include <kern/clock.h>
#include <libkern/c++/OSData.h>

extern "C" {
extern volatile int native_touch_ws[12];
}

static bool opd2404_builtin_display_uuid(char out[37])
{
    if (!out) return false;
    // Prefer the live NativeLegacyDisplay's published IOMFBUUID if already registered.
    if (auto *matching = IOService::serviceMatching("NativeLegacyDisplay")) {
        if (IOService *display = IOService::waitForMatchingService(matching, 100000000ULL)) {
            if (OSObject *prop = display->copyProperty("IOMFBUUID")) {
                if (auto *str = OSDynamicCast(OSString, prop)) {
                    if (str->getLength() == 36) {
                        memcpy(out, str->getCStringNoCopy(), 37);
                        prop->release();
                        display->release();
                        matching->release();
                        return true;
                    }
                }
                prop->release();
            }
            display->release();
        }
        matching->release();
    }
    // Fallback: identical deterministic container UUID from /chosen/unique-chip-id
    // (matches GopFramebuffer/NativeLegacyDisplay.cpp containerID() byte-for-byte).
    uint64_t seed = 0;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        if (auto *id = OSDynamicCast(OSData, chosen->getProperty("unique-chip-id"))) {
            if (id->getLength() >= sizeof(seed))
                memcpy(&seed, id->getBytesNoCopy(), sizeof(seed));
        }
        chosen->release();
    }
    static const char label[] = "builtin-display-container";
    uint64_t h = 0xcbf29ce484222325ull;
    for (unsigned i = 0; i < 8; ++i)
        h = (h ^ ((seed >> (8 * i)) & 0xff)) * 0x100000001b3ull;
    uint8_t u[16];
    for (unsigned half = 0; half < 2; ++half) {
        for (const char *c = label; *c; ++c)
            h = (h ^ static_cast<uint8_t>(*c)) * 0x100000001b3ull;
        h = (h ^ half) * 0x100000001b3ull;
        for (unsigned i = 0; i < 8; ++i)
            u[half * 8 + i] = static_cast<uint8_t>(h >> (8 * i));
    }
    u[6] = static_cast<uint8_t>((u[6] & 0x0f) | 0x50);
    u[8] = static_cast<uint8_t>((u[8] & 0x3f) | 0x80);
    snprintf(out, 37,
             "%02X%02X%02X%02X-%02X%02X-%02X%02X-%02X%02X-%02X%02X%02X%02X%02X%02X",
             u[0], u[1], u[2], u[3], u[4], u[5], u[6], u[7],
             u[8], u[9], u[10], u[11], u[12], u[13], u[14], u[15]);
    return true;
}

// Report 3 (84 bytes): 10 Finger logical collections (8 bytes each) + Contact Count (1) + Scan Time (2).
// Physical dimensions from OPD2404 stock panel DTS: 250.0 x 177.0 mm (Unit=0x11 cm, UnitExponent=-2 => 0.1 mm).
// Width (0x48) and Height (0x49) share the exact same 0.1 mm physical scale (0..25.5 mm) so
// IOUserHIDEventDriver::createEventForDigitizerCollection derives accurate MajorRadius and MinorRadius.
#define PAD_TOUCH_FINGER_DESC \
    0x05,0x0d, 0x09,0x22, 0xa1,0x02,                                    /* Digitizers/Finger Logical */ \
    0x09,0x42, 0x09,0x47, 0x09,0x32,                                    /* TipSwitch, Confidence, InRange */ \
    0x15,0x00, 0x25,0x01, 0x75,0x01, 0x95,0x03, 0x81,0x02,              /* 3 x 1-bit flags */ \
    0x75,0x05, 0x95,0x01, 0x81,0x03,                                    /* 5-bit padding */ \
    0x09,0x51, 0x75,0x08, 0x95,0x01, 0x15,0x00, 0x26,0xff,0x00, 0x81,0x02, /* Contact Identifier 0..255 */ \
    0x05,0x01, 0x55,0x0e, 0x65,0x11,                                    /* GenericDesktop, Exp -2 (0.1mm), cm */ \
    0x09,0x30, 0x15,0x00, 0x26,0x2f,0x75, 0x35,0x00, 0x46,0xc4,0x09,    /* X logical 0..29999, physical 0..2500 (250.0mm) */ \
    0x75,0x10, 0x95,0x01, 0x81,0x02,                                    \
    0x09,0x31, 0x26,0xcf,0x52, 0x46,0xea,0x06, 0x81,0x02,               /* Y logical 0..21199, physical 0..1770 (177.0mm) */ \
    0x05,0x0d, 0x09,0x48, 0x09,0x49,                                    /* Digitizers: Width, Height */ \
    0x15,0x00, 0x26,0xff,0x00, 0x35,0x00, 0x46,0xff,0x00,               /* logical & physical 0..255 (0..25.5mm) */ \
    0x75,0x08, 0x95,0x02, 0x81,0x02,                                    \
    0x55,0x00, 0x65,0x00, 0x35,0x00, 0x45,0x00,                         /* reset unit & physical globals */ \
    0xc0,

class PadTouchDigitizer : public IOHIDDevice {
    OSDeclareDefaultStructors(PadTouchDigitizer)
    static constexpr unsigned kFingers = 10;
    static constexpr unsigned kFingerBytes = 8;
    static constexpr unsigned kReportBytes = 1 + kFingers * kFingerBytes + 1 + 2; // 84 bytes
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *timer = nullptr;
    uint32_t lastSeq = 0;
    int prevIds[kFingers] = {-1,-1,-1,-1,-1,-1,-1,-1,-1,-1};
    uint16_t prevX[kFingers]{};
    uint16_t prevY[kFingers]{};
    uint8_t prevW[kFingers]{};

    static uint16_t clampCoord(int value, uint16_t maximum) {
        if (value < 0) return 0;
        if (static_cast<unsigned>(value) > maximum) return maximum;
        return static_cast<uint16_t>(value);
    }

    static uint8_t clampWidth(int value) {
        if (value <= 0) return 80;
        if (value > 255) return 255;
        return static_cast<uint8_t>(value);
    }

    static void touchNotify(void *context) {
        auto *self = static_cast<PadTouchDigitizer *>(context);
        if (self && self->loop)
            self->loop->runAction(&PadTouchDigitizer::touchAction, self);
    }

    static IOReturn touchAction(OSObject *owner, void *, void *, void *, void *) {
        auto *self = OSDynamicCast(PadTouchDigitizer, owner);
        if (!self) return kIOReturnSuccess;
        self->touchSend();
        return kIOReturnSuccess;
    }

    void touchSend() {
        const uint32_t before = native_touch_seq;
        if ((before & 1u) || before == lastSeq) return;
        __asm__ volatile("dmb ish" ::: "memory");
        unsigned count = native_touch_count;
        if (count > kFingers) count = kFingers;
        int ids[kFingers], xs[kFingers], ys[kFingers], ws[kFingers];
        for (unsigned i = 0; i < count; ++i) {
            ids[i] = native_touch_ids[i];
            xs[i] = native_touch_xs[i];
            ys[i] = native_touch_ys[i];
            ws[i] = native_touch_ws[i];
        }
        __asm__ volatile("dmb ish" ::: "memory");
        if (native_touch_seq != before) return;
        lastSeq = before;

        uint8_t report[kReportBytes]{};
        report[0] = 3;
        unsigned slot = 0;
        int nextIds[kFingers];
        uint16_t nextX[kFingers], nextY[kFingers];
        uint8_t nextW[kFingers];

        for (unsigned i = 0; i < count && slot < kFingers; ++i, ++slot) {
            const uint16_t x = clampCoord(xs[i], 29999);
            const uint16_t y = clampCoord(ys[i], 21199);
            const uint8_t w = clampWidth(ws[i]);
            uint8_t *f = report + 1 + slot * kFingerBytes;
            f[0] = 0x07; // TipSwitch=1, Confidence=1, InRange=1
            f[1] = static_cast<uint8_t>(ids[i] & 0xff);
            f[2] = static_cast<uint8_t>(x & 0xff);
            f[3] = static_cast<uint8_t>(x >> 8);
            f[4] = static_cast<uint8_t>(y & 0xff);
            f[5] = static_cast<uint8_t>(y >> 8);
            f[6] = w;
            f[7] = w;
            nextIds[slot] = ids[i];
            nextX[slot] = x;
            nextY[slot] = y;
            nextW[slot] = w;
        }
        const unsigned downCount = slot;
        if (downCount >= 2)
            edge::native_touch_hid_multi[0] = edge::native_touch_hid_multi[0] + 1;
        if (downCount > edge::native_touch_hid_multi[1])
            edge::native_touch_hid_multi[1] = downCount;

        // Explicit tip-up + range-out (Confidence=1, TipSwitch=0, InRange=0) for lifted fingers.
        for (unsigned j = 0; j < kFingers; ++j) {
            const int id = prevIds[j];
            if (id < 0) continue;
            bool kept = false;
            for (unsigned i = 0; i < downCount && !kept; ++i)
                kept = (ids[i] & 0xff) == (id & 0xff);
            if (kept || slot >= kFingers) continue;
            uint8_t *f = report + 1 + slot * kFingerBytes;
            f[0] = 0x02; // TipSwitch=0, Confidence=1, InRange=0
            f[1] = static_cast<uint8_t>(id & 0xff);
            f[2] = static_cast<uint8_t>(prevX[j] & 0xff);
            f[3] = static_cast<uint8_t>(prevX[j] >> 8);
            f[4] = static_cast<uint8_t>(prevY[j] & 0xff);
            f[5] = static_cast<uint8_t>(prevY[j] >> 8);
            f[6] = prevW[j];
            f[7] = prevW[j];
            ++slot;
            edge::native_touch_hid_multi[2] = edge::native_touch_hid_multi[2] + 1;
        }
        for (unsigned j = 0; j < kFingers; ++j) {
            prevIds[j] = j < downCount ? nextIds[j] : -1;
            if (j < downCount) {
                prevX[j] = nextX[j];
                prevY[j] = nextY[j];
                prevW[j] = nextW[j];
            }
        }
        if (!slot) return;

        report[1 + kFingers * kFingerBytes] = static_cast<uint8_t>(slot);
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        const uint16_t scanTime = static_cast<uint16_t>((ns / 100000ULL) & 0xffffu);
        report[1 + kFingers * kFingerBytes + 1] = static_cast<uint8_t>(scanTime & 0xff);
        report[1 + kFingers * kFingerBytes + 2] = static_cast<uint8_t>(scanTime >> 8);

        IOBufferMemoryDescriptor *buffer = IOBufferMemoryDescriptor::withBytes(report, sizeof(report), kIODirectionNone);
        const IOReturn result = buffer ? handleReport(buffer, kIOHIDReportTypeInput, 0) : kIOReturnNoMemory;
        OSSafeReleaseNULL(buffer);
        native_hid_input_observed(6, result);
        native_touch_hid_reports = native_touch_hid_reports + 1;
    }

    static void tick(OSObject *owner, IOTimerEventSource *source) {
        auto *self = OSDynamicCast(PadTouchDigitizer, owner);
        if (!self) return;
        native_hid_live_checkpoint(self);
        source->setTimeoutMS(1000);
    }

public:
    IOWorkLoop *getWorkLoop() const override { return loop; }
    OSString *newTransportString() const override { return OSString::withCString("SPI"); }
    OSString *newProductString() const override { return OSString::withCString("OPD2404 NT36532"); }

    IOReturn newReportDescriptor(IOMemoryDescriptor **out) const override {
        if (!out) return kIOReturnBadArgument;
        static const uint8_t bytes[] = {
            0x05,0x0d, 0x09,0x04, 0xa1,0x01, 0x85,0x03, // Digitizers/Touch Screen, report 3
            PAD_TOUCH_FINGER_DESC PAD_TOUCH_FINGER_DESC PAD_TOUCH_FINGER_DESC PAD_TOUCH_FINGER_DESC PAD_TOUCH_FINGER_DESC
            PAD_TOUCH_FINGER_DESC PAD_TOUCH_FINGER_DESC PAD_TOUCH_FINGER_DESC PAD_TOUCH_FINGER_DESC PAD_TOUCH_FINGER_DESC
            0x05,0x0d,
            0x09,0x54, 0x15,0x00, 0x25,0x0a, 0x75,0x08, 0x95,0x01, 0x81,0x02, // Contact Count 0..10
            0x09,0x56, 0x66,0x01,0x10, 0x55,0x0c,                             // Relative Scan Time (100 us)
            0x15,0x00, 0x27,0xff,0xff,0x00,0x00, 0x75,0x10, 0x95,0x01, 0x81,0x02,
            0x55,0x00, 0x65,0x00,
            0xc0
        };
        *out = IOBufferMemoryDescriptor::withBytes(bytes, sizeof(bytes), kIODirectionNone);
        return *out ? kIOReturnSuccess : kIOReturnNoMemory;
    }

    bool start(IOService *provider) override {
        loop = IOWorkLoop::workLoop();
        if (!loop) return false;
        if (!setProperty("HIDDefaultBehavior", true) ||
            !setProperty("Built-In", true) ||
            !setProperty("DisplayIntegrated", true) ||
            !setProperty("DigitizerCollectionDispatch", true)) {
            return false;
        }
        char uuid[37]{};
        if (opd2404_builtin_display_uuid(uuid)) {
            setProperty("displayUUID", uuid);
        }
        if (!IOHIDDevice::start(provider)) return false;
        timer = IOTimerEventSource::timerEventSource(this, tick);
        if (!timer || loop->addEventSource(timer) != kIOReturnSuccess) {
            OSSafeReleaseNULL(timer);
            IOHIDDevice::stop(provider);
            return false;
        }
        if (&native_touch_set_sink)
            native_touch_set_sink(&PadTouchDigitizer::touchNotify, this);
        native_hid_input_observed(2, 0);
        timer->setTimeoutMS(1000);
        return true;
    }

    void stop(IOService *provider) override {
        if (&native_touch_set_sink)
            native_touch_set_sink(nullptr, nullptr);
        if (timer) {
            timer->cancelTimeout();
            loop->removeEventSource(timer);
            OSSafeReleaseNULL(timer);
        }
        IOHIDDevice::stop(provider);
    }

    void free() override {
        OSSafeReleaseNULL(loop);
        IOHIDDevice::free();
    }
};
OSDefineMetaClassAndStructors(PadTouchDigitizer, IOHIDDevice)

extern "C" IOService *opd2404_touch_digitizer_allocate(void)
{
    return new PadTouchDigitizer;
}
