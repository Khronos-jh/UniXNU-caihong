// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native macOS IOHIDEventService thermal & power sensors backed by real SM8650
// TSENS (opd2404_thermal_now) and PM8550 PMIC GLINK (opd2404_battery_power_sample).
// Exposes standard Apple Silicon HID sensor usage pages:
//   - 0xFF00 / 0x0005 (Temperature, kIOHIDEventTypeTemperature = 15): SOC MTR Temp Sensor, GPU MTR Temp Sensor
//   - 0xFF08 / 0x0003 (Voltage,     kIOHIDEventTypePower       = 25): OPD2404 Battery Voltage
//   - 0xFF08 / 0x0002 (Current,     kIOHIDEventTypePower       = 25): OPD2404 Battery Current
#include "PadHidEventServiceAbi.h"
#include "PadThermal.h"

extern "C" {
extern volatile int32_t opd2404_thermal_now[PAD_THERMAL_GROUPS] __attribute__((weak_import));
void opd2404_thermal_sample(void) __attribute__((weak_import));
void opd2404_battery_power_sample(int32_t *outVoltageUv, int32_t *outCurrentUa) __attribute__((weak_import));
}

enum PadSensorKind : uint8_t {
    kPadSensorSocTemp = 0,
    kPadSensorGpuTemp = 1,
    kPadSensorBattVolt = 2,
    kPadSensorBattCurr = 3,
    kPadSensorCount = 4,
};

class PadSensorHid : public IOHIDEventService {
    OSDeclareDefaultStructors(PadSensorHid)
    PadSensorKind kind = kPadSensorSocTemp;
    uint32_t usagePage = 0xff00u;
    uint32_t usage = 5u;
    const char *productName = "SOC MTR Temp Sensor";
public:
    bool configure(PadSensorKind k, uint32_t page, uint32_t u, const char *name) {
        kind = k;
        usagePage = page;
        usage = u;
        productName = name;
        return true;
    }

    bool handleStart(IOService *provider) override {
        (void)provider;
        setProperty("Built-In", true);
        setProperty("PrimaryUsagePage", usagePage, 32u);
        setProperty("PrimaryUsage", usage, 32u);
        setProperty("Product", productName);
        setProperty("Transport", "SoC");
        return true;
    }

    OSString *getTransport() override { return OSDynamicCast(OSString, getProperty("Transport")); }
    OSString *getProduct() override { return OSDynamicCast(OSString, getProperty("Product")); }
    UInt32 getPrimaryUsagePage() override { return usagePage; }
    UInt32 getPrimaryUsage() override { return usage; }

    IOHIDEvent *copyEvent(IOHIDEventType type, IOHIDEvent *matching, IOOptionBits options) override {
        (void)matching;
        (void)options;
        const uint64_t ts = mach_absolute_time();
        if (type == 15u /* kIOHIDEventTypeTemperature */ &&
            (kind == kPadSensorSocTemp || kind == kPadSensorGpuTemp)) {
            if (opd2404_thermal_sample) opd2404_thermal_sample();
            int32_t tempMc = 38000;
            if (&opd2404_thermal_now) {
                if (kind == kPadSensorGpuTemp) {
                    const int32_t t = __atomic_load_n(&opd2404_thermal_now[PAD_TG_GPU], __ATOMIC_RELAXED);
                    if (t > -40000 && t < 150000) tempMc = t;
                } else {
                    int32_t best = PAD_THERMAL_NONE;
                    for (unsigned g = 0; g <= PAD_TG_CPUSS; ++g) {
                        const int32_t t = __atomic_load_n(&opd2404_thermal_now[g], __ATOMIC_RELAXED);
                        if (t > -40000 && t < 150000 && t > best) best = t;
                    }
                    if (best > -40000) tempMc = best;
                }
            }
            const IOFixed fixedC = static_cast<IOFixed>((static_cast<int64_t>(tempMc) * 65536LL) / 1000LL);
            return IOHIDEvent::temperatureEvent(ts, fixedC, 0u);
        }
        if (type == 25u /* kIOHIDEventTypePower */ &&
            (kind == kPadSensorBattVolt || kind == kPadSensorBattCurr)) {
            int32_t uv = 0, ua = 0;
            if (opd2404_battery_power_sample) opd2404_battery_power_sample(&uv, &ua);
            if (kind == kPadSensorBattVolt) {
                const int64_t mv = (uv > 1000000 && uv < 20000000) ? (uv / 1000) : 3850;
                const int64_t fixedV = (mv * 65536LL) / 1000LL;
                return IOHIDEvent::powerEvent(ts, fixedV, 2u /* Voltage */, 0u, 0u);
            } else {
                const int64_t absUa = ua < 0 ? -static_cast<int64_t>(ua) : static_cast<int64_t>(ua);
                const int64_t ma = (absUa > 0 && absUa < 20000000) ? (absUa / 1000) : 500;
                const int64_t fixedA = (ma * 65536LL) / 1000LL;
                return IOHIDEvent::powerEvent(ts, fixedA, 1u /* Current */, 0u, 0u);
            }
        }
        return IOHIDEventService::copyEvent(type, matching, options);
    }
};
OSDefineMetaClassAndStructors(PadSensorHid, IOHIDEventService)

static PadSensorHid *padSensorHids[kPadSensorCount];

extern "C" void opd2404_sensor_hid_start(IOService *provider)
{
    if (!provider) return;
    if (__atomic_load_n(&padSensorHids[0], __ATOMIC_ACQUIRE)) return;
    struct Spec { PadSensorKind k; uint32_t page; uint32_t usage; const char *name; };
    static const Spec specs[kPadSensorCount] = {
        {kPadSensorSocTemp,  0xff00u, 5u, "SOC MTR Temp Sensor"},
        {kPadSensorGpuTemp,  0xff00u, 5u, "GPU MTR Temp Sensor"},
        {kPadSensorBattVolt, 0xff08u, 3u, "OPD2404 Battery Voltage"},
        {kPadSensorBattCurr, 0xff08u, 2u, "OPD2404 Battery Current"},
    };
    for (unsigned i = 0; i < kPadSensorCount; ++i) {
        auto *s = new PadSensorHid;
        if (!s) continue;
        s->configure(specs[i].k, specs[i].page, specs[i].usage, specs[i].name);
        const bool attached = s->init() && s->attach(provider);
        if (attached && s->start(provider)) {
            __atomic_store_n(&padSensorHids[i], s, __ATOMIC_RELEASE);
        } else {
            if (attached) s->detach(provider);
            s->release();
        }
    }
}
