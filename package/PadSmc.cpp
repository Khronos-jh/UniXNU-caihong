// SPDX-License-Identifier: BSD-2-Clause-Patent
// macOS 26C5035r libSMC read interface for the caihong PMIC GLINK gauge.
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <stddef.h>
#include "PadBattery.h"

extern "C" volatile int32_t opd2404_thermal_now[8] __attribute__((weak_import));

namespace {
constexpr uint32_t code(const char (&s)[5]) {
    return uint32_t(s[0]) << 24 | uint32_t(s[1]) << 16 | uint32_t(s[2]) << 8 | uint32_t(s[3]);
}
struct Key { uint32_t name, type; uint8_t size, attributes; };
constexpr Key keys[] = {
    {code("#KEY"), code("ui32"), 4, 0x80},
    {code("RPlt"), code("ch8*"), 8, 0x80},
    {code("B0AV"), code("ui16"), 2, 0x84},
    {code("B0AC"), code("si16"), 2, 0x84},
    {code("B0FC"), code("ui16"), 2, 0x84},
    {code("B0RM"), code("ui16"), 2, 0x84},
    {code("B0CT"), code("ui16"), 2, 0x84},
    {code("TB0T"), code("sp78"), 2, 0x84},
    {code("TPCD"), code("sp78"), 2, 0x84},
    {code("TG0D"), code("sp78"), 2, 0x84},
    {code("mTPL"), code("ui8 "), 1, 0x84},
    {code("MSPS"), code("ui16"), 2, 0x80},
    {code("MSC0"), code("ui8 "), 1, 0x80},
    {code("SLP0"), code("ui8 "), 1, 0x80},
    {code("SLPS"), code("ui8 "), 1, 0x80},
    {code("CHCE"), code("flag"), 1, 0x80},
};
constexpr unsigned keyCount = sizeof(keys) / sizeof(keys[0]);
// A completed board poll publishes the whole snapshot at once. Millivolts in
// the low half, charger present in bit 16, valid snapshot in bit 17.
uint32_t gauge;
int32_t gaugeCurrentMa;
uint32_t gaugeFullMah;
uint32_t gaugeRemMah;
int32_t gaugeTempDeciC;
uint32_t smcUnknownCount;
uint32_t smcUnknownKeys[8];
uint32_t smcUnknownHead;

void recordUnknownSmcKey(uint32_t name) {
    const uint32_t count = __atomic_fetch_add(&smcUnknownCount, 1u, __ATOMIC_RELAXED);
    for (unsigned i = 0; i < 8u; ++i) {
        if (__atomic_load_n(&smcUnknownKeys[i], __ATOMIC_RELAXED) == name) return;
    }
    const uint32_t slot = __atomic_fetch_add(&smcUnknownHead, 1u, __ATOMIC_RELAXED) & 7u;
    __atomic_store_n(&smcUnknownKeys[slot], name, __ATOMIC_RELAXED);
    (void)count;
}

struct Message {
    uint32_t key;
    uint8_t reserved[24];
    uint32_t size, type;
    uint8_t attributes, padding[3], result, status, command, pad;
    uint32_t index;
    uint8_t bytes[120];
};
static_assert(sizeof(Message) == 168 && offsetof(Message, bytes) == 48 &&
              offsetof(Message, result) == 40 && offsetof(Message, command) == 42);
}

class AppleSMC : public IOService {
    OSDeclareDefaultStructors(AppleSMC)
};
OSDefineMetaClassAndStructors(AppleSMC, IOService)

class AppleSMCClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleSMCClient)
    static IOReturn session(OSObject *, void *, IOExternalMethodArguments *) { return kIOReturnSuccess; }
    static IOReturn readGauge(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!args->structureInput || !args->structureOutput) return kIOReturnBadArgument;
        const auto *in = static_cast<const Message *>(args->structureInput);
        const uint32_t name = in->key, index = in->index, size = in->size;
        const uint8_t cmd = in->command;
        auto *out = static_cast<Message *>(args->structureOutput);
        bzero(out, sizeof(*out));
        if (cmd == 8) {
            if (index < keyCount) out->key = keys[index].name;
            else out->result = 0xb8; // Key not found, including end of enumeration.
            return kIOReturnSuccess;
        }
        if (cmd != 5 && cmd != 9) return kIOReturnUnsupported;
        for (const Key &key : keys) {
            if (key.name != name) continue;
            out->key = name;
            out->size = key.size;
            out->type = key.type;
            out->attributes = key.attributes;
            if (cmd == 9) return kIOReturnSuccess;
            if (size != key.size) return kIOReturnBadArgument;
            const uint32_t value = __atomic_load_n(&gauge, __ATOMIC_ACQUIRE);
            if (name == code("#KEY")) out->bytes[3] = keyCount;
            else if (name == code("RPlt")) {
                out->bytes[0] = 'j'; out->bytes[1] = '4'; out->bytes[2] = '1'; out->bytes[3] = '3';
            } else if (name == code("MSPS") || name == code("MSC0") || name == code("SLP0") || name == code("SLPS")) {
                // Already zero-initialized
            } else if (name == code("TPCD") || name == code("TG0D")) {
                const unsigned idx = (name == code("TPCD")) ? 4u : 5u; // cpuss or gpu in milli-C
                int32_t mc = (&opd2404_thermal_now) ? __atomic_load_n(&opd2404_thermal_now[idx], __ATOMIC_ACQUIRE) : 45000;
                if (mc < -40000 || mc > 125000) mc = 45000;
                const int16_t sp78 = int16_t((mc * 256) / 1000);
                out->bytes[0] = uint8_t(uint16_t(sp78) >> 8);
                out->bytes[1] = uint8_t(uint16_t(sp78));
            } else if (name == code("mTPL")) {
                int32_t maxMc = 0;
                if (&opd2404_thermal_now) {
                    for (unsigned i = 0; i < 6u; ++i) {
                        const int32_t mc = __atomic_load_n(&opd2404_thermal_now[i], __ATOMIC_ACQUIRE);
                        if (mc > maxMc && mc <= 125000) maxMc = mc;
                    }
                }
                out->bytes[0] = maxMc >= 95000 ? 3u : (maxMc >= 85000 ? 2u : (maxMc >= 75000 ? 1u : 0u));
            } else if (!(value & (1u << 17))) return kIOReturnNotReady;
            else if (name == code("CHCE")) out->bytes[0] = (value >> 16) & 1;
            else if (name == code("B0AV")) {
                if (value & 0xffff) {
                    out->bytes[0] = uint8_t(value);
                    out->bytes[1] = uint8_t(value >> 8);
                } else out->result = 0xb8;
            } else if (name == code("B0AC")) {
                const int16_t ma = int16_t(__atomic_load_n(&gaugeCurrentMa, __ATOMIC_RELAXED));
                out->bytes[0] = uint8_t(uint16_t(ma));
                out->bytes[1] = uint8_t(uint16_t(ma) >> 8);
            } else if (name == code("B0FC")) {
                const uint16_t mah = uint16_t(__atomic_load_n(&gaugeFullMah, __ATOMIC_RELAXED));
                out->bytes[0] = uint8_t(mah);
                out->bytes[1] = uint8_t(mah >> 8);
            } else if (name == code("B0RM")) {
                const uint16_t mah = uint16_t(__atomic_load_n(&gaugeRemMah, __ATOMIC_RELAXED));
                out->bytes[0] = uint8_t(mah);
                out->bytes[1] = uint8_t(mah >> 8);
            } else if (name == code("B0CT")) {
                out->bytes[0] = 1u;
                out->bytes[1] = 0u;
            } else if (name == code("TB0T")) {
                // PMIC GLINK reports battery temperature in centi-degrees C (e.g. 2300 = 23.00 C).
                const int32_t centiC = __atomic_load_n(&gaugeTempDeciC, __ATOMIC_RELAXED);
                const int16_t sp78 = int16_t((centiC * 256) / 100);
                out->bytes[0] = uint8_t(uint16_t(sp78) >> 8);
                out->bytes[1] = uint8_t(uint16_t(sp78));
            } else out->result = 0xb8;
            return kIOReturnSuccess;
        }
        recordUnknownSmcKey(name);
        out->result = 0xb8;
        return kIOReturnSuccess;
    }
public:
    bool initWithTask(task_t task, void *security, UInt32 type) override {
        if (type != 0) return false;
        const OSObject *access = copyClientEntitlement(task, "com.apple.private.applesmc.user-access");
        const bool allowed = access == kOSBooleanTrue;
        OSSafeReleaseNULL(access);
        return (allowed || clientHasPrivilege(task, kIOClientPrivilegeAdministrator) == kIOReturnSuccess)
            && IOUserClient::initWithTask(task, security, type);
    }
    bool start(IOService *provider) override {
        if (!OSDynamicCast(AppleSMC, provider) || !IOUserClient::start(provider)) return false;
        setProperty(kIOUserClientDefaultLockingKey, kOSBooleanTrue);
        return true;
    }
    IOReturn clientClose() override { terminate(); return kIOReturnSuccess; }
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *, OSObject *, void *) override {
        static const IOExternalMethodDispatch methods[] = {
            {session, 0, 0, 0, 0}, {session, 0, 0, 0, 0},
            {readGauge, 0, sizeof(Message), 0, sizeof(Message)},
        };
        if (selector >= sizeof(methods) / sizeof(methods[0])) return kIOReturnUnsupported;
        return IOUserClient::externalMethod(selector, args,
            const_cast<IOExternalMethodDispatch *>(&methods[selector]), this, nullptr);
    }
};
OSDefineMetaClassAndStructors(AppleSMCClient, IOUserClient)

extern kmod_info_t g_kernel_kmod_info;
extern "C" void pad_smc_class_init() __asm__("__GLOBAL__sub_I_PadSmc.cpp");

// The stock consumer opens the service once, when its metrics agent is
// constructed. Publish its finite key table before the first GLINK round trip.
void opd2404_smc_publish() {
    static bool registered, skip;
    static AppleSMC *service;
    if (service || skip) return;
    if (!registered) {
        const OSSymbol *key = OSSymbol::withCString("AppleSMC");
        const OSSymbol *clientKey = OSSymbol::withCString("AppleSMCClient");
        if (!key || !clientKey) {
            OSSafeReleaseNULL(key);
            OSSafeReleaseNULL(clientKey);
            return;
        }
        skip = OSMetaClass::getMetaClassWithName(key) != nullptr ||
               OSMetaClass::getMetaClassWithName(clientKey) != nullptr;
        key->release();
        clientKey->release();
        if (skip) return;
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (!handle) return;
        pad_smc_class_init();
        if (OSMetaClass::postModLoad(handle)) { skip = true; return; }
        registered = true;
    }
    auto *source = new AppleSMC;
    if (!source) return;
    if (!source->init() || !source->setProperty("IOUserClientClass", "AppleSMCClient") ||
        !source->attach(IOService::getPlatform())) { source->release(); return; }
    service = source;
    source->registerService();
}

void opd2404_smc_update(const PadBatteryReading &r) {
    unsigned mv = unsigned(r.value[Voltage]) / 1000;
    if (!r.value[Present] || mv > 65535) mv = 0;
    int32_t ma = r.value[Current] / 1000;
    if (ma < -32768) ma = -32768;
    if (ma > 32767) ma = 32767;
    uint32_t fullMah = r.value[Full] > 0 ? uint32_t(r.value[Full] / 1000) : 9510u;
    if (fullMah > 65535u) fullMah = 65535u;
    uint32_t remMah = r.value[Charge] > 0 ? uint32_t(r.value[Charge] / 1000) : 0u;
    if (remMah > 65535u) remMah = 65535u;
    __atomic_store_n(&gaugeCurrentMa, ma, __ATOMIC_RELAXED);
    __atomic_store_n(&gaugeFullMah, fullMah, __ATOMIC_RELAXED);
    __atomic_store_n(&gaugeRemMah, remMah, __ATOMIC_RELAXED);
    __atomic_store_n(&gaugeTempDeciC, r.value[Temperature], __ATOMIC_RELAXED);
    uint32_t snapshot = (1u << 17) | (uint32_t(r.value[Online]) << 16) | mv;
    __atomic_store_n(&gauge, snapshot, __ATOMIC_RELEASE);
    opd2404_smc_publish();
}

extern "C" unsigned opd2404_smc_report(char *out, size_t room) {
    const uint32_t v = __atomic_load_n(&gauge, __ATOMIC_ACQUIRE);
    const uint32_t unk = __atomic_load_n(&smcUnknownCount, __ATOMIC_RELAXED);
    char klist[64] = "";
    size_t kpos = 0;
    for (unsigned i = 0; i < 8u && kpos + 6 < sizeof(klist); ++i) {
        const uint32_t k = __atomic_load_n(&smcUnknownKeys[i], __ATOMIC_RELAXED);
        if (!k) continue;
        if (kpos) klist[kpos++] = ',';
        klist[kpos++] = char((k >> 24) & 0xffu);
        klist[kpos++] = char((k >> 16) & 0xffu);
        klist[kpos++] = char((k >> 8) & 0xffu);
        klist[kpos++] = char(k & 0xffu);
        klist[kpos] = '\0';
    }
    const int32_t centiC = __atomic_load_n(&gaugeTempDeciC, __ATOMIC_RELAXED);
    const int32_t absCenti = centiC < 0 ? -centiC : centiC;
    int n = snprintf(
        out, room,
        "OPD2404 smc: keys=%u valid=%u chce=%u b0av=%umV b0ac=%dmA b0fc=%umAh b0rm=%umAh tb0t=%d.%02dC unk_cnt=%u unk=[%s]\n",
        keyCount, (v >> 17) & 1u, (v >> 16) & 1u, v & 0xffffu,
        __atomic_load_n(&gaugeCurrentMa, __ATOMIC_RELAXED),
        __atomic_load_n(&gaugeFullMah, __ATOMIC_RELAXED),
        __atomic_load_n(&gaugeRemMah, __ATOMIC_RELAXED),
        centiC / 100, absCenti % 100,
        unk, klist);
    return n > 0 && static_cast<size_t>(n) < room ? static_cast<unsigned>(n) : 0u;
}
