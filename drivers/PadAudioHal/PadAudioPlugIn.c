// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2404 CoreAudio HAL AudioServerPlugIn:
//   - Device 2 ("Speaker"): stereo 48 kHz onboard 6-speaker output + stereo 48 kHz dual-mic (AMIC1+AMIC3) WCD939x input
//   - Device 6 ("DisplayPort Audio" / EDID monitor name): dynamic stereo 48 kHz DisplayPort external audio output
//   - Device 9 ("External Headphones"): dynamic stereo 48 kHz USB-C analog headset (WCD939x RX + WCD-USBSS) output
#include <CoreAudio/AudioServerPlugIn.h>
#include <TargetConditionals.h>
#include <CoreFoundation/CoreFoundation.h>
#include <dlfcn.h>
#if __has_feature(ptrauth_calls)
#include <ptrauth.h>
#endif
#include <IOKit/IOKitLib.h>
#include <mach/mach_time.h>
#include <mach/mach.h>
#include <mach/thread_policy.h>
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <sys/mman.h>
#include <math.h>
#include <stddef.h>
#include <pthread.h>
#include <stdatomic.h>
#include <string.h>
#include <unistd.h>
#include <os/log.h>
#include "PadAudioAbi.h"

enum {
    kPlugIn = kAudioObjectPlugInObject,
    kDevice = 2,
    kOutStream = 3,
    kInStream = 4,
    kVolume = 5,
    kDpDevice = 6,
    kDpOutStream = 7,
    kDpVolume = 8,
    kHphDevice = 9,
    kHphOutStream = 10,
    kHphVolume = 11,
    kMaxObject = 11,
};

#define kDeviceUID "ShengAudioDevice"
#define kModelUID "ShengAudioModel"
#define kDpDeviceUID "OPD2404DisplayPortAudio"
#define kDpModelUID "OPD2404DisplayPortModel"
#define kHphDeviceUID "OPD2404ExternalHeadphones"
#define kHphModelUID "OPD2404ExternalHeadphonesModel"
static const Float64 kRate = SHENG_AUDIO_RATE;
static const UInt32 kZeroPeriod = PAD_AUDIO_ZTS_PERIOD_FRAMES;

static uint64_t gZeroSeed, gDpZeroSeed, gHphZeroSeed;
static uint64_t gLocalAnchor[PadAudioClkCount];

static AudioServerPlugInHostRef gHost;
static pthread_mutex_t gLock = PTHREAD_MUTEX_INITIALIZER;
static atomic_uint gRefs = 1;
static io_connect_t gConnect;
static ShengAudioControl *gControl;
static PadAudioDpState *gDpCtl;
static PadAudioHphState *gHphCtl;
static PadAudioClockEntry *gClk;
static int16_t *gOut, *gIn, *gDpOut, *gHphOut;
static UInt32 gIoUsers, gDpIoUsers, gHphIoUsers;
static Float32 gVolume = 1.0f;
static Float32 gDpVolume = 1.0f;
static Float32 gHphVolume = 1.0f;
static Float64 gHostTicksPerFrame;
static atomic_int gDpAdvertised = 0;
static atomic_int gHphAdvertised = 0;
static atomic_uint gDpLastNameSeq = 0;
static int gWatchStarted = 0;

static UInt32 inChannels(void) {
    return (gControl && gControl->in_channels >= 1u && gControl->in_channels <= 2u)
               ? gControl->in_channels
               : PAD_AUDIO_IN_CHANNELS;
}

static int mapType(uint32_t type, void **out) {
    mach_vm_address_t address = 0;
    mach_vm_size_t size = 0;
    if (IOConnectMapMemory64(gConnect, type, mach_task_self(), &address, &size, kIOMapAnywhere) != kIOReturnSuccess) return -1;
    *out = (void *)(uintptr_t)address;
    return 0;
}

static int connectService(void) {
    if (gControl) return 0;
    io_service_t service = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(SHENG_AUDIO_CLASS));
    if (!service) return -1;
    kern_return_t kr = IOServiceOpen(service, mach_task_self(), 0, &gConnect);
    IOObjectRelease(service);
    if (kr != KERN_SUCCESS) return -1;
    void *control = NULL, *out = NULL, *in = NULL, *dpOut = NULL, *hphOut = NULL;
    if (mapType(ShengAudioMemoryControl, &control) ||
        mapType(ShengAudioMemoryOutput, &out) ||
        mapType(ShengAudioMemoryInput, &in)) {
        IOServiceClose(gConnect);
        gConnect = 0;
        return -1;
    }
    ShengAudioControl *c = control;
    if (c->magic != SHENG_AUDIO_MAGIC || c->version != SHENG_AUDIO_VERSION) {
        IOServiceClose(gConnect);
        gConnect = 0;
        return -1;
    }
    if (mapType(PadAudioMemoryDpOutput, &dpOut) == 0) {
        gDpOut = dpOut;
    }
    if (mapType(PadAudioMemoryHphOutput, &hphOut) == 0) {
        gHphOut = hphOut;
    }
    gOut = out;
    gIn = in;
    gControl = c;
    gDpCtl = (PadAudioDpState *)((uint8_t *)c + PAD_AUDIO_DP_OFFSET);
    gHphCtl = (PadAudioHphState *)((uint8_t *)c + PAD_AUDIO_HPH_OFFSET);
    gClk = (PadAudioClockEntry *)((uint8_t *)c + PAD_AUDIO_CLK_OFFSET);
    gHostTicksPerFrame = (Float64)c->ticks_per_frame_q32 / 4294967296.0;
    atomic_store(&gDpAdvertised, (gDpOut && (c->state & PadAudioDpAvailable)) ? 1 : 0);
    atomic_store(&gHphAdvertised, (gHphOut && (c->state & PadAudioHphAvailable)) ? 1 : 0);
    atomic_store(&gDpLastNameSeq, gDpCtl->dp_name_seq);
    ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
    diag->host_clock_result = -2;
    return 0;
}

static kern_return_t call(uint32_t selector) {
    return gConnect ? IOConnectCallScalarMethod(gConnect, selector, NULL, 0, NULL, NULL) : KERN_FAILURE;
}

static int dpAvailable(void) {
    return atomic_load(&gDpAdvertised) != 0;
}

static int hphAvailable(void) {
    return atomic_load(&gHphAdvertised) != 0;
}

static void *dpWatchThread(void *arg) {
    (void)arg;
    for (;;) {
        usleep(500000);
        pthread_mutex_lock(&gLock);
        if (!gControl) (void)connectService();
        const int nowAvail = (gControl && gDpOut && (gControl->state & PadAudioDpAvailable)) ? 1 : 0;
        const int nowHph = (gControl && gHphOut && (gControl->state & PadAudioHphAvailable)) ? 1 : 0;
        const uint32_t seq = gDpCtl ? gDpCtl->dp_name_seq : 0;
        const int prevAvail = atomic_exchange(&gDpAdvertised, nowAvail);
        const int prevHph = atomic_exchange(&gHphAdvertised, nowHph);
        const uint32_t prevSeq = atomic_exchange(&gDpLastNameSeq, seq);
        AudioServerPlugInHostRef host = gHost;
        pthread_mutex_unlock(&gLock);
        if (host && (nowAvail != prevAvail || nowHph != prevHph)) {
            AudioObjectPropertyAddress changed[2] = {
                {kAudioPlugInPropertyDeviceList, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
                {kAudioObjectPropertyOwnedObjects, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
            };
            host->PropertiesChanged(host, kPlugIn, 2, changed);
        } else if (host && nowAvail && seq != prevSeq) {
            AudioObjectPropertyAddress changed[1] = {
                {kAudioObjectPropertyName, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
            };
            host->PropertiesChanged(host, kDpDevice, 1, changed);
        }
    }
    return NULL;
}

static AudioStreamBasicDescription format(UInt32 channels) {
    AudioStreamBasicDescription f = {0};
    f.mSampleRate = kRate;
    f.mFormatID = kAudioFormatLinearPCM;
    f.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagsNativeEndian | kAudioFormatFlagIsPacked;
    f.mBytesPerPacket = 4 * channels;
    f.mFramesPerPacket = 1;
    f.mBytesPerFrame = 4 * channels;
    f.mChannelsPerFrame = channels;
    f.mBitsPerChannel = 32;
    return f;
}

#define REPLY(type, value) do { if (inDataSize < sizeof(type)) return kAudioHardwareBadPropertySizeError; *(type *)outData = (value); *outDataSize = sizeof(type); return 0; } while (0)
#define REPLY_STR(text) REPLY(CFStringRef, CFSTR(text))
static UInt32 latencyFrames(AudioObjectPropertyScope scope) {
    if (scope == kAudioObjectPropertyScopeInput) {
        return 2u * SHENG_AUDIO_PERIOD_FRAMES;
    }
    return PAD_AUDIO_OUT_LATENCY_FRAMES;
}

static HRESULT QueryInterface(void *self, REFIID uuid, LPVOID *out);
static ULONG AddRef(void *self) { (void)self; return atomic_fetch_add(&gRefs, 1) + 1; }
static ULONG Release(void *self) { (void)self; UInt32 r = atomic_load(&gRefs); if (r) r = atomic_fetch_sub(&gRefs, 1) - 1; return r; }

static void keepImageResident(void) {
    Dl_info info;
    if (!dladdr((const void *)&keepImageResident, &info) || !info.dli_fbase) return;
    const struct mach_header_64 *header = info.dli_fbase;
    if (header->magic != MH_MAGIC_64) return;
    intptr_t slide = 0;
    const struct load_command *command = (const struct load_command *)(header + 1);
    const struct load_command *first = command;
    for (uint32_t i = 0; i < header->ncmds; ++i, command = (const struct load_command *)((const uint8_t *)command + command->cmdsize)) {
        const struct segment_command_64 *segment = (const struct segment_command_64 *)command;
        if (command->cmd == LC_SEGMENT_64 && !strcmp(segment->segname, "__TEXT")) slide = (intptr_t)header - (intptr_t)segment->vmaddr;
    }
    command = first;
    for (uint32_t i = 0; i < header->ncmds; ++i, command = (const struct load_command *)((const uint8_t *)command + command->cmdsize)) {
        const struct segment_command_64 *segment = (const struct segment_command_64 *)command;
        if (command->cmd != LC_SEGMENT_64 || !segment->vmsize || !strcmp(segment->segname, "__LINKEDIT")) continue;
        (void)mlock((const void *)(uintptr_t)(segment->vmaddr + (uint64_t)slide), (size_t)segment->vmsize);
    }
}

static OSStatus Initialize(AudioServerPlugInDriverRef d, AudioServerPlugInHostRef host) {
    keepImageResident();
    (void)d;
    gHost = host;
    pthread_mutex_lock(&gLock);
    const int connected = connectService();
    if (!gWatchStarted) {
        pthread_t th;
        if (pthread_create(&th, NULL, dpWatchThread, NULL) == 0) {
            pthread_detach(th);
            gWatchStarted = 1;
        }
    }
    pthread_mutex_unlock(&gLock);
    os_log_error(OS_LOG_DEFAULT, "OPD2404Audio: loaded, service %{public}s (dp=%d)",
                 connected ? "not connected" : "connected", dpAvailable());
    if (gControl) {
        ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
        diag->loads += 1;
        diag->volume_milli = (UInt32)(gVolume * 1000.0f);
        if (gDpCtl) gDpCtl->dp_volume_milli = (UInt32)(gDpVolume * 1000.0f);
        if (gHphCtl) gHphCtl->hph_volume_milli = (UInt32)(gHphVolume * 1000.0f);
    }
    return 0;
}

static OSStatus CreateDevice(AudioServerPlugInDriverRef d, CFDictionaryRef desc, const AudioServerPlugInClientInfo *c, AudioObjectID *o) { (void)d; (void)desc; (void)c; (void)o; return kAudioHardwareUnsupportedOperationError; }
static OSStatus DestroyDevice(AudioServerPlugInDriverRef d, AudioObjectID o) { (void)d; (void)o; return kAudioHardwareUnsupportedOperationError; }
static OSStatus AddDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID o, const AudioServerPlugInClientInfo *c) { (void)d; (void)o; (void)c; return 0; }
static OSStatus RemoveDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID o, const AudioServerPlugInClientInfo *c) { (void)d; (void)o; (void)c; return 0; }
static OSStatus PerformDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID o, UInt64 a, void *i) { (void)d; (void)o; (void)a; (void)i; return 0; }
static OSStatus AbortDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID o, UInt64 a, void *i) { (void)d; (void)o; (void)a; (void)i; return 0; }

static Boolean HasProperty(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a);
static OSStatus GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                    UInt32 qs, const void *q, UInt32 *size);
static OSStatus GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs,
                                const void *q, UInt32 inDataSize, UInt32 *outDataSize, void *outData);

static void trace(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 kind, OSStatus r) {
    if (!gControl) return;
    ShengAudioTrace *tr = (ShengAudioTrace *)((uint8_t *)gControl + SHENG_AUDIO_TRACE_OFFSET);
    const UInt32 info = (UInt32)o << 24 | (a->mScope >> 24) << 16 | kind | (r ? 2u : 0u);
    const UInt32 n = tr->count < SHENG_AUDIO_TRACE_SLOTS ? tr->count : SHENG_AUDIO_TRACE_SLOTS;
    for (UInt32 i = 0; i < n; ++i) if (tr->entry[i][0] == a->mSelector && tr->entry[i][1] == info) return;
    if (n < SHENG_AUDIO_TRACE_SLOTS) { tr->entry[n][0] = a->mSelector; tr->entry[n][1] = info; tr->count = n + 1; }
}

static const UInt32 kPadPropHogMode = 0x6f696e6bu; /* kAudioDevicePropertyHogMode ('oink') */

static OSStatus IsPropertySettable(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, Boolean *out) {
    (void)d; (void)pid;
    *out = ((o == kVolume || o == kDpVolume || o == kHphVolume) && (a->mSelector == kAudioLevelControlPropertyScalarValue || a->mSelector == kAudioLevelControlPropertyDecibelValue)) ||
           ((o == kOutStream || o == kInStream || o == kDpOutStream || o == kHphOutStream) &&
            (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat || a->mSelector == kAudioStreamPropertyIsActive)) ||
           ((o == kDevice || o == kDpDevice || o == kHphDevice) &&
            (a->mSelector == kAudioDevicePropertyNominalSampleRate || a->mSelector == kPadPropHogMode));
    return HasProperty(d, o, pid, a) ? 0 : kAudioHardwareUnknownPropertyError;
}

static const Float32 kMinDb = -36.0f;
static Float32 toDb(Float32 scalar) { const Float32 r = 1.0f - (scalar < 0 ? 0 : scalar > 1 ? 1 : scalar); return kMinDb * r * r; }
static Float32 toScalar(Float32 db) { return db <= kMinDb ? 0.0f : db >= 0 ? 1.0f : 1.0f - sqrtf(db / kMinDb); }
static Float32 gainFor(Float32 vol) { return vol <= 0.0f ? 0.0f : powf(10.0f, toDb(vol) / 20.0f); }

static OSStatus setProperty(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 size, const void *data) {
    if ((o == kVolume || o == kDpVolume || o == kHphVolume) && size >= sizeof(Float32)) {
        Float32 v = *(const Float32 *)data;
        if (a->mSelector == kAudioLevelControlPropertyDecibelValue) v = toScalar(v);
        else if (a->mSelector != kAudioLevelControlPropertyScalarValue) return kAudioHardwareUnknownPropertyError;
        v = v < 0 ? 0 : v > 1 ? 1 : v;
        if (o == kVolume) {
            gVolume = v;
            if (gControl) {
                ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
                diag->volume_milli = (UInt32)(gVolume * 1000.0f);
                diag->volume_sets += 1;
            }
        } else if (o == kDpVolume) {
            gDpVolume = v;
            if (gDpCtl) gDpCtl->dp_volume_milli = (UInt32)(gDpVolume * 1000.0f);
        } else {
            gHphVolume = v;
            if (gHphCtl) gHphCtl->hph_volume_milli = (UInt32)(gHphVolume * 1000.0f);
        }
        AudioObjectPropertyAddress changed[2] = {
            {kAudioLevelControlPropertyScalarValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
            {kAudioLevelControlPropertyDecibelValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain}
        };
        gHost->PropertiesChanged(gHost, o, 2, changed);
        return 0;
    }
    if ((o == kOutStream || o == kInStream || o == kDpOutStream || o == kHphOutStream) &&
        (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat)) {
        const AudioStreamBasicDescription *f = data;
        const UInt32 wantCh = (o == kInStream) ? inChannels() : 2u;
        return size >= sizeof *f && f->mSampleRate == kRate && f->mChannelsPerFrame == wantCh ? 0 : kAudioDeviceUnsupportedFormatError;
    }
    if ((o == kDevice || o == kDpDevice || o == kHphDevice) && a->mSelector == kAudioDevicePropertyNominalSampleRate)
        return size >= sizeof(Float64) && *(const Float64 *)data == kRate ? 0 : kAudioDeviceUnsupportedFormatError;
    if ((o == kDevice || o == kDpDevice || o == kHphDevice) && a->mSelector == kPadPropHogMode)
        return size >= sizeof(pid_t) ? 0 : kAudioHardwareBadPropertySizeError;
    if ((o == kOutStream || o == kInStream || o == kDpOutStream || o == kHphOutStream) && a->mSelector == kAudioStreamPropertyIsActive)
        return size >= sizeof(UInt32) ? 0 : kAudioHardwareBadPropertySizeError;
    return kAudioHardwareUnknownPropertyError;
}

static OSStatus SetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs,
                                const void *q, UInt32 size, const void *data) {
    (void)d; (void)pid; (void)qs; (void)q;
    const OSStatus r = setProperty(o, a, size, data);
    trace(o, a, 1, r);
    return r;
}

static Boolean HasProperty(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a) {
    UInt32 size = 0;
    return GetPropertyDataSize(d, o, pid, a, 0, NULL, &size) == 0;
}

static OSStatus GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                    UInt32 qs, const void *q, UInt32 *size) {
    UInt8 scratch[1024];
    UInt32 written = 0;
    OSStatus r = GetPropertyData(d, o, pid, a, qs, q, sizeof scratch, &written, scratch);
    if (r == 0) *size = written;
    return r;
}

static UInt32 objects(AudioObjectID o, AudioObjectPropertyScope scope, AudioObjectID *list) {
    UInt32 n = 0;
    if (o == kPlugIn) {
        list[n++] = kDevice;
        if (dpAvailable()) list[n++] = kDpDevice;
        if (hphAvailable()) list[n++] = kHphDevice;
    } else if (o == kDevice) {
        if (scope != kAudioObjectPropertyScopeInput) list[n++] = kOutStream;
        if (scope != kAudioObjectPropertyScopeOutput) list[n++] = kInStream;
        if (scope != kAudioObjectPropertyScopeInput) list[n++] = kVolume;
    } else if (o == kDpDevice) {
        if (scope != kAudioObjectPropertyScopeInput) {
            list[n++] = kDpOutStream;
            list[n++] = kDpVolume;
        }
    } else if (o == kHphDevice) {
        if (scope != kAudioObjectPropertyScopeInput) {
            list[n++] = kHphOutStream;
            list[n++] = kHphVolume;
        }
    }
    return n;
}

static CFStringRef dpDeviceName(void) {
    if (gDpCtl && gDpCtl->dp_name[0]) {
        CFStringRef s = CFStringCreateWithCString(kCFAllocatorDefault, gDpCtl->dp_name, kCFStringEncodingUTF8);
        if (s) return s;
    }
    return CFSTR("DisplayPort Audio");
}

static OSStatus propertyData(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 inDataSize,
                             UInt32 *outDataSize, void *outData) {
    const AudioObjectPropertySelector s = a->mSelector;
    if (o <= kMaxObject && (s == kAudioObjectPropertyCustomPropertyInfoList || ((s == kAudioPlugInPropertyBoxList ||
        s == kAudioPlugInPropertyClockDeviceList) && o == kPlugIn) ||
        ((s == 'taps') && (o == kOutStream || o == kInStream || o == kDpOutStream || o == kHphOutStream)))) {
        *outDataSize = 0;
        return 0;
    }
    switch (o) {
    case kPlugIn:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioPlugInClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kAudioObjectUnknown);
        case kAudioObjectPropertyManufacturer: REPLY_STR("UniXNU");
        case kAudioObjectPropertyOwnedObjects:
        case kAudioPlugInPropertyDeviceList: {
            AudioObjectID list[3];
            UInt32 n = objects(kPlugIn, kAudioObjectPropertyScopeGlobal, list);
            UInt32 out = 0;
            for (UInt32 i = 0; i < n && (out + 1) * sizeof(AudioObjectID) <= inDataSize; ++i)
                ((AudioObjectID *)outData)[out++] = list[i];
            *outDataSize = out * (UInt32)sizeof(AudioObjectID);
            return 0;
        }
        case kAudioPlugInPropertyTranslateUIDToDevice: {
            CFStringRef uid = qs >= sizeof(CFStringRef) ? *(const CFStringRef *)q : NULL;
            AudioObjectID id = kAudioObjectUnknown;
            if (uid && CFStringCompare(uid, CFSTR(kDeviceUID), 0) == kCFCompareEqualTo) id = kDevice;
            else if (uid && dpAvailable() && CFStringCompare(uid, CFSTR(kDpDeviceUID), 0) == kCFCompareEqualTo) id = kDpDevice;
            else if (uid && hphAvailable() && CFStringCompare(uid, CFSTR(kHphDeviceUID), 0) == kCFCompareEqualTo) id = kHphDevice;
            REPLY(AudioObjectID, id);
        }
        case kAudioPlugInPropertyResourceBundle: REPLY_STR("");
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kDevice:
    case kDpDevice:
    case kHphDevice: {
        const int isDp = (o == kDpDevice);
        const int isHph = (o == kHphDevice);
        const int isOutOnly = (isDp || isHph);
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioDeviceClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kPlugIn);
        case kAudioObjectPropertyName:
            if (isDp) REPLY(CFStringRef, dpDeviceName());
            if (isHph) REPLY_STR("External Headphones");
            REPLY_STR("Speaker");
        case kAudioObjectPropertyManufacturer: REPLY_STR("UniXNU");
        case kAudioDevicePropertyDeviceUID:
            if (isDp) REPLY_STR(kDpDeviceUID);
            if (isHph) REPLY_STR(kHphDeviceUID);
            REPLY_STR(kDeviceUID);
        case kAudioDevicePropertyModelUID:
            if (isDp) REPLY_STR(kDpModelUID);
            if (isHph) REPLY_STR(kHphModelUID);
            REPLY_STR(kModelUID);
        case kAudioObjectPropertyModelName:
            if (isDp) REPLY_STR("DisplayPort Audio");
            if (isHph) REPLY_STR("External Headphones");
            REPLY_STR("Speaker");
        case kAudioObjectPropertySerialNumber:
            if (isDp) REPLY_STR("0002");
            if (isHph) REPLY_STR("0003");
            REPLY_STR("0001");
        case kAudioObjectPropertyFirmwareVersion: REPLY_STR("1.0");
        case kAudioObjectPropertyIdentify: REPLY(UInt32, 0);
        case 'accs': REPLY(UInt32, 0);
        case 'auto': REPLY(UInt32, 0);
        case kAudioObjectPropertyElementName: REPLY_STR("");
        case kAudioDevicePropertyConfigurationApplication: REPLY_STR("com.apple.Preferences");
        case kAudioDevicePropertyTransportType:
            REPLY(UInt32, isDp ? kAudioDeviceTransportTypeDisplayPort :
                          isHph ? kAudioDeviceTransportTypeUSB :
                          kAudioDeviceTransportTypeBuiltIn);
        case kPadPropHogMode:
            REPLY(pid_t, -1);
        case kAudioDevicePropertyRelatedDevices: REPLY(AudioObjectID, o);
        case kAudioDevicePropertyClockDomain: REPLY(UInt32, 0);
        case kAudioDevicePropertyDeviceIsAlive:
            REPLY(UInt32, isDp ? (UInt32)dpAvailable() : isHph ? (UInt32)hphAvailable() : 1u);
        case kAudioDevicePropertyDeviceIsRunning:
            REPLY(UInt32, (isDp ? gDpIoUsers : isHph ? gHphIoUsers : gIoUsers) > 0);
        case kAudioDevicePropertyDeviceCanBeDefaultDevice:
            if (isOutOnly && a->mScope == kAudioObjectPropertyScopeInput) REPLY(UInt32, 0);
            REPLY(UInt32, 1);
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
            if (isOutOnly && a->mScope == kAudioObjectPropertyScopeInput) REPLY(UInt32, 0);
            REPLY(UInt32, 1);
        case kAudioDevicePropertyLatency: REPLY(UInt32, latencyFrames(a->mScope));
        case kAudioDevicePropertySafetyOffset: REPLY(UInt32, PAD_AUDIO_SAFETY_OFFSET_FRAMES);
        case kAudioDevicePropertyNominalSampleRate: REPLY(Float64, kRate);
        case kAudioDevicePropertyAvailableNominalSampleRates: REPLY(AudioValueRange, ((AudioValueRange){kRate, kRate}));
        case kAudioDevicePropertyIsHidden: REPLY(UInt32, 0);
        case kAudioDevicePropertyZeroTimeStampPeriod: REPLY(UInt32, kZeroPeriod);
        case kAudioDevicePropertyClockIsStable: REPLY(UInt32, 1);
        case kAudioDevicePropertyClockAlgorithm: REPLY(UInt32, kAudioDeviceClockAlgorithmRaw);
        case kAudioDevicePropertyPreferredChannelsForStereo: {
            if (inDataSize < 2 * sizeof(UInt32)) return kAudioHardwareBadPropertySizeError;
            const UInt32 ch = (!isOutOnly && a->mScope == kAudioObjectPropertyScopeInput) ? inChannels() : 2u;
            ((UInt32 *)outData)[0] = 1;
            ((UInt32 *)outData)[1] = ch >= 2 ? 2 : 1;
            *outDataSize = 2 * sizeof(UInt32);
            return 0;
        }
        case kAudioDevicePropertyPreferredChannelLayout: {
            const UInt32 channels = (!isOutOnly && a->mScope == kAudioObjectPropertyScopeInput) ? inChannels() : 2u;
            const UInt32 bytes = (UInt32)(offsetof(AudioChannelLayout, mChannelDescriptions) + channels * sizeof(AudioChannelDescription));
            if (inDataSize < bytes) return kAudioHardwareBadPropertySizeError;
            AudioChannelLayout *l = outData;
            memset(l, 0, bytes);
            l->mChannelLayoutTag = kAudioChannelLayoutTag_UseChannelDescriptions;
            l->mNumberChannelDescriptions = channels;
            l->mChannelDescriptions[0].mChannelLabel = channels == 1 ? kAudioChannelLabel_Mono : kAudioChannelLabel_Left;
            if (channels == 2) l->mChannelDescriptions[1].mChannelLabel = kAudioChannelLabel_Right;
            *outDataSize = bytes;
            return 0;
        }
        case kAudioObjectPropertyOwnedObjects:
        case kAudioDevicePropertyStreams:
        case kAudioObjectPropertyControlList: {
            AudioObjectID list[3];
            const AudioObjectID volId = isDp ? kDpVolume : isHph ? kHphVolume : kVolume;
            UInt32 n = objects(o, a->mScope, list), out = 0;
            for (UInt32 i = 0; i < n; ++i) {
                if (s == kAudioDevicePropertyStreams && list[i] == volId) continue;
                if (s == kAudioObjectPropertyControlList && list[i] != volId) continue;
                if ((out + 1) * sizeof(AudioObjectID) > inDataSize) break;
                ((AudioObjectID *)outData)[out++] = list[i];
            }
            *outDataSize = out * (UInt32)sizeof(AudioObjectID);
            return 0;
        }
        default: return kAudioHardwareUnknownPropertyError;
        }
    }
    case kOutStream:
    case kInStream:
    case kDpOutStream:
    case kHphOutStream: {
        const UInt32 channels = (o == kInStream) ? inChannels() : 2u;
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioStreamClassID);
        case kAudioObjectPropertyOwner:
            REPLY(AudioObjectID, o == kDpOutStream ? kDpDevice : o == kHphOutStream ? kHphDevice : kDevice);
        case kAudioObjectPropertyName:
            if (o == kOutStream) REPLY_STR("Speaker");
            if (o == kDpOutStream) REPLY_STR("DisplayPort Output");
            if (o == kHphOutStream) REPLY_STR("External Headphones");
            REPLY_STR("Microphone");
        case kAudioObjectPropertyOwnedObjects: *outDataSize = 0; return 0;
        case kAudioStreamPropertyIsActive: REPLY(UInt32, 1);
        case kAudioStreamPropertyDirection: REPLY(UInt32, o == kInStream);
        case kAudioStreamPropertyTerminalType:
            REPLY(UInt32, o == kInStream ? kAudioStreamTerminalTypeMicrophone :
                          o == kDpOutStream ? kAudioStreamTerminalTypeDisplayPort :
                          o == kHphOutStream ? kAudioStreamTerminalTypeHeadphones :
                          kAudioStreamTerminalTypeSpeaker);
        case kAudioStreamPropertyStartingChannel: REPLY(UInt32, 1);
        case kAudioStreamPropertyLatency: REPLY(UInt32, 0);
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat: REPLY(AudioStreamBasicDescription, format(channels));
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyAvailablePhysicalFormats: {
            AudioStreamRangedDescription r = {format(channels), {kRate, kRate}};
            REPLY(AudioStreamRangedDescription, r);
        }
        default: return kAudioHardwareUnknownPropertyError;
        }
    }
    case kVolume:
    case kDpVolume:
    case kHphVolume: {
        const Float32 vol = (o == kDpVolume) ? gDpVolume : (o == kHphVolume) ? gHphVolume : gVolume;
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioLevelControlClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioVolumeControlClassID);
        case kAudioObjectPropertyOwner:
            REPLY(AudioObjectID, o == kDpVolume ? kDpDevice : o == kHphVolume ? kHphDevice : kDevice);
        case kAudioObjectPropertyOwnedObjects: *outDataSize = 0; return 0;
        case kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeOutput);
        case kAudioControlPropertyElement: REPLY(AudioObjectPropertyElement, kAudioObjectPropertyElementMain);
        case kAudioLevelControlPropertyScalarValue: REPLY(Float32, vol);
        case kAudioLevelControlPropertyDecibelValue: REPLY(Float32, toDb(vol));
        case kAudioLevelControlPropertyDecibelRange: REPLY(AudioValueRange, ((AudioValueRange){kMinDb, 0.0}));
        case kAudioLevelControlPropertyConvertScalarToDecibels:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = toDb(*(Float32 *)outData); *outDataSize = sizeof(Float32); return 0;
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = toScalar(*(Float32 *)outData); *outDataSize = sizeof(Float32); return 0;
        default: return kAudioHardwareUnknownPropertyError;
        }
    }
    default:
        return kAudioHardwareBadObjectError;
    }
}

static OSStatus GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs,
                                const void *q, UInt32 inDataSize, UInt32 *outDataSize, void *outData) {
    (void)d; (void)pid;
    const OSStatus r = propertyData(o, a, qs, q, inDataSize, outDataSize, outData);
    trace(o, a, 0, r);
    return r;
}

static OSStatus StartIO(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client) {
    (void)d; (void)client;
    if (o != kDevice && o != kDpDevice && o != kHphDevice) return kAudioHardwareBadObjectError;
    pthread_mutex_lock(&gLock);
    OSStatus r = 0;
    if (o == kDevice) {
        if (gIoUsers == 0) {
            if (connectService() || !gControl) r = kAudioHardwareNotRunningError;
            else if (call(ShengAudioStartOutput) != KERN_SUCCESS) r = kAudioHardwareNotRunningError;
            else {
                call(ShengAudioStartInput);
                gLocalAnchor[PadAudioClkSpeaker] = mach_absolute_time();
                gZeroSeed++;
            }
        }
        if (!r) gIoUsers++;
    } else if (o == kDpDevice) {
        if (gDpIoUsers == 0) {
            if (connectService() || !gControl || !gDpOut || !dpAvailable()) r = kAudioHardwareNotRunningError;
            else if (call(PadAudioStartDpOutput) != KERN_SUCCESS) r = kAudioHardwareNotRunningError;
            else {
                gLocalAnchor[PadAudioClkDp] = mach_absolute_time();
                gDpZeroSeed++;
            }
        }
        if (!r) gDpIoUsers++;
    } else {
        if (gHphIoUsers == 0) {
            if (connectService() || !gControl || !gHphOut || !hphAvailable()) r = kAudioHardwareNotRunningError;
            else if (call(PadAudioStartHphOutput) != KERN_SUCCESS) r = kAudioHardwareNotRunningError;
            else {
                gLocalAnchor[PadAudioClkHph] = mach_absolute_time();
                gHphZeroSeed++;
            }
        }
        if (!r) gHphIoUsers++;
    }
    pthread_mutex_unlock(&gLock);
    return r;
}

static OSStatus StopIO(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client) {
    (void)d; (void)client;
    pthread_mutex_lock(&gLock);
    if (o == kDevice && gIoUsers && --gIoUsers == 0) {
        call(ShengAudioStopOutput);
        call(ShengAudioStopInput);
    } else if (o == kDpDevice && gDpIoUsers && --gDpIoUsers == 0) {
        call(PadAudioStopDpOutput);
    } else if (o == kHphDevice && gHphIoUsers && --gHphIoUsers == 0) {
        call(PadAudioStopHphOutput);
    }
    pthread_mutex_unlock(&gLock);
    return 0;
}

static inline uint64_t slewTargetHwFrames(uint64_t wrap) {
    return wrap * (uint64_t)kZeroPeriod;
}

static OSStatus GetZeroTimeStamp(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, Float64 *sampleTime, UInt64 *hostTime, UInt64 *seed) {
    (void)d; (void)client;
    if (!gControl || !gClk) return kAudioHardwareNotRunningError;
    const unsigned idx = (o == kDpDevice) ? PadAudioClkDp : (o == kHphDevice) ? PadAudioClkHph : PadAudioClkSpeaker;
    const PadAudioClockEntry *ce = &gClk[idx];
    uint32_t seq, active;
    uint64_t kSeed, anchor, st, ht, wraps;
    for (unsigned tries = 0; tries < 64u; ++tries) {
        seq = __atomic_load_n(&ce->seq, __ATOMIC_ACQUIRE);
        if (seq & 1u) continue;
        active = ce->active;
        kSeed = ce->seed;
        anchor = ce->anchor_host;
        st = ce->sample_time;
        ht = ce->host_time;
        wraps = ce->wrap_count;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (seq == __atomic_load_n(&ce->seq, __ATOMIC_RELAXED)) break;
    }
    const uint64_t now = mach_absolute_time();
    const uint64_t localSeed = (o == kDpDevice) ? gDpZeroSeed : (o == kHphDevice) ? gHphZeroSeed : gZeroSeed;
    if (!anchor) anchor = gLocalAnchor[idx] ? gLocalAnchor[idx] : gControl->out_anchor_host;
    const uint64_t outSeed = (kSeed ? kSeed : 1u) + localSeed;
    const uint64_t periodTicks = (uint64_t)(gHostTicksPerFrame * (Float64)kZeroPeriod);

    /* When kernel ADSP DMA has stamped at least one recent wrap, return it directly so
     * CoreAudio HALS_IORawClock locks 1:1 to the ADSP LPASS oscillator (zero drift/resync). */
    if (active && ht > 0 && now >= ht && (now - ht) < 2u * periodTicks) {
        *sampleTime = (Float64)st;
        *hostTime = ht;
        *seed = outSeed;
        return 0;
    }

    /* Startup (before Wrap 1) or fallback if DMA wraps haven't arrived yet: compute the exact
     * same 3-wrap slewed ZTS from anchor_host (or continue cleanly from the last DMA wrap). */
    if (active && ht > 0 && now > ht) {
        const uint64_t extraWraps = (now - ht) / (periodTicks ? periodTicks : 1u);
        *sampleTime = (Float64)(st + extraWraps * (uint64_t)kZeroPeriod);
        *hostTime = ht + extraWraps * periodTicks;
        *seed = outSeed;
        return 0;
    }

    const uint64_t elapsedFrames = (now > anchor) ? (uint64_t)((Float64)(now - anchor) / gHostTicksPerFrame) : 0u;
    uint64_t w = wraps;
    while (elapsedFrames >= slewTargetHwFrames(w + 1u)) {
        ++w;
    }
    const uint64_t targetHw = slewTargetHwFrames(w);
    uint64_t targetHost = anchor + (uint64_t)((Float64)targetHw * gHostTicksPerFrame);
    if (targetHost > now) targetHost = now;
    if (w == wraps && ht > 0 && targetHost < ht) targetHost = ht;
    *sampleTime = (Float64)(w * (uint64_t)kZeroPeriod);
    *hostTime = targetHost;
    *seed = outSeed;
    return 0;
}

static OSStatus WillDoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, UInt32 op, Boolean *will, Boolean *inPlace) {
    (void)d; (void)client;
    if (o == kDpDevice || o == kHphDevice) *will = (op == kAudioServerPlugInIOOperationWriteMix);
    else *will = (op == kAudioServerPlugInIOOperationWriteMix || op == kAudioServerPlugInIOOperationReadInput);
    *inPlace = true;
    return 0;
}

static OSStatus BeginIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, UInt32 op, UInt32 frames, const AudioServerPlugInIOCycleInfo *info) {
    (void)d; (void)o; (void)client; (void)op; (void)frames; (void)info; return 0;
}

static inline int16_t toS16(Float32 v) { v *= 32767.0f; return (int16_t)(v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : v); }

/* Lock-free atomic stereo-pair saturating mix: safe across concurrent coreaudiod
 * HALS_IOContext threads (e.g. Music + System Sound) and kernel atomic-exchange drain. */
static inline void mixStereoAtomic(int16_t *dstPair, Float32 fl, Float32 fr) {
    const int32_t dl = (int32_t)toS16(fl);
    const int32_t dr = (int32_t)toS16(fr);
    if (dl == 0 && dr == 0) return;
    _Atomic uint32_t *slot = (_Atomic uint32_t *)(void *)dstPair;
    uint32_t oldv = atomic_load_explicit(slot, memory_order_relaxed);
    for (;;) {
        int32_t l = (int32_t)(int16_t)(oldv & 0xFFFFu) + dl;
        int32_t r = (int32_t)(int16_t)(oldv >> 16) + dr;
        if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
        if (r > 32767) r = 32767; else if (r < -32768) r = -32768;
        const uint32_t newv = ((uint32_t)(uint16_t)(int16_t)l) |
                              (((uint32_t)(uint16_t)(int16_t)r) << 16);
        if (atomic_compare_exchange_weak_explicit(slot, &oldv, newv,
                                                  memory_order_acq_rel,
                                                  memory_order_relaxed)) {
            break;
        }
    }
}

static inline void atomicMaxU64(volatile uint64_t *target, uint64_t val) {
    uint64_t cur = __atomic_load_n(target, __ATOMIC_RELAXED);
    while (val > cur && !__atomic_compare_exchange_n(target, &cur, val, 1, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {
    }
}

static OSStatus DoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, AudioObjectID stream, UInt32 client, UInt32 op, UInt32 frames,
                              const AudioServerPlugInIOCycleInfo *info, void *main, void *secondary) {
    (void)d; (void)o; (void)client; (void)secondary;
    if (!gControl) return 0;
    const uint64_t host = mach_absolute_time();
    const uint64_t anchor = (gClk && gClk[PadAudioClkSpeaker].anchor_host)
                                ? gClk[PadAudioClkSpeaker].anchor_host
                                : gControl->out_anchor_host;
    const int64_t nowFrames = host > anchor ? (int64_t)((Float64)(host - anchor) / gHostTicksPerFrame) : 0;
    ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
    if (op == kAudioServerPlugInIOOperationWriteMix && stream == kOutStream) {
        const int32_t ahead = (int32_t)((int64_t)info->mOutputTime.mSampleTime - nowFrames);
        const int32_t skew = (int32_t)((int64_t)info->mCurrentTime.mSampleTime - nowFrames);
        const uint32_t prevW = __atomic_fetch_add(&diag->writes, 1u, __ATOMIC_RELAXED);
        if (!prevW || skew < diag->skew_min) diag->skew_min = skew;
        if (!prevW || skew > diag->skew_max) diag->skew_max = skew;
        if (!prevW || ahead < diag->ahead_min) diag->ahead_min = ahead;
        if (!prevW || ahead > diag->ahead_max) diag->ahead_max = ahead;
        diag->io_frames = frames;
        const Float32 *src = main;
        uint64_t t = (uint64_t)info->mOutputTime.mSampleTime;
        const Float32 g = gainFor(gVolume);
        Float32 peak = 0;
        for (UInt32 i = 0; i < 2 * frames; ++i) { const Float32 v = fabsf(src[i]); if (v > peak) peak = v; }
        const UInt32 p = (UInt32)(fminf(peak, 1.0f) * 32767.0f);
        if (p > diag->mix_peak) diag->mix_peak = p;
        for (UInt32 i = 0; i < frames; ++i, ++t) {
            mixStereoAtomic(gOut + 2 * (t % SHENG_AUDIO_RING_FRAMES), src[2 * i] * g, src[2 * i + 1] * g);
        }
        atomicMaxU64(&gControl->out_written, t);
        __atomic_store_n(&gControl->out_written_host, host, __ATOMIC_RELEASE);
    } else if (op == kAudioServerPlugInIOOperationWriteMix && stream == kDpOutStream && gDpOut && gDpCtl) {
        __atomic_fetch_add(&gDpCtl->dp_writes, 1u, __ATOMIC_RELAXED);
        const Float32 *src = main;
        uint64_t t = (uint64_t)info->mOutputTime.mSampleTime;
        const Float32 g = gainFor(gDpVolume);
        Float32 peak = 0;
        for (UInt32 i = 0; i < 2 * frames; ++i) { const Float32 v = fabsf(src[i]); if (v > peak) peak = v; }
        const UInt32 p = (UInt32)(fminf(peak, 1.0f) * 32767.0f);
        if (p > gDpCtl->dp_mix_peak) gDpCtl->dp_mix_peak = p;
        for (UInt32 i = 0; i < frames; ++i, ++t) {
            mixStereoAtomic(gDpOut + 2 * (t % SHENG_AUDIO_RING_FRAMES), src[2 * i] * g, src[2 * i + 1] * g);
        }
        atomicMaxU64(&gDpCtl->dp_out_written, t);
        __atomic_store_n(&gDpCtl->dp_out_written_host, host, __ATOMIC_RELEASE);
    } else if (op == kAudioServerPlugInIOOperationWriteMix && stream == kHphOutStream && gHphOut && gHphCtl) {
        __atomic_fetch_add(&gHphCtl->hph_writes, 1u, __ATOMIC_RELAXED);
        const Float32 *src = main;
        uint64_t t = (uint64_t)info->mOutputTime.mSampleTime;
        const Float32 g = gainFor(gHphVolume);
        Float32 peak = 0;
        for (UInt32 i = 0; i < 2 * frames; ++i) { const Float32 v = fabsf(src[i]); if (v > peak) peak = v; }
        const UInt32 p = (UInt32)(fminf(peak, 1.0f) * 32767.0f);
        if (p > gHphCtl->hph_mix_peak) gHphCtl->hph_mix_peak = p;
        for (UInt32 i = 0; i < frames; ++i, ++t) {
            mixStereoAtomic(gHphOut + 2 * (t % SHENG_AUDIO_RING_FRAMES), src[2 * i] * g, src[2 * i + 1] * g);
        }
        atomicMaxU64(&gHphCtl->hph_out_written, t);
        __atomic_store_n(&gHphCtl->hph_out_written_host, host, __ATOMIC_RELEASE);
    } else if (op == kAudioServerPlugInIOOperationReadInput && stream == kInStream) {
        const int32_t behind = (int32_t)(nowFrames - (int64_t)info->mInputTime.mSampleTime);
        if (!diag->behind_max || behind < diag->behind_min) diag->behind_min = behind;
        if (behind > diag->behind_max) diag->behind_max = behind;
        Float32 *dst = main;
        uint64_t t = (uint64_t)info->mInputTime.mSampleTime;
        const uint64_t written = gControl->in_written;
        if (t + frames > written) diag->in_misses += 1;
        const UInt32 ch = inChannels();
        if (ch == 2u) {
            for (UInt32 i = 0; i < frames; ++i, ++t) {
                if (t < written) {
                    const uint64_t idx = (t % SHENG_AUDIO_RING_FRAMES) * 2u;
                    dst[2u * i] = gIn[idx] / 32768.0f;
                    dst[2u * i + 1u] = gIn[idx + 1u] / 32768.0f;
                } else {
                    dst[2u * i] = 0.0f;
                    dst[2u * i + 1u] = 0.0f;
                }
            }
        } else {
            for (UInt32 i = 0; i < frames; ++i, ++t) dst[i] = t < written ? gIn[t % SHENG_AUDIO_RING_FRAMES] / 32768.0f : 0.0f;
        }
    }
    return 0;
}

static OSStatus EndIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, UInt32 op, UInt32 frames, const AudioServerPlugInIOCycleInfo *info) {
    (void)d; (void)o; (void)client; (void)op; (void)frames; (void)info; return 0;
}

static AudioServerPlugInDriverInterface gInterface = {
    NULL, QueryInterface, AddRef, Release, Initialize, CreateDevice, DestroyDevice, AddDeviceClient, RemoveDeviceClient,
    PerformDeviceConfigurationChange, AbortDeviceConfigurationChange, HasProperty, IsPropertySettable, GetPropertyDataSize,
    GetPropertyData, SetPropertyData, StartIO, StopIO, GetZeroTimeStamp, WillDoIOOperation, BeginIOOperation, DoIOOperation, EndIOOperation
};
static AudioServerPlugInDriverInterface *gInterfacePtr = &gInterface;

static HRESULT QueryInterface(void *self, REFIID uuid, LPVOID *out) {
    CFUUIDRef requested = CFUUIDCreateFromUUIDBytes(NULL, uuid);
    HRESULT r = E_NOINTERFACE;
    if (CFEqual(requested, IUnknownUUID) || CFEqual(requested, kAudioServerPlugInDriverInterfaceUUID)) {
        AddRef(self);
        *out = &gInterfacePtr;
        r = S_OK;
    }
    CFRelease(requested);
    return r;
}

__attribute__((visibility("default"))) void *ShengAudio_Create(CFAllocatorRef allocator, CFUUIDRef type) {
    (void)allocator;
    if (!CFEqual(type, kAudioServerPlugInTypeUUID)) return NULL;
    if (!gHostTicksPerFrame) {
        mach_timebase_info_data_t tb;
        mach_timebase_info(&tb);
        gHostTicksPerFrame = 1e9 / kRate * tb.denom / tb.numer;
    }
    return &gInterfacePtr;
}
