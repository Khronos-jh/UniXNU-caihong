// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2404 (SM8650) speaker audio driver:
//   - Apps SMMU bypass for audio streams 0x1001, 0x1081, 0x1061
//   - Physically contiguous <4 GiB DMA buffer (128 KiB: 8 x 16 KiB slots for 8ch x 32-bit x 480 frames)
//   - SM8650 TLMM pins: QUP I2C Hub SE4 (gpio72/73), SE7 (gpio78/79), Secondary TDM (gpio121..124)
//   - SM8650 GCC clocks for QUP I2C Hub (0x52008 bits 7,8,14,17; RCG 0x17078/0x170cc @ 19.2 MHz)
//   - QUP I2C Hub GENI engines 0x00990000 & 0x0099c000 @ 400 kHz -> 6x Awinic AW88261 (PID 0x2113)
//   - AudioReach Secondary TDM sink (0x0700100E, 8 slots x 32-bit @ 48 kHz) over PadPmicGlink adsp_apps channel
//   - Publishes ShengAudio IOKit service for the macOS CoreAudio HAL plug-in
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSSharedPtr.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <mach/kmod.h>
#include <string.h>
#include "PadPlatformLock.h"
#include "PadQupSerialVote.h"
extern "C" {
#include "ShengGpr.h"
#include "GeniI2c.h"
#include "SmmuBypass.h"
#include "PadAudioAbi.h"
#include "PadAudioReach.h"
#include "PadAw882xx.h"
#include "QcomRpmh.h"
}
#include "PadDp.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" void opd2404_audio_service_static_init(void) __asm__("__GLOBAL__sub_I_PadAudioService.cpp");
extern "C" void opd2404_audio_service_start(void);
extern "C" volatile int32_t opd2404_audio_service_stats[8];
extern "C" volatile uint64_t opd2404_audio_clock_stats[4];

typedef void (*Opd2404AdspRxFn)(void *ctx, const uint8_t *data, uint32_t length);
extern "C" void opd2404_adsp_audio_attach(Opd2404AdspRxFn rx, void *ctx) __attribute__((weak_import));
extern "C" void opd2404_adsp_audio_set_active(bool active) __attribute__((weak_import));
extern "C" bool opd2404_adsp_audio_is_ready(void) __attribute__((weak_import));
extern "C" int opd2404_adsp_audio_send(const void *data, uint32_t length) __attribute__((weak_import));

namespace {
constexpr uint32_t kPort = 0x2001u;
constexpr uint32_t kRate = SHENG_AUDIO_RATE;
constexpr uint32_t kOutChannels = SHENG_AUDIO_OUT_CHANNELS;
constexpr uint32_t kTdmChannels = 8u;
constexpr uint32_t kPeriodFrames = SHENG_AUDIO_PERIOD_FRAMES;             // 480 frames (10 ms)
constexpr uint32_t kTdmPeriodBytes = kPeriodFrames * kTdmChannels * 4u;   // 15360 bytes
constexpr uint32_t kSlotStride = 16384u;                                  // 16 KiB per playback slot
constexpr uint32_t kSlots = 8u;
constexpr uint32_t kCapOffset = kSlots * kSlotStride;                     // 128 KiB (0x20000)
constexpr uint32_t kCapSlotStride = 4096u;                                // 4 KiB per capture slot
constexpr uint32_t kCapSlots = 16u;                                       // 64 KiB capture region
constexpr uint32_t kCapBytes = kPeriodFrames * PAD_AUDIO_IN_CHANNELS * 2u; // 1920 bytes (10 ms stereo S16)
constexpr uint32_t kDpOffset = kCapOffset + kCapSlots * kCapSlotStride;   // 192 KiB (0x30000)
constexpr uint32_t kDpSlotStride = 4096u;                                 // 4 KiB per DP playback slot
constexpr uint32_t kDpSlots = 16u;                                        // 64 KiB DP playback region
constexpr uint32_t kDpBytes = kPeriodFrames * kOutChannels * 2u;          // 1920 bytes (10 ms stereo S16)
constexpr uint32_t kHphOffset = kDpOffset + kDpSlots * kDpSlotStride;     // 256 KiB (0x40000)
constexpr uint32_t kHphSlotStride = 4096u;                                // 4 KiB per HPH playback slot
constexpr uint32_t kHphSlots = 16u;                                       // 64 KiB HPH playback region
constexpr uint32_t kHphBytes = kPeriodFrames * kOutChannels * 2u;         // 1920 bytes (10 ms stereo S16)
constexpr uint32_t kBufferBytes = kHphOffset + kHphSlots * kHphSlotStride; // 320 KiB total
constexpr uint32_t kRingFrames = SHENG_AUDIO_RING_FRAMES;
constexpr uint32_t kInFlight = 4u;
constexpr uint32_t kLeadFrames = PAD_AUDIO_OUT_LATENCY_FRAMES;            // 70 ms (1440 read lag + 1920 DMA pipeline)
constexpr uint32_t kKeepMs = 5000u;
constexpr uint32_t kMsgRing = 64u;
constexpr uint32_t kMsgMax = 128u;
constexpr uint32_t kMicUp[2] = { PAD_AR_SG_MIC, PAD_AR_SG_CAPTURE };
constexpr uint32_t kMicDown[2] = { PAD_AR_SG_CAPTURE, PAD_AR_SG_MIC };
constexpr uint32_t kDpUp[2] = { PAD_AR_SG_DP_DEV, PAD_AR_SG_DP_PLAY };
constexpr uint32_t kDpDown[2] = { PAD_AR_SG_DP_PLAY, PAD_AR_SG_DP_DEV };
constexpr uint32_t kHphUp[2] = { PAD_AR_SG_HPH_DEV, PAD_AR_SG_HPH_PLAY };
constexpr uint32_t kHphDown[2] = { PAD_AR_SG_HPH_PLAY, PAD_AR_SG_HPH_DEV };

// SM8650 (OPD2404) LPASS / SoundWire TX & RX hardware bases from stock FDT
constexpr uint64_t kLpassTlmm = 0x06e80000ULL;
constexpr uint64_t kRxMacro   = 0x06ac0000ULL;
constexpr uint64_t kSwrRx     = 0x06ad0000ULL;
constexpr uint64_t kTxMacro   = 0x06ae0000ULL;
constexpr uint64_t kVaMacro   = 0x06d44000ULL;
constexpr uint64_t kSwrTx     = 0x06d30000ULL;
constexpr unsigned kWcdResetPin = 107u; // OPD2404 stock FDT: msm_cdc_pinctrl@32 -> gpio107
constexpr uint32_t kSwrTxLane = 1u;     // SM8650 swr2 port 2 lane_control = 1 (tx_swr_data1)

// SM8650 (OPD2404) physical hardware bases from stock FDT & gcc-sm8650.c
constexpr uint64_t kGcc = 0x00100000ULL;
constexpr uint64_t kTlmm = 0x0f100000ULL; // pinctrl@f000000 + REG_BASE 0x100000
constexpr uint64_t kSmmu = 0x15000000ULL;
constexpr uint64_t kSmmuSize = 0x00100000ULL;
constexpr uint64_t kSe[2] = { 0x00990000ULL, 0x0099c000ULL }; // qupv3_hub_i2c4 (L), qupv3_hub_i2c7 (R)
constexpr uint64_t kSeSize = 0x4000ULL;

// GCC SM8650 QUP I2C Hub clock registers (gcc-sm8650.c)
constexpr uint32_t kGccVoteOff = 0x52008u;
constexpr uint32_t kGccVoteBits = (1u << 7) | (1u << 8) | (1u << 14) | (1u << 17);
constexpr uint32_t kGccRcg[2] = { 0x17078u, 0x170ccu };
constexpr uint32_t kGccHalts[4] = { 0x23000u, 0x23004u, 0x17074u, 0x170c8u };

// GENI I2C Hub 400 kHz timing from stock i2c-msm-geni.ko geni_i2c_hub_clk_map
constexpr uint32_t kHubClkCfg = (2u << 4) | 1u;                                // 0x21
constexpr uint32_t kHubSclCounters = (7u << 20) | (10u << 10) | 24u;           // 0x00702818

constexpr uint16_t kAudioStreams[3] = { 0x1001u, 0x1081u, 0x1061u };

const int16_t kSine[64] = {
    0, 3212, 6393, 9512, 12539, 15446, 18204, 20787, 23170, 25329, 27245, 28898, 30273, 31356, 32137, 32609,
    32767, 32609, 32137, 31356, 30273, 28898, 27245, 25329, 23170, 20787, 18204, 15446, 12539, 9512, 6393, 3212,
    0, -3212, -6393, -9512, -12539, -15446, -18204, -20787, -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609,
    -32767, -32609, -32137, -31356, -30273, -28898, -27245, -25329, -23170, -20787, -18204, -15446, -12539, -9512, -6393, -3212
};

struct Region {
    OSSharedPtr<IOMemoryMap> keep;
    uintptr_t va = 0;
};

bool mapRegion(uint64_t phys, uint64_t length, Region &region, IOOptionBits cache = kIOMapInhibitCache)
{
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, length);
    if (!memory) return false;
    region.keep = OSSharedPtr<IOMemoryMap>(memory->map(kIOMapAnywhere | cache), OSNoRetain);
    memory->release();
    region.va = region.keep ? static_cast<uintptr_t>(region.keep->getVirtualAddress()) : 0;
    return region.va != 0;
}

inline uint32_t rd32(uintptr_t base, uint32_t reg) { return *reinterpret_cast<volatile uint32_t *>(base + reg); }
inline void wr32(uintptr_t base, uint32_t reg, uint32_t value)
{
    *reinterpret_cast<volatile uint32_t *>(base + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

void cacheClean(const void *p, size_t len)
{
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const size_t line = 4u << ((ctr >> 16) & 15u);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~(line - 1), end = reinterpret_cast<uintptr_t>(p) + len;
         a < end; a += line) {
        __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t ioRd(void *ctx, uint32_t reg) { return rd32(reinterpret_cast<uintptr_t>(ctx), reg); }
void ioWr(void *ctx, uint32_t reg, uint32_t value)
{
    // Polling mode: keep GENI_SE_M_IRQ_EN masked so we never assert an unclaimed SPI line.
    if (reg == GENI_SE_IRQ_EN) value &= ~GENI_SE_M_IRQ_EN;
    wr32(reinterpret_cast<uintptr_t>(ctx), reg, value);
}

uint64_t nowMs()
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

struct AudioState {
    Region gcc17, gcc23, gccVote, smmu, se[2];
    Region pins[8];
    unsigned pinCount = 0;
    GeniI2c bus[2]{};

    Region lowBuf;
    uint8_t *bufferVa = nullptr;
    uint64_t bufferPa = 0;
    uint64_t dspAddr = 0;

    OSSharedPtr<IOBufferMemoryDescriptor> control, outRing, inRing, dpOutRing, hphOutRing;
    ShengAudioControl *ctl = nullptr;
    PadAudioDpState *dpCtl = nullptr;
    PadAudioHphState *hphCtl = nullptr;
    PadAudioClockEntry *clk = nullptr;
    int16_t *out = nullptr;
    int16_t *in = nullptr;
    int16_t *dpOut = nullptr;
    int16_t *hphOut = nullptr;

    IOLock *lock = nullptr;
    IOSimpleLock *ringLock = nullptr;
    struct { uint32_t length; uint64_t host; uint8_t data[kMsgMax]; } ring[kMsgRing]{};
    uint32_t ringHead = 0, ringCount = 0;

    struct OutStreamSync {
        volatile uint32_t reqEpoch = 0;
        uint32_t activeEpoch = 0;
        uint64_t activeAnchor = 0;
        uint64_t readFrame = 0;
        uint64_t lastWriteDoneHost = 0;
        uint64_t prevDmaFrames = 0;
        uint64_t prevDmaHost = 0;
        uint64_t wrapCount = 0;
        uint64_t lastPubHost = 0;
        uint32_t pacedStreak = 0;
        bool dmaLatched = false;
        bool fadeInPending = false;
        bool fadeOutPending = false;
        bool idleSilence = false;
    };
    OutStreamSync outSync[PadAudioClkCount]{};
    uint64_t pacedMinTicks = 0; // 7 ms in host ticks (ADSP FIFO burst filter)

    uint32_t token = 100, handle = 0;
    uint32_t toneMs = 0, attenDb = 24;
    volatile uint32_t want = 0;
    volatile uint32_t serving = 0;
    bool running = false, tone = false, statusRead = false;
    uint64_t next = 0, done = 0, first = 0, stopAsked = 0;
    uint32_t inFlight = 0;
    int64_t baseLead = 0;

    // Microphone (WCD939x SoundWire TX + LPASS TX macro + AudioReach CODEC_DMA_SOURCE)
    Region swrTx, txMacro, vaMacro, lpiTlmm, wcdReset;
    uint8_t swrId = 0, wcdDev = 0;
    bool micReady = false, capturing = false;
    uint64_t capNext = 0, capDone = 0, capPos = 0;
    uint32_t capInFlight = 0;
    int64_t baseCapture = 0;

    // DisplayPort external audio (AudioReach DISPLAY_PORT-RX + DPTX0 audio engine)
    bool dpReady = false, dpRunning = false;
    uint64_t dpNext = 0, dpDone = 0, dpFirst = 0, dpStopAsked = 0;
    uint32_t dpInFlight = 0;
    int64_t dpBaseLead = 0;

    // USB-C Analog Headset (WCD939x RX SoundWire + LPASS RX Macro + AudioReach CODEC_DMA_SINK + WCD-USBSS)
    Region swrRx, rxMacro, rxMux;
    uint8_t rxSwrId = 0, wcdRxDev = 0;
    uint32_t hphMuxVal = 0;
    bool hphReady = false, hphRunning = false;
    volatile uint32_t hphPlugged = 0;
    volatile uint32_t hphOri = 0;
    bool hphMuxApplied = false;
    uint64_t hphNext = 0, hphDone = 0, hphFirst = 0, hphStopAsked = 0;
    uint32_t hphInFlight = 0;
    int64_t hphBaseLead = 0;

    // Telemetry
    volatile int32_t stage = 0;
    volatile int32_t lastStatus = 0;
    volatile uint32_t answers = 0;
    volatile uint32_t lastOpcode = 0;
    volatile uint32_t smmuMask = 0;
    volatile uint32_t busCfg[2]{};
    volatile uint32_t i2cFail = 0;
    volatile uint32_t ampsFound = 0;
    volatile uint32_t ampsLocked = 0;
    volatile uint16_t ampIds[PAD_AW_AMPS]{};
    volatile uint16_t ampSysst[PAD_AW_AMPS]{};
    volatile uint32_t sentPeriods = 0;
    volatile uint32_t donePeriods = 0;
    volatile uint32_t starts = 0;
    volatile uint32_t stops = 0;
    volatile uint32_t resyncs = 0;
    volatile uint32_t bootMs = 0;
    volatile uint32_t peakOut = 0;

    // Microphone telemetry
    volatile int32_t micStage = 0;
    volatile uint32_t micRails = 0;
    volatile uint32_t micPrm = 0;
    volatile uint32_t micSwrVer = 0;
    volatile uint32_t micLinkSt = 0;
    volatile uint32_t micSlaves = 0;
    volatile uint32_t micEfuse = 0;
    volatile uint32_t micDevId = 0;
    volatile uint32_t micSwrErr = 0;
    volatile int32_t capStage = 0;
    volatile int32_t capLastStatus = 0;
    volatile uint32_t capAsked = 0;
    volatile uint32_t capBack = 0;
    volatile uint32_t capPeak = 0;
    volatile uint32_t capProbePeak = 0;
    volatile uint32_t capProbePeakL = 0;
    volatile uint32_t capProbePeakR = 0;
    volatile uint32_t capProbeMean = 0;
    volatile uint32_t capProbeNonzero = 0;
    volatile uint32_t capStarts = 0;
    volatile uint32_t capStops = 0;
    volatile uint32_t capResyncs = 0;

    // DisplayPort audio telemetry
    volatile int32_t dpStage = 0;
    volatile int32_t dpLastStatus = 0;
    volatile uint32_t dpSent = 0;
    volatile uint32_t dpBack = 0;
    volatile uint32_t dpPeak = 0;
    volatile uint32_t dpStarts = 0;
    volatile uint32_t dpStops = 0;
    volatile uint32_t dpResyncs = 0;

    // USB-C Analog Headset telemetry
    volatile int32_t hphStage = 0;
    volatile uint32_t hphPrm = 0;
    volatile uint32_t hphSwrVer = 0;
    volatile uint32_t hphLinkSt = 0;
    volatile uint32_t hphSlaves = 0;
    volatile uint32_t hphDevId = 0;
    volatile int32_t hphLastStatus = 0;
    volatile uint32_t hphSent = 0;
    volatile uint32_t hphBack = 0;
    volatile uint32_t hphPeak = 0;
    volatile uint32_t hphStarts = 0;
    volatile uint32_t hphStops = 0;
    volatile uint32_t hphResyncs = 0;
};

AudioState gAudio;
unsigned gStarted = 0;

void setStage(int32_t s) { __atomic_store_n(&gAudio.stage, s, __ATOMIC_RELEASE); }

void dspReceive(void *, const uint8_t *data, uint32_t length)
{
    const uint64_t rxHost = mach_absolute_time();
    IOSimpleLockLock(gAudio.ringLock);
    if (gAudio.ringCount < kMsgRing) {
        auto &slot = gAudio.ring[(gAudio.ringHead + gAudio.ringCount) % kMsgRing];
        slot.length = length < kMsgMax ? length : kMsgMax;
        slot.host = rxHost;
        memcpy(slot.data, data, slot.length);
        gAudio.ringCount++;
    }
    IOSimpleLockUnlock(gAudio.ringLock);
    IOLockWakeup(gAudio.lock, &gAudio.ringCount, false);
}

bool nextAnswer(PadArAnswer &a, uint32_t ms, uint64_t *outHost = nullptr)
{
    const uint64_t end = nowMs() + ms;
    for (;;) {
        uint8_t data[kMsgMax];
        uint32_t length = 0;
        uint64_t rxHost = 0;
        IOSimpleLockLock(gAudio.ringLock);
        if (gAudio.ringCount) {
            auto &slot = gAudio.ring[gAudio.ringHead];
            length = slot.length;
            rxHost = slot.host;
            memcpy(data, slot.data, length);
            gAudio.ringHead = (gAudio.ringHead + 1u) % kMsgRing;
            gAudio.ringCount--;
        }
        IOSimpleLockUnlock(gAudio.ringLock);
        if (length) {
            if (pad_ar_parse(data, length, &a) == PadArBad) continue;
            gAudio.answers = gAudio.answers + 1;
            gAudio.lastOpcode = a.opcode;
            if (outHost) *outHost = rxHost ? rxHost : mach_absolute_time();
            return true;
        }
        const uint64_t now = nowMs();
        if (now >= end) return false;
        uint64_t deadline = 0;
        clock_interval_to_deadline(static_cast<uint32_t>(end - now), kMillisecondScale, &deadline);
        IOLockLock(gAudio.lock);
        if (!gAudio.ringCount) IOLockSleepDeadline(gAudio.lock, &gAudio.ringCount, deadline, THREAD_UNINT);
        IOLockUnlock(gAudio.lock);
    }
}

bool sendPacket(const uint8_t *packet, uint32_t length)
{
    return length && opd2404_adsp_audio_send && opd2404_adsp_audio_send(packet, length) == 0;
}

void handleAnswer(const PadArAnswer &a, uint64_t rxHost);

bool runCommand(uint32_t length, const uint8_t *packet, uint32_t opcode)
{
    if (!sendPacket(packet, length)) return false;
    PadArAnswer a{};
    uint64_t rxHost = 0;
    const uint64_t end = nowMs() + 2500;
    while (nowMs() < end) {
        if (!nextAnswer(a, 2500, &rxHost)) break;
        if (a.opcode == PAD_AR_OP_MEM_MAP_DONE && opcode == PAD_AR_OP_MEM_MAP) {
            gAudio.handle = a.handle;
            return true;
        }
        if ((a.opcode == PAD_AR_OP_PRM_REQUEST_DONE && opcode == PAD_AR_OP_PRM_REQUEST) ||
            (a.opcode == PAD_AR_OP_PRM_RELEASE_DONE && opcode == PAD_AR_OP_PRM_RELEASE)) {
            gAudio.lastStatus = static_cast<int32_t>(a.status);
            return a.status == 0;
        }
        if (a.opcode == GPR_OP_BASIC_RESULT && a.result_opcode == opcode) {
            gAudio.lastStatus = static_cast<int32_t>(a.status);
            return a.status == 0;
        }
        if (gAudio.serving && (a.opcode == PAD_AR_OP_WRITE_DONE || a.opcode == PAD_AR_OP_READ_DONE)) {
            handleAnswer(a, rxHost);
        }
    }
    gAudio.lastStatus = -60;
    return false;
}

// GENI I2C Hub 16-bit big-endian register helpers for AW88261
int geniPollTransfer(GeniI2c &g)
{
    for (int stageLeft = 3; stageLeft > 0; --stageLeft) {
        for (unsigned i = 0; i < 500; ++i) {
            const int r = geni_i2c_poll(&g);
            if (r == GeniDone) return 0;
            if (r == GeniFailed) { gAudio.i2cFail = gAudio.i2cFail + 1; return -1; }
            IODelay(20);
        }
        const int r = geni_i2c_timeout(&g);
        if (r != GeniPending) break;
    }
    gAudio.i2cFail = gAudio.i2cFail + 1;
    return -2;
}

int awRead16(void *, uint8_t bus, uint8_t addr, uint8_t reg, uint16_t *out)
{
    if (bus >= 2 || !out) return -1;
    GeniI2c &g = gAudio.bus[bus];
    g.address = addr;
    if (geni_i2c_start_read_bytes(&g, &reg, 1, 2) != 0) return -2;
    if (geniPollTransfer(g) != 0) return -3;
    const uint8_t hi = static_cast<uint8_t>(g.rx & 0xffu);
    const uint8_t lo = static_cast<uint8_t>((g.rx >> 8) & 0xffu);
    *out = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    return 0;
}

int awWrite16(void *, uint8_t bus, uint8_t addr, uint8_t reg, uint16_t val)
{
    if (bus >= 2) return -1;
    GeniI2c &g = gAudio.bus[bus];
    g.address = addr;
    const uint8_t bytes[3] = { reg, static_cast<uint8_t>(val >> 8), static_cast<uint8_t>(val & 0xffu) };
    if (geni_i2c_start_write_bytes(&g, bytes, 3) != 0) return -2;
    return geniPollTransfer(g);
}

void awSleepMs(void *, uint32_t ms) { IOSleep(ms); }

const PadAwIo kAwIo = { nullptr, awRead16, awWrite16, awSleepMs };

bool setupBuffer()
{
    // OPD2404 MemoryMapLib.c reserves 0xA8000000..0xB8000000 (256 MiB) as UEFI "Kernel" (never
    // adopted by XNU and idle after ExitBootServices). Use 128 KiB at 0xB7000000 (<4 GiB HLOS DDR)
    // mapped write-combined (normal non-cacheable) for the ADSP 32-bit IOVA period buffers.
    uint64_t pa = 0xB7000000ULL;
    PE_parse_boot_argn("audio-pa", &pa, sizeof(pa));
    if ((pa & 0x3fffULL) || pa + kBufferBytes > 0x100000000ULL) return false;
    if (!mapRegion(pa, kBufferBytes, gAudio.lowBuf, kIOMapWriteCombineCache)) return false;
    gAudio.bufferPa = pa;
    gAudio.dspAddr = pa | (1ULL << 32); // stream index 1 (0x1001 & 0xf)
    gAudio.bufferVa = reinterpret_cast<uint8_t *>(gAudio.lowBuf.va);
    memset(gAudio.bufferVa, 0, kBufferBytes);
    cacheClean(gAudio.bufferVa, kBufferBytes);
    return true;
}

bool setupShared()
{
    const IOOptionBits shared = static_cast<IOOptionBits>(kIODirectionInOut) |
                                static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    gAudio.control = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, 4096, 4096), OSNoRetain);
    gAudio.outRing = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, kRingFrames * kOutChannels * 2u, 4096), OSNoRetain);
    gAudio.inRing = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, kRingFrames * PAD_AUDIO_IN_CHANNELS * 2u, 4096), OSNoRetain);
    gAudio.dpOutRing = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, kRingFrames * kOutChannels * 2u, 4096), OSNoRetain);
    gAudio.hphOutRing = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, kRingFrames * kOutChannels * 2u, 4096), OSNoRetain);
    if (!gAudio.control || !gAudio.outRing || !gAudio.inRing || !gAudio.dpOutRing || !gAudio.hphOutRing) return false;
    gAudio.ctl = static_cast<ShengAudioControl *>(gAudio.control->getBytesNoCopy());
    gAudio.dpCtl = reinterpret_cast<PadAudioDpState *>(reinterpret_cast<uint8_t *>(gAudio.ctl) + PAD_AUDIO_DP_OFFSET);
    gAudio.hphCtl = reinterpret_cast<PadAudioHphState *>(reinterpret_cast<uint8_t *>(gAudio.ctl) + PAD_AUDIO_HPH_OFFSET);
    gAudio.clk = reinterpret_cast<PadAudioClockEntry *>(reinterpret_cast<uint8_t *>(gAudio.ctl) + PAD_AUDIO_CLK_OFFSET);
    gAudio.out = static_cast<int16_t *>(gAudio.outRing->getBytesNoCopy());
    gAudio.in = static_cast<int16_t *>(gAudio.inRing->getBytesNoCopy());
    gAudio.dpOut = static_cast<int16_t *>(gAudio.dpOutRing->getBytesNoCopy());
    gAudio.hphOut = static_cast<int16_t *>(gAudio.hphOutRing->getBytesNoCopy());
    memset(gAudio.ctl, 0, 4096);
    memset(gAudio.out, 0, kRingFrames * kOutChannels * 2u);
    memset(gAudio.in, 0, kRingFrames * PAD_AUDIO_IN_CHANNELS * 2u);
    memset(gAudio.dpOut, 0, kRingFrames * kOutChannels * 2u);
    memset(gAudio.hphOut, 0, kRingFrames * kOutChannels * 2u);
    strlcpy(gAudio.dpCtl->dp_name, "DisplayPort Audio", sizeof(gAudio.dpCtl->dp_name));
    strlcpy(gAudio.hphCtl->hph_name, "External Headphones", sizeof(gAudio.hphCtl->hph_name));

    mach_timebase_info_data_t tb{};
    clock_timebase_info(&tb);
    const uint64_t timerHz = (tb.numer && tb.denom) ? (1000000000ULL * tb.denom) / tb.numer : 19200000ULL;
    nanoseconds_to_absolutetime(7000000ULL, &gAudio.pacedMinTicks);
    ShengAudioControl *c = gAudio.ctl;
    c->rate = kRate;
    c->out_channels = kOutChannels;
    c->in_channels = PAD_AUDIO_IN_CHANNELS;
    c->period_frames = kPeriodFrames;
    c->ring_frames = kRingFrames;
    c->lead_frames = kLeadFrames;
    // timerHz << 32 fits in uint64_t up to 4 GHz; for 19.2 MHz / 48 kHz this is exact (400 << 32).
    c->ticks_per_frame_q32 = (timerHz << 32) / kRate;
    c->out_anchor_host = mach_absolute_time();
    c->in_anchor_host = c->out_anchor_host;
    for (unsigned i = 0; i < PadAudioClkCount; ++i) {
        gAudio.clk[i].seed = 1u;
        gAudio.clk[i].anchor_host = c->out_anchor_host;
        gAudio.clk[i].host_time = c->out_anchor_host;
    }
    c->version = SHENG_AUDIO_VERSION;
    __atomic_store_n(&c->magic, SHENG_AUDIO_MAGIC, __ATOMIC_RELEASE);
    return true;
}

bool setupSmmu()
{
    if (!mapRegion(kSmmu, kSmmuSize, gAudio.smmu)) return false;
    PadPlatformGuard guard(PadPlatformResource::AppsSmmu);
    if (!guard) return false;
    const uintptr_t base = gAudio.smmu.va;
    const uint32_t idr0 = rd32(base, 0x20);
    const uint32_t idr1 = rd32(base, 0x24);
    const uint32_t idr2 = rd32(base, 0x28);
    const unsigned count = (idr0 & 255u) > 128u ? 128u : (idr0 & 255u);
    const unsigned banks = idr1 & 255u;
    const unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    if (!(idr0 & (1u << 30)) || !(idr2 & (1u << 12)) || (idr1 >> 31) ||
        !count || banks < 2 || banks > 128 || (pages + banks) * 4096u > kSmmuSize) {
        gAudio.smmuMask = 0x010000u;
        return false;
    }

    // Track which context banks are already referenced by valid SMRs.
    bool usedBank[128]{};
    for (unsigned i = 0; i < count; ++i) {
        const uint32_t smr = rd32(base, 0x800u + 4u * i);
        if (!(smr & 0x80000000u)) continue;
        const uint32_t s2cr = rd32(base, 0xc00u + 4u * i);
        if (((s2cr >> 16) & 3u) == 0 && (s2cr & 255u) < banks) usedBank[s2cr & 255u] = true;
    }

    // Pick a free context bank (searching downward from banks - 2 so we never collide with
    // Wi-Fi on banks - 1 or Iris33/DPU at the low end) and program it for S1-bypass / S2-bypass.
    unsigned bank = banks;
    for (int b = static_cast<int>(banks) - 2; b >= 1; --b) {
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
        gAudio.smmuMask = 0x020000u;
        return false;
    }

    const uint32_t cb = (pages + bank) * 4096u;
    wr32(base, cb, 0u);
    wr32(base, 0x1800u + 4u * bank, 1u);       // CBA2R.VA64 = 1
    wr32(base, 0x1000u + 4u * bank, 0x10000u); // CBAR.TYPE = S1_TRANS_S2_BYPASS
    if (rd32(base, cb) != 0u || rd32(base, 0x1800u + 4u * bank) != 1u ||
        rd32(base, 0x1000u + 4u * bank) != 0x10000u) {
        gAudio.smmuMask = 0x030000u | (bank << 8);
        return false;
    }

    uint32_t mask = 0;
    for (unsigned s = 0; s < 3; ++s) {
        const uint16_t sid = kAudioStreams[s];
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
        if (conflict || (!reused && freeSlot >= count)) {
            gAudio.smmuMask = ((conflict ? 4u : 5u) << 16) | (bank << 8) | mask;
            continue;
        }
        if (!reused) {
            wr32(base, 0xc00u + 4u * freeSlot, bank);
            if (rd32(base, 0xc00u + 4u * freeSlot) != bank) continue;
            wr32(base, 0x800u + 4u * freeSlot, 0x80000000u | sid);
            if (rd32(base, 0x800u + 4u * freeSlot) != (0x80000000u | sid)) continue;
        }
        mask |= (1u << s);
    }
    gAudio.smmuMask = (bank << 8) | mask;
    return (mask & 1u) != 0;
}

bool setupPins()
{
    auto mapPin = [](unsigned gpio) -> uintptr_t {
        if (gAudio.pinCount >= 8 || !mapRegion(kTlmm + static_cast<uint64_t>(gpio) * 0x1000ULL, 0x1000, gAudio.pins[gAudio.pinCount]))
            return 0;
        return gAudio.pins[gAudio.pinCount++].va;
    };
    // QUP I2C Hub SE4 (gpio72/73) and SE7 (gpio78/79): func 1, 2 mA, pull-up (bits: pull=3, mux=1<<2, drv=0<<6)
    const unsigned i2cPins[4] = { 72, 73, 78, 79 };
    for (unsigned pin : i2cPins) {
        uintptr_t p = mapPin(pin);
        if (!p) return false;
        wr32(p, 0, (1u << 2) | 3u);
    }
    // Secondary TDM (gpio121..124): func 1, 6 mA (drv=2<<6); gpio124 has pull-down (pull=1)
    const unsigned tdmPins[4] = { 121, 122, 123, 124 };
    for (unsigned pin : tdmPins) {
        uintptr_t p = mapPin(pin);
        if (!p) return false;
        const uint32_t pull = (pin == 124) ? 1u : 0u;
        wr32(p, 0, (1u << 2) | (2u << 6) | pull);
    }
    return true;
}

bool setupClocks()
{
    if (!mapRegion(kGcc + 0x17000ULL, 0x1000, gAudio.gcc17) ||
        !mapRegion(kGcc + 0x23000ULL, 0x1000, gAudio.gcc23) ||
        !mapRegion(kGcc + 0x52000ULL, 0x1000, gAudio.gccVote))
        return false;

    // Configure SE4 and SE7 RCGs to 19.2 MHz BI_TCXO (parent 0, hid_div 0)
    for (uint32_t rcg : kGccRcg) {
        const uint32_t off = rcg & 0xfffu;
        wr32(gAudio.gcc17.va, off + 4u, 0u);
        wr32(gAudio.gcc17.va, off, rd32(gAudio.gcc17.va, off) | 1u);
        for (unsigned i = 0; i < 1000 && (rd32(gAudio.gcc17.va, off) & 1u); ++i) IODelay(5);
    }

    // Vote AHB, Core, SE4, SE7 clocks under the shared board QUP clock vote lock
    auto *voteReg = reinterpret_cast<volatile uint32_t *>(gAudio.gccVote.va + (kGccVoteOff & 0xfffu));
    if (padUpdateQupSerialVotes(voteReg, kGccVoteBits, kGccVoteBits) == UINT32_MAX) return false;

    bool ok = false;
    for (unsigned i = 0; i < 2000 && !ok; ++i) {
        ok = true;
        for (uint32_t reg : kGccHalts) {
            const uintptr_t page = ((reg >> 12) == 0x23u) ? gAudio.gcc23.va : gAudio.gcc17.va;
            const uint32_t v = rd32(page, reg & 0xfffu);
            if ((v & (1u << 31)) && !(v & 2u)) ok = false;
        }
        if (!ok) IODelay(10);
    }
    return ok;
}

bool setupBus(unsigned b)
{
    if (!mapRegion(kSe[b], kSeSize, gAudio.se[b])) return false;
    const uintptr_t se = gAudio.se[b].va;
    const uint32_t proto = (rd32(se, GENI_FW_REVISION) >> 8) & 0xffu;
    gAudio.busCfg[b] = (proto << 24) | (rd32(se, GENI_CLK_CFG) & 0xffffffu);
    if (proto != GENI_PROTO_I2C) return false;

    // QUP I2C Hub RTL-based SE setup (from stock i2c-msm-geni.ko geni_se_init + geni_i2c_prepare):
    // Enable SE clock gating/outputs, keep external IRQ line masked, and program 400 kHz hub timing.
    wr32(se, 0x28u, rd32(se, 0x28u) | 0x7fu);   // GENI_CGC_CTRL
    wr32(se, 0xe30u, rd32(se, 0xe30u) | 0xfu);  // SE_DMA_GENERAL_CFG
    wr32(se, 0x24u, 0x7fu);                     // GENI_OUTPUT_CTRL
    wr32(se, 0x20u, 1u);                        // GENI_FORCE_DEFAULT_REG
    wr32(se, 0xe18u, 0u);                       // SE_GSI_EVENT_EN
    wr32(se, GENI_SE_IRQ_EN, rd32(se, GENI_SE_IRQ_EN) & ~GENI_SE_M_IRQ_EN);
    wr32(se, GENI_CLK_CFG, kHubClkCfg);
    wr32(se, GENI_SCL_COUNTERS, kHubSclCounters);

    const GeniIo io = { ioRd, ioWr, reinterpret_cast<void *>(se) };
    uint32_t cfg = 0;
    if (geni_i2c_prepare(&gAudio.bus[b], &io, 0x34, &cfg) != 0) return false;
    gAudio.busCfg[b] = cfg;
    return true;
}

bool setupAmps()
{
    uint32_t found = 0;
    for (unsigned i = 0; i < PAD_AW_AMPS; ++i) {
        uint16_t id = 0;
        if (pad_aw_init_amp(&kAwIo, i, &id) == 0) {
            gAudio.ampIds[i] = id;
            found |= (1u << i);
        } else {
            gAudio.ampIds[i] = id;
        }
    }
    gAudio.ampsFound = found;
    return found != 0;
}

void powerUpAmps()
{
    uint32_t locked = 0;
    for (unsigned i = 0; i < PAD_AW_AMPS; ++i) {
        if (!(gAudio.ampsFound & (1u << i))) continue;
        uint16_t st = 0;
        if (pad_aw_power_up_amp(&kAwIo, i, &st) == 0) locked |= (1u << i);
        gAudio.ampSysst[i] = st;
    }
    gAudio.ampsLocked = locked;
}

void powerDownAmps()
{
    for (unsigned i = 0; i < PAD_AW_AMPS; ++i) {
        if (!(gAudio.ampsFound & (1u << i))) continue;
        (void)pad_aw_power_down_amp(&kAwIo, i);
    }
}

void refreshAmpStatus()
{
    uint32_t locked = 0;
    for (unsigned i = 0; i < PAD_AW_AMPS; ++i) {
        if (!(gAudio.ampsFound & (1u << i))) continue;
        uint16_t st = 0, irq = 0;
        if (pad_aw_read_status(&kAwIo, i, &st, &irq) == 0) {
            gAudio.ampSysst[i] = st;
            if ((st & PAD_AW_SYSST_PLL_MASK) == PAD_AW_SYSST_PLL_MASK) locked |= (1u << i);
        }
    }
    gAudio.ampsLocked = locked;
}

bool openGraphs()
{
    uint8_t b[GPR_MAX_PACKET];
    const PadArFormat fmt = { kRate, 32u, kTdmChannels };
    if (!runCommand(pad_ar_open_speaker_device(b, sizeof(b), kPort, ++gAudio.token), b, PAD_AR_OP_GRAPH_OPEN)) { setStage(-54); return false; }
    if (!runCommand(pad_ar_config_speaker_device(b, sizeof(b), kPort, ++gAudio.token, &fmt), b, PAD_AR_OP_SET_CFG)) { setStage(-55); return false; }
    if (!runCommand(pad_ar_open_playback_stream(b, sizeof(b), kPort, ++gAudio.token), b, PAD_AR_OP_GRAPH_OPEN)) { setStage(-56); return false; }
    if (!runCommand(pad_ar_config_playback_stream(b, sizeof(b), kPort, ++gAudio.token, &fmt), b, PAD_AR_OP_SET_CFG)) { setStage(-57); return false; }
    if (!runCommand(pad_ar_config_playback_shmem(b, sizeof(b), kPort, ++gAudio.token, &fmt), b, PAD_AR_OP_SET_CFG)) { setStage(-58); return false; }
    if (!runCommand(pad_ar_map(b, sizeof(b), kPort, ++gAudio.token, gAudio.dspAddr, kBufferBytes), b, PAD_AR_OP_MEM_MAP)) { setStage(-53); return false; }
    return true;
}

bool graphLifecycle(uint32_t opcode)
{
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t first = (opcode == PAD_AR_OP_GRAPH_STOP) ? PAD_AR_SG_PLAY : PAD_AR_SG_SPEAKER;
    const uint32_t second = (first == PAD_AR_SG_PLAY) ? PAD_AR_SG_SPEAKER : PAD_AR_SG_PLAY;
    const bool a = runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, opcode, first), b, opcode);
    const bool c = runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, opcode, second), b, opcode);
    return a && c;
}

uint64_t framesSinceAt(uint64_t anchor, uint64_t now)
{
    if (now <= anchor) return 0;
    const uint64_t dt = now - anchor;
    const uint64_t q32 = gAudio.ctl ? gAudio.ctl->ticks_per_frame_q32 : 0;
    if ((q32 & 0xffffffffULL) == 0 && (q32 >> 32) != 0) {
        return dt / (q32 >> 32);
    }
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(dt, &ns);
    return (ns / 1000000ULL) * (kRate / 1000ULL) + ((ns % 1000000ULL) * (kRate / 1000ULL)) / 1000000ULL;
}

uint64_t framesNow()
{
    const uint64_t anchor = (gAudio.clk && gAudio.clk[PadAudioClkSpeaker].anchor_host)
                                ? gAudio.clk[PadAudioClkSpeaker].anchor_host
                                : (gAudio.ctl ? gAudio.ctl->out_anchor_host : 0);
    return framesSinceAt(anchor, mach_absolute_time());
}

// With timebase-hz=24000000, mach_absolute_time() runs at Apple's native 24.0 MHz
// (exact 500 ticks/frame @ 48 kHz), so ADSP DMA wraps lock 1:1 to 4096-frame periods
// from Wrap 1 onward with zero startup slew and zero multi-client rate mismatch.
static inline uint64_t slewTargetHwFrames(uint64_t wrap)
{
    return wrap * PAD_AUDIO_ZTS_PERIOD_FRAMES;
}

void clkStartSession(unsigned idx)
{
    if (!gAudio.clk || idx >= PadAudioClkCount) return;
    PadAudioClockEntry *ce = &gAudio.clk[idx];
    const uint64_t anchor = mach_absolute_time();
    const uint32_t s = __atomic_load_n(&ce->seq, __ATOMIC_RELAXED);
    __atomic_store_n(&ce->seq, (s & ~1u) + 1u, __ATOMIC_RELEASE);
    ce->active = 0;
    ce->seed = ce->seed + 1u;
    ce->anchor_host = anchor;
    ce->sample_time = 0;
    ce->host_time = anchor;
    ce->wrap_count = 0;
    __atomic_store_n(&ce->seq, (s & ~1u) + 2u, __ATOMIC_RELEASE);
    __atomic_fetch_add(&gAudio.outSync[idx].reqEpoch, 1u, __ATOMIC_ACQ_REL);
}

void resetOutStreamSync(unsigned idx, bool alreadyRunning)
{
    auto &st = gAudio.outSync[idx];
    st.activeEpoch = __atomic_load_n(&st.reqEpoch, __ATOMIC_ACQUIRE);
    st.activeAnchor = (gAudio.clk && gAudio.clk[idx].anchor_host) ? gAudio.clk[idx].anchor_host : mach_absolute_time();
    st.readFrame = 0;
    st.lastWriteDoneHost = 0;
    st.prevDmaFrames = 0;
    st.prevDmaHost = 0;
    st.wrapCount = 0;
    st.lastPubHost = st.activeAnchor;
    st.pacedStreak = alreadyRunning ? 2u : 0u;
    st.dmaLatched = false;
    st.fadeInPending = true;
    st.fadeOutPending = false;
    st.idleSilence = false;
}

void onOutputDmaTick(unsigned idx, uint64_t dmaFrames, uint64_t nowHost)
{
    if (!gAudio.clk || idx >= PadAudioClkCount || !nowHost) return;
    auto &st = gAudio.outSync[idx];
    // Never publish stale wrap counts into a newly started StartIO session before
    // serveLoop/pump resets outSync for the new reqEpoch (prevents negative sample diff).
    if (st.activeEpoch != __atomic_load_n(&st.reqEpoch, __ATOMIC_ACQUIRE)) return;
    if (!st.prevDmaHost) {
        st.prevDmaFrames = dmaFrames;
        st.prevDmaHost = nowHost;
        return;
    }
    const uint64_t nextWrap = st.wrapCount + 1u;
    if (dmaFrames >= slewTargetHwFrames(nextWrap) && dmaFrames > st.prevDmaFrames) {
        uint64_t wraps = nextWrap;
        while (dmaFrames >= slewTargetHwFrames(wraps + 1u)) {
            ++wraps;
        }
        const uint64_t targetHw = slewTargetHwFrames(wraps);
        const uint64_t targetSample = wraps * PAD_AUDIO_ZTS_PERIOD_FRAMES;
        uint64_t wrapHost = nowHost;
        if (targetHw > st.prevDmaFrames && targetHw <= dmaFrames && nowHost >= st.prevDmaHost) {
            const uint64_t df = dmaFrames - st.prevDmaFrames;
            const uint64_t dt = nowHost - st.prevDmaHost;
            const uint64_t step = targetHw - st.prevDmaFrames;
            const uint64_t q = dt / df;
            const uint64_t r = dt % df;
            wrapHost = st.prevDmaHost + q * step + (r * step) / df;
        }
        // Phase-lock wrapHost to ADSP DMA while clamping GLINK IRQ burst jitter to +/-0.2%
        // (+/-170 us per 85.3 ms wrap, tracking up to +/-2000 ppm drift) so CoreAudio's
        // HALS_IORawClock never sees consecutive-wrap host-time outliers (TimeStampOutOfLine).
        const uint64_t tpfQ32 = gAudio.ctl ? gAudio.ctl->ticks_per_frame_q32 : (500ULL << 32);
        const uint64_t periodTicks = (tpfQ32 >> 32) * PAD_AUDIO_ZTS_PERIOD_FRAMES +
            (((tpfQ32 & 0xffffffffULL) * PAD_AUDIO_ZTS_PERIOD_FRAMES) >> 32);
        const uint64_t stepWraps = wraps - st.wrapCount;
        if (periodTicks && stepWraps && st.lastPubHost) {
            const uint64_t expectedHost = st.lastPubHost + stepWraps * periodTicks;
            const uint64_t maxDelta = (stepWraps * periodTicks) / 500u;
            if (wrapHost > expectedHost + maxDelta) wrapHost = expectedHost + maxDelta;
            else if (wrapHost + maxDelta < expectedHost) wrapHost = expectedHost - maxDelta;
        }
        if (wrapHost > nowHost) wrapHost = nowHost;
        if (wrapHost <= st.lastPubHost) wrapHost = st.lastPubHost + 1u;
        st.wrapCount = wraps;
        st.lastPubHost = wrapHost;

        PadAudioClockEntry *ce = &gAudio.clk[idx];
        const uint32_t s = __atomic_load_n(&ce->seq, __ATOMIC_RELAXED);
        __atomic_store_n(&ce->seq, (s & ~1u) + 1u, __ATOMIC_RELEASE);
        ce->sample_time = targetSample;
        ce->host_time = wrapHost;
        ce->wrap_count = wraps;
        ce->active = 1u;
        __atomic_store_n(&ce->seq, (s & ~1u) + 2u, __ATOMIC_RELEASE);
    }
    st.prevDmaFrames = dmaFrames;
    st.prevDmaHost = nowHost;
}

void noteWriteDonePacing(unsigned idx, uint64_t rxHost)
{
    auto &st = gAudio.outSync[idx];
    if (st.lastWriteDoneHost != 0 && rxHost >= st.lastWriteDoneHost &&
        (rxHost - st.lastWriteDoneHost) >= gAudio.pacedMinTicks) {
        if (st.pacedStreak < 8u) st.pacedStreak++;
    } else if (st.lastWriteDoneHost != 0) {
        st.pacedStreak = 0;
    }
    st.lastWriteDoneHost = rxHost;
}

// Expands 480 stereo S16 frames from the shared ring into 8-slot S32 TDM frames:
//   Left  -> slots 0 (L-Top), 2 (L-Bot), 6 (L-High)
//   Right -> slots 1 (R-Top), 3 (R-Bot), 5 (R-High)
//   Slots 4, 7 -> 0
bool submitSpeakerPeriod(uint64_t seqId, uint64_t startFrame, bool silence, bool fadeIn, bool fadeOut)
{
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t slot = static_cast<uint32_t>(seqId % kSlots);
    int32_t *dst = reinterpret_cast<int32_t *>(gAudio.bufferVa + slot * kSlotStride);
    int32_t peak = 0;

    if (silence) {
        memset(dst, 0, kTdmPeriodBytes);
    } else {
        const uint32_t at = static_cast<uint32_t>(startFrame % kRingFrames);
        for (uint32_t i = 0; i < kPeriodFrames; ++i) {
            const uint32_t idx = (at + i) % kRingFrames;
            int16_t l16 = 0, r16 = 0;
            if (gAudio.tone) {
                l16 = gAudio.out[2u * idx];
                r16 = gAudio.out[2u * idx + 1u];
            } else {
                const uint32_t pair = __atomic_exchange_n(
                    reinterpret_cast<uint32_t *>(&gAudio.out[2u * idx]), 0u, __ATOMIC_ACQ_REL);
                l16 = static_cast<int16_t>(pair & 0xFFFFu);
                r16 = static_cast<int16_t>(pair >> 16);
                if (fadeIn) {
                    l16 = static_cast<int16_t>((static_cast<int32_t>(l16) * static_cast<int32_t>(i)) / static_cast<int32_t>(kPeriodFrames));
                    r16 = static_cast<int16_t>((static_cast<int32_t>(r16) * static_cast<int32_t>(i)) / static_cast<int32_t>(kPeriodFrames));
                } else if (fadeOut) {
                    const int32_t rem = static_cast<int32_t>(kPeriodFrames - 1u - i);
                    l16 = static_cast<int16_t>((static_cast<int32_t>(l16) * rem) / static_cast<int32_t>(kPeriodFrames));
                    r16 = static_cast<int16_t>((static_cast<int32_t>(r16) * rem) / static_cast<int32_t>(kPeriodFrames));
                }
                const int32_t al = l16 < 0 ? -static_cast<int32_t>(l16) : static_cast<int32_t>(l16);
                const int32_t ar = r16 < 0 ? -static_cast<int32_t>(r16) : static_cast<int32_t>(r16);
                if (al > peak) peak = al;
                if (ar > peak) peak = ar;
            }
            const int32_t l32 = static_cast<int32_t>(l16) << 16;
            const int32_t r32 = static_cast<int32_t>(r16) << 16;
            int32_t *f = dst + i * kTdmChannels;
            f[0] = l32;
            f[1] = r32;
            f[2] = l32;
            f[3] = r32;
            f[4] = 0;
            f[5] = r32;
            f[6] = l32;
            f[7] = 0;
        }

        if (!gAudio.tone) {
            if (static_cast<uint32_t>(peak) > gAudio.peakOut) gAudio.peakOut = static_cast<uint32_t>(peak);
            uint64_t recent = 0;
            nanoseconds_to_absolutetime(100000000ULL, &recent);
            const uint64_t wHost = __atomic_load_n(&gAudio.ctl->out_written_host, __ATOMIC_ACQUIRE);
            const uint64_t wEnd = __atomic_load_n(&gAudio.ctl->out_written, __ATOMIC_ACQUIRE);
            if ((gAudio.want & ShengAudioOutputRunning) &&
                mach_absolute_time() - wHost < recent &&
                wEnd < startFrame + kPeriodFrames) {
                gAudio.ctl->out_late = gAudio.ctl->out_late + 1;
            }
        }
    }

    cacheClean(dst, kTdmPeriodBytes);
    if (!sendPacket(b, pad_ar_write(b, sizeof(b), kPort, static_cast<uint32_t>(seqId),
                                    gAudio.dspAddr + slot * kSlotStride, gAudio.handle, kTdmPeriodBytes)))
        return false;
    gAudio.sentPeriods = gAudio.sentPeriods + 1;
    gAudio.inFlight++;
    return true;
}

void pumpSpeakerOutput()
{
    auto &st = gAudio.outSync[PadAudioClkSpeaker];
    const bool requested = (__atomic_load_n(&gAudio.want, __ATOMIC_ACQUIRE) & ShengAudioOutputRunning) != 0;
    if (requested && __atomic_load_n(&st.reqEpoch, __ATOMIC_ACQUIRE) != st.activeEpoch) {
        resetOutStreamSync(PadAudioClkSpeaker, true);
        if (gAudio.ctl) gAudio.ctl->out_written = 0;
    }
    while (gAudio.running && gAudio.inFlight < kInFlight) {
        if (gAudio.tone) {
            if (!submitSpeakerPeriod(gAudio.next, gAudio.next * kPeriodFrames, false, false, false)) break;
            gAudio.next++;
            continue;
        }
        if (!requested) {
            if (st.fadeOutPending && st.dmaLatched) {
                if (!submitSpeakerPeriod(gAudio.next, st.readFrame, false, false, true)) break;
                st.readFrame += kPeriodFrames;
                st.fadeOutPending = false;
                st.idleSilence = true;
            } else {
                if (!submitSpeakerPeriod(gAudio.next, 0, true, false, false)) break;
            }
            gAudio.next++;
            continue;
        }
        const uint64_t submitHost = (gAudio.inFlight + 1u == kInFlight && st.lastWriteDoneHost)
            ? st.lastWriteDoneHost : mach_absolute_time();
        if (!st.dmaLatched) {
            const uint64_t elapsed = framesSinceAt(st.activeAnchor, submitHost);
            if (elapsed < PAD_AUDIO_OUT_READ_LAG_INIT || (st.pacedStreak < 2u && elapsed < 19200u)) {
                if (!submitSpeakerPeriod(gAudio.next, 0, true, false, false)) break;
                gAudio.next++;
                continue;
            }
            st.readFrame = elapsed - PAD_AUDIO_OUT_READ_LAG_INIT;
            st.dmaLatched = true;
        }
        if (!submitSpeakerPeriod(gAudio.next, st.readFrame, false, st.fadeInPending, false)) break;
        st.fadeInPending = false;
        st.readFrame += kPeriodFrames;
        gAudio.next++;
        onOutputDmaTick(PadAudioClkSpeaker, st.readFrame + (PAD_AUDIO_OUT_READ_LAG_INIT - kPeriodFrames), submitHost);
    }
}

void updateAdspActive()
{
    if (opd2404_adsp_audio_set_active)
        opd2404_adsp_audio_set_active(gAudio.running || gAudio.capturing || gAudio.dpRunning || gAudio.hphRunning);
}

void syncCapture()
{
    const int64_t gap = static_cast<int64_t>(framesNow()) - static_cast<int64_t>(gAudio.capPos);
    if (gAudio.capDone < 2u * kInFlight) return;
    if (gAudio.capDone == 2u * kInFlight) { gAudio.baseCapture = gap; return; }
    constexpr int64_t kDriftLimit = 3 * static_cast<int64_t>(kPeriodFrames);
    if (gap - gAudio.baseCapture > kDriftLimit || gAudio.baseCapture - gap > kDriftLimit) {
        gAudio.capPos = static_cast<uint64_t>(static_cast<int64_t>(gAudio.capPos) + gap - gAudio.baseCapture);
        gAudio.capResyncs = gAudio.capResyncs + 1;
    }
}

bool askCapture(uint64_t n)
{
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t slot = static_cast<uint32_t>(n % kCapSlots);
    if (!sendPacket(b, pad_ar_read(b, sizeof(b), kPort, static_cast<uint32_t>(n),
                                   gAudio.dspAddr + kCapOffset + slot * kCapSlotStride, gAudio.handle, kCapBytes)))
        return false;
    gAudio.capAsked = gAudio.capAsked + 1;
    gAudio.capInFlight++;
    return true;
}

void startInput()
{
    if (gAudio.capturing || !gAudio.micReady) return;
    if (opd2404_adsp_audio_set_active) opd2404_adsp_audio_set_active(true);
    uint8_t b[GPR_MAX_PACKET];
    for (uint32_t sg : kMicUp) {
        if (!runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_PREPARE, sg), b, PAD_AR_OP_GRAPH_PREPARE)) {
            updateAdspActive();
            return;
        }
    }
    for (uint32_t sg : kMicUp) {
        if (!runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_START, sg), b, PAD_AR_OP_GRAPH_START)) {
            updateAdspActive();
            return;
        }
    }
    ShengAudioControl *c = gAudio.ctl;
    gAudio.capPos = framesNow();
    c->in_written = gAudio.capPos;
    c->in_frames = 0;
    memset(gAudio.in, 0, kRingFrames * PAD_AUDIO_IN_CHANNELS * 2u);
    gAudio.capNext = gAudio.capDone = 0;
    gAudio.capInFlight = 0;
    gAudio.capturing = true;
    while (gAudio.capInFlight < kInFlight && askCapture(gAudio.capNext)) gAudio.capNext++;
    __atomic_or_fetch(&c->state, ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    gAudio.capStarts = gAudio.capStarts + 1;
}

void stopInput()
{
    if (!gAudio.capturing) return;
    gAudio.capturing = false;
    uint8_t b[GPR_MAX_PACKET];
    for (uint32_t sg : kMicDown)
        (void)runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_STOP, sg), b, PAD_AR_OP_GRAPH_STOP);
    __atomic_and_fetch(&gAudio.ctl->state, ~ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    gAudio.capStops = gAudio.capStops + 1;
    updateAdspActive();
}

void handleCaptured(const PadArAnswer &a)
{
    if (gAudio.capInFlight) gAudio.capInFlight--;
    gAudio.capLastStatus = static_cast<int32_t>(a.status);
    __asm__ volatile("dsb sy" ::: "memory");
    const uint64_t rel = (a.address >= gAudio.dspAddr + kCapOffset) ? (a.address - (gAudio.dspAddr + kCapOffset)) : 0;
    const uint32_t slot = static_cast<uint32_t>((rel / kCapSlotStride) % kCapSlots);
    const uint32_t offset = a.offset < kCapBytes ? (a.offset & ~3u) : 0u;
    const uint32_t bytes = a.data_bytes < (kCapBytes - offset) ? a.data_bytes : (kCapBytes - offset);
    const int16_t *src = reinterpret_cast<const int16_t *>(gAudio.bufferVa + kCapOffset + slot * kCapSlotStride + offset);
    const uint32_t frames = bytes / (PAD_AUDIO_IN_CHANNELS * 2u);
    syncCapture();
    const uint64_t t = gAudio.capPos;
    uint32_t peak = 0;
    for (uint32_t i = 0; i < frames; ++i) {
        const uint32_t idx = static_cast<uint32_t>((t + i) % kRingFrames);
        const int16_t s0 = src[2u * i];
        const int16_t s1 = src[2u * i + 1u];
        gAudio.in[2u * idx] = s0;
        gAudio.in[2u * idx + 1u] = s1;
        const uint32_t a0 = static_cast<uint32_t>(s0 < 0 ? -static_cast<int32_t>(s0) : static_cast<int32_t>(s0));
        const uint32_t a1 = static_cast<uint32_t>(s1 < 0 ? -static_cast<int32_t>(s1) : static_cast<int32_t>(s1));
        if (a0 > peak) peak = a0;
        if (a1 > peak) peak = a1;
    }
    if (peak > gAudio.capPeak) gAudio.capPeak = peak;
    gAudio.capPos = t + frames;
    gAudio.ctl->in_written = gAudio.capPos;
    gAudio.capDone++;
    gAudio.capBack = gAudio.capBack + 1;
    gAudio.ctl->in_frames = gAudio.ctl->in_frames + frames;
    if (gAudio.capturing) {
        while (gAudio.capInFlight < kInFlight && askCapture(gAudio.capNext)) gAudio.capNext++;
    }
}

void startOutput()
{
    if (gAudio.running) return;
    if (opd2404_adsp_audio_set_active) opd2404_adsp_audio_set_active(true);

    // Prepare & start AudioReach TDM graphs first so LPAIF Secondary TDM BCLK/WS are live for AW88261 PLL lock!
    if (!graphLifecycle(PAD_AR_OP_GRAPH_PREPARE) || !graphLifecycle(PAD_AR_OP_GRAPH_START)) {
        updateAdspActive();
        return;
    }
    IOSleep(5);
    powerUpAmps();

    ShengAudioControl *c = gAudio.ctl;
    if (!gAudio.tone) {
        memset(gAudio.out, 0, kRingFrames * kOutChannels * 2u);
        c->out_written = 0;
    }
    resetOutStreamSync(PadAudioClkSpeaker, false);
    gAudio.next = gAudio.done = gAudio.first = 0;
    c->out_frames = 0;
    gAudio.inFlight = 0;
    gAudio.statusRead = false;
    gAudio.running = true;
    pumpSpeakerOutput();
    __atomic_or_fetch(&c->state, ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    gAudio.starts = gAudio.starts + 1;
}

void stopOutput()
{
    if (!gAudio.running) return;
    gAudio.running = false;
    powerDownAmps();
    graphLifecycle(PAD_AR_OP_GRAPH_STOP);
    __atomic_and_fetch(&gAudio.ctl->state, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    gAudio.stops = gAudio.stops + 1;
    updateAdspActive();
}

// ---- DisplayPort External Audio (AudioReach DISPLAY_PORT-RX + DPTX0) ----
bool openDpGraphs()
{
    uint8_t b[GPR_MAX_PACKET];
    const PadArFormat fmt = { kRate, 16u, kOutChannels };
    gAudio.dpStage = 1;
    if (!runCommand(pad_ar_open_dp_device(b, sizeof(b), kPort, ++gAudio.token), b, PAD_AR_OP_GRAPH_OPEN)) {
        gAudio.dpLastStatus = gAudio.lastStatus;
        gAudio.dpStage = -1;
        return false;
    }
    gAudio.dpStage = 2;
    if (!runCommand(pad_ar_config_dp_device(b, sizeof(b), kPort, ++gAudio.token, &fmt, 0u), b, PAD_AR_OP_SET_CFG)) {
        gAudio.dpLastStatus = gAudio.lastStatus;
        gAudio.dpStage = -2;
        return false;
    }
    gAudio.dpStage = 3;
    if (!runCommand(pad_ar_open_dp_stream(b, sizeof(b), kPort, ++gAudio.token), b, PAD_AR_OP_GRAPH_OPEN)) {
        gAudio.dpLastStatus = gAudio.lastStatus;
        gAudio.dpStage = -3;
        return false;
    }
    gAudio.dpStage = 4;
    if (!runCommand(pad_ar_config_dp_stream(b, sizeof(b), kPort, ++gAudio.token, &fmt), b, PAD_AR_OP_SET_CFG)) {
        gAudio.dpLastStatus = gAudio.lastStatus;
        gAudio.dpStage = -4;
        return false;
    }
    gAudio.dpStage = 5;
    if (!runCommand(pad_ar_config_dp_shmem(b, sizeof(b), kPort, ++gAudio.token, &fmt), b, PAD_AR_OP_SET_CFG)) {
        gAudio.dpLastStatus = gAudio.lastStatus;
        gAudio.dpStage = -5;
        return false;
    }
    gAudio.dpStage = 6;
    gAudio.dpReady = true;
    return true;
}

bool submitDpPeriod(uint64_t seqId, uint64_t startFrame, bool silence, bool fadeIn, bool fadeOut)
{
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t slot = static_cast<uint32_t>(seqId % kDpSlots);
    int16_t *dst = reinterpret_cast<int16_t *>(gAudio.bufferVa + kDpOffset + slot * kDpSlotStride);
    int32_t peak = 0;
    if (silence) {
        memset(dst, 0, kDpBytes);
    } else {
        uint64_t t = startFrame;
        for (uint32_t i = 0; i < kPeriodFrames; ++i, ++t) {
            const uint32_t pair = __atomic_exchange_n(
                reinterpret_cast<uint32_t *>(&gAudio.dpOut[2u * (t % kRingFrames)]), 0u, __ATOMIC_ACQ_REL);
            int16_t l16 = static_cast<int16_t>(pair & 0xFFFFu);
            int16_t r16 = static_cast<int16_t>(pair >> 16);
            if (fadeIn) {
                l16 = static_cast<int16_t>((static_cast<int32_t>(l16) * static_cast<int32_t>(i)) / static_cast<int32_t>(kPeriodFrames));
                r16 = static_cast<int16_t>((static_cast<int32_t>(r16) * static_cast<int32_t>(i)) / static_cast<int32_t>(kPeriodFrames));
            } else if (fadeOut) {
                const int32_t rem = static_cast<int32_t>(kPeriodFrames - 1u - i);
                l16 = static_cast<int16_t>((static_cast<int32_t>(l16) * rem) / static_cast<int32_t>(kPeriodFrames));
                r16 = static_cast<int16_t>((static_cast<int32_t>(r16) * rem) / static_cast<int32_t>(kPeriodFrames));
            }
            const int32_t al = l16 < 0 ? -static_cast<int32_t>(l16) : static_cast<int32_t>(l16);
            const int32_t ar = r16 < 0 ? -static_cast<int32_t>(r16) : static_cast<int32_t>(r16);
            if (al > peak) peak = al;
            if (ar > peak) peak = ar;
            dst[2u * i] = l16;
            dst[2u * i + 1u] = r16;
        }
        if (static_cast<uint32_t>(peak) > gAudio.dpPeak) gAudio.dpPeak = static_cast<uint32_t>(peak);
        uint64_t recent = 0;
        nanoseconds_to_absolutetime(100000000ULL, &recent);
        const uint64_t wHost = __atomic_load_n(&gAudio.dpCtl->dp_out_written_host, __ATOMIC_ACQUIRE);
        const uint64_t wEnd = __atomic_load_n(&gAudio.dpCtl->dp_out_written, __ATOMIC_ACQUIRE);
        if ((gAudio.want & PadAudioDpRunning) &&
            mach_absolute_time() - wHost < recent &&
            wEnd < startFrame + kPeriodFrames) {
            gAudio.dpCtl->dp_out_late = gAudio.dpCtl->dp_out_late + 1;
        }
    }
    cacheClean(dst, kDpBytes);
    if (!sendPacket(b, pad_ar_dp_write(b, sizeof(b), kPort, static_cast<uint32_t>(seqId),
                                       gAudio.dspAddr + kDpOffset + slot * kDpSlotStride, gAudio.handle, kDpBytes)))
        return false;
    gAudio.dpSent = gAudio.dpSent + 1;
    gAudio.dpInFlight++;
    return true;
}

void pumpDpOutput()
{
    auto &st = gAudio.outSync[PadAudioClkDp];
    const bool requested = (__atomic_load_n(&gAudio.want, __ATOMIC_ACQUIRE) & PadAudioDpRunning) != 0;
    while (gAudio.dpRunning && gAudio.dpInFlight < kInFlight) {
        if (!requested) {
            if (st.fadeOutPending && st.dmaLatched) {
                if (!submitDpPeriod(gAudio.dpNext, st.readFrame, false, false, true)) break;
                st.readFrame += kPeriodFrames;
                st.fadeOutPending = false;
                st.idleSilence = true;
            } else {
                if (!submitDpPeriod(gAudio.dpNext, 0, true, false, false)) break;
            }
            gAudio.dpNext++;
            continue;
        }
        const uint64_t submitHost = (gAudio.dpInFlight + 1u == kInFlight && st.lastWriteDoneHost)
            ? st.lastWriteDoneHost : mach_absolute_time();
        if (!st.dmaLatched) {
            const uint64_t elapsed = framesSinceAt(st.activeAnchor, submitHost);
            if (elapsed < PAD_AUDIO_OUT_READ_LAG_INIT || (st.pacedStreak < 2u && elapsed < 19200u)) {
                if (!submitDpPeriod(gAudio.dpNext, 0, true, false, false)) break;
                gAudio.dpNext++;
                continue;
            }
            st.readFrame = elapsed - PAD_AUDIO_OUT_READ_LAG_INIT;
            st.dmaLatched = true;
        }
        if (!submitDpPeriod(gAudio.dpNext, st.readFrame, false, st.fadeInPending, false)) break;
        st.fadeInPending = false;
        st.readFrame += kPeriodFrames;
        gAudio.dpNext++;
        onOutputDmaTick(PadAudioClkDp, st.readFrame + (PAD_AUDIO_OUT_READ_LAG_INIT - kPeriodFrames), submitHost);
    }
}

void startDpOutput()
{
    if (gAudio.dpRunning || !gAudio.dpReady) return;
    if (!opd2404_dp_audio_is_available() || !opd2404_dp_audio_prepare(kOutChannels)) return;
    if (opd2404_adsp_audio_set_active) opd2404_adsp_audio_set_active(true);
    uint8_t b[GPR_MAX_PACKET];
    for (uint32_t sg : kDpUp) {
        if (!runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_PREPARE, sg), b, PAD_AR_OP_GRAPH_PREPARE)) {
            gAudio.dpLastStatus = gAudio.lastStatus;
            opd2404_dp_audio_shutdown();
            updateAdspActive();
            return;
        }
    }
    for (uint32_t sg : kDpUp) {
        if (!runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_START, sg), b, PAD_AR_OP_GRAPH_START)) {
            gAudio.dpLastStatus = gAudio.lastStatus;
            opd2404_dp_audio_shutdown();
            updateAdspActive();
            return;
        }
    }
    memset(gAudio.dpOut, 0, kRingFrames * kOutChannels * 2u);
    gAudio.dpCtl->dp_out_written = 0;
    resetOutStreamSync(PadAudioClkDp, false);
    gAudio.dpNext = gAudio.dpDone = gAudio.dpFirst = 0;
    gAudio.dpCtl->dp_out_frames = 0;
    gAudio.dpInFlight = 0;
    gAudio.dpRunning = true;
    pumpDpOutput();
    __atomic_or_fetch(&gAudio.ctl->state, PadAudioDpRunning, __ATOMIC_ACQ_REL);
    gAudio.dpStarts = gAudio.dpStarts + 1;
}

void stopDpOutput()
{
    if (!gAudio.dpRunning) return;
    gAudio.dpRunning = false;
    uint8_t b[GPR_MAX_PACKET];
    for (uint32_t sg : kDpDown)
        (void)runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_STOP, sg), b, PAD_AR_OP_GRAPH_STOP);
    opd2404_dp_audio_shutdown();
    __atomic_and_fetch(&gAudio.ctl->state, ~PadAudioDpRunning, __ATOMIC_ACQ_REL);
    gAudio.dpStops = gAudio.dpStops + 1;
    updateAdspActive();
}

void refreshDpAvailability()
{
    if (!gAudio.ctl || !gAudio.dpCtl) return;
    const bool avail = gAudio.dpReady && opd2404_dp_audio_is_available();
    const uint32_t prev = __atomic_load_n(&gAudio.ctl->state, __ATOMIC_ACQUIRE);
    if (avail) {
        char mfg[4]{}, mon[16]{};
        uint16_t prod = 0;
        uint8_t wCm = 0, hCm = 0;
        opd2404_dp_get_identity(mfg, &prod, &wCm, &hCm, mon);
        char desired[32]{};
        if (mon[0]) snprintf(desired, sizeof(desired), "%s", mon);
        else strlcpy(desired, "DisplayPort Audio", sizeof(desired));
        if (strncmp(gAudio.dpCtl->dp_name, desired, sizeof(gAudio.dpCtl->dp_name)) != 0) {
            strlcpy(gAudio.dpCtl->dp_name, desired, sizeof(gAudio.dpCtl->dp_name));
            gAudio.dpCtl->dp_name_seq = gAudio.dpCtl->dp_name_seq + 1;
        }
        if (!(prev & PadAudioDpAvailable))
            __atomic_or_fetch(&gAudio.ctl->state, PadAudioDpAvailable, __ATOMIC_ACQ_REL);
    } else {
        if (prev & PadAudioDpAvailable)
            __atomic_and_fetch(&gAudio.ctl->state, ~PadAudioDpAvailable, __ATOMIC_ACQ_REL);
        if (gAudio.dpRunning) stopDpOutput();
    }
}

// ---- USB-C Analog Headset (WCD939x RX SWR + LPASS RX Macro + CODEC_DMA_SINK + WCD-USBSS) ----
uint8_t rxSwrNextId()
{
    gAudio.rxSwrId = gAudio.rxSwrId < 14 ? static_cast<uint8_t>(gAudio.rxSwrId + 1) : 0u;
    return gAudio.rxSwrId;
}

bool rxSwrWrite(uint8_t dev, uint16_t reg, uint8_t value)
{
    const uintptr_t m = gAudio.swrRx.va;
    if (!m) return false;
    for (unsigned i = 0; i < 100 && ((rd32(m, 0x5050) >> 8) & 0x1fu) >= 8u; ++i) IODelay(50);
    wr32(m, 0x5020, static_cast<uint32_t>(reg) | (static_cast<uint32_t>(rxSwrNextId()) << 16) |
                    (static_cast<uint32_t>(dev) << 20) | (static_cast<uint32_t>(value) << 24));
    return true;
}

bool rxSwrRead(uint8_t dev, uint16_t reg, uint8_t *value)
{
    const uintptr_t m = gAudio.swrRx.va;
    if (!m) return false;
    const uint8_t id = rxSwrNextId();
    wr32(m, 0x5024, static_cast<uint32_t>(reg) | (static_cast<uint32_t>(id) << 16) |
                    (static_cast<uint32_t>(dev) << 20) | (1u << 24));
    for (unsigned i = 0; i < 200; ++i) {
        if ((rd32(m, 0x5050) >> 16) & 0x1fu) {
            const uint32_t v = rd32(m, 0x5040);
            if (((v >> 8) & 0xfu) == id) {
                *value = static_cast<uint8_t>(v);
                return true;
            }
            wr32(m, 0x308, 1u);
            break;
        }
        IODelay(50);
    }
    return false;
}

bool rxSwrUpdate(uint8_t dev, uint16_t reg, uint8_t mask, uint8_t value)
{
    uint8_t v = 0;
    if (!rxSwrRead(dev, reg, &v)) return false;
    return rxSwrWrite(dev, reg, static_cast<uint8_t>((v & ~mask) | (value & mask)));
}

bool openHphGraphs()
{
    uint8_t b[GPR_MAX_PACKET];
    const PadArFormat fmt = { kRate, 16u, kOutChannels };
    if (!runCommand(pad_ar_open_hph_device(b, sizeof(b), kPort, ++gAudio.token), b, PAD_AR_OP_GRAPH_OPEN)) {
        gAudio.hphLastStatus = gAudio.lastStatus;
        gAudio.hphStage = -10;
        return false;
    }
    if (!runCommand(pad_ar_config_hph_device(b, sizeof(b), kPort, ++gAudio.token, &fmt, 0x3u), b, PAD_AR_OP_SET_CFG)) {
        gAudio.hphLastStatus = gAudio.lastStatus;
        gAudio.hphStage = -11;
        return false;
    }
    if (!runCommand(pad_ar_open_hph_stream(b, sizeof(b), kPort, ++gAudio.token), b, PAD_AR_OP_GRAPH_OPEN)) {
        gAudio.hphLastStatus = gAudio.lastStatus;
        gAudio.hphStage = -12;
        return false;
    }
    if (!runCommand(pad_ar_config_hph_stream(b, sizeof(b), kPort, ++gAudio.token, &fmt), b, PAD_AR_OP_SET_CFG)) {
        gAudio.hphLastStatus = gAudio.lastStatus;
        gAudio.hphStage = -13;
        return false;
    }
    if (!runCommand(pad_ar_config_hph_shmem(b, sizeof(b), kPort, ++gAudio.token, &fmt), b, PAD_AR_OP_SET_CFG)) {
        gAudio.hphLastStatus = gAudio.lastStatus;
        gAudio.hphStage = -14;
        return false;
    }
    return true;
}

bool hphBringUp()
{
    gAudio.hphStage = 1;
    uint8_t b[GPR_MAX_PACKET];
    auto runPrm = [&](uint32_t n) -> uint32_t {
        gAudio.lastStatus = -1;
        if (runCommand(n, b, PAD_AR_OP_PRM_REQUEST)) return 0u;
        const uint32_t code = static_cast<uint32_t>(gAudio.lastStatus) & 0xffu;
        return code ? code : 0xfeu;
    };
    uint32_t prm = 0;
    // SM8650 lpass_rxmacro primary MCLK is LPASS_CLK_ID_RX_CORE_TX_MCLK (0x312 @ 19.2 MHz, COUPLE_NO=0),
    // alongside RX_CORE_MCLK2_2X (0x318 @ 19.2 MHz) and RX_CORE_MCLK (0x30e @ 22.5792 MHz).
    auto voteClk = [&](uint32_t clkId, uint32_t hz) -> uint32_t {
        uint32_t rc = runPrm(pad_ar_prm_clock_attr(b, sizeof(b), PAD_AR_PRM_IID, ++gAudio.token, clkId, hz, 0u));
        if (rc) rc = runPrm(pad_ar_prm_clock_attr(b, sizeof(b), PAD_AR_PRM_IID, ++gAudio.token, clkId, hz, 1u));
        return rc;
    };
    prm |= voteClk(PAD_AR_CLK_RX_CORE_TX_MCLK, 19200000u);
    prm |= voteClk(PAD_AR_CLK_RX_CORE_TX_2X_MCLK, 19200000u) << 8;
    prm |= voteClk(PAD_AR_CLK_RX_CORE_MCLK2_2X, 19200000u) << 16;
    prm |= voteClk(PAD_AR_CLK_RX_CORE_MCLK, 22579200u) << 24;
    (void)voteClk(PAD_AR_CLK_RX_CORE_NPL_MCLK, 22579200u);
    gAudio.hphPrm = prm;

    // LPASS LPI TLMM GPIO 3 (rx_swr_clk), GPIO 4 (rx_swr_data), GPIO 5 (rx_swr_data1)
    gAudio.hphStage = 2;
    if (!gAudio.lpiTlmm.va && !mapRegion(kLpassTlmm, 0xf000, gAudio.lpiTlmm)) { gAudio.hphStage = -2; return false; }
    static const struct { unsigned pin; uint32_t pull; } kRxLpiPins[] = {
        { 3u, 0u }, { 4u, 2u }, { 5u, 2u }
    };
    for (const auto &p : kRxLpiPins)
        wr32(gAudio.lpiTlmm.va, p.pin * 0x1000u, (1u << 11) | (1u << 2) | p.pull);

    // LPASS RX Macro (0x06ac0000) + rx_mclk_mode_muxsel (0x06bec0d8) + RX SWR Master (0x06ad0000)
    gAudio.hphStage = 3;
    if (!mapRegion(kRxMacro, 0x1000, gAudio.rxMacro) || !mapRegion(kSwrRx, 0x10000, gAudio.swrRx)) {
        gAudio.hphStage = -3;
        return false;
    }
    (void)mapRegion(0x06bec000ULL, 0x1000, gAudio.rxMux);
    if (gAudio.rxMux.va) gAudio.hphMuxVal = rd32(gAudio.rxMux.va, 0xd8u);
    const uintptr_t rx = gAudio.rxMacro.va;
    auto resetRxMacroSwr = [&]() {
        wr32(rx, 0x100u, rd32(rx, 0x100u) | 3u);
        wr32(rx, 0x104u, (rd32(rx, 0x104u) & ~2u) | 1u);
        wr32(rx, 0x108u, rd32(rx, 0x108u) | 2u);
        wr32(rx, 0x108u, rd32(rx, 0x108u) | 1u);
        wr32(rx, 0x108u, rd32(rx, 0x108u) & ~2u);
    };
    resetRxMacroSwr();

    // RX SoundWire Master v2.0 (0x06ad0000)
    gAudio.hphStage = 4;
    const uintptr_t m = gAudio.swrRx.va;
    const uint32_t ver = rd32(m, 0x00u);
    gAudio.hphSwrVer = ver;
    if ((ver >> 24) != 2u) { gAudio.hphStage = -4; return false; }
    auto startRxMaster = [&]() -> uint32_t {
        wr32(m, 0x008u, 1u);
        IOSleep(1);
        wr32(m, 0x101cu, (1u << 3) | 7u);
        wr32(m, 0x500u, 1u);
        wr32(m, 0x1048u, (rd32(m, 0x1048u) & ~(0x1fu << 17)) | (0x1fu << 17));
        wr32(m, 0x018u, 1u);
        wr32(m, 0x5060u, 1u);
        wr32(m, 0x314u, 7u | (1u << 31));
        wr32(m, 0x004u, 1u);
        wr32(m, 0x004u, 2u);
        wr32(m, 0x5008u, 0xffffffffu);
        wr32(m, 0x5004u, 0x1ffffu);
        wr32(m, 0x004u, 3u);
        for (unsigned i = 0; i < 300 && !(rd32(m, 0x5064u) & 1u); ++i) IOSleep(1);
        gAudio.hphLinkSt = rd32(m, 0x5064u);
        uint32_t slv = 0;
        for (unsigned i = 0; i < 150 && !((slv = rd32(m, 0x1090u)) & 0x3fffcu); ++i) IOSleep(5);
        return slv;
    };
    uint32_t slaves = startRxMaster();
    if (!(gAudio.hphLinkSt & 1u) && gAudio.rxMux.va) {
        // Retry with opposite rx_mclk_mode_muxsel (0x06bec0d8) selection if frame generator did not lock
        const uint32_t alt = gAudio.hphMuxVal ^ 1u;
        wr32(gAudio.rxMux.va, 0xd8u, alt);
        gAudio.hphMuxVal = rd32(gAudio.rxMux.va, 0xd8u);
        resetRxMacroSwr();
        slaves = startRxMaster();
    }
    gAudio.hphSlaves = slaves;
    if (!(slaves & 0x3fffcu)) { gAudio.hphStage = -5; return false; }

    unsigned dev = 1u;
    while (dev < 11u && ((slaves >> (2u * dev)) & 3u) == 0u) ++dev;
    gAudio.wcdRxDev = static_cast<uint8_t>(dev);
    uint8_t id0 = 0, id1 = 0;
    if (rxSwrRead(gAudio.wcdRxDev, 0x50u, &id0) && rxSwrRead(gAudio.wcdRxDev, 0x51u, &id1))
        gAudio.hphDevId = static_cast<uint32_t>(id0) | (static_cast<uint32_t>(id1) << 8);

    // Configure LPASS RX Macro RX0/RX1 path (AIF1_PB -> INT0/1 -> CLSH DSM -> SWR Port 1 ch1+ch2)
    gAudio.hphStage = 5;
    wr32(rx, 0x180u, (rd32(rx, 0x180u) & ~0x0fu) | 0x01u); // RX_INT0_CFG0: INP0 = RX0 (AIF1_PB)
    wr32(rx, 0x188u, (rd32(rx, 0x188u) & ~0x0fu) | 0x02u); // RX_INT1_CFG0: INP0 = RX1 (AIF1_PB)
    wr32(rx, 0x400u, (rd32(rx, 0x400u) & ~0x3fu) | 0x24u); // RX0_PATH_CTL: 48kHz(4) + clk_en(0x20)
    wr32(rx, 0x480u, (rd32(rx, 0x480u) & ~0x3fu) | 0x24u); // RX1_PATH_CTL: 48kHz(4) + clk_en(0x20)

    gAudio.hphStage = 6;
    if (!openHphGraphs()) return false;
    gAudio.hphStage = 7;
    gAudio.hphReady = true;
    return true;
}

bool submitHphPeriod(uint64_t seqId, uint64_t startFrame, bool silence, bool fadeIn, bool fadeOut)
{
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t slot = static_cast<uint32_t>(seqId % kHphSlots);
    int16_t *dst = reinterpret_cast<int16_t *>(gAudio.bufferVa + kHphOffset + slot * kHphSlotStride);
    int32_t peak = 0;
    if (silence) {
        memset(dst, 0, kHphBytes);
    } else {
        uint64_t t = startFrame;
        for (uint32_t i = 0; i < kPeriodFrames; ++i, ++t) {
            const uint32_t pair = __atomic_exchange_n(
                reinterpret_cast<uint32_t *>(&gAudio.hphOut[2u * (t % kRingFrames)]), 0u, __ATOMIC_ACQ_REL);
            int16_t l16 = static_cast<int16_t>(pair & 0xFFFFu);
            int16_t r16 = static_cast<int16_t>(pair >> 16);
            if (fadeIn) {
                l16 = static_cast<int16_t>((static_cast<int32_t>(l16) * static_cast<int32_t>(i)) / static_cast<int32_t>(kPeriodFrames));
                r16 = static_cast<int16_t>((static_cast<int32_t>(r16) * static_cast<int32_t>(i)) / static_cast<int32_t>(kPeriodFrames));
            } else if (fadeOut) {
                const int32_t rem = static_cast<int32_t>(kPeriodFrames - 1u - i);
                l16 = static_cast<int16_t>((static_cast<int32_t>(l16) * rem) / static_cast<int32_t>(kPeriodFrames));
                r16 = static_cast<int16_t>((static_cast<int32_t>(r16) * rem) / static_cast<int32_t>(kPeriodFrames));
            }
            const int32_t al = l16 < 0 ? -static_cast<int32_t>(l16) : static_cast<int32_t>(l16);
            const int32_t ar = r16 < 0 ? -static_cast<int32_t>(r16) : static_cast<int32_t>(r16);
            if (al > peak) peak = al;
            if (ar > peak) peak = ar;
            dst[2u * i] = l16;
            dst[2u * i + 1u] = r16;
        }
        if (static_cast<uint32_t>(peak) > gAudio.hphPeak) gAudio.hphPeak = static_cast<uint32_t>(peak);
    }
    cacheClean(dst, kHphBytes);
    if (!sendPacket(b, pad_ar_hph_write(b, sizeof(b), kPort, static_cast<uint32_t>(seqId),
                                        gAudio.dspAddr + kHphOffset + slot * kHphSlotStride, gAudio.handle, kHphBytes)))
        return false;
    gAudio.hphSent = gAudio.hphSent + 1;
    gAudio.hphInFlight++;
    return true;
}

void pumpHphOutput()
{
    auto &st = gAudio.outSync[PadAudioClkHph];
    const bool requested = (__atomic_load_n(&gAudio.want, __ATOMIC_ACQUIRE) & PadAudioHphRunning) != 0;
    while (gAudio.hphRunning && gAudio.hphInFlight < kInFlight) {
        if (!requested) {
            if (st.fadeOutPending && st.dmaLatched) {
                if (!submitHphPeriod(gAudio.hphNext, st.readFrame, false, false, true)) break;
                st.readFrame += kPeriodFrames;
                st.fadeOutPending = false;
                st.idleSilence = true;
            } else {
                if (!submitHphPeriod(gAudio.hphNext, 0, true, false, false)) break;
            }
            gAudio.hphNext++;
            continue;
        }
        const uint64_t submitHost = (gAudio.hphInFlight + 1u == kInFlight && st.lastWriteDoneHost)
            ? st.lastWriteDoneHost : mach_absolute_time();
        if (!st.dmaLatched) {
            const uint64_t elapsed = framesSinceAt(st.activeAnchor, submitHost);
            if (elapsed < PAD_AUDIO_OUT_READ_LAG_INIT || (st.pacedStreak < 2u && elapsed < 19200u)) {
                if (!submitHphPeriod(gAudio.hphNext, 0, true, false, false)) break;
                gAudio.hphNext++;
                continue;
            }
            st.readFrame = elapsed - PAD_AUDIO_OUT_READ_LAG_INIT;
            st.dmaLatched = true;
        }
        if (!submitHphPeriod(gAudio.hphNext, st.readFrame, false, st.fadeInPending, false)) break;
        st.fadeInPending = false;
        st.readFrame += kPeriodFrames;
        gAudio.hphNext++;
        onOutputDmaTick(PadAudioClkHph, st.readFrame + (PAD_AUDIO_OUT_READ_LAG_INIT - kPeriodFrames), submitHost);
    }
}

void setHphCodecPower(bool on)
{
    if (!gAudio.wcdRxDev || !gAudio.swrRx.va) return;
    const uint8_t dev = gAudio.wcdRxDev;
    const uintptr_t m = gAudio.swrRx.va;
    if (on) {
        // RX SWR Master Port 1 (HPHL/R): both banks, si=1, ch1+ch2 enabled (0x03<<24)
        for (uint32_t bank = 0; bank < 2u; ++bank) {
            wr32(m, 0x1124u + 0x40u * bank, 0x01u | (0x03u << 24));
            wr32(m, 0x1128u + 0x40u * bank, 0u);
            wr32(m, 0x1134u + 0x40u * bank, 0xf0u);
        }
        // Enable WCD939x RX DP1 ch1+ch2 + HPHL/HPHR RDAC & PA (ANA_HPH = 0x3009)
        for (uint16_t bank = 0; bank <= 0x10u; bank += 0x10u)
            rxSwrWrite(dev, static_cast<uint16_t>(0x120u + bank), 0x03u);
        rxSwrUpdate(dev, 0x3409u, 0x03u, 0x03u); // RXD0_CLK_EN | RXD1_CLK_EN
        rxSwrUpdate(dev, 0x3416u, 0x03u, 0x03u); // DIGITAL_CDC_HPH_GAIN_CTL HPHL/R_RX_EN
        rxSwrUpdate(dev, 0x3009u, 0x30u, 0x30u); // HPHL/R_REF_ENABLE
        IOSleep(3);
        rxSwrUpdate(dev, 0x3009u, 0xc0u, 0xc0u); // HPHL_ENABLE | HPHR_ENABLE
        IOSleep(10);
    } else {
        rxSwrUpdate(dev, 0x3009u, 0xc0u, 0x00u); // disable HPHL/HPHR PA
        IOSleep(7);
        rxSwrUpdate(dev, 0x3009u, 0x30u, 0x00u); // disable REF
        rxSwrUpdate(dev, 0x3416u, 0x03u, 0x00u); // disable RX_EN
        for (uint16_t bank = 0; bank <= 0x10u; bank += 0x10u)
            rxSwrWrite(dev, static_cast<uint16_t>(0x120u + bank), 0x00u);
    }
}

void startHphOutput()
{
    if (gAudio.hphRunning || !gAudio.hphReady || !__atomic_load_n(&gAudio.hphPlugged, __ATOMIC_ACQUIRE)) return;
    if (opd2404_adsp_audio_set_active) opd2404_adsp_audio_set_active(true);
    uint8_t b[GPR_MAX_PACKET];
    for (uint32_t sg : kHphUp) {
        if (!runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_PREPARE, sg), b, PAD_AR_OP_GRAPH_PREPARE)) {
            gAudio.hphLastStatus = gAudio.lastStatus;
            updateAdspActive();
            return;
        }
    }
    for (uint32_t sg : kHphUp) {
        if (!runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_START, sg), b, PAD_AR_OP_GRAPH_START)) {
            gAudio.hphLastStatus = gAudio.lastStatus;
            updateAdspActive();
            return;
        }
    }
    setHphCodecPower(true);
    memset(gAudio.hphOut, 0, kRingFrames * kOutChannels * 2u);
    gAudio.hphCtl->hph_out_written = 0;
    resetOutStreamSync(PadAudioClkHph, false);
    gAudio.hphNext = gAudio.hphDone = gAudio.hphFirst = 0;
    gAudio.hphCtl->hph_out_frames = 0;
    gAudio.hphInFlight = 0;
    gAudio.hphRunning = true;
    pumpHphOutput();
    __atomic_or_fetch(&gAudio.ctl->state, PadAudioHphRunning, __ATOMIC_ACQ_REL);
    gAudio.hphStarts = gAudio.hphStarts + 1;
}

void stopHphOutput()
{
    if (!gAudio.hphRunning) return;
    gAudio.hphRunning = false;
    setHphCodecPower(false);
    uint8_t b[GPR_MAX_PACKET];
    for (uint32_t sg : kHphDown)
        (void)runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_STOP, sg), b, PAD_AR_OP_GRAPH_STOP);
    __atomic_and_fetch(&gAudio.ctl->state, ~PadAudioHphRunning, __ATOMIC_ACQ_REL);
    gAudio.hphStops = gAudio.hphStops + 1;
    updateAdspActive();
}

void refreshHphAvailability()
{
    if (!gAudio.ctl || !gAudio.hphCtl) return;
    const bool plugged = __atomic_load_n(&gAudio.hphPlugged, __ATOMIC_ACQUIRE) != 0;
    const bool rev = __atomic_load_n(&gAudio.hphOri, __ATOMIC_ACQUIRE) != 0;
    if (plugged != gAudio.hphMuxApplied) {
        (void)opd2404_wcd_usbss_set_audio(plugged, rev);
        gAudio.hphMuxApplied = plugged;
    }
    const bool avail = gAudio.hphReady && plugged;
    const uint32_t prev = __atomic_load_n(&gAudio.ctl->state, __ATOMIC_ACQUIRE);
    if (avail) {
        if (!(prev & PadAudioHphAvailable))
            __atomic_or_fetch(&gAudio.ctl->state, PadAudioHphAvailable, __ATOMIC_ACQ_REL);
    } else {
        if (prev & PadAudioHphAvailable)
            __atomic_and_fetch(&gAudio.ctl->state, ~PadAudioHphAvailable, __ATOMIC_ACQ_REL);
        if (gAudio.hphRunning) stopHphOutput();
    }
}

void handleAnswer(const PadArAnswer &a, uint64_t rxHost)
{
    if (a.opcode == PAD_AR_OP_WRITE_DONE && a.src_port == PAD_AR_IID_DP_SHMEM) {
        gAudio.dpBack = gAudio.dpBack + 1;
        if (a.status) gAudio.dpLastStatus = static_cast<int32_t>(a.status);
        if (gAudio.dpInFlight) gAudio.dpInFlight--;
        gAudio.dpDone++;
        gAudio.dpCtl->dp_out_frames = (gAudio.dpDone - gAudio.dpFirst) * kPeriodFrames;
        noteWriteDonePacing(PadAudioClkDp, rxHost);
        if (gAudio.dpRunning) pumpDpOutput();
    } else if (a.opcode == PAD_AR_OP_WRITE_DONE && a.src_port == PAD_AR_IID_HPH_SHMEM) {
        gAudio.hphBack = gAudio.hphBack + 1;
        if (a.status) gAudio.hphLastStatus = static_cast<int32_t>(a.status);
        if (gAudio.hphInFlight) gAudio.hphInFlight--;
        gAudio.hphDone++;
        gAudio.hphCtl->hph_out_frames = (gAudio.hphDone - gAudio.hphFirst) * kPeriodFrames;
        noteWriteDonePacing(PadAudioClkHph, rxHost);
        if (gAudio.hphRunning) pumpHphOutput();
    } else if (a.opcode == PAD_AR_OP_WRITE_DONE) {
        gAudio.donePeriods = gAudio.donePeriods + 1;
        if (a.status) gAudio.lastStatus = static_cast<int32_t>(a.status);
        if (gAudio.inFlight) gAudio.inFlight--;
        gAudio.done++;
        gAudio.ctl->out_frames = (gAudio.done - gAudio.first) * kPeriodFrames;
        noteWriteDonePacing(PadAudioClkSpeaker, rxHost);
        if (gAudio.running) {
            pumpSpeakerOutput();
            if (!gAudio.statusRead && gAudio.done - gAudio.first == 10) {
                refreshAmpStatus();
                gAudio.statusRead = true;
            }
        }
    } else if (a.opcode == PAD_AR_OP_READ_DONE) {
        handleCaptured(a);
    } else if (a.opcode == GPR_OP_BASIC_RESULT && a.status) {
        gAudio.lastStatus = static_cast<int32_t>(a.status);
    }
}

void serveLoop(uint32_t ms)
{
    const uint64_t end = ms ? nowMs() + ms : 0;
    for (;;) {
        const uint32_t want = __atomic_load_n(&gAudio.want, __ATOMIC_ACQUIRE);
        if (!ms) {
            if (want & ShengAudioOutputRunning) {
                gAudio.stopAsked = 0;
                auto &st = gAudio.outSync[PadAudioClkSpeaker];
                st.fadeOutPending = false;
                st.idleSilence = false;
                const uint32_t reqEp = __atomic_load_n(&st.reqEpoch, __ATOMIC_ACQUIRE);
                if (!gAudio.running) {
                    startOutput();
                } else if (reqEp != st.activeEpoch) {
                    // Warm restart while AW88261 amps & TDM clock are still live (zero DC pop!).
                    resetOutStreamSync(PadAudioClkSpeaker, true);
                    gAudio.ctl->out_written = 0;
                }
            } else if (gAudio.running && !gAudio.stopAsked) {
                gAudio.stopAsked = nowMs();
                auto &st = gAudio.outSync[PadAudioClkSpeaker];
                if (st.dmaLatched && !st.idleSilence) st.fadeOutPending = true;
                else st.idleSilence = true;
            } else if (gAudio.running && nowMs() - gAudio.stopAsked >= kKeepMs) {
                gAudio.stopAsked = 0;
                stopOutput();
            }
            if ((want & ShengAudioInputRunning) && !gAudio.capturing) startInput();
            if (!(want & ShengAudioInputRunning) && gAudio.capturing) stopInput();
            refreshDpAvailability();
            if (want & PadAudioDpRunning) {
                gAudio.dpStopAsked = 0;
                auto &st = gAudio.outSync[PadAudioClkDp];
                st.fadeOutPending = false;
                st.idleSilence = false;
                const uint32_t reqEp = __atomic_load_n(&st.reqEpoch, __ATOMIC_ACQUIRE);
                if (!gAudio.dpRunning) {
                    startDpOutput();
                } else if (reqEp != st.activeEpoch) {
                    resetOutStreamSync(PadAudioClkDp, true);
                    gAudio.dpCtl->dp_out_written = 0;
                }
            } else if (gAudio.dpRunning && !gAudio.dpStopAsked) {
                gAudio.dpStopAsked = nowMs();
                auto &st = gAudio.outSync[PadAudioClkDp];
                if (st.dmaLatched && !st.idleSilence) st.fadeOutPending = true;
                else st.idleSilence = true;
            } else if (gAudio.dpRunning && nowMs() - gAudio.dpStopAsked >= kKeepMs) {
                gAudio.dpStopAsked = 0;
                stopDpOutput();
            }
            refreshHphAvailability();
            if (want & PadAudioHphRunning) {
                gAudio.hphStopAsked = 0;
                auto &st = gAudio.outSync[PadAudioClkHph];
                st.fadeOutPending = false;
                st.idleSilence = false;
                const uint32_t reqEp = __atomic_load_n(&st.reqEpoch, __ATOMIC_ACQUIRE);
                if (!gAudio.hphRunning) {
                    startHphOutput();
                } else if (reqEp != st.activeEpoch) {
                    resetOutStreamSync(PadAudioClkHph, true);
                    gAudio.hphCtl->hph_out_written = 0;
                }
            } else if (gAudio.hphRunning && !gAudio.hphStopAsked) {
                gAudio.hphStopAsked = nowMs();
                auto &st = gAudio.outSync[PadAudioClkHph];
                if (st.dmaLatched && !st.idleSilence) st.fadeOutPending = true;
                else st.idleSilence = true;
            } else if (gAudio.hphRunning && nowMs() - gAudio.hphStopAsked >= kKeepMs) {
                gAudio.hphStopAsked = 0;
                stopHphOutput();
            }
        }
        PadArAnswer a{};
        uint64_t rxHost = 0;
        if (nextAnswer(a, (gAudio.running || gAudio.capturing || gAudio.dpRunning || gAudio.hphRunning) ? 50 : 250, &rxHost))
            handleAnswer(a, rxHost);
        if (end && nowMs() >= end) return;
    }
}

void playStartupTone()
{
    const unsigned shift = gAudio.attenDb / 6u > 15u ? 15u : gAudio.attenDb / 6u;
    for (uint32_t i = 0; i < kRingFrames; ++i) {
        const int16_t s = static_cast<int16_t>(kSine[i % 64u] >> shift);
        gAudio.out[2u * i] = s;
        gAudio.out[2u * i + 1u] = s;
    }
    gAudio.tone = true;
    startOutput();
    serveLoop(gAudio.toneMs);
    memset(gAudio.out, 0, kRingFrames * kOutChannels * 2u);
    serveLoop(80);
    stopOutput();
    gAudio.tone = false;
    memset(gAudio.out, 0, kRingFrames * kOutChannels * 2u);
}

// ---- Onboard WCD939x SoundWire TX Microphone (OPD2404 / SM8650) ----
// Stock FDT + mixer_paths.xml (handset-mic / speaker-mic DEC0):
//   AMIC3 (MICBIAS3 2.70 V) -> WCD939x ADC2 (CH2_AMIC3, NORMAL, gain 16/20)
//   -> WCD939x TX Slave DP1 ch2 (lane 1) -> VA SWR Master 0x6d30000 Port 2 ch2 (SWRM_TX2_CH2 = SWR_MIC5)
//   -> LPASS TX Macro 0x6ae0000 DEC0 (SWR_MIC5 = 6 on LPASS v9.2, 48 kHz, 150 Hz HPF)
//   -> AudioReach CODEC_DMA-LPAIF_RXTX-TX-3 (LPAIF_RXTX=1, CODEC_TX3=4, ch_mask=1)
uint32_t swrPack(uint8_t data, uint8_t dev, uint8_t id, uint16_t reg)
{
    return static_cast<uint32_t>(reg) | (static_cast<uint32_t>(id) << 16) |
           (static_cast<uint32_t>(dev) << 20) | (static_cast<uint32_t>(data) << 24);
}

uint8_t swrNextId()
{
    gAudio.swrId = gAudio.swrId < 14 ? static_cast<uint8_t>(gAudio.swrId + 1) : 0u;
    return gAudio.swrId;
}

bool swrWrite(uint8_t dev, uint16_t reg, uint8_t value)
{
    const uintptr_t m = gAudio.swrTx.va;
    for (unsigned i = 0; i < 100 && ((rd32(m, 0x5050) >> 8) & 0x1fu) >= 8u; ++i) IODelay(50);
    wr32(m, 0x5020, swrPack(value, dev, swrNextId(), reg));
    return true;
}

bool swrRead(uint8_t dev, uint16_t reg, uint8_t *value)
{
    const uintptr_t m = gAudio.swrTx.va;
    const uint8_t id = swrNextId();
    wr32(m, 0x5024, swrPack(1, dev, id, reg));
    for (unsigned i = 0; i < 200; ++i) {
        if ((rd32(m, 0x5050) >> 16) & 0x1fu) {
            const uint32_t v = rd32(m, 0x5040);
            if (((v >> 8) & 0xfu) == id) {
                *value = static_cast<uint8_t>(v);
                return true;
            }
            wr32(m, 0x308, 1u); // flush stale answer
            break;
        }
        IODelay(50);
    }
    gAudio.micSwrErr = gAudio.micSwrErr + 1;
    return false;
}

bool swrUpdate(uint8_t dev, uint16_t reg, uint8_t mask, uint8_t value)
{
    uint8_t v = 0;
    if (!swrRead(dev, reg, &v)) return false;
    return swrWrite(dev, reg, static_cast<uint8_t>((v & ~mask) | (value & mask)));
}

bool micRails()
{
    constexpr size_t kDbSize = 0x20000;
    uint8_t *db = static_cast<uint8_t *>(IOMallocData(kDbSize));
    if (!db) return false;
    Region dbw, rsc;
    bool ok = mapRegion(0x81c60000ULL, kDbSize, dbw) && mapRegion(0x17a20000ULL, 0x10000, rsc);
    if (ok) {
        for (size_t i = 0; i < kDbSize; i += 4) {
            const uint32_t w = rd32(dbw.va, static_cast<uint32_t>(i));
            memcpy(db + i, &w, 4);
        }
        PadPlatformGuard rpmhGuard(PadPlatformResource::Rpmh);
        if (!rpmhGuard) {
            ok = false;
        } else {
            const QcomRscLayout layout = qcom_rsc_layout(rd32(rsc.va, 0));
            constexpr unsigned kTcs = 2u;
            auto send = [&](uint32_t address, uint32_t value) {
                QcomRpmhWrite writes[16];
                const unsigned n = qcom_rpmh_active_request(&layout, kTcs, &address, &value, 1, writes, 16);
                for (unsigned i = 0; i < n; ++i) wr32(rsc.va, 0xd00u + writes[i].offset, writes[i].value);
                IOSleep(2);
                const unsigned m = qcom_rpmh_finish(&layout, kTcs, writes, 16);
                for (unsigned i = 0; i < m; ++i) wr32(rsc.va, 0xd00u + writes[i].offset, writes[i].value);
            };
            // OPD2404 WCD939x rails: ldob15 (1.8 V), ldoc3 (1.2 V px), bobb1 (3.296 V micbias)
            static const struct { const char *name; uint32_t mv; bool setNpm; bool required; } kRails[] = {
                { "ldob15", 1800u, true,  true  },
                { "ldoc3",  1200u, true,  true  },
                { "bobb1",  3296u, false, false },
            };
            uint32_t mask = 0;
            for (unsigned i = 0; i < sizeof(kRails) / sizeof(kRails[0]); ++i) {
                QcomRpmhResource res{};
                if (qcom_cmd_db_find(db, kDbSize, kRails[i].name, &res)) {
                    if (kRails[i].required) { ok = false; break; }
                    continue;
                }
                if (kRails[i].setNpm) send(res.address + 8u, 7u);
                send(res.address, kRails[i].mv);
                send(res.address + 4u, 1u);
                mask |= (1u << i);
            }
            gAudio.micRails = mask;
        }
    }
    IOFreeData(db, kDbSize);
    return ok;
}

bool micPrm()
{
    uint8_t b[GPR_MAX_PACKET];
    uint32_t statuses = 0;
    auto run = [&](uint32_t n) -> uint32_t {
        gAudio.lastStatus = -1;
        const bool ok = runCommand(n, b, PAD_AR_OP_PRM_REQUEST);
        if (ok) return 0u;
        if (gAudio.lastStatus == -1) return 0xffu;
        const uint32_t code = static_cast<uint32_t>(gAudio.lastStatus) & 0xffu;
        return code ? code : 0xfeu;
    };
    statuses |= run(pad_ar_prm_vote(b, sizeof(b), PAD_AR_PRM_IID, ++gAudio.token, PAD_AR_HW_MACRO, 1));
    statuses |= run(pad_ar_prm_vote(b, sizeof(b), PAD_AR_PRM_IID, ++gAudio.token, PAD_AR_HW_DCODEC, 1)) << 8;
    static const struct { uint32_t hz, attr; } kClocks[] = {
        { 19200000u, 1u }, { 9600000u, 1u }, { 19200000u, 0u }
    };
    uint32_t taken = 0, clk = 0;
    for (unsigned i = 0; i < 3 && !taken; ++i) {
        clk = run(pad_ar_prm_clock_attr(b, sizeof(b), PAD_AR_PRM_IID, ++gAudio.token,
                                        PAD_AR_CLK_TX_CORE_MCLK, kClocks[i].hz, kClocks[i].attr));
        if (!clk) taken = i + 1u;
    }
    statuses |= (clk << 16) | (taken << 24);
    gAudio.micPrm = statuses;
    return (statuses & 0xffffu) == 0;
}

bool micInitStream(uint8_t dev, uintptr_t tx, uintptr_t m)
{
    gAudio.capStage = 1;
    // WCD939x wake + io_init (mainline wcd939x.c wcd939x_io_init + sleep wake)
    bool ok = swrUpdate(dev, 0x3103u, 0x0eu, 0x0eu) && swrUpdate(dev, 0x3103u, 0x80u, 0x80u);
    IOSleep(1);
    ok = ok && swrUpdate(dev, 0x3103u, 0x40u, 0x40u);
    IOSleep(1);
    ok = ok && swrUpdate(dev, 0x3001u, 0x80u, 0x80u) && swrUpdate(dev, 0x3001u, 0x40u, 0x40u);
    IOSleep(10);
    ok = ok && swrUpdate(dev, 0x3001u, 0x40u, 0x00u) &&
         swrUpdate(dev, 0x345bu, 0x02u, 0x02u) &&
         swrUpdate(dev, 0x31e1u, 0xffu, 0x14u) &&
         swrUpdate(dev, 0x31dfu, 0x1fu, 0x08u);
    static const uint8_t kFb[5] = { 0x55u, 0x44u, 0x11u, 0x00u, 0x00u };
    for (unsigned i = 0; i < 5 && ok; ++i)
        ok = swrWrite(dev, static_cast<uint16_t>(0x34d0u + i), kFb[i]);
    for (uint16_t r : (const uint16_t[]){ 0x306bu, 0x306eu, 0x3071u, 0x3074u })
        ok = ok && swrUpdate(dev, r, 0xe0u, 0xe0u);
    ok = ok && swrUpdate(dev, 0x308fu, 0x01u, 0x00u);
    if (!ok) { gAudio.capStage = -1; return false; }

    gAudio.capStage = 2;
    // OPD2404 Dual-Mic Stereo Array (mixer_paths.xml speaker-mic / handset-mic):
    //   Mic 1 (L): MICBIAS1 (0x3022, 2.70 V = 0x22) -> AMIC1 -> ADC1 (CH1_AMIC1 = 1 in 0x3127[2:0]) -> DP1 ch1 -> DEC1
    //   Mic 2 (R): MICBIAS3 (0x3025, 2.70 V = 0x22) -> AMIC3 -> ADC2 (CH2_AMIC3 = 3<<3 in 0x3127[5:3]) -> DP1 ch2 -> DEC0
    ok = swrUpdate(dev, 0x3022u, 0x3fu, 0x22u) && // MICBIAS1 = 2.70 V
         swrUpdate(dev, 0x3025u, 0x3fu, 0x22u) && // MICBIAS3 = 2.70 V
         swrUpdate(dev, 0x3409u, 0xf0u, 0xf0u) &&
         swrUpdate(dev, 0x3408u, 0x18u, 0x18u) &&
         swrUpdate(dev, 0x3417u, 0x05u, 0x05u) &&
         swrUpdate(dev, 0x306cu, 0x07u, 0x01u) &&
         swrUpdate(dev, 0x306fu, 0x07u, 0x01u) &&
         swrUpdate(dev, 0x3072u, 0x07u, 0x01u) &&
         swrUpdate(dev, 0x3075u, 0x07u, 0x01u) &&
         swrUpdate(dev, 0x3022u, 0xc0u, 0x40u) && // MICBIAS1 enable
         swrUpdate(dev, 0x3025u, 0xc0u, 0x40u) && // MICBIAS3 enable
         swrUpdate(dev, 0x3127u, 0x3fu, 0x19u) && // ADC1=CH1_AMIC1 (1) | ADC2=CH2_AMIC3 (3<<3)
         swrUpdate(dev, 0x3457u, 0x03u, 0x02u) && // FS_RATE_4P8=1, NO_NOTCH=0
         swrUpdate(dev, 0x300fu, 0x60u, 0x60u) && // HPF1_INIT=1 | HPF2_INIT=1
         swrUpdate(dev, 0x3410u, 0xffu, 0x33u) && // TXD0_MODE=NORMAL(3) | TXD1_MODE=NORMAL(3)
         swrUpdate(dev, 0x3409u, 0x30u, 0x30u) && // TXD0_CLK_EN=1 | TXD1_CLK_EN=1
         swrUpdate(dev, 0x300fu, 0x60u, 0x00u) && // HPF1_INIT=0 | HPF2_INIT=0
         swrUpdate(dev, 0x300eu, 0x1fu, 18u) &&   // ADC1 gain = 18 (of 20)
         swrUpdate(dev, 0x300fu, 0x1fu, 18u);     // ADC2 gain = 18 (of 20)
    if (!ok) { gAudio.capStage = -2; return false; }

    gAudio.capStage = 3;
    // Slave DP1 (ADC1..4), channels 1+2 (0x03 = ADC1 + ADC2), both banks, lane 1 (SM8650 swr2 port 2)
    for (uint16_t bank = 0; bank <= 0x10u && ok; bank += 0x10u) {
        ok = swrWrite(dev, static_cast<uint16_t>(0x122u + bank), 1u) &&
             swrWrite(dev, static_cast<uint16_t>(0x123u + bank), 0u) &&
             swrWrite(dev, static_cast<uint16_t>(0x124u + bank), 0u) &&
             swrWrite(dev, static_cast<uint16_t>(0x125u + bank), 0u) &&
             swrWrite(dev, static_cast<uint16_t>(0x126u + bank), 0xffu) &&
             swrWrite(dev, static_cast<uint16_t>(0x128u + bank), static_cast<uint8_t>(kSwrTxLane));
    }
    ok = ok && swrWrite(dev, 0x102u, 0u) && swrWrite(dev, 0x103u, 0u) && swrWrite(dev, 0x105u, 0x03u);
    for (uint16_t bank = 0; bank <= 0x10u && ok; bank += 0x10u)
        ok = swrWrite(dev, static_cast<uint16_t>(0x120u + bank), 0x03u);
    if (!ok) { gAudio.capStage = -3; return false; }

    // VA SWR Master Port 2 (0x1224..0x1268), both banks: si=1, ch1+ch2 enabled (0x03<<24), lane=1, hctrl=0xf0
    for (uint32_t bank = 0; bank < 2u; ++bank) {
        wr32(m, 0x1224u + 0x40u * bank, 0x01u | (0x03u << 24));
        wr32(m, 0x1228u + 0x40u * bank, kSwrTxLane);
        wr32(m, 0x1234u + 0x40u * bank, 0xf0u);
    }
    wr32(m, 0x122cu, 0u);

    gAudio.capStage = 4;
    // LPASS TX Macro DEC0 (ADC2 = SWR_MIC1 = 2) & DEC1 (ADC1 = SWR_MIC0 = 1):
    // Both 48 kHz (4), 150 Hz HPF (2<<5), clk on (0x20), muted (0x10) during analog settle.
    wr32(tx, 0x100u, (rd32(tx, 0x100u) & ~0xfu) | 2u);
    wr32(tx, 0x104u, (rd32(tx, 0x104u) & ~3u) | 1u);
    wr32(tx, 0x404u, (rd32(tx, 0x404u) & ~((3u << 5) | (3u << 1))) | (2u << 5));
    wr32(tx, 0x400u, (rd32(tx, 0x400u) & ~0x3fu) | 4u | 0x10u);
    wr32(tx, 0x400u, rd32(tx, 0x400u) | 0x20u);

    wr32(tx, 0x108u, (rd32(tx, 0x108u) & ~0xfu) | 1u);
    wr32(tx, 0x10cu, (rd32(tx, 0x10cu) & ~3u) | 1u);
    wr32(tx, 0x484u, (rd32(tx, 0x484u) & ~((3u << 5) | (3u << 1))) | (2u << 5));
    wr32(tx, 0x480u, (rd32(tx, 0x480u) & ~0x3fu) | 4u | 0x10u);
    wr32(tx, 0x480u, rd32(tx, 0x480u) | 0x20u);

    gAudio.capStage = 5;
    uint8_t b[GPR_MAX_PACKET];
    const PadArFormat f = { kRate, 16u, PAD_AUDIO_IN_CHANNELS };
    if (!runCommand(pad_ar_open_mic_device(b, sizeof(b), kPort, ++gAudio.token), b, PAD_AR_OP_GRAPH_OPEN)) { gAudio.capStage = -6; return false; }
    if (!runCommand(pad_ar_config_mic_device(b, sizeof(b), kPort, ++gAudio.token, &f, 0x3u), b, PAD_AR_OP_SET_CFG)) { gAudio.capStage = -7; return false; }
    if (!runCommand(pad_ar_open_capture_stream(b, sizeof(b), kPort, ++gAudio.token), b, PAD_AR_OP_GRAPH_OPEN)) { gAudio.capStage = -8; return false; }
    if (!runCommand(pad_ar_config_capture_stream(b, sizeof(b), kPort, ++gAudio.token, &f), b, PAD_AR_OP_SET_CFG)) { gAudio.capStage = -9; return false; }
    for (uint32_t sg : kMicUp) {
        if (!runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_PREPARE, sg), b, PAD_AR_OP_GRAPH_PREPARE)) {
            gAudio.capStage = -10;
            return false;
        }
    }
    for (uint32_t sg : kMicUp) {
        if (!runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_START, sg), b, PAD_AR_OP_GRAPH_START)) {
            gAudio.capStage = -11;
            return false;
        }
    }
    gAudio.capStage = 6;
    IOSleep(300);
    wr32(tx, 0x400u, rd32(tx, 0x400u) & ~0x10u); // unmute DEC0 after analog settle
    wr32(tx, 0x480u, rd32(tx, 0x480u) & ~0x10u); // unmute DEC1 after analog settle

    // Brief 20-period (200 ms) live hardware stereo capture self-check (both mics)
    uint64_t sum = 0, samples = 0;
    uint32_t peak = 0, peakL = 0, peakR = 0, nonzero = 0, asked = 0, back = 0;
    auto probeAsk = [&](uint32_t n) {
        const uint32_t slot = n % kCapSlots;
        if (sendPacket(b, pad_ar_read(b, sizeof(b), kPort, n,
                                      gAudio.dspAddr + kCapOffset + slot * kCapSlotStride, gAudio.handle, kCapBytes)))
            ++asked;
    };
    for (uint32_t n = 0; n < 4u; ++n) probeAsk(n);
    while (back < 20u) {
        PadArAnswer a{};
        if (!nextAnswer(a, 1000)) { gAudio.capStage = -12; break; }
        if (a.opcode == PAD_AR_OP_READ_DONE) {
            gAudio.capLastStatus = static_cast<int32_t>(a.status);
            __asm__ volatile("dsb sy" ::: "memory");
            const uint64_t rel = (a.address >= gAudio.dspAddr + kCapOffset) ? (a.address - (gAudio.dspAddr + kCapOffset)) : 0;
            const uint32_t slot = static_cast<uint32_t>((rel / kCapSlotStride) % kCapSlots);
            const uint32_t off = a.offset < kCapBytes ? (a.offset & ~3u) : 0u;
            const int16_t *p = reinterpret_cast<const int16_t *>(gAudio.bufferVa + kCapOffset + slot * kCapSlotStride + off);
            const uint32_t frames = ((a.data_bytes && a.data_bytes <= kCapBytes - off) ? a.data_bytes : kCapBytes) / (PAD_AUDIO_IN_CHANNELS * 2u);
            for (uint32_t i = 0; i < frames && i < kPeriodFrames; ++i) {
                const uint32_t vl = static_cast<uint32_t>(p[2u * i] < 0 ? -static_cast<int32_t>(p[2u * i]) : static_cast<int32_t>(p[2u * i]));
                const uint32_t vr = static_cast<uint32_t>(p[2u * i + 1u] < 0 ? -static_cast<int32_t>(p[2u * i + 1u]) : static_cast<int32_t>(p[2u * i + 1u]));
                sum += vl + vr;
                samples += 2u;
                if (vl > peakL) peakL = vl;
                if (vr > peakR) peakR = vr;
                if (vl > peak) peak = vl;
                if (vr > peak) peak = vr;
                if (vl) ++nonzero;
                if (vr) ++nonzero;
            }
            ++back;
            if (asked < 20u) probeAsk(asked);
        } else if (a.opcode == GPR_OP_BASIC_RESULT && a.status) {
            gAudio.capLastStatus = static_cast<int32_t>(a.status);
        }
    }
    gAudio.capProbePeak = peak;
    gAudio.capProbePeakL = peakL;
    gAudio.capProbePeakR = peakR;
    gAudio.capProbeMean = samples ? static_cast<uint32_t>(sum / samples) : 0u;
    gAudio.capProbeNonzero = nonzero;
    for (uint32_t sg : kMicDown)
        (void)runCommand(pad_ar_graph_command(b, sizeof(b), kPort, ++gAudio.token, PAD_AR_OP_GRAPH_STOP, sg), b, PAD_AR_OP_GRAPH_STOP);
    if (gAudio.capStage > 0) gAudio.capStage = 7;
    gAudio.micReady = (gAudio.capStage == 7);
    return gAudio.micReady;
}

bool micBringUp()
{
    gAudio.micStage = 1;
    if (!micRails()) { gAudio.micStage = -1; return false; }

    // Deassert WCD939x audio reset (TLMM GPIO 107). Pulse only if currently low/unconfigured
    // so we never unnecessarily reset an already-awake WCD939x.
    gAudio.micStage = 2;
    if (!mapRegion(kTlmm + static_cast<uint64_t>(kWcdResetPin) * 0x1000ULL, 0x1000, gAudio.wcdReset)) {
        gAudio.micStage = -2;
        return false;
    }
    const uint32_t rstCfg = rd32(gAudio.wcdReset.va, 0u);
    const uint32_t rstIo  = rd32(gAudio.wcdReset.va, 4u);
    if (!((rstCfg & (1u << 9)) && (rstIo & (1u << 1)))) {
        wr32(gAudio.wcdReset.va, 4u, 0u);
        wr32(gAudio.wcdReset.va, 0u, (1u << 9) | (2u << 6)); // output, 6 mA
        IOSleep(20);
        wr32(gAudio.wcdReset.va, 4u, 1u << 1);
        IOSleep(20);
    }

    gAudio.micStage = 3;
    if (!micPrm()) { gAudio.micStage = -3; return false; }

    // SM8650 LPASS LPI TLMM (0x06e80000): inline slew_rate=1 at bit 11, func 1, 2 mA, bus-hold on data pins
    gAudio.micStage = 4;
    if (!mapRegion(kLpassTlmm, 0xf000, gAudio.lpiTlmm)) { gAudio.micStage = -4; return false; }
    static const struct { unsigned pin; uint32_t pull; } kLpiPins[] = {
        { 0u, 0u }, { 1u, 2u }, { 2u, 2u }, { 14u, 2u }
    };
    for (const auto &p : kLpiPins)
        wr32(gAudio.lpiTlmm.va, p.pin * 0x1000u, (1u << 11) | (1u << 2) | p.pull);

    // VA macro (0x6d44000) fsgen + SWR dividers/reset + TX macro (0x6ae0000) MCLK/SWR reset
    gAudio.micStage = 5;
    if (!mapRegion(kVaMacro, 0x1000, gAudio.vaMacro) || !mapRegion(kTxMacro, 0x1000, gAudio.txMacro)) {
        gAudio.micStage = -5;
        return false;
    }
    const uintptr_t va = gAudio.vaMacro.va, tx = gAudio.txMacro.va;
    wr32(va, 0x00u, rd32(va, 0x00u) | 1u);
    wr32(va, 0x04u, rd32(va, 0x04u) | 3u);
    wr32(va, 0x04u, (rd32(va, 0x04u) & ~2u) | 1u);
    wr32(va, 0x80u, rd32(va, 0x80u) | 2u);
    for (uint32_t r = 0xd0u; r <= 0xd8u; r += 4u)
        wr32(va, r, (rd32(va, r) & ~0xeeu) | 0xccu);
    wr32(va, 0x08u, rd32(va, 0x08u) | 2u);
    wr32(va, 0x08u, rd32(va, 0x08u) | 1u);
    wr32(va, 0x08u, rd32(va, 0x08u) & ~2u);
    wr32(tx, 0x90u, rd32(tx, 0x90u) | 1u);
    wr32(tx, 0x00u, rd32(tx, 0x00u) | 1u);
    wr32(tx, 0x04u, rd32(tx, 0x04u) | 1u);
    wr32(tx, 0x08u, rd32(tx, 0x08u) | 2u);
    wr32(tx, 0x08u, rd32(tx, 0x08u) | 1u);
    wr32(tx, 0x08u, rd32(tx, 0x08u) & ~2u);

    // VA SoundWire Master v2.0 (0x06d30000)
    gAudio.micStage = 6;
    if (!mapRegion(kSwrTx, 0x10000, gAudio.swrTx)) { gAudio.micStage = -6; return false; }
    const uintptr_t m = gAudio.swrTx.va;
    const uint32_t ver = rd32(m, 0x00u);
    gAudio.micSwrVer = ver;
    if ((ver >> 24) != 2u) { gAudio.micStage = -7; return false; }

    auto startMaster = [&]() -> uint32_t {
        wr32(m, 0x008u, 1u);
        IOSleep(1);
        wr32(m, 0x101cu, (1u << 3) | 7u); // 50 rows x 16 cols
        wr32(m, 0x500u, 1u);              // auto enum
        wr32(m, 0x1048u, (rd32(m, 0x1048u) & ~(0x1fu << 17)) | (0x1fu << 17));
        wr32(m, 0x018u, 1u);              // CPU EE
        wr32(m, 0x5060u, 1u);             // CLK_START
        wr32(m, 0x314u, 7u | (1u << 31)); // 7 retries + continue on ignore
        wr32(m, 0x004u, 1u);
        wr32(m, 0x004u, 2u);
        wr32(m, 0x5008u, 0xffffffffu);
        wr32(m, 0x5004u, 0x1ffffu);
        wr32(m, 0x004u, 3u);
        for (unsigned i = 0; i < 500 && !(rd32(m, 0x5064u) & 1u); ++i) IOSleep(1);
        gAudio.micLinkSt = rd32(m, 0x5064u);
        uint32_t slv = 0;
        for (unsigned i = 0; i < 200 && !((slv = rd32(m, 0x1090u)) & 0x3fffcu); ++i) IOSleep(5);
        return slv;
    };

    gAudio.micStage = 7;
    uint32_t slaves = startMaster();
    if (!(slaves & 0x3fffcu)) {
        // Retry once with an explicit WCD939x audio reset pulse on GPIO 107
        wr32(gAudio.wcdReset.va, 4u, 0u);
        wr32(gAudio.wcdReset.va, 0u, (1u << 9) | (2u << 6));
        IOSleep(20);
        wr32(gAudio.wcdReset.va, 4u, 1u << 1);
        IOSleep(20);
        slaves = startMaster();
    }
    gAudio.micSlaves = slaves;
    if (!(slaves & 0x3fffcu)) { gAudio.micStage = -8; return false; }

    unsigned dev = 1u;
    while (dev < 11u && ((slaves >> (2u * dev)) & 3u) == 0u) ++dev;
    gAudio.wcdDev = static_cast<uint8_t>(dev);
    gAudio.micStage = 8;

    uint8_t efuse = 0, id0 = 0, id1 = 0;
    if (swrRead(gAudio.wcdDev, 0x34b0u, &efuse)) gAudio.micEfuse = efuse;
    if (swrRead(gAudio.wcdDev, 0x50u, &id0) && swrRead(gAudio.wcdDev, 0x51u, &id1))
        gAudio.micDevId = static_cast<uint32_t>(id0) | (static_cast<uint32_t>(id1) << 8);

    gAudio.micStage = 9;
    return micInitStream(gAudio.wcdDev, tx, m);
}

bool publishService()
{
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return false;
    opd2404_audio_service_static_init();
    if (OSMetaClass::postModLoad(handle)) return false;
    opd2404_audio_service_start();
    return opd2404_audio_service_stats[0] == 1;
}

void audioThread(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "opd2404-audio");
    const uint64_t start = nowMs();

    setStage(10);
    if (!setupBuffer() || !setupShared()) { setStage(-10); return; }
    if (!setupSmmu()) { setStage(-11); return; }

    setStage(20);
    if (!setupPins()) { setStage(-20); return; }

    setStage(30);
    if (!setupClocks()) { setStage(-30); return; }
    if (!setupBus(0) || !setupBus(1)) { setStage(-31); return; }

    setStage(40);
    if (!setupAmps()) { setStage(-40); return; }

    setStage(50);
    if (!opd2404_adsp_audio_attach || !opd2404_adsp_audio_is_ready || !opd2404_adsp_audio_send) {
        setStage(-50);
        return;
    }
    opd2404_adsp_audio_attach(dspReceive, nullptr);
    const uint64_t waitEnd = nowMs() + 60000ULL;
    while (!opd2404_adsp_audio_is_ready()) {
        if (nowMs() >= waitEnd) { setStage(-51); return; }
        IOSleep(50);
    }
    setStage(52);
    if (opd2404_adsp_audio_set_active) opd2404_adsp_audio_set_active(true);
    if (!openGraphs()) {
        if (opd2404_adsp_audio_set_active) opd2404_adsp_audio_set_active(false);
        return;
    }
    setStage(54);
    (void)micBringUp();
    (void)hphBringUp();
    (void)openDpGraphs();
    if (opd2404_adsp_audio_set_active) opd2404_adsp_audio_set_active(false);

    setStage(56);
    if (gAudio.toneMs) playStartupTone();

    if (!publishService()) { setStage(-58); return; }
    __atomic_or_fetch(&gAudio.ctl->state,
                      ShengAudioOutputReady |
                      (gAudio.micReady ? ShengAudioInputReady : 0u) |
                      (gAudio.dpReady ? PadAudioDpReady : 0u) |
                      (gAudio.hphReady ? PadAudioHphReady : 0u),
                      __ATOMIC_RELEASE);
    refreshDpAvailability();
    refreshHphAvailability();
    __atomic_store_n(&gAudio.serving, 1u, __ATOMIC_RELEASE);
    gAudio.bootMs = static_cast<uint32_t>(nowMs() - start);
    setStage(60);
    serveLoop(0);
}
} // namespace

extern "C" IOBufferMemoryDescriptor *opd2404_audio_memory(uint32_t type)
{
    if (!__atomic_load_n(&gAudio.serving, __ATOMIC_ACQUIRE)) return nullptr;
    IOBufferMemoryDescriptor *m = (type == ShengAudioMemoryControl)  ? gAudio.control.get() :
                                  (type == ShengAudioMemoryOutput)   ? gAudio.outRing.get() :
                                  (type == ShengAudioMemoryInput)    ? gAudio.inRing.get()  :
                                  (type == PadAudioMemoryDpOutput)   ? gAudio.dpOutRing.get() :
                                  (type == PadAudioMemoryHphOutput)  ? gAudio.hphOutRing.get() : nullptr;
    if (m) m->retain();
    return m;
}

extern "C" int opd2404_audio_request(uint32_t selector)
{
    if (!__atomic_load_n(&gAudio.serving, __ATOMIC_ACQUIRE)) return -1;
    switch (selector) {
    case ShengAudioStartOutput:
        clkStartSession(PadAudioClkSpeaker);
        __atomic_or_fetch(&gAudio.want, ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
        break;
    case ShengAudioStopOutput:   __atomic_and_fetch(&gAudio.want, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL); break;
    case ShengAudioStartInput:   __atomic_or_fetch(&gAudio.want, ShengAudioInputRunning, __ATOMIC_ACQ_REL); break;
    case ShengAudioStopInput:    __atomic_and_fetch(&gAudio.want, ~ShengAudioInputRunning, __ATOMIC_ACQ_REL); break;
    case PadAudioStartDpOutput:
        clkStartSession(PadAudioClkDp);
        __atomic_or_fetch(&gAudio.want, PadAudioDpRunning, __ATOMIC_ACQ_REL);
        break;
    case PadAudioStopDpOutput:   __atomic_and_fetch(&gAudio.want, ~PadAudioDpRunning, __ATOMIC_ACQ_REL); break;
    case PadAudioStartHphOutput:
        clkStartSession(PadAudioClkHph);
        __atomic_or_fetch(&gAudio.want, PadAudioHphRunning, __ATOMIC_ACQ_REL);
        break;
    case PadAudioStopHphOutput:  __atomic_and_fetch(&gAudio.want, ~PadAudioHphRunning, __ATOMIC_ACQ_REL); break;
    default:                     return -1;
    }
    IOLockWakeup(gAudio.lock, &gAudio.ringCount, false);
    return 0;
}

extern "C" void opd2404_audio_usb_headset_notify(bool connected, uint8_t orientation)
{
    __atomic_store_n(&gAudio.hphOri, orientation ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudio.hphPlugged, connected ? 1u : 0u, __ATOMIC_RELEASE);
    if (gAudio.lock) IOLockWakeup(gAudio.lock, &gAudio.ringCount, false);
}

extern "C" void opd2404_audio_start(void)
{
    unsigned initial = 0;
    if (!__atomic_compare_exchange_n(&gStarted, &initial, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return;
    PE_parse_boot_argn("opd2404-audio-tone", &gAudio.toneMs, sizeof(gAudio.toneMs));
    PE_parse_boot_argn("opd2404-audio-atten", &gAudio.attenDb, sizeof(gAudio.attenDb));
    gAudio.lock = IOLockAlloc();
    gAudio.ringLock = IOSimpleLockAlloc();
    if (!gAudio.lock || !gAudio.ringLock) { setStage(-2); return; }
    thread_t thread = THREAD_NULL;
    if (kernel_thread_start(audioThread, nullptr, &thread) == KERN_SUCCESS)
        thread_deallocate(thread);
    else
        setStage(-3);
}

extern "C" unsigned opd2404_audio_driver_report(char *out, size_t room)
{
    const int32_t st = __atomic_load_n(&gAudio.stage, __ATOMIC_ACQUIRE);
    if (!st) return 0;
    const ShengAudioDiag *diag = gAudio.ctl
        ? reinterpret_cast<const ShengAudioDiag *>(reinterpret_cast<const uint8_t *>(gAudio.ctl) + SHENG_AUDIO_DIAG_OFFSET)
        : nullptr;
    const int n = snprintf(
        out, room,
        "driver: stage=%d pa=0x%llx smmu=0x%x bus0=0x%x bus1=0x%x i2c_fail=%u amps=0x%x lock=0x%x "
        "sysst=%04x,%04x,%04x,%04x,%04x,%04x handle=0x%x status=%d ans=%u sent=%u done=%u "
        "starts=%u stops=%u resync=%u peak=%u svc=%d opens=%d reqs=%d clk=%llu/%u writes=%u vol=%u boot_ms=%u\n"
        "mic: ch=%u stage=%d rails=0x%x prm=0x%x swr=0x%x link=0x%x slv=0x%x dev=%u efuse=0x%02x id=0x%04x err=%u "
        "cap=%d st=%d rdy=%u probe=(pk=%u/%u,avg=%u,nz=%u) ask=%u back=%u pk=%u in_starts=%u in_stops=%u in_resync=%u in_miss=%u\n"
        "dp: stage=%d rdy=%u avail=%u run=%u st=%d sent=%u back=%u pk=%u starts=%u stops=%u resync=%u writes=%u vol=%u name='%s'\n"
        "hph: stage=%d prm=0x%x mux=0x%x swr=0x%x link=0x%x slv=0x%x dev=%u id=0x%04x rdy=%u plug=%u avail=%u run=%u st=%d sent=%u back=%u pk=%u starts=%u stops=%u\n",
        st, static_cast<unsigned long long>(gAudio.bufferPa), gAudio.smmuMask,
        gAudio.busCfg[0], gAudio.busCfg[1], gAudio.i2cFail, gAudio.ampsFound, gAudio.ampsLocked,
        gAudio.ampSysst[0], gAudio.ampSysst[1], gAudio.ampSysst[2],
        gAudio.ampSysst[3], gAudio.ampSysst[4], gAudio.ampSysst[5],
        gAudio.handle, gAudio.lastStatus, gAudio.answers, gAudio.sentPeriods, gAudio.donePeriods,
        gAudio.starts, gAudio.stops, gAudio.resyncs, gAudio.peakOut,
        opd2404_audio_service_stats[0], opd2404_audio_service_stats[1], opd2404_audio_service_stats[3],
        static_cast<unsigned long long>(opd2404_audio_clock_stats[0]),
        diag ? diag->host_clock : 0u,
        diag ? diag->writes : 0u,
        diag ? diag->volume_milli : 0u,
        gAudio.bootMs,
        PAD_AUDIO_IN_CHANNELS,
        gAudio.micStage, gAudio.micRails, gAudio.micPrm, gAudio.micSwrVer, gAudio.micLinkSt,
        gAudio.micSlaves, static_cast<unsigned>(gAudio.wcdDev), gAudio.micEfuse, gAudio.micDevId, gAudio.micSwrErr,
        gAudio.capStage, gAudio.capLastStatus, gAudio.micReady ? 1u : 0u,
        gAudio.capProbePeakL, gAudio.capProbePeakR, gAudio.capProbeMean, gAudio.capProbeNonzero,
        gAudio.capAsked, gAudio.capBack, gAudio.capPeak,
        gAudio.capStarts, gAudio.capStops, gAudio.capResyncs,
        diag ? diag->in_misses : 0u,
        gAudio.dpStage, gAudio.dpReady ? 1u : 0u,
        (gAudio.ctl && (gAudio.ctl->state & PadAudioDpAvailable)) ? 1u : 0u,
        gAudio.dpRunning ? 1u : 0u, gAudio.dpLastStatus,
        gAudio.dpSent, gAudio.dpBack, gAudio.dpPeak,
        gAudio.dpStarts, gAudio.dpStops, gAudio.dpResyncs,
        gAudio.dpCtl ? gAudio.dpCtl->dp_writes : 0u,
        gAudio.dpCtl ? gAudio.dpCtl->dp_volume_milli : 0u,
        gAudio.dpCtl ? gAudio.dpCtl->dp_name : "",
        gAudio.hphStage, gAudio.hphPrm, gAudio.hphMuxVal, gAudio.hphSwrVer, gAudio.hphLinkSt, gAudio.hphSlaves,
        static_cast<unsigned>(gAudio.wcdRxDev), gAudio.hphDevId,
        gAudio.hphReady ? 1u : 0u, gAudio.hphPlugged,
        (gAudio.ctl && (gAudio.ctl->state & PadAudioHphAvailable)) ? 1u : 0u,
        gAudio.hphRunning ? 1u : 0u, gAudio.hphLastStatus,
        gAudio.hphSent, gAudio.hphBack, gAudio.hphPeak, gAudio.hphStarts, gAudio.hphStops);
    return n > 0 && static_cast<size_t>(n) < room ? static_cast<unsigned>(n) : 0;
}
