// SPDX-License-Identifier: BSD-2-Clause-Patent
// One-shot CTL0 clone. Flips may continue during capture. Power, panel
// timing, release and other captures must wait for the current owner.
IOBufferMemoryDescriptor *padWbMemory = nullptr;
uint32_t padWbIova = 0;
bool padWbArmed = false;
uint64_t padWbLastUse = 0;
pad_dpu::wb::Backup padWbSaved{};
bool padWbTracing = false;
PadWbTarget *padWbBusy=nullptr;
bool padWbClosing=false, padWbYield=false, padWbDeferredKick=false;
uint64_t padWbBegan=0, padWbLeftAt=0;
uint32_t padWbPrior=0;
uint64_t padWbHeldSince=0, padWbReleasedUs=0;
void padWbNoteHeld(uint64_t now) {
    const auto us=now-padWbHeldSince;
    if (us>padWbTime.longestHeld) padWbTime.longestHeld=uint32_t(us);
}
void padWbLeave() {
    padWbLeftAt=nowUs();
    padWbNoteHeld(padWbLeftAt);
}
void padWbReturn() {
    padWbHeldSince=nowUs();
    padWbReleasedUs+=padWbHeldSince-padWbLeftAt;
}
// The capture thread enters through the display command gate. Let the
// workloop service producer fences, vblank and swaps while the two WB
// engines advance. The processor resumes with the same gate held.
void padWbPause() {
    if (!padWbYield) { IOSleep(1); return; }
    uint64_t period=0;
    nanoseconds_to_absolutetime(1000000,&period);
    padWbLeave();
    padHzGate->commandSleep(&padWbYield,mach_absolute_time()+period,THREAD_UNINT);
    padWbReturn();
}
void padWaitForCapture() {
    while (padWbBusy) padHzGate->commandSleep(&padWbBusy,THREAD_UNINT);
}
void padWbStep(unsigned step) {
    if (padWbTracing && native_ufs_dpu_step)
        native_ufs_dpu_step(step,padActivePanelHz,padRead(0x360ac),padRead(0x360b0)&0xffff,
                            padRead(0x16018),padRead(0x1014),native_ufs_dpu_live(1));
}
bool padWbActiveVideo() {
    // A low refresh mode extends the front porch by up to 7094 lines.
    // Reconfigure both dedicated taps while their source pipelines are
    // scanning the same active frame, with time left to arm the flush.
    const auto *m=padTiming(padActivePanelHz);
    if (!m) return false;
    const unsigned first=m->vpw + m->vbp + 16;
    const uint64_t until=nowUs()+2000000u/m->hz+3000;
    do {
        const unsigned l=padRead(0x360b0)&0xffffu, r=padRead(0x370b0)&0xffffu;
        if (l>=first && r>=first && l<first+1120 && r<first+1120 &&
            padRead(0x360ac)==padRead(0x370ac)) return true;
        padWbPause();
    } while(nowUs()<until);
    return false;
}

bool padWbAllocate() {
    if (padWbIova) return true;
    if (!native_ufs_dpu_writeback) return false;
    if (!padWbMemory) {
        const auto opts = IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryMapperNone);
        padWbMemory=IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,opts,pad_dpu::wb::bytes,16384);
        if (!padWbMemory || !padWbMemory->getBytesNoCopy()) {
            OSSafeReleaseNULL(padWbMemory);
            return false;
        }
        bzero(padWbMemory->getBytesNoCopy(),pad_dpu::wb::bytes);
    }
    padWbIova = native_ufs_dpu_writeback(padWbMemory);
    return padWbIova != 0;
}
bool padWbFlush(bool enable) {
    using namespace pad_dpu::wb;
    const uint32_t left=padRead(0x360ac), right=padRead(0x370ac);
    const bool useIrq = enable && padWbYield && padWbIrqSource != nullptr && !padVblank.failed;
    if (useIrq) padArmWbIrq(done, true);
    padWrite(0x16108,wbMask);
    padWrite(0x1610c,tapMask);
    __asm__ volatile("dsb sy" ::: "memory");
    padWrite(0x16018,flush);
    __asm__ volatile("dsb sy" ::: "memory");
    padWbStep(enable ? 5 : 9);
    const unsigned limit=4000u/(padActivePanelHz ? padActivePanelHz : 30u)+16u;
    bool ok = false;
    if (enable) {
        padWbDiag.dbg[0] = padWbDiag.dbg[1] = 0u;
        padWbDiag.dbg[2] = padRead(0x360b0) & 0xffffu;
        padWbDiag.dbg[3] = padRead(0x16018);
    }
    for (unsigned i=0; i<limit; ++i) {
        if (enable) {
            const uint32_t l0 = padRead(engine(0)+0x184) & 0xffffu;
            const uint32_t l1 = padRead(engine(1)+0x184) & 0xffffu;
            if (l0 > padWbDiag.dbg[0]) padWbDiag.dbg[0] = l0;
            if (l1 > padWbDiag.dbg[1]) padWbDiag.dbg[1] = l1;
        }
        uint32_t irq=padRead(0x1014) & done;
        if (useIrq) irq |= padConsumeWbIrq();
        if (enable) padWbDiag.irq |= irq;
        if (native_ufs_dpu_live && (native_ufs_dpu_live(1) & 0xc00001feu) && enable) break;
        const unsigned need = enable ? 1u : 2u;
        if (!(padRead(0x16018)&flush) && padRead(0x360ac)-left>=need && padRead(0x370ac)-right>=need &&
            (!enable || padWbDiag.irq==done)) { ok = true; break; }
        padWbPause();
    }
    if (enable && !ok) {
        padWbDiag.dbg[4] = padRead(0x16064);
        padWbDiag.dbg[5] = padRead(0x1360);
        padWbDiag.dbg[6] = padRead(0x1364);
        padWbDiag.dbg[7] = (padRead(0x65178) & 0xffu) | ((padRead(0x66178) & 0xffu) << 8) | ((padRead(0x1014) & 0xffffu) << 16);
    }
    if (useIrq) {
        padArmWbIrq(done, false);
        if (!ok) __atomic_fetch_add(&padIrqDiag.wbTimeout, 1u, __ATOMIC_RELAXED);
    }
    return ok;
}
bool padWbDrain() {
    using namespace pad_dpu::wb;
    if (!padWbArmed) return true;
    auto wr=[this](unsigned off,uint32_t v){padWrite(off,v);};
    padWbStep(7);
    // Always attempt to detach both targets, even after a lost vblank.
    (void)padWbActiveVideo();
    pad_dpu::wb::disable(wr);
    if (!padWbFlush(false) || padRead(0x160ec) || padRead(0x160f0)) {
        ++padWbDiag.drainFailed;
        return false;
    }
    padWrite(0x1018,done);
    padWbStep(10);
    restore(wr,padWbSaved);
    __asm__ volatile("dsb sy" ::: "memory");
    padWbArmed=false;
    if (padWbDeferredKick && !padBlanked && !padDcsAsleep) {
        padWbDeferredKick=false;
        kickSwapQueue();
    }
    return true;
}
void padWbRelease() {
    if (!padWbMemory) return;
    if (padWbArmed && (!padDpu || !padDisplayBusLive() || !padWbDrain())) return;
    // A failed TLB invalidation leaves the memory pinned.
    if (!native_ufs_dpu_writeback || !native_ufs_dpu_writeback(nullptr)) return;
    padWbIova=0;
    OSSafeReleaseNULL(padWbMemory);
}
IOReturn padWbFinish(IOReturn rc) {
    auto &target=*padWbBusy;
    if (rc==kIOReturnSuccess) {
        padWbDiag.coverage=target.frame.coverage;
        if (padWbDiag.coverage!=4*padHeight) rc=kIOReturnIOError;
    }
    if (rc==kIOReturnSuccess) {
        padWbDiag.full[0]=target.frame.full[0];
        padWbDiag.full[1]=target.frame.full[1];
        padWbDiag.checksum=target.frame.checksum;
        ++padWbDiag.complete;
        padWbStep(12);
    } else if (target.phase!=PadWbTarget::Begin) {
        ++padWbDiag.failed;
    }
    target.phase=PadWbTarget::Done;
    target.data=nullptr;
    const uint64_t now=nowUs();
    padWbNoteHeld(now);
    const uint32_t delta=opd2404_flip_stats[2]-padWbPrior;
    padWbTime.elapsed+=now-padWbBegan;
    padWbTime.yielded+=padWbReleasedUs;
    padWbTime.latches+=delta;
    padWbTime.overlaps+=(delta!=0);
    ++padWbTime.captures;
    padWbTracing=padWbYield=false;
    padWbBusy=nullptr;
    padHzGate->commandWakeup(&padWbBusy);
    if (padWbDeferredKick && !padWbArmed && !padBlanked && !padDcsAsleep) {
        padWbDeferredKick=false;
        kickSwapQueue();
    }
    return rc;
}
IOReturn padWbCapture(unsigned tap, PadWbTarget *target) {
    using Target=PadWbTarget;
    if (!target || tap>5 || (target->pixels && (!target->w || !target->h ||
        target->w>padWidth || target->h>padHeight))) return kIOReturnBadArgument;
    if (target->phase==Target::Begin) {
        if (padWbClosing || padWbBusy || !padHzGate) return kIOReturnBusy;
        padWbBusy=target;
        padWbTracing=(tap&2u)!=0;
        padWbYield=&opd2404_dpu_concurrent_wb &&
                   __atomic_load_n(&opd2404_dpu_concurrent_wb,__ATOMIC_RELAXED) &&
                   getWorkLoop() && !getWorkLoop()->onThread() && !padWbTracing;
        padWbReleasedUs=0;
        padWbBegan=padWbHeldSince=nowUs();
        padWbPrior=opd2404_flip_stats[2];
        const auto rc=padWbReserve();
        if (rc!=kIOReturnSuccess) return padWbFinish(rc);
        target->data=static_cast<uint8_t *>(padWbMemory->getBytesNoCopy());
        target->phase=Target::Prime;
        if (padWbYield) { padWbLeave(); return kIOReturnSuccess; }
        target->prepare();
    } else {
        if (padWbBusy!=target) return kIOReturnBadArgument;
        padWbReturn();
        if (target->phase==Target::Read) return padWbFinish(kIOReturnSuccess);
    }
    const auto rc=padWbTransfer(tap&1u);
    if (rc!=kIOReturnSuccess) return padWbFinish(rc);
    target->phase=Target::Read;
    if (padWbYield) { padWbLeave(); return kIOReturnSuccess; }
    target->readback(tap&4u);
    return padWbFinish(kIOReturnSuccess);
}
IOReturn padWbReserve() {
    using namespace pad_dpu::wb;
    if (!padReady || !padUseSlots || !padQualified || padChangingMode || padBlanked ||
        padDcsAsleep || !padDisplayBusLive() || !padActivePanelHz || !native_ufs_dpu_live ||
        (native_ufs_dpu_live(1)&0xc00001feu)) return kIOReturnNotReady;
    padWbStep(1);
    // A previous detach timeout leaves the buffer pinned and armed.
    // Retry the hardware drain before allowing CPU access or another DMA.
    if (!padWbDrain()) return kIOReturnBusy;
    padLayoutQueued=padLayoutLatched=false;
    // Firmware and an external display may not have a claim on these
    // engines. Do not acknowledge a foreign user's interrupt.
    if (padRead(0x160ec) || padRead(0x160f0) || padRead(0x170ec) || padRead(0x170f0) ||
        (padRead(0x1010)&done)) return kIOReturnExclusiveAccess;
    padWbLastUse = nowUs();
    if (!padWbAllocate()) return kIOReturnNoMemory;
    padWbStep(2);
    return kIOReturnSuccess;
}
IOReturn padWbTransfer(unsigned tap) {
    using namespace pad_dpu::wb;
    ++padWbDiag.started;
    padWbStep(3);
    // Address-only flips use disjoint flush bits, but avoid colliding with
    // in-flight CWB/CTL/LM topology flushes and lift MDP OPP before sampling
    // the active-video window so a PLL ramp cannot consume the latch margin.
    for (unsigned attempt = 0; attempt < 6; ++attempt) {
        for (unsigned i=0;i<60 && (padPending || (padRead(0x16018)&(flush|0x3c0u)));++i) padWbPause();
        if (padRead(0x16018)&flush) return kIOReturnBusy;
        if (attempt == 0) {
            padUpdateDpuPerf(true);
            padWbStep(4);
        }
        if (!padWbActiveVideo()) return kIOReturnTimeout;
        if (!padPending && !(padRead(0x16018)&(flush|0x3c0u))) break;
    }
    padWbDiag.tap=tap;
    padWbDiag.full[0]=padWbDiag.full[1]=0;
    padWbDiag.irq=padWbDiag.coverage=0;
    padWrite(0x1018,done);
    __asm__ volatile("dsb sy" ::: "memory");
    padWbArmed=true;
    setup([this](unsigned off){return padRead(off);},
          [this](unsigned off,uint32_t v){padWrite(off,v);},padWbSaved,padWbIova,tap);
    opd2404_dpu_setup_wb_qos(0u, true);
    opd2404_dpu_setup_wb_qos(1u, true);
    bool ok=padWbFlush(true);
    padWbStep(6);
    padWbDiag.pending=padRead(0x16018);
    padWbDiag.fsr=native_ufs_dpu_live(1);
    padWbDiag.lines[0]=padRead(engine(0)+0x184);
    padWbDiag.lines[1]=padRead(engine(1)+0x184);
    if (!padWbDrain()) return kIOReturnIOError;
    padWbStep(11);
    return ok && !(padWbDiag.fsr&0xc00001feu) ? kIOReturnSuccess : kIOReturnIOError;
}
