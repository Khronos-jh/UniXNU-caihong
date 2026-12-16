// SPDX-License-Identifier: BSD-2-Clause-Patent
// In NativeAdrenoPublish.cpp. Wait outside the scheduler and revalidate the
// whole in-band user request after waking. No VM or client entry survives a
// dropped lock. The wake lock serializes recheck/sleep against a dual latch.
extern "C" bool opd2404_scanout_busy(uint64_t) __attribute__((weak_import));
extern "C" { uint32_t opd2404_scanout_waits[7]; }
extern "C" void opd2404_scanout_released(void) {
    auto *waiters=opd2404_scanout_waits+4;
    if (!__atomic_load_n(waiters,__ATOMIC_SEQ_CST)) return;
    IOLockLock(g.wake_lock);
    IOLockWakeup(g.wake_lock,waiters,false);
    IOLockUnlock(g.wake_lock);
}

static IOReturn padDispatchProducer(const bool &live, NativeAdrenoUserClient *const &client, uint32_t method,
        const void *input, size_t inputSize, void *output, size_t outputSize, uint64_t *lockWait) {
    uint64_t deadline=0;
    for (;;) {
        if (!live || !client) return kIOReturnNotReady;
        const IOReturn rc=client->dispatch(method,input,inputSize,output,outputSize,&g.clock);
        if (rc!=kIOReturnBusy ||
            (method!=NativeAdrenoMethodSubmitManifest && method!=NativeAdrenoMethodSubmitManifestFlex))
            return rc;
        const uint64_t key=client->padBlockedSurface();
        if (!key || !g.wake_lock || !opd2404_scanout_busy) return rc;
        auto *stats=opd2404_scanout_waits;
        __atomic_fetch_add(stats,1u,__ATOMIC_RELAXED);
        // Fail a stalled transfer at the same deadline as the CTL watchdog.
        // A timeout must never grant permission to overwrite a live surface.
        if (!deadline) clock_interval_to_deadline(250, NSEC_PER_MSEC, &deadline);
        const uint64_t start=mach_absolute_time();
        unlockTimed(lockWait);
        __atomic_fetch_add(stats+4,1u,__ATOMIC_SEQ_CST);
        IOLockLock(g.wake_lock);
        while (opd2404_scanout_busy(key)) {
            if (IOLockSleepDeadline(g.wake_lock,stats+4,deadline,THREAD_UNINT)==THREAD_TIMED_OUT) break;
        }
        const bool busy=opd2404_scanout_busy(key);
        IOLockUnlock(g.wake_lock);
        __atomic_fetch_sub(stats+4,1u,__ATOMIC_SEQ_CST);
        lockTimed(lockWait);
        const uint32_t elapsed=microseconds(start,mach_absolute_time());
        if (elapsed>__atomic_load_n(stats+3,__ATOMIC_RELAXED)) __atomic_store_n(stats+3,elapsed,__ATOMIC_RELAXED);
        __atomic_fetch_add(stats+(busy?2:1),1u,__ATOMIC_RELAXED);
        if (busy) return kIOReturnTimeout;
    }
}
