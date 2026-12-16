// SPDX-License-Identifier: BSD-2-Clause-Patent
    static int padApiPowerTrampoline(void *owner, unsigned long ordinal)
    {
        return static_cast<int>(static_cast<NativeLegacyDisplay *>(owner)->setAPIPowerState(ordinal, nullptr));
    }

    IOReturn setAPIPowerState(unsigned long ordinal, IOService *) override
    {
        opd2404_register_gop_power_fn(&NativeLegacyDisplay::padApiPowerTrampoline);
        opd2404_note_gop_power_request(ordinal);
        if (ordinal > 1 || !logicalPM || !primary || !bootMapping)
            return kIOReturnUnsupported;
#ifndef OPD2404_DIRECT_GOP
        if (!ordinal) return kIOReturnUnsupported;
#endif
        auto *loop = getWorkLoop();
        if (!loop)
            return kIOReturnNotReady;
        return loop->runAction([](OSObject *owner, void *argument, void *, void *, void *) -> IOReturn {
            auto *display = static_cast<NativeLegacyDisplay *>(owner);
            const uint32_t on = argument != nullptr;
#ifdef OPD2404_DIRECT_GOP
            const bool wasBlanked = display->padBlanked;
            if (!on && !display->padBlankForSleep()) {
                native_legacy_pm_observed(5, kIOReturnNotReady, on);
                return kIOReturnNotReady;
            }
#endif
            // Only mark controller/panel power ON when waking; forcing them ON
            // during ordinal==0 breaks macOS display sleep state transitions.
            if (on) opd2404_note_gop_power_on(display);
            OriginalLegacyStateRequest state{0, on, 0, on, 1, {}};
            const IOReturn status = display->applyStateRequest(&state, false);
#ifdef OPD2404_DIRECT_GOP
            if (status == kIOReturnSuccess) {
#if PAD_BACKLIGHT_PM
                // The glass must leave DCS sleep before either LED string
                // comes on. Enter sleep only after both LEDs are dark.
                if ((on && !display->padPanelStandby(false)) || !opd2404_backlight_power(on) ||
                    (!on && !display->padPanelStandby(true))) {
                    // Undo both the family power state and physical
                    // transition on failure. Preserve the last successful
                    // sleep state for the next request.
                    if (wasBlanked) {
                        (void)opd2404_backlight_power(false);
                        (void)display->padPanelStandby(true);
                    } else if (display->padPanelStandby(false)) {
                        (void)opd2404_backlight_power(true);
                    }
                    const uint32_t prior = wasBlanked ? 0u : 1u;
                    OriginalLegacyStateRequest rollback{0,prior,0,prior,1,{}};
                    (void)display->applyStateRequest(&rollback,false);
                    display->padBlanked = wasBlanked;
                    display->padArmVblank();
                    native_legacy_pm_observed(5, kIOReturnNotReady, on);
                    return kIOReturnNotReady;
                }
#endif
                display->padBlanked = !on;
                opd2404_gop_set_asleep(!on);
                display->padArmVblank();
            } else display->padBlanked = wasBlanked;
#endif
            native_legacy_pm_observed(5, status, on);
            return status;
        }, this, reinterpret_cast<void *>(ordinal));
    }
