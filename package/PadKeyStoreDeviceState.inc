// SPDX-License-Identifier: BSD-2-Clause-Patent
            // On macOS, MobileKeyBag negates DeviceHandle into an AKS keybag
            // handle (keybagd_getDeviceLockState: -1 -> -3, otherwise -handle):
            // system_keybag_handle (0), backup/legacy (-2), device_keybag_handle
            // (-3), and session_keybag_handle (-6, queried by dasd
            // _DASFileProtectionPolicy and ProactiveSupport via DeviceHandle=6)
            // are device/session state queries, while -uid (e.g. -501) is a
            // per-user SEP keybag query. This board has no per-user SEP keybags;
            // returning kIOReturnNotFound (0xe00002f0, which MobileKeyBag maps
            // to -8 and LocalAuthentication maps to LACKeyBagStateNotFound) for
            // bad_keybag_handle (-1) and per-user handles lets coreauthd verify
            // user passwords via OpenDirectory while keeping Class C / session
            // device state queries unlocked.
            static_assert(kIOReturnNotFound == static_cast<IOReturn>(0xe00002f0),
                          "MobileKeyBag maps kIOReturnNotFound (0xe00002f0) to -8");
            if (args->scalarInputCount == 1 && args->scalarInput) {
                const int32_t handle = static_cast<int32_t>(args->scalarInput[0]);
                if (handle != 0 && handle != -2 && handle != -3 && handle != -6) {
                    rc = kIOReturnNotFound;
                    break;
                }
            }
