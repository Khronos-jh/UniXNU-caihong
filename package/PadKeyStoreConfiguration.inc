// SPDX-License-Identifier: BSD-2-Clause-Patent
        // OPD2404 macOS 26C5035r AppleKeyStore selector completion & telemetry
        // (adapted from ios-on-switch-lmao AKSSelectors.h).
        // Selector 31 (aks_get_configuration): return macOS AppleKeyStore DER defaults
        // (etp, epp, [guuid], mua, cf, bd, [uuuid], gp=0, cpg=0; matches upstream PR #4
        // so MKBDeviceGetGracePeriod succeeds and macOS Lock Screen settings loads).
        case 31: {
            if (args->scalarInputCount > 1 || args->scalarOutputCount != 0 ||
                (args->scalarInputCount == 1 && !args->scalarInput) ||
                args->structureInputSize != 0 || args->structureInputDescriptor) {
                rc = kIOReturnBadArgument;
                break;
            }
            if (args->scalarInputCount == 1) {
                const int32_t handle = static_cast<int32_t>(args->scalarInput[0]);
                if (handle != 0 && handle != -2 && handle != -3 && handle != -6) {
                    rc = kIOReturnNotFound;
                    break;
                }
            }
            uint8_t key[32], guuid[32], uuuid[32];
            const uint8_t *gp = nullptr, *up = nullptr;
            if (deviceKey(key)) {
                const uint8_t gl = 'G', ul = 'U';
                Sha256 hg, hu;
                hg.update(key, 32); hg.update(&gl, 1); hg.final(guuid);
                hu.update(key, 32); hu.update(&ul, 1); hu.final(uuuid);
                gp = guuid;
                up = uuuid;
            }
            auto octetSize = [](const char *k, size_t vl) -> size_t {
                size_t kl = 0; while (k[kl]) ++kl;
                return 2 + (2 + kl) + (2 + vl);
            };
            auto putInt = [](DerWriter &w, const char *k, uint64_t v) {
                uint8_t c[9]; size_t kl = 0; while (k[kl]) ++kl;
                size_t il = derIntegerContent(v, c);
                w.put(0x30); w.len((2 + kl) + (2 + il));
                w.put(0x0c); w.put((uint8_t)kl); for (size_t i = 0; i < kl; ++i) w.put((uint8_t)k[i]);
                w.put(0x02); w.put((uint8_t)il); for (size_t i = 0; i < il; ++i) w.put(c[i]);
            };
            auto putOctet = [](DerWriter &w, const char *k, const uint8_t *val, size_t vl) {
                size_t kl = 0; while (k[kl]) ++kl;
                w.put(0x30); w.len((2 + kl) + (2 + vl));
                w.put(0x0c); w.put((uint8_t)kl); for (size_t i = 0; i < kl; ++i) w.put((uint8_t)k[i]);
                w.put(0x04); w.put((uint8_t)vl); for (size_t i = 0; i < vl; ++i) w.put(val[i]);
            };
            size_t total = entrySize("etp", 172800) + entrySize("epp", 604800) +
                           entrySize("mua", 10) + entrySize("cf", 1) + entrySize("bd", 5) +
                           entrySize("gp", 0) + entrySize("cpg", 0);
            if (gp) total += octetSize("guuid", 16);
            if (up) total += octetSize("uuuid", 16);
            uint8_t der[192];
            DerWriter w{der, sizeof der};
            w.put(0x31); w.len(total);
            putInt(w, "etp", 172800);
            putInt(w, "epp", 604800);
            if (gp) putOctet(w, "guuid", gp, 16);
            putInt(w, "mua", 10);
            putInt(w, "cf", 1);
            putInt(w, "bd", 5);
            if (up) putOctet(w, "uuuid", up, 16);
            putInt(w, "gp", 0);
            putInt(w, "cpg", 0);
            if (!w.ok || !w.n) { rc = kIOReturnNoSpace; break; }
            rc = writeOutput(args, der, w.n);
            if (rc == kIOReturnSuccess)
                __atomic_fetch_add(&opd2404_aks_stats[5], 1ULL, __ATOMIC_RELAXED);
            break;
        }
        // kSelLockDevice (8), kSelLockDeviceNow (32), kSelAssertPromote (100):
        // harmless no-op acknowledgements in an unencrypted software-ACM profile.
        case 8:
        case 32:
        case 100:
            args->scalarOutputCount = 0;
            rc = kIOReturnSuccess;
            __atomic_fetch_add(&opd2404_aks_stats[1], 1ULL, __ATOMIC_RELAXED);
            break;
        // kSelNotifyStateSet (102) / kSelNotifyStateIsSet (103): track persisted
        // notification-armed flag so clients polling selector 103 succeed instead
        // of receiving kAksUnsupported.
        case 102:
            __atomic_store_n(&opd2404_aks_stats[4], 1ULL, __ATOMIC_RELEASE);
            args->scalarOutputCount = 0;
            rc = kIOReturnSuccess;
            __atomic_fetch_add(&opd2404_aks_stats[1], 1ULL, __ATOMIC_RELAXED);
            break;
        case 103:
            if (args->scalarOutputCount < 1 || !args->scalarOutput) {
                rc = kIOReturnBadArgument;
                break;
            }
            args->scalarOutput[0] = __atomic_load_n(&opd2404_aks_stats[4], __ATOMIC_ACQUIRE);
            args->scalarOutputCount = 1;
            rc = kIOReturnSuccess;
            __atomic_fetch_add(&opd2404_aks_stats[1], 1ULL, __ATOMIC_RELAXED);
            break;
        // kSelSeSupportInRecovery (107): report no hardware SE in recovery cleanly.
        case 107:
            if (args->scalarInputCount != 0 || args->scalarOutputCount != 1 || !args->scalarOutput) {
                rc = kIOReturnBadArgument;
                break;
            }
            args->scalarOutput[0] = 0;
            rc = kIOReturnSuccess;
            __atomic_fetch_add(&opd2404_aks_stats[1], 1ULL, __ATOMIC_RELAXED);
            break;
