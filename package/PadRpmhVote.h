// SPDX-License-Identifier: BSD-2-Clause-Patent
// Coordinated APSS RSC DRV2 (TCS 2) RPMh vote aggregator for OPD2404 / SM8650.
// Prevents DPU, Camera, Iris, and CpuFreq from clobbering shared ARC (mmcx.lvl,
// mxc.lvl, mx.lvl) or BCM (MM0, MM1, SH0, MC0, ACV) votes on DRV2.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    OPD2404_RPMH_CLIENT_DPU    = 0,
    OPD2404_RPMH_CLIENT_CAMERA = 1,
    OPD2404_RPMH_CLIENT_IRIS   = 2,
    OPD2404_RPMH_CLIENT_CPU    = 3,
    OPD2404_RPMH_CLIENT_COUNT  = 4,
};

typedef struct {
    uint32_t address;
    uint32_t unit;
    uint16_t width;
    uint8_t vcd;
    uint8_t level_count;
    uint16_t levels[16];
} Opd2404RpmhInfo;

// Pure aggregation helper (also usable in host unit tests).
// For ARC (slave 3): returns max across all clients.
// For BCM (slave 5): returns sum(x[13:0]) clamped 0x3fff, max(y[27:14]) clamped
// 0x3fff, valid (bit 29) if any client is valid, preserving caller commit (bit 30).
// For other slaves (e.g. VRM = 4): returns rawWord unchanged.
uint32_t opd2404_rpmh_merge_write(unsigned client, uint32_t addr, uint32_t rawWord);

// Look up an entry by 1..8 char name in AOP cmd-db (0x81c60000).
bool opd2404_rpmh_lookup(const char *name, Opd2404RpmhInfo *out);

// Return the ARC level index for >= level (0 disables vote).
uint32_t opd2404_rpmh_arc_index(const Opd2404RpmhInfo *info, uint32_t level);

// Encode a BCM vote word from avg/peak bandwidth in kB/s (busWidth bytes, e.g. 16/4).
uint32_t opd2404_rpmh_encode_bcm(const Opd2404RpmhInfo *info, uint64_t abKbps,
                                 uint64_t ibKbps, uint32_t busWidth, bool commit);

// Merge and transmit 1..4 active-only commands on APSS RSC DRV2 TCS 2.
bool opd2404_rpmh_send(unsigned client, const uint32_t *addrs, const uint32_t *vals,
                       unsigned count);

// Format tracked ARC/BCM aggregated words and per-client votes.
unsigned opd2404_rpmh_report(char *buf, size_t size);

#ifdef __cplusplus
}
#endif
