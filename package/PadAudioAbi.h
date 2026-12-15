/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* OPD2404 extensions to ShengAudioAbi.h for DisplayPort external audio output.
 * Lives in the unused 1024..2047 byte window of the 4 KiB control page so existing
 * ShengAudioControl (0..112), ShengAudioDiag (2048..), and ShengAudioTrace (2560..)
 * remain 100% binary-compatible.
 */
#ifndef PAD_AUDIO_ABI_H
#define PAD_AUDIO_ABI_H
#include "ShengAudioAbi.h"

/* Extra memory type & scalar selectors extending ShengAudioAbi.h */
enum { PadAudioMemoryDpOutput = 3, PadAudioMemoryHphOutput = 4 };
enum {
    PadAudioStartDpOutput  = 5,
    PadAudioStopDpOutput   = 6,
    PadAudioStartHphOutput = 7,
    PadAudioStopHphOutput  = 8,
};

/* OPD2404 uses dual-mic stereo capture (AMIC1 + AMIC3 -> ADC1 + ADC2 -> DEC1 + DEC0) */
#define PAD_AUDIO_IN_CHANNELS 2u

/* Extra state bits in ShengAudioControl::state */
enum {
    PadAudioDpReady      = 1u << 4,
    PadAudioDpAvailable  = 1u << 5,
    PadAudioDpRunning    = 1u << 6,
    PadAudioHphReady     = 1u << 7,
    PadAudioHphAvailable = 1u << 8,
    PadAudioHphRunning   = 1u << 9,
};

#define PAD_AUDIO_DP_OFFSET  1024u
#define PAD_AUDIO_HPH_OFFSET 1280u

typedef struct {
    volatile uint64_t dp_out_frames;
    volatile uint64_t dp_out_written;
    volatile uint64_t dp_out_written_host;
    volatile uint32_t dp_volume_milli;
    volatile uint32_t dp_writes;
    volatile uint32_t dp_mix_peak;
    volatile uint32_t dp_out_late;
    volatile uint32_t dp_name_seq;
    char dp_name[32];
} PadAudioDpState;

typedef struct {
    volatile uint64_t hph_out_frames;
    volatile uint64_t hph_out_written;
    volatile uint64_t hph_out_written_host;
    volatile uint32_t hph_volume_milli;
    volatile uint32_t hph_writes;
    volatile uint32_t hph_mix_peak;
    volatile uint32_t hph_out_late;
    volatile uint32_t hph_name_seq;
    char hph_name[32];
} PadAudioHphState;

#endif
