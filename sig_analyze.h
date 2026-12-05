#pragma once

#include "sig_signal.h"

typedef enum {
    SigEncUnknown = 0,
    SigEncPwm,
    SigEncPpm,
    SigEncManchester,
    SigEncOok,
} SigEncoding;

typedef enum {
    SigDecAuto = 0,
    SigDecPwm,
    SigDecPpm,
    SigDecManchester,
    SigDecOok,
    SigDecCount,
} SigDecoderMode;

typedef struct SigAnalysis {
    bool valid;

    /* Histogram (16 adaptive log bins) */
    uint16_t hist_all[SIG_HIST_BINS];
    uint16_t hist_high[SIG_HIST_BINS];
    uint16_t hist_low[SIG_HIST_BINS];
    uint16_t hist_max_all;
    uint16_t hist_max_high;
    uint16_t hist_max_low;

    /* Cluster & TE estimation */
    uint32_t est_te_us;
    uint32_t short_us;
    uint16_t short_count;
    uint32_t long_us;
    uint16_t long_count;
    uint32_t sync_us;
    uint16_t long_short_ratio_x10;

    uint32_t high_short_us;
    uint32_t high_long_us;
    uint32_t low_short_us;
    uint32_t low_long_us;

    /* Frame segmentation */
    uint16_t frame_starts[SIG_MAX_FRAMES];
    uint16_t frame_ends[SIG_MAX_FRAMES];
    uint16_t frame_start;
    uint16_t frame_end;
    uint16_t frame_count;
    uint16_t selected_frame;
    uint16_t repeat_matches;

    /* Encoding & Decode output */
    SigEncoding detected_encoding;
    SigDecoderMode requested_decoder;
    SigDecoderMode active_decoder;
    bool inverted;
    bool lsb_first;

    uint8_t bits[SIG_MAX_BITS];
    uint16_t bit_count;
    uint8_t bytes[SIG_MAX_BITS / 8u];
    uint8_t byte_count;
    uint8_t entropy_score;
    char entropy_label[8];
    char hex_str[64];
    char fingerprint[48];
    char checksum_note[32];
} SigAnalysis;

typedef struct SigDiff {
    bool valid;
    uint16_t compared_bits;
    uint16_t diff_bits;
    uint8_t similarity_pct;
    int32_t te_delta_us;
    bool same_bit_len;
    bool same_freq;
    uint8_t diff_mask[SIG_MAX_BITS];
    char verdict[36];
    char changed_summary[48];
} SigDiff;

/* frame_select: -1 = auto best frame, 0..N-1 = specific frame */
void sig_analyze_capture(
    const SigCapture* cap,
    SigDecoderMode decoder_mode,
    bool invert,
    bool lsb_first,
    int8_t frame_select,
    SigAnalysis* out);

void sig_compute_diff(
    const SigCapture* cap_a,
    const SigAnalysis* an_a,
    const SigCapture* cap_b,
    const SigAnalysis* an_b,
    SigDiff* out);

const char* sig_encoding_name(SigEncoding enc);
const char* sig_decoder_name(SigDecoderMode mode);
const char* sig_hist_bin_label(uint8_t bin);
