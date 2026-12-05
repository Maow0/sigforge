#include "sig_analyze.h"

#include <stdio.h>
#include <string.h>

static const uint32_t HIST_EDGES[SIG_HIST_BINS] = {
    150u,
    250u,
    350u,
    500u,
    700u,
    1000u,
    1400u,
    2000u,
    3000u,
    4500u,
    6500u,
    10000u,
    15000u,
    25000u,
    50000u,
    0xFFFFFFFFu,
};

static const char* const HIST_LABELS[SIG_HIST_BINS] = {
    "<150u",
    "200u",
    "300u",
    "420u",
    "600u",
    "850u",
    "1.2m",
    "1.7m",
    "2.5m",
    "3.7m",
    "5.5m",
    "8.2m",
    "12m",
    "20m",
    "37m",
    ">50m",
};

const char* sig_hist_bin_label(uint8_t bin) {
    if(bin >= SIG_HIST_BINS) return "";
    return HIST_LABELS[bin];
}

const char* sig_encoding_name(SigEncoding enc) {
    switch(enc) {
    case SigEncPwm:
        return "PWM";
    case SigEncPpm:
        return "PPM";
    case SigEncManchester:
        return "MANCH";
    case SigEncOok:
        return "OOK";
    default:
        return "UNK";
    }
}

const char* sig_decoder_name(SigDecoderMode mode) {
    switch(mode) {
    case SigDecAuto:
        return "AUTO";
    case SigDecPwm:
        return "PWM";
    case SigDecPpm:
        return "PPM";
    case SigDecManchester:
        return "MANCH";
    case SigDecOok:
        return "OOK";
    default:
        return "AUTO";
    }
}

static uint32_t abs_i32(int32_t v) {
    return (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
}

static uint8_t hist_bin_for(uint32_t us) {
    for(uint8_t i = 0; i < SIG_HIST_BINS; i++) {
        if(us < HIST_EDGES[i]) return i;
    }
    return SIG_HIST_BINS - 1u;
}

typedef struct {
    uint64_t sum;
    uint16_t count;
    uint32_t mean;
} PulseCluster;

#define MAX_CLUSTERS 6u

static uint8_t build_clusters(
    const SigCapture* cap,
    int8_t polarity,
    PulseCluster out_clusters[MAX_CLUSTERS]) {
    memset(out_clusters, 0, sizeof(PulseCluster) * MAX_CLUSTERS);
    uint8_t n_clusters = 0;

    for(uint16_t i = 0; i < cap->pulse_count; i++) {
        int32_t p = cap->pulses[i];
        if(polarity > 0 && p < 0) continue;
        if(polarity < 0 && p > 0) continue;

        uint32_t d = abs_i32(p);
        if(d < 60u || d > 12000u) continue;

        int8_t best = -1;
        uint32_t best_err = 0xFFFFFFFFu;
        for(uint8_t c = 0; c < n_clusters; c++) {
            uint32_t m = out_clusters[c].mean;
            uint32_t diff = (d > m) ? (d - m) : (m - d);
            uint32_t tol = (m * 28u) / 100u + 35u;
            if(diff <= tol && diff < best_err) {
                best_err = diff;
                best = (int8_t)c;
            }
        }

        if(best >= 0) {
            out_clusters[best].sum += d;
            out_clusters[best].count++;
            out_clusters[best].mean =
                (uint32_t)(out_clusters[best].sum / out_clusters[best].count);
        } else if(n_clusters < MAX_CLUSTERS) {
            out_clusters[n_clusters].sum = d;
            out_clusters[n_clusters].count = 1u;
            out_clusters[n_clusters].mean = d;
            n_clusters++;
        }
    }

    for(uint8_t i = 0; i < n_clusters; i++) {
        for(uint8_t j = (uint8_t)(i + 1u); j < n_clusters; j++) {
            if(out_clusters[j].count > out_clusters[i].count) {
                PulseCluster tmp = out_clusters[i];
                out_clusters[i] = out_clusters[j];
                out_clusters[j] = tmp;
            }
        }
    }
    return n_clusters;
}

static bool pick_two_data_clusters(
    const PulseCluster* clusters,
    uint8_t n,
    uint32_t* out_short,
    uint16_t* out_short_cnt,
    uint32_t* out_long,
    uint16_t* out_long_cnt) {
    *out_short = 0;
    *out_short_cnt = 0;
    *out_long = 0;
    *out_long_cnt = 0;

    if(n == 0) return false;
    uint16_t min_hits = (clusters[0].count >= 6u) ? 3u : 1u;

    PulseCluster top[2];
    uint8_t found = 0;
    for(uint8_t i = 0; i < n && found < 2u; i++) {
        if(clusters[i].count >= min_hits && clusters[i].mean <= 4000u) {
            top[found++] = clusters[i];
        }
    }
    if(found == 0u) {
        top[0] = clusters[0];
        found = 1u;
    }

    if(found == 1u) {
        *out_short = top[0].mean;
        *out_short_cnt = top[0].count;
        return false;
    }

    if(top[0].mean <= top[1].mean) {
        *out_short = top[0].mean;
        *out_short_cnt = top[0].count;
        *out_long = top[1].mean;
        *out_long_cnt = top[1].count;
    } else {
        *out_short = top[1].mean;
        *out_short_cnt = top[1].count;
        *out_long = top[0].mean;
        *out_long_cnt = top[0].count;
    }
    return true;
}

static void isolate_frames(const SigCapture* cap, int8_t frame_select, SigAnalysis* an) {
    uint32_t gap_thresh = an->est_te_us * 7u;
    if(gap_thresh < 3500u) gap_thresh = 3500u;
    if(gap_thresh > 20000u) gap_thresh = 20000u;

    uint16_t nf = 0;
    uint16_t cur_start = 0;
    bool in_frame = false;

    for(uint16_t i = 0; i < cap->pulse_count; i++) {
        int32_t p = cap->pulses[i];
        uint32_t d = abs_i32(p);
        bool is_gap = (p < 0 && d >= gap_thresh);

        if(!in_frame) {
            if(!is_gap && p > 0) {
                cur_start = i;
                in_frame = true;
            }
        } else if(is_gap) {
            if((uint16_t)(i - cur_start) >= 6u && nf < SIG_MAX_FRAMES) {
                an->frame_starts[nf] = cur_start;
                an->frame_ends[nf] = i;
                nf++;
            }
            in_frame = false;
        }
    }
    if(in_frame && (uint16_t)(cap->pulse_count - cur_start) >= 6u && nf < SIG_MAX_FRAMES) {
        an->frame_starts[nf] = cur_start;
        an->frame_ends[nf] = cap->pulse_count;
        nf++;
    }

    if(nf == 0u) {
        an->frame_starts[0] = 0u;
        an->frame_ends[0] = cap->pulse_count;
        an->frame_start = 0u;
        an->frame_end = cap->pulse_count;
        an->frame_count = (cap->pulse_count > 0u) ? 1u : 0u;
        an->selected_frame = 0u;
        an->repeat_matches = 0u;
        return;
    }

    uint16_t best_idx = 0u;
    uint16_t best_len = (uint16_t)(an->frame_ends[0] - an->frame_starts[0]);
    for(uint16_t f = 1u; f < nf; f++) {
        uint16_t flen = (uint16_t)(an->frame_ends[f] - an->frame_starts[f]);
        if(flen > best_len + 4u) {
            best_len = flen;
            best_idx = f;
        }
    }

    uint16_t chosen = best_idx;
    if(frame_select >= 0 && (uint16_t)frame_select < nf) {
        chosen = (uint16_t)frame_select;
    }

    an->selected_frame = chosen;
    an->frame_start = an->frame_starts[chosen];
    an->frame_end = an->frame_ends[chosen];
    an->frame_count = nf;

    uint16_t chosen_len = (uint16_t)(an->frame_end - an->frame_start);
    uint16_t reps = 0u;
    for(uint16_t f = 0u; f < nf; f++) {
        if(f == chosen) continue;
        uint16_t flen = (uint16_t)(an->frame_ends[f] - an->frame_starts[f]);
        int32_t delta = (int32_t)flen - (int32_t)chosen_len;
        if(delta >= -2 && delta <= 2) {
            reps++;
        }
    }
    an->repeat_matches = reps;
}

static uint16_t skip_sync_preamble(const SigCapture* cap, const SigAnalysis* an) {
    uint16_t pos = an->frame_start;
    uint32_t sync_min = (an->est_te_us > 0u) ? (an->est_te_us * 3u + an->est_te_us / 2u) : 2500u;
    if(sync_min < 1800u) sync_min = 1800u;

    if(pos + 2u < an->frame_end) {
        uint32_t d0 = abs_i32(cap->pulses[pos]);
        uint32_t d1 = abs_i32(cap->pulses[pos + 1u]);
        if(d0 >= sync_min || d1 >= sync_min) {
            pos += 2u;
        }
    }

    uint32_t te = an->est_te_us ? an->est_te_us : 400u;
    for(uint16_t i = pos; i + 4u < an->frame_end && i < pos + 16u; i++) {
        uint32_t d0 = abs_i32(cap->pulses[i]);
        uint32_t d1 = abs_i32(cap->pulses[i + 1u]);
        if(d0 >= (te * 25u) / 10u && d1 >= (te * 25u) / 10u) {
            pos = (uint16_t)(i + 2u);
            break;
        }
    }

    return pos;
}

static uint16_t decode_pwm(
    const SigCapture* cap,
    const SigAnalysis* an,
    uint16_t start,
    uint8_t* out_bits) {
    uint32_t thresh = (an->high_long_us > 0u) ?
                          ((an->high_short_us + an->high_long_us) / 2u) :
                          (an->est_te_us * 2u);
    bool complementary = (an->high_long_us > 0u && an->low_long_us > 0u);

    uint16_t nb = 0;
    for(uint16_t i = start; i + 1u < an->frame_end && nb < SIG_MAX_BITS; i++) {
        if(cap->pulses[i] <= 0) continue;
        uint32_t hi = (uint32_t)cap->pulses[i];
        int32_t next_p = cap->pulses[i + 1u];
        uint32_t lo = (next_p < 0) ? (uint32_t)(-next_p) : 0u;

        if(lo > an->est_te_us * 8u && nb >= 8u) {
            break;
        }

        uint8_t bit = 0;
        if(complementary && lo > 0u) {
            bit = (hi > lo) ? 1u : 0u;
        } else {
            bit = (hi >= thresh) ? 1u : 0u;
        }
        out_bits[nb++] = bit;
        if(next_p < 0) i++;
    }
    return nb;
}

static uint16_t decode_ppm(
    const SigCapture* cap,
    const SigAnalysis* an,
    uint16_t start,
    uint8_t* out_bits) {
    uint32_t thresh = (an->low_long_us > 0u) ?
                          ((an->low_short_us + an->low_long_us) / 2u) :
                          (an->est_te_us * 2u);

    uint16_t nb = 0;
    for(uint16_t i = start; i + 1u < an->frame_end && nb < SIG_MAX_BITS; i++) {
        if(cap->pulses[i] <= 0) continue;
        int32_t next_p = cap->pulses[i + 1u];
        if(next_p >= 0) continue;
        uint32_t lo = (uint32_t)(-next_p);
        if(lo > an->est_te_us * 8u && nb >= 8u) {
            break;
        }
        out_bits[nb++] = (lo >= thresh) ? 1u : 0u;
        i++;
    }
    return nb;
}

static uint16_t decode_manchester(
    const SigCapture* cap,
    const SigAnalysis* an,
    uint16_t start,
    uint8_t* out_bits) {
    uint32_t te = an->est_te_us ? an->est_te_us : 350u;
    uint32_t split = (te * 3u) / 2u;

    uint8_t halves[SIG_MAX_BITS * 2u + 4u];
    uint16_t nh = 0;
    const uint16_t max_h = (uint16_t)(SIG_MAX_BITS * 2u);

    for(uint16_t i = start; i < an->frame_end && nh < max_h; i++) {
        int32_t p = cap->pulses[i];
        uint32_t d = abs_i32(p);
        if(d > te * 4u) break;
        uint8_t lvl = (p > 0) ? 1u : 0u;
        uint8_t reps = (d >= split) ? 2u : 1u;
        for(uint8_t r = 0; r < reps && nh < max_h; r++) {
            halves[nh++] = lvl;
        }
    }

    if(nh < 4u) return 0u;

    uint16_t viol[2] = {0, 0};
    for(uint8_t off = 0; off < 2u; off++) {
        for(uint16_t i = off; i + 1u < nh; i += 2u) {
            if(halves[i] == halves[i + 1u]) {
                viol[off]++;
            }
        }
    }
    uint8_t best_off = (viol[1] < viol[0]) ? 1u : 0u;

    uint16_t nb = 0;
    for(uint16_t i = best_off; i + 1u < nh && nb < SIG_MAX_BITS; i += 2u) {
        if(halves[i] == 1u && halves[i + 1u] == 0u) {
            out_bits[nb++] = 0u;
        } else if(halves[i] == 0u && halves[i + 1u] == 1u) {
            out_bits[nb++] = 1u;
        }
    }
    return nb;
}

static uint16_t decode_ook(
    const SigCapture* cap,
    const SigAnalysis* an,
    uint16_t start,
    uint8_t* out_bits) {
    uint32_t te = an->est_te_us ? an->est_te_us : 400u;
    uint16_t nb = 0;
    for(uint16_t i = start; i < an->frame_end && nb < SIG_MAX_BITS; i++) {
        int32_t p = cap->pulses[i];
        uint32_t d = abs_i32(p);
        if(d > te * 12u && nb >= 8u) break;
        uint32_t cnt = (d + te / 2u) / te;
        if(cnt == 0u) cnt = 1u;
        if(cnt > 12u) cnt = 12u;
        uint8_t bit = (p > 0) ? 1u : 0u;
        for(uint32_t k = 0; k < cnt && nb < SIG_MAX_BITS; k++) {
            out_bits[nb++] = bit;
        }
    }
    return nb;
}

static uint8_t calc_crc8(const uint8_t* data, uint8_t len, uint8_t poly, uint8_t init) {
    uint8_t crc = init;
    for(uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for(uint8_t b = 0; b < 8u; b++) {
            if(crc & 0x80u) {
                crc = (uint8_t)((crc << 1u) ^ poly);
            } else {
                crc = (uint8_t)(crc << 1u);
            }
        }
    }
    return crc;
}

static void compute_entropy(SigAnalysis* an) {
    if(an->bit_count < 4u) {
        an->entropy_score = 0u;
        strncpy(an->entropy_label, "N/A", sizeof(an->entropy_label) - 1u);
        return;
    }

    uint16_t ones = 0u;
    uint16_t trans = 0u;
    for(uint16_t i = 0; i < an->bit_count; i++) {
        if(an->bits[i]) ones++;
        if(i > 0u && an->bits[i] != an->bits[i - 1u]) trans++;
    }

    uint32_t ones_pct = ((uint32_t)ones * 100u) / an->bit_count;
    uint32_t bal_err = (ones_pct > 50u) ? (ones_pct - 50u) : (50u - ones_pct);
    uint32_t bal_score = (bal_err >= 50u) ? 0u : (100u - bal_err * 2u);

    uint32_t trans_pct = ((uint32_t)trans * 100u) / (an->bit_count - 1u);
    uint32_t tr_err = (trans_pct > 50u) ? (trans_pct - 50u) : (50u - trans_pct);
    uint32_t tr_score = (tr_err >= 50u) ? 0u : (100u - tr_err * 2u);

    uint32_t score = (bal_score * 55u + tr_score * 45u) / 100u;
    if(score > 100u) score = 100u;
    an->entropy_score = (uint8_t)score;

    if(score >= 76u) {
        strncpy(an->entropy_label, "HIGH", sizeof(an->entropy_label) - 1u);
    } else if(score >= 45u) {
        strncpy(an->entropy_label, "MED", sizeof(an->entropy_label) - 1u);
    } else {
        strncpy(an->entropy_label, "LOW", sizeof(an->entropy_label) - 1u);
    }
}

static void pack_bits_and_fingerprint(const SigCapture* cap, SigAnalysis* an) {
    an->byte_count = 0;
    memset(an->bytes, 0, sizeof(an->bytes));
    an->hex_str[0] = '\0';

    if(an->bit_count == 0u) {
        strncpy(an->hex_str, "(no bits)", sizeof(an->hex_str) - 1);
        strncpy(an->fingerprint, "Unclassified / Raw", sizeof(an->fingerprint) - 1);
        an->checksum_note[0] = '\0';
        an->entropy_score = 0u;
        strncpy(an->entropy_label, "N/A", sizeof(an->entropy_label) - 1u);
        return;
    }

    compute_entropy(an);

    uint16_t nbytes = (uint16_t)((an->bit_count + 7u) / 8u);
    if(nbytes > sizeof(an->bytes)) nbytes = sizeof(an->bytes);
    an->byte_count = (uint8_t)nbytes;

    for(uint16_t i = 0; i < an->bit_count; i++) {
        uint16_t b_idx = i / 8u;
        uint8_t pos = (uint8_t)(i % 8u);
        if(b_idx < sizeof(an->bytes) && an->bits[i]) {
            if(an->lsb_first) {
                an->bytes[b_idx] |= (uint8_t)(1u << pos);
            } else {
                an->bytes[b_idx] |= (uint8_t)(1u << (7u - pos));
            }
        }
    }

    size_t hpos = 0;
    for(uint8_t i = 0; i < an->byte_count && hpos + 4u < sizeof(an->hex_str); i++) {
        int w = snprintf(
            an->hex_str + hpos,
            sizeof(an->hex_str) - hpos,
            (i > 0u) ? " %02X" : "%02X",
            an->bytes[i]);
        if(w > 0) hpos += (size_t)w;
    }

    /* Multi-checksum hunter */
    an->checksum_note[0] = '\0';
    if(an->byte_count == 4u) {
        bool inv_addr = ((uint8_t)(an->bytes[0] ^ an->bytes[1]) == 0xFFu);
        bool inv_cmd = ((uint8_t)(an->bytes[2] ^ an->bytes[3]) == 0xFFu);
        if(inv_addr && inv_cmd) {
            strncpy(an->checksum_note, "NEC Inv-Byte OK!", sizeof(an->checksum_note) - 1);
        } else if(inv_cmd) {
            strncpy(an->checksum_note, "NECext Cmd-Inv OK", sizeof(an->checksum_note) - 1);
        }
    }
    if(an->checksum_note[0] == '\0' && an->byte_count >= 3u) {
        uint8_t payload_len = (uint8_t)(an->byte_count - 1u);
        uint8_t last = an->bytes[payload_len];
        uint8_t x = 0;
        uint8_t sum = 0;
        uint8_t nib_x = 0;
        for(uint8_t i = 0; i < payload_len; i++) {
            x ^= an->bytes[i];
            sum = (uint8_t)(sum + an->bytes[i]);
            nib_x ^= (uint8_t)(an->bytes[i] >> 4u);
            nib_x ^= (uint8_t)(an->bytes[i] & 0x0Fu);
        }
        nib_x ^= (uint8_t)(last >> 4u);
        uint8_t last_nib = (uint8_t)(last & 0x0Fu);

        uint8_t crc07 = calc_crc8(an->bytes, payload_len, 0x07u, 0x00u);
        uint8_t crc31 = calc_crc8(an->bytes, payload_len, 0x31u, 0x00u);

        if(crc07 == last) {
            strncpy(an->checksum_note, "CRC8(0x07) MATCH!", sizeof(an->checksum_note) - 1);
        } else if(crc31 == last) {
            strncpy(an->checksum_note, "CRC8(0x31) MATCH!", sizeof(an->checksum_note) - 1);
        } else if(x == last) {
            strncpy(an->checksum_note, "XOR-8 Checksum OK!", sizeof(an->checksum_note) - 1);
        } else if(sum == last) {
            strncpy(an->checksum_note, "SUM-8 Checksum OK!", sizeof(an->checksum_note) - 1);
        } else if(nib_x == last_nib) {
            strncpy(an->checksum_note, "Nibble-XOR4 MATCH!", sizeof(an->checksum_note) - 1);
        } else {
            snprintf(
                an->checksum_note,
                sizeof(an->checksum_note),
                "ENT:%u%%(%s) XOR:%02X",
                (unsigned)an->entropy_score,
                an->entropy_label,
                (unsigned)(x ^ last));
        }
    } else if(an->checksum_note[0] == '\0') {
        snprintf(
            an->checksum_note,
            sizeof(an->checksum_note),
            "ENT:%u%% (%s)",
            (unsigned)an->entropy_score,
            an->entropy_label);
    }

    /* Protocol fingerprint guess */
    bool is_ir = (cap->frequency_hz > 0u && cap->frequency_hz < 100000u);
    if(is_ir && an->bit_count == 32u && an->active_decoder == SigDecPpm) {
        if(an->sync_us >= 7000u && an->sync_us <= 10500u) {
            strncpy(an->fingerprint, "NEC / NECext IR (32b)", sizeof(an->fingerprint) - 1);
        } else if(an->sync_us >= 3800u && an->sync_us <= 5500u) {
            strncpy(an->fingerprint, "Samsung32 IR (32b)", sizeof(an->fingerprint) - 1);
        } else {
            strncpy(an->fingerprint, "32-bit PPM Infrared", sizeof(an->fingerprint) - 1);
        }
    } else if(!is_ir && an->bit_count == 24u && an->active_decoder == SigDecPwm) {
        strncpy(an->fingerprint, "Princeton/EV1527-like (24b)", sizeof(an->fingerprint) - 1);
    } else if(!is_ir && an->bit_count == 12u && an->active_decoder == SigDecPwm) {
        strncpy(an->fingerprint, "CAME / Fixed-12b OOK", sizeof(an->fingerprint) - 1);
    } else if(an->bit_count >= 60u && an->bit_count <= 68u) {
        strncpy(an->fingerprint, "KeeLoq / Rolling-66b?", sizeof(an->fingerprint) - 1);
    } else if(an->active_decoder == SigDecManchester) {
        snprintf(
            an->fingerprint,
            sizeof(an->fingerprint),
            "Manchester %ub @ %luus",
            (unsigned)an->bit_count,
            (unsigned long)an->est_te_us);
    } else {
        snprintf(
            an->fingerprint,
            sizeof(an->fingerprint),
            "%s %ub (Frm %u/%u)",
            sig_decoder_name(an->active_decoder),
            (unsigned)an->bit_count,
            (unsigned)(an->selected_frame + 1u),
            (unsigned)an->frame_count);
    }
}

void sig_analyze_capture(
    const SigCapture* cap,
    SigDecoderMode decoder_mode,
    bool invert,
    bool lsb_first,
    int8_t frame_select,
    SigAnalysis* out) {
    memset(out, 0, sizeof(*out));
    out->requested_decoder = decoder_mode;
    out->inverted = invert;
    out->lsb_first = lsb_first;

    if(!cap || !cap->loaded || cap->pulse_count < 4u) {
        return;
    }

    uint32_t max_sync = 0;
    for(uint16_t i = 0; i < cap->pulse_count; i++) {
        int32_t p = cap->pulses[i];
        uint32_t d = abs_i32(p);
        uint8_t b = hist_bin_for(d);
        out->hist_all[b]++;
        if(out->hist_all[b] > out->hist_max_all) out->hist_max_all = out->hist_all[b];
        if(p > 0) {
            out->hist_high[b]++;
            if(out->hist_high[b] > out->hist_max_high) out->hist_max_high = out->hist_high[b];
            if(d > max_sync && d <= 15000u) max_sync = d;
        } else {
            out->hist_low[b]++;
            if(out->hist_low[b] > out->hist_max_low) out->hist_max_low = out->hist_low[b];
        }
    }

    PulseCluster hc[MAX_CLUSTERS];
    PulseCluster lc[MAX_CLUSTERS];
    PulseCluster ac[MAX_CLUSTERS];

    uint8_t nhc = build_clusters(cap, +1, hc);
    uint8_t nlc = build_clusters(cap, -1, lc);
    uint8_t nac = build_clusters(cap, 0, ac);

    uint16_t hs_cnt = 0, hl_cnt = 0, ls_cnt = 0, ll_cnt = 0;
    bool hi_two = pick_two_data_clusters(
        hc, nhc, &out->high_short_us, &hs_cnt, &out->high_long_us, &hl_cnt);
    bool lo_two = pick_two_data_clusters(
        lc, nlc, &out->low_short_us, &ls_cnt, &out->low_long_us, &ll_cnt);
    pick_two_data_clusters(
        ac, nac, &out->short_us, &out->short_count, &out->long_us, &out->long_count);

    if(out->short_us == 0u) out->short_us = 400u;
    out->est_te_us = out->short_us;

    if(out->long_us > out->short_us && out->short_us > 0u) {
        out->long_short_ratio_x10 = (uint16_t)((out->long_us * 10u) / out->short_us);
    } else {
        out->long_short_ratio_x10 = 10u;
    }

    if(max_sync >= (out->est_te_us * 5u) / 2u) {
        out->sync_us = max_sync;
    }

    uint16_t hi_ratio = (hi_two && out->high_short_us > 0u) ?
                            (uint16_t)((out->high_long_us * 10u) / out->high_short_us) :
                            10u;
    uint16_t lo_ratio = (lo_two && out->low_short_us > 0u) ?
                            (uint16_t)((out->low_long_us * 10u) / out->low_short_us) :
                            10u;

    if(hi_two && lo_two && hi_ratio >= 16u && hi_ratio <= 24u && lo_ratio >= 16u &&
       lo_ratio <= 24u) {
        out->detected_encoding = SigEncManchester;
    } else if(hi_two && hi_ratio >= 18u) {
        out->detected_encoding = SigEncPwm;
    } else if(!hi_two && lo_two && lo_ratio >= 18u) {
        out->detected_encoding = SigEncPpm;
    } else if(out->short_count >= 4u) {
        out->detected_encoding = SigEncOok;
    } else {
        out->detected_encoding = SigEncUnknown;
    }

    isolate_frames(cap, frame_select, out);

    SigDecoderMode dec = decoder_mode;
    if(dec == SigDecAuto) {
        switch(out->detected_encoding) {
        case SigEncPwm:
            dec = SigDecPwm;
            break;
        case SigEncPpm:
            dec = SigDecPpm;
            break;
        case SigEncManchester:
            dec = SigDecManchester;
            break;
        default:
            dec = SigDecOok;
            break;
        }
    }
    out->active_decoder = dec;

    uint16_t data_start = skip_sync_preamble(cap, out);
    switch(dec) {
    case SigDecPwm:
        out->bit_count = decode_pwm(cap, out, data_start, out->bits);
        break;
    case SigDecPpm:
        out->bit_count = decode_ppm(cap, out, data_start, out->bits);
        break;
    case SigDecManchester:
        out->bit_count = decode_manchester(cap, out, data_start, out->bits);
        break;
    default:
        out->bit_count = decode_ook(cap, out, data_start, out->bits);
        break;
    }

    if(invert) {
        for(uint16_t i = 0; i < out->bit_count; i++) {
            out->bits[i] ^= 1u;
        }
    }

    pack_bits_and_fingerprint(cap, out);
    out->valid = true;
}

void sig_compute_diff(
    const SigCapture* cap_a,
    const SigAnalysis* an_a,
    const SigCapture* cap_b,
    const SigAnalysis* an_b,
    SigDiff* out) {
    memset(out, 0, sizeof(*out));
    if(!cap_a || !cap_a->loaded || !an_a || !an_a->valid) return;
    if(!cap_b || !cap_b->loaded || !an_b || !an_b->valid) return;

    uint16_t n = (an_a->bit_count < an_b->bit_count) ? an_a->bit_count : an_b->bit_count;
    if(n > SIG_MAX_BITS) n = SIG_MAX_BITS;

    out->compared_bits = n;
    out->same_bit_len = (an_a->bit_count == an_b->bit_count);
    out->same_freq = (cap_a->frequency_hz == cap_b->frequency_hz);
    out->te_delta_us = (int32_t)an_b->est_te_us - (int32_t)an_a->est_te_us;

    uint16_t diffs = 0;
    size_t spos = 0;
    out->changed_summary[0] = '\0';

    for(uint16_t i = 0; i < n; i++) {
        if(an_a->bits[i] != an_b->bits[i]) {
            out->diff_mask[i] = 1u;
            diffs++;
            if(diffs <= 6u && spos + 6u < sizeof(out->changed_summary)) {
                int w = snprintf(
                    out->changed_summary + spos,
                    sizeof(out->changed_summary) - spos,
                    (diffs > 1u) ? ",b%u" : "b%u",
                    (unsigned)i);
                if(w > 0) spos += (size_t)w;
            }
        }
    }

    out->diff_bits = diffs;
    if(n > 0u) {
        out->similarity_pct = (uint8_t)(((uint32_t)(n - diffs) * 100u) / n);
    } else {
        out->similarity_pct = 0u;
    }

    if(diffs == 0u) {
        strncpy(out->changed_summary, "NONE (Exact Match)", sizeof(out->changed_summary) - 1);
    } else if(diffs > 6u) {
        snprintf(
            out->changed_summary,
            sizeof(out->changed_summary),
            "%u bits flipped",
            (unsigned)diffs);
    }

    uint8_t diff_pct = (uint8_t)(100u - out->similarity_pct);
    if(n == 0u) {
        strncpy(out->verdict, "NO BITS TO COMPARE", sizeof(out->verdict) - 1);
    } else if(diffs == 0u && out->same_bit_len) {
        strncpy(out->verdict, "STATIC CODE (Replayable)", sizeof(out->verdict) - 1);
    } else if(diff_pct <= 18u) {
        strncpy(out->verdict, "FIXED ID + CMD/CTR", sizeof(out->verdict) - 1);
    } else if(diff_pct <= 36u) {
        strncpy(out->verdict, "MUTATING / CHECKSUM", sizeof(out->verdict) - 1);
    } else {
        strncpy(out->verdict, "ROLLING / HIGH ENTROPY!", sizeof(out->verdict) - 1);
    }

    out->valid = true;
}
