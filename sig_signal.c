#include "sig_signal.h"
#include "sig_analyze.h"

#include <datetime/datetime.h>
#include <furi_hal_rtc.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void sig_capture_clear(SigCapture* cap) {
    memset(cap, 0, sizeof(*cap));
}

const char* sig_source_name(SigSourceKind kind) {
    switch(kind) {
    case SigSourceSubRaw:
        return "SUB-RAW";
    case SigSourceSubParsed:
        return "SUB-KEY";
    case SigSourceIrRaw:
        return "IR-RAW";
    case SigSourceIrParsed:
        return "IR-KEY";
    case SigSourceLiveIr:
        return "LIVE-IR";
    case SigSourceDemo:
        return "DEMO";
    default:
        return "EMPTY";
    }
}

static void extract_basename(const char* path, char* out, size_t out_size) {
    const char* slash = strrchr(path, '/');
    const char* base = slash ? (slash + 1) : path;
    strncpy(out, base, out_size - 1);
    out[out_size - 1] = '\0';
}

static bool has_suffix_ci(const char* s, const char* suffix) {
    size_t sl = strlen(s);
    size_t sufl = strlen(suffix);
    if(sl < sufl) return false;
    const char* p = s + (sl - sufl);
    for(size_t i = 0; i < sufl; i++) {
        char a = p[i];
        char b = suffix[i];
        if(a >= 'A' && a <= 'Z') a = (char)(a + ('a' - 'A'));
        if(b >= 'A' && b <= 'Z') b = (char)(b + ('a' - 'A'));
        if(a != b) return false;
    }
    return true;
}

static char* trim_ws(char* s) {
    while(*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') {
        s++;
    }
    size_t len = strlen(s);
    while(len > 0 &&
          (s[len - 1] == ' ' || s[len - 1] == '\t' || s[len - 1] == '\r' || s[len - 1] == '\n')) {
        s[len - 1] = '\0';
        len--;
    }
    return s;
}

static void recompute_duration(SigCapture* cap) {
    uint32_t total = 0;
    for(uint16_t i = 0; i < cap->pulse_count; i++) {
        int32_t v = cap->pulses[i];
        uint32_t mag = (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
        if(total <= 0xFFFFFFFFu - mag) {
            total += mag;
        }
    }
    cap->total_duration_us = total;
}

static uint8_t parse_hex_bytes(const char* str, uint8_t* out, uint8_t max_len) {
    uint8_t n = 0;
    const char* p = str;
    while(*p && n < max_len) {
        while(*p == ' ' || *p == '\t' || *p == ':' || *p == '-') {
            p++;
        }
        if(!*p) break;
        char* end = NULL;
        unsigned long val = strtoul(p, &end, 16);
        if(end == p) break;
        out[n++] = (uint8_t)(val & 0xFFu);
        p = end;
    }
    return n;
}

/* Line reader over Storage File using a small buffered chunk */
typedef struct {
    File* file;
    char buf[256];
    size_t pos;
    size_t len;
    bool eof;
} LineReader;

static void lr_init(LineReader* lr, File* file) {
    lr->file = file;
    lr->pos = 0;
    lr->len = 0;
    lr->eof = false;
}

static bool lr_next_line(LineReader* lr, char* out, size_t out_size) {
    size_t idx = 0;
    bool got_any = false;
    while(true) {
        if(lr->pos >= lr->len) {
            if(lr->eof) break;
            uint16_t r = storage_file_read(lr->file, lr->buf, sizeof(lr->buf));
            lr->pos = 0;
            lr->len = r;
            if(r == 0) {
                lr->eof = true;
                break;
            }
        }
        char c = lr->buf[lr->pos++];
        got_any = true;
        if(c == '\n') break;
        if(c != '\r' && idx + 1 < out_size) {
            out[idx++] = c;
        }
    }
    out[idx] = '\0';
    return got_any;
}

static void append_signed_pulses(SigCapture* cap, const char* vals) {
    const char* p = vals;
    while(*p && cap->pulse_count < SIG_MAX_PULSES) {
        while(*p == ' ' || *p == '\t') {
            p++;
        }
        if(!*p) break;
        char* end = NULL;
        long v = strtol(p, &end, 10);
        if(end == p) break;
        if(v != 0) {
            /* Clamp extreme silence to keep waveform zoom usable */
            if(v > 100000L) v = 100000L;
            if(v < -100000L) v = -100000L;
            cap->pulses[cap->pulse_count++] = (int32_t)v;
        }
        p = end;
    }
}

static void append_ir_raw_pulses(SigCapture* cap, const char* vals, bool* next_high) {
    const char* p = vals;
    while(*p && cap->pulse_count < SIG_MAX_PULSES) {
        while(*p == ' ' || *p == '\t') {
            p++;
        }
        if(!*p) break;
        char* end = NULL;
        long v = strtol(p, &end, 10);
        if(end == p) break;
        if(v > 0) {
            if(v > 100000L) v = 100000L;
            cap->pulses[cap->pulse_count++] = (*next_high) ? (int32_t)v : -(int32_t)v;
            *next_high = !(*next_high);
        }
        p = end;
    }
}

static void synthesize_pwm_from_key(
    SigCapture* cap,
    const uint8_t* key_bytes,
    uint8_t key_len,
    uint16_t bit_count,
    uint32_t te_us) {
    if(bit_count == 0 || key_len == 0) return;
    if(bit_count > 128u) bit_count = 128u;
    if(te_us < 100u || te_us > 2500u) te_us = 400u;

    uint16_t total_bits = (uint16_t)(key_len * 8u);
    uint16_t start_bit = (total_bits > bit_count) ? (uint16_t)(total_bits - bit_count) : 0u;

    /* Emit 2 frames so repeat detection works naturally */
    for(uint8_t frame = 0; frame < 2; frame++) {
        for(uint16_t b = 0; b < bit_count; b++) {
            if(cap->pulse_count + 2u >= SIG_MAX_PULSES) return;
            uint16_t idx = (uint16_t)(start_bit + b);
            uint8_t byte_val = key_bytes[idx / 8u];
            uint8_t bit = (uint8_t)((byte_val >> (7u - (idx % 8u))) & 1u);
            if(bit) {
                cap->pulses[cap->pulse_count++] = (int32_t)(te_us * 3u);
                cap->pulses[cap->pulse_count++] = -(int32_t)(te_us);
            } else {
                cap->pulses[cap->pulse_count++] = (int32_t)(te_us);
                cap->pulses[cap->pulse_count++] = -(int32_t)(te_us * 3u);
            }
        }
        if(cap->pulse_count + 2u < SIG_MAX_PULSES) {
            cap->pulses[cap->pulse_count++] = (int32_t)te_us;
            cap->pulses[cap->pulse_count++] = -(int32_t)(te_us * 28u);
        }
    }
}

static void synthesize_nec_ir(
    SigCapture* cap,
    uint8_t addr0,
    uint8_t addr1,
    uint8_t cmd0,
    uint8_t cmd1,
    bool extended,
    bool samsung) {
    uint8_t bytes[4];
    bytes[0] = addr0;
    bytes[1] = extended ? addr1 : (uint8_t)(~addr0);
    bytes[2] = cmd0;
    bytes[3] = (cmd1 != 0u && extended) ? cmd1 : (uint8_t)(~cmd0);

    if(cap->pulse_count + 70u >= SIG_MAX_PULSES) return;
    /* Leader */
    cap->pulses[cap->pulse_count++] = samsung ? 4500 : 9000;
    cap->pulses[cap->pulse_count++] = -4500;
    for(uint8_t i = 0; i < 4; i++) {
        for(uint8_t bit = 0; bit < 8; bit++) {
            uint8_t v = (uint8_t)((bytes[i] >> bit) & 1u);
            cap->pulses[cap->pulse_count++] = 560;
            cap->pulses[cap->pulse_count++] = v ? -1690 : -560;
        }
    }
    cap->pulses[cap->pulse_count++] = 560;
    cap->pulses[cap->pulse_count++] = -40000;
}

static bool load_sub_file(Storage* storage, const char* path, SigCapture* cap) {
    File* f = storage_file_alloc(storage);
    if(!storage_file_open(f, path, FSAM_READ, FSOM_OPEN_EXISTING)) {
        storage_file_free(f);
        return false;
    }

    sig_capture_clear(cap);
    strncpy(cap->path, path, sizeof(cap->path) - 1);
    extract_basename(path, cap->label, sizeof(cap->label));
    cap->signal_index = 0;
    cap->signal_total = 1;

    LineReader lr;
    lr_init(&lr, f);
    char line[384];
    bool has_raw = false;

    while(lr_next_line(&lr, line, sizeof(line))) {
        char* s = trim_ws(line);
        if(s[0] == '\0' || s[0] == '#') continue;

        if(strncmp(s, "Frequency:", 10) == 0) {
            cap->frequency_hz = (uint32_t)strtoul(trim_ws(s + 10), NULL, 10);
        } else if(strncmp(s, "Preset:", 7) == 0) {
            strncpy(cap->preset, trim_ws(s + 7), sizeof(cap->preset) - 1);
        } else if(strncmp(s, "Protocol:", 9) == 0) {
            strncpy(cap->protocol_hint, trim_ws(s + 9), sizeof(cap->protocol_hint) - 1);
        } else if(strncmp(s, "Bit:", 4) == 0) {
            cap->parsed_bit_count = (uint16_t)strtoul(trim_ws(s + 4), NULL, 10);
        } else if(strncmp(s, "TE:", 3) == 0) {
            cap->parsed_te_us = (uint32_t)strtoul(trim_ws(s + 3), NULL, 10);
        } else if(strncmp(s, "Key:", 4) == 0) {
            cap->parsed_key_len =
                parse_hex_bytes(trim_ws(s + 4), cap->parsed_key, sizeof(cap->parsed_key));
        } else if(strncmp(s, "RAW_Data:", 9) == 0) {
            has_raw = true;
            append_signed_pulses(cap, s + 9);
        }
    }

    storage_file_close(f);
    storage_file_free(f);

    if(has_raw && cap->pulse_count >= 4u) {
        cap->source = SigSourceSubRaw;
        cap->loaded = true;
        recompute_duration(cap);
        return true;
    }

    if(cap->parsed_key_len > 0u) {
        uint16_t bits = cap->parsed_bit_count;
        if(bits == 0u) bits = (uint16_t)(cap->parsed_key_len * 8u);
        synthesize_pwm_from_key(
            cap, cap->parsed_key, cap->parsed_key_len, bits, cap->parsed_te_us);
        cap->source = SigSourceSubParsed;
        cap->loaded = true;
        recompute_duration(cap);
        return true;
    }

    return false;
}

static bool load_ir_file(
    Storage* storage,
    const char* path,
    uint16_t target_sig_idx,
    SigCapture* cap) {
    File* f = storage_file_alloc(storage);
    if(!storage_file_open(f, path, FSAM_READ, FSOM_OPEN_EXISTING)) {
        storage_file_free(f);
        return false;
    }

    sig_capture_clear(cap);
    strncpy(cap->path, path, sizeof(cap->path) - 1);
    cap->frequency_hz = 38000u;

    LineReader lr;
    lr_init(&lr, f);
    char line[384];

    /* First pass: count signals */
    uint16_t total_sigs = 0;
    while(lr_next_line(&lr, line, sizeof(line))) {
        char* s = trim_ws(line);
        if(strncmp(s, "name:", 5) == 0) {
            total_sigs++;
        }
    }
    if(total_sigs == 0u) {
        storage_file_close(f);
        storage_file_free(f);
        return false;
    }
    if(target_sig_idx >= total_sigs) {
        target_sig_idx = 0u;
    }
    cap->signal_total = total_sigs;
    cap->signal_index = target_sig_idx;

    /* Rewind for second pass */
    storage_file_seek(f, 0, true);
    lr_init(&lr, f);

    int32_t cur_sig = -1;
    bool in_target = false;
    bool is_raw = false;
    bool is_parsed = false;
    bool next_high = true;
    char sig_name[24] = {0};
    uint8_t ir_addr[4] = {0};
    uint8_t ir_cmd[4] = {0};
    uint8_t ir_addr_len = 0;
    uint8_t ir_cmd_len = 0;

    while(lr_next_line(&lr, line, sizeof(line))) {
        char* s = trim_ws(line);
        if(s[0] == '\0' || s[0] == '#') continue;

        if(strncmp(s, "name:", 5) == 0) {
            cur_sig++;
            if(in_target) break;
            if(cur_sig == (int32_t)target_sig_idx) {
                in_target = true;
                strncpy(sig_name, trim_ws(s + 5), sizeof(sig_name) - 1);
            }
            continue;
        }
        if(!in_target) continue;

        if(strncmp(s, "type:", 5) == 0) {
            char* t = trim_ws(s + 5);
            if(strcmp(t, "raw") == 0) is_raw = true;
            if(strcmp(t, "parsed") == 0) is_parsed = true;
        } else if(strncmp(s, "frequency:", 10) == 0) {
            cap->frequency_hz = (uint32_t)strtoul(trim_ws(s + 10), NULL, 10);
        } else if(strncmp(s, "protocol:", 9) == 0) {
            strncpy(cap->protocol_hint, trim_ws(s + 9), sizeof(cap->protocol_hint) - 1);
        } else if(strncmp(s, "address:", 8) == 0) {
            ir_addr_len = parse_hex_bytes(trim_ws(s + 8), ir_addr, 4);
        } else if(strncmp(s, "command:", 8) == 0) {
            ir_cmd_len = parse_hex_bytes(trim_ws(s + 8), ir_cmd, 4);
        } else if(strncmp(s, "data:", 5) == 0) {
            append_ir_raw_pulses(cap, s + 5, &next_high);
        }
    }

    storage_file_close(f);
    storage_file_free(f);

    char base[24];
    extract_basename(path, base, sizeof(base));
    if(sig_name[0] != '\0') {
        snprintf(cap->label, sizeof(cap->label), "%.16s:%.16s", base, sig_name);
    } else {
        strncpy(cap->label, base, sizeof(cap->label) - 1);
    }

    if(is_raw && cap->pulse_count >= 4u) {
        cap->source = SigSourceIrRaw;
        if(cap->protocol_hint[0] == '\0') {
            strncpy(cap->protocol_hint, "IR RAW", sizeof(cap->protocol_hint) - 1);
        }
        cap->loaded = true;
        recompute_duration(cap);
        return true;
    }

    if(is_parsed && (ir_addr_len > 0u || ir_cmd_len > 0u)) {
        cap->parsed_key[0] = ir_addr[0];
        cap->parsed_key[1] = ir_addr[1];
        cap->parsed_key[2] = ir_cmd[0];
        cap->parsed_key[3] = ir_cmd[1];
        cap->parsed_key_len = 4u;
        cap->parsed_bit_count = 32u;

        bool is_samsung = (strncmp(cap->protocol_hint, "Samsung", 7) == 0);
        bool is_ext = (strcmp(cap->protocol_hint, "NECext") == 0) || is_samsung;
        synthesize_nec_ir(
            cap, ir_addr[0], ir_addr[1], ir_cmd[0], ir_cmd[1], is_ext, is_samsung);

        cap->source = SigSourceIrParsed;
        cap->loaded = true;
        recompute_duration(cap);
        return true;
    }

    return false;
}

bool sig_load_file(
    Storage* storage,
    const char* path,
    uint16_t target_sig_idx,
    SigCapture* cap) {
    if(has_suffix_ci(path, ".sub")) {
        return load_sub_file(storage, path, cap);
    } else if(has_suffix_ci(path, ".ir")) {
        return load_ir_file(storage, path, target_sig_idx, cap);
    }
    return false;
}

static void emit_manchester_frame(
    SigCapture* cap,
    uint32_t word,
    uint8_t bits,
    uint32_t te_us) {
    /* Sync preamble: 4 alternating half-bits + 2*TE gap */
    for(uint8_t i = 0; i < 4; i++) {
        if(cap->pulse_count + 2u >= SIG_MAX_PULSES) return;
        cap->pulses[cap->pulse_count++] = (int32_t)te_us;
        cap->pulses[cap->pulse_count++] = -(int32_t)te_us;
    }
    if(cap->pulse_count + 2u >= SIG_MAX_PULSES) return;
    cap->pulses[cap->pulse_count++] = (int32_t)(te_us * 3u);
    cap->pulses[cap->pulse_count++] = -(int32_t)(te_us * 3u);

    /* IEEE Manchester: 0 -> HIGH-LOW, 1 -> LOW-HIGH; merge adjacent same-polarity halves */
    int8_t cur_level = 0;
    int32_t cur_dur = 0;
    for(uint8_t i = 0; i < bits; i++) {
        uint8_t b = (uint8_t)((word >> (bits - 1u - i)) & 1u);
        int8_t halves[2] = {b ? -1 : 1, b ? 1 : -1};
        for(uint8_t h = 0; h < 2; h++) {
            if(cur_level == 0) {
                cur_level = halves[h];
                cur_dur = (int32_t)te_us;
            } else if(cur_level == halves[h]) {
                cur_dur += (int32_t)te_us;
            } else {
                if(cap->pulse_count < SIG_MAX_PULSES) {
                    cap->pulses[cap->pulse_count++] = (cur_level > 0) ? cur_dur : -cur_dur;
                }
                cur_level = halves[h];
                cur_dur = (int32_t)te_us;
            }
        }
    }
    if(cur_level != 0 && cap->pulse_count < SIG_MAX_PULSES) {
        cap->pulses[cap->pulse_count++] = (cur_level > 0) ? cur_dur : -cur_dur;
    }
    if(cap->pulse_count < SIG_MAX_PULSES) {
        cap->pulses[cap->pulse_count++] = -(int32_t)(te_us * 16u);
    }
}

void sig_load_demo(SigCapture* cap, uint8_t pair_id, bool slot_b) {
    sig_capture_clear(cap);
    cap->source = SigSourceDemo;
    cap->signal_total = 1;
    cap->signal_index = 0;

    if(pair_id == 0) {
        /* Demo 0: 24-bit PWM OOK Static ID + Button/Checksum diff */
        cap->frequency_hz = 433920000u;
        strncpy(cap->protocol_hint, "Demo PWM-24", sizeof(cap->protocol_hint) - 1);
        strncpy(cap->preset, "Ook650Async", sizeof(cap->preset) - 1);
        if(!slot_b) {
            strncpy(cap->label, "demo_btn1.sub", sizeof(cap->label) - 1);
            strncpy(cap->path, "<demo:pwm_btn1>", sizeof(cap->path) - 1);
            uint8_t key[3] = {0xA4u, 0x5Bu, 0x12u};
            synthesize_pwm_from_key(cap, key, 3, 24, 420u);
        } else {
            strncpy(cap->label, "demo_btn2.sub", sizeof(cap->label) - 1);
            strncpy(cap->path, "<demo:pwm_btn2>", sizeof(cap->path) - 1);
            uint8_t key[3] = {0xA4u, 0x5Bu, 0x27u};
            synthesize_pwm_from_key(cap, key, 3, 24, 422u);
        }
    } else if(pair_id == 1) {
        /* Demo 1: 32-bit Manchester Rolling/Avalanche diff */
        cap->frequency_hz = 433920000u;
        strncpy(cap->protocol_hint, "Demo Manch-32", sizeof(cap->protocol_hint) - 1);
        strncpy(cap->preset, "Ook650Async", sizeof(cap->preset) - 1);
        if(!slot_b) {
            strncpy(cap->label, "demo_rollA.sub", sizeof(cap->label) - 1);
            strncpy(cap->path, "<demo:roll_A>", sizeof(cap->path) - 1);
            emit_manchester_frame(cap, 0x3C91E40Au, 32, 360u);
            emit_manchester_frame(cap, 0x3C91E40Au, 32, 360u);
        } else {
            strncpy(cap->label, "demo_rollB.sub", sizeof(cap->label) - 1);
            strncpy(cap->path, "<demo:roll_B>", sizeof(cap->path) - 1);
            emit_manchester_frame(cap, 0xC82E7BF5u, 32, 358u);
            emit_manchester_frame(cap, 0xC82E7BF5u, 32, 358u);
        }
    } else {
        /* Demo 2: 32-bit NEC IR Remote (Power vs VolUp) */
        cap->frequency_hz = 38000u;
        strncpy(cap->protocol_hint, "NEC IR-32", sizeof(cap->protocol_hint) - 1);
        if(!slot_b) {
            strncpy(cap->label, "demo_tv_pwr.ir", sizeof(cap->label) - 1);
            strncpy(cap->path, "<demo:nec_pwr>", sizeof(cap->path) - 1);
            synthesize_nec_ir(cap, 0x04u, 0x00u, 0x08u, 0x00u, false, false);
        } else {
            strncpy(cap->label, "demo_tv_vol.ir", sizeof(cap->label) - 1);
            strncpy(cap->path, "<demo:nec_vol>", sizeof(cap->path) - 1);
            synthesize_nec_ir(cap, 0x04u, 0x00u, 0x02u, 0x00u, false, false);
        }
    }

    cap->loaded = true;
    recompute_duration(cap);
}

void sig_load_live_ir(
    SigCapture* cap,
    const uint32_t* raw_us,
    uint16_t count,
    const char* label) {
    sig_capture_clear(cap);
    cap->source = SigSourceLiveIr;
    cap->frequency_hz = 38000u;
    cap->signal_total = 1;
    cap->signal_index = 0;
    strncpy(cap->protocol_hint, "Live IR RX", sizeof(cap->protocol_hint) - 1);
    strncpy(cap->label, label, sizeof(cap->label) - 1);
    strncpy(cap->path, "<live:ir_rx>", sizeof(cap->path) - 1);

    uint16_t n = (count > SIG_MAX_PULSES) ? SIG_MAX_PULSES : count;
    for(uint16_t i = 0; i < n; i++) {
        uint32_t d = raw_us[i];
        if(d == 0u) d = 1u;
        if(d > 100000u) d = 100000u;
        cap->pulses[i] = ((i & 1u) == 0u) ? (int32_t)d : -(int32_t)d;
    }
    cap->pulse_count = n;
    cap->loaded = (n >= 4u);
    recompute_duration(cap);
}

static void write_analysis_block(
    File* f,
    const char* slot_tag,
    const SigCapture* cap,
    const SigAnalysis* an) {
    char buf[256];
    int len = snprintf(
        buf,
        sizeof(buf),
        "=== SLOT %s ===\n"
        "Label: %.39s\n"
        "Path: %.120s\n"
        "Source: %s | Hint: %.31s\n",
        slot_tag,
        cap->label,
        cap->path,
        sig_source_name(cap->source),
        cap->protocol_hint[0] ? cap->protocol_hint : "N/A");
    if(len > 0) storage_file_write(f, buf, (uint16_t)len);

    len = snprintf(
        buf,
        sizeof(buf),
        "Freq: %lu Hz | Pulses: %u | Dur: %lu us\n"
        "Mod: %s | Est TE: %lu us | L/S: %u.%ux\n"
        "Clusters: S=%luus(x%u) L=%luus(x%u) Sync=%luus\n",
        (unsigned long)cap->frequency_hz,
        (unsigned)cap->pulse_count,
        (unsigned long)cap->total_duration_us,
        sig_encoding_name(an->detected_encoding),
        (unsigned long)an->est_te_us,
        (unsigned)(an->long_short_ratio_x10 / 10u),
        (unsigned)(an->long_short_ratio_x10 % 10u),
        (unsigned long)an->short_us,
        (unsigned)an->short_count,
        (unsigned long)an->long_us,
        (unsigned)an->long_count,
        (unsigned long)an->sync_us);
    if(len > 0) storage_file_write(f, buf, (uint16_t)len);

    len = snprintf(
        buf,
        sizeof(buf),
        "Frames: %u (Rep: %u) | Bits: %u (%s%s%s)\n"
        "Fingerprint: %.47s\n"
        "Hex: %.63s\n",
        (unsigned)an->frame_count,
        (unsigned)an->repeat_matches,
        (unsigned)an->bit_count,
        sig_decoder_name(an->active_decoder),
        an->inverted ? " INV" : "",
        an->lsb_first ? " LSB" : " MSB",
        an->fingerprint,
        an->hex_str);
    if(len > 0) storage_file_write(f, buf, (uint16_t)len);

    if(an->bit_count > 0u) {
        storage_file_write(f, "Bits: ", 6);
        char bitline[200];
        size_t pos = 0;
        for(uint16_t i = 0; i < an->bit_count && pos + 3 < sizeof(bitline); i++) {
            bitline[pos++] = an->bits[i] ? '1' : '0';
            if(((i + 1u) % 8u) == 0u && (i + 1u) < an->bit_count) {
                bitline[pos++] = ' ';
            }
        }
        bitline[pos++] = '\n';
        storage_file_write(f, bitline, (uint16_t)pos);
    }
    storage_file_write(f, "\n", 1);
}

bool sig_export_report(
    Storage* storage,
    const SigCapture* cap_a,
    const SigAnalysis* an_a,
    const SigCapture* cap_b,
    const SigAnalysis* an_b,
    const SigDiff* diff,
    char* out_name,
    uint32_t out_name_size) {
    if(!cap_a || !cap_a->loaded || !an_a) return false;

    storage_simply_mkdir(storage, SIG_DATA_DIR);
    storage_simply_mkdir(storage, SIG_REPORTS_DIR);

    DateTime dt;
    furi_hal_rtc_get_datetime(&dt);

    char fname[48];
    snprintf(
        fname,
        sizeof(fname),
        "sf_%04u%02u%02u_%02u%02u%02u.txt",
        (unsigned)dt.year,
        (unsigned)dt.month,
        (unsigned)dt.day,
        (unsigned)dt.hour,
        (unsigned)dt.minute,
        (unsigned)dt.second);

    char full_path[128];
    snprintf(full_path, sizeof(full_path), "%s/%s", SIG_REPORTS_DIR, fname);

    File* f = storage_file_alloc(storage);
    if(!storage_file_open(f, full_path, FSAM_WRITE, FSOM_CREATE_ALWAYS)) {
        storage_file_free(f);
        return false;
    }

    char hdr[160];
    int hlen = snprintf(
        hdr,
        sizeof(hdr),
        "SigForge v1.0 — Protocol Analysis Report\n"
        "Timestamp: %04u-%02u-%02u %02u:%02u:%02u\n\n",
        (unsigned)dt.year,
        (unsigned)dt.month,
        (unsigned)dt.day,
        (unsigned)dt.hour,
        (unsigned)dt.minute,
        (unsigned)dt.second);
    if(hlen > 0) storage_file_write(f, hdr, (uint16_t)hlen);

    write_analysis_block(f, "A", cap_a, an_a);

    if(cap_b && cap_b->loaded && an_b) {
        write_analysis_block(f, "B", cap_b, an_b);
        if(diff && diff->valid) {
            char dbuf[256];
            int dlen = snprintf(
                dbuf,
                sizeof(dbuf),
                "=== DIFF A vs B ===\n"
                "Compared Bits: %u | Changed: %u | Similarity: %u%%\n"
                "TE Delta: %ld us | Verdict: %s\n"
                "Changed Positions: %s\n",
                (unsigned)diff->compared_bits,
                (unsigned)diff->diff_bits,
                (unsigned)diff->similarity_pct,
                (long)diff->te_delta_us,
                diff->verdict,
                diff->changed_summary);
            if(dlen > 0) storage_file_write(f, dbuf, (uint16_t)dlen);
        }
    }

    storage_file_close(f);
    storage_file_free(f);

    if(out_name && out_name_size > 0u) {
        strncpy(out_name, fname, out_name_size - 1u);
        out_name[out_name_size - 1u] = '\0';
    }
    return true;
}
