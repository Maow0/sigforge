#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <storage/storage.h>

#define SIG_MAX_PULSES   512u
#define SIG_MAX_BITS     160u
#define SIG_HIST_BINS    16u
#define SIG_MAX_FRAMES   12u
#define SIG_DATA_DIR     "/ext/apps_data/sigforge"
#define SIG_CAPTURES_DIR "/ext/apps_data/sigforge/captures"
#define SIG_FORGED_DIR   "/ext/apps_data/sigforge/forged"
#define SIG_REPORTS_DIR  "/ext/apps_data/sigforge/reports"

typedef enum {
    SigSourceNone = 0,
    SigSourceSubRaw,
    SigSourceSubParsed,
    SigSourceIrRaw,
    SigSourceIrParsed,
    SigSourceLiveIr,
    SigSourceLiveRf,
    SigSourceDemo,
} SigSourceKind;

typedef struct {
    bool loaded;
    SigSourceKind source;
    char label[40];
    char path[128];
    char protocol_hint[32];
    char preset[32];
    uint32_t frequency_hz;
    uint32_t parsed_te_us;
    uint16_t parsed_bit_count;
    uint8_t parsed_key[16];
    uint8_t parsed_key_len;
    uint16_t signal_index;
    uint16_t signal_total;
    int32_t pulses[SIG_MAX_PULSES];
    uint16_t pulse_count;
    uint32_t total_duration_us;
} SigCapture;

/* Forward declarations */
struct SigAnalysis;
struct SigDiff;

void sig_capture_clear(SigCapture* cap);

/* Load a Flipper .sub or .ir file into cap.
 * For multi-signal .ir files, target_sig_idx selects which signal (0-based). */
bool sig_load_file(
    Storage* storage,
    const char* path,
    uint16_t target_sig_idx,
    SigCapture* cap);

/* Load built-in synthetic lab demo pairs:
 * pair_id: 0 = PWM Static/Counter, 1 = Manchester Rolling, 2 = NEC IR Remote */
void sig_load_demo(SigCapture* cap, uint8_t pair_id, bool slot_b);

/* Load captured live IR pulses (alternating high/low durations in us) */
void sig_load_live_ir(
    SigCapture* cap,
    const uint32_t* raw_us,
    uint16_t count,
    const char* label);

/* Load captured live Sub-GHz signed pulses (+high us, -low us) */
void sig_load_live_rf(
    SigCapture* cap,
    const int32_t* signed_us,
    uint16_t count,
    uint32_t freq_hz,
    const char* preset_name,
    const char* label);

/* Save any loaded capture as a valid Flipper RAW .sub or .ir file */
bool sig_save_raw_capture(
    Storage* storage,
    const SigCapture* cap,
    char* out_name,
    uint32_t out_name_size);

/* Synthesize and export a forged/mutated bitstream as a Flipper RAW .sub or .ir file */
bool sig_export_forged(
    Storage* storage,
    const SigCapture* orig_cap,
    const struct SigAnalysis* orig_an,
    const uint8_t* forged_bits,
    uint16_t bit_count,
    char* out_name,
    uint32_t out_name_size);

/* Export a comprehensive reverse-engineering report for Slot A (and optional Slot B diff). */
bool sig_export_report(
    Storage* storage,
    const SigCapture* cap_a,
    const struct SigAnalysis* an_a,
    const SigCapture* cap_b,
    const struct SigAnalysis* an_b,
    const struct SigDiff* diff,
    char* out_name,
    uint32_t out_name_size);

const char* sig_source_name(SigSourceKind kind);
