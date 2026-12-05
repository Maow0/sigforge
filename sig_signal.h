#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <storage/storage.h>

#define SIG_MAX_PULSES   512u
#define SIG_MAX_BITS     160u
#define SIG_HIST_BINS    16u
#define SIG_DATA_DIR     "/ext/apps_data/sigforge"
#define SIG_REPORTS_DIR  "/ext/apps_data/sigforge/reports"

typedef enum {
    SigSourceNone = 0,
    SigSourceSubRaw,
    SigSourceSubParsed,
    SigSourceIrRaw,
    SigSourceIrParsed,
    SigSourceLiveIr,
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

/* Forward declarations for report export */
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
 * pair_id: 0 = PWM Static/Counter, 1 = Manchester Rolling, 2 = NEC IR Remote
 * slot_b: false = Slot A, true = Slot B */
void sig_load_demo(SigCapture* cap, uint8_t pair_id, bool slot_b);

/* Load captured live IR pulses (alternating high/low durations in us) */
void sig_load_live_ir(
    SigCapture* cap,
    const uint32_t* raw_us,
    uint16_t count,
    const char* label);

/* Export a comprehensive reverse-engineering report for Slot A (and optional Slot B diff).
 * Writes generated filename into out_name (if non-NULL). */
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
