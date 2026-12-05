#include <furi.h>
#include <furi_hal.h>
#include <furi_hal_infrared.h>
#include <gui/gui.h>
#include <input/input.h>
#include <notification/notification_messages.h>
#include <storage/storage.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sig_analyze.h"
#include "sig_signal.h"

#define TAG               "SigForge"
#define MAX_BROWSE_ITEMS  64u
#define HUB_ITEM_COUNT    8u
#define ZOOM_LEVEL_COUNT  7u

static const uint16_t ZOOM_US_PER_PX[ZOOM_LEVEL_COUNT] = {
    5u,
    10u,
    25u,
    50u,
    100u,
    200u,
    400u,
};

typedef enum {
    ScreenHub = 0,
    ScreenBrowser,
    ScreenLiveIr,
    ScreenWave,
    ScreenHist,
    ScreenBits,
    ScreenDiff,
} SigScreen;

typedef enum {
    HistFilterAll = 0,
    HistFilterHigh,
    HistFilterLow,
    HistFilterCount,
} HistFilter;

typedef struct {
    char name[40];
    bool is_dir;
    bool is_live_ir;
} BrowseEntry;

typedef struct {
    FuriMutex* mutex;
    FuriMessageQueue* input_queue;
    Gui* gui;
    ViewPort* view_port;
    NotificationApp* notifications;
    Storage* storage;

    SigScreen screen;
    uint8_t hub_idx;
    uint8_t demo_pair_idx;

    /* Active analysis slot (0 = A, 1 = B) */
    uint8_t active_slot;
    SigCapture slot[2];
    SigAnalysis analysis[2];
    SigDiff diff;

    /* Decoder overrides (shared so A vs B stays apples-to-apples) */
    SigDecoderMode dec_mode;
    bool dec_invert;
    bool dec_lsb;

    /* Wave view state */
    uint16_t wave_cursor;
    uint8_t zoom_idx;

    /* Histogram view state */
    HistFilter hist_filter;
    int8_t hist_cursor; /* -1 = summary, 0..15 = specific bin */

    /* Bits / Diff scroll state */
    uint16_t bits_scroll;
    uint16_t diff_scroll;

    /* File browser state */
    uint8_t browse_target_slot;
    bool browse_in_roots;
    char browse_dir[128];
    BrowseEntry browse_items[MAX_BROWSE_ITEMS];
    uint16_t browse_count;
    uint16_t browse_idx;

    /* Live IR RX state (written from ISR) */
    bool ir_active;
    uint8_t ir_target_slot;
    volatile bool ir_seen_mark;
    volatile uint32_t ir_pulses[SIG_MAX_PULSES];
    volatile uint16_t ir_pulse_count;
    volatile uint32_t ir_last_edge_tick;
    uint32_t ir_copy_buf[SIG_MAX_PULSES];

    /* Toast status message */
    char toast[44];
    uint32_t toast_until_tick;

    bool running;
} SigForgeApp;

static void app_set_toast(SigForgeApp* app, const char* msg, uint32_t ms) {
    strncpy(app->toast, msg, sizeof(app->toast) - 1u);
    app->toast[sizeof(app->toast) - 1u] = '\0';
    app->toast_until_tick = furi_get_tick() + furi_ms_to_ticks(ms);
}

static void app_reanalyze_all(SigForgeApp* app) {
    for(uint8_t s = 0; s < 2u; s++) {
        if(app->slot[s].loaded) {
            sig_analyze_capture(
                &app->slot[s], app->dec_mode, app->dec_invert, app->dec_lsb, &app->analysis[s]);
        } else {
            memset(&app->analysis[s], 0, sizeof(app->analysis[s]));
        }
    }
    sig_compute_diff(
        &app->slot[0], &app->analysis[0], &app->slot[1], &app->analysis[1], &app->diff);

    if(app->wave_cursor >= app->slot[app->active_slot].pulse_count) {
        app->wave_cursor = 0u;
    }
    app->bits_scroll = 0u;
    app->diff_scroll = 0u;
}

static void app_load_demo_pair(SigForgeApp* app, uint8_t pair_id) {
    app->demo_pair_idx = (uint8_t)(pair_id % 3u);
    app->dec_mode = SigDecAuto;
    app->dec_invert = false;
    app->dec_lsb = (app->demo_pair_idx == 2u); /* NEC IR uses LSB-first bytes */
    sig_load_demo(&app->slot[0], app->demo_pair_idx, false);
    sig_load_demo(&app->slot[1], app->demo_pair_idx, true);
    app->active_slot = 0u;
    app->wave_cursor = 0u;
    app->zoom_idx = (app->demo_pair_idx == 2u) ? 4u : 3u;
    app_reanalyze_all(app);
}

/* ---- Live IR RX ---- */

static void app_ir_rx_isr(void* ctx, bool level, uint32_t duration) {
    SigForgeApp* app = ctx;
    if(duration < 40u || duration > 80000u) return;

    if(!app->ir_seen_mark) {
        if(!level) return;
        app->ir_seen_mark = true;
    }

    uint16_t idx = app->ir_pulse_count;
    if(idx < SIG_MAX_PULSES) {
        app->ir_pulses[idx] = duration;
        app->ir_pulse_count = (uint16_t)(idx + 1u);
    }
    app->ir_last_edge_tick = furi_get_tick();
}

static void app_live_ir_stop(SigForgeApp* app) {
    if(!app->ir_active) return;
    furi_hal_infrared_async_rx_stop();
    furi_hal_infrared_async_rx_set_capture_isr_callback(NULL, NULL);
    app->ir_active = false;
}

static bool app_live_ir_start(SigForgeApp* app, uint8_t target_slot) {
    app_live_ir_stop(app);
    if(furi_hal_infrared_is_busy()) {
        app_set_toast(app, "IR hardware busy!", 2000u);
        return false;
    }
    app->ir_target_slot = target_slot;
    app->ir_seen_mark = false;
    app->ir_pulse_count = 0u;
    app->ir_last_edge_tick = 0u;
    furi_hal_infrared_async_rx_set_capture_isr_callback(app_ir_rx_isr, app);
    furi_hal_infrared_async_rx_start();
    app->ir_active = true;
    app->screen = ScreenLiveIr;
    return true;
}

/* ---- SD File Browser ---- */

static bool is_supported_ext(const char* name) {
    size_t n = strlen(name);
    if(n >= 4u) {
        const char* p = name + n - 4u;
        if((p[0] == '.') && (p[1] == 's' || p[1] == 'S') && (p[2] == 'u' || p[2] == 'U') &&
           (p[3] == 'b' || p[3] == 'B')) {
            return true;
        }
    }
    if(n >= 3u) {
        const char* p = name + n - 3u;
        if((p[0] == '.') && (p[1] == 'i' || p[1] == 'I') && (p[2] == 'r' || p[2] == 'R')) {
            return true;
        }
    }
    return false;
}

static void browser_load_roots(SigForgeApp* app) {
    app->browse_in_roots = true;
    app->browse_dir[0] = '\0';
    app->browse_count = 0u;
    app->browse_idx = 0u;

    static const char* const roots[] = {
        "/ext/subghz",
        "/ext/infrared",
        "/ext/apps_data/fluxmon/captures",
        "/ext/apps_data/sigforge",
        "/ext",
    };

    /* First entry: Live IR Capture */
    strncpy(app->browse_items[0].name, "[LIVE] Capture IR Remote", sizeof(app->browse_items[0].name) - 1u);
    app->browse_items[0].is_dir = false;
    app->browse_items[0].is_live_ir = true;
    app->browse_count = 1u;

    for(uint8_t i = 0; i < (sizeof(roots) / sizeof(roots[0])); i++) {
        if(app->browse_count >= MAX_BROWSE_ITEMS) break;
        BrowseEntry* e = &app->browse_items[app->browse_count++];
        strncpy(e->name, roots[i], sizeof(e->name) - 1u);
        e->name[sizeof(e->name) - 1u] = '\0';
        e->is_dir = true;
        e->is_live_ir = false;
    }
}

static void browser_load_dir(SigForgeApp* app, const char* dir_path) {
    app->browse_in_roots = false;
    strncpy(app->browse_dir, dir_path, sizeof(app->browse_dir) - 1u);
    app->browse_dir[sizeof(app->browse_dir) - 1u] = '\0';
    app->browse_count = 0u;
    app->browse_idx = 0u;

    /* Always put ".." at top */
    strncpy(app->browse_items[0].name, "..", sizeof(app->browse_items[0].name) - 1u);
    app->browse_items[0].is_dir = true;
    app->browse_items[0].is_live_ir = false;
    app->browse_count = 1u;

    File* dir = storage_file_alloc(app->storage);
    if(storage_dir_open(dir, dir_path)) {
        FileInfo fi;
        char fname[64];
        while(storage_dir_read(dir, &fi, fname, sizeof(fname))) {
            if(fname[0] == '.') continue;
            bool is_d = file_info_is_dir(&fi);
            if(!is_d && !is_supported_ext(fname)) continue;
            if(app->browse_count >= MAX_BROWSE_ITEMS) break;

            BrowseEntry* e = &app->browse_items[app->browse_count++];
            strncpy(e->name, fname, sizeof(e->name) - 1u);
            e->name[sizeof(e->name) - 1u] = '\0';
            e->is_dir = is_d;
            e->is_live_ir = false;
        }
        storage_dir_close(dir);
    }
    storage_file_free(dir);

    /* Simple sort: directories first (after ".."), then alphabetical */
    for(uint16_t i = 1u; i < app->browse_count; i++) {
        for(uint16_t j = (uint16_t)(i + 1u); j < app->browse_count; j++) {
            bool swap = false;
            if(app->browse_items[j].is_dir && !app->browse_items[i].is_dir) {
                swap = true;
            } else if(
                app->browse_items[j].is_dir == app->browse_items[i].is_dir &&
                strcmp(app->browse_items[j].name, app->browse_items[i].name) < 0) {
                swap = true;
            }
            if(swap) {
                BrowseEntry tmp = app->browse_items[i];
                app->browse_items[i] = app->browse_items[j];
                app->browse_items[j] = tmp;
            }
        }
    }
}

/* ---- Helpers for Drawing ---- */

static void format_freq_short(uint32_t hz, char* out, size_t sz) {
    if(hz >= 1000000u) {
        uint32_t mhz = hz / 1000000u;
        uint32_t dec = (hz % 1000000u) / 100000u;
        snprintf(out, sz, "%lu.%luM", (unsigned long)mhz, (unsigned long)dec);
    } else if(hz >= 1000u) {
        snprintf(out, sz, "%luk", (unsigned long)(hz / 1000u));
    } else {
        snprintf(out, sz, "RAW");
    }
}

static void draw_header(Canvas* canvas, const char* left, const char* right) {
    canvas_set_color(canvas, ColorBlack);
    canvas_draw_box(canvas, 0, 0, 128, 10);
    canvas_set_color(canvas, ColorWhite);
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str(canvas, 2, 8, left);
    if(right && right[0]) {
        canvas_draw_str_aligned(canvas, 126, 8, AlignRight, AlignBottom, right);
    }
    canvas_set_color(canvas, ColorBlack);
}

static void draw_toast_if_active(Canvas* canvas, const SigForgeApp* app) {
    if(app->toast[0] == '\0') return;
    if(furi_get_tick() > app->toast_until_tick) return;
    canvas_set_color(canvas, ColorBlack);
    canvas_draw_box(canvas, 0, 53, 128, 11);
    canvas_set_color(canvas, ColorWhite);
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str_aligned(canvas, 64, 62, AlignCenter, AlignBottom, app->toast);
    canvas_set_color(canvas, ColorBlack);
}

/* ---- Screen Renderers ---- */

static void render_hub(Canvas* canvas, const SigForgeApp* app) {
    draw_header(canvas, "SIGFORGE v1.0", "RF/IR LAB");

    /* Slot summary strip */
    char sbuf[42];
    canvas_set_font(canvas, FontSecondary);
    if(app->slot[0].loaded) {
        snprintf(
            sbuf,
            sizeof(sbuf),
            "A:%.15s (%ub %s)",
            app->slot[0].label,
            (unsigned)app->analysis[0].bit_count,
            sig_encoding_name(app->analysis[0].detected_encoding));
    } else {
        snprintf(sbuf, sizeof(sbuf), "A: (empty)");
    }
    canvas_draw_str(canvas, 2, 18, sbuf);

    if(app->slot[1].loaded) {
        snprintf(
            sbuf,
            sizeof(sbuf),
            "B:%.15s (%ub %s)",
            app->slot[1].label,
            (unsigned)app->analysis[1].bit_count,
            sig_encoding_name(app->analysis[1].detected_encoding));
    } else {
        snprintf(sbuf, sizeof(sbuf), "B: (empty)");
    }
    canvas_draw_str(canvas, 2, 26, sbuf);
    canvas_draw_line(canvas, 0, 28, 127, 28);

    static const char* const items[HUB_ITEM_COUNT] = {
        "1. Waveform Scope (WAVE)",
        "2. Histogram & TE (HIST)",
        "3. Bitstream Lab  (BITS)",
        "4. Diff A vs B    (DIFF)",
        "5. Load Slot A (SD / IR)",
        "6. Load Slot B (SD / IR)",
        "7. Cycle Demo Pair",
        "8. Export Report to SD",
    };

    const uint8_t visible = 3u;
    uint8_t top = 0u;
    if(app->hub_idx >= visible) {
        top = (uint8_t)(app->hub_idx - visible + 1u);
    }

    for(uint8_t row = 0; row < visible; row++) {
        uint8_t idx = (uint8_t)(top + row);
        if(idx >= HUB_ITEM_COUNT) break;
        int y = 30 + (row * 11);
        if(idx == app->hub_idx) {
            canvas_draw_box(canvas, 0, y, 124, 10);
            canvas_set_color(canvas, ColorWhite);
            canvas_draw_str(canvas, 3, y + 8, items[idx]);
            canvas_set_color(canvas, ColorBlack);
        } else {
            canvas_draw_str(canvas, 3, y + 8, items[idx]);
        }
    }

    /* Mini scrollbar */
    canvas_draw_line(canvas, 126, 30, 126, 62);
    int bar_y = 30 + (int)((app->hub_idx * 26u) / (HUB_ITEM_COUNT - 1u));
    canvas_draw_box(canvas, 125, bar_y, 3, 6);
}

static void render_browser(Canvas* canvas, const SigForgeApp* app) {
    char hdr[32];
    snprintf(
        hdr,
        sizeof(hdr),
        "LOAD SLOT %c",
        (app->browse_target_slot == 0u) ? 'A' : 'B');
    const char* sub = app->browse_in_roots ? "SOURCES" : app->browse_dir;
    if(strlen(sub) > 15u) {
        sub = sub + strlen(sub) - 15u;
    }
    draw_header(canvas, hdr, sub);

    if(app->browse_count == 0u) {
        canvas_draw_str(canvas, 6, 34, "No .sub or .ir files");
        return;
    }

    const uint16_t visible = 5u;
    uint16_t top = 0u;
    if(app->browse_idx >= visible) {
        top = (uint16_t)(app->browse_idx - visible + 1u);
    }

    canvas_set_font(canvas, FontSecondary);
    for(uint16_t row = 0u; row < visible; row++) {
        uint16_t idx = (uint16_t)(top + row);
        if(idx >= app->browse_count) break;
        int y = 12 + (int)(row * 10u);
        const BrowseEntry* e = &app->browse_items[idx];
        char line[44];
        if(e->is_live_ir) {
            snprintf(line, sizeof(line), "%.39s", e->name);
        } else if(e->is_dir) {
            snprintf(line, sizeof(line), "[D] %.24s", e->name);
        } else {
            snprintf(line, sizeof(line), "%.28s", e->name);
        }

        if(idx == app->browse_idx) {
            canvas_draw_box(canvas, 0, y, 124, 10);
            canvas_set_color(canvas, ColorWhite);
            canvas_draw_str(canvas, 2, y + 8, line);
            canvas_set_color(canvas, ColorBlack);
        } else {
            canvas_draw_str(canvas, 2, y + 8, line);
        }
    }
}

static void render_live_ir(Canvas* canvas, const SigForgeApp* app) {
    char hdr[32];
    snprintf(
        hdr,
        sizeof(hdr),
        "LIVE IR -> SLOT %c",
        (app->ir_target_slot == 0u) ? 'A' : 'B');
    draw_header(canvas, hdr, "38kHz RX");

    canvas_set_font(canvas, FontPrimary);
    uint16_t cnt = app->ir_pulse_count;
    if(cnt == 0u) {
        canvas_draw_str_aligned(canvas, 64, 28, AlignCenter, AlignCenter, "Aim IR Remote...");
    } else {
        char buf[32];
        snprintf(buf, sizeof(buf), "RX: %u pulses", (unsigned)cnt);
        canvas_draw_str_aligned(canvas, 64, 28, AlignCenter, AlignCenter, buf);
    }

    /* Animated pulse indicator */
    uint32_t anim = (furi_get_tick() / 120u) % 4u;
    for(uint32_t r = 0; r <= anim; r++) {
        canvas_draw_circle(canvas, 64, 44, 3 + (int)(r * 4u));
    }

    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str_aligned(canvas, 64, 62, AlignCenter, AlignBottom, "[Back] Cancel");
}

static void render_wave(Canvas* canvas, const SigForgeApp* app) {
    const SigCapture* cap = &app->slot[app->active_slot];
    const SigAnalysis* an = &app->analysis[app->active_slot];

    char left[40];
    char right[16];
    if(cap->signal_total > 1u) {
        snprintf(
            left,
            sizeof(left),
            "[%c] %.12s #%u/%u",
            app->active_slot ? 'B' : 'A',
            cap->label,
            (unsigned)(cap->signal_index + 1u),
            (unsigned)cap->signal_total);
    } else {
        snprintf(left, sizeof(left), "[%c] %.18s", app->active_slot ? 'B' : 'A', cap->label);
    }
    format_freq_short(cap->frequency_hz, right, sizeof(right));
    draw_header(canvas, left, right);

    if(!cap->loaded || cap->pulse_count == 0u) {
        canvas_draw_str_aligned(canvas, 64, 34, AlignCenter, AlignCenter, "Slot Empty (Back->Load)");
        return;
    }

    /* Compute start time of cursor pulse */
    uint32_t cursor_t = 0u;
    for(uint16_t i = 0u; i < app->wave_cursor && i < cap->pulse_count; i++) {
        int32_t v = cap->pulses[i];
        cursor_t += (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
    }

    uint32_t us_per_px = ZOOM_US_PER_PX[app->zoom_idx];
    uint32_t window_us = us_per_px * 124u;
    uint32_t view_start = (cursor_t > window_us / 4u) ? (cursor_t - window_us / 4u) : 0u;
    uint32_t view_end = view_start + window_us;

    /* Draw faint timing rails */
    const int y_hi = 17;
    const int y_lo = 38;
    for(int x = 2; x < 126; x += 8) {
        canvas_draw_dot(canvas, x, y_hi);
        canvas_draw_dot(canvas, x, y_lo);
    }

    uint32_t t = 0u;
    int prev_y = -1;
    for(uint16_t i = 0u; i < cap->pulse_count; i++) {
        int32_t p = cap->pulses[i];
        uint32_t dur = (p < 0) ? (uint32_t)(-p) : (uint32_t)p;
        uint32_t t0 = t;
        uint32_t t1 = t + dur;
        t = t1;

        if(t1 < view_start) continue;
        if(t0 > view_end) break;

        uint32_t c0 = (t0 < view_start) ? view_start : t0;
        uint32_t c1 = (t1 > view_end) ? view_end : t1;
        int x0 = 2 + (int)((c0 - view_start) / us_per_px);
        int x1 = 2 + (int)((c1 - view_start) / us_per_px);
        if(x1 <= x0) x1 = x0 + 1;
        if(x0 > 125) break;
        if(x1 > 125) x1 = 125;

        int y = (p > 0) ? y_hi : y_lo;
        if(prev_y >= 0 && prev_y != y) {
            canvas_draw_line(canvas, x0, prev_y, x0, y);
        }
        canvas_draw_line(canvas, x0, y, x1, y);

        /* Highlight selected pulse */
        if(i == app->wave_cursor) {
            canvas_draw_line(canvas, x0, 12, x1, 12);
            canvas_draw_line(canvas, x0, 13, x1, 13);
            canvas_draw_line(canvas, x0, 40, x0, 42);
        }
        prev_y = y;
    }

    /* Info footer */
    int32_t cur_p = cap->pulses[app->wave_cursor];
    char line1[44];
    char line2[44];
    snprintf(
        line1,
        sizeof(line1),
        "#%u/%u %c%luu TE:%luu",
        (unsigned)(app->wave_cursor + 1u),
        (unsigned)cap->pulse_count,
        (cur_p > 0) ? '+' : '-',
        (unsigned long)((cur_p < 0) ? -cur_p : cur_p),
        (unsigned long)an->est_te_us);
    snprintf(
        line2,
        sizeof(line2),
        "Z:%luu/px  OK:Tab  HoldOK:A/B",
        (unsigned long)us_per_px);

    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str(canvas, 2, 52, line1);
    canvas_draw_str(canvas, 2, 62, line2);
}

static void render_hist(Canvas* canvas, const SigForgeApp* app) {
    const SigCapture* cap = &app->slot[app->active_slot];
    const SigAnalysis* an = &app->analysis[app->active_slot];

    static const char* const fnames[HistFilterCount] = {"ALL", "HI", "LO"};
    char left[32];
    char right[20];
    snprintf(
        left,
        sizeof(left),
        "[%c] HIST:%s",
        app->active_slot ? 'B' : 'A',
        fnames[app->hist_filter]);
    snprintf(
        right,
        sizeof(right),
        "%s TE:%luu",
        sig_encoding_name(an->detected_encoding),
        (unsigned long)an->est_te_us);
    draw_header(canvas, left, right);

    if(!cap->loaded || !an->valid) {
        canvas_draw_str_aligned(canvas, 64, 34, AlignCenter, AlignCenter, "No Signal Loaded");
        return;
    }

    const uint16_t* bins = an->hist_all;
    uint16_t max_v = an->hist_max_all;
    if(app->hist_filter == HistFilterHigh) {
        bins = an->hist_high;
        max_v = an->hist_max_high;
    } else if(app->hist_filter == HistFilterLow) {
        bins = an->hist_low;
        max_v = an->hist_max_low;
    }
    if(max_v == 0u) max_v = 1u;

    /* Draw 16 bars: y=13..40 (height 27) */
    const int base_y = 40;
    const int max_h = 26;
    canvas_draw_line(canvas, 1, base_y, 126, base_y);

    for(uint8_t b = 0; b < SIG_HIST_BINS; b++) {
        int x = 2 + (b * 8);
        int h = (int)(((uint32_t)bins[b] * (uint32_t)max_h) / (uint32_t)max_v);
        if(bins[b] > 0u && h == 0) h = 1;

        if(app->hist_cursor == (int8_t)b) {
            /* Cursor marker above bar */
            canvas_draw_frame(canvas, x - 1, 12, 8, 29);
        }
        if(h > 0) {
            canvas_draw_box(canvas, x, base_y - h, 6, h);
        }
    }

    canvas_set_font(canvas, FontSecondary);
    char l1[44];
    char l2[44];
    if(app->hist_cursor >= 0 && app->hist_cursor < (int8_t)SIG_HIST_BINS) {
        uint8_t b = (uint8_t)app->hist_cursor;
        snprintf(
            l1,
            sizeof(l1),
            "Bin %s: %u (H:%u L:%u)",
            sig_hist_bin_label(b),
            (unsigned)an->hist_all[b],
            (unsigned)an->hist_high[b],
            (unsigned)an->hist_low[b]);
        snprintf(
            l2,
            sizeof(l2),
            "S:%luu L:%luu R:%u.%ux",
            (unsigned long)an->short_us,
            (unsigned long)an->long_us,
            (unsigned)(an->long_short_ratio_x10 / 10u),
            (unsigned)(an->long_short_ratio_x10 % 10u));
    } else {
        snprintf(
            l1,
            sizeof(l1),
            "S:%luu(%u) L:%luu(%u) %u.%ux",
            (unsigned long)an->short_us,
            (unsigned)an->short_count,
            (unsigned long)an->long_us,
            (unsigned)an->long_count,
            (unsigned)(an->long_short_ratio_x10 / 10u),
            (unsigned)(an->long_short_ratio_x10 % 10u));
        snprintf(
            l2,
            sizeof(l2),
            "Sync:%luu Frm:%u(Rep:%u) ^v:Flt",
            (unsigned long)an->sync_us,
            (unsigned)an->frame_count,
            (unsigned)an->repeat_matches);
    }
    canvas_draw_str(canvas, 2, 51, l1);
    canvas_draw_str(canvas, 2, 62, l2);
}

static void render_bits(Canvas* canvas, const SigForgeApp* app) {
    const SigCapture* cap = &app->slot[app->active_slot];
    const SigAnalysis* an = &app->analysis[app->active_slot];

    char left[32];
    char right[22];
    snprintf(
        left,
        sizeof(left),
        "[%c] %ub %s",
        app->active_slot ? 'B' : 'A',
        (unsigned)an->bit_count,
        sig_decoder_name(an->active_decoder));
    snprintf(
        right,
        sizeof(right),
        "%s%s",
        an->inverted ? "INV " : "",
        an->lsb_first ? "LSB" : "MSB");
    draw_header(canvas, left, right);

    if(!cap->loaded || !an->valid) {
        canvas_draw_str_aligned(canvas, 64, 34, AlignCenter, AlignCenter, "No Signal Loaded");
        return;
    }

    canvas_set_font(canvas, FontSecondary);

    /* Line 1: Hex */
    char hex_line[44];
    snprintf(hex_line, sizeof(hex_line), "HEX: %.23s", an->hex_str);
    canvas_draw_str(canvas, 2, 20, hex_line);

    /* Line 2: Scrollable Binary slice (16 bits visible at once with byte space) */
    char bin_line[36];
    uint16_t start = app->bits_scroll;
    if(start >= an->bit_count) start = 0u;
    size_t pos = (size_t)snprintf(bin_line, sizeof(bin_line), "%02u:", (unsigned)start);
    for(uint16_t i = 0u; i < 16u && (start + i) < an->bit_count && pos + 2u < sizeof(bin_line);
        i++) {
        if(i == 8u) bin_line[pos++] = ' ';
        bin_line[pos++] = an->bits[start + i] ? '1' : '0';
    }
    bin_line[pos] = '\0';
    canvas_draw_str(canvas, 2, 30, bin_line);

    /* Line 3: Fingerprint */
    canvas_draw_str(canvas, 2, 41, an->fingerprint);

    /* Line 4: Checksum / Structure */
    if(an->checksum_note[0]) {
        canvas_draw_str(canvas, 2, 51, an->checksum_note);
    } else if(cap->protocol_hint[0]) {
        char pbuf[40];
        snprintf(pbuf, sizeof(pbuf), "File: %.24s", cap->protocol_hint);
        canvas_draw_str(canvas, 2, 51, pbuf);
    }

    canvas_draw_str(canvas, 2, 62, "^v:Dec <>:Bit Hold^:Inv v:LSB");
}

static void render_diff(Canvas* canvas, const SigForgeApp* app) {
    char right[22];
    if(app->diff.valid) {
        snprintf(
            right,
            sizeof(right),
            "%u%% (%u/%u)",
            (unsigned)app->diff.similarity_pct,
            (unsigned)app->diff.diff_bits,
            (unsigned)app->diff.compared_bits);
    } else {
        snprintf(right, sizeof(right), "NEED A+B");
    }
    draw_header(canvas, "DIFF A vs B", right);

    if(!app->diff.valid) {
        canvas_set_font(canvas, FontSecondary);
        canvas_draw_str_aligned(
            canvas, 64, 30, AlignCenter, AlignCenter, "Load both Slot A & Slot B");
        canvas_draw_str_aligned(
            canvas, 64, 42, AlignCenter, AlignCenter, "from Hub (or Demo Pair)");
        return;
    }

    canvas_set_font(canvas, FontSecondary);
    uint16_t start = app->diff_scroll;
    if(start >= app->diff.compared_bits) start = 0u;

    /* 16 aligned bits: row A, row B, row ^ markers */
    char row_a[28];
    char row_b[28];
    char row_d[28];
    size_t pa = (size_t)snprintf(row_a, sizeof(row_a), "A%02u:", (unsigned)start);
    size_t pb = (size_t)snprintf(row_b, sizeof(row_b), "B%02u:", (unsigned)start);
    size_t pd = (size_t)snprintf(row_d, sizeof(row_d), "CHG:");

    for(uint16_t i = 0u; i < 16u && (start + i) < app->diff.compared_bits; i++) {
        if(i == 8u) {
            row_a[pa++] = ' ';
            row_b[pb++] = ' ';
            row_d[pd++] = ' ';
        }
        row_a[pa++] = app->analysis[0].bits[start + i] ? '1' : '0';
        row_b[pb++] = app->analysis[1].bits[start + i] ? '1' : '0';
        row_d[pd++] = app->diff.diff_mask[start + i] ? '^' : '.';
    }
    row_a[pa] = '\0';
    row_b[pb] = '\0';
    row_d[pd] = '\0';

    canvas_draw_str(canvas, 2, 19, row_a);
    canvas_draw_str(canvas, 2, 27, row_b);
    canvas_draw_str(canvas, 2, 35, row_d);

    /* Verdict box */
    canvas_draw_frame(canvas, 1, 38, 126, 13);
    canvas_draw_str_aligned(canvas, 64, 48, AlignCenter, AlignBottom, app->diff.verdict);

    /* Bottom details */
    char bot[48];
    snprintf(
        bot,
        sizeof(bot),
        "dTE:%+ldu %.26s",
        (long)app->diff.te_delta_us,
        app->diff.changed_summary);
    canvas_draw_str(canvas, 2, 62, bot);
}

static void app_draw_callback(Canvas* canvas, void* ctx) {
    SigForgeApp* app = ctx;
    furi_mutex_acquire(app->mutex, FuriWaitForever);

    canvas_clear(canvas);
    switch(app->screen) {
    case ScreenHub:
        render_hub(canvas, app);
        break;
    case ScreenBrowser:
        render_browser(canvas, app);
        break;
    case ScreenLiveIr:
        render_live_ir(canvas, app);
        break;
    case ScreenWave:
        render_wave(canvas, app);
        break;
    case ScreenHist:
        render_hist(canvas, app);
        break;
    case ScreenBits:
        render_bits(canvas, app);
        break;
    case ScreenDiff:
        render_diff(canvas, app);
        break;
    }
    draw_toast_if_active(canvas, app);

    furi_mutex_release(app->mutex);
}

static void app_input_callback(InputEvent* ev, void* ctx) {
    SigForgeApp* app = ctx;
    furi_message_queue_put(app->input_queue, ev, 0);
}

/* ---- Input Handlers ---- */

static void cycle_analysis_tab(SigForgeApp* app, int8_t dir) {
    static const SigScreen tabs[4] = {ScreenWave, ScreenHist, ScreenBits, ScreenDiff};
    int idx = 0;
    for(int i = 0; i < 4; i++) {
        if(app->screen == tabs[i]) {
            idx = i;
            break;
        }
    }
    idx = (idx + dir + 4) % 4;
    app->screen = tabs[idx];
}

static void handle_export(SigForgeApp* app) {
    char fname[48] = {0};
    if(sig_export_report(
           app->storage,
           &app->slot[0],
           &app->analysis[0],
           &app->slot[1],
           &app->analysis[1],
           &app->diff,
           fname,
           sizeof(fname))) {
        char msg[44];
        snprintf(msg, sizeof(msg), "Saved %.28s", fname);
        app_set_toast(app, msg, 2500u);
        notification_message(app->notifications, &sequence_success);
    } else {
        app_set_toast(app, "Export failed (need Slot A)", 2000u);
    }
}

static void handle_hub_input(SigForgeApp* app, const InputEvent* ev) {
    if(ev->type == InputTypeLong && ev->key == InputKeyBack) {
        app->running = false;
        return;
    }
    if(ev->type != InputTypeShort && ev->type != InputTypeRepeat) return;

    if(ev->key == InputKeyUp) {
        app->hub_idx = (app->hub_idx == 0u) ? (HUB_ITEM_COUNT - 1u) : (uint8_t)(app->hub_idx - 1u);
    } else if(ev->key == InputKeyDown) {
        app->hub_idx = (uint8_t)((app->hub_idx + 1u) % HUB_ITEM_COUNT);
    } else if(ev->key == InputKeyBack && ev->type == InputTypeShort) {
        app->running = false;
    } else if(ev->key == InputKeyOk && ev->type == InputTypeShort) {
        switch(app->hub_idx) {
        case 0:
            app->screen = ScreenWave;
            break;
        case 1:
            app->screen = ScreenHist;
            break;
        case 2:
            app->screen = ScreenBits;
            break;
        case 3:
            app->screen = ScreenDiff;
            break;
        case 4:
            app->browse_target_slot = 0u;
            browser_load_roots(app);
            app->screen = ScreenBrowser;
            break;
        case 5:
            app->browse_target_slot = 1u;
            browser_load_roots(app);
            app->screen = ScreenBrowser;
            break;
        case 6: {
            app_load_demo_pair(app, (uint8_t)(app->demo_pair_idx + 1u));
            static const char* const dnames[3] = {
                "Demo: PWM Static vs Ctr",
                "Demo: Manch Rolling Diff",
                "Demo: NEC IR Power vs Vol",
            };
            app_set_toast(app, dnames[app->demo_pair_idx], 2000u);
            break;
        }
        case 7:
            handle_export(app);
            break;
        }
    }
}

static void handle_browser_input(SigForgeApp* app, const InputEvent* ev) {
    if(ev->type != InputTypeShort && ev->type != InputTypeRepeat) return;

    if(ev->key == InputKeyBack && ev->type == InputTypeShort) {
        if(app->browse_in_roots) {
            app->screen = ScreenHub;
        } else {
            browser_load_roots(app);
        }
        return;
    }

    if(app->browse_count == 0u) return;

    if(ev->key == InputKeyUp) {
        app->browse_idx =
            (app->browse_idx == 0u) ? (uint16_t)(app->browse_count - 1u) : (uint16_t)(app->browse_idx - 1u);
    } else if(ev->key == InputKeyDown) {
        app->browse_idx = (uint16_t)((app->browse_idx + 1u) % app->browse_count);
    } else if(ev->key == InputKeyOk && ev->type == InputTypeShort) {
        const BrowseEntry* e = &app->browse_items[app->browse_idx];
        if(e->is_live_ir) {
            app_live_ir_start(app, app->browse_target_slot);
            return;
        }

        if(app->browse_in_roots) {
            char next_dir[128];
            strncpy(next_dir, e->name, sizeof(next_dir) - 1u);
            next_dir[sizeof(next_dir) - 1u] = '\0';
            browser_load_dir(app, next_dir);
            return;
        }

        if(e->is_dir) {
            if(strcmp(e->name, "..") == 0) {
                char* slash = strrchr(app->browse_dir, '/');
                if(!slash || slash == app->browse_dir || strcmp(app->browse_dir, "/ext") == 0) {
                    browser_load_roots(app);
                } else {
                    char parent[128];
                    size_t plen = (size_t)(slash - app->browse_dir);
                    if(plen >= sizeof(parent)) plen = sizeof(parent) - 1u;
                    memcpy(parent, app->browse_dir, plen);
                    parent[plen] = '\0';
                    browser_load_dir(app, parent);
                }
            } else {
                char next_dir[128];
                snprintf(next_dir, sizeof(next_dir), "%.85s/%.39s", app->browse_dir, e->name);
                browser_load_dir(app, next_dir);
            }
        } else {
            char fpath[128];
            snprintf(fpath, sizeof(fpath), "%.85s/%.39s", app->browse_dir, e->name);
            uint8_t s = app->browse_target_slot;
            if(sig_load_file(app->storage, fpath, 0u, &app->slot[s])) {
                app->active_slot = s;
                app->wave_cursor = 0u;
                app_reanalyze_all(app);
                char msg[44];
                snprintf(msg, sizeof(msg), "Slot %c: %.26s", s ? 'B' : 'A', app->slot[s].label);
                app_set_toast(app, msg, 1800u);
                app->screen = ScreenWave;
            } else {
                app_set_toast(app, "Failed to parse file", 1800u);
            }
        }
    }
}

static void handle_analysis_input(SigForgeApp* app, const InputEvent* ev) {
    /* Shared navigation across WAVE / HIST / BITS / DIFF */
    if(ev->key == InputKeyBack && ev->type == InputTypeShort) {
        app->screen = ScreenHub;
        return;
    }
    if(ev->key == InputKeyBack && ev->type == InputTypeLong) {
        app->running = false;
        return;
    }
    if(ev->key == InputKeyOk && ev->type == InputTypeShort) {
        cycle_analysis_tab(app, +1);
        return;
    }
    if(ev->key == InputKeyOk && ev->type == InputTypeLong) {
        if(app->screen == ScreenDiff) {
            handle_export(app);
        } else {
            app->active_slot ^= 1u;
            app->wave_cursor = 0u;
            app->bits_scroll = 0u;
            char msg[32];
            snprintf(msg, sizeof(msg), "Viewing Slot %c", app->active_slot ? 'B' : 'A');
            app_set_toast(app, msg, 1200u);
        }
        return;
    }

    if(app->screen == ScreenWave) {
        SigCapture* cap = &app->slot[app->active_slot];
        if(ev->type == InputTypeLong && ev->key == InputKeyUp && cap->signal_total > 1u &&
           cap->path[0] == '/') {
            uint16_t next_idx = (uint16_t)((cap->signal_index + 1u) % cap->signal_total);
            if(sig_load_file(app->storage, cap->path, next_idx, cap)) {
                app->wave_cursor = 0u;
                app_reanalyze_all(app);
                app_set_toast(app, cap->label, 1400u);
            }
            return;
        }
        if(ev->type != InputTypeShort && ev->type != InputTypeRepeat) return;
        if(ev->key == InputKeyLeft && app->wave_cursor > 0u) {
            app->wave_cursor--;
        } else if(
            ev->key == InputKeyRight && cap->pulse_count > 0u &&
            (uint16_t)(app->wave_cursor + 1u) < cap->pulse_count) {
            app->wave_cursor++;
        } else if(ev->key == InputKeyUp && app->zoom_idx > 0u) {
            app->zoom_idx--;
        } else if(ev->key == InputKeyDown && (uint8_t)(app->zoom_idx + 1u) < ZOOM_LEVEL_COUNT) {
            app->zoom_idx++;
        }
    } else if(app->screen == ScreenHist) {
        if(ev->type != InputTypeShort && ev->type != InputTypeRepeat) return;
        if(ev->key == InputKeyUp) {
            app->hist_filter = (HistFilter)((app->hist_filter + 1u) % HistFilterCount);
        } else if(ev->key == InputKeyDown) {
            app->hist_filter =
                (HistFilter)((app->hist_filter + HistFilterCount - 1u) % HistFilterCount);
        } else if(ev->key == InputKeyRight) {
            if(app->hist_cursor < (int8_t)(SIG_HIST_BINS - 1u)) {
                app->hist_cursor++;
            } else {
                app->hist_cursor = -1;
            }
        } else if(ev->key == InputKeyLeft) {
            if(app->hist_cursor >= 0) {
                app->hist_cursor--;
            } else {
                app->hist_cursor = (int8_t)(SIG_HIST_BINS - 1u);
            }
        }
    } else if(app->screen == ScreenBits) {
        if(ev->type == InputTypeLong && ev->key == InputKeyUp) {
            app->dec_invert = !app->dec_invert;
            app_reanalyze_all(app);
            app_set_toast(app, app->dec_invert ? "Bits: INVERTED" : "Bits: NORMAL", 1200u);
            return;
        }
        if(ev->type == InputTypeLong && ev->key == InputKeyDown) {
            app->dec_lsb = !app->dec_lsb;
            app_reanalyze_all(app);
            app_set_toast(app, app->dec_lsb ? "Byte Order: LSB" : "Byte Order: MSB", 1200u);
            return;
        }
        if(ev->type != InputTypeShort && ev->type != InputTypeRepeat) return;
        const SigAnalysis* an = &app->analysis[app->active_slot];
        if(ev->key == InputKeyUp) {
            app->dec_mode = (SigDecoderMode)((app->dec_mode + 1u) % SigDecCount);
            app_reanalyze_all(app);
        } else if(ev->key == InputKeyDown) {
            app->dec_mode = (SigDecoderMode)((app->dec_mode + SigDecCount - 1u) % SigDecCount);
            app_reanalyze_all(app);
        } else if(ev->key == InputKeyRight && (uint16_t)(app->bits_scroll + 8u) < an->bit_count) {
            app->bits_scroll = (uint16_t)(app->bits_scroll + 8u);
        } else if(ev->key == InputKeyLeft && app->bits_scroll >= 8u) {
            app->bits_scroll = (uint16_t)(app->bits_scroll - 8u);
        }
    } else if(app->screen == ScreenDiff) {
        if(ev->type != InputTypeShort && ev->type != InputTypeRepeat) return;
        if(ev->key == InputKeyUp) {
            app->dec_mode = (SigDecoderMode)((app->dec_mode + 1u) % SigDecCount);
            app_reanalyze_all(app);
        } else if(ev->key == InputKeyDown) {
            app->dec_mode = (SigDecoderMode)((app->dec_mode + SigDecCount - 1u) % SigDecCount);
            app_reanalyze_all(app);
        } else if(
            ev->key == InputKeyRight &&
            (uint16_t)(app->diff_scroll + 8u) < app->diff.compared_bits) {
            app->diff_scroll = (uint16_t)(app->diff_scroll + 8u);
        } else if(ev->key == InputKeyLeft && app->diff_scroll >= 8u) {
            app->diff_scroll = (uint16_t)(app->diff_scroll - 8u);
        }
    }
}

/* ---- Main Entry Point ---- */

int32_t sigforge_app(void* p) {
    UNUSED(p);

    SigForgeApp* app = malloc(sizeof(SigForgeApp));
    if(!app) return -1;
    memset(app, 0, sizeof(*app));

    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->input_queue = furi_message_queue_alloc(16, sizeof(InputEvent));
    app->gui = furi_record_open(RECORD_GUI);
    app->notifications = furi_record_open(RECORD_NOTIFICATION);
    app->storage = furi_record_open(RECORD_STORAGE);

    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, app_draw_callback, app);
    view_port_input_callback_set(app->view_port, app_input_callback, app);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    app->screen = ScreenHub;
    app->hist_cursor = -1;
    app->running = true;

    /* Pre-load Demo Pair 0 so user can inspect immediately */
    app_load_demo_pair(app, 0u);

    InputEvent ev;
    while(app->running) {
        FuriStatus st = furi_message_queue_get(app->input_queue, &ev, 50u);

        furi_mutex_acquire(app->mutex, FuriWaitForever);

        if(st == FuriStatusOk) {
            if(app->screen == ScreenHub) {
                handle_hub_input(app, &ev);
            } else if(app->screen == ScreenBrowser) {
                handle_browser_input(app, &ev);
            } else if(app->screen == ScreenLiveIr) {
                if(ev.key == InputKeyBack &&
                   (ev.type == InputTypeShort || ev.type == InputTypeLong)) {
                    app_live_ir_stop(app);
                    app->screen = ScreenHub;
                }
            } else {
                handle_analysis_input(app, &ev);
            }
        }

        /* Check if a live IR capture burst has completed (>= 140ms quiet after >= 8 edges) */
        if(app->screen == ScreenLiveIr && app->ir_active) {
            uint16_t cnt = app->ir_pulse_count;
            uint32_t last = app->ir_last_edge_tick;
            if(cnt >= 8u && (furi_get_tick() - last) >= furi_ms_to_ticks(140u)) {
                app_live_ir_stop(app);
                if(cnt > SIG_MAX_PULSES) cnt = SIG_MAX_PULSES;
                for(uint16_t i = 0u; i < cnt; i++) {
                    app->ir_copy_buf[i] = app->ir_pulses[i];
                }
                uint8_t s = app->ir_target_slot;
                char lbl[24];
                snprintf(lbl, sizeof(lbl), "live_ir_%c", s ? 'B' : 'A');
                sig_load_live_ir(&app->slot[s], app->ir_copy_buf, cnt, lbl);
                app->active_slot = s;
                app->wave_cursor = 0u;
                app->zoom_idx = 4u;
                app_reanalyze_all(app);
                app_set_toast(app, "Live IR Captured!", 1800u);
                notification_message(app->notifications, &sequence_success);
                app->screen = ScreenWave;
            }
        }

        furi_mutex_release(app->mutex);
        view_port_update(app->view_port);
    }

    app_live_ir_stop(app);

    gui_remove_view_port(app->gui, app->view_port);
    view_port_free(app->view_port);
    furi_record_close(RECORD_STORAGE);
    furi_record_close(RECORD_NOTIFICATION);
    furi_record_close(RECORD_GUI);
    furi_message_queue_free(app->input_queue);
    furi_mutex_free(app->mutex);
    free(app);

    return 0;
}
