/*
 * Ryan Voice Trainer - ESP32-S3
 * Board: ZX2D80CE02S-2432 (Panlee) | 240x320 | FT6336G touch
 * Mic: INMP441 I2S (GPIO 10/11/12) | Piezo on GPIO 13
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "driver/i2s.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_random.h"

#include "qmsd_board.h"
#include "qmsd_utils.h"
#include "lvgl.h"

#define I2S_PORT        I2S_NUM_1
#define I2S_SCK         10
#define I2S_WS          11
#define I2S_SD          12
#define SAMPLE_RATE     16000
#define AUDIO_BUF_LEN   512
#define RB_SIZE         2048
#define YIN_HALF        (AUDIO_BUF_LEN / 2)
#define YIN_MIN_TAU     (SAMPLE_RATE / 800)
#define YIN_MAX_TAU     (YIN_HALF - 2)
#define YIN_THRESH      0.10f

#define SCR_W           240
#define SCR_H           320
#define TAB_H           28
#define SPEC_H          270          /* tall spectrogram */
#define UI_PERIOD_MS    80
#define NOTE_HIST_LEN   8

#define TRAIL_W         232
#define TRAIL_H         72
#define TRAIL_MIN       80
#define TRAIL_MAX       320

#define VOW_BOX         232          /* vowel plot is square, no scrolling */
#define VOW_DOT         6
#define VOW_F2_HI       2800.0f
#define VOW_F2_LO       400.0f
#define VOW_F1_LO       200.0f
#define VOW_F1_HI       1200.0f

#define HIST_LEN        60

static const char *TAG = "RYAN";

typedef struct {
    uint32_t bg, panel, text, muted, track, near, in, out, accent, grid;
    uint32_t spec_low, spec_mid, spec_high;
    uint32_t vowel_a, vowel_e, vowel_i, vowel_o, vowel_u;
    const char *name;
} theme_t;

/* two modes only: trans-flag dark, and a clean light */
static const theme_t themes[] = {
    {0x000000, 0x000000, 0xFFFFFF, 0x7E8AA2, 0x1C2230,
     0xF5A9C8, 0x5BE7E7, 0xFF4D8D, 0xF5A9C8, 0x232B3A,
     0x050508, 0xF5A9C8, 0x5BE7E7,
     0xFF4D8D, 0xF5A9C8, 0x5BE7E7, 0xF5A9C8, 0x5BE7E7, "DARK"},

    {0xF7F7FA, 0xFFFFFF, 0x14161C, 0x6B7280, 0xE3E5EA,
     0xC2185B, 0x00838F, 0xD32F2F, 0xC2185B, 0xD6D8DE,
     0xB9C6D8, 0xC2185B, 0x00838F,
     0xD32F2F, 0xC2185B, 0x00838F, 0xC2185B, 0x00838F, "LIGHT"},
};
#define THEME_COUNT 2

#define VIB_HIST_LEN    32
#define VIB_MIN_RATE    3.5f
#define VIB_MAX_RATE    8.0f
#define VIB_MIN_DEPTH   8.0f

typedef enum { REG_UNKNOWN = 0, REG_CHEST, REG_MIX, REG_HEAD, REG_FALSETTO, REG_WHISTLE } reg_t;
static const char *REG_NAMES[] = {"--", "Chest", "Mix", "Head", "Falsetto", "Whistle"};

typedef enum { EX_IDLE = 0, EX_COUNT_IN, EX_SING, EX_EVALUATE } ex_state_t;

static int cur = 0;
static int theme_changing = 0;

static float audio_rb[RB_SIZE];
static volatile int rb_wr = 0;
static SemaphoreHandle_t audio_sem;
static float a_pitch = 0.0f, a_rms = 0.0f, a_fft[AUDIO_BUF_LEN / 2];
static float a_f1 = 0, a_f2 = 0, a_f3 = 0, a_f4 = 0;
static float a_clarity = 0.0f, a_harmonicity = 0.0f;

static int g_lo = 180, g_hi = 220;
static int s_sum = 0, s_min = 9999, s_max = 0;
static uint32_t session_start_ms = 0;
static int64_t s_cnt = 0;
static int s_in = 0;
static int auto_range = 0;

static float vib_pitch_hist[VIB_HIST_LEN];
static int   vib_wr = 0, vib_fill = 0;
static float vib_rate_hz = 0.0f, vib_depth_ct = 0.0f;

static reg_t cur_reg = REG_UNKNOWN, reg_smooth = REG_UNKNOWN;
static int   reg_hold_frames = 0;

static ex_state_t ex_state = EX_IDLE;
static int   ex_subtimer = 0;
static float ex_siren_min = 9999.0f, ex_siren_max = 0.0f;
static float ex_siren_jit_accum = 0.0f;
static int   ex_siren_samples = 0;
static lv_timer_t *ex_timer = NULL;

static float note_hist[NOTE_HIST_LEN];
static int note_hist_idx = 0, note_hist_fill = 0;
static float cal_min_pitch = 9999.0f, cal_max_pitch = 0.0f;
static int cal_samples = 0, calibrating = 0;

static lv_obj_t *tabv, *t_train, *t_spec, *t_vowel, *t_warm, *t_set;
static lv_obj_t *hz_label, *note_label, *train_cents, *reg_lbl;
static lv_obj_t *conf_bar, *level_bar, *clarity_bar;
static lv_obj_t *trail, *trail_bg, *trail_band, *pos_bar, *stability_bar;
static lv_obj_t *target_band_label;
static lv_obj_t *hold_val, *best_val, *hold_bar;
static lv_obj_t *jit_lbl, *shm_lbl, *tilt_lbl, *onset_lbl, *vib_lbl;
static lv_obj_t *res_bar, *res_lbl, *hnr_bar, *hnr_lbl;
static lv_obj_t *spec_canvas, *spec_scale;
static lv_obj_t *sf1, *sf2, *sf3, *vf1l, *vf2l;
static lv_color_t *spec_fb = NULL;
static lv_obj_t *vowel_box, *vowel_cursor, *vowel_name_lbl;
static lv_obj_t *vowel_grid_h[4], *vowel_grid_v[4];


static lv_obj_t *ex_lbl_status, *ex_lbl_detail, *ex_lbl_score, *ex_bar, *ex_btn, *ex_btn_lbl;
static lv_obj_t *ex_countdown = NULL;
static int ex_elapsed = 0;
static const int EX_DURATIONS[] = {8, 15, 30};
static int ex_dur_idx = 0;
#define EX_SIREN_SECS (EX_DURATIONS[ex_dur_idx])
static lv_obj_t *theme_btn, *theme_btn_lbl, *cal_btn, *cal_status;
static lv_obj_t *v_avg, *v_min, *v_max, *v_in, *v_best, *v_time;
static lv_obj_t *hist_chart;
static lv_chart_series_t *hist_ser = NULL;
static lv_obj_t *toast_cont, *toast_lbl;
static lv_timer_t *toast_timer = NULL;

static float hold_ms = 0.0f, best_hold_ms = 0.0f;
static int band_lo_cache = -1, band_hi_cache = -1;

static float res_smooth = 0.0f, hnr_smooth = 0.0f;
static float jit_smooth = 0.0f, shm_smooth = 0.0f, tilt_smooth = 0.0f;
static int onset_flash = 0, was_voiced = 0;
static int cue_id = -1;
static uint8_t hist_buf[HIST_LEN];
static int hist_count = 0;

static const char *NN[] = {"C","C#","D","D#","E","F","F#","G","G#","A","A#","B"};

static void nvs_save_stats(void);
static void apply_theme(void);
static void update_target_band(void);
static void highlight_presets(void);
static void ex_start(void);
static void ex_stop(void);
static void ex_next_step_internal(void);
static void draw_spec_column(const float *fft_mag, int n_bins);
static void show_toast(const char *msg, uint32_t duration_ms);
static void style_label(lv_obj_t *obj, uint32_t c);

static const struct { int lo, hi; const char *lbl; } presets[4] = {
    { 85, 120, "85-120"}, {145, 175, "145-175"},
    {180, 220, "180-220"}, {220, 300, "220-300"},
};
static lv_obj_t *preset_btns[4] = {NULL, NULL, NULL, NULL};

/* ---------- helpers ---------- */
static void style_label(lv_obj_t *obj, uint32_t c) {
    if (!obj) return;
    lv_obj_set_style_text_color(obj, lv_color_hex(c), 0);
}

/* every button: flat, no shadow, and no pressed-state style.
   the pressed style made lv_obj_set_state allocate on every touch, which stalled LVGL. */
static void flatten_btn(lv_obj_t *b) {
    if (!b) return;
    lv_obj_remove_style(b, NULL, LV_STATE_PRESSED);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_set_style_shadow_opa(b, LV_OPA_TRANSP, 0);
    lv_obj_set_style_radius(b, 3, 0);
    lv_obj_set_style_border_width(b, 0, 0);
}

static void flat_bg(lv_obj_t *o, uint32_t col) {
    if (!o) return;
    lv_obj_set_style_bg_color(o, lv_color_hex(col), LV_PART_MAIN);
    lv_obj_set_style_bg_grad_dir(o, LV_GRAD_DIR_NONE, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, LV_PART_MAIN);
}

static void style_bar(lv_obj_t *bar, uint32_t track, uint32_t ind) {
    if (!bar) return;
    lv_obj_set_style_bg_color(bar, lv_color_hex(track), LV_PART_MAIN);
    lv_obj_set_style_bg_grad_dir(bar, LV_GRAD_DIR_NONE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(bar, lv_color_hex(ind), LV_PART_INDICATOR);
    lv_obj_set_style_bg_grad_dir(bar, LV_GRAD_DIR_NONE, LV_PART_INDICATOR);
    lv_obj_set_style_radius(bar, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(bar, 0, LV_PART_INDICATOR);
    lv_obj_set_style_shadow_width(bar, 0, LV_PART_MAIN);
}

static lv_obj_t *mk_bar(lv_obj_t *par, int x, int y, int w, int h) {
    lv_obj_t *b = lv_bar_create(par);
    lv_obj_set_size(b, w, h);
    lv_obj_align(b, LV_ALIGN_TOP_LEFT, x, y);
    lv_bar_set_range(b, 0, 100);
    lv_bar_set_value(b, 0, LV_ANIM_OFF);
    style_bar(b, themes[cur].track, themes[cur].accent);
    return b;
}

static lv_obj_t *mk_lbl(lv_obj_t *par, const char *txt, int x, int y, uint32_t col) {
    lv_obj_t *l = lv_label_create(par);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
    lv_obj_align(l, LV_ALIGN_TOP_LEFT, x, y);
    style_label(l, col);
    return l;
}

static void toast_hide_cb(lv_timer_t *t) {
    (void)t;
    if (toast_cont) lv_obj_add_flag(toast_cont, LV_OBJ_FLAG_HIDDEN);
    if (toast_timer) { lv_timer_del(toast_timer); toast_timer = NULL; }
}

static void show_toast(const char *msg, uint32_t duration_ms) {
    if (!toast_lbl || !toast_cont) return;
    lv_label_set_text(toast_lbl, msg);
    lv_obj_clear_flag(toast_cont, LV_OBJ_FLAG_HIDDEN);
    if (toast_timer) lv_timer_del(toast_timer);
    toast_timer = lv_timer_create(toast_hide_cb, duration_ms, NULL);
    toast_timer->repeat_count = 1;
}

static float median_note(float *arr, int n) {
    float tmp[NOTE_HIST_LEN];
    memcpy(tmp, arr, n * sizeof(float));
    for (int i = 0; i < n - 1; i++)
        for (int j = i + 1; j < n; j++)
            if (tmp[j] < tmp[i]) { float t = tmp[i]; tmp[i] = tmp[j]; tmp[j] = t; }
    return tmp[n / 2];
}

/* ---------- piezo ---------- */
#define BUZZ_GPIO   GPIO_NUM_13
#define BUZZ_TIMER  LEDC_TIMER_0
#define BUZZ_CH     LEDC_CHANNEL_0
#define BUZZ_MODE   LEDC_LOW_SPEED_MODE
static int tone_active = 0, tone_ticks = 0;

static void buzzer_init(void) {
    ledc_timer_config_t t = {
        .speed_mode = BUZZ_MODE, .timer_num = BUZZ_TIMER,
        .duty_resolution = LEDC_TIMER_10_BIT, .freq_hz = 440,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&t);
    ledc_channel_config_t c = {
        .gpio_num = BUZZ_GPIO, .speed_mode = BUZZ_MODE, .channel = BUZZ_CH,
        .timer_sel = BUZZ_TIMER, .duty = 0, .hpoint = 0,
    };
    ledc_channel_config(&c);
}

static void buzz_set(int hz, int on) {
    if (on && hz >= 50 && hz <= 5000) {
        ledc_set_freq(BUZZ_MODE, BUZZ_TIMER, (uint32_t)hz);
        ledc_set_duty(BUZZ_MODE, BUZZ_CH, 512);
    } else {
        ledc_set_duty(BUZZ_MODE, BUZZ_CH, 0);
    }
    ledc_update_duty(BUZZ_MODE, BUZZ_CH);
}

static void update_target_band(void) {
    if (!trail_band) return;
    if (g_lo == band_lo_cache && g_hi == band_hi_cache) return;
    band_lo_cache = g_lo; band_hi_cache = g_hi;
    int span = TRAIL_MAX - TRAIL_MIN;
    int hi = g_hi > TRAIL_MAX ? TRAIL_MAX : g_hi;
    int lo = g_lo < TRAIL_MIN ? TRAIL_MIN : g_lo;
    int top = TRAIL_H * (TRAIL_MAX - hi) / span;
    int h   = TRAIL_H * (hi - lo) / span;
    if (h < 3) h = 3;
    if (top < 0) top = 0;
    if (top + h > TRAIL_H) h = TRAIL_H - top;
    lv_obj_set_size(trail_band, TRAIL_W, h);
    lv_obj_set_pos(trail_band, 0, top);       /* child of trail_bg */

    /* edge line update removed */
}

static void highlight_presets(void) {
    for (int i = 0; i < 4; i++) {
        if (!preset_btns[i]) continue;
        int on = (presets[i].lo == g_lo && presets[i].hi == g_hi);
        lv_obj_set_style_bg_color(preset_btns[i],
            lv_color_hex(on ? themes[cur].accent : themes[cur].panel), 0);
        lv_obj_set_style_border_width(preset_btns[i], 1, 0);
        lv_obj_set_style_border_color(preset_btns[i],
            lv_color_hex(on ? themes[cur].accent : themes[cur].track), 0);
        lv_obj_t *l = lv_obj_get_child(preset_btns[i], 0);
        if (l) style_label(l, on ? themes[cur].bg : themes[cur].text);
    }
}
static void update_vibrato(float pitch) {
    vib_pitch_hist[vib_wr] = pitch;
    vib_wr = (vib_wr + 1) % VIB_HIST_LEN;
    if (vib_fill < VIB_HIST_LEN) vib_fill++;

    if (vib_fill < 16) {
        vib_rate_hz = 0.0f;
        vib_depth_ct = 0.0f;
        return;
    }

    int n = vib_fill;
    float avg = 0.0f;
    for (int i = 0; i < n; i++) avg += vib_pitch_hist[i];
    avg /= n;

    float d[VIB_HIST_LEN];
    for (int i = 0; i < n; i++) d[i] = vib_pitch_hist[i] - avg;

    float best_corr = -1.0f;
    int best_lag = 0;
    for (int lag = 3; lag <= n / 2; lag++) {
        float num = 0.0f, den = 0.0f;
        for (int i = 0; i < n - lag; i++) {
            num += d[i] * d[i + lag];
            den += d[i] * d[i];
        }
        if (den > 0.0f) {
            float corr = num / den;
            if (corr > best_corr) {
                best_corr = corr;
                best_lag = lag;
            }
        }
    }

    if (best_corr < 0.35f) {
        vib_rate_hz = 0.0f;
        vib_depth_ct = 0.0f;
        return;
    }

    float dt = (float)UI_PERIOD_MS / 1000.0f;
    vib_rate_hz = 1.0f / (best_lag * dt);

    if (vib_rate_hz < VIB_MIN_RATE || vib_rate_hz > VIB_MAX_RATE) {
        vib_rate_hz = 0.0f;
        vib_depth_ct = 0.0f;
        return;
    }

    float max_d = 0.0f, min_d = 0.0f;
    for (int i = 0; i < n; i++) {
        if (d[i] > max_d) max_d = d[i];
        if (d[i] < min_d) min_d = d[i];
    }
    float up_ct   = (avg > 0.0f) ? 1200.0f * log2f((avg + max_d) / avg) : 0.0f;
    float down_ct = (avg > 0.0f) ? 1200.0f * log2f((avg + min_d) / avg) : 0.0f;
    vib_depth_ct = (fabsf(up_ct) + fabsf(down_ct)) / 2.0f;

    if (vib_depth_ct < VIB_MIN_DEPTH || vib_depth_ct > 120.0f) {
        vib_rate_hz = 0.0f;
        vib_depth_ct = 0.0f;
    }
}

static reg_t detect_register(float pitch, float f1, float harmonicity, float tilt_db) {
    (void)f1;
    if (pitch < 60.0f) return REG_UNKNOWN;
    if (pitch > 900.0f && harmonicity < 0.35f) return REG_WHISTLE;
    if (pitch > 550.0f && tilt_db > -2.5f) return REG_FALSETTO;
    if (pitch > 700.0f && harmonicity < 0.5f) return REG_FALSETTO;
    if (pitch > 350.0f && (tilt_db > -4.0f)) return REG_HEAD;
    if (pitch >= 180.0f && pitch < 400.0f &&
        tilt_db >= -8.0f && tilt_db <= -2.0f) return REG_MIX;
    if (pitch < 200.0f && tilt_db < -6.0f) return REG_CHEST;
    if (pitch < 160.0f) return REG_CHEST;
    if (pitch < 350.0f) return REG_MIX;
    if (pitch < 550.0f) return REG_HEAD;
    return REG_FALSETTO;
}

/* -------- I2S / Audio -------- */
static int inmp441_init(void) {
    i2s_config_t cfg = {
        .mode = I2S_MODE_MASTER | I2S_MODE_RX,
        .sample_rate = SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
        .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = 8,
        .dma_buf_len = 512,
        .use_apll = false,
    };
    i2s_pin_config_t pins = {
        .bck_io_num = I2S_SCK,
        .ws_io_num = I2S_WS,
        .data_out_num = I2S_PIN_NO_CHANGE,
        .data_in_num = I2S_SD,
    };
    esp_err_t e = i2s_driver_install(I2S_PORT, &cfg, 0, NULL);
    if (e != ESP_OK) { ESP_LOGE(TAG, "i2s_driver_install failed: 0x%x", (int)e); return 0; }
    e = i2s_set_pin(I2S_PORT, &pins);
    if (e != ESP_OK) { ESP_LOGE(TAG, "i2s_set_pin failed: 0x%x", (int)e); return 0; }
    i2s_set_clk(I2S_PORT, SAMPLE_RATE, I2S_BITS_PER_SAMPLE_32BIT, I2S_CHANNEL_MONO);
    ESP_LOGI(TAG, "INMP441 ready");
    return 1;
}

static float yin_pitch(const float *buf, float *out_clarity, float *out_harm) {
    static float diff[YIN_HALF];
    static float cmndf[YIN_HALF];
    int tau, i;
    for (tau = 0; tau < YIN_HALF; tau++) {
        float s = 0.0f;
        for (i = 0; i < YIN_HALF; i++) {
            float d = buf[i] - buf[i + tau];
            s += d * d;
        }
        diff[tau] = s;
    }
    cmndf[0] = 1.0f;
    float running = 0.0f;
    for (tau = 1; tau < YIN_HALF; tau++) {
        running += diff[tau];
        cmndf[tau] = (running > 0.0f) ? (diff[tau] * tau / running) : 1.0f;
    }
    int best = -1;
    for (tau = YIN_MIN_TAU; tau < YIN_MAX_TAU; tau++) {
        if (cmndf[tau] < YIN_THRESH) {
            while (tau + 1 < YIN_MAX_TAU && cmndf[tau + 1] < cmndf[tau]) tau++;
            best = tau;
            break;
        }
    }
    if (best < 0) {
        *out_clarity = 0.0f;
        *out_harm = 0.0f;
        return 0.0f;
    }
    float y1 = cmndf[best - 1];
    float y2 = cmndf[best];
    float y3 = cmndf[best + 1];
    float denom = 2.0f * (2.0f * y2 - y1 - y3);
    float p = (denom != 0.0f) ? (y3 - y1) / denom : 0.0f;
    float period = best + p;
    float pitch = SAMPLE_RATE / period;
    *out_clarity = 1.0f - y2;
    if (*out_clarity < 0.0f) *out_clarity = 0.0f;
    if (*out_clarity > 1.0f) *out_clarity = 1.0f;
    int i_fund = (int)(SAMPLE_RATE / pitch);
    int i_harm = (int)(SAMPLE_RATE / (pitch * 2.0f));
    if (i_fund < 1) i_fund = 1;
    if (i_fund >= YIN_HALF) i_fund = YIN_HALF - 1;
    if (i_harm < 1) i_harm = 1;
    if (i_harm >= YIN_HALF) i_harm = YIN_HALF - 1;
    float fund = diff[i_fund];
    float harm2 = diff[i_harm];
    *out_harm = (fund > 0.0f && harm2 > 0.0f) ? (fund / harm2) : 0.0f;
    if (*out_harm > 1.0f) *out_harm = 1.0f;
    return pitch;
}

static void fft(float *re, float *im, int n) {
    int i, j, k, m;
    for (i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float tr = re[i]; re[i] = re[j]; re[j] = tr;
            float ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    for (m = 2; m <= n; m <<= 1) {
        float wm_re = cosf(-2.0f * M_PI / m);
        float wm_im = sinf(-2.0f * M_PI / m);
        for (k = 0; k < n; k += m) {
            float w_re = 1.0f, w_im = 0.0f;
            for (j = 0; j < m / 2; j++) {
                int u = k + j;
                int v = k + j + m / 2;
                float t_re = w_re * re[v] - w_im * im[v];
                float t_im = w_re * im[v] + w_im * re[v];
                re[v] = re[u] - t_re;
                im[v] = im[u] - t_im;
                re[u] += t_re;
                im[u] += t_im;
                float nw_re = w_re * wm_re - w_im * wm_im;
                w_im = w_re * wm_im + w_im * wm_re;
                w_re = nw_re;
            }
        }
    }
}

static void spectro_fft(const float *in, float *mag_out, int n) {
    static float re[512];
    static float im[512];
    int i;
    for (i = 0; i < n; i++) {
        float w = 0.5f * (1.0f - cosf(2.0f * M_PI * i / (n - 1)));
        re[i] = in[i] * w;
        im[i] = 0.0f;
    }
    fft(re, im, n);
    for (i = 0; i < n / 2; i++) {
        mag_out[i] = sqrtf(re[i] * re[i] + im[i] * im[i]);
    }
}



static int demo_mode = 0;

static void demo_task(void *pv) {
    (void)pv;
    float ph = 0.0f;
    uint32_t rng = 12345;
    uint32_t frames = 0;
    ESP_LOGI(TAG, "DEMO MODE - simulated audio");
    while (1) {
        ph += 0.05f;
        rng = rng * 1664525u + 1013904223u;
        float noise = (float)((rng >> 16) & 0xff) / 255.0f - 0.5f;

        a_pitch = 193.0f + 42.0f * sinf(ph) + 14.0f * sinf(ph * 0.37f) + noise * 6.0f;
        if (a_pitch < 120.0f) a_pitch = 120.0f;
        if (a_pitch > 280.0f) a_pitch = 280.0f;
        a_clarity = 0.75f + 0.20f * sinf(ph * 0.9f) + noise * 0.05f;
        if (a_clarity < 0.0f) a_clarity = 0.0f;
        if (a_clarity > 1.0f) a_clarity = 1.0f;
        a_harmonicity = 0.6f + 0.3f * sinf(ph * 0.6f);
        a_rms = 0.12f + 0.08f * sinf(ph * 1.3f) + noise * 0.02f;
        if (a_rms < 0.0f) a_rms = 0.0f;
        a_f1 = 620.0f + 120.0f * sinf(ph * 0.5f) + noise * 25.0f;
        a_f2 = 1550.0f + 250.0f * sinf(ph * 0.7f + 1.0f) + noise * 35.0f;
        a_f3 = 2600.0f + 200.0f * sinf(ph * 0.4f + 2.0f);
        a_f4 = 3400.0f;

        for (int i = 0; i < AUDIO_BUF_LEN / 2; i++) {
            float freq = (float)i * (float)SAMPLE_RATE / (float)AUDIO_BUF_LEN;
            float env = 0.25f
                      + 0.70f * expf(-powf((freq - a_f1) / 200.0f, 2.0f))
                      + 0.55f * expf(-powf((freq - a_f2) / 300.0f, 2.0f))
                      + 0.30f * expf(-powf((freq - a_f3) / 350.0f, 2.0f));
            float v = 0.0f;
            for (int k = 1; k <= 6; k++) {
                float hf = a_pitch * (float)k;
                float d = (freq - hf) / 45.0f;
                if (d > -4.0f && d < 4.0f) v += expf(-d * d) / (0.5f + 0.4f * (float)k);
            }
            a_fft[i] = v * env * 40.0f;
        }

        if (++frames % 25 == 0) {
            ESP_LOGI(TAG, "demo pitch=%d", (int)a_pitch);
        }
        xSemaphoreGive(audio_sem);
        vTaskDelay(pdMS_TO_TICKS(40));
    }
}

static void audio_task(void *pv) {
    (void)pv;
    static int32_t raw[AUDIO_BUF_LEN];
    static float frame[AUDIO_BUF_LEN];
    size_t bytes_rd;
    uint32_t frames = 0;
    int dsp_tick = 0;
    if (!inmp441_init()) {
        ESP_LOGE(TAG, "audio disabled");
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "audio task alive");
    while (1) {
        esp_err_t err = i2s_read(I2S_PORT, raw, sizeof(raw), &bytes_rd, pdMS_TO_TICKS(200));
        if (err != ESP_OK || bytes_rd < sizeof(raw)) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        float sum_sq = 0.0f;
        for (int i = 0; i < AUDIO_BUF_LEN; i++) {
            frame[i] = raw[i] / 2147483648.0f;
            sum_sq += frame[i] * frame[i];
        }
        a_rms = sqrtf(sum_sq / AUDIO_BUF_LEN);
        const float GATE = 0.0005f;
        if (a_rms > GATE && !tone_active) {
            a_pitch = yin_pitch(frame, &a_clarity, &a_harmonicity);
            spectro_fft(frame, a_fft, AUDIO_BUF_LEN);
            if ((dsp_tick++ & 1) == 0 && a_pitch > 50.0f) {
                /* formants from smoothed FFT peaks */
                float bin_hz = (float)SAMPLE_RATE / AUDIO_BUF_LEN;
                int nb = AUDIO_BUF_LEN / 2;
                static float sm[256], tmp[256];
                memcpy(tmp, a_fft, nb * sizeof(float));
                for (int pass = 0; pass < 3; pass++) {
                    for (int i = 3; i < nb - 3; i++) {
                        float s7 = 0.0f;
                        for (int k = -3; k <= 3; k++) s7 += tmp[i + k];
                        sm[i] = s7 / 7.0f;
                    }
                    for (int i = 0; i < 3; i++) sm[i] = tmp[i];
                    for (int i = nb-3; i < nb; i++) sm[i] = tmp[i];
                    memcpy(tmp, sm, nb * sizeof(float));
                }
                float forms[4] = {0,0,0,0};
                int nf = 0, last_pk = 0;
                int mn = (int)(150.0f / bin_hz);
                int mx = (int)(4500.0f / bin_hz);
                if (mx > nb) mx = nb;
                int sep = (int)(200.0f / bin_hz);
                for (int i = mn + 1; i < mx - 1 && nf < 4; i++) {
                    if (sm[i] > sm[i-1] && sm[i] > sm[i+1] &&
                        sm[i] > 0.02f * sm[mn] &&
                        (nf == 0 || i - last_pk >= sep)) {
                        float y1=sm[i-1], y2=sm[i], y3=sm[i+1];
                        float d2 = 2.0f*y2 - y1 - y3;
                        float d = (d2 > 0.001f) ? (y3-y1)/(2.0f*d2) : 0.0f;
                        forms[nf++] = ((float)i + d) * bin_hz;
                        last_pk = i;
                    }
                }
                a_f1 = forms[0]; a_f2 = forms[1];
                a_f3 = forms[2]; a_f4 = forms[3];
            }
        } else {
            a_pitch = 0;
            a_clarity = 0;
            a_harmonicity = 0;
        }
        for (int i = 0; i < AUDIO_BUF_LEN; i++) {
            audio_rb[rb_wr] = frame[i];
            rb_wr = (rb_wr + 1) % RB_SIZE;
        }
        if (++frames % 25 == 0) {
            ESP_LOGI(TAG, "pitch=%d rms=%d f1=%d f2=%d",
                     (int)a_pitch, (int)(a_rms*10000), (int)a_f1, (int)a_f2);
        }
        xSemaphoreGive(audio_sem);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

/* -------- Spectrogram -------- */
static lv_color_t heat(float t) {
    theme_t th = themes[cur];
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    lv_color_t c_bg = lv_color_hex(th.bg);
    lv_color_t c_low = lv_color_hex(th.spec_low);
    lv_color_t c_mid = lv_color_hex(th.spec_mid);
    lv_color_t c_high = lv_color_hex(th.spec_high);
    if (t < 0.30f) return lv_color_mix(c_low, c_bg, (uint8_t)(t / 0.30f * 255.0f));
    if (t < 0.65f) return lv_color_mix(c_mid, c_low, (uint8_t)((t - 0.30f) / 0.35f * 255.0f));
    return lv_color_mix(c_high, c_mid, (uint8_t)((t - 0.65f) / 0.35f * 255.0f));
}

static void shift_spec_left(void) {
    if (!spec_fb) return;
    for (int y = 0; y < SPEC_H; y++) {
        memmove(&spec_fb[y * SCR_W], &spec_fb[y * SCR_W + 1],
                (SCR_W - 1) * sizeof(lv_color_t));
    }
}

static void draw_spec_column(const float *fft_mag, int n_bins) {
    (void)n_bins;
    if (!spec_fb) return;
    shift_spec_left();
    const int xr = SCR_W - 1;
    float max_hz_display = 8000.0f;
    float bin_hz = (float)SAMPLE_RATE / AUDIO_BUF_LEN;
    int max_bin = (int)(max_hz_display / bin_hz);
    if (max_bin > AUDIO_BUF_LEN / 2) max_bin = AUDIO_BUF_LEN / 2;
    float max_mag = 0.0001f;
    for (int i = 2; i < max_bin; i++) {
        if (fft_mag[i] > max_mag) max_mag = fft_mag[i];
    }
    for (int y = 0; y < SPEC_H; y++) {
        float f = (float)(SPEC_H - 1 - y) * max_hz_display / (float)SPEC_H;
        int b = (int)(f / bin_hz);
        if (b < 2) b = 2;
        if (b >= max_bin) b = max_bin - 1;
        float t = fft_mag[b] / max_mag;
        t = powf(t, 0.35f);
        spec_fb[y * SCR_W + xr] = heat(t);
    }
    theme_t th = themes[cur];
    if (a_pitch > 50.0f && a_pitch < max_hz_display) {
        int fy = SPEC_H - 1 - (int)(a_pitch * SPEC_H / max_hz_display);
        if (fy >= 0 && fy < SPEC_H) {
            spec_fb[fy * SCR_W + xr] = lv_color_white();
            if (xr > 0) spec_fb[fy * SCR_W + xr - 1] = lv_color_white();
        }
    }
    if (a_f1 > 0 && a_f1 < max_hz_display) {
        int fy = SPEC_H - 1 - (int)(a_f1 * SPEC_H / max_hz_display);
        if (fy >= 0 && fy < SPEC_H) {
            spec_fb[fy * SCR_W + xr] = lv_color_hex(th.vowel_a);
            if (xr > 0) spec_fb[fy * SCR_W + xr - 1] = lv_color_hex(th.vowel_a);
        }
    }
    if (a_f2 > 0 && a_f2 < max_hz_display) {
        int fy = SPEC_H - 1 - (int)(a_f2 * SPEC_H / max_hz_display);
        if (fy >= 0 && fy < SPEC_H) {
            spec_fb[fy * SCR_W + xr] = lv_color_hex(th.vowel_e);
            if (xr > 0) spec_fb[fy * SCR_W + xr - 1] = lv_color_hex(th.vowel_e);
        }
    }
}

/* -------- NVS -------- */
static void nvs_load_stats(void) {
    nvs_handle_t h;
    if (nvs_open("voice_app", NVS_READONLY, &h) != ESP_OK) return;
    int32_t tmp;
    int64_t tmp64;
    if (nvs_get_i32(h, "g_lo", &tmp) == ESP_OK) g_lo = tmp;
    if (nvs_get_i32(h, "g_hi", &tmp) == ESP_OK) g_hi = tmp;
    /* auto_range removed */
    if (nvs_get_i32(h, "theme", &tmp) == ESP_OK) cur = tmp % THEME_COUNT;
    if (nvs_get_i64(h, "s_sum", &tmp64) == ESP_OK) s_sum = (int)tmp64;
    if (nvs_get_i64(h, "s_cnt", &tmp64) == ESP_OK) s_cnt = tmp64;
    if (nvs_get_i32(h, "s_in", &tmp) == ESP_OK) s_in = tmp;
    if (nvs_get_i32(h, "s_min", &tmp) == ESP_OK) s_min = tmp;
    if (nvs_get_i32(h, "s_max", &tmp) == ESP_OK) s_max = tmp;
    nvs_close(h);
}

static void nvs_save_stats(void) {
    nvs_handle_t h;
    if (nvs_open("voice_app", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "g_lo", g_lo);
    nvs_set_i32(h, "g_hi", g_hi);
    /* auto_range removed */
    nvs_set_i32(h, "theme", cur);
    nvs_set_i64(h, "s_sum", (int64_t)s_sum);
    nvs_set_i64(h, "s_cnt", s_cnt);
    nvs_set_i32(h, "s_in", s_in);
    nvs_set_i32(h, "s_min", s_min);
    nvs_set_i32(h, "s_max", s_max);
    nvs_commit(h);
    nvs_close(h);
}


/* ---------- theme ---------- */
static void apply_theme(void) {
    theme_t th = themes[cur];

    if (tabv) {
        lv_obj_set_style_bg_color(tabv, lv_color_hex(th.bg), 0);
        lv_obj_set_style_shadow_width(tabv, 0, 0);
        lv_obj_set_style_border_width(tabv, 0, 0);

        lv_obj_t *tb = lv_tabview_get_tab_btns(tabv);
        lv_obj_set_style_bg_color(tb, lv_color_hex(th.bg), 0);
        lv_obj_set_style_bg_opa(tb, LV_OPA_COVER, 0);
        lv_obj_set_style_shadow_width(tb, 0, 0);
        lv_obj_set_style_border_width(tb, 0, 0);
        lv_obj_set_style_text_color(tb, lv_color_hex(th.muted), 0);

        /* unselected: nothing but text */
        lv_obj_set_style_bg_opa(tb, LV_OPA_TRANSP, LV_PART_ITEMS);
        lv_obj_set_style_border_width(tb, 0, LV_PART_ITEMS);
        lv_obj_set_style_shadow_width(tb, 0, LV_PART_ITEMS);

        /* selected: underline only, no fill */
        lv_obj_set_style_bg_opa(tb, LV_OPA_TRANSP, LV_PART_ITEMS | LV_STATE_CHECKED);
        lv_obj_set_style_text_color(tb, lv_color_hex(th.accent),
                                    LV_PART_ITEMS | LV_STATE_CHECKED);
        lv_obj_set_style_border_width(tb, 1, LV_PART_ITEMS | LV_STATE_CHECKED);
        lv_obj_set_style_border_side(tb, LV_BORDER_SIDE_BOTTOM,
                                     LV_PART_ITEMS | LV_STATE_CHECKED);
        lv_obj_set_style_border_color(tb, lv_color_hex(th.accent),
                                      LV_PART_ITEMS | LV_STATE_CHECKED);
        lv_obj_set_style_shadow_width(tb, 0, LV_PART_ITEMS | LV_STATE_CHECKED);
    }

    lv_obj_t *pages[5] = {t_train, t_spec, t_vowel, t_warm, t_set};
    for (int i = 0; i < 5; i++) {
        if (!pages[i]) continue;
        lv_obj_set_style_bg_color(pages[i], lv_color_hex(th.bg), 0);
        lv_obj_set_style_bg_opa(pages[i], LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(pages[i], 0, 0);
        if (theme_changing) {
            lv_obj_set_style_bg_opa(pages[i], LV_OPA_50, 0);
        }
    }

    style_label(hz_label, th.text);
    style_label(note_label, th.accent);
    style_label(train_cents, th.muted);
    style_label(target_band_label, th.muted);
    style_label(sf1, th.text);
    style_label(sf2, th.text);
    style_label(sf3, th.text);
    style_label(vf1l, th.text);
    style_label(vf2l, th.text);
    style_label(ex_lbl_status, th.text);
    style_label(ex_lbl_detail, th.muted);
    style_label(ex_lbl_score, th.accent);
    style_label(cal_status, th.muted);
    style_label(toast_lbl, th.text);
    style_label(res_lbl, th.text);
    style_label(hnr_lbl, th.text);
    style_label(hold_val, th.text);
    style_label(best_val, th.text);
    style_label(jit_lbl, th.muted);
    style_label(shm_lbl, th.muted);
    style_label(tilt_lbl, th.muted);
    style_label(vib_lbl, th.muted);
    style_label(v_avg, th.text);
    /* v_min/v_max removed */
    style_label(v_in, th.text);
    style_label(v_best, th.text);
    if (theme_btn_lbl) style_label(theme_btn_lbl, th.text);

    style_bar(conf_bar, th.track, th.near);
    style_bar(level_bar, th.track, th.accent);
    style_bar(clarity_bar, th.track, th.in);
    style_bar(pos_bar, th.track, th.accent);
    style_bar(stability_bar, th.track, th.in);
    style_bar(res_bar, th.track, th.accent);
    style_bar(hnr_bar, th.track, th.in);
    if (hold_bar) style_bar(hold_bar, th.track, th.in);
    style_bar(ex_bar, th.track, th.accent);

    if (trail) lv_obj_set_style_line_color(trail, lv_color_hex(th.text), LV_PART_ITEMS);
    if (trail_bg) flat_bg(trail_bg, th.panel);
    if (trail_band) lv_obj_set_style_bg_color(trail_band, lv_color_hex(th.in), 0);

    if (vowel_box) {
        flat_bg(vowel_box, th.panel);
        lv_obj_set_style_border_color(vowel_box, lv_color_hex(th.grid), 0);
        lv_obj_set_style_border_width(vowel_box, 1, 0);
    }
    if (vowel_cursor) lv_obj_set_style_bg_color(vowel_cursor, lv_color_hex(th.out), 0);
    if (vowel_name_lbl) style_label(vowel_name_lbl, th.accent);
    for (int i = 0; i < 4; i++) {
        if (vowel_grid_h[i]) lv_obj_set_style_bg_color(vowel_grid_h[i], lv_color_hex(th.grid), 0);
        if (vowel_grid_v[i]) lv_obj_set_style_bg_color(vowel_grid_v[i], lv_color_hex(th.grid), 0);
    }
    /* vowel axis labels are local static in build_vowel_tab - not themed dynamically */

    if (hist_chart) {
        flat_bg(hist_chart, th.panel);
        if (hist_ser) lv_chart_set_series_color(hist_chart, hist_ser, lv_color_hex(th.accent));
    }
    if (spec_canvas) lv_obj_set_style_bg_color(spec_canvas, lv_color_hex(th.bg), 0);
    if (toast_cont) lv_obj_set_style_bg_color(toast_cont, lv_color_hex(th.panel), 0);
    if (theme_btn) lv_obj_set_style_bg_color(theme_btn, lv_color_hex(th.panel), 0);
    if (ex_btn) lv_obj_set_style_bg_color(ex_btn, lv_color_hex(th.accent), 0);
    if (ex_btn_lbl) style_label(ex_btn_lbl, th.bg);
    if (cal_btn) lv_obj_set_style_bg_color(cal_btn, lv_color_hex(th.accent), 0);
    highlight_presets();
}

/* ---------- warmup engine (siren only) ---------- */
static void ex_set_status(const char *s) {
    if (ex_lbl_status) lv_label_set_text(ex_lbl_status, s);
}

static void ex_timer_cb(lv_timer_t *t) { (void)t; ex_next_step_internal(); }

static void ex_start(void) {
    if (ex_state != EX_IDLE) { ex_stop(); return; }
    ex_state = EX_COUNT_IN;
    ex_subtimer = 3;
    ex_siren_min = 9999.0f; ex_siren_max = 0.0f;
    ex_elapsed = 0;
    ex_siren_jit_accum = 0.0f; ex_siren_samples = 0;
    if (ex_lbl_detail) lv_label_set_text(ex_lbl_detail, "");
    if (ex_btn_lbl) lv_label_set_text_static(ex_btn_lbl, "STOP");
    ex_set_status("Ready...");
    if (ex_timer) lv_timer_del(ex_timer);
    ex_timer = lv_timer_create(ex_timer_cb, 800, NULL);
    ex_timer->repeat_count = 1;
}

static void ex_stop(void) {
    ex_state = EX_IDLE;
    buzz_set(0, 0); tone_active = 0;
    if (ex_timer) { lv_timer_del(ex_timer); ex_timer = NULL; }
    ex_set_status("Ready");
    if (ex_bar) lv_bar_set_value(ex_bar, 0, LV_ANIM_OFF);
    if (ex_btn_lbl) lv_label_set_text_static(ex_btn_lbl, "START");
    if (ex_countdown) lv_label_set_text_static(ex_countdown, "");
}

static void ex_next_step_internal(void) {
    switch (ex_state) {
    case EX_COUNT_IN:
        if (ex_subtimer > 0) {
            char buf[16];
            snprintf(buf, sizeof(buf), "%d...", ex_subtimer);
            ex_set_status(buf);
            ex_subtimer--;
            if (ex_timer) lv_timer_del(ex_timer);
            ex_timer = lv_timer_create(ex_timer_cb, 800, NULL);
            ex_timer->repeat_count = 1;
        } else {
            ex_state = EX_SING;
            ex_set_status("Glide up and down");
            buzz_set(g_lo, 1); tone_active = 1; tone_ticks = 400 / UI_PERIOD_MS;
            if (ex_timer) lv_timer_del(ex_timer);
            ex_timer = lv_timer_create(ex_timer_cb, EX_SIREN_SECS * 1000, NULL);
            ex_timer->repeat_count = 1;
        }
        break;

    case EX_SING:
        ex_state = EX_EVALUATE;
        ex_next_step_internal();
        break;

    case EX_EVALUATE: {
        int cov = 0;
        if (ex_siren_max > ex_siren_min && g_hi > g_lo)
            cov = (int)((ex_siren_max - ex_siren_min) * 100.0f / (g_hi - g_lo));
        int jit10 = (ex_siren_samples > 0)
                  ? (int)(ex_siren_jit_accum * 10.0f / ex_siren_samples) : 0;
        if (ex_lbl_detail)
            lv_label_set_text_fmt(ex_lbl_detail, "range %d%%   jitter %d.%d%%",
                                  cov, jit10 / 10, jit10 % 10);
        if (ex_lbl_score)
            lv_label_set_text_fmt(ex_lbl_score, "%d", cov);
        show_toast(cov > 60 ? "Good range" : "Try a wider glide", 2000);
        ex_stop();
        break;
    }
    default: break;
    }
}

/* ---------- callbacks ---------- */
static void preset_cb(lv_event_t *e) {
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    if (i < 0 || i > 3) return;
    g_lo = presets[i].lo; g_hi = presets[i].hi;
    update_target_band();
    highlight_presets();
    show_toast(presets[i].lbl, 1200);
}

static void theme_change_cb(lv_event_t *e) {
    (void)e;
    cur = (cur + 1) % THEME_COUNT;
    if (theme_btn_lbl) lv_label_set_text(theme_btn_lbl, themes[cur].name);
    theme_changing = 1;
    apply_theme();
    session_start_ms = lv_tick_get();
    theme_changing = 0;
    nvs_save_stats();
}

/* auto_range removed - caused freezes */

static void calibrate_cb(lv_event_t *e) {
    (void)e;
    calibrating = 1;
    cal_min_pitch = 9999.0f; cal_max_pitch = 0.0f; cal_samples = 0;
    if (cal_status) lv_label_set_text(cal_status, "Calibrating...");
    show_toast("Calibration started", 2000);
}

static void reset_cb(lv_event_t *e) {
    (void)e;
    s_sum = 0; s_cnt = 0; s_in = 0; s_min = 9999; s_max = 0;
    best_hold_ms = 0.0f;
    show_toast("Reset", 1500);
}

static void csv_export_cb(lv_event_t *e) {
    (void)e;
    printf("\r\n--- RYAN SESSION CSV ---\r\n");
    printf("metric,value\r\n");
    printf("avg_hz,%d\r\n", s_cnt ? (int)(s_sum / s_cnt) : 0);
    printf("min_hz,%d\r\n", s_min);
    printf("max_hz,%d\r\n", s_max);
    printf("target_lo,%d\r\n", g_lo);
    printf("target_hi,%d\r\n", g_hi);
    printf("in_target_pct,%d\r\n", s_cnt ? (int)(s_in * 100 / s_cnt) : 0);
    printf("best_hold_s,%.1f\r\n", best_hold_ms / 1000.0f);
    printf("sec,hz\r\n");
    for (int i = 0; i < hist_count && i < HIST_LEN; i++)
        printf("%d,%d\r\n", i, hist_buf[i] * 4);
    printf("--- END CSV ---\r\n");
    show_toast("CSV sent to serial", 2000);
}

static void ex_dur_cb(lv_event_t *e) {
    (void)e;
    ex_dur_idx = (ex_dur_idx + 1) % 3;
    lv_obj_t *btn = lv_event_get_target(e);
    lv_obj_t *lbl = lv_obj_get_child(btn, 0);
    if (lbl) lv_label_set_text_fmt(lbl, "%ds", EX_DURATIONS[ex_dur_idx]);
}

static void ex_btn_cb(lv_event_t *e) { (void)e; ex_start(); }

/* ---------- TRAIN ----------
   rows are 16px apart; nothing overlaps, ends at y=276 of 288 usable */
static void build_train_tab(void) {
    theme_t th = themes[cur];

    hz_label    = mk_lbl(t_train, "--- Hz", 2, 0, th.text);
    lv_obj_set_width(hz_label, 70);
    lv_obj_set_style_text_align(hz_label, LV_TEXT_ALIGN_RIGHT, 0);
    note_label  = lv_label_create(t_train);
    lv_label_set_text(note_label, "--");
    lv_obj_set_style_text_font(note_label, &lv_font_montserrat_14, 0);
    lv_obj_align(note_label, LV_ALIGN_TOP_MID, 0, 0);
    style_label(note_label, th.accent);
    reg_lbl = lv_label_create(t_train);
    lv_label_set_text_static(reg_lbl, "--");
    lv_obj_set_style_text_font(reg_lbl, &lv_font_montserrat_14, 0);
    lv_obj_align(reg_lbl, LV_ALIGN_TOP_RIGHT, -2, 0);
    style_label(reg_lbl, th.muted);

    train_cents = mk_lbl(t_train, "+0 ct", 130, 0, th.text);
    lv_obj_set_width(train_cents, 50);
    lv_obj_set_style_text_align(train_cents, LV_TEXT_ALIGN_RIGHT, 0);
    target_band_label = lv_label_create(t_train);
    lv_label_set_text(target_band_label, "180-220");
    lv_obj_set_style_text_font(target_band_label, &lv_font_montserrat_14, 0);
    lv_obj_align(target_band_label, LV_ALIGN_TOP_RIGHT, -2, 17);
    style_label(target_band_label, th.muted);

    mk_lbl(t_train, "CONF", 2, 35, th.muted);
    conf_bar    = mk_bar(t_train, 44, 41, 188, 2);
    mk_lbl(t_train, "LVL",  2, 51, th.muted);
    level_bar   = mk_bar(t_train, 44, 57, 188, 2);
    mk_lbl(t_train, "CLR",  2, 67, th.muted);
    clarity_bar = mk_bar(t_train, 44, 73, 188, 2);
    style_bar(clarity_bar, th.track, th.in);

    trail_bg = lv_obj_create(t_train);
    lv_obj_set_size(trail_bg, TRAIL_W, TRAIL_H);
    lv_obj_align(trail_bg, LV_ALIGN_TOP_LEFT, 2, 86);
    flat_bg(trail_bg, th.panel);
    lv_obj_set_style_border_width(trail_bg, 0, 0);
    lv_obj_set_style_radius(trail_bg, 0, 0);
    lv_obj_set_style_pad_all(trail_bg, 0, 0);
    lv_obj_set_style_shadow_width(trail_bg, 0, 0);
    lv_obj_clear_flag(trail_bg, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scrollbar_mode(trail_bg, LV_SCROLLBAR_MODE_OFF);

    trail_band = lv_obj_create(trail_bg);
    lv_obj_set_size(trail_band, TRAIL_W, 8);
    lv_obj_set_pos(trail_band, 0, 20);
    lv_obj_set_style_bg_color(trail_band, lv_color_hex(th.in), 0);
    lv_obj_set_style_bg_opa(trail_band, LV_OPA_30, 0);
    lv_obj_set_style_border_width(trail_band, 2, 0);
    lv_obj_set_style_border_color(trail_band, lv_color_hex(th.accent), 0);
    lv_obj_set_style_border_side(trail_band, LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_radius(trail_band, 0, 0);
    lv_obj_set_style_pad_all(trail_band, 0, 0);
    lv_obj_set_style_shadow_width(trail_band, 0, 0);
    lv_obj_clear_flag(trail_band, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scrollbar_mode(trail_band, LV_SCROLLBAR_MODE_OFF);

    /* trail edge lines removed - caused heap corruption */

    trail = lv_chart_create(t_train);
    lv_obj_set_size(trail, TRAIL_W, TRAIL_H);
    lv_obj_align(trail, LV_ALIGN_TOP_LEFT, 2, 86);
    lv_chart_set_type(trail, LV_CHART_TYPE_LINE);
    lv_chart_set_range(trail, LV_CHART_AXIS_PRIMARY_Y, TRAIL_MIN, TRAIL_MAX);
    lv_chart_set_point_count(trail, 116);
    lv_chart_set_update_mode(trail, LV_CHART_UPDATE_MODE_SHIFT);
    lv_chart_set_div_line_count(trail, 0, 0);
    lv_obj_set_style_size(trail, 0, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(trail, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(trail, 0, 0);
    lv_obj_set_style_pad_all(trail, 0, 0);
    lv_obj_set_style_shadow_width(trail, 0, 0);
    lv_obj_clear_flag(trail, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scrollbar_mode(trail, LV_SCROLLBAR_MODE_OFF);
    lv_chart_add_series(trail, lv_color_hex(th.text), LV_CHART_AXIS_PRIMARY_Y);
    lv_obj_set_style_line_width(trail, 2, LV_PART_ITEMS);

    mk_lbl(t_train, "POS",  2, 162, th.muted);
    pos_bar       = mk_bar(t_train, 44, 168, 188, 2);
    mk_lbl(t_train, "STAB", 2, 178, th.muted);
    stability_bar = mk_bar(t_train, 44, 184, 188, 2);
    style_bar(stability_bar, th.track, th.in);

    mk_lbl(t_train, "HOLD", 2, 196, th.muted);
    hold_bar = mk_bar(t_train, 46, 186, 60, 4);
    style_bar(hold_bar, th.track, th.in);
    hold_val = mk_lbl(t_train, "0.0s", 110, 196, th.text);
    mk_lbl(t_train, "BEST", 154, 182, th.muted);
    best_val = mk_lbl(t_train, "0.0s", 200, 196, th.text);

    jit_lbl  = mk_lbl(t_train, "jit --",  2, 213, th.muted);
    shm_lbl  = mk_lbl(t_train, "shm --", 120, 213, th.muted);
    tilt_lbl = mk_lbl(t_train, "tilt --", 2, 229, th.muted);
    onset_lbl = mk_lbl(t_train, "", 120, 229, th.accent);

    mk_lbl(t_train, "RES", 2, 246, th.muted);
    res_lbl = mk_lbl(t_train, "0", 36, 246, th.text);
    res_bar = mk_bar(t_train, 70, 252, 162, 2);
    mk_lbl(t_train, "HNR", 2, 262, th.muted);
    hnr_lbl = mk_lbl(t_train, "0", 36, 262, th.text);
    hnr_bar = mk_bar(t_train, 70, 268, 162, 2);
    style_bar(hnr_bar, th.track, th.in);

    vib_lbl = mk_lbl(t_train, "vib --", 2, 278, th.muted);
}

/* ---------- SPEC ---------- */
static void build_spec_tab(void) {
    theme_t th = themes[cur];
    spec_scale = mk_lbl(t_spec, "0        4k        8k Hz", 2, 0, th.muted);

    spec_canvas = lv_canvas_create(t_spec);
    lv_obj_set_size(spec_canvas, SCR_W, SPEC_H);
    if (spec_fb) lv_canvas_set_buffer(spec_canvas, spec_fb, SCR_W, SPEC_H, LV_IMG_CF_TRUE_COLOR);
    lv_obj_align(spec_canvas, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(spec_canvas, lv_color_hex(th.bg), 0);

    {   /* fixed columns so the numbers do not shuffle */
        int y = 272;
        mk_lbl(t_spec, "F1", 2, y, th.muted);
        sf1 = mk_lbl(t_spec, "----", 22, y, th.text);
        lv_obj_set_width(sf1, 38);
        lv_obj_set_style_text_align(sf1, LV_TEXT_ALIGN_RIGHT, 0);
        mk_lbl(t_spec, "F2", 66, y, th.muted);
        sf2 = mk_lbl(t_spec, "----", 86, y, th.text);
        lv_obj_set_width(sf2, 38);
        lv_obj_set_style_text_align(sf2, LV_TEXT_ALIGN_RIGHT, 0);
        mk_lbl(t_spec, "F3", 130, y, th.muted);
        sf3 = mk_lbl(t_spec, "----", 150, y, th.text);
        lv_obj_set_width(sf3, 38);
        lv_obj_set_style_text_align(sf3, LV_TEXT_ALIGN_RIGHT, 0);
    }
}

/* ---------- VOWEL (square box, no chart, no scrollbar) ---------- */
static void vowel_place(lv_obj_t *o, float f1, float f2) {
    int inner = VOW_BOX - VOW_DOT - 4;
    float fx = (VOW_F2_HI - f2) / (VOW_F2_HI - VOW_F2_LO);
    float fy = (f1 - VOW_F1_LO) / (VOW_F1_HI - VOW_F1_LO);
    if (fx < 0.0f) fx = 0.0f;
    if (fx > 1.0f) fx = 1.0f;
    if (fy < 0.0f) fy = 0.0f;
    if (fy > 1.0f) fy = 1.0f;
    lv_obj_set_pos(o, 2 + (int)(fx * inner), 2 + (int)(fy * inner));
}

static void build_vowel_tab(void) {
    theme_t th = themes[cur];

    vowel_box = lv_obj_create(t_vowel);
    lv_obj_set_size(vowel_box, VOW_BOX, VOW_BOX);
    lv_obj_align(vowel_box, LV_ALIGN_TOP_LEFT, 2, 0);
    flat_bg(vowel_box, th.panel);
    lv_obj_set_style_border_width(vowel_box, 1, 0);
    lv_obj_set_style_border_color(vowel_box, lv_color_hex(th.grid), 0);
    lv_obj_set_style_radius(vowel_box, 0, 0);
    lv_obj_set_style_pad_all(vowel_box, 0, 0);
    lv_obj_set_style_shadow_width(vowel_box, 0, 0);
    lv_obj_clear_flag(vowel_box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scrollbar_mode(vowel_box, LV_SCROLLBAR_MODE_OFF);

    /* grid lines - using thin rectangles instead of lv_line */
    for (int i = 0; i < 4; i++) {
        int gy = 2 + (VOW_BOX - 4) * (i + 1) / 5;
        vowel_grid_h[i] = lv_obj_create(vowel_box);
        lv_obj_set_size(vowel_grid_h[i], VOW_BOX - 4, 1);
        lv_obj_set_pos(vowel_grid_h[i], 2, gy);
        lv_obj_set_style_bg_color(vowel_grid_h[i], lv_color_hex(th.grid), 0);
        lv_obj_set_style_border_width(vowel_grid_h[i], 0, 0);
        lv_obj_set_style_radius(vowel_grid_h[i], 0, 0);
        lv_obj_set_style_pad_all(vowel_grid_h[i], 0, 0);
        lv_obj_set_style_shadow_width(vowel_grid_h[i], 0, 0);
        lv_obj_clear_flag(vowel_grid_h[i], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_bg_opa(vowel_grid_h[i], LV_OPA_30, 0);
    }
    for (int i = 0; i < 4; i++) {
        int gx = 2 + (VOW_BOX - 4) * (i + 1) / 5;
        vowel_grid_v[i] = lv_obj_create(vowel_box);
        lv_obj_set_size(vowel_grid_v[i], 1, VOW_BOX - 4);
        lv_obj_set_pos(vowel_grid_v[i], gx, 2);
        lv_obj_set_style_bg_color(vowel_grid_v[i], lv_color_hex(th.grid), 0);
        lv_obj_set_style_border_width(vowel_grid_v[i], 0, 0);
        lv_obj_set_style_radius(vowel_grid_v[i], 0, 0);
        lv_obj_set_style_pad_all(vowel_grid_v[i], 0, 0);
        lv_obj_set_style_shadow_width(vowel_grid_v[i], 0, 0);
        lv_obj_clear_flag(vowel_grid_v[i], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_bg_opa(vowel_grid_v[i], LV_OPA_30, 0);
    }

    static const char *vn[5] = {"EE", "EH", "AH", "OH", "OO"};
    static const float vf1[5] = {280, 530, 710, 550, 280};
    static const float vf2[5] = {2250, 1850, 1100, 850, 650};
    for (int i = 0; i < 5; i++) {
        lv_obj_t *d = lv_obj_create(vowel_box);
        lv_obj_set_size(d, 6, 6);
        lv_obj_set_style_bg_color(d, lv_color_hex(th.muted), 0);
        lv_obj_set_style_border_width(d, 1, 0);
        lv_obj_set_style_border_color(d, lv_color_hex(th.bg), 0);
        lv_obj_set_style_radius(d, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_shadow_width(d, 0, 0);
        lv_obj_clear_flag(d, LV_OBJ_FLAG_SCROLLABLE);
        vowel_place(d, vf1[i], vf2[i]);
        lv_obj_t *l = lv_label_create(vowel_box);
        lv_label_set_text_static(l, vn[i]);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
        style_label(l, th.muted);
        lv_obj_align_to(l, d, LV_ALIGN_OUT_BOTTOM_MID, 0, 2);
    }

    /* target resonance zone: F2 1700-2400, F1 400-700 */
    {
        int inner = VOW_BOX - 4;
        float x1 = (VOW_F2_HI - 2400.0f) / (VOW_F2_HI - VOW_F2_LO);
        float x2 = (VOW_F2_HI - 1700.0f) / (VOW_F2_HI - VOW_F2_LO);
        float y1 = (400.0f - VOW_F1_LO) / (VOW_F1_HI - VOW_F1_LO);
        float y2 = (700.0f - VOW_F1_LO) / (VOW_F1_HI - VOW_F1_LO);
        lv_obj_t *tb = lv_obj_create(vowel_box);
        lv_obj_set_pos(tb, 2 + (int)(x1 * inner), 2 + (int)(y1 * inner));
        lv_obj_set_size(tb, (int)((x2 - x1) * inner), (int)((y2 - y1) * inner));
        lv_obj_set_style_bg_opa(tb, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(tb, 1, 0);
        lv_obj_set_style_border_color(tb, lv_color_hex(th.in), 0);
        lv_obj_set_style_radius(tb, 0, 0);
        lv_obj_set_style_pad_all(tb, 0, 0);
        lv_obj_set_style_shadow_width(tb, 0, 0);
        lv_obj_clear_flag(tb, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_clear_flag(tb, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_scrollbar_mode(tb, LV_SCROLLBAR_MODE_OFF);
    }

    vowel_cursor = lv_obj_create(vowel_box);
    lv_obj_set_size(vowel_cursor, VOW_DOT, VOW_DOT);
    lv_obj_set_style_bg_color(vowel_cursor, lv_color_hex(th.out), 0);
    lv_obj_set_style_border_width(vowel_cursor, 0, 0);
    lv_obj_set_style_radius(vowel_cursor, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_shadow_width(vowel_cursor, 0, 0);
    lv_obj_clear_flag(vowel_cursor, LV_OBJ_FLAG_SCROLLABLE);
    vowel_place(vowel_cursor, 500, 1500);

    mk_lbl(t_vowel, "F1", 2, VOW_BOX + 6, th.muted);
    vf1l = mk_lbl(t_vowel, "----", 22, VOW_BOX + 6, th.text);
    lv_obj_set_width(vf1l, 38);
    lv_obj_set_style_text_align(vf1l, LV_TEXT_ALIGN_RIGHT, 0);
    mk_lbl(t_vowel, "F2", 100, VOW_BOX + 6, th.muted);
    vf2l = mk_lbl(t_vowel, "----", 120, VOW_BOX + 6, th.text);
    lv_obj_set_width(vf2l, 38);
    lv_obj_set_style_text_align(vf2l, LV_TEXT_ALIGN_RIGHT, 0);
    vowel_name_lbl = mk_lbl(t_vowel, "", 160, VOW_BOX + 24, th.accent);
    lv_obj_set_width(vowel_name_lbl, 70);
    lv_obj_set_style_text_align(vowel_name_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    /* front/back label removed — phonetics jargon, not useful */
}

/* ---------- WARM ---------- */
static void build_warm_tab(void) {
    theme_t th = themes[cur];
    {
        lv_obj_t *wt = lv_label_create(t_warm);
        lv_label_set_text_static(wt, "Warmup - siren glide");
        lv_obj_set_style_text_font(wt, &lv_font_montserrat_14, 0);
        lv_obj_align(wt, LV_ALIGN_TOP_MID, 0, 4);
        style_label(wt, th.muted);
    }

    ex_lbl_status = lv_label_create(t_warm);
    lv_label_set_text_static(ex_lbl_status, "Ready");
    lv_obj_set_style_text_font(ex_lbl_status, &lv_font_montserrat_14, 0);
    lv_obj_align(ex_lbl_status, LV_ALIGN_TOP_MID, 0, 24);
    style_label(ex_lbl_status, th.text);

    ex_bar = mk_bar(t_warm, 4, 54, 228, 3);
    {   /* midpoint marker — turn around here */
        lv_obj_t *mid = lv_obj_create(t_warm);
        lv_obj_set_size(mid, 2, 9);
        lv_obj_align(mid, LV_ALIGN_TOP_LEFT, 118, 51);
        lv_obj_set_style_bg_color(mid, lv_color_hex(th.accent), 0);
        lv_obj_set_style_border_width(mid, 0, 0);
        lv_obj_set_style_radius(mid, 0, 0);
        lv_obj_set_style_shadow_width(mid, 0, 0);
        lv_obj_set_style_pad_all(mid, 0, 0);
        lv_obj_clear_flag(mid, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_clear_flag(mid, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_scrollbar_mode(mid, LV_SCROLLBAR_MODE_OFF);
    }

    ex_countdown = lv_label_create(t_warm);
    lv_label_set_text_static(ex_countdown, "");
    lv_obj_set_style_text_font(ex_countdown, &lv_font_montserrat_14, 0);
    lv_obj_align(ex_countdown, LV_ALIGN_TOP_RIGHT, -4, 60);
    style_label(ex_countdown, th.accent);

    ex_lbl_detail = lv_label_create(t_warm);
    lv_label_set_text(ex_lbl_detail, "");
    lv_obj_set_style_text_font(ex_lbl_detail, &lv_font_montserrat_14, 0);
    lv_obj_align(ex_lbl_detail, LV_ALIGN_TOP_MID, 0, 72);
    lv_obj_set_style_text_align(ex_lbl_detail, LV_TEXT_ALIGN_CENTER, 0);
    style_label(ex_lbl_detail, th.muted);

    {
        lv_obj_t *rc = lv_label_create(t_warm);
        lv_label_set_text_static(rc, "RANGE COVERED");
        lv_obj_set_style_text_font(rc, &lv_font_montserrat_14, 0);
        lv_obj_align(rc, LV_ALIGN_TOP_MID, 0, 104);
        style_label(rc, th.muted);
    }
    ex_lbl_score = lv_label_create(t_warm);
    lv_label_set_text(ex_lbl_score, "0");
    lv_obj_set_style_text_font(ex_lbl_score, &lv_font_montserrat_14, 0);
    lv_obj_align(ex_lbl_score, LV_ALIGN_TOP_MID, 0, 122);
    style_label(ex_lbl_score, th.accent);

    {
        lv_obj_t *gl = lv_label_create(t_warm);
        lv_label_set_text_static(gl, "Glide smoothly from the\nbottom of your range to\nthe top and back down.");
        lv_obj_set_style_text_font(gl, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_align(gl, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_align(gl, LV_ALIGN_TOP_MID, 0, 150);
        style_label(gl, th.muted);
    }

    lv_obj_t *dur_btn = lv_btn_create(t_warm);
    lv_obj_set_size(dur_btn, 70, 36);
    lv_obj_align(dur_btn, LV_ALIGN_TOP_LEFT, 2, 220);
    flatten_btn(dur_btn);
    lv_obj_set_style_bg_color(dur_btn, lv_color_hex(th.panel), 0);
    {
        lv_obj_t *dl = lv_label_create(dur_btn);
        lv_label_set_text_static(dl, "8s");
        lv_obj_set_style_text_font(dl, &lv_font_montserrat_14, 0);
        lv_obj_center(dl);
        style_label(dl, th.text);
    }
    lv_obj_add_event_cb(dur_btn, ex_dur_cb, LV_EVENT_CLICKED, NULL);

    ex_btn = lv_btn_create(t_warm);
    lv_obj_set_size(ex_btn, 152, 36);
    lv_obj_align(ex_btn, LV_ALIGN_TOP_LEFT, 78, 220);
    flatten_btn(ex_btn);
    lv_obj_set_style_bg_color(ex_btn, lv_color_hex(th.accent), 0);
    ex_btn_lbl = lv_label_create(ex_btn);
    lv_label_set_text_static(ex_btn_lbl, "START");
    lv_obj_center(ex_btn_lbl);
    style_label(ex_btn_lbl, th.bg);
    lv_obj_add_event_cb(ex_btn, ex_btn_cb, LV_EVENT_CLICKED, NULL);
}

/* ---------- SET ---------- */
static void build_set_tab(void) {
    theme_t th = themes[cur];
    mk_lbl(t_set, "Target range (Hz)", 2, 0, th.muted);

    for (int i = 0; i < 4; i++) {
        preset_btns[i] = lv_btn_create(t_set);
        lv_obj_set_size(preset_btns[i], 54, 28);
        lv_obj_align(preset_btns[i], LV_ALIGN_TOP_LEFT, 2 + i * 58, 18);
        flatten_btn(preset_btns[i]);
        lv_obj_set_style_bg_color(preset_btns[i], lv_color_hex(th.panel), 0);
        lv_obj_t *l = lv_label_create(preset_btns[i]);
        lv_label_set_text_static(l, presets[i].lbl);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
        lv_obj_center(l);
        lv_obj_add_event_cb(preset_btns[i], preset_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }

    mk_lbl(t_set, "Theme", 2, 56, th.text);
    theme_btn = lv_btn_create(t_set);
    lv_obj_set_size(theme_btn, 84, 28);
    lv_obj_align(theme_btn, LV_ALIGN_TOP_RIGHT, -2, 52);
    flatten_btn(theme_btn);
    lv_obj_set_style_bg_color(theme_btn, lv_color_hex(th.panel), 0);
    theme_btn_lbl = lv_label_create(theme_btn);
    lv_label_set_text(theme_btn_lbl, themes[cur].name);
    lv_obj_set_style_text_font(theme_btn_lbl, &lv_font_montserrat_14, 0);
    lv_obj_center(theme_btn_lbl);
    lv_obj_add_event_cb(theme_btn, theme_change_cb, LV_EVENT_CLICKED, NULL);

    cal_btn = lv_btn_create(t_set);
    lv_obj_set_size(cal_btn, 70, 28);
    lv_obj_align(cal_btn, LV_ALIGN_TOP_LEFT, 2, 88);
    flatten_btn(cal_btn);
    lv_obj_set_style_bg_color(cal_btn, lv_color_hex(th.accent), 0);
    lv_obj_t *cl = lv_label_create(cal_btn);
    lv_label_set_text_static(cl, "CAL");
    lv_obj_set_style_text_font(cl, &lv_font_montserrat_14, 0);
    lv_obj_center(cl);
    style_label(cl, th.bg);
    lv_obj_add_event_cb(cal_btn, calibrate_cb, LV_EVENT_CLICKED, NULL);

    cal_status = mk_lbl(t_set, "tap CAL to measure", 80, 94, th.muted);

    /* fixed columns so numbers never shuffle */
    mk_lbl(t_set, "avg",  2, 128, th.muted);
    v_avg  = mk_lbl(t_set, "---",  40, 128, th.text);
    lv_obj_set_width(v_avg, 34); lv_obj_set_style_text_align(v_avg, LV_TEXT_ALIGN_RIGHT, 0);
    mk_lbl(t_set, "in",  120, 128, th.muted);
    v_in   = mk_lbl(t_set, "--", 154, 128, th.text);
    lv_obj_set_width(v_in, 34); lv_obj_set_style_text_align(v_in, LV_TEXT_ALIGN_RIGHT, 0);
    /* min/max removed */
    mk_lbl(t_set, "best",  2, 164, th.muted);
    v_best = mk_lbl(t_set, "0.0s", 40, 164, th.text);
    lv_obj_set_width(v_best, 40); lv_obj_set_style_text_align(v_best, LV_TEXT_ALIGN_RIGHT, 0);
    mk_lbl(t_set, "time", 120, 164, th.muted);
    v_time = mk_lbl(t_set, "0:00", 160, 164, th.text);
    lv_obj_set_width(v_time, 50); lv_obj_set_style_text_align(v_time, LV_TEXT_ALIGN_RIGHT, 0);

    hist_chart = lv_chart_create(t_set);
    lv_obj_set_size(hist_chart, 232, 56);
    lv_obj_align(hist_chart, LV_ALIGN_TOP_LEFT, 2, 190);
    lv_chart_set_type(hist_chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(hist_chart, HIST_LEN);
    lv_chart_set_range(hist_chart, LV_CHART_AXIS_PRIMARY_Y, TRAIL_MIN, TRAIL_MAX);
    lv_chart_set_update_mode(hist_chart, LV_CHART_UPDATE_MODE_SHIFT);
    lv_chart_set_div_line_count(hist_chart, 0, 0);
    lv_obj_set_style_size(hist_chart, 0, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(hist_chart, lv_color_hex(th.panel), LV_PART_MAIN);
    lv_obj_set_style_border_width(hist_chart, 0, 0);
    lv_obj_set_style_radius(hist_chart, 0, 0);
    lv_obj_set_style_pad_all(hist_chart, 0, 0);
    lv_obj_set_style_shadow_width(hist_chart, 0, 0);
    lv_obj_clear_flag(hist_chart, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scrollbar_mode(hist_chart, LV_SCROLLBAR_MODE_OFF);
    hist_ser = lv_chart_add_series(hist_chart, lv_color_hex(th.accent), LV_CHART_AXIS_PRIMARY_Y);

    lv_obj_t *csv = lv_btn_create(t_set);
    lv_obj_set_size(csv, 112, 30);
    lv_obj_align(csv, LV_ALIGN_TOP_LEFT, 2, 244);
    flatten_btn(csv);
    lv_obj_set_style_bg_color(csv, lv_color_hex(th.panel), 0);
    lv_obj_t *cs = lv_label_create(csv);
    lv_label_set_text_static(cs, "CSV");
    lv_obj_set_style_text_font(cs, &lv_font_montserrat_14, 0);
    lv_obj_center(cs);
    lv_obj_add_event_cb(csv, csv_export_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *rst = lv_btn_create(t_set);
    lv_obj_set_size(rst, 112, 30);
    lv_obj_align(rst, LV_ALIGN_TOP_LEFT, 120, 244);
    flatten_btn(rst);
    lv_obj_set_style_bg_color(rst, lv_color_hex(th.out), 0);
    lv_obj_t *rl = lv_label_create(rst);
    lv_label_set_text_static(rl, "RESET");
    lv_obj_set_style_text_font(rl, &lv_font_montserrat_14, 0);
    lv_obj_center(rl);
    style_label(rl, th.bg);
    lv_obj_add_event_cb(rst, reset_cb, LV_EVENT_CLICKED, NULL);
}

/* ---------- UPDATE ---------- */
static void update_cb(lv_timer_t *t) {
    (void)t;
    float pitch = a_pitch, rms = a_rms, clarity = a_clarity;
    float harm = a_harmonicity, f1 = a_f1, f2 = a_f2, f3 = a_f3;
    theme_t th = themes[cur];

    if (tone_active && --tone_ticks <= 0) { buzz_set(0, 0); tone_active = 0; }

    if (pitch > 50.0f) {
        note_hist[note_hist_idx] = pitch;
        note_hist_idx = (note_hist_idx + 1) % NOTE_HIST_LEN;
        if (note_hist_fill < NOTE_HIST_LEN) note_hist_fill++;
        float med = median_note(note_hist, note_hist_fill);

        lv_label_set_text_fmt(hz_label, "%3d Hz", (int)(med + 0.5f));

        float midi = 69.0f + 12.0f * log2f(med / 440.0f);
        int mr = (int)roundf(midi);
        lv_label_set_text_fmt(note_label, "%s%d", NN[((mr % 12) + 12) % 12], mr / 12 - 1);

        float nearest = 440.0f * powf(2.0f, (mr - 69.0f) / 12.0f);
        float cents = 1200.0f * log2f(med / nearest);
        int ci = (int)(cents >= 0 ? cents + 0.5f : cents - 0.5f);
        lv_label_set_text_fmt(train_cents, "%+3d ct", ci);
        style_label(train_cents, (ci > -25 && ci < 25) ? th.in : th.muted);

        reg_t r = detect_register(med, f1, harm, tilt_smooth);
        if (r != cur_reg) { reg_hold_frames = 0; cur_reg = r; }
        else if (++reg_hold_frames >= 3) reg_smooth = r;
        if (reg_lbl) lv_label_set_text(reg_lbl, REG_NAMES[reg_smooth]);

        update_vibrato(med);
        if (vib_lbl) {
            if (vib_rate_hz > 0.0f) {
                int r10 = (int)(vib_rate_hz * 10.0f);
                lv_label_set_text_fmt(vib_lbl, "vib %d.%dHz %dct",
                                      r10 / 10, r10 % 10, (int)vib_depth_ct);
            } else {
                lv_label_set_text_static(vib_lbl, "vib --");
            }
        }

        int span = TRAIL_MAX - TRAIL_MIN;
        int pos = (int)((med - TRAIL_MIN) * 100.0f / span);
        if (pos < 0) pos = 0;
        if (pos > 100) pos = 100;
        lv_bar_set_value(pos_bar, pos, LV_ANIM_OFF);

        int intgt = (med >= g_lo && med <= g_hi);
        if (intgt) {
            hold_ms += UI_PERIOD_MS;
            if (hold_ms > best_hold_ms) best_hold_ms = hold_ms;
            s_in++;
        } else hold_ms = 0.0f;

        s_sum += (int)med; s_cnt++;
        if (med < s_min) s_min = (int)med;
        if (med > s_max) s_max = (int)med;

        float stab = 100.0f - fminf(fabsf(cents) * 2.0f, 100.0f);
        lv_bar_set_value(stability_bar, (int)stab, LV_ANIM_OFF);

        if (trail) {
            lv_chart_series_t *ser = lv_chart_get_series_next(trail, NULL);
            if (ser) lv_chart_set_next_value(trail, ser,
                        (lv_coord_t)fminf(fmaxf(med, TRAIL_MIN), TRAIL_MAX));
        }

        if (calibrating) {
            if (med < cal_min_pitch) cal_min_pitch = med;
            if (med > cal_max_pitch) cal_max_pitch = med;
            if (++cal_samples > 50) {
                calibrating = 0;
                g_lo = (int)cal_min_pitch; g_hi = (int)cal_max_pitch;
                auto_range = 0;
                /* set_auto_sw removed */
                update_target_band(); highlight_presets(); nvs_save_stats();
                if (cal_status) lv_label_set_text_fmt(cal_status, "range %d-%d Hz", g_lo, g_hi);
                show_toast("Calibration done", 2000);
            } else if (cal_status) {
                lv_label_set_text_fmt(cal_status, "listening %d", cal_samples);
            }
        }

        /* auto_range removed */

        if (!was_voiced) { onset_flash = 3; was_voiced = 1; }

        if (note_hist_fill >= 2) {
            float p1 = note_hist[(note_hist_idx - 1 + NOTE_HIST_LEN) % NOTE_HIST_LEN];
            float p2 = note_hist[(note_hist_idx - 2 + NOTE_HIST_LEN) % NOTE_HIST_LEN];
            float jit = fabsf(p1 - p2) / pitch * 100.0f;
            jit_smooth = jit_smooth * 0.8f + jit * 0.2f;
            int j10 = (int)(jit_smooth * 10.0f);
            if (jit_lbl) lv_label_set_text_fmt(jit_lbl, "jit %d.%d%%", j10 / 10, j10 % 10);
        }

        static float last_rms = 0.0f;
        float shim = (last_rms > 0.0f) ? fabsf(rms - last_rms) / last_rms * 100.0f : 0.0f;
        last_rms = rms;
        shm_smooth = shm_smooth * 0.9f + shim * 0.1f;
        int s10 = (int)(shm_smooth * 10.0f);
        if (shm_lbl) lv_label_set_text_fmt(shm_lbl, "shm %d.%d%%", s10 / 10, s10 % 10);

        if (f1 > 0 && f2 > 0) {
            float tilt = 10.0f * log10f(f2 / f1);
            tilt_smooth = tilt_smooth * 0.9f + tilt * 0.1f;
            int t10 = (int)(fabsf(tilt_smooth) * 10.0f);
            if (tilt_lbl) lv_label_set_text_fmt(tilt_lbl, "tilt %s%d.%ddB",
                                                tilt_smooth < 0 ? "-" : "", t10 / 10, t10 % 10);
        }

        float res = clarity * harm * 50.0f;
        res_smooth = res_smooth * 0.95f + res * 0.05f;
        if (res_bar) lv_bar_set_value(res_bar, (int)res_smooth, LV_ANIM_OFF);
        if (res_lbl) lv_label_set_text_fmt(res_lbl, "%d", (int)res_smooth);

        float hnr = harm * 100.0f;
        hnr_smooth = hnr_smooth * 0.9f + hnr * 0.1f;
        if (hnr_bar) lv_bar_set_value(hnr_bar, (int)hnr_smooth, LV_ANIM_OFF);
        if (hnr_lbl) lv_label_set_text_fmt(hnr_lbl, "%d", (int)hnr_smooth);

        if (f1 > 0) {
            if (sf1) lv_label_set_text_fmt(sf1, "%4d", (int)f1);
            if (sf2) lv_label_set_text_fmt(sf2, "%4d", (int)f2);
            if (sf3) lv_label_set_text_fmt(sf3, "%4d", (int)f3);
        }
        if (f1 > 0 && f2 > 0) {
            static float sf1 = 0, sf2 = 0;
            sf1 = (sf1 > 10.0f) ? sf1 * 0.5f + f1 * 0.5f : f1;
            sf2 = (sf2 > 10.0f) ? sf2 * 0.5f + f2 * 0.5f : f2;
            if (vowel_cursor) vowel_place(vowel_cursor, sf1, sf2);
            if (vf1l) lv_label_set_text_fmt(vf1l, "%4d", (int)f1);
            if (vf2l) lv_label_set_text_fmt(vf2l, "%4d", (int)f2);
            /* detect closest vowel */
            if (vowel_name_lbl) {
                const char *vnames[5] = {"ee", "ih", "ah", "oh", "oo"};
                int vf1[5] = {270, 400, 730, 570, 300};
                int vf2[5] = {2300, 1920, 1090, 840, 870};
                int best = 0; float bestd = 999999;
                for (int vi = 0; vi < 5; vi++) {
                    float df1 = (f1 - vf1[vi]) / 500.0f;
                    float df2 = (f2 - vf2[vi]) / 2000.0f;
                    float d = df1*df1 + df2*df2;
                    if (d < bestd) { bestd = d; best = vi; }
                }
                lv_label_set_text(vowel_name_lbl, vnames[best]);
            }
        }

        if (ex_state == EX_SING) {
            if (med < ex_siren_min) ex_siren_min = med;
            if (med > ex_siren_max) ex_siren_max = med;
            ex_siren_jit_accum += jit_smooth;
            ex_siren_samples++;
            if (ex_bar) {
                /* bar shows elapsed time, not coverage */
                ex_elapsed++;
                int pct = ex_elapsed * 100 / (EX_SIREN_SECS * 1000 / UI_PERIOD_MS);
                if (pct > 100) pct = 100;
                lv_bar_set_value(ex_bar, pct, LV_ANIM_OFF);
            }
            if (ex_countdown) {
                int secs_left = EX_SIREN_SECS - ex_elapsed * UI_PERIOD_MS / 1000;
                if (secs_left < 0) secs_left = 0;
                lv_label_set_text_fmt(ex_countdown, "%d", secs_left);
            }
            /* warm trace removed */
        }

        if (hold_bar) lv_bar_set_value(hold_bar, (int)fminf(hold_ms / 50.0f, 100.0f), LV_ANIM_OFF);
        if (hold_val) lv_label_set_text_fmt(hold_val, "%d.%ds",
            (int)(hold_ms / 1000.0f), ((int)(hold_ms / 100.0f)) % 10);
        if (best_val) lv_label_set_text_fmt(best_val, "%d.%ds",
            (int)(best_hold_ms / 1000.0f), ((int)(best_hold_ms / 100.0f)) % 10);
        if (v_time) {
            uint32_t elapsed = (lv_tick_get() - session_start_ms) / 1000;
            lv_label_set_text_fmt(v_time, "%lu:%02lu", (unsigned long)(elapsed / 60), (unsigned long)(elapsed % 60));
        }
        if (target_band_label) {
            static const char *CUES[] = {
                "project more", "steady pitch",
                "even volume",  "raise pitch",
                "lower pitch",  "brighten res",
                "less breath",  "holding it"
            };
            int ci;
            if (clarity < 0.35f)        ci = 0;
            else if (jit_smooth > 4.0f) ci = 1;
            else if (shm_smooth > 8.0f) ci = 2;
            else if (med < g_lo)        ci = 3;
            else if (med > g_hi)        ci = 4;
            else if (res_smooth < 20.0f) ci = 5;
            else if (hnr_smooth < 30.0f) ci = 6;
            else                         ci = 7;
            if (ci != cue_id) {
                cue_id = ci;
                lv_label_set_text_static(target_band_label, CUES[ci]);
                uint32_t cc = (ci == 7) ? themes[cur].in
                            : (ci == 3 || ci == 4) ? themes[cur].out
                            : themes[cur].near;
                style_label(target_band_label, cc);
            }
        }

        if (s_cnt > 0) {
            if (v_avg) lv_label_set_text_fmt(v_avg, "%3d", (int)(s_sum / s_cnt));
            /* v_min removed */
            /* v_max removed */
            if (v_in)  lv_label_set_text_fmt(v_in, "%d%%", (int)(s_in * 100 / s_cnt));
        }
        if (v_best) lv_label_set_text_fmt(v_best, "%d.%ds",
            (int)(best_hold_ms / 1000.0f), ((int)(best_hold_ms / 100.0f)) % 10);

        static int hist_tick = 0;
        if (++hist_tick >= (1000 / UI_PERIOD_MS)) {
            hist_tick = 0;
            if (hist_count < HIST_LEN) hist_buf[hist_count++] = (uint8_t)(med / 4.0f);
            if (hist_chart && hist_ser)
                lv_chart_set_next_value(hist_chart, hist_ser, (lv_coord_t)med);
        }

        /* periodic NVS save every ~30 seconds */
        static int nvs_tick = 0;
        if (++nvs_tick >= (30000 / UI_PERIOD_MS)) {
            nvs_tick = 0;
            nvs_save_stats();
        }

        if (onset_flash > 0) {
            onset_flash--;
            if (onset_lbl) lv_label_set_text_static(onset_lbl, "onset");
        } else if (onset_lbl) lv_label_set_text_static(onset_lbl, "");

    } else {
        hold_ms = 0.0f;
        was_voiced = 0;
    }

    lv_bar_set_value(conf_bar, (int)(fminf(clarity * 60.0f, 100.0f)), LV_ANIM_OFF);
    int lv = (int)(rms * 500.0f);
    if (lv > 100) lv = 100;
    lv_bar_set_value(level_bar, lv, LV_ANIM_OFF);
    lv_bar_set_value(clarity_bar, (int)(fminf(clarity * 60.0f, 100.0f)), LV_ANIM_OFF);

    static int spec_tick = 0;
    if ((spec_tick++ & 1) == 0) {
        draw_spec_column(a_fft, AUDIO_BUF_LEN / 2);
        if (spec_canvas) lv_obj_invalidate(spec_canvas);
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "Ryan Voice Trainer starting");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    nvs_load_stats();
    cur = cur % THEME_COUNT;

    gpio_install_isr_service(ESP_INTR_FLAG_SHARED);
    qmsd_board_config_t board_config = QMSD_BOARD_DEFAULT_CONFIG;
    qmsd_board_init(&board_config);

    audio_sem = xSemaphoreCreateBinary();
    xSemaphoreGive(audio_sem);
    buzzer_init();

    spec_fb = heap_caps_malloc(SCR_W * SPEC_H * sizeof(lv_color_t), MALLOC_CAP_SPIRAM);
    if (!spec_fb)
        spec_fb = heap_caps_malloc(SCR_W * SPEC_H * sizeof(lv_color_t), MALLOC_CAP_DEFAULT);
    if (spec_fb) memset(spec_fb, 0, SCR_W * SPEC_H * sizeof(lv_color_t));
    else ESP_LOGE(TAG, "spec_fb alloc failed");

    tabv = lv_tabview_create(lv_scr_act(), LV_DIR_TOP, TAB_H);
    lv_obj_set_size(tabv, SCR_W, SCR_H);
    lv_obj_align(tabv, LV_ALIGN_TOP_MID, 0, 0);

    t_train = lv_tabview_add_tab(tabv, "T");
    t_spec  = lv_tabview_add_tab(tabv, "S");
    t_vowel = lv_tabview_add_tab(tabv, "V");
    t_warm  = lv_tabview_add_tab(tabv, "W");
    t_set   = lv_tabview_add_tab(tabv, "=");

    lv_obj_t *pages[5] = {t_train, t_spec, t_vowel, t_warm, t_set};
    for (int i = 0; i < 5; i++) {
        lv_obj_clear_flag(pages[i], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_scrollbar_mode(pages[i], LV_SCROLLBAR_MODE_OFF);
        lv_obj_set_style_pad_all(pages[i], 2, 0);
    }
    {   /* one tab per swipe, no elastic overscroll, no scrollbar */
        lv_obj_t *cont = lv_tabview_get_content(tabv);
        lv_obj_set_scrollbar_mode(cont, LV_SCROLLBAR_MODE_OFF);
        lv_obj_clear_flag(cont, LV_OBJ_FLAG_SCROLL_ELASTIC);
        lv_obj_clear_flag(cont, LV_OBJ_FLAG_SCROLL_MOMENTUM);
        lv_obj_clear_flag(cont, LV_OBJ_FLAG_SCROLL_CHAIN);
        lv_obj_add_flag(cont, LV_OBJ_FLAG_SCROLL_ONE);
    }

    build_train_tab();
    build_spec_tab();
    build_vowel_tab();
    build_warm_tab();
    build_set_tab();

    toast_cont = lv_obj_create(lv_scr_act());
    lv_obj_set_size(toast_cont, SCR_W - 60, 32);
    lv_obj_align(toast_cont, LV_ALIGN_TOP_MID, 0, TAB_H + 4);
    lv_obj_set_style_radius(toast_cont, 4, 0);
    lv_obj_set_style_border_width(toast_cont, 1, 0);
    lv_obj_set_style_border_color(toast_cont, lv_color_hex(themes[0].accent), 0);
    lv_obj_set_style_pad_all(toast_cont, 0, 0);
    lv_obj_set_style_shadow_width(toast_cont, 0, 0);
    lv_obj_clear_flag(toast_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(toast_cont, LV_OBJ_FLAG_HIDDEN);
    toast_lbl = lv_label_create(toast_cont);
    lv_label_set_text(toast_lbl, "");
    lv_obj_set_style_text_font(toast_lbl, &lv_font_montserrat_14, 0);
    lv_obj_center(toast_lbl);

    apply_theme();
    session_start_ms = lv_tick_get();
    update_target_band();
    highlight_presets();

    lv_timer_create(update_cb, UI_PERIOD_MS, NULL);

    if (demo_mode) xTaskCreate(demo_task, "demo", 4096, NULL, 5, NULL);
    else           xTaskCreate(audio_task, "audio", 8192, NULL, 5, NULL);

    /* the BSP already runs lv_task_handler in its own gui task -
       calling it here too would drive LVGL from two threads */
}
