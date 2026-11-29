/*
 * sil_board.c - software-in-the-loop "virtual Nucleo" for the EENG 3910 final project.
 *
 * What is real here: fp_core.c is the SAME source file that is flashed to the STM32
 * (control, measurement math, protection, protocol). It is compiled unchanged.
 *
 * What is modelled:
 *  - sample_tick(): a line-by-line mirror of app_final.c's 2 kHz TIM2 ISR
 *    (DC windows of 200 samples, AC windows of 1000 samples, AC2 software model,
 *    B1 debounce, telemetry every 1000 samples).
 *  - the circuits (plant): same component values and device models as the SPICE
 *    netlists in sim/spice (LED: IS=1e-18 N=2 RS=5; GPIO Ron=30 ohm; Rs=470 ohm;
 *    AC1 i-path 10k/100nF). Cross-checked against ngspice in sim/run_all.py.
 *  - the ADC: 12-bit, VDDA reference, Gaussian noise and a fixed offset in LSB.
 *
 * Built as a shared library and driven from Python (ctypes): silboard.py.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fp_core.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

/* ---- constants copied from app_final.c ---- */
#define SAMPLE_HZ      2000u
#define DC_WIN_SAMPLES 200u
#define AC_WIN_SAMPLES 1000u
#define TEL_SAMPLES    1000u
#define AC_FREQ_HZ     60.0f
#define ADC_MID_V      1.65f
#define BTN_DEBOUNCE   20u

/* ---- plant parameters ---- */
typedef struct {
    double vdd;        /* GPIO supply, V                    */
    double vdda;       /* ADC reference, V                  */
    double r_gpio;     /* GPIO output resistance, ohm       */
    double led_is, led_n, led_rs; /* red LED diode model   */
    double rs1, rs2;   /* shunts, ohm                       */
    double rload2;     /* DC2 load resistor, ohm            */
    double r_short;    /* jumper resistance, ohm            */
    double ac_off, ac_amp, ac_freq; /* myDAQ AO0 waveform   */
    double ac_r, ac_c; /* AC1 i-path RC                     */
    double noise_lsb;  /* ADC noise, LSB rms                */
    double offset_lsb; /* ADC offset, LSB                   */
} plant_t;

static plant_t P;
static fp_t g_fp;
static int g_gpio[2];
static int g_alarm;
static int g_short[2];
static int g_btn_down;
static double g_rc_state;       /* AC1 capacitor voltage */
static double g_t;              /* plant time, s         */
static uint32_t g_samples;
static float g_dc_sum_va[2], g_dc_sum_vb[2];
static uint32_t g_dc_n, g_ac_n, g_btn_low;
static uint8_t g_btn_latched, g_tel_due;
static fp_ac_acc_t g_ac_acc[2];
static uint64_t g_rng = 0x9E3779B97F4A7C15ull;

/* output buffer of complete lines (what the UART would send) */
#define OUTBUF 65536
static char g_out[OUTBUF];
static int g_out_len;

/* last true (plant) values, for cross-checking */
static double g_true_i[2], g_true_vload[2];

static void out_put(const char *s) {
    int n = (int) strlen(s);
    if (g_out_len + n + 3 >= OUTBUF) return; /* drop if host is not reading */
    memcpy(g_out + g_out_len, s, (size_t) n);
    g_out_len += n;
    if (n < 2 || s[n - 1] != '\n') { g_out[g_out_len++] = '\r'; g_out[g_out_len++] = '\n'; }
}

/* ---- hooks ---- */
static void hook_set_output(int ch, int on) { if (ch >= 0 && ch < 2) g_gpio[ch] = on ? 1 : 0; }
static int hook_read_output(int ch) { return (ch >= 0 && ch < 2) ? g_gpio[ch] : 0; }
static void hook_alarm(int active) { g_alarm = active; }

/* ---- random ---- */
static double urand(void) {
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17;
    return ((g_rng >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static double grand(void) { return sqrt(-2.0 * log(urand())) * cos(6.283185307179586 * urand()); }

/* ---- ADC model: volts -> 12-bit code -> volts as the firmware computes them ---- */
static float adc(double v) {
    double code = v / P.vdda * 4095.0 + P.offset_lsb + P.noise_lsb * grand();
    long c = lround(code);
    if (c < 0) c = 0;
    if (c > 4095) c = 4095;
    return (float) c * (float) (P.vdda / 4095.0); /* firmware: raw * vdda/4095 */
}

/* ---- DC circuits: return node voltages VA (pin side) and VB (shunt top) ---- */
static double led_v(double i) { /* diode voltage for current i (A) */
    if (i <= 0) return 0;
    return P.led_n * 0.025852 * log(i / P.led_is + 1.0) + i * P.led_rs;
}
static void dc_nodes(int ch, double *va, double *vb) {
    if (!g_gpio[ch]) { *va = 0; *vb = 0; g_true_i[ch] = 0; g_true_vload[ch] = 0; return; }
    double rs = ch == 0 ? P.rs1 : P.rs2, i;
    if (ch == 0) {
        if (g_short[0]) {
            /* LED in parallel with the jumper: the jumper carries essentially everything */
            i = P.vdd / (P.r_gpio + P.r_short + rs);
        } else { /* bisection on vdd - i*(rg+rs) - vled(i) = 0 */
            double lo = 0, hi = P.vdd / (P.r_gpio + rs);
            for (int k = 0; k < 60; k++) {
                double m = 0.5 * (lo + hi);
                if (P.vdd - m * (P.r_gpio + rs) - led_v(m) > 0) lo = m; else hi = m;
            }
            i = 0.5 * (lo + hi);
        }
    } else {
        double rl = g_short[1] ? (P.rload2 * P.r_short / (P.rload2 + P.r_short)) : P.rload2;
        i = P.vdd / (P.r_gpio + rl + rs);
    }
    *va = P.vdd - i * P.r_gpio;
    *vb = i * rs;
    g_true_i[ch] = i;
    g_true_vload[ch] = *va - *vb;
}

/* ---- AC1 front end: exact first-order RC update, 20 sub-steps per sample ---- */
static void ac1_nodes(double *v_pa4, double *v_pb0) {
    const int sub = 20;
    double h = 1.0 / SAMPLE_HZ / sub, tau = P.ac_r * P.ac_c, a = 1.0 - exp(-h / tau);
    double x = 0;
    for (int k = 0; k < sub; k++) {
        double tk = g_t + (k + 1) * h;
        x = P.ac_off + P.ac_amp * sin(6.283185307179586 * P.ac_freq * tk);
        g_rc_state += a * (x - g_rc_state);
    }
    *v_pa4 = x;          /* 2.2k into a high-impedance ADC input: no drop */
    *v_pb0 = g_rc_state;
}

/* ---- mirror of app_final.c sample_tick() ---- */
static void sample_tick(void) {
    uint32_t n = ++g_samples;
    uint32_t now_ms = (uint32_t) ((uint64_t) n * 1000u / SAMPLE_HZ);
    fp_tick(&g_fp, now_ms);

    double va1, vb1, va2, vb2, vac_v, vac_i;
    dc_nodes(0, &va1, &vb1);
    dc_nodes(1, &va2, &vb2);
    ac1_nodes(&vac_v, &vac_i);
    g_t += 1.0 / SAMPLE_HZ;

    float a1 = adc(va1), b1 = adc(vb1), a2 = adc(va2), b2 = adc(vb2);
    g_dc_sum_va[0] += a1; g_dc_sum_vb[0] += b1;
    g_dc_sum_va[1] += a2; g_dc_sum_vb[1] += b2;
    fp_dc_fast_sample(&g_fp, FP_CH_DC1, b1);
    fp_dc_fast_sample(&g_fp, FP_CH_DC2, b2);
    if (++g_dc_n >= DC_WIN_SAMPLES) {
        const float dt = (float) DC_WIN_SAMPLES / (float) SAMPLE_HZ;
        for (int c = 0; c < 2; c++) {
            fp_dc_window(&g_fp, c, g_dc_sum_va[c] / g_dc_n, g_dc_sum_vb[c] / g_dc_n, dt);
            g_dc_sum_va[c] = g_dc_sum_vb[c] = 0.0f;
        }
        g_dc_n = 0;
    }

    fp_ac_accumulate(&g_ac_acc[0], adc(vac_v), adc(vac_i));
    {
        const float two_pi = 6.2831853f;
        float th = two_pi * AC_FREQ_HZ * (float) (n % 100u) / (float) SAMPLE_HZ;
        float v_pk = 120.0f * 1.41421f / g_fp.ac_v_scale;
        float i_pk = g_fp.sim_irms_a * 1.41421f / g_fp.ac_i_scale;
        float ph = g_fp.sim_phase_deg * (two_pi / 360.0f);
        fp_ac_accumulate(&g_ac_acc[1], ADC_MID_V + v_pk * sinf(th), ADC_MID_V + i_pk * sinf(th - ph));
    }
    if (++g_ac_n >= AC_WIN_SAMPLES) {
        const float dt = (float) AC_WIN_SAMPLES / (float) SAMPLE_HZ;
        fp_ac_window(&g_fp, FP_CH_AC1, &g_ac_acc[0], dt);
        fp_ac_window(&g_fp, FP_CH_AC2, &g_ac_acc[1], dt);
        memset(g_ac_acc, 0, sizeof g_ac_acc);
        g_ac_n = 0;
    }

    if (g_btn_down) {
        if (g_btn_low < BTN_DEBOUNCE) g_btn_low++;
        if (g_btn_low >= BTN_DEBOUNCE && !g_btn_latched) { g_btn_latched = 1; fp_estop(&g_fp); }
    } else { g_btn_low = 0; g_btn_latched = 0; }

    if ((n % 200u) == 0u) hook_alarm(fp_any_fault(&g_fp));
    if ((n % TEL_SAMPLES) == 0u) g_tel_due = 1;
}

/* mirror of App_MainLoop() output part */
static void main_loop(void) {
    char ev[FP_OUT_MAX];
    while (fp_pop_event(&g_fp, ev, sizeof ev)) out_put(ev);
    if (g_fp.status_req || (g_tel_due && g_fp.stream_on)) {
        g_fp.status_req = 0;
        g_tel_due = 0;
        char out[FP_OUT_MAX];
        for (int c = 0; c < FP_NUM_CH; c++) { fp_telemetry(&g_fp, c, out, sizeof out); out_put(out); }
    }
}

/* ================= exported API ================= */
API void sil_init(unsigned int seed) {
    P.vdd = 3.3; P.vdda = 3.3; P.r_gpio = 30; P.led_is = 1e-18; P.led_n = 2; P.led_rs = 5;
    P.rs1 = 470; P.rs2 = 470; P.rload2 = 1000; P.r_short = 0.05;
    P.ac_off = 1.65; P.ac_amp = 1.0; P.ac_freq = 60; P.ac_r = 10e3; P.ac_c = 100e-9;
    P.noise_lsb = 1.0; P.offset_lsb = 0.0;
    memset(&g_fp, 0, sizeof g_fp);
    g_gpio[0] = g_gpio[1] = 0; g_short[0] = g_short[1] = 0; g_btn_down = 0; g_alarm = 0;
    g_rc_state = P.ac_off; g_t = 0; g_samples = 0;
    g_dc_n = g_ac_n = g_btn_low = 0; g_btn_latched = g_tel_due = 0;
    memset(g_dc_sum_va, 0, sizeof g_dc_sum_va); memset(g_dc_sum_vb, 0, sizeof g_dc_sum_vb);
    memset(g_ac_acc, 0, sizeof g_ac_acc);
    g_rng = 0x9E3779B97F4A7C15ull ^ ((uint64_t) seed * 0x2545F4914F6CDD1Dull);
    g_out_len = 0;
    fp_hooks_t hooks = { hook_set_output, hook_read_output, hook_alarm };
    fp_init(&g_fp, &hooks);
    out_put("# SIL: virtual Nucleo running the real fp_core.c (circuits and ADC are modelled)");
}

/* advance n samples (n/2000 s) */
API void sil_step(unsigned int n) {
    for (unsigned int k = 0; k < n; k++) { sample_tick(); main_loop(); }
}

/* one received line (as the UART would deliver it) */
API void sil_command(const char *line) {
    char out[FP_OUT_MAX];
    fp_command(&g_fp, line, out, sizeof out);
    out_put(out);
    main_loop();
}

/* copy pending output into buf; returns bytes copied */
API int sil_read(char *buf, int len) {
    int n = g_out_len < len - 1 ? g_out_len : len - 1;
    memcpy(buf, g_out, (size_t) n);
    buf[n] = 0;
    memmove(g_out, g_out + n, (size_t) (g_out_len - n));
    g_out_len -= n;
    return n;
}

/* plant controls (things a person does to the hardware) */
API void sil_set_short(int ch, int on) { if (ch >= 0 && ch < 2) g_short[ch] = on ? 1 : 0; }
API void sil_set_ac_amp(double vpk) { P.ac_amp = vpk; }
API void sil_set_button(int down) { g_btn_down = down ? 1 : 0; }
API void sil_set_noise(double lsb, double offset_lsb) { P.noise_lsb = lsb; P.offset_lsb = offset_lsb; }
API void sil_set_param(const char *name, double v) {
    if (!strcmp(name, "vdd")) P.vdd = v;
    else if (!strcmp(name, "vdda")) P.vdda = v;
    else if (!strcmp(name, "r_gpio")) P.r_gpio = v;
    else if (!strcmp(name, "rs1")) P.rs1 = v;
    else if (!strcmp(name, "rs2")) P.rs2 = v;
    else if (!strcmp(name, "rload2")) P.rload2 = v;
    else if (!strcmp(name, "ac_c")) P.ac_c = v;
    else if (!strcmp(name, "ac_r")) P.ac_r = v;
}

/* introspection for the test scripts */
API double sil_time_s(void) { return g_t; }
API int sil_state(int ch) { return (int) g_fp.ch[ch].state; }
API int sil_gpio(int ch) { return g_gpio[ch]; }
API int sil_alarm(void) { return g_alarm; }
API int sil_link_ok(void) { return g_fp.link_ok; }
API double sil_meas(int ch, int what) { /* 0 v, 1 i, 2 p, 3 s, 4 pf, 5 e_wh */
    const fp_channel_t *c = &g_fp.ch[ch];
    switch (what) { case 0: return c->v; case 1: return c->i; case 2: return c->p;
        case 3: return c->s; case 4: return c->pf; default: return c->e_wh; }
}
API double sil_true(int ch, int what) { return what == 0 ? g_true_vload[ch] : g_true_i[ch]; }
