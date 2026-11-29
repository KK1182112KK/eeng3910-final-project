/*
 * fp_core.h
 *
 * EENG 3910 Final Project - Multi-Channel AC/DC Power Monitor with Remote Load Control
 * Hardware-independent core: channel state machine, measurement math, protection,
 * and the framed text protocol. No HAL calls here, so this file also builds and
 * runs on a PC for testing (see test/test_fp_core.c).
 */

#ifndef FP_CORE_H_
#define FP_CORE_H_

#include <stdint.h>

#define FP_NUM_CH        4
#define FP_CH_DC1        0
#define FP_CH_DC2        1
#define FP_CH_AC1        2
#define FP_CH_AC2        3

#define FP_LINE_MAX      96    /* longest command line accepted               */
#define FP_OUT_MAX       200   /* longest framed message produced              */
#define FP_EVQ_LEN       8     /* pending event messages (trip, e-stop, ...)   */
#define FP_LINK_TIMEOUT_MS 3000u /* no valid command for this long = link lost */

typedef enum { FP_OFF = 0, FP_ON = 1, FP_FAULT = 2 } fp_state_t;

typedef struct {
    const char *name;       /* "DC1", ...                                      */
    uint8_t is_ac;          /* 0 = DC channel, 1 = AC channel                  */
    uint8_t real_input;     /* AC: 1 = real ADC waveform, 0 = software model   */
    fp_state_t state;

    /* protection */
    float limit_a;          /* trip threshold, amperes (DC) or A rms (AC)     */
    uint8_t confirm_n;      /* consecutive windows above limit before trip    */
    uint8_t over_count;
    uint8_t fast_count;     /* consecutive fast samples above 2x limit      */
    float trip_current_a;   /* current that caused the last trip              */

    /* latest window results */
    float v;                /* DC: load voltage V;  AC: Vrms                  */
    float i;                /* DC: current A;       AC: Irms                  */
    float p;                /* DC: V*I W;           AC: real power mean(v*i) W */
    float s;                /* AC: apparent power Vrms*Irms VA (DC: = p)       */
    float pf;               /* AC: p/s (DC: 1)                                */
    double e_wh;            /* accumulated energy, Wh                         */

    /* DC calibration */
    float rs_ohm;           /* measured shunt resistance                      */
    float vb_zero;          /* zero-current offset of the shunt node, V       */
    uint16_t off_windows;   /* windows spent OFF (for offset tracking)        */
} fp_channel_t;

/* Hooks the platform layer provides. */
typedef struct {
    void (*set_output)(int ch, int on);   /* drive the DC switch (AC: may be NULL) */
    int  (*read_output)(int ch);          /* read back the actual switch state     */
    void (*alarm)(int active);            /* red LED / buzzer                      */
} fp_hooks_t;

typedef struct {
    fp_channel_t ch[FP_NUM_CH];
    fp_hooks_t hooks;
    uint32_t now_ms;
    uint32_t last_rx_ms;
    uint8_t link_ok;
    uint8_t stream_on;
    uint8_t status_req;     /* main loop should send telemetry now          */
    uint16_t seq;
    /* AC scale factors: real units per ADC volt (AC component) */
    float ac_v_scale;       /* V per ADC V (e.g. 1.0 Vpk at ADC -> 170 Vpk)   */
    float ac_i_scale;       /* A per ADC V                                    */
    /* AC2 software model */
    float sim_irms_a;       /* model load current, A rms                      */
    float sim_phase_deg;    /* current lags voltage by this angle             */
    /* event queue (filled by protection in ISR context, drained by main loop) */
    char evq[FP_EVQ_LEN][FP_OUT_MAX];
    volatile uint8_t ev_head, ev_tail;
} fp_t;

/* Running sums for one AC window (filled per sample). */
typedef struct {
    uint32_t n;
    double sv, si, svv, sii, svi;
} fp_ac_acc_t;

void fp_init(fp_t *fp, const fp_hooks_t *hooks);

/* Call with the time each tick (ms since boot). Updates link status. */
void fp_tick(fp_t *fp, uint32_t now_ms);

/* DC: one fast sample (for the short-circuit fast trip). va/vb in volts. */
void fp_dc_fast_sample(fp_t *fp, int ch, float vb);

/* DC: end of a measurement window with averaged node voltages. */
void fp_dc_window(fp_t *fp, int ch, float va_avg, float vb_avg, float dt_s);

/* AC: accumulate one sample pair (ADC volts, offset included). */
void fp_ac_accumulate(fp_ac_acc_t *acc, float v_adc, float i_adc);

/* AC: end of window. Computes RMS, real power, PF, energy and protection. */
void fp_ac_window(fp_t *fp, int ch, const fp_ac_acc_t *acc, float dt_s);

/* Physical stop button: everything OFF (faults stay latched). */
void fp_estop(fp_t *fp);

/* Handle one received line. Writes a framed reply into out (always). */
void fp_command(fp_t *fp, const char *line, char *out, int out_len);

/* Build one framed telemetry line for a channel. */
void fp_telemetry(fp_t *fp, int ch, char *out, int out_len);

/* Pop one pending event line; returns 1 if one was copied into out. */
int fp_pop_event(fp_t *fp, char *out, int out_len);

/* Any channel latched? */
int fp_any_fault(const fp_t *fp);

/* Helpers exposed for tests. */
uint8_t fp_checksum(const char *s, int len);
void fp_frame(const char *body, char *out, int out_len);
int fp_fmt_fixed(char *buf, int len, double value, int decimals);

#endif /* FP_CORE_H_ */
