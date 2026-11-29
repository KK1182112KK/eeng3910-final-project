/*
 * fp_sfun.c - Simulink S-function that runs the unchanged firmware core (fp_core.c)
 * inside a Simulink / Simscape model.
 *
 * What is real: fp_core.c is the same source file that is flashed to the STM32. It is
 * compiled unchanged into this MEX file.
 * What is modelled: the ADC (12-bit, VDDA = 3.3 V, 1 LSB rms noise) and the 2 kHz TIM2
 * interrupt, which is mirrored from app_final.c (as in sim/sil/sil_board.c). The circuits
 * are solved by Simscape in the model, not here.
 *
 * Sample time: 1/2000 s (the firmware's 2 kHz sample tick).
 *
 * Input 1 (width 6): node voltages from Simscape, in volts
 *     [VA1 VB1 VA2 VB2 V_PA4 V_PB0]
 * Input 2 (width 4): operator commands as levels; a rising edge sends the line
 *     [SET DC1 ON, SET DC2 ON, RESET DC1, ALLOFF]
 * Output 1 (width 2): GPIO outputs PA6 (DC1) and PA7 (DC2), 0 or 1 -> Simscape switches
 * Output 2 (width 4): channel states DC1 DC2 AC1 AC2 (0 OFF, 1 ON, 2 FAULT)
 * Output 3 (width 4): firmware readings [I_DC1 A, I_DC2 A, AC1 real power W, AC1 PF]
 * Output 4 (width 1): alarm LED
 *
 * Every protocol line the firmware sends (ACK, TRIP events) is written to fp_uart.log.
 */
#define S_FUNCTION_NAME  fp_sfun
#define S_FUNCTION_LEVEL 2

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "simstruc.h"
#include "fp_core.h"

/* constants copied from app_final.c */
#define SAMPLE_HZ      2000u
#define DC_WIN_SAMPLES 200u
#define AC_WIN_SAMPLES 1000u
#define AC_FREQ_HZ     60.0f
#define ADC_MID_V      1.65f
#define VDDA           3.3

static fp_t g_fp;
static int g_gpio[2];
static int g_alarm;
static uint32_t g_samples, g_dc_n, g_ac_n;
static float g_sum_va[2], g_sum_vb[2];
static fp_ac_acc_t g_acc[2];
static double g_prev_cmd[4];
static uint64_t g_rng;
static FILE *g_log;

static void hook_set_output(int ch, int on) { if (ch >= 0 && ch < 2) g_gpio[ch] = on ? 1 : 0; }
static int hook_read_output(int ch) { return (ch >= 0 && ch < 2) ? g_gpio[ch] : 0; }
static void hook_alarm(int active) { g_alarm = active; }

static double urand(void) {
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17;
    return ((g_rng >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static double grand(void) { return sqrt(-2.0 * log(urand())) * cos(6.283185307179586 * urand()); }

/* ADC model: volts -> 12-bit code (1 LSB rms noise) -> volts, as the firmware computes them */
static float adc(double v) {
    long c = lround(v / VDDA * 4095.0 + grand());
    if (c < 0) c = 0;
    if (c > 4095) c = 4095;
    return (float) c * (float) (VDDA / 4095.0);
}

static void log_line(double t, const char *dir, const char *s) {
    if (g_log) fprintf(g_log, "%8.4f %s %s\n", t, dir, s);
}

static void drain_events(double t) {
    char ev[FP_OUT_MAX];
    while (fp_pop_event(&g_fp, ev, sizeof ev)) {
        ev[strcspn(ev, "\r\n")] = 0;
        log_line(t, "<", ev);
    }
}

static void send(double t, const char *line) {
    char out[FP_OUT_MAX];
    log_line(t, ">", line);
    fp_command(&g_fp, line, out, sizeof out);
    out[strcspn(out, "\r\n")] = 0;
    log_line(t, "<", out);
}

static void mdlInitializeSizes(SimStruct *S) {
    ssSetNumSFcnParams(S, 0);
    if (ssGetNumSFcnParams(S) != ssGetSFcnParamsCount(S)) return;
    if (!ssSetNumInputPorts(S, 2)) return;
    ssSetInputPortWidth(S, 0, 6);
    ssSetInputPortWidth(S, 1, 4);
    ssSetInputPortDirectFeedThrough(S, 0, 0); /* outputs depend on state only: no algebraic loop */
    ssSetInputPortDirectFeedThrough(S, 1, 0);
    ssSetInputPortRequiredContiguous(S, 0, 1);
    ssSetInputPortRequiredContiguous(S, 1, 1);
    if (!ssSetNumOutputPorts(S, 4)) return;
    ssSetOutputPortWidth(S, 0, 2);
    ssSetOutputPortWidth(S, 1, 4);
    ssSetOutputPortWidth(S, 2, 4);
    ssSetOutputPortWidth(S, 3, 1);
    ssSetNumSampleTimes(S, 1);
    ssSetOptions(S, SS_OPTION_EXCEPTION_FREE_CODE);
}

static void mdlInitializeSampleTimes(SimStruct *S) {
    ssSetSampleTime(S, 0, 1.0 / SAMPLE_HZ);
    ssSetOffsetTime(S, 0, 0.0);
}

#define MDL_START
static void mdlStart(SimStruct *S) {
    memset(&g_fp, 0, sizeof g_fp);
    g_gpio[0] = g_gpio[1] = 0;
    g_alarm = 0;
    g_samples = g_dc_n = g_ac_n = 0;
    memset(g_sum_va, 0, sizeof g_sum_va);
    memset(g_sum_vb, 0, sizeof g_sum_vb);
    memset(g_acc, 0, sizeof g_acc);
    memset(g_prev_cmd, 0, sizeof g_prev_cmd);
    g_rng = 0x9E3779B97F4A7C15ull;
    fp_hooks_t hooks = { hook_set_output, hook_read_output, hook_alarm };
    fp_init(&g_fp, &hooks);
    if (g_log) fclose(g_log);
    g_log = fopen("fp_uart.log", "w");
    log_line(0, "#", "Simulink + Simscape: unchanged fp_core.c, Simscape circuits, modelled 12-bit ADC");
}

static void mdlOutputs(SimStruct *S, int_T tid) {
    real_T *gpio = ssGetOutputPortRealSignal(S, 0);
    real_T *state = ssGetOutputPortRealSignal(S, 1);
    real_T *meas = ssGetOutputPortRealSignal(S, 2);
    real_T *alarm = ssGetOutputPortRealSignal(S, 3);
    gpio[0] = g_gpio[0];
    gpio[1] = g_gpio[1];
    for (int c = 0; c < 4; c++) state[c] = (real_T) g_fp.ch[c].state;
    meas[0] = g_fp.ch[FP_CH_DC1].i;
    meas[1] = g_fp.ch[FP_CH_DC2].i;
    meas[2] = g_fp.ch[FP_CH_AC1].p;
    meas[3] = g_fp.ch[FP_CH_AC1].pf;
    alarm[0] = g_alarm;
}

#define MDL_UPDATE
static void mdlUpdate(SimStruct *S, int_T tid) {
    const real_T *v = ssGetInputPortRealSignal(S, 0);
    const real_T *cmd = ssGetInputPortRealSignal(S, 1);
    const double t = ssGetT(S);
    static const char *k_cmd[4] = { "SET DC1 ON", "SET DC2 ON", "RESET DC1", "ALLOFF" };

    /* operator commands, as lines arriving on the UART */
    for (int k = 0; k < 4; k++) {
        if (cmd[k] > 0.5 && g_prev_cmd[k] <= 0.5) send(t, k_cmd[k]);
        g_prev_cmd[k] = cmd[k];
    }
    if ((g_samples % 2000u) == 1000u) send(t, "PING"); /* keep the link watchdog fed */

    /* ---- mirror of app_final.c sample_tick() ---- */
    uint32_t n = ++g_samples;
    fp_tick(&g_fp, (uint32_t) ((uint64_t) n * 1000u / SAMPLE_HZ));

    float a1 = adc(v[0]), b1 = adc(v[1]), a2 = adc(v[2]), b2 = adc(v[3]);
    g_sum_va[0] += a1; g_sum_vb[0] += b1;
    g_sum_va[1] += a2; g_sum_vb[1] += b2;
    fp_dc_fast_sample(&g_fp, FP_CH_DC1, b1);
    fp_dc_fast_sample(&g_fp, FP_CH_DC2, b2);
    if (++g_dc_n >= DC_WIN_SAMPLES) {
        const float dt = (float) DC_WIN_SAMPLES / (float) SAMPLE_HZ;
        for (int c = 0; c < 2; c++) {
            fp_dc_window(&g_fp, c, g_sum_va[c] / g_dc_n, g_sum_vb[c] / g_dc_n, dt);
            g_sum_va[c] = g_sum_vb[c] = 0.0f;
        }
        g_dc_n = 0;
    }

    fp_ac_accumulate(&g_acc[0], adc(v[4]), adc(v[5]));
    {   /* AC2 software model, as in app_final.c */
        const float two_pi = 6.2831853f;
        float th = two_pi * AC_FREQ_HZ * (float) (n % 100u) / (float) SAMPLE_HZ;
        float v_pk = 120.0f * 1.41421f / g_fp.ac_v_scale;
        float i_pk = g_fp.sim_irms_a * 1.41421f / g_fp.ac_i_scale;
        float ph = g_fp.sim_phase_deg * (two_pi / 360.0f);
        fp_ac_accumulate(&g_acc[1], ADC_MID_V + v_pk * sinf(th), ADC_MID_V + i_pk * sinf(th - ph));
    }
    if (++g_ac_n >= AC_WIN_SAMPLES) {
        const float dt = (float) AC_WIN_SAMPLES / (float) SAMPLE_HZ;
        fp_ac_window(&g_fp, FP_CH_AC1, &g_acc[0], dt);
        fp_ac_window(&g_fp, FP_CH_AC2, &g_acc[1], dt);
        memset(g_acc, 0, sizeof g_acc);
        g_ac_n = 0;
    }
    if ((n % 200u) == 0u) hook_alarm(fp_any_fault(&g_fp));
    drain_events(t);
}

static void mdlTerminate(SimStruct *S) {
    if (g_log) { fclose(g_log); g_log = NULL; }
}

#ifdef MATLAB_MEX_FILE
#include "simulink.c"
#else
#include "cg_sfun.h"
#endif
