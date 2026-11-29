/* Host-side tests for fp_core.c (gcc -std=c99 -Wall -I../Core/Inc test_fp_core.c ../Core/Src/fp_core.c -lm) */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "fp_core.h"

static int out_state[FP_NUM_CH];
static int alarm_state;
static int fails, checks;

static void set_out(int ch, int on) { out_state[ch] = on; }
static int read_out(int ch) { return out_state[ch]; }
static void alarm_hook(int a) { alarm_state = a; }

#define CHECK(cond, msg)                                         \
    do {                                                         \
        checks++;                                                \
        if (!(cond)) {                                           \
            fails++;                                             \
            printf("FAIL line %d: %s\n", __LINE__, msg);         \
        }                                                        \
    } while (0)

static char out[FP_OUT_MAX];
static const char *cmd(fp_t *fp, const char *s) {
    fp_command(fp, s, out, sizeof out);
    return out;
}

static int pop_find(fp_t *fp, const char *needle) {
    char b[FP_OUT_MAX];
    while (fp_pop_event(fp, b, sizeof b))
        if (strstr(b, needle)) return 1;
    return 0;
}

static void framed(const char *body, char *dst) {
    char tmp[FP_OUT_MAX];
    fp_frame(body, tmp, sizeof tmp);
    tmp[strcspn(tmp, "\r\n")] = 0;
    strcpy(dst, tmp);
}

int main(void) {
    fp_t fp;
    fp_hooks_t h = { set_out, read_out, alarm_hook };
    char buf[FP_OUT_MAX];

    for (int c = 0; c < FP_NUM_CH; c++) out_state[c] = 1; /* pretend pins came up high */
    fp_init(&fp, &h);
    CHECK(out_state[0] == 0 && out_state[1] == 0, "power-up drives DC outputs OFF");
    CHECK(fp.ch[0].state == FP_OFF && fp.ch[3].state == FP_OFF, "power-up states OFF");

    /* formatter */
    fp_fmt_fixed(buf, sizeof buf, 3.14159, 3);
    CHECK(strcmp(buf, "3.142") == 0, "fmt 3.142");
    fp_fmt_fixed(buf, sizeof buf, -0.0004, 3);
    CHECK(strcmp(buf, "0.000") == 0, "fmt -0 -> 0.000");
    fp_fmt_fixed(buf, sizeof buf, -2.5, 1);
    CHECK(strcmp(buf, "-2.5") == 0, "fmt negative");
    fp_fmt_fixed(buf, sizeof buf, 0.000123, 6);
    CHECK(strcmp(buf, "0.000123") == 0, "fmt leading zeros");

    /* checksum / frame */
    fp_frame("PING", buf, sizeof buf);
    CHECK(strncmp(buf, "$PING*", 6) == 0 && strstr(buf, "\r\n"), "frame format");

    fp_tick(&fp, 1000);
    CHECK(fp.link_ok == 0, "no link before any command");

    /* typed command */
    fp.now_ms = 1000;
    CHECK(strstr(cmd(&fp, "set dc1 on"), "ACK") && strstr(out, "SET,DC1,ON,OUT_ON"), "manual SET ON acked with read-back");
    CHECK(out_state[0] == 1, "DC1 output high");
    CHECK(out_state[1] == 0, "DC2 untouched");

    /* framed command with good and bad checksum */
    char f[FP_OUT_MAX];
    framed("SET,DC2,ON", f);
    CHECK(strstr(cmd(&fp, f), "ACK") != NULL, "framed SET DC2 ON");
    CHECK(out_state[1] == 1, "DC2 on");
    f[strlen(f) - 1] = (f[strlen(f) - 1] == '0') ? '1' : '0';
    CHECK(strstr(cmd(&fp, f), "NAK") && strstr(out, "CHECKSUM"), "bad checksum rejected");

    /* SET OFF on DC1 does not affect DC2 */
    cmd(&fp, "SET,DC1,OFF");
    CHECK(out_state[0] == 0 && out_state[1] == 1, "DC1 off, DC2 stays on");
    cmd(&fp, "SET,DC1,ON");

    /* DC measurement: VA 3.25 V, VB = 3 mA * 470 = 1.41 V */
    fp_dc_window(&fp, 0, 3.25f, 1.41f, 0.1f);
    CHECK(fabsf(fp.ch[0].i - 0.003f) < 1e-5f, "DC current from shunt");
    CHECK(fabsf(fp.ch[0].v - 1.84f) < 1e-4f, "DC load voltage VA-VB");
    CHECK(fabsf(fp.ch[0].p - 1.84f * 0.003f) < 1e-6f, "DC power");
    CHECK(fp.ch[0].e_wh > 0.0, "energy accumulates");
    double e1 = fp.ch[0].e_wh;
    CHECK(fabs(e1 - 1.84 * 0.003 * 0.1 / 3600.0) < 1e-12, "energy = P dt / 3600");

    /* overcurrent needs 3 consecutive windows (limit 5 mA) */
    fp_dc_window(&fp, 0, 3.2f, 2.82f, 0.1f); /* 6 mA */
    fp_dc_window(&fp, 0, 3.2f, 2.82f, 0.1f);
    CHECK(fp.ch[0].state == FP_ON, "not tripped after 2 windows");
    fp_dc_window(&fp, 0, 3.2f, 1.41f, 0.1f); /* back to 3 mA resets the count */
    fp_dc_window(&fp, 0, 3.2f, 2.82f, 0.1f);
    fp_dc_window(&fp, 0, 3.2f, 2.82f, 0.1f);
    CHECK(fp.ch[0].state == FP_ON, "count resets when current drops");
    fp_dc_window(&fp, 0, 3.2f, 2.82f, 0.1f);
    CHECK(fp.ch[0].state == FP_FAULT, "trips on 3rd consecutive window");
    CHECK(out_state[0] == 0, "trip opens DC1");
    CHECK(out_state[1] == 1, "trip does not touch DC2");
    CHECK(alarm_state == 1, "alarm on");
    CHECK(pop_find(&fp, "TRIP,DC1,OVER"), "trip event queued");

    /* latched: ON refused, OFF does not clear, RESET -> OFF, then ON allowed */
    CHECK(strstr(cmd(&fp, "SET,DC1,ON"), "NAK") && strstr(out, "FAULT_LATCHED"), "ON rejected while latched");
    CHECK(out_state[0] == 0, "still open");
    cmd(&fp, "SET,DC1,OFF");
    CHECK(fp.ch[0].state == FP_FAULT, "OFF does not clear fault");
    CHECK(strstr(cmd(&fp, "RESET,DC2"), "NOT_FAULTED"), "reset on healthy channel rejected");
    CHECK(strstr(cmd(&fp, "RESET,DC1"), "ACK") && fp.ch[0].state == FP_OFF, "reset -> OFF");
    CHECK(out_state[0] == 0, "reset does not energize");
    CHECK(alarm_state == 0, "alarm clears when no faults");
    CHECK(strstr(cmd(&fp, "SET,DC1,ON"), "ACK") && out_state[0] == 1, "ON allowed after reset");

    /* fast trip: 4 samples above 2x limit (10 mA = 4.7 V... use rs 100) */
    cmd(&fp, "RS,DC1,100");
    CHECK(fabsf(fp.ch[0].rs_ohm - 100.0f) < 1e-3f, "RS command");
    for (int k = 0; k < 3; k++) fp_dc_fast_sample(&fp, 0, 1.2f); /* 12 mA */
    CHECK(fp.ch[0].state == FP_ON, "no fast trip after 3 samples");
    fp_dc_fast_sample(&fp, 0, 1.2f);
    CHECK(fp.ch[0].state == FP_FAULT && out_state[0] == 0, "fast trip after 4 samples");
    CHECK(pop_find(&fp, "TRIP,DC1,FAST"), "fast trip event");
    cmd(&fp, "RESET,DC1");
    cmd(&fp, "RS,DC1,470");

    /* LIMIT command in mA */
    CHECK(strstr(cmd(&fp, "LIMIT,DC2,4.5"), "ACK,") && fabsf(fp.ch[1].limit_a - 0.0045f) < 1e-7f, "LIMIT mA");
    CHECK(strstr(cmd(&fp, "LIMIT,DC2,-1"), "NAK"), "negative limit rejected");

    /* zero offset tracking while OFF */
    cmd(&fp, "SET,DC1,OFF");
    for (int k = 0; k < 60; k++) fp_dc_window(&fp, 0, 0.0f, 0.004f, 0.1f);
    CHECK(fabsf(fp.ch[0].vb_zero - 0.004f) < 0.0005f, "zero offset learned while OFF");
    CHECK(fp.ch[0].i < 1e-6f, "OFF current reads ~0 after offset");

    /* ALL OFF */
    cmd(&fp, "SET,DC1,ON");
    cmd(&fp, "SET,AC1,ON");
    CHECK(strstr(cmd(&fp, "ALLOFF"), "ALLOFF,OFF,OFF,OFF,OFF"), "ALLOFF reports all OFF");
    CHECK(out_state[0] == 0 && out_state[1] == 0, "ALLOFF opens both DC");

    /* AC: v = 1.65 + 1.0 sin, i = 1.65 + 0.936 sin(-20.6 deg), 60 Hz at 2 kHz, 0.5 s */
    cmd(&fp, "SET,AC1,ON");
    fp_ac_acc_t acc = { 0 };
    double ph = -20.6 * M_PI / 180.0;
    for (int k = 0; k < 1000; k++) {
        double t = k / 2000.0;
        fp_ac_accumulate(&acc, (float) (1.65 + 1.0 * sin(2 * M_PI * 60 * t)),
                         (float) (1.65 + 0.936 * sin(2 * M_PI * 60 * t + ph)));
    }
    fp_ac_window(&fp, FP_CH_AC1, &acc, 0.5f);
    printf("AC1: Vrms=%.2f Irms=%.4f P=%.2f S=%.2f PF=%.4f\n", fp.ch[2].v, fp.ch[2].i, fp.ch[2].p, fp.ch[2].s,
           fp.ch[2].pf);
    CHECK(fabsf(fp.ch[2].v - 120.0f) < 0.5f, "AC Vrms 120");
    CHECK(fabsf(fp.ch[2].i - 0.936f) < 0.005f, "AC Irms 0.936");
    CHECK(fabsf(fp.ch[2].pf - (float) cos(ph)) < 0.005f, "AC PF = cos(phase)");
    CHECK(fp.ch[2].p < fp.ch[2].s, "real power < apparent power");

    /* AC OFF: voltage still shown, current zero */
    cmd(&fp, "SET,AC1,OFF");
    fp_ac_window(&fp, FP_CH_AC1, &acc, 0.5f);
    CHECK(fp.ch[2].v > 100.0f && fp.ch[2].i == 0.0f && fp.ch[2].p == 0.0f, "virtual relay open");

    /* AC overcurrent: limit 0.9 A, 2 windows */
    cmd(&fp, "LIMIT,AC1,900");
    cmd(&fp, "SET,AC1,ON");
    fp_ac_window(&fp, FP_CH_AC1, &acc, 0.5f);
    CHECK(fp.ch[2].state == FP_ON, "AC no trip after 1 window");
    fp_ac_window(&fp, FP_CH_AC1, &acc, 0.5f);
    CHECK(fp.ch[2].state == FP_FAULT, "AC trips after 2 windows");

    /* SIM command only on AC2 */
    CHECK(strstr(cmd(&fp, "SIM,AC2,1500"), "ACK") && fabsf(fp.sim_irms_a - 1.5f) < 1e-6f, "SIM AC2");
    CHECK(strstr(cmd(&fp, "SIM,DC1,10"), "NAK"), "SIM on DC rejected");

    /* E-stop */
    cmd(&fp, "SET,DC2,ON");
    fp_estop(&fp);
    CHECK(out_state[1] == 0 && fp.ch[1].state == FP_OFF, "e-stop turns DC2 OFF");
    CHECK(fp.ch[2].state == FP_FAULT, "e-stop keeps fault latched");

    /* link timeout */
    while (fp_pop_event(&fp, buf, sizeof buf)) {}
    fp_tick(&fp, fp.last_rx_ms + 100);
    CHECK(fp.link_ok == 1, "link OK after command");
    fp_tick(&fp, fp.last_rx_ms + FP_LINK_TIMEOUT_MS + 1);
    CHECK(fp.link_ok == 0, "link lost after timeout");
    CHECK(fp_pop_event(&fp, buf, sizeof buf) && strstr(buf, "LINK,LOST"), "link lost event");
    /* protection still works with the link lost */
    cmd(&fp, "PING"); /* note: PING restores link; test with a fresh trip instead */
    fp_tick(&fp, fp.last_rx_ms + FP_LINK_TIMEOUT_MS + 5);
    fp.ch[1].state = FP_ON;
    out_state[1] = 1;
    for (int k = 0; k < 3; k++) fp_dc_window(&fp, 1, 3.2f, 2.82f, 0.1f);
    CHECK(fp.ch[1].state == FP_FAULT && out_state[1] == 0, "trip works while link is lost");

    /* telemetry format */
    fp_telemetry(&fp, 0, buf, sizeof buf);
    printf("TEL: %s", buf);
    CHECK(strncmp(buf, "$CH,", 4) == 0, "telemetry prefix");
    {
        char *star = strrchr(buf, '*');
        unsigned want = 0;
        sscanf(star + 1, "%2X", &want);
        CHECK(fp_checksum(buf + 1, (int) (star - buf - 1)) == want, "telemetry checksum valid");
    }
    CHECK(strstr(cmd(&fp, "FOO,DC1"), "NAK") && strstr(out, "UNKNOWN"), "unknown command");
    CHECK(strstr(cmd(&fp, "SET,XX9,ON"), "NAK") && strstr(out, "CHANNEL"), "unknown channel");

    printf("%d/%d checks passed\n", checks - fails, checks);
    return fails ? 1 : 0;
}
