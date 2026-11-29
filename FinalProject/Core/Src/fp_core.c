/*
 * fp_core.c
 *
 * EENG 3910 Final Project - hardware-independent core.
 * See fp_core.h for the overview and docs/PROTOCOL.md for the message format.
 */

#include "fp_core.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DC_FAST_TRIP_FACTOR   2.0f   /* fast trip when I > 2 x limit ...        */
#define DC_FAST_TRIP_SAMPLES  4      /* ... for this many consecutive samples   */
#define DC_ZERO_SETTLE_WIN    3      /* wait windows after OFF before tracking  */
#define DC_ZERO_MAX_V         0.050f /* ignore offsets larger than this         */

static const char *k_names[FP_NUM_CH] = { "DC1", "DC2", "AC1", "AC2" };

/* ------------------------------------------------------------------------ */
/* Small helpers                                                             */
/* ------------------------------------------------------------------------ */

uint8_t fp_checksum(const char *s, int len) {
    uint8_t c = 0;
    for (int k = 0; k < len; k++) c ^= (uint8_t) s[k];
    return c;
}

/* "$<body>*<hh>\r\n" */
void fp_frame(const char *body, char *out, int out_len) {
    int n = (int) strlen(body);
    snprintf(out, (size_t) out_len, "$%s*%02X\r\n", body, fp_checksum(body, n));
}

/* Fixed-point formatter so the firmware does not depend on printf float support. */
int fp_fmt_fixed(char *buf, int len, double value, int decimals) {
    static const uint32_t pow10[] = { 1, 10, 100, 1000, 10000, 100000, 1000000 };
    if (decimals < 0) decimals = 0;
    if (decimals > 6) decimals = 6;
    int neg = value < 0;
    double a = neg ? -value : value;
    if (a > 4.0e9) a = 4.0e9; /* keep within 32 bits */
    double scaled = a * pow10[decimals] + 0.5;
    uint64_t total = (uint64_t) scaled;
    uint32_t ip = (uint32_t) (total / pow10[decimals]);
    uint32_t fp = (uint32_t) (total % pow10[decimals]);
    if (total == 0) neg = 0; /* no "-0.000" */
    if (decimals == 0) return snprintf(buf, (size_t) len, "%s%lu", neg ? "-" : "", (unsigned long) ip);
    return snprintf(buf, (size_t) len, "%s%lu.%0*lu", neg ? "-" : "", (unsigned long) ip, decimals,
                    (unsigned long) fp);
}

static const char *state_str(fp_state_t s) {
    switch (s) {
    case FP_ON: return "ON";
    case FP_FAULT: return "FAULT";
    default: return "OFF";
    }
}

static void push_event(fp_t *fp, const char *body_tail) {
    uint8_t next = (uint8_t) ((fp->ev_head + 1) % FP_EVQ_LEN);
    if (next == fp->ev_tail) return; /* queue full: drop (telemetry still shows state) */
    char body[FP_OUT_MAX];
    snprintf(body, sizeof body, "EVT,%u,%lu,%s", (unsigned) fp->seq++, (unsigned long) fp->now_ms, body_tail);
    fp_frame(body, fp->evq[fp->ev_head], FP_OUT_MAX);
    fp->ev_head = next;
}

int fp_pop_event(fp_t *fp, char *out, int out_len) {
    if (fp->ev_tail == fp->ev_head) return 0;
    strncpy(out, fp->evq[fp->ev_tail], (size_t) out_len - 1);
    out[out_len - 1] = '\0';
    fp->ev_tail = (uint8_t) ((fp->ev_tail + 1) % FP_EVQ_LEN);
    return 1;
}

int fp_any_fault(const fp_t *fp) {
    for (int c = 0; c < FP_NUM_CH; c++)
        if (fp->ch[c].state == FP_FAULT) return 1;
    return 0;
}

static void drive(fp_t *fp, int c, int on) {
    if (!fp->ch[c].is_ac && fp->hooks.set_output) fp->hooks.set_output(c, on);
}

static int actual_on(fp_t *fp, int c) {
    if (!fp->ch[c].is_ac && fp->hooks.read_output) return fp->hooks.read_output(c);
    return fp->ch[c].state == FP_ON; /* AC switches are virtual */
}

static void trip(fp_t *fp, int c, float i_now, const char *kind) {
    fp_channel_t *ch = &fp->ch[c];
    drive(fp, c, 0); /* open the switch first, report after */
    ch->state = FP_FAULT;
    ch->trip_current_a = i_now;
    ch->over_count = 0;
    ch->fast_count = 0;
    if (fp->hooks.alarm) fp->hooks.alarm(1);
    char t[64], l[24], tail[96];
    fp_fmt_fixed(t, sizeof t, i_now * 1000.0, 3);
    fp_fmt_fixed(l, sizeof l, ch->limit_a * 1000.0, 3);
    snprintf(tail, sizeof tail, "TRIP,%s,%s,%s,%s", ch->name, kind, t, l);
    push_event(fp, tail);
}

/* ------------------------------------------------------------------------ */
/* Init and time                                                             */
/* ------------------------------------------------------------------------ */

void fp_init(fp_t *fp, const fp_hooks_t *hooks) {
    memset(fp, 0, sizeof *fp);
    if (hooks) fp->hooks = *hooks;
    for (int c = 0; c < FP_NUM_CH; c++) {
        fp_channel_t *ch = &fp->ch[c];
        ch->name = k_names[c];
        ch->is_ac = (c >= FP_CH_AC1);
        ch->state = FP_OFF;
        ch->pf = ch->is_ac ? 0.0f : 1.0f;
        if (ch->is_ac) {
            ch->limit_a = 1.200f; /* A rms */
            ch->confirm_n = 2;    /* 2 x 0.5 s windows */
        } else {
            ch->limit_a = 0.005f; /* 5 mA; set after measuring the real loads */
            ch->confirm_n = 3;    /* 3 x 100 ms windows */
            ch->rs_ohm = 470.0f;  /* replace with the DMM value (RS command) */
        }
        drive(fp, c, 0); /* defined OFF state at power-up */
    }
    fp->ch[FP_CH_AC1].real_input = 1;
    fp->ch[FP_CH_AC2].real_input = 0;
    fp->ac_v_scale = 169.706f; /* 1.0 V peak at the ADC  -> 120 V rms            */
    fp->ac_i_scale = 1.41421f; /* 1.0 V peak at the ADC  -> 1.0 A rms            */
    fp->sim_irms_a = 0.60f;
    fp->sim_phase_deg = 30.0f; /* PF = cos(30 deg) = 0.866 */
    fp->stream_on = 1;
    if (fp->hooks.alarm) fp->hooks.alarm(0);
}

void fp_tick(fp_t *fp, uint32_t now_ms) {
    fp->now_ms = now_ms;
    uint8_t ok = (fp->last_rx_ms != 0) && ((uint32_t) (now_ms - fp->last_rx_ms) < FP_LINK_TIMEOUT_MS);
    if (ok != fp->link_ok) {
        fp->link_ok = ok;
        push_event(fp, ok ? "LINK,OK" : "LINK,LOST"); /* protection keeps running either way */
    }
}

/* ------------------------------------------------------------------------ */
/* Measurement and protection                                                */
/* ------------------------------------------------------------------------ */

void fp_dc_fast_sample(fp_t *fp, int c, float vb) {
    fp_channel_t *ch = &fp->ch[c];
    if (ch->state != FP_ON || ch->rs_ohm <= 0.0f) {
        ch->fast_count = 0;
        return;
    }
    float i = (vb - ch->vb_zero) / ch->rs_ohm;
    if (i > DC_FAST_TRIP_FACTOR * ch->limit_a) {
        if (++ch->fast_count >= DC_FAST_TRIP_SAMPLES) trip(fp, c, i, "FAST");
    } else {
        ch->fast_count = 0;
    }
}

void fp_dc_window(fp_t *fp, int c, float va, float vb, float dt_s) {
    fp_channel_t *ch = &fp->ch[c];
    if (ch->state != FP_ON) {
        /* Switch open: learn the zero-current offset of the shunt node. */
        if (ch->off_windows < 0xFFFF) ch->off_windows++;
        if (ch->off_windows > DC_ZERO_SETTLE_WIN && vb < DC_ZERO_MAX_V && vb > -DC_ZERO_MAX_V)
            ch->vb_zero = 0.9f * ch->vb_zero + 0.1f * vb;
    } else {
        ch->off_windows = 0;
    }
    float i = (ch->rs_ohm > 0.0f) ? (vb - ch->vb_zero) / ch->rs_ohm : 0.0f;
    if (i < 0.0f) i = 0.0f;
    float v = va - vb;
    if (v < 0.0f) v = 0.0f;
    ch->v = v;
    ch->i = i;
    ch->p = v * i;
    ch->s = ch->p;
    ch->pf = 1.0f;
    ch->e_wh += (double) ch->p * dt_s / 3600.0;

    if (ch->state == FP_ON) {
        if (i > ch->limit_a) {
            if (++ch->over_count >= ch->confirm_n) trip(fp, c, i, "OVER");
        } else {
            ch->over_count = 0;
        }
    } else {
        ch->over_count = 0;
    }
}

void fp_ac_accumulate(fp_ac_acc_t *a, float v, float i) {
    a->n++;
    a->sv += v;
    a->si += i;
    a->svv += (double) v * v;
    a->sii += (double) i * i;
    a->svi += (double) v * i;
}

void fp_ac_window(fp_t *fp, int c, const fp_ac_acc_t *a, float dt_s) {
    fp_channel_t *ch = &fp->ch[c];
    if (a->n == 0) return;
    double n = (double) a->n;
    double mv = a->sv / n, mi = a->si / n;
    double var_v = a->svv / n - mv * mv;     /* removes the 1.65 V offset */
    double var_i = a->sii / n - mi * mi;
    double cov = a->svi / n - mv * mi;       /* mean of v(t) i(t), AC parts */
    double vrms = sqrt(var_v > 0 ? var_v : 0) * fp->ac_v_scale;
    double irms = sqrt(var_i > 0 ? var_i : 0) * fp->ac_i_scale;
    double p = cov * fp->ac_v_scale * fp->ac_i_scale;

    ch->v = (float) vrms;
    if (ch->state == FP_ON) {
        /* virtual relay closed: load current flows */
        ch->i = (float) irms;
        ch->p = (float) p;
        ch->s = (float) (vrms * irms);
        ch->pf = ch->s > 1e-6f ? ch->p / ch->s : 0.0f;
    } else {
        /* virtual relay open: line voltage present, no current */
        ch->i = 0.0f;
        ch->p = 0.0f;
        ch->s = 0.0f;
        ch->pf = 0.0f;
    }
    if (ch->p > 0.0f) ch->e_wh += (double) ch->p * dt_s / 3600.0; /* energy from REAL power */

    if (ch->state == FP_ON) {
        if ((float) irms > ch->limit_a) {
            if (++ch->over_count >= ch->confirm_n) trip(fp, c, (float) irms, "OVER");
        } else {
            ch->over_count = 0;
        }
    } else {
        ch->over_count = 0;
    }
}

void fp_estop(fp_t *fp) {
    for (int c = 0; c < FP_NUM_CH; c++) {
        if (fp->ch[c].state == FP_ON) {
            drive(fp, c, 0);
            fp->ch[c].state = FP_OFF;
        }
    }
    push_event(fp, "ESTOP,ALL,OFF");
}

/* ------------------------------------------------------------------------ */
/* Protocol                                                                  */
/* ------------------------------------------------------------------------ */

static int find_ch(const char *tok) {
    for (int c = 0; c < FP_NUM_CH; c++)
        if (strcmp(tok, k_names[c]) == 0) return c;
    return -1;
}

static void reply(fp_t *fp, char *out, int out_len, const char *kind, const char *tail) {
    char body[FP_OUT_MAX];
    snprintf(body, sizeof body, "%s,%u,%s", kind, (unsigned) fp->seq++, tail);
    fp_frame(body, out, out_len);
}

void fp_command(fp_t *fp, const char *line_in, char *out, int out_len) {
    char line[FP_LINE_MAX];
    int n = 0;
    /* copy without CR/LF and surrounding spaces */
    while (*line_in == ' ' || *line_in == '\t') line_in++;
    for (; *line_in && *line_in != '\r' && *line_in != '\n' && n < FP_LINE_MAX - 1; line_in++) line[n++] = *line_in;
    while (n > 0 && (line[n - 1] == ' ' || line[n - 1] == '\t')) n--;
    line[n] = '\0';

    char *body = line;
    if (line[0] == '$') {
        /* framed: $BODY*HH - checksum must match */
        char *star = strrchr(line, '*');
        if (!star || strlen(star) != 3) {
            reply(fp, out, out_len, "NAK", "FRAME");
            return;
        }
        unsigned int want = (unsigned int) strtoul(star + 1, NULL, 16);
        int blen = (int) (star - (line + 1));
        if (fp_checksum(line + 1, blen) != (uint8_t) want) {
            reply(fp, out, out_len, "NAK", "CHECKSUM");
            return;
        }
        *star = '\0';
        body = line + 1;
    } else {
        /* typed in a terminal: allow spaces and lower case */
        for (char *q = line; *q; q++) {
            if (*q == ' ') *q = ',';
            *q = (char) toupper((unsigned char) *q);
        }
    }
    if (body[0] == '\0') {
        reply(fp, out, out_len, "NAK", "EMPTY");
        return;
    }

    /* tokenize */
    char *tok[6] = { 0 };
    int nt = 0;
    for (char *p = strtok(body, ","); p && nt < 6; p = strtok(NULL, ",")) tok[nt++] = p;
    if (nt == 0) { /* e.g. a line of only commas */
        reply(fp, out, out_len, "NAK", "EMPTY");
        return;
    }

    fp->last_rx_ms = fp->now_ms ? fp->now_ms : 1; /* any valid command = link alive */
    if (!fp->link_ok) fp_tick(fp, fp->now_ms);

    char tail[FP_OUT_MAX];
    const char *cmd = tok[0];

    if (strcmp(cmd, "PING") == 0) {
        reply(fp, out, out_len, "ACK", "PING");
        return;
    }
    if (strcmp(cmd, "ALLOFF") == 0) {
        for (int c = 0; c < FP_NUM_CH; c++) {
            if (fp->ch[c].state == FP_ON) {
                drive(fp, c, 0);
                fp->ch[c].state = FP_OFF;
            }
        }
        snprintf(tail, sizeof tail, "ALLOFF,%s,%s,%s,%s", state_str(fp->ch[0].state), state_str(fp->ch[1].state),
                 state_str(fp->ch[2].state), state_str(fp->ch[3].state));
        reply(fp, out, out_len, "ACK", tail);
        return;
    }
    if (strcmp(cmd, "STATUS") == 0) {
        fp->status_req = 1;
        reply(fp, out, out_len, "ACK", "STATUS");
        return;
    }
    if (strcmp(cmd, "EZERO") == 0) {
        for (int c = 0; c < FP_NUM_CH; c++) fp->ch[c].e_wh = 0.0;
        reply(fp, out, out_len, "ACK", "EZERO");
        return;
    }
    if (strcmp(cmd, "STREAM") == 0 && nt >= 2) {
        if (strcmp(tok[1], "ON") == 0) fp->stream_on = 1;
        else if (strcmp(tok[1], "OFF") == 0) fp->stream_on = 0;
        else {
            reply(fp, out, out_len, "NAK", "STREAM,ARG");
            return;
        }
        snprintf(tail, sizeof tail, "STREAM,%s", fp->stream_on ? "ON" : "OFF");
        reply(fp, out, out_len, "ACK", tail);
        return;
    }
    if (strcmp(cmd, "HELP") == 0) {
        reply(fp, out, out_len, "ACK",
              "HELP,SET ch ON|OFF;ALLOFF;RESET ch;LIMIT ch mA;RS ch ohm;SIM AC2 mA;EZERO;STREAM ON|OFF;STATUS;PING");
        return;
    }

    /* commands that need a channel */
    int c = (nt >= 2) ? find_ch(tok[1]) : -1;
    if (c < 0) {
        snprintf(tail, sizeof tail, "%s,CHANNEL", cmd);
        reply(fp, out, out_len, "NAK", tail);
        return;
    }
    fp_channel_t *ch = &fp->ch[c];

    if (strcmp(cmd, "SET") == 0 && nt >= 3) {
        if (strcmp(tok[2], "ON") == 0) {
            if (ch->state == FP_FAULT) {
                snprintf(tail, sizeof tail, "SET,%s,ON,FAULT_LATCHED", ch->name);
                reply(fp, out, out_len, "NAK", tail);
                return;
            }
            ch->over_count = 0;
            ch->fast_count = 0;
            ch->state = FP_ON;
            drive(fp, c, 1);
        } else if (strcmp(tok[2], "OFF") == 0) {
            if (ch->state == FP_ON) ch->state = FP_OFF; /* OFF never clears a fault */
            drive(fp, c, 0);
        } else {
            reply(fp, out, out_len, "NAK", "SET,ARG");
            return;
        }
        /* acknowledge with the state read back from the hardware */
        snprintf(tail, sizeof tail, "SET,%s,%s,%s", ch->name, state_str(ch->state), actual_on(fp, c) ? "OUT_ON" : "OUT_OFF");
        reply(fp, out, out_len, "ACK", tail);
        return;
    }
    if (strcmp(cmd, "RESET") == 0) {
        if (ch->state != FP_FAULT) {
            snprintf(tail, sizeof tail, "RESET,%s,NOT_FAULTED", ch->name);
            reply(fp, out, out_len, "NAK", tail);
            return;
        }
        ch->state = FP_OFF; /* never straight back to ON: operator must send SET ON */
        drive(fp, c, 0);
        if (!fp_any_fault(fp) && fp->hooks.alarm) fp->hooks.alarm(0);
        snprintf(tail, sizeof tail, "RESET,%s,OFF", ch->name);
        reply(fp, out, out_len, "ACK", tail);
        return;
    }
    if ((strcmp(cmd, "LIMIT") == 0 || strcmp(cmd, "RS") == 0 || strcmp(cmd, "SIM") == 0) && nt >= 3) {
        char *end = NULL;
        double val = strtod(tok[2], &end);
        if (end == tok[2] || val <= 0.0 || val > 100000.0) {
            snprintf(tail, sizeof tail, "%s,%s,VALUE", cmd, ch->name);
            reply(fp, out, out_len, "NAK", tail);
            return;
        }
        char num[24];
        if (strcmp(cmd, "LIMIT") == 0) {
            ch->limit_a = (float) (val / 1000.0); /* value in mA */
            fp_fmt_fixed(num, sizeof num, ch->limit_a * 1000.0, 3);
        } else if (strcmp(cmd, "RS") == 0) {
            if (ch->is_ac) {
                reply(fp, out, out_len, "NAK", "RS,DC_ONLY");
                return;
            }
            ch->rs_ohm = (float) val;
            fp_fmt_fixed(num, sizeof num, ch->rs_ohm, 2);
        } else {
            if (c != FP_CH_AC2) {
                reply(fp, out, out_len, "NAK", "SIM,AC2_ONLY");
                return;
            }
            fp->sim_irms_a = (float) (val / 1000.0);
            fp_fmt_fixed(num, sizeof num, fp->sim_irms_a * 1000.0, 1);
        }
        snprintf(tail, sizeof tail, "%s,%s,%s", cmd, ch->name, num);
        reply(fp, out, out_len, "ACK", tail);
        return;
    }

    snprintf(tail, sizeof tail, "%s,UNKNOWN", cmd);
    reply(fp, out, out_len, "NAK", tail);
}

void fp_telemetry(fp_t *fp, int c, char *out, int out_len) {
    fp_channel_t *ch = &fp->ch[c];
    char v[24], i[24], p[24], e[24], l[24], s[24], pf[24], body[256];
    fp_fmt_fixed(v, sizeof v, ch->v, ch->is_ac ? 2 : 4);
    fp_fmt_fixed(i, sizeof i, ch->i * 1000.0, 3);
    fp_fmt_fixed(p, sizeof p, ch->p, ch->is_ac ? 3 : 6);
    fp_fmt_fixed(e, sizeof e, ch->e_wh, 6);
    fp_fmt_fixed(l, sizeof l, ch->limit_a * 1000.0, 3);
    fp_fmt_fixed(s, sizeof s, ch->s, ch->is_ac ? 3 : 6);
    fp_fmt_fixed(pf, sizeof pf, ch->pf, 3);
    const char *src = ch->is_ac ? (ch->real_input ? "REAL" : "SIM") : "DC";
    snprintf(body, sizeof body, "CH,%u,%lu,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s", (unsigned) fp->seq++,
             (unsigned long) fp->now_ms, ch->name, state_str(ch->state), v, i, p, e, l, s, pf, src,
             fp->link_ok ? "LINK" : "NOLINK");
    fp_frame(body, out, out_len);
}
