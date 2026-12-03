/*
 * proto_sil.c - software-in-the-loop test bench for the presented prototype.
 *
 * Compiles the prototype firmware (application .c files in Core/Src)
 * UNCHANGED on a PC, together with:
 *   - stand-ins for the HAL calls it uses (stubs/main.h),
 *   - a time base: TIM3 period interrupt every 20 ms, ADC conversions in
 *     discontinuous mode, UART transmit/receive by interrupt at 115200 baud,
 *   - a plant model of the two DC channels (supply, load, MOSFET, 47k/10k
 *     voltage dividers, ACS712-20A behind a 10k/15k divider, 12-bit ADC),
 *   - an ESP32 model that sends PING every second and scripted commands.
 *
 * Every scenario runs in its own child process, starting from reset.
 * Model values that are assumptions (supply, load resistance, sensor noise)
 * are listed in README.md. Nothing here replaces a bench measurement.
 *
 * Build and run: ./run.sh       (results in results/)
 * Compare two firmware versions output by output: ./equiv.sh
 */
#define _GNU_SOURCE
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "main.h"

/* ------------------------------------------------------------------ */
/* Time base                                                           */
/* ------------------------------------------------------------------ */
#define STEP_US        50u        /* one pass of the main loop          */
#define TIM3_PERIOD_US 20000u     /* 80 MHz / 8000 / 200 = 50 Hz        */
#define ADC_CONV_US    5u         /* one discontinuous conversion        */
#define UART_BYTE_US   87u        /* 10 bits at 115200 baud              */

static uint64_t t_us;             /* simulated time                      */
static uint64_t end_us;           /* scenario end                        */

uint32_t HAL_GetTick(void) { return (uint32_t)(t_us / 1000u); }

/* ------------------------------------------------------------------ */
/* Plant model (values marked ASSUMED are not from the prototype files) */
/* ------------------------------------------------------------------ */
typedef struct {
    double vs;          /* load supply, V                 ASSUMED 5.0 V   */
    double r_load;      /* load resistance, ohm           ASSUMED 25 ohm  */
    double r_on;        /* MOSFET on resistance, ohm      ASSUMED 0.05    */
    double zero_v;      /* ACS712 output at 0 A (VCC/2), V                 */
    double drift_v;     /* zero drift added after calibration, V          */
    double noise_mv;    /* ACS712 output noise, mV rms    ASSUMED 2 mV    */
    int disconnected;   /* sensor output open (reads 0 V)                 */
} dc_plant_t;

static dc_plant_t plant[2];
static int sil_seed = 1;

static double gauss(void)
{
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}

/* GPIO */
GPIO_TypeDef sil_gpioa = {0}, sil_gpiob = {1}, sil_gpioc = {2};
static uint16_t gpio_out[3];
static int reset_button_pressed;  /* PB7 active low */

/* Trace mode (SIL_TRACE=1): every output change and every UART transmission
 * is printed with its time, and every pin write goes into a running hash.
 * equiv.sh compares these traces between two firmware builds. */
static int sil_trace;
static uint64_t trace_hash = 1469598103934665603ull;
static void trace_mix(uint64_t v) { trace_hash = (trace_hash ^ v) * 1099511628211ull; }

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s)
{
    uint16_t before = gpio_out[port->id];
    if (s) gpio_out[port->id] |= pin; else gpio_out[port->id] &= (uint16_t)~pin;
    if (sil_trace) {
        trace_mix(t_us); trace_mix(((uint64_t)port->id << 32) | ((uint64_t)pin << 1) | (s ? 1u : 0u));
        if (gpio_out[port->id] != before)
            printf("T %llu GPIO%c %04x\n", (unsigned long long)t_us, 'A' + port->id, gpio_out[port->id]);
    }
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    if (port == GPIOB && pin == GPIO_PIN_7) return reset_button_pressed ? GPIO_PIN_RESET : GPIO_PIN_SET;
    return (gpio_out[port->id] & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
static int out_on(int ch) { return (gpio_out[1] & (ch == 0 ? GPIO_PIN_3 : GPIO_PIN_4)) != 0; }
static int alarm_on(void) { return (gpio_out[1] & GPIO_PIN_5) != 0; }

double sil_true_current(int ch)
{
    dc_plant_t *p = &plant[ch];
    return out_on(ch) ? p->vs / (p->r_load + p->r_on) : 0.0;
}

static uint16_t adc_code(double v)
{
    double c = floor(v / 3.3 * 4095.0 + 0.5);
    if (c < 0) c = 0;
    if (c > 4095) c = 4095;
    return (uint16_t)c;
}

/* ADC rank order from adc.c: CH5 PA0, CH6 PA1, CH9 PA4, CH15 PB0, CH2 PC1, CH1 PC0 */
static double node_voltage(int rank)
{
    int ch = (rank < 3) ? 0 : 1;
    int k = rank % 3;           /* 0 = VPOS, 1 = VNEG, 2 = current sensor */
    dc_plant_t *p = &plant[ch];
    double i = sil_true_current(ch);
    if (k == 0) return p->vs * 10.0 / 57.0;
    if (k == 1) return (out_on(ch) ? i * p->r_on : p->vs) * 10.0 / 57.0;
    if (p->disconnected) return 0.0;
    double vout = p->zero_v + p->drift_v + 0.100 * i + p->noise_mv * 1e-3 * gauss();
    return vout * 15.0 / 25.0;
}

/* ADC: one rank per HAL_ADC_Start_IT (discontinuous mode, 6 ranks) */
ADC_TypeDef sil_adc1;
ADC_HandleTypeDef hadc1 = {&sil_adc1};
static int adc_rank, adc_pending;
static uint64_t adc_done_us;
static uint16_t adc_value;

HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h, uint32_t m) { (void)h; (void)m; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_Start_IT(ADC_HandleTypeDef *h)
{
    (void)h;
    if (adc_pending) return HAL_BUSY;
    adc_pending = 1;
    adc_done_us = t_us + ADC_CONV_US;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Stop_IT(ADC_HandleTypeDef *h) { (void)h; adc_pending = 0; adc_rank = 0; return HAL_OK; }
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h) { (void)h; return adc_value; }
uint32_t HAL_ADC_GetError(ADC_HandleTypeDef *h) { (void)h; return 0; }

/* TIM3 */
TIM_TypeDef sil_tim3;
TIM_HandleTypeDef htim3 = {&sil_tim3};
static int tim3_on;
static uint64_t tim3_next_us;
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h) { (void)h; tim3_on = 1; tim3_next_us = t_us + TIM3_PERIOD_US; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *h) { (void)h; tim3_on = 0; return HAL_OK; }

/* UART */
USART_TypeDef sil_usart2, sil_usart3;
UART_HandleTypeDef huart2 = {&sil_usart2}, huart3 = {&sil_usart3};
static uint64_t tx_done_us[2];
static int tx_busy[2];
static char last_reply[128];      /* last non-DATA line sent to the ESP32 */
static uint64_t last_reply_us;

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *h, const uint8_t *d, uint16_t n)
{
    int u = (h == &huart3);
    if (sil_trace) {
        printf("T %llu TX%d %s ", (unsigned long long)t_us, u ? 3 : 2, tx_busy[u] ? "BUSY" : "OK");
        for (uint16_t k = 0; k < n; k++) putchar(d[k] == '\n' ? '|' : d[k] == '\r' ? '~' : d[k]);
        putchar('\n');
    }
    if (tx_busy[u]) return HAL_BUSY;
    tx_busy[u] = 1;
    tx_done_us[u] = t_us + (uint64_t)n * UART_BYTE_US;
    if (u && strncmp((const char *)d, "DATA", 4) != 0) {
        size_t k = n < sizeof last_reply - 1 ? n : sizeof last_reply - 1;
        memcpy(last_reply, d, k);
        last_reply[k] = 0;
        char *nl = strchr(last_reply, '\n');
        if (nl) *nl = 0;
        last_reply_us = t_us;
    }
    return HAL_OK;
}

/* ESP32 side: bytes waiting to be received by the STM32 */
static char rx_q[4096];
static size_t rx_head, rx_tail;
static uint8_t *rx_dst;
static int rx_armed;
static uint64_t rx_next_us;
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *d, uint16_t n)
{
    (void)n;
    if (h != &huart3) return HAL_OK;
    rx_dst = d;
    rx_armed = 1;
    return HAL_OK;
}
/* The HAL's own HAL_UART_ErrorCallback is a weak no-op; the original
 * firmware does not override it. */
__attribute__((weak)) void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) { (void)h; }

/* A UART receive error: the HAL ends the receive interrupt, then calls the
 * error callback (stm32l4xx_hal_uart.c, UART_EndRxTransfer). */
static void uart3_rx_error(void)
{
    rx_armed = 0;
    HAL_UART_ErrorCallback(&huart3);
}

static void esp_send(const char *line)
{
    for (const char *c = line; *c && rx_tail < sizeof rx_q; c++) rx_q[rx_tail++] = *c;
    if (rx_tail < sizeof rx_q) rx_q[rx_tail++] = '\n';
}

/* Remaining HAL entry points */
HAL_StatusTypeDef HAL_Init(void) { return HAL_OK; }
void HAL_Delay(uint32_t ms) { (void)ms; }
HAL_StatusTypeDef HAL_PWREx_ControlVoltageScaling(uint32_t v) { (void)v; return HAL_OK; }
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *o) { (void)o; return HAL_OK; }
HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *c, uint32_t l) { (void)c; (void)l; return HAL_OK; }
void __disable_irq(void) {}
void __enable_irq(void) {}
void MX_GPIO_Init(void) {}
void MX_ADC1_Init(void) {}
void MX_TIM3_Init(void) {}
void MX_USART2_UART_Init(void) {}
void MX_USART3_UART_Init(void) {}

/* ------------------------------------------------------------------ */
/* Scenario hook and the main-loop step                                */
/* ------------------------------------------------------------------ */
static void (*scenario_hook)(void);
static int esp_alive = 1;
static uint64_t next_ping_us;
int sil_tick(void);

/* The firmware is compiled separately (see run.sh); main.c gets sil_hooks.h. */
#include "fw_access.h"

int sil_tick(void)
{
    t_us += STEP_US;
    if (t_us >= end_us) return 0;

    if (tim3_on && t_us >= tim3_next_us) {
        tim3_next_us += TIM3_PERIOD_US;
        HAL_TIM_PeriodElapsedCallback(&htim3);
    }
    if (adc_pending && t_us >= adc_done_us) {
        adc_pending = 0;
        adc_value = adc_code(node_voltage(adc_rank));
        adc_rank = (adc_rank + 1) % 6;
        HAL_ADC_ConvCpltCallback(&hadc1);
    }
    for (int u = 0; u < 2; u++)
        if (tx_busy[u] && t_us >= tx_done_us[u]) {
            tx_busy[u] = 0;
            HAL_UART_TxCpltCallback(u ? &huart3 : &huart2);
        }
    if (esp_alive && t_us >= next_ping_us) {
        next_ping_us = t_us + 1000000u;
        esp_send("PING");
    }
    if (rx_armed && rx_head < rx_tail && t_us >= rx_next_us) {
        rx_armed = 0;
        *rx_dst = (uint8_t)rx_q[rx_head++];
        rx_next_us = t_us + UART_BYTE_US;
        HAL_UART_RxCpltCallback(&huart3);
    }
    if (scenario_hook) scenario_hook();
    return 1;
}

/* ------------------------------------------------------------------ */
/* Scenario helpers                                                    */
/* ------------------------------------------------------------------ */
static double ms(void) { return t_us / 1000.0; }
static int at(double when_ms) { return t_us >= (uint64_t)(when_ms * 1000) && t_us < (uint64_t)(when_ms * 1000) + STEP_US; }

static void reset_world(uint64_t run_ms, void (*hook)(void))
{
    for (int c = 0; c < 2; c++) {
        plant[c].vs = 5.0;
        plant[c].r_load = 25.0;
        plant[c].r_on = 0.05;
        plant[c].zero_v = 2.5;
        plant[c].drift_v = 0.0;
        plant[c].noise_mv = 2.0;
        plant[c].disconnected = 0;
    }
    end_us = run_ms * 1000u;
    scenario_hook = hook;
}

/* PASS/FAIL = the firmware did what the design says. NOTE = behaviour worth
 * reporting that is not a pass/fail requirement (printed only if observed). */
static void line(const char *tag, const char *name, const char *fmt, va_list ap)
{
    char detail[256];
    vsnprintf(detail, sizeof detail, fmt, ap);
    printf("%s  %-62s %s\n", tag, name, detail);
    fflush(stdout);
}
static void report(int ok, const char *name, const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt); line(ok ? "PASS" : "FAIL", name, fmt, ap); va_end(ap);
}
static void note(int seen, const char *name, const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt); line(seen ? "NOTE" : "----", name, fmt, ap); va_end(ap);
}

#define CAL_DONE_MS 9500.0   /* 250 settle + 200 samples at 20 ms = 9.0 s, plus margin */

/* --- S1: start-up calibration --------------------------------------- */
static int s1_on_during_cal, s1_done;
static double s1_done_ms;
static void s1_hook(void)
{
    if (at(2000)) esp_send("SET,DC1,ON");
    if (out_on(0) && !FW_CAL_VALID) s1_on_during_cal = 1;
    if (!s1_done && FW_CAL_COMPLETE) { s1_done = 1; s1_done_ms = ms(); }
}
static void s1(void)
{
    reset_world(12000, s1_hook);
    fw_main();
    report(s1_done && s1_done_ms > 8900 && s1_done_ms < 9200, "calibration completes after 250 + 200 frames",
           "done at %.0f ms", s1_done_ms);
    report(!s1_on_during_cal, "no output turns ON before calibration", "SET,DC1,ON at 2 s refused");
    report(fabsf(FW_DC_OFFSET(0) - 1.5f) < 0.002f && fabsf(FW_DC_OFFSET(1) - 1.5f) < 0.002f, "zero-current offset found",
           "DC1 %.4f V, DC2 %.4f V (model 1.5000 V)", FW_DC_OFFSET(0), FW_DC_OFFSET(1));
}

/* --- S2: ON needs the ESP32 heartbeat -------------------------------- */
static void s2_hook(void)
{
    if (at(CAL_DONE_MS)) esp_send("SET,DC1,ON");
}
static void s2(void)
{
    reset_world(11000, s2_hook);
    esp_alive = 0;
    fw_main();
    report(!out_on(0), "ON refused when no PING has arrived", "reply %s", last_reply);
}

/* --- S3: measurement of a 0.2 A load --------------------------------- */
static double s3_sum_i, s3_sum_v;
static int s3_n;
static void s3_hook(void)
{
    if (at(CAL_DONE_MS)) esp_send("SET,DC1,ON");
    if (ms() > CAL_DONE_MS + 1000 && t_us % 20000 == 0) { s3_sum_i += FW_DC_CURRENT(0); s3_sum_v += FW_DC1_VOLTAGE; s3_n++; }
}
static void s3(void)
{
    reset_world(14000, s3_hook);
    fw_main();
    double ti = 5.0 / 25.05, tv = ti * 25.0;
    double mi = s3_sum_i / s3_n, mv = s3_sum_v / s3_n;
    report(fabs(mi - ti) < 0.02, "DC1 current reading, 0.2 A load (mean of 3 s)",
           "%.4f A vs %.4f A true (%.1f %%)", mi, ti, 100 * (mi - ti) / ti);
    report(fabs(mv - tv) / tv < 0.01, "DC1 load voltage reading", "%.3f V vs %.3f V true", mv, tv);
}

/* --- S4: OFF-state reading after a small zero drift ------------------ */
static void s4_hook(void)
{
    if (at(CAL_DONE_MS)) { plant[0].drift_v = 0.005; plant[1].drift_v = -0.0025; }
}
static void s4(void)
{
    reset_world(12000, s4_hook);
    fw_main();
    note(fabsf(FW_DC_CURRENT(0)) > 0.03f, "5 mV zero drift after calibration reads as current, loads OFF",
           "DC1 reads %.3f A, DC2 %.3f A, both loads OFF", FW_DC_CURRENT(0), FW_DC_CURRENT(1));
}

/* --- S5: overcurrent trip timing over random short instants ---------- */
static double s5_short_ms, s5_trip_ms;
static int s5_dc2_dropped;
static void s5_hook(void)
{
    if (at(CAL_DONE_MS)) esp_send("SET,DC1,ON");
    if (at(CAL_DONE_MS + 200)) esp_send("SET,DC2,ON");
    if (s5_short_ms > 0 && at(s5_short_ms)) plant[0].r_load = 4.0;     /* 5 V / 4 ohm = 1.25 A > 0.80 A */
    if (s5_short_ms > 0 && ms() > s5_short_ms && s5_trip_ms == 0 && !out_on(0)) s5_trip_ms = ms() - s5_short_ms;
    if (ms() > CAL_DONE_MS + 1000 && !out_on(1)) s5_dc2_dropped = 1;
}
static void s5(int run)
{
    srand(sil_seed * 1000 + run);
    s5_short_ms = CAL_DONE_MS + 1500 + (rand() % 20000) / 1000.0;   /* random phase in a 20 ms frame */
    reset_world(14000, s5_hook);
    fw_main();
    printf("TRIP %d %.2f %d %d %d\n", run, s5_trip_ms, FW_DC1_FAULT, s5_dc2_dropped, alarm_on());
}

/* --- S6: latch, ALL OFF, reset button -------------------------------- */
static int s6_on_refused, s6_alloff_kept, s6_short_reset_kept, s6_back_on;
static void s6_hook(void)
{
    double c = CAL_DONE_MS;
    if (at(c)) esp_send("SET,DC1,ON");
    if (at(c + 500)) plant[0].r_load = 4.0;
    if (at(c + 1500)) plant[0].r_load = 25.0;
    if (at(c + 1600)) esp_send("SET,DC1,ON");
    if (at(c + 1700)) s6_on_refused = !out_on(0) && FW_DC1_FAULT;
    if (at(c + 1800)) esp_send("ALL,OFF");
    if (at(c + 1900)) s6_alloff_kept = FW_DC1_FAULT;
    if (at(c + 2000)) reset_button_pressed = 1;          /* held 0.5 s: too short */
    if (at(c + 2500)) reset_button_pressed = 0;
    if (at(c + 2600)) s6_short_reset_kept = FW_DC1_FAULT;
    if (at(c + 3000)) reset_button_pressed = 1;          /* held 1.2 s */
    if (at(c + 4200)) reset_button_pressed = 0;
    if (at(c + 4400)) esp_send("SET,DC1,ON");
    if (at(c + 4600)) s6_back_on = out_on(0) && !FW_DC1_FAULT;
}
static void s6(void)
{
    reset_world(15000, s6_hook);
    fw_main();
    report(s6_on_refused, "SET ON refused while DC1 fault is latched", "output stays OFF");
    report(s6_alloff_kept, "ALL OFF does not clear the latch", "dc1Fault still 1");
    report(s6_short_reset_kept, "reset button held 0.5 s does not clear", "needs 1 s");
    report(s6_back_on, "reset held 1.2 s, then SET ON: DC1 runs again", "");
}

/* --- S7: link-loss shutdown ------------------------------------------ */
static double s7_stop_ms, s7_off_ms;
static void s7_hook(void)
{
    double c = CAL_DONE_MS;
    if (at(c)) esp_send("SET,DC1,ON");
    if (at(c + 200)) esp_send("SET,DC2,ON");
    if (at(c + 2000)) { esp_alive = 0; s7_stop_ms = ms(); }
    if (s7_stop_ms > 0 && s7_off_ms == 0 && !out_on(0) && !out_on(1)) s7_off_ms = ms();
}
static void s7(void)
{
    reset_world(20000, s7_hook);
    fw_main();
    double since_last_ping = s7_off_ms - (floor((s7_stop_ms - 1) / 1000.0) * 1000.0);
    report(s7_off_ms > 0 && since_last_ping <= 5100, "loads switch OFF when PINGs stop",
           "OFF %.0f ms after the last PING (timeout 5000 ms)", since_last_ping);
}

/* --- S8: sensor fault lock-out --------------------------------------- */
static int s8_tripped, s8_cleared_by_button, s8_on_after;
static void s8_hook(void)
{
    double c = CAL_DONE_MS;
    if (at(c)) esp_send("SET,DC1,ON");
    if (at(c + 500)) plant[1].disconnected = 1;     /* DC2 sensor wire comes loose */
    if (at(c + 600)) { plant[1].disconnected = 0; s8_tripped = FW_SENSOR_FAULT && !out_on(0); }  /* reconnected 0.1 s later */
    if (at(c + 1000)) reset_button_pressed = 1;
    if (at(c + 2500)) reset_button_pressed = 0;
    if (at(c + 2600)) s8_cleared_by_button = !FW_SENSOR_FAULT;
    if (at(c + 2700)) esp_send("SET,DC1,ON");
    if (at(c + 2900)) s8_on_after = out_on(0);
}
static void s8(void)
{
    reset_world(14000, s8_hook);
    fw_main();
    report(s8_tripped, "0.1 s sensor dropout on DC2 switches every load OFF", "sensorFault=1, DC1 OFF");
    report(s8_cleared_by_button && s8_on_after, "reset button clears the sensor fault once the signal is back",
           "cleared=%d, DC1 ON afterwards=%d", s8_cleared_by_button, s8_on_after);
}

/* --- S9: simulated AC1 trip by lowering its limit -------------------- */
static double s9_limit_ms, s9_trip_ms;
static char s9_reply[128];
static void s9_hook(void)
{
    double c = CAL_DONE_MS;
    if (at(c)) esp_send("SET,AC1,ON");
    if (at(c + 1000)) { esp_send("LIMIT,AC1,0.50"); s9_limit_ms = ms(); }
    if (at(c + 1050)) snprintf(s9_reply, sizeof s9_reply, "%s", last_reply);
    if (s9_limit_ms > 0 && s9_trip_ms == 0 && FW_AC1_FAULT) s9_trip_ms = ms() - s9_limit_ms;
}
static void s9(void)
{
    reset_world(12000, s9_hook);
    fw_main();
    report(strcmp(s9_reply, "ACK,LIMIT,AC1,0.50") == 0, "LIMIT command is acknowledged", "reply %s", s9_reply);
    report(FW_AC1_FAULT && s9_trip_ms < 300, "AC1 model trips after LIMIT,AC1,0.50", "%.0f ms after the command", s9_trip_ms);
    report(FW_MISSED == 0 && FW_ADC_TIMEOUTS == 0, "no missed 20 ms frames or ADC timeouts",
           "missed=%lu timeouts=%lu", (unsigned long)FW_MISSED, (unsigned long)FW_ADC_TIMEOUTS);
}

/* --- S10: recovery from a UART receive error ------------------------ */
static int s10_on_after;
static double s10_err_ms;
static void s10_hook(void)
{
    double c = CAL_DONE_MS;
    if (at(c)) esp_send("SET,DC1,ON");
    if (at(c + 1000)) { uart3_rx_error(); s10_err_ms = ms(); }   /* e.g. an overrun */
    if (at(c + 8000)) s10_on_after = out_on(0);
}
static void s10(void)
{
    reset_world(19000, s10_hook);
    fw_main();
    report(s10_on_after, "one UART receive error does not cut the ESP32 link",
           "DC1 %s 7 s after the error", s10_on_after ? "still ON" : "switched OFF (no more PINGs received)");
}

/* ------------------------------------------------------------------ */
static void run_child(void (*fn)(void))
{
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) {
        fn();
        if (sil_trace) printf("H %016llx\n", (unsigned long long)trace_hash);
        fflush(stdout);
        _exit(0);
    }
    int st;
    waitpid(pid, &st, 0);
}
static int trip_run;
static void s5_one(void) { s5(trip_run); }

int main(int argc, char **argv)
{
    int trips = argc > 1 ? atoi(argv[1]) : 100;
    sil_trace = getenv("SIL_TRACE") != NULL;
    run_child(s1);
    run_child(s2);
    run_child(s3);
    run_child(s4);
    run_child(s6);
    run_child(s7);
    run_child(s8);
    run_child(s9);
    run_child(s10);
    for (trip_run = 0; trip_run < trips; trip_run++) run_child(s5_one);
    return 0;
}
