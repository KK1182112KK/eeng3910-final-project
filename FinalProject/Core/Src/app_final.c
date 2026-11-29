/*
 * app_final.c
 *
 * EENG 3910 Final Project - Multi-Channel AC/DC Power Monitor with Remote Load Control
 * Platform layer for NUCLEO-L476RG (HAL). Built on the HW4 Lab4_2 CubeMX project
 * (ADC1 + TIM2 + USART2). Everything this file needs beyond that project is set up
 * here in App_Init(), so "Generate Code" in CubeMX does not undo it.
 *
 * Pins
 *   PA6  DC1 switch output (drives DC1 load directly)        Arduino D12
 *   PA7  DC2 switch output                                     Arduino D11
 *   PC0  DC1 VA  (switch output node)        ADC1_IN1          Arduino A5
 *   PA0  DC1 VB  (top of shunt Rs)           ADC1_IN5          Arduino A0
 *   PC1  DC2 VA                              ADC1_IN2          Arduino A4
 *   PA1  DC2 VB                              ADC1_IN6          Arduino A1
 *   PA4  AC1 v(t) from myDAQ AO0             ADC1_IN9          Arduino A2
 *   PB0  AC1 i(t) from AO0 through RC        ADC1_IN15         Arduino A3
 *   PB3  red alarm LED (through 1.1 kohm)                      Arduino D3
 *   PA5  LD2 green: slow blink = link OK, fast blink = link lost
 *   PC13 B1 blue button = local stop (ALL OFF)
 *   PA2/PA3 USART2 = ST-LINK virtual COM port, 115200 8N1
 *
 * Timing
 *   TIM2 at 2 kHz: one 7-channel ADC scan per tick (about 91 us).
 *   DC window 100 ms (200 samples), AC window 0.5 s (1000 samples = 30 cycles at 60 Hz).
 *   Telemetry every 0.5 s. Protection runs in the timer interrupt, independent of the PC link.
 */

#include <math.h>
#include <string.h>

#include "app.h"
#include "fp_core.h"
#include "main.h"

extern TIM_HandleTypeDef htim2;
extern UART_HandleTypeDef huart2;
extern ADC_HandleTypeDef hadc1;

#define FW_VERSION       "1.0"

#define DC1_PORT GPIOA
#define DC1_PIN  GPIO_PIN_6
#define DC2_PORT GPIOA
#define DC2_PIN  GPIO_PIN_7
#define ALM_PORT GPIOB
#define ALM_PIN  GPIO_PIN_3
#define LD2_PORT GPIOA
#define LD2_PIN  GPIO_PIN_5
#define B1_PORT  GPIOC
#define B1_PIN   GPIO_PIN_13

#define SAMPLE_HZ        2000u
#define DC_WIN_SAMPLES   200u    /* 100 ms */
#define AC_WIN_SAMPLES   1000u   /* 0.5 s  */
#define TEL_SAMPLES      1000u   /* 0.5 s  */
#define AC_FREQ_HZ       60.0f
#define ADC_MID_V        1.65f
#define NUM_RANKS        7
#define BTN_DEBOUNCE     20u     /* 10 ms */

/* factory VREFINT calibration (raw count at VDDA = 3.0 V), RM0351 / datasheet */
#define VREFINT_CAL_PTR  ((const uint16_t *) 0x1FFF75AAUL)
#define VREFINT_CAL_MV   3000.0f

enum { R_DC1_VA = 0, R_DC1_VB, R_DC2_VA, R_DC2_VB, R_AC1_V, R_AC1_I, R_VREF };

static const uint32_t k_rank_ch[NUM_RANKS] = {
    ADC_CHANNEL_1, ADC_CHANNEL_5, ADC_CHANNEL_2, ADC_CHANNEL_6, ADC_CHANNEL_9, ADC_CHANNEL_15, ADC_CHANNEL_VREFINT,
};

static fp_t g_fp;

/* sampling state (ISR) */
static volatile uint32_t g_samples;
static volatile uint8_t g_tel_due;
static volatile uint8_t g_adc_err;
static float g_vdda = 3.3f;
static float g_dc_sum_va[2], g_dc_sum_vb[2];
static uint32_t g_dc_n;
static fp_ac_acc_t g_ac_acc[2];
static uint32_t g_ac_n;
static uint32_t g_btn_low;
static uint8_t g_btn_latched;
static uint16_t g_raw[NUM_RANKS];

/* UART receive ring (ISR -> main) */
#define RX_RING 128
static volatile uint8_t g_rx_ring[RX_RING];
static volatile uint16_t g_rx_head, g_rx_tail;
static volatile uint8_t g_rx_byte;
static char g_line[FP_LINE_MAX];
static uint16_t g_line_len;

static void uart_send(const char *s) {
    HAL_UART_Transmit(&huart2, (uint8_t *) s, (uint16_t) strlen(s), 100);
}

/* ---------------- hooks for fp_core ---------------- */

static void hook_set_output(int ch, int on) {
    if (ch == FP_CH_DC1) HAL_GPIO_WritePin(DC1_PORT, DC1_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    if (ch == FP_CH_DC2) HAL_GPIO_WritePin(DC2_PORT, DC2_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static int hook_read_output(int ch) {
    /* read the pin itself (input buffer), i.e. the actual state, not the request */
    if (ch == FP_CH_DC1) return HAL_GPIO_ReadPin(DC1_PORT, DC1_PIN) == GPIO_PIN_SET;
    if (ch == FP_CH_DC2) return HAL_GPIO_ReadPin(DC2_PORT, DC2_PIN) == GPIO_PIN_SET;
    return 0;
}

static void hook_alarm(int on) {
    HAL_GPIO_WritePin(ALM_PORT, ALM_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ---------------- hardware setup ---------------- */

static void gpio_setup(void) {
    GPIO_InitTypeDef g = { 0 };
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* outputs: write LOW first so the loads never see a glitch at power-up */
    HAL_GPIO_WritePin(DC1_PORT, DC1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DC2_PORT, DC2_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ALM_PORT, ALM_PIN, GPIO_PIN_RESET);
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = DC1_PIN | DC2_PIN;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = ALM_PIN;
    HAL_GPIO_Init(GPIOB, &g);

    /* analog inputs (L476 needs the ADC analog switch: ANALOG_ADC_CONTROL) */
    g.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
    g.Pull = GPIO_NOPULL;
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOC, &g);
}

static void adc_setup(void) {
    /* Re-initialise the CubeMX ADC1 (single channel) as a 7-rank software-started scan. */
    hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
    hadc1.Init.NbrOfConversion = NUM_RANKS;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

    ADC_ChannelConfTypeDef c = { 0 };
    c.SamplingTime = ADC_SAMPLETIME_247CYCLES_5; /* 12.4 us: fine for the 10 k RC node and VREFINT */
    c.SingleDiff = ADC_SINGLE_ENDED;
    c.OffsetNumber = ADC_OFFSET_NONE;
    c.Offset = 0;
    static const uint32_t ranks[NUM_RANKS] = {
        ADC_REGULAR_RANK_1, ADC_REGULAR_RANK_2, ADC_REGULAR_RANK_3, ADC_REGULAR_RANK_4,
        ADC_REGULAR_RANK_5, ADC_REGULAR_RANK_6, ADC_REGULAR_RANK_7,
    };
    for (int r = 0; r < NUM_RANKS; r++) {
        c.Channel = k_rank_ch[r];
        c.Rank = ranks[r];
        if (HAL_ADC_ConfigChannel(&hadc1, &c) != HAL_OK) Error_Handler();
    }
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) Error_Handler();
}

static void tim_setup(void) {
    /* TIM2 clock 80 MHz -> PSC 79 -> 1 MHz -> ARR 499 -> 2 kHz */
    HAL_TIM_Base_Stop_IT(&htim2);
    __HAL_TIM_SET_PRESCALER(&htim2, 79);
    __HAL_TIM_SET_AUTORELOAD(&htim2, (1000000u / SAMPLE_HZ) - 1u);
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    htim2.Instance->EGR = TIM_EGR_UG; /* load PSC/ARR now */
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
    /* UART RX must be able to pre-empt the sampling interrupt */
    HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
    HAL_NVIC_SetPriority(TIM2_IRQn, 2, 0);
    HAL_TIM_Base_Start_IT(&htim2);
}

/* ---------------- sampling (TIM2 interrupt) ---------------- */

static int adc_scan(void) {
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_EOC | ADC_FLAG_EOS | ADC_FLAG_OVR);
    if (HAL_ADC_Start(&hadc1) != HAL_OK) return 0;
    for (int r = 0; r < NUM_RANKS; r++) {
        uint32_t guard = 0;
        while ((ADC1->ISR & ADC_ISR_EOC) == 0u) {
            if (++guard > 20000u) return 0; /* ~ a few ms: something is wrong */
        }
        g_raw[r] = (uint16_t) ADC1->DR; /* reading DR clears EOC */
    }
    return 1;
}

static void sample_tick(void) {
    uint32_t n = ++g_samples;
    fp_tick(&g_fp, HAL_GetTick());

    if (!adc_scan()) {
        g_adc_err = 1;
        return;
    }

    /* actual VDDA from the internal reference, low-pass filtered */
    if (g_raw[R_VREF] > 100u) {
        float vdda_now = VREFINT_CAL_MV * 0.001f * (float) (*VREFINT_CAL_PTR) / (float) g_raw[R_VREF];
        g_vdda += 0.01f * (vdda_now - g_vdda);
    }
    const float k = g_vdda / 4095.0f;

    /* DC channels */
    float va1 = g_raw[R_DC1_VA] * k, vb1 = g_raw[R_DC1_VB] * k;
    float va2 = g_raw[R_DC2_VA] * k, vb2 = g_raw[R_DC2_VB] * k;
    g_dc_sum_va[0] += va1;
    g_dc_sum_vb[0] += vb1;
    g_dc_sum_va[1] += va2;
    g_dc_sum_vb[1] += vb2;
    fp_dc_fast_sample(&g_fp, FP_CH_DC1, vb1);
    fp_dc_fast_sample(&g_fp, FP_CH_DC2, vb2);
    if (++g_dc_n >= DC_WIN_SAMPLES) {
        const float dt = (float) DC_WIN_SAMPLES / (float) SAMPLE_HZ;
        for (int c = 0; c < 2; c++) {
            fp_dc_window(&g_fp, c, g_dc_sum_va[c] / g_dc_n, g_dc_sum_vb[c] / g_dc_n, dt);
            g_dc_sum_va[c] = g_dc_sum_vb[c] = 0.0f;
        }
        g_dc_n = 0;
    }

    /* AC1: real waveforms from myDAQ AO0 (direct) and through the RC network */
    fp_ac_accumulate(&g_ac_acc[0], g_raw[R_AC1_V] * k, g_raw[R_AC1_I] * k);

    /* AC2: software model, same math path. 2000/60 is not an integer, so use n mod 100
       (100 samples = exactly 3 cycles of 60 Hz). */
    {
        const float two_pi = 6.2831853f;
        float th = two_pi * AC_FREQ_HZ * (float) (n % 100u) / (float) SAMPLE_HZ;
        float v_pk = 120.0f * 1.41421f / g_fp.ac_v_scale;            /* ADC volts */
        float i_pk = g_fp.sim_irms_a * 1.41421f / g_fp.ac_i_scale;    /* ADC volts */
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

    /* B1 local stop (active low), debounced, one action per press */
    if (HAL_GPIO_ReadPin(B1_PORT, B1_PIN) == GPIO_PIN_RESET) {
        if (g_btn_low < BTN_DEBOUNCE) g_btn_low++;
        if (g_btn_low >= BTN_DEBOUNCE && !g_btn_latched) {
            g_btn_latched = 1;
            fp_estop(&g_fp);
        }
    } else {
        g_btn_low = 0;
        g_btn_latched = 0;
    }

    /* LD2: link status. Alarm LED: steady while any fault is latched. */
    uint32_t half = g_fp.link_ok ? 1000u : 250u; /* samples: 0.5 s or 0.125 s */
    if ((n % half) == 0u) HAL_GPIO_TogglePin(LD2_PORT, LD2_PIN);
    if ((n % 200u) == 0u) hook_alarm(fp_any_fault(&g_fp));

    if ((n % TEL_SAMPLES) == 0u) g_tel_due = 1;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim == &htim2) sample_tick();
}

/* ---------------- UART receive ---------------- */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart != &huart2) return;
    uint16_t next = (uint16_t) ((g_rx_head + 1u) % RX_RING);
    if (next != g_rx_tail) {
        g_rx_ring[g_rx_head] = g_rx_byte;
        g_rx_head = next;
    }
    HAL_UART_Receive_IT(&huart2, (uint8_t *) &g_rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart != &huart2) return;
    /* overrun/framing error: clear and keep listening */
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    HAL_UART_Receive_IT(&huart2, (uint8_t *) &g_rx_byte, 1);
}

static void handle_line(const char *line) {
    char out[FP_OUT_MAX];
    /* Only the sampling ISR (TIM2, which also polls B1) changes channel state, so mask just it.
       A global __disable_irq() here would also block USART2 RX and drop bytes at 115200 baud. */
    HAL_NVIC_DisableIRQ(TIM2_IRQn);
    fp_command(&g_fp, line, out, sizeof out);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    uart_send(out);
}

static void send_telemetry(void) {
    char out[FP_OUT_MAX];
    for (int c = 0; c < FP_NUM_CH; c++) {
        HAL_NVIC_DisableIRQ(TIM2_IRQn); /* see handle_line() */
        fp_telemetry(&g_fp, c, out, sizeof out);
        HAL_NVIC_EnableIRQ(TIM2_IRQn);
        uart_send(out);
    }
}

/* ---------------- App entry points (called from main.c) ---------------- */

void App_Init(void) {
    gpio_setup();
    fp_hooks_t hooks = { hook_set_output, hook_read_output, hook_alarm };
    fp_init(&g_fp, &hooks);
    adc_setup();

    uart_send("\r\n# EENG3910 Final Project: multi-channel AC/DC monitor, firmware " FW_VERSION "\r\n");
    uart_send("# Outputs start OFF. Type HELP. B1 = local stop (ALL OFF).\r\n");

    HAL_UART_Receive_IT(&huart2, (uint8_t *) &g_rx_byte, 1);
    tim_setup();
}

void App_MainLoop(void) {
    /* assemble command lines */
    while (g_rx_tail != g_rx_head) {
        char ch = (char) g_rx_ring[g_rx_tail];
        g_rx_tail = (uint16_t) ((g_rx_tail + 1u) % RX_RING);
        if (ch == '\r' || ch == '\n') {
            if (g_line_len > 0) {
                g_line[g_line_len] = '\0';
                handle_line(g_line);
                g_line_len = 0;
            }
        } else if (ch == 0x08 || ch == 0x7F) { /* backspace in PuTTY */
            if (g_line_len > 0) g_line_len--;
        } else if (g_line_len < FP_LINE_MAX - 1) {
            g_line[g_line_len++] = ch;
        }
    }

    /* events first (trip, stop, link) */
    char ev[FP_OUT_MAX];
    while (fp_pop_event(&g_fp, ev, sizeof ev)) uart_send(ev);

    if (g_adc_err) {
        g_adc_err = 0;
        uart_send("# ADC scan timeout\r\n");
    }

    if (g_fp.status_req || (g_tel_due && g_fp.stream_on)) {
        g_fp.status_req = 0;
        g_tel_due = 0;
        send_telemetry();
    }
}
