/**
 * @file    app_config.h
 * @brief   Every tunable number of the Smart Energy Monitor in one place.
 *
 * Change a threshold, gain or timing here, not in the .c files.
 * Values are the ones used in the presented prototype.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ---------------------------------------------------------------------------
 * ADC acquisition (ADC1, 6 ranks, one frame every TIM3 tick = 20 ms / 50 Hz)
 * ------------------------------------------------------------------------- */
#define ADC_CHANNEL_COUNT      6U       /* ranks per frame                      */
#define ADC_MAX_VALUE          4095.0f  /* 12-bit full scale                    */
#define ADC_REFERENCE          3.3f     /* V                                    */
#define ADC_TIMEOUT_MS         5U       /* a frame must finish within this      */

/* Rank order in one frame (see adc.c):
 *   0 DC1 V+   1 DC1 V-   2 DC1 current (ACS712)
 *   3 DC2 V+   4 DC2 V-   5 DC2 current (ACS712)                            */
#define ADC_DC1_VPOS_INDEX     0U
#define ADC_DC1_VNEG_INDEX     1U
#define ADC_DC1_CURRENT_INDEX  2U
#define ADC_DC2_VPOS_INDEX     3U
#define ADC_DC2_VNEG_INDEX     4U
#define ADC_DC2_CURRENT_INDEX  5U

/* ---------------------------------------------------------------------------
 * DC measurement
 * ------------------------------------------------------------------------- */
#define DC_VOLTAGE_GAIN        5.7f     /* 47k/10k divider: Vload = Vadc * 5.7  */
#define DC_CURRENT_GAIN        0.060f   /* V/A at the ADC: ACS712-20A 0.100 V/A
                                           behind a 10k/15k divider (x0.6)     */
#define CURRENT_FILTER_SIZE    10U      /* moving-average length, samples       */

/* A current-sensor pin outside this window means a broken sensor or wire. */
#define SENSOR_PLAUSIBLE_MIN_V 0.1f
#define SENSOR_PLAUSIBLE_MAX_V 3.1f

/* Energy is not integrated across a gap longer than this (missed frames). */
#define MAX_ENERGY_DT_MS       40U

/* ---------------------------------------------------------------------------
 * ACS712 zero-current calibration at start-up (all loads OFF)
 * ------------------------------------------------------------------------- */
#define CAL_SETTLE_SAMPLES     250U     /* frames ignored first (5 s)          */
#define CAL_SAMPLE_COUNT       200U     /* frames averaged (4 s)               */
#define ACS712_SENSITIVITY     0.060f   /* V/A at the ADC, same as above       */
#define CAL_OFFSET_MIN         1.40f    /* V, accepted zero-current offset     */
#define CAL_OFFSET_MAX         1.60f
#define CAL_MAX_NOISE          0.030f   /* V peak-to-peak during calibration   */

/* ---------------------------------------------------------------------------
 * Over-current protection
 * ------------------------------------------------------------------------- */
#define DC1_CURRENT_LIMIT_DEFAULT  0.80f   /* A */
#define DC2_CURRENT_LIMIT_DEFAULT  0.80f
#define AC1_CURRENT_LIMIT_DEFAULT  0.80f
#define AC2_CURRENT_LIMIT_DEFAULT  0.80f
#define OVERCURRENT_SAMPLE_COUNT   5U      /* consecutive frames over the limit */
#define MIN_CURRENT_LIMIT          0.10f   /* range accepted by LIMIT command   */
#define MAX_CURRENT_LIMIT          0.80f
#define FAULT_RESET_HOLD_MS        1000U   /* reset button hold time            */

/* ---------------------------------------------------------------------------
 * Simulated AC channels (no AC hardware: fixed values while ON)
 * ------------------------------------------------------------------------- */
#define AC_NOMINAL_VOLTAGE     120.0f   /* V rms */
#define AC_NOMINAL_FREQUENCY   60.0f    /* Hz (reported only)                  */
#define AC1_NOMINAL_CURRENT    0.65f    /* A rms */
#define AC2_NOMINAL_CURRENT    0.40f
#define AC1_POWER_FACTOR       0.90f
#define AC2_POWER_FACTOR       0.80f

/* ---------------------------------------------------------------------------
 * Serial links
 * ------------------------------------------------------------------------- */
#define TELEMETRY_PERIOD_MS        1000U  /* USART2 text report to the PC      */
#define TELEMETRY_BUFFER_SIZE      512U

#define ESP32_RX_BUFFER_SIZE       128U   /* USART3, one command line          */
#define ESP32_TX_BUFFER_SIZE       512U
#define ESP32_RESPONSE_SIZE        128U
#define ESP32_TELEMETRY_PERIOD_MS  1000U  /* DATA lines to the ESP32           */
#define ESP32_TIMEOUT_MS           5000U  /* no PING for this long: all OFF    */

#endif /* APP_CONFIG_H */
