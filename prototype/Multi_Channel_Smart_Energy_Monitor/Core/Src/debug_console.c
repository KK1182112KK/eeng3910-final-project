/**
 * @file    debug_console.c
 * @brief   Once-a-second text report on USART2 (PuTTY, 115200 baud).
 */
#include "debug_console.h"
#include "app_config.h"
#include "usart.h"
#include "loads.h"
#include "adc_sampler.h"
#include "sensor_calibration.h"
#include "dc_meter.h"
#include <stdio.h>

volatile uint32_t telemetryTxCount = 0;
volatile uint32_t telemetryErrorCount = 0;

static volatile uint8_t telemetryBusy = 0;
static uint32_t lastTelemetryTick = 0;
static char telemetryBuffer[TELEMETRY_BUFFER_SIZE];

void Telemetry_Send(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - lastTelemetryTick) < TELEMETRY_PERIOD_MS || telemetryBusy)
    {
        return;
    }

    lastTelemetryTick = now;

    const Load *dc1 = &loads[LOAD_DC1];
    const Load *dc2 = &loads[LOAD_DC2];

    int length = snprintf(
        telemetryBuffer, sizeof(telemetryBuffer),
        "\r\n"
        "===== SMART ENERGY MONITOR =====\r\n"
        "Time: %lu ms\r\n"
        "Calibration: %s\r\n"
        "Measurement: %s\r\n"
        "\r\n"
        "DC1: V=%.3f V  I=%.3f A\r\n"
        "     P=%.3f W  E=%.6f Wh\r\n"
        "\r\n"
        "DC2: V=%.3f V  I=%.3f A\r\n"
        "     P=%.3f W  E=%.6f Wh\r\n"
        "\r\n"
        "ADC Fault: %u\r\n"
        "================================\r\n",
        (unsigned long)now,
        (calibrationValid && !calibrationFault) ? "VALID" : "INVALID",
        measurementValid ? "VALID" : "INVALID",
        dc1->voltage, dc1->current, dc1->power, dc1->energyWh,
        dc2->voltage, dc2->current, dc2->power, dc2->energyWh,
        (unsigned int)adcFault);

    if ((length <= 0) || (length >= (int)sizeof(telemetryBuffer)))
    {
        telemetryErrorCount++;
        return;
    }

    telemetryBusy = 1;

    if (HAL_UART_Transmit_IT(&huart2, (uint8_t *)telemetryBuffer,
                             (uint16_t)length) != HAL_OK)
    {
        telemetryBusy = 0;
        telemetryErrorCount++;
    }
}

void Telemetry_OnTxComplete(void)
{
    telemetryBusy = 0;
    telemetryTxCount++;
}
