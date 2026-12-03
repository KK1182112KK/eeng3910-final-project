/**
 * @file    adc_sampler.c
 * @brief   Interrupt-driven acquisition of one 6-channel ADC frame per TIM3 tick.
 */
#include "adc_sampler.h"
#include "adc.h"
#include "tim.h"
#include "board_io.h"
#include "loads.h"

volatile uint16_t adcRaw[ADC_CHANNEL_COUNT] = {0};
volatile float    adcVoltage[ADC_CHANNEL_COUNT] = {0};

volatile uint8_t samplingFlag = 0;
volatile uint8_t adcBusy = 0;
volatile uint8_t adcFrameReady = 0;
volatile uint8_t adcFault = 0;

static volatile uint8_t adcIndex = 0;            /* next rank to store     */
static volatile uint8_t adcNextConversion = 0;   /* ISR asks: start rank   */
static uint32_t adcFrameStartTick = 0;

volatile uint32_t timerInterruptCount = 0;
volatile uint32_t processedSampleCount = 0;
volatile uint32_t adcConversionCount = 0;
volatile uint32_t adcFrameCount = 0;
volatile uint32_t adcOverrunCount = 0;
volatile uint32_t adcErrorCount = 0;
volatile uint32_t adcTimeoutCount = 0;
volatile uint32_t missedSampleCount = 0;
volatile uint32_t adcLastError = 0;

/* Start rank 1 of a new frame. */
static void ADC_StartFrame(void)
{
    adcIndex = 0;
    adcBusy = 1;
    adcFrameReady = 0;
    adcNextConversion = 0;

    adcFrameStartTick = HAL_GetTick();

    if (HAL_ADC_Start_IT(&hadc1) != HAL_OK)
    {
        adcErrorCount++;
        adcLastError = HAL_ADC_GetError(&hadc1);
        adcFault = 1;
    }
}

uint8_t ADC_CheckTimeout(void)
{
    if (adcBusy && (HAL_GetTick() - adcFrameStartTick >= ADC_TIMEOUT_MS))
    {
        adcTimeoutCount++;
        adcFault = 1;
        return 1;
    }

    return 0;
}

void ADC_ConvertFrame(void)
{
    for (uint8_t i = 0; i < ADC_CHANNEL_COUNT; i++)
    {
        adcVoltage[i] = ((float)adcRaw[i] / ADC_MAX_VALUE) * ADC_REFERENCE;
    }
}

void ADC_ReleaseFrame(void)
{
    processedSampleCount++;
    adcFrameReady = 0;
}

void ADC_StartNextRankIfRequested(void)
{
    if (adcNextConversion && adcBusy)
    {
        adcNextConversion = 0;

        if (HAL_ADC_Start_IT(&hadc1) != HAL_OK)
        {
            adcErrorCount++;
            adcLastError = HAL_ADC_GetError(&hadc1);
            adcFault = 1;
        }
    }
}

void ADC_StartFrameIfRequested(void)
{
    if (samplingFlag && !adcBusy && !adcFrameReady)
    {
        __disable_irq();
        adcBusy = 1;
        samplingFlag = 0;
        __enable_irq();

        ADC_StartFrame();
    }
}

void ADC_HandleFault(void)
{
    Loads_AllOff();

    HAL_ADC_Stop_IT(&hadc1);
    HAL_TIM_Base_Stop_IT(&htim3);

    adcBusy = 0;
    adcNextConversion = 0;
    adcFrameReady = 0;
    samplingFlag = 0;

    Alarm_SetState(1);
    StatusLed_Set(0);
}

/* ---- interrupt side ---------------------------------------------------- */

void ADC_OnTimerTick(void)
{
    timerInterruptCount++;

    if (samplingFlag || adcBusy || adcFrameReady)
    {
        /* Previous frame not finished: skip this tick. */
        missedSampleCount++;
    }
    else
    {
        samplingFlag = 1;
    }
}

void ADC_OnConversionComplete(ADC_HandleTypeDef *hadc)
{
    uint16_t result = (uint16_t)HAL_ADC_GetValue(hadc);

    adcConversionCount++;

    if (!adcBusy || adcIndex >= ADC_CHANNEL_COUNT)
    {
        adcErrorCount++;
        adcFault = 1;
        return;
    }

    adcRaw[adcIndex] = result;
    adcIndex++;

    if (adcIndex < ADC_CHANNEL_COUNT)
    {
        adcNextConversion = 1;      /* main loop starts the next rank */
    }
    else
    {
        adcFrameCount++;
        adcFrameReady = 1;
        adcBusy = 0;
    }
}

void ADC_OnError(ADC_HandleTypeDef *hadc)
{
    adcLastError = HAL_ADC_GetError(hadc);

    if (adcLastError & HAL_ADC_ERROR_OVR)
    {
        adcOverrunCount++;
    }

    adcErrorCount++;
    adcFault = 1;
}
