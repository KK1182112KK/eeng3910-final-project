/**
 * @file    adc_sampler.h
 * @brief   Interrupt-driven acquisition of one 6-channel ADC frame per TIM3 tick.
 *
 * TIM3 (50 Hz) requests a frame. ADC1 runs in discontinuous mode, so every
 * rank is started separately: the conversion-complete interrupt stores the
 * result and asks the main loop to start the next rank. After rank 6 the
 * frame is marked ready and the main loop processes it.
 */
#ifndef ADC_SAMPLER_H
#define ADC_SAMPLER_H

#include <stdint.h>
#include "main.h"
#include "app_config.h"

/* Latest frame */
extern volatile uint16_t adcRaw[ADC_CHANNEL_COUNT];
extern volatile float    adcVoltage[ADC_CHANNEL_COUNT];   /* V at the pin */

/* State (shared with interrupts) */
extern volatile uint8_t samplingFlag;      /* TIM3 asked for a new frame   */
extern volatile uint8_t adcBusy;           /* a frame is being converted   */
extern volatile uint8_t adcFrameReady;     /* all 6 ranks are in           */
extern volatile uint8_t adcFault;          /* acquisition failed: stop     */

/* Diagnostics (watch these in CubeIDE Live Expressions) */
extern volatile uint32_t timerInterruptCount;
extern volatile uint32_t processedSampleCount;
extern volatile uint32_t adcConversionCount;
extern volatile uint32_t adcFrameCount;
extern volatile uint32_t adcOverrunCount;
extern volatile uint32_t adcErrorCount;
extern volatile uint32_t adcTimeoutCount;
extern volatile uint32_t missedSampleCount;
extern volatile uint32_t adcLastError;

/* Main-loop steps, in the order main() calls them */
uint8_t ADC_CheckTimeout(void);         /* 1 = frame took too long (fault set) */
void    ADC_ConvertFrame(void);         /* raw codes -> volts                  */
void    ADC_ReleaseFrame(void);         /* frame processed, allow the next     */
void    ADC_StartNextRankIfRequested(void);
void    ADC_StartFrameIfRequested(void);
void    ADC_HandleFault(void);          /* everything OFF, sampling stopped    */

/* Called from the HAL interrupt callbacks in main.c */
void ADC_OnTimerTick(void);
void ADC_OnConversionComplete(ADC_HandleTypeDef *hadc);
void ADC_OnError(ADC_HandleTypeDef *hadc);

#endif /* ADC_SAMPLER_H */
