/* What the bench reads from the firmware. Two variants so the same scenarios
 * run on the modular firmware and on the original single-file main.c
 * (commit 3d7f32d, v1.0), which is how equiv.sh proves they behave alike. */
#ifndef FW_ACCESS_H
#define FW_ACCESS_H
#include <stdint.h>
#include "main.h"

int  fw_main(void);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);

#ifdef SIL_LEGACY
extern volatile uint8_t calibrationValid, calibrationState, sensorFault, dc1Fault, ac1Fault;
extern volatile float dc1Offset, dc2Offset, dc1Current, dc2Current, dc1Voltage;
extern volatile uint32_t missedSampleCount, adcTimeoutCount;
#define FW_CAL_VALID       (calibrationValid)
#define FW_CAL_COMPLETE    (calibrationState == 3)
#define FW_DC_OFFSET(c)    ((c) ? dc2Offset : dc1Offset)
#define FW_DC_CURRENT(c)   ((c) ? dc2Current : dc1Current)
#define FW_DC1_VOLTAGE     (dc1Voltage)
#define FW_DC1_FAULT       (dc1Fault)
#define FW_AC1_FAULT       (ac1Fault)
#define FW_SENSOR_FAULT    (sensorFault)
#else
#include "loads.h"
#include "adc_sampler.h"
#include "sensor_calibration.h"
#include "dc_meter.h"
#define FW_CAL_VALID       (calibrationValid)
#define FW_CAL_COMPLETE    (calibrationState == CAL_COMPLETE)
#define FW_DC_OFFSET(c)    (sensorCal[c].offset)
#define FW_DC_CURRENT(c)   (loads[c].current)
#define FW_DC1_VOLTAGE     (loads[LOAD_DC1].voltage)
#define FW_DC1_FAULT       (loads[LOAD_DC1].fault)
#define FW_AC1_FAULT       (loads[LOAD_AC1].fault)
#define FW_SENSOR_FAULT    (sensorFault)
#endif
#define FW_MISSED          (missedSampleCount)
#define FW_ADC_TIMEOUTS    (adcTimeoutCount)
#endif
