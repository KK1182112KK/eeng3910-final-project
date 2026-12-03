/**
 * @file    dc_meter.h
 * @brief   DC1/DC2 voltage, current, power and energy from one ADC frame.
 *
 * Results are written into loads[LOAD_DC1] and loads[LOAD_DC2].
 * Current = (sensor V - calibrated offset) / DC_CURRENT_GAIN, then a
 * CURRENT_FILTER_SIZE moving average. Voltage = (V+ - V-) * DC_VOLTAGE_GAIN.
 */
#ifndef DC_METER_H
#define DC_METER_H

#include <stdint.h>
#include "loads.h"

extern volatile uint8_t measurementValid;   /* 1 = latest DC values usable  */
extern volatile uint8_t sensorFault;        /* current-sensor pin implausible */

extern volatile float dcCurrentRaw[DC_LOAD_COUNT];   /* A, before the filter */

void DC_UpdateMeasurements(void);     /* once per ADC frame */
void DC_ResetMeasurements(void);

#endif /* DC_METER_H */
