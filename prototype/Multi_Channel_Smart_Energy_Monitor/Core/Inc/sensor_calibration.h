/**
 * @file    sensor_calibration.h
 * @brief   Start-up zero-current calibration of the two ACS712 sensors.
 *
 * With every load OFF the firmware waits CAL_SETTLE_SAMPLES frames, then
 * averages CAL_SAMPLE_COUNT frames per sensor. The average becomes the
 * zero-current offset. Calibration fails if the offset is outside
 * CAL_OFFSET_MIN..MAX, the peak-to-peak noise exceeds CAL_MAX_NOISE, or any
 * ADC problem happens while it runs. Loads cannot turn ON until it passes.
 */
#ifndef SENSOR_CALIBRATION_H
#define SENSOR_CALIBRATION_H

#include <stdint.h>
#include "loads.h"

typedef enum
{
    CAL_IDLE = 0,
    CAL_SETTLING,
    CAL_RUNNING,
    CAL_COMPLETE,
    CAL_FAILED
} CalibrationState;

typedef struct
{
    float sum;          /* V, accumulated during CAL_RUNNING   */
    float offset;       /* V, zero-current output (result)     */
    float min;          /* V                                   */
    float max;          /* V                                   */
    float noise;        /* V peak-to-peak (max - min)          */
    float zeroCurrent;  /* A, diagnostic reading after calibration */
} SensorCalibration;

extern volatile uint8_t calibrationState;    /* CalibrationState */
extern volatile uint8_t calibrationValid;
extern volatile uint8_t calibrationFault;
extern volatile uint32_t calibrationSettleCount;
extern volatile uint32_t calibrationSampleCount;

/* Index LOAD_DC1 / LOAD_DC2 */
extern volatile SensorCalibration sensorCal[DC_LOAD_COUNT];

void ACS712_StartCalibration(void);
void ACS712_ProcessCalibration(void);      /* once per ADC frame            */
void ACS712_CheckCalibrationFault(void);   /* ADC trouble during calibration */

#endif /* SENSOR_CALIBRATION_H */
