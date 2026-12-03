/**
 * @file    sensor_calibration.c
 * @brief   Start-up zero-current calibration of the two ACS712 sensors.
 */
#include "sensor_calibration.h"
#include "app_config.h"
#include "adc_sampler.h"

volatile uint8_t  calibrationState = CAL_IDLE;
volatile uint8_t  calibrationValid = 0U;
volatile uint8_t  calibrationFault = 0U;
volatile uint32_t calibrationSettleCount = 0U;
volatile uint32_t calibrationSampleCount = 0U;

volatile SensorCalibration sensorCal[DC_LOAD_COUNT];

/* ADC input of each sensor, index LOAD_DC1 / LOAD_DC2 */
static const uint8_t sensorAdcIndex[DC_LOAD_COUNT] =
{
    ADC_DC1_CURRENT_INDEX,
    ADC_DC2_CURRENT_INDEX
};

/* ADC error counters when calibration started: any change means a bad sample. */
static uint32_t calStartOverrun;
static uint32_t calStartError;
static uint32_t calStartTimeout;
static uint32_t calStartMissed;

void ACS712_StartCalibration(void)
{
    Loads_AllOff();

    calibrationValid = 0U;
    calibrationFault = 0U;
    calibrationSettleCount = 0U;
    calibrationSampleCount = 0U;

    for (uint8_t ch = 0; ch < DC_LOAD_COUNT; ch++)
    {
        sensorCal[ch].sum = 0.0f;
        sensorCal[ch].offset = 0.0f;
        sensorCal[ch].min = 3.3f;
        sensorCal[ch].max = 0.0f;
        sensorCal[ch].noise = 0.0f;
        sensorCal[ch].zeroCurrent = 0.0f;
    }

    calStartOverrun = adcOverrunCount;
    calStartError   = adcErrorCount;
    calStartTimeout = adcTimeoutCount;
    calStartMissed  = missedSampleCount;

    calibrationState = CAL_SETTLING;
}

void ACS712_CheckCalibrationFault(void)
{
    if ((calibrationState != CAL_SETTLING) && (calibrationState != CAL_RUNNING))
    {
        return;
    }

    if ((adcFault != 0U) ||
        (adcOverrunCount != calStartOverrun) ||
        (adcErrorCount != calStartError) ||
        (adcTimeoutCount != calStartTimeout) ||
        (missedSampleCount != calStartMissed))
    {
        calibrationValid = 0U;
        calibrationFault = 1U;
        calibrationState = CAL_FAILED;

        Loads_AllOff();
    }
}

/* Called once with the last sample: compute offsets and accept or reject. */
static void FinishCalibration(void)
{
    uint8_t ok = 1;

    for (uint8_t ch = 0; ch < DC_LOAD_COUNT; ch++)
    {
        volatile SensorCalibration *cal = &sensorCal[ch];

        cal->offset = cal->sum / (float)CAL_SAMPLE_COUNT;
        cal->noise  = cal->max - cal->min;

        if ((cal->offset < CAL_OFFSET_MIN) ||
            (cal->offset > CAL_OFFSET_MAX) ||
            (cal->noise > CAL_MAX_NOISE))
        {
            ok = 0;
        }
    }

    calibrationValid = ok ? 1U : 0U;
    calibrationFault = ok ? 0U : 1U;
    calibrationState = ok ? CAL_COMPLETE : CAL_FAILED;

    Loads_AllOff();
}

void ACS712_ProcessCalibration(void)
{
    ACS712_CheckCalibrationFault();

    switch (calibrationState)
    {
    case CAL_SETTLING:
        /* Let the sensors settle before averaging. */
        Loads_AllOff();

        calibrationSettleCount++;
        if (calibrationSettleCount >= CAL_SETTLE_SAMPLES)
        {
            calibrationState = CAL_RUNNING;
        }
        break;

    case CAL_RUNNING:
        Loads_AllOff();

        for (uint8_t ch = 0; ch < DC_LOAD_COUNT; ch++)
        {
            volatile SensorCalibration *cal = &sensorCal[ch];
            float v = adcVoltage[sensorAdcIndex[ch]];

            cal->sum += v;
            if (v < cal->min) { cal->min = v; }
            if (v > cal->max) { cal->max = v; }
        }

        calibrationSampleCount++;
        if (calibrationSampleCount >= CAL_SAMPLE_COUNT)
        {
            FinishCalibration();
        }
        break;

    case CAL_COMPLETE:
        /* Diagnostic only: current each sensor reads with its offset applied. */
        if ((calibrationValid != 0U) && (adcFault == 0U))
        {
            for (uint8_t ch = 0; ch < DC_LOAD_COUNT; ch++)
            {
                sensorCal[ch].zeroCurrent =
                    (adcVoltage[sensorAdcIndex[ch]] - sensorCal[ch].offset)
                    / ACS712_SENSITIVITY;
            }
        }
        break;

    default:
        break;
    }
}
