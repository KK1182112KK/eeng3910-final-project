/**
 * @file    dc_meter.c
 * @brief   DC1/DC2 voltage, current, power and energy from one ADC frame.
 */
#include "dc_meter.h"
#include "app_config.h"
#include "adc_sampler.h"
#include "sensor_calibration.h"
#include "board_io.h"
#include <string.h>

volatile uint8_t measurementValid = 0;
volatile uint8_t sensorFault = 0;
volatile float   dcCurrentRaw[DC_LOAD_COUNT];

/* ADC inputs of each DC channel, index LOAD_DC1 / LOAD_DC2 */
typedef struct
{
    uint8_t vposIndex;
    uint8_t vnegIndex;
    uint8_t currentIndex;
} DcInputs;

static const DcInputs dcInputs[DC_LOAD_COUNT] =
{
    { ADC_DC1_VPOS_INDEX, ADC_DC1_VNEG_INDEX, ADC_DC1_CURRENT_INDEX },
    { ADC_DC2_VPOS_INDEX, ADC_DC2_VNEG_INDEX, ADC_DC2_CURRENT_INDEX },
};

/* Moving-average filter, one buffer per channel, shared write position */
static float   filterBuffer[DC_LOAD_COUNT][CURRENT_FILTER_SIZE];
static float   filterSum[DC_LOAD_COUNT];
static uint8_t filterIndex = 0;
static uint8_t filterCount = 0;

/* Energy integration timing */
static uint32_t lastEnergyTick = 0;
static uint8_t  energyTimingValid = 0;

void DC_ResetMeasurements(void)
{
    measurementValid = 0;

    for (uint8_t ch = 0; ch < DC_LOAD_COUNT; ch++)
    {
        loads[ch].voltage = 0.0f;
        dcCurrentRaw[ch] = 0.0f;
        loads[ch].current = 0.0f;
        loads[ch].power = 0.0f;
        filterSum[ch] = 0.0f;
    }

    filterIndex = 0;
    filterCount = 0;
    memset(filterBuffer, 0, sizeof(filterBuffer));

    energyTimingValid = 0;
}

static uint8_t SensorSignalsPlausible(void)
{
    for (uint8_t ch = 0; ch < DC_LOAD_COUNT; ch++)
    {
        float v = adcVoltage[dcInputs[ch].currentIndex];

        if ((v < SENSOR_PLAUSIBLE_MIN_V) || (v > SENSOR_PLAUSIBLE_MAX_V))
        {
            return 0;
        }
    }

    return 1;
}

/* Add one sample to channel ch's moving average and return the new mean. */
static float FilterCurrent(uint8_t ch, float sample)
{
    filterSum[ch] -= filterBuffer[ch][filterIndex];
    filterBuffer[ch][filterIndex] = sample;
    filterSum[ch] += sample;

    return filterSum[ch] / filterCount;
}

static void IntegrateEnergy(uint32_t now)
{
    if (!energyTimingValid)
    {
        lastEnergyTick = now;
        energyTimingValid = 1;
        return;
    }

    uint32_t dtMs = now - lastEnergyTick;
    lastEnergyTick = now;

    if (dtMs > MAX_ENERGY_DT_MS)
    {
        return;     /* do not integrate across a sampling gap */
    }

    float dtHours = (float)dtMs / 3600000.0f;

    for (uint8_t ch = 0; ch < DC_LOAD_COUNT; ch++)
    {
        if (loads[ch].power > 0.0f)     /* count consumed energy only */
        {
            loads[ch].energyWh += loads[ch].power * dtHours;
        }
    }
}

void DC_UpdateMeasurements(void)
{
    uint32_t now = HAL_GetTick();

    /* No measurements until calibration has passed. */
    if (!calibrationValid || calibrationFault || adcFault)
    {
        Loads_AllOff();
        DC_ResetMeasurements();
        return;
    }

    /* A sensor pin near 0 V or 3.3 V means a broken sensor or wire. */
    if (!SensorSignalsPlausible())
    {
        sensorFault = 1;
        Loads_AllOff();
        Alarm_SetState(1);
        DC_ResetMeasurements();
        return;
    }

    /* The filter count grows to CURRENT_FILTER_SIZE during the first frames. */
    uint8_t nextCount = (filterCount < CURRENT_FILTER_SIZE)
                        ? (uint8_t)(filterCount + 1U) : filterCount;
    filterCount = nextCount;

    for (uint8_t ch = 0; ch < DC_LOAD_COUNT; ch++)
    {
        const DcInputs *in = &dcInputs[ch];
        Load *load = &loads[ch];

        load->voltage = (adcVoltage[in->vposIndex] - adcVoltage[in->vnegIndex])
                        * DC_VOLTAGE_GAIN;

        dcCurrentRaw[ch] = (adcVoltage[in->currentIndex] - sensorCal[ch].offset)
                           / DC_CURRENT_GAIN;

        load->current = FilterCurrent(ch, dcCurrentRaw[ch]);
        load->power = load->voltage * load->current;
    }

    filterIndex++;
    if (filterIndex >= CURRENT_FILTER_SIZE)
    {
        filterIndex = 0;
    }

    measurementValid = 1;

    IntegrateEnergy(now);
}
