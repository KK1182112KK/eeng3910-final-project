/**
 * @file    ac_model.c
 * @brief   AC1/AC2 software models (fixed nominal values while ON).
 */
#include "ac_model.h"
#include "app_config.h"
#include <math.h>

volatile float acApparentPower[AC_LOAD_COUNT];
volatile float acReactivePower[AC_LOAD_COUNT];

typedef struct
{
    LoadId id;
    float  nominalCurrent;   /* A rms */
    float  powerFactor;
} AcModel;

static const AcModel acModels[AC_LOAD_COUNT] =
{
    { LOAD_AC1, AC1_NOMINAL_CURRENT, AC1_POWER_FACTOR },
    { LOAD_AC2, AC2_NOMINAL_CURRENT, AC2_POWER_FACTOR },
};

static uint32_t lastACEnergyTick = 0;
static uint8_t  acEnergyTimingValid = 0;

void AC_UpdateMeasurements(void)
{
    uint32_t now = HAL_GetTick();

    for (uint8_t i = 0; i < AC_LOAD_COUNT; i++)
    {
        Load *load = &loads[acModels[i].id];

        if (load->on)
        {
            load->voltage = AC_NOMINAL_VOLTAGE;
            load->current = acModels[i].nominalCurrent;

            acApparentPower[i] = load->voltage * load->current;          /* S = V I    */
            load->power = acApparentPower[i] * acModels[i].powerFactor;  /* P = S pf   */
            acReactivePower[i] = sqrtf((acApparentPower[i] * acApparentPower[i]) -
                                       (load->power * load->power));     /* Q = sqrt(S^2 - P^2) */
        }
        else
        {
            load->voltage = 0.0f;
            load->current = 0.0f;
            acApparentPower[i] = 0.0f;
            load->power = 0.0f;
            acReactivePower[i] = 0.0f;
        }
    }

    if (!acEnergyTimingValid)
    {
        lastACEnergyTick = now;
        acEnergyTimingValid = 1;
        return;
    }

    uint32_t dtMs = now - lastACEnergyTick;
    lastACEnergyTick = now;

    if (dtMs <= MAX_ENERGY_DT_MS)
    {
        float dtHours = (float)dtMs / 3600000.0f;

        for (uint8_t i = 0; i < AC_LOAD_COUNT; i++)
        {
            Load *load = &loads[acModels[i].id];

            if (load->on)
            {
                load->energyWh += load->power * dtHours;
            }
        }
    }
}
