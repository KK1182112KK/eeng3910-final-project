/**
 * @file    protection.c
 * @brief   Over-current trips, alarm output and the local fault-reset button.
 */
#include "protection.h"
#include "app_config.h"
#include "loads.h"
#include "board_io.h"
#include "adc_sampler.h"
#include "sensor_calibration.h"
#include "dc_meter.h"

static uint8_t  resetButtonStage = 0;   /* 0 released, 1 held, 2 handled */
static uint32_t resetButtonTick = 0;

static uint8_t AnySystemFault(void)
{
    return adcFault || calibrationFault || sensorFault;
}

/* Count frames over the limit and latch a trip after OVERCURRENT_SAMPLE_COUNT.
 * DC current can flow both ways, so DC checks |I|; the AC model is positive. */
static void CheckChannel(LoadId id, uint8_t checkBothDirections)
{
    Load *load = &loads[id];

    uint8_t over = (load->current > load->currentLimit) ||
                   (checkBothDirections && (load->current < -load->currentLimit));

    if (load->on && over)
    {
        load->overCount++;

        if (load->overCount >= OVERCURRENT_SAMPLE_COUNT)
        {
            load->fault = 1;
            Load_SetState(id, 0);
            load->overCount = 0;
        }
    }
    else
    {
        load->overCount = 0;
    }
}

void Protection_CheckDc(void)
{
    if (AnySystemFault())
    {
        Loads_AllOff();
        Alarm_SetState(1);
        return;
    }

    if (!measurementValid || !calibrationValid)
    {
        Loads_AllOff();
        return;
    }

    CheckChannel(LOAD_DC1, 1);
    CheckChannel(LOAD_DC2, 1);

    Protection_UpdateAlarm();
}

void Protection_CheckAc(void)
{
    if (AnySystemFault() || !measurementValid || !calibrationValid)
    {
        Load_SetState(LOAD_AC1, 0);
        Load_SetState(LOAD_AC2, 0);
        return;
    }

    CheckChannel(LOAD_AC1, 0);
    CheckChannel(LOAD_AC2, 0);

    Protection_UpdateAlarm();
}

void Protection_UpdateAlarm(void)
{
    uint8_t anyFault = AnySystemFault();

    for (LoadId id = LOAD_DC1; id < LOAD_COUNT; id++)
    {
        anyFault = anyFault || loads[id].fault;
    }

    Alarm_SetState(anyFault ? 1 : 0);
    StatusLed_Set(anyFault ? 0 : 1);
}

void Protection_ResetButton(void)
{
    if (!FaultReset_IsPressed())
    {
        resetButtonStage = 0;
        Protection_UpdateAlarm();
        return;
    }

    /* While the button is held every load stays OFF. */
    Loads_AllOff();

    if (resetButtonStage == 0)
    {
        resetButtonTick = HAL_GetTick();
        resetButtonStage = 1;
    }

    if ((resetButtonStage == 1) &&
        (HAL_GetTick() - resetButtonTick >= FAULT_RESET_HOLD_MS))
    {
        /* Faults clear only if the system itself is healthy again.
         * measurementValid == 1 means the latest frame passed the sensor
         * plausibility check, so a sensor fault can be cleared too.
         * (Fixed in v1.1: the presented firmware never cleared sensorFault,
         * so a short sensor dropout needed a power cycle.) */
        if (calibrationValid && measurementValid &&
            !adcFault && !calibrationFault)
        {
            sensorFault = 0;

            for (LoadId id = LOAD_DC1; id < LOAD_COUNT; id++)
            {
                loads[id].fault = 0;
                loads[id].overCount = 0;
            }
        }

        resetButtonStage = 2;   /* once per press */
    }

    Protection_UpdateAlarm();
}
