/**
 * @file    loads.c
 * @brief   ON/OFF control of the four load channels.
 */
#include "loads.h"
#include "app_config.h"
#include "board_io.h"
#include "adc_sampler.h"
#include "sensor_calibration.h"
#include "dc_meter.h"
#include <string.h>

Load loads[LOAD_COUNT] =
{
    [LOAD_DC1] = { .name = "DC1", .port = DC1_CTRL_GPIO_Port, .pin = DC1_CTRL_Pin,
                   .currentLimit = DC1_CURRENT_LIMIT_DEFAULT },
    [LOAD_DC2] = { .name = "DC2", .port = DC2_CTRL_GPIO_Port, .pin = DC2_CTRL_Pin,
                   .currentLimit = DC2_CURRENT_LIMIT_DEFAULT },
    [LOAD_AC1] = { .name = "AC1", .port = NULL, .pin = 0,
                   .currentLimit = AC1_CURRENT_LIMIT_DEFAULT },
    [LOAD_AC2] = { .name = "AC2", .port = NULL, .pin = 0,
                   .currentLimit = AC2_CURRENT_LIMIT_DEFAULT },
};

uint8_t System_IsHealthy(void)
{
    return calibrationValid &&
           measurementValid &&
           !calibrationFault &&
           !adcFault &&
           !sensorFault;
}

void Load_SetState(LoadId id, uint8_t state)
{
    Load *load = &loads[id];

    uint8_t turnOn = (state == 1) &&
                     System_IsHealthy() &&
                     !load->fault &&
                     !FaultReset_IsPressed();

    /* AC channels are software models: they only have a state flag. */
    if (load->port != NULL)
    {
        HAL_GPIO_WritePin(load->port, load->pin,
                          turnOn ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }

    load->on = turnOn;
}

void Loads_AllOff(void)
{
    for (LoadId id = LOAD_DC1; id < LOAD_COUNT; id++)
    {
        Load_SetState(id, 0);
    }
}

Load *Load_FindByName(const char *name)
{
    for (LoadId id = LOAD_DC1; id < LOAD_COUNT; id++)
    {
        if (strcmp(name, loads[id].name) == 0)
        {
            return &loads[id];
        }
    }

    return NULL;
}
