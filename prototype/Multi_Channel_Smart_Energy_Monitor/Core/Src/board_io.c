/**
 * @file    board_io.c
 * @brief   Alarm LED + buzzer, green status LED (LD2) and the fault-reset button.
 */
#include "board_io.h"
#include "main.h"

uint8_t alarmState = 0;

void Alarm_SetState(uint8_t state)
{
    GPIO_PinState level = (state == 1) ? GPIO_PIN_SET : GPIO_PIN_RESET;

    HAL_GPIO_WritePin(ALARM_LED_GPIO_Port, ALARM_LED_Pin, level);
    HAL_GPIO_WritePin(BUZZER_CTRL_GPIO_Port, BUZZER_CTRL_Pin, level);

    alarmState = (state == 1) ? 1 : 0;
}

void StatusLed_Set(uint8_t on)
{
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

uint8_t FaultReset_IsPressed(void)
{
    /* The button pulls PB7 low when pressed. */
    return (HAL_GPIO_ReadPin(FAULT_RESET_GPIO_Port, FAULT_RESET_Pin) == GPIO_PIN_RESET) ? 1 : 0;
}
