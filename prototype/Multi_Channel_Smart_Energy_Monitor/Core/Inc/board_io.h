/**
 * @file    board_io.h
 * @brief   Alarm LED + buzzer, green status LED (LD2) and the fault-reset button.
 */
#ifndef BOARD_IO_H
#define BOARD_IO_H

#include <stdint.h>

extern uint8_t alarmState;          /* 1 = alarm LED and buzzer ON */

void    Alarm_SetState(uint8_t state);       /* PB5 LED + PB6 buzzer      */
void    StatusLed_Set(uint8_t on);           /* LD2 (PA5), ON = healthy   */
uint8_t FaultReset_IsPressed(void);          /* PB7, active low           */

#endif /* BOARD_IO_H */
