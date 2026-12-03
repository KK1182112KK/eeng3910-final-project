/**
 * @file    debug_console.h
 * @brief   Once-a-second text report on USART2 (ST-LINK virtual COM port,
 *          open it with PuTTY at 115200 baud).
 */
#ifndef DEBUG_CONSOLE_H
#define DEBUG_CONSOLE_H

#include <stdint.h>

extern volatile uint32_t telemetryTxCount;
extern volatile uint32_t telemetryErrorCount;

void Telemetry_Send(void);            /* every main-loop pass, rate-limited */
void Telemetry_OnTxComplete(void);    /* from HAL_UART_TxCpltCallback       */

#endif /* DEBUG_CONSOLE_H */
