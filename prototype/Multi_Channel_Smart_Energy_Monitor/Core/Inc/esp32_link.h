/**
 * @file    esp32_link.h
 * @brief   Text protocol with the ESP32-S3 Wi-Fi bridge on USART3.
 *
 * One command or reply per line, fields separated by commas, '\n' ends a line.
 *
 * ESP32 -> STM32 commands            STM32 -> ESP32 replies
 *   PING                               ACK,PING
 *   SET,<ch>,ON | SET,<ch>,OFF         ACK,SET,<ch>,<ON|OFF> or ERR,LOAD_REJECTED
 *   ALL,OFF                            ACK,ALL,OFF
 *   LIMIT,<ch>,<amps>                  see esp32_link.c
 *   RESET                              ERR,USE_LOCAL_RESET_BUTTON
 *   <ch> = DC1 | DC2 | AC1 | AC2       anything else: ERR,INVALID_COMMAND
 *
 * Every ESP32_TELEMETRY_PERIOD_MS the STM32 also sends one line per channel:
 *   DATA,<ch>,<V>,<A>,<W>,<Wh>,<on>,<fault>,<limit A>,<time ms>
 *
 * Safety: loads may only turn ON while the ESP32 is connected (a PING in the
 * last ESP32_TIMEOUT_MS). If PINGs stop, every load is switched OFF.
 */
#ifndef ESP32_LINK_H
#define ESP32_LINK_H

#include <stdint.h>

extern volatile uint8_t  esp32Connected;

/* Diagnostics */
extern volatile uint32_t esp32RxCount;
extern volatile uint32_t esp32TxCount;
extern volatile uint32_t esp32RxErrorCount;
extern volatile uint32_t esp32TxErrorCount;
extern volatile uint32_t esp32ValidCommandCount;
extern volatile uint32_t esp32InvalidCommandCount;

void ESP32_Init(void);
void ESP32_ProcessCommand(void);     /* every main-loop pass */
void ESP32_SendResponse(void);
void ESP32_SendTelemetry(void);
void ESP32_CheckTimeout(void);

/* Called from the HAL interrupt callbacks in main.c */
void ESP32_OnByteReceived(void);
void ESP32_OnTxComplete(void);
void ESP32_OnUartError(void);

#endif /* ESP32_LINK_H */
