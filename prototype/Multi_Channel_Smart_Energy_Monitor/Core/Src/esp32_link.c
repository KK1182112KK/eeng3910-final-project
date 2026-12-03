/**
 * @file    esp32_link.c
 * @brief   Text protocol with the ESP32-S3 Wi-Fi bridge on USART3.
 */
#include "esp32_link.h"
#include "app_config.h"
#include "usart.h"
#include "loads.h"
#include "board_io.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

volatile uint8_t  esp32Connected = 0;
volatile uint32_t esp32RxCount = 0;
volatile uint32_t esp32TxCount = 0;
volatile uint32_t esp32RxErrorCount = 0;
volatile uint32_t esp32TxErrorCount = 0;
volatile uint32_t esp32ValidCommandCount = 0;
volatile uint32_t esp32InvalidCommandCount = 0;

/* Receive: the interrupt collects one line into esp32RxBuffer. */
static uint8_t          esp32RxByte = 0;
static char             esp32RxBuffer[ESP32_RX_BUFFER_SIZE];
static volatile uint16_t esp32RxIndex = 0;
static volatile uint8_t  esp32CommandReady = 0;   /* a full line is waiting */
static volatile uint8_t  esp32RxOverflow = 0;     /* drop the current line  */

/* Transmit: one buffer, shared by replies and telemetry. */
static char             esp32TxBuffer[ESP32_TX_BUFFER_SIZE];
static volatile uint8_t esp32TxBusy = 0;
static uint32_t         lastESP32TelemetryTick = 0;
static uint32_t         lastESP32RxTick = 0;      /* time of the last PING */

/* One reply waits here until the transmitter is free. */
static char    esp32Command[ESP32_RX_BUFFER_SIZE];
static char    esp32Response[ESP32_RESPONSE_SIZE];
static uint8_t esp32ResponsePending = 0;

static void StartReceive(void)
{
    if (HAL_UART_Receive_IT(&huart3, &esp32RxByte, 1) != HAL_OK)
    {
        esp32RxErrorCount++;
    }
}

static uint8_t StartTransmit(int length)
{
    esp32TxBusy = 1;

    if (HAL_UART_Transmit_IT(&huart3, (uint8_t *)esp32TxBuffer,
                             (uint16_t)length) != HAL_OK)
    {
        esp32TxBusy = 0;
        esp32TxErrorCount++;
        return 0;
    }

    return 1;
}

void ESP32_Init(void)
{
    esp32RxIndex = 0;
    esp32CommandReady = 0;
    esp32RxOverflow = 0;
    esp32TxBusy = 0;
    esp32Connected = 0;

    lastESP32RxTick = HAL_GetTick();
    lastESP32TelemetryTick = HAL_GetTick();

    memset(esp32RxBuffer, 0, sizeof(esp32RxBuffer));

    StartReceive();
}

/* ---- replies ----------------------------------------------------------- */

static void QueueResponse(const char *response)
{
    snprintf(esp32Response, sizeof(esp32Response), "%s\n", response);
    esp32ResponsePending = 1;
}

static void Reject(const char *error)
{
    esp32InvalidCommandCount++;
    QueueResponse(error);
}

static void Accept(const char *ack)
{
    esp32ValidCommandCount++;
    QueueResponse(ack);
}

void ESP32_SendResponse(void)
{
    if (!esp32ResponsePending || esp32TxBusy)
    {
        return;
    }

    int length = snprintf(esp32TxBuffer, sizeof(esp32TxBuffer), "%s", esp32Response);

    if ((length <= 0) || (length >= (int)sizeof(esp32TxBuffer)))
    {
        esp32ResponsePending = 0;
        esp32TxErrorCount++;
        return;
    }

    if (StartTransmit(length))
    {
        esp32ResponsePending = 0;
    }
}

/* ---- telemetry --------------------------------------------------------- */

void ESP32_SendTelemetry(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - lastESP32TelemetryTick < ESP32_TELEMETRY_PERIOD_MS) || esp32TxBusy)
    {
        return;
    }

    lastESP32TelemetryTick = now;

    int length = 0;

    for (LoadId id = LOAD_DC1; id < LOAD_COUNT; id++)
    {
        const Load *load = &loads[id];
        size_t room = (length < (int)sizeof(esp32TxBuffer))
                      ? sizeof(esp32TxBuffer) - (size_t)length : 0U;

        int n = snprintf(esp32TxBuffer + (room ? length : 0), room,
                         "DATA,%s,%.3f,%.3f,%.3f,%.6f,%u,%u,%.2f,%lu\n",
                         load->name,
                         load->voltage, load->current, load->power, load->energyWh,
                         (unsigned int)load->on, (unsigned int)load->fault,
                         load->currentLimit, (unsigned long)now);
        if (n < 0)
        {
            length = -1;
            break;
        }
        length += n;
    }

    if ((length <= 0) || (length >= (int)sizeof(esp32TxBuffer)))
    {
        esp32TxErrorCount++;
        return;
    }

    StartTransmit(length);
}

/* ---- commands ---------------------------------------------------------- */

/* SET: an ON request needs a live ESP32 link and a healthy system. */
static uint8_t Remote_SetLoad(const char *channel, uint8_t state)
{
    if (state == 1 && (!esp32Connected || !System_IsHealthy() || FaultReset_IsPressed()))
    {
        return 0;
    }

    Load *load = Load_FindByName(channel);
    if (load == NULL)
    {
        return 0;
    }

    Load_SetState((LoadId)(load - loads), state);
    return (load->on == state);
}

static uint8_t Remote_SetLimit(const char *channel, float limit)
{
    if (!isfinite(limit) || limit < MIN_CURRENT_LIMIT || limit > MAX_CURRENT_LIMIT)
    {
        return 0;
    }

    Load *load = Load_FindByName(channel);
    if (load == NULL)
    {
        return 0;
    }

    load->currentLimit = limit;
    return 1;
}

static void HandlePing(void)
{
    lastESP32RxTick = HAL_GetTick();
    esp32Connected = 1;
    Accept("ACK,PING");
}

static void HandleAllOff(void)
{
    Loads_AllOff();
    Accept("ACK,ALL,OFF");
}

static void HandleSet(const char *channel, const char *value)
{
    uint8_t requestedState;

    if (strcmp(value, "ON") == 0)
    {
        requestedState = 1;
    }
    else if (strcmp(value, "OFF") == 0)
    {
        requestedState = 0;
    }
    else
    {
        Reject("ERR,INVALID_STATE");
        return;
    }

    if (Remote_SetLoad(channel, requestedState))
    {
        char ack[64];
        snprintf(ack, sizeof(ack), "ACK,SET,%s,%s", channel, value);
        Accept(ack);
    }
    else
    {
        Reject("ERR,LOAD_REJECTED");
    }
}

/* LIMIT,<ch>,<amps>: accepted range MIN_CURRENT_LIMIT..MAX_CURRENT_LIMIT.
 * Fixed in v1.1: the presented firmware applied the limit but then replied
 * ERR,INVALID_COMMAND (the branch had no return), after a DEBUG line. */
static void HandleLimit(const char *channel, const char *value)
{
    char *end;
    float limit = strtof(value, &end);

    if (end == value)
    {
        Reject("ERR,CONVERSION_FAILED");
        return;
    }

    if (*end != '\0')
    {
        Reject("ERR,TRAILING_CHARACTERS");
        return;
    }

    if (!Remote_SetLimit(channel, limit))
    {
        Reject("ERR,LIMIT_REJECTED");
        return;
    }

    char ack[64];
    snprintf(ack, sizeof(ack), "ACK,LIMIT,%s,%.2f", channel, limit);
    Accept(ack);
}

void ESP32_ProcessCommand(void)
{
    /* Wait until the previous reply has gone out. */
    if (!esp32CommandReady || esp32ResponsePending)
    {
        return;
    }

    __disable_irq();
    memcpy(esp32Command, esp32RxBuffer, sizeof(esp32Command));
    esp32CommandReady = 0;
    __enable_irq();

    esp32Command[ESP32_RX_BUFFER_SIZE - 1U] = '\0';

    char *context;
    char *command = strtok_r(esp32Command, ",", &context);
    char *channel = strtok_r(NULL, ",", &context);
    char *value   = strtok_r(NULL, ",", &context);
    char *extra   = strtok_r(NULL, ",", &context);

    if (command == NULL || extra != NULL)
    {
        Reject("ERR,INVALID_COMMAND");
        return;
    }

    if (strcmp(command, "PING") == 0 && channel == NULL)
    {
        HandlePing();
        return;
    }

    if (strcmp(command, "ALL") == 0 && channel != NULL &&
        strcmp(channel, "OFF") == 0 && value == NULL)
    {
        HandleAllOff();
        return;
    }

    if (strcmp(command, "SET") == 0 && channel != NULL && value != NULL)
    {
        HandleSet(channel, value);
        return;
    }

    if (strcmp(command, "LIMIT") == 0 && channel != NULL && value != NULL)
    {
        HandleLimit(channel, value);
        return;
    }

    if (strcmp(command, "RESET") == 0)
    {
        /* Faults are cleared only with the button on the board. */
        Reject("ERR,USE_LOCAL_RESET_BUTTON");
        return;
    }

    Reject("ERR,INVALID_COMMAND");
}

/* No PING for ESP32_TIMEOUT_MS: treat the link as lost and switch all OFF. */
void ESP32_CheckTimeout(void)
{
    if (esp32Connected && (HAL_GetTick() - lastESP32RxTick >= ESP32_TIMEOUT_MS))
    {
        esp32Connected = 0;
    }

    if (!esp32Connected)
    {
        Loads_AllOff();
    }
}

/* ---- interrupt side ---------------------------------------------------- */

/* A UART error (overrun, noise, framing) makes the HAL stop the receive
 * interrupt. Fixed in v1.1: the presented firmware had no error callback, so
 * one error stopped reception for good; PINGs were no longer seen and every
 * load went OFF after ESP32_TIMEOUT_MS. Now the damaged line is dropped and
 * reception restarts. */
void ESP32_OnUartError(void)
{
    esp32RxErrorCount++;

    esp32RxIndex = 0;
    esp32RxOverflow = 1;     /* ignore the rest of the damaged line */

    StartReceive();
}

void ESP32_OnTxComplete(void)
{
    esp32TxBusy = 0;
    esp32TxCount++;
}

void ESP32_OnByteReceived(void)
{
    char received = (char)esp32RxByte;

    esp32RxCount++;

    if (received == '\n')
    {
        /* End of line: hand it to the main loop if it is complete and the
         * previous command has been taken. */
        if (!esp32CommandReady && !esp32RxOverflow && esp32RxIndex > 0)
        {
            esp32RxBuffer[esp32RxIndex] = '\0';
            esp32CommandReady = 1;
        }

        esp32RxIndex = 0;
        esp32RxOverflow = 0;
    }
    else if (received != '\r')
    {
        if (esp32CommandReady)
        {
            esp32RxOverflow = 1;    /* main loop has not taken the last line */
        }
        else if (!esp32RxOverflow)
        {
            if (esp32RxIndex < ESP32_RX_BUFFER_SIZE - 1U)
            {
                esp32RxBuffer[esp32RxIndex++] = received;
            }
            else
            {
                esp32RxOverflow = 1;
                esp32RxErrorCount++;
            }
        }
    }

    StartReceive();
}
