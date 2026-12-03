/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_CHANNEL_COUNT  6U
#define ADC_MAX_VALUE      4095.0f
#define ADC_REFERENCE      3.3f
#define ADC_TIMEOUT_MS     5U

#define DC_VOLTAGE_GAIN       5.7f
#define DC_CURRENT_GAIN       0.060f

#define CURRENT_FILTER_SIZE   10U

#define TELEMETRY_PERIOD_MS   1000U
#define MAX_ENERGY_DT_MS      40U

/* ACS712 calibration configuration */

#define ACS712_DC1_INDEX       2U
#define ACS712_DC2_INDEX       5U

#define CAL_SETTLE_SAMPLES     250U
#define CAL_SAMPLE_COUNT       200U

#define ACS712_SENSITIVITY     0.060f

#define CAL_OFFSET_MIN         1.40f
#define CAL_OFFSET_MAX         1.60f

#define CAL_MAX_NOISE          0.030f

#define CAL_IDLE               0U
#define CAL_SETTLING           1U
#define CAL_RUNNING            2U
#define CAL_COMPLETE           3U
#define CAL_FAILED             4U

/* Overcurrent protection configuration */
#define DC1_CURRENT_LIMIT_DEFAULT  0.80f
#define DC2_CURRENT_LIMIT_DEFAULT  0.80f
#define OVERCURRENT_SAMPLE_COUNT   5U

/* Simulated AC channel configuration */

#define AC_NOMINAL_VOLTAGE       120.0f
#define AC_NOMINAL_FREQUENCY      60.0f

#define AC1_NOMINAL_CURRENT        0.65f
#define AC2_NOMINAL_CURRENT        0.40f

#define AC1_POWER_FACTOR           0.90f
#define AC2_POWER_FACTOR           0.80f

#define AC1_CURRENT_LIMIT_DEFAULT  0.80f
#define AC2_CURRENT_LIMIT_DEFAULT  0.80f

/* STM32 - ESP32 communication configuration */

#define ESP32_RX_BUFFER_SIZE       128U
#define ESP32_TX_BUFFER_SIZE       512U
#define ESP32_TELEMETRY_PERIOD_MS  1000U
#define ESP32_TIMEOUT_MS           5000U

#define MIN_CURRENT_LIMIT  0.10f
#define MAX_CURRENT_LIMIT  0.80f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// Existing GPIO state variables
uint8_t dc1State = 0;
uint8_t dc2State = 0;
uint8_t alarmState = 0;

/* DC voltage measurements */
volatile float dc1Voltage = 0.0f;
volatile float dc2Voltage = 0.0f;

/* Unfiltered current measurements */
volatile float dc1CurrentRaw = 0.0f;
volatile float dc2CurrentRaw = 0.0f;

/* Filtered current measurements */
volatile float dc1Current = 0.0f;
volatile float dc2Current = 0.0f;

/* Power measurements */
volatile float dc1Power = 0.0f;
volatile float dc2Power = 0.0f;

/* Energy measurements */
volatile float dc1EnergyWh = 0.0f;
volatile float dc2EnergyWh = 0.0f;

/* Moving average filter */
static float dc1CurrentBuffer[CURRENT_FILTER_SIZE];
static float dc2CurrentBuffer[CURRENT_FILTER_SIZE];

static float dc1CurrentSum = 0.0f;
static float dc2CurrentSum = 0.0f;

static uint8_t currentFilterIndex = 0;
static uint8_t currentFilterCount = 0;

/* Measurement timing */
static uint32_t lastEnergyTick = 0;
static uint8_t energyTimingValid = 0;

volatile uint8_t measurementValid = 0;

/* USART2 telemetry */
static uint32_t lastTelemetryTick = 0;
static char telemetryBuffer[512];

volatile uint8_t telemetryBusy = 0;
volatile uint32_t telemetryTxCount = 0;
volatile uint32_t telemetryErrorCount = 0;

// Existing TIM3 variables
volatile uint8_t samplingFlag = 0;
volatile uint32_t timerInterruptCount = 0;
volatile uint32_t processedSampleCount = 0;

// ADC result storage
volatile uint16_t adcRaw[ADC_CHANNEL_COUNT] = {0};
volatile float adcVoltage[ADC_CHANNEL_COUNT] = {0};

// ADC sequence management
volatile uint8_t adcIndex = 0;
volatile uint8_t adcBusy = 0;
volatile uint8_t adcFrameReady = 0;
volatile uint8_t adcNextConversion = 0;

// Diagnostic counters
volatile uint32_t adcConversionCount = 0;
volatile uint32_t adcFrameCount = 0;
volatile uint32_t adcOverrunCount = 0;
volatile uint32_t adcErrorCount = 0;
volatile uint32_t adcTimeoutCount = 0;
volatile uint32_t missedSampleCount = 0;
volatile uint32_t adcLastError = 0;

// ADC fault and timeout management
volatile uint8_t adcFault = 0;
uint32_t adcFrameStartTick = 0;

/* ACS712 calibration variables */

volatile uint8_t calibrationState = CAL_IDLE;
volatile uint8_t calibrationValid = 0U;
volatile uint8_t calibrationFault = 0U;

volatile uint32_t calibrationSettleCount = 0U;
volatile uint32_t calibrationSampleCount = 0U;

/* Accumulated voltage measurements */
volatile float dc1CalSum = 0.0f;
volatile float dc2CalSum = 0.0f;

/* Calculated zero-current offsets */
volatile float dc1Offset = 0.0f;
volatile float dc2Offset = 0.0f;

/* Minimum measured voltages */
volatile float dc1CalMin = 3.3f;
volatile float dc2CalMin = 3.3f;

/* Maximum measured voltages */
volatile float dc1CalMax = 0.0f;
volatile float dc2CalMax = 0.0f;

/* Peak-to-peak voltage variation */
volatile float dc1CalNoise = 0.0f;
volatile float dc2CalNoise = 0.0f;

/* Diagnostic zero-current estimates */
volatile float dc1ZeroCurrent = 0.0f;
volatile float dc2ZeroCurrent = 0.0f;

/* Acquisition diagnostic baselines */
static uint32_t calStartOverrun;
static uint32_t calStartError;
static uint32_t calStartTimeout;
static uint32_t calStartMissed;

/* Overcurrent protection variables */

volatile float dc1CurrentLimit =
    DC1_CURRENT_LIMIT_DEFAULT;

volatile float dc2CurrentLimit =
    DC2_CURRENT_LIMIT_DEFAULT;

volatile uint8_t dc1Fault = 0;
volatile uint8_t dc2Fault = 0;

volatile uint8_t dc1OverCount = 0;
volatile uint8_t dc2OverCount = 0;

volatile uint8_t sensorFault = 0;

/* Fault reset pushbutton variables */

static uint8_t resetButtonHandled = 0;
static uint32_t resetButtonTick = 0;

/* AC1 simulated measurements */

volatile float ac1Voltage = 0.0f;
volatile float ac1Current = 0.0f;
volatile float ac1Power = 0.0f;
volatile float ac1ApparentPower = 0.0f;
volatile float ac1ReactivePower = 0.0f;
volatile float ac1EnergyWh = 0.0f;

volatile float ac1CurrentLimit =
    AC1_CURRENT_LIMIT_DEFAULT;

volatile uint8_t ac1State = 0;
volatile uint8_t ac1Fault = 0;
volatile uint8_t ac1OverCount = 0;


/* AC2 simulated measurements */

volatile float ac2Voltage = 0.0f;
volatile float ac2Current = 0.0f;
volatile float ac2Power = 0.0f;
volatile float ac2ApparentPower = 0.0f;
volatile float ac2ReactivePower = 0.0f;
volatile float ac2EnergyWh = 0.0f;

volatile float ac2CurrentLimit =
    AC2_CURRENT_LIMIT_DEFAULT;

volatile uint8_t ac2State = 0;
volatile uint8_t ac2Fault = 0;
volatile uint8_t ac2OverCount = 0;


/* AC energy timing */

static uint32_t lastACEnergyTick = 0;
static uint8_t acEnergyTimingValid = 0;

/* USART3 receive variables */

static uint8_t esp32RxByte = 0;

static char esp32RxBuffer[ESP32_RX_BUFFER_SIZE];

static volatile uint16_t esp32RxIndex = 0;

static volatile uint8_t esp32CommandReady = 0;
static volatile uint8_t esp32RxOverflow = 0;


/* USART3 transmit variables */

static char esp32TxBuffer[ESP32_TX_BUFFER_SIZE];

static volatile uint8_t esp32TxBusy = 0;

static uint32_t lastESP32TelemetryTick = 0;


/* USART3 communication diagnostics */

volatile uint32_t esp32RxCount = 0;
volatile uint32_t esp32TxCount = 0;
volatile uint32_t esp32RxErrorCount = 0;
volatile uint32_t esp32TxErrorCount = 0;


/* ESP32 connection monitoring */

volatile uint8_t esp32Connected = 0;

static uint32_t lastESP32RxTick = 0;

/* Remote command processing */

static char esp32Command[ESP32_RX_BUFFER_SIZE];

static char esp32Response[128];

static uint8_t esp32ResponsePending = 0;

volatile uint32_t esp32ValidCommandCount = 0;

volatile uint32_t esp32InvalidCommandCount = 0;

/* Adjustable current limit range */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void DC1_SetState(uint8_t state);
void DC2_SetState(uint8_t state);
void AllLoadsOff(void);
void Alarm_SetState(uint8_t state);
uint8_t FaultReset_IsPressed(void);

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

// Existing GPIO functions
void DC1_SetState(uint8_t state);
void DC2_SetState(uint8_t state);
void AllLoadsOff(void);
void Alarm_SetState(uint8_t state);
uint8_t FaultReset_IsPressed(void);

// ADC functions
void ADC_StartFrame(void);
void ADC_ProcessFrame(void);
void ADC_HandleFault(void);

// Interrupt callbacks
void HAL_TIM_PeriodElapsedCallback(
    TIM_HandleTypeDef *htim);

void HAL_ADC_ConvCpltCallback(
    ADC_HandleTypeDef *hadc);

void HAL_ADC_ErrorCallback(
    ADC_HandleTypeDef *hadc);

void ACS712_StartCalibration(void);
void ACS712_ProcessCalibration(void);
void ACS712_CheckCalibrationFault(void);

void DC_ResetMeasurements(void);
void DC_UpdateMeasurements(void);
void Telemetry_Send(void);

/* Protection function prototypes */
void Protection_Check(void);
void Protection_UpdateAlarm(void);
void Protection_ResetButton(void);

/* AC simulation function prototype */
void AC_UpdateMeasurements(void);

/* AC load control and protection */
void AC1_SetState(uint8_t state);
void AC2_SetState(uint8_t state);
void AC_Protection_Check(void);

/* ESP32 communication functions */

void ESP32_Init(void);
void ESP32_SendTelemetry(void);
void ESP32_ProcessCommand(void);
void ESP32_CheckTimeout(void);

/* Remote control helper functions */

void ESP32_SendResponse(void);

void ESP32_QueueResponse(const char *response);

uint8_t Remote_SetLoad(const char *channel,
                       uint8_t state);

uint8_t Remote_SetLimit(const char *channel,
                        float limit);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// Function 1: Control DC channel 1
void DC1_SetState(uint8_t state)
{
    if (state == 1 &&
        calibrationValid &&
        measurementValid &&
        !calibrationFault &&
        !adcFault &&
        !sensorFault &&
        !dc1Fault &&
        !FaultReset_IsPressed())
    {
        HAL_GPIO_WritePin(DC1_CTRL_GPIO_Port,
                          DC1_CTRL_Pin,
                          GPIO_PIN_SET);

        dc1State = 1;
    }
    else
    {
        HAL_GPIO_WritePin(DC1_CTRL_GPIO_Port,
                          DC1_CTRL_Pin,
                          GPIO_PIN_RESET);

        dc1State = 0;
    }
}


// Function 2: Control DC channel 2
void DC2_SetState(uint8_t state)
{
    if (state == 1 &&
        calibrationValid &&
        measurementValid &&
        !calibrationFault &&
        !adcFault &&
        !sensorFault &&
        !dc2Fault &&
        !FaultReset_IsPressed())
    {
        HAL_GPIO_WritePin(DC2_CTRL_GPIO_Port,
                          DC2_CTRL_Pin,
                          GPIO_PIN_SET);

        dc2State = 1;
    }
    else
    {
        HAL_GPIO_WritePin(DC2_CTRL_GPIO_Port,
                          DC2_CTRL_Pin,
                          GPIO_PIN_RESET);

        dc2State = 0;
    }
}


// Function 3: Turn both DC channels OFF
void AllLoadsOff(void)
{
    DC1_SetState(0);
    DC2_SetState(0);
    AC1_SetState(0);
    AC2_SetState(0);
}


// Function 4: Control alarm LED and buzzer
void Alarm_SetState(uint8_t state)
{
    if (state == 1)
    {
        HAL_GPIO_WritePin(ALARM_LED_GPIO_Port, ALARM_LED_Pin, GPIO_PIN_SET);

        HAL_GPIO_WritePin(BUZZER_CTRL_GPIO_Port, BUZZER_CTRL_Pin, GPIO_PIN_SET);

        alarmState = 1;
    }
    else
    {
        HAL_GPIO_WritePin(ALARM_LED_GPIO_Port, ALARM_LED_Pin, GPIO_PIN_RESET);

        HAL_GPIO_WritePin(BUZZER_CTRL_GPIO_Port, BUZZER_CTRL_Pin, GPIO_PIN_RESET);

        alarmState = 0;
    }
}


// Function 5: Read fault reset pushbutton
uint8_t FaultReset_IsPressed(void)
{
    if (HAL_GPIO_ReadPin(FAULT_RESET_GPIO_Port, FAULT_RESET_Pin) == GPIO_PIN_RESET)
    {
        return 1;
    }

    return 0;
}

// Start a new six-channel ADC frame
void ADC_StartFrame(void)
{
    adcIndex = 0;
    adcBusy = 1;
    adcFrameReady = 0;
    adcNextConversion = 0;

    adcFrameStartTick = HAL_GetTick();

    // Start the first ADC rank
    if (HAL_ADC_Start_IT(&hadc1) != HAL_OK)
    {
        adcErrorCount++;
        adcLastError = HAL_ADC_GetError(&hadc1);
        adcFault = 1;
    }
}


// Process a completed ADC frame
void ADC_ProcessFrame(void)
{
    for (uint8_t i = 0; i < ADC_CHANNEL_COUNT; i++)
    {
        adcVoltage[i] =
            ((float)adcRaw[i] / ADC_MAX_VALUE)
            * ADC_REFERENCE;
    }
    ACS712_ProcessCalibration();
    DC_UpdateMeasurements();
    AC_UpdateMeasurements();
    Protection_Check();
    AC_Protection_Check();
    processedSampleCount++;

    // Release the completed frame
    adcFrameReady = 0;
}


// Handle ADC acquisition failure
void ADC_HandleFault(void)
{
    // Immediately disable both DC outputs
    AllLoadsOff();

    // Stop ADC interrupt acquisition
    HAL_ADC_Stop_IT(&hadc1);

    // Stop periodic sampling
    HAL_TIM_Base_Stop_IT(&htim3);

    adcBusy = 0;
    adcNextConversion = 0;
    adcFrameReady = 0;
    samplingFlag = 0;

    // Activate alarm indicators
    Alarm_SetState(1);

    // Turn OFF green status LED
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
}

void ACS712_StartCalibration(void)
{
    /* Maintain safe load states */
    AllLoadsOff();

    calibrationValid = 0U;
    calibrationFault = 0U;

    calibrationSettleCount = 0U;
    calibrationSampleCount = 0U;

    dc1CalSum = 0.0f;
    dc2CalSum = 0.0f;

    dc1Offset = 0.0f;
    dc2Offset = 0.0f;

    dc1CalMin = 3.3f;
    dc2CalMin = 3.3f;

    dc1CalMax = 0.0f;
    dc2CalMax = 0.0f;

    dc1CalNoise = 0.0f;
    dc2CalNoise = 0.0f;

    dc1ZeroCurrent = 0.0f;
    dc2ZeroCurrent = 0.0f;

    /* Record acquisition diagnostic baselines */
    calStartOverrun = adcOverrunCount;
    calStartError   = adcErrorCount;
    calStartTimeout = adcTimeoutCount;
    calStartMissed  = missedSampleCount;

    calibrationState = CAL_SETTLING;
}

void ACS712_CheckCalibrationFault(void)
{
    if ((calibrationState == CAL_SETTLING) ||
        (calibrationState == CAL_RUNNING))
    {
        if ((adcFault != 0U) ||
            (adcOverrunCount != calStartOverrun) ||
            (adcErrorCount != calStartError) ||
            (adcTimeoutCount != calStartTimeout) ||
            (missedSampleCount != calStartMissed))
        {
            calibrationValid = 0U;
            calibrationFault = 1U;
            calibrationState = CAL_FAILED;

            AllLoadsOff();
        }
    }
}

void ACS712_ProcessCalibration(void)
{
    float v1;
    float v2;

    ACS712_CheckCalibrationFault();

    /* Initial sensor stabilization */
    if (calibrationState == CAL_SETTLING)
    {
        AllLoadsOff();

        calibrationSettleCount++;

        if (calibrationSettleCount >= CAL_SETTLE_SAMPLES)
        {
            calibrationState = CAL_RUNNING;
        }

        return;
    }

    /* Collect calibration samples */
    if (calibrationState == CAL_RUNNING)
    {
        AllLoadsOff();

        v1 = adcVoltage[ACS712_DC1_INDEX];
        v2 = adcVoltage[ACS712_DC2_INDEX];

        /* Accumulate voltages */
        dc1CalSum += v1;
        dc2CalSum += v2;

        /* Track DC1 minimum and maximum */
        if (v1 < dc1CalMin)
        {
            dc1CalMin = v1;
        }

        if (v1 > dc1CalMax)
        {
            dc1CalMax = v1;
        }

        /* Track DC2 minimum and maximum */
        if (v2 < dc2CalMin)
        {
            dc2CalMin = v2;
        }

        if (v2 > dc2CalMax)
        {
            dc2CalMax = v2;
        }

        calibrationSampleCount++;

        /* Calculate final calibration values */
        if (calibrationSampleCount >= CAL_SAMPLE_COUNT)
        {
            dc1Offset =
                dc1CalSum / (float)CAL_SAMPLE_COUNT;

            dc2Offset =
                dc2CalSum / (float)CAL_SAMPLE_COUNT;

            dc1CalNoise = dc1CalMax - dc1CalMin;
            dc2CalNoise = dc2CalMax - dc2CalMin;

            /* Validate calibration */
            if ((dc1Offset >= CAL_OFFSET_MIN) &&
                (dc1Offset <= CAL_OFFSET_MAX) &&
                (dc2Offset >= CAL_OFFSET_MIN) &&
                (dc2Offset <= CAL_OFFSET_MAX) &&
                (dc1CalNoise <= CAL_MAX_NOISE) &&
                (dc2CalNoise <= CAL_MAX_NOISE))
            {
                calibrationValid = 1U;
                calibrationFault = 0U;
                calibrationState = CAL_COMPLETE;
            }
            else
            {
                calibrationValid = 0U;
                calibrationFault = 1U;
                calibrationState = CAL_FAILED;
            }

            AllLoadsOff();
        }

        return;
    }

    /* Diagnostic current after successful calibration */
    if ((calibrationState == CAL_COMPLETE) &&
        (calibrationValid != 0U) &&
        (adcFault == 0U))
    {
        dc1ZeroCurrent =
            (adcVoltage[ACS712_DC1_INDEX] - dc1Offset)
            / ACS712_SENSITIVITY;

        dc2ZeroCurrent =
            (adcVoltage[ACS712_DC2_INDEX] - dc2Offset)
            / ACS712_SENSITIVITY;
    }
}

void DC_ResetMeasurements(void)
{
    measurementValid = 0;

    dc1Voltage = 0.0f;
    dc2Voltage = 0.0f;

    dc1CurrentRaw = 0.0f;
    dc2CurrentRaw = 0.0f;

    dc1Current = 0.0f;
    dc2Current = 0.0f;

    dc1Power = 0.0f;
    dc2Power = 0.0f;

    dc1CurrentSum = 0.0f;
    dc2CurrentSum = 0.0f;

    currentFilterIndex = 0;
    currentFilterCount = 0;

    memset(dc1CurrentBuffer, 0,
           sizeof(dc1CurrentBuffer));

    memset(dc2CurrentBuffer, 0,
           sizeof(dc2CurrentBuffer));

    energyTimingValid = 0;
}

void DC_UpdateMeasurements(void)
{
    uint32_t now = HAL_GetTick();

    /* Reject measurements until calibration passes */
    if (!calibrationValid ||
         calibrationFault ||
         adcFault)
    {
        AllLoadsOff();
        DC_ResetMeasurements();
        return;
    }

    /* Basic sensor signal plausibility check */
    if ((adcVoltage[2] < 0.1f) ||
        (adcVoltage[2] > 3.1f) ||
        (adcVoltage[5] < 0.1f) ||
        (adcVoltage[5] > 3.1f))
    {
    	sensorFault = 1;
    	AllLoadsOff();
        Alarm_SetState(1);
        DC_ResetMeasurements();
        return;
    }

    /* STEP 3.5: Differential load voltage */
    dc1Voltage =
        (adcVoltage[0] - adcVoltage[1])
        * DC_VOLTAGE_GAIN;

    dc2Voltage =
        (adcVoltage[3] - adcVoltage[4])
        * DC_VOLTAGE_GAIN;

    /* STEP 3.6: Unfiltered current */
    dc1CurrentRaw =
        (adcVoltage[2] - dc1Offset)
        / DC_CURRENT_GAIN;

    dc2CurrentRaw =
        (adcVoltage[5] - dc2Offset)
        / DC_CURRENT_GAIN;

    /* Remove oldest filter samples */
    dc1CurrentSum -=
        dc1CurrentBuffer[currentFilterIndex];

    dc2CurrentSum -=
        dc2CurrentBuffer[currentFilterIndex];

    /* Insert newest samples */
    dc1CurrentBuffer[currentFilterIndex] =
        dc1CurrentRaw;

    dc2CurrentBuffer[currentFilterIndex] =
        dc2CurrentRaw;

    dc1CurrentSum += dc1CurrentRaw;
    dc2CurrentSum += dc2CurrentRaw;

    /* Advance circular buffer */
    currentFilterIndex++;

    if (currentFilterIndex >= CURRENT_FILTER_SIZE)
    {
        currentFilterIndex = 0;
    }

    if (currentFilterCount < CURRENT_FILTER_SIZE)
    {
        currentFilterCount++;
    }

    /* Calculate filtered currents */
    dc1Current =
        dc1CurrentSum / currentFilterCount;

    dc2Current =
        dc2CurrentSum / currentFilterCount;

    /* STEP 3.7: Power */
    dc1Power = dc1Voltage * dc1Current;
    dc2Power = dc2Voltage * dc2Current;

    measurementValid = 1;

    /* Initialize energy timing */
    if (!energyTimingValid)
    {
        lastEnergyTick = now;
        energyTimingValid = 1;
        return;
    }

    /* Elapsed time since previous frame */
    uint32_t dtMs = now - lastEnergyTick;

    lastEnergyTick = now;

    /* Do not integrate across long sampling gaps */
    if (dtMs <= MAX_ENERGY_DT_MS)
    {
        float dtHours =
            (float)dtMs / 3600000.0f;

        /* Accumulate positive consumed energy */
        if (dc1Power > 0.0f)
        {
            dc1EnergyWh += dc1Power * dtHours;
        }

        if (dc2Power > 0.0f)
        {
            dc2EnergyWh += dc2Power * dtHours;
        }
    }
}

void Telemetry_Send(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - lastTelemetryTick) <
         TELEMETRY_PERIOD_MS)
    {
        return;
    }

    if (telemetryBusy)
    {
        return;
    }

    lastTelemetryTick = now;

    int length = snprintf(
        telemetryBuffer,
        sizeof(telemetryBuffer),

        "\r\n"
        "===== SMART ENERGY MONITOR =====\r\n"
        "Time: %lu ms\r\n"
        "Calibration: %s\r\n"
        "Measurement: %s\r\n"
        "\r\n"
        "DC1: V=%.3f V  I=%.3f A\r\n"
        "     P=%.3f W  E=%.6f Wh\r\n"
        "\r\n"
        "DC2: V=%.3f V  I=%.3f A\r\n"
        "     P=%.3f W  E=%.6f Wh\r\n"
        "\r\n"
        "ADC Fault: %u\r\n"
        "================================\r\n",

        (unsigned long)now,

        calibrationValid && !calibrationFault ?
            "VALID" : "INVALID",

        measurementValid ?
            "VALID" : "INVALID",

        dc1Voltage,
        dc1Current,
        dc1Power,
        dc1EnergyWh,

        dc2Voltage,
        dc2Current,
        dc2Power,
        dc2EnergyWh,

        (unsigned int)adcFault
    );

    if ((length <= 0) ||
        (length >= sizeof(telemetryBuffer)))
    {
        telemetryErrorCount++;
        return;
    }

    telemetryBusy = 1;

    if (HAL_UART_Transmit_IT(
            &huart2,
            (uint8_t *)telemetryBuffer,
            (uint16_t)length) != HAL_OK)
    {
        telemetryBusy = 0;
        telemetryErrorCount++;
    }
}

/* Overcurrent protection */
void Protection_Check(void)
{
    if (adcFault || calibrationFault || sensorFault)
    {
        AllLoadsOff();
        Alarm_SetState(1);
        return;
    }

    if (!measurementValid || !calibrationValid)
    {
        AllLoadsOff();
        return;
    }

    /* DC1 overcurrent detection */
    if (dc1State &&
        ((dc1Current > dc1CurrentLimit) ||
         (dc1Current < -dc1CurrentLimit)))
    {
        dc1OverCount++;

        if (dc1OverCount >= OVERCURRENT_SAMPLE_COUNT)
        {
            dc1Fault = 1;
            DC1_SetState(0);
            dc1OverCount = 0;
        }
    }
    else
    {
        dc1OverCount = 0;
    }

    /* DC2 overcurrent detection */
    if (dc2State &&
        ((dc2Current > dc2CurrentLimit) ||
         (dc2Current < -dc2CurrentLimit)))
    {
        dc2OverCount++;

        if (dc2OverCount >= OVERCURRENT_SAMPLE_COUNT)
        {
            dc2Fault = 1;
            DC2_SetState(0);
            dc2OverCount = 0;
        }
    }
    else
    {
        dc2OverCount = 0;
    }

    Protection_UpdateAlarm();
}


/* Update alarm LED and buzzer */
void Protection_UpdateAlarm(void)
{
	if (dc1Fault || dc2Fault ||
	    ac1Fault || ac2Fault ||
	    adcFault || calibrationFault || sensorFault)
    {
        Alarm_SetState(1);

        HAL_GPIO_WritePin(LD2_GPIO_Port,
                          LD2_Pin,
                          GPIO_PIN_RESET);
    }
    else
    {
        Alarm_SetState(0);

        HAL_GPIO_WritePin(LD2_GPIO_Port,
                          LD2_Pin,
                          GPIO_PIN_SET);
    }
}


/* Manual fault reset pushbutton */
void Protection_ResetButton(void)
{
    if (FaultReset_IsPressed())
    {
        AllLoadsOff();

        if (!resetButtonHandled)
        {
            resetButtonTick = HAL_GetTick();
            resetButtonHandled = 1;
        }

        if (resetButtonHandled == 1 &&
            HAL_GetTick() - resetButtonTick >= 1000U)
        {
            if (calibrationValid &&
                measurementValid &&
                !adcFault &&
                !calibrationFault &&
                !sensorFault)
            {
            	dc1Fault = 0;
            	dc2Fault = 0;
            	ac1Fault = 0;
            	ac2Fault = 0;

            	dc1OverCount = 0;
            	dc2OverCount = 0;
            	ac1OverCount = 0;
            	ac2OverCount = 0;
            }

            resetButtonHandled = 2;
        }
    }
    else
    {
        resetButtonHandled = 0;
    }

    Protection_UpdateAlarm();
}

/* Simulated AC measurements */
void AC_UpdateMeasurements(void)
{
    uint32_t now = HAL_GetTick();

    /* AC1 simulated measurements */
    if (ac1State)
    {
        ac1Voltage = AC_NOMINAL_VOLTAGE;
        ac1Current = AC1_NOMINAL_CURRENT;

        ac1ApparentPower =
            ac1Voltage * ac1Current;

        ac1Power =
            ac1ApparentPower * AC1_POWER_FACTOR;

        ac1ReactivePower = sqrtf(
            (ac1ApparentPower * ac1ApparentPower) -
            (ac1Power * ac1Power));
    }
    else
    {
        ac1Voltage = 0.0f;
        ac1Current = 0.0f;
        ac1ApparentPower = 0.0f;
        ac1Power = 0.0f;
        ac1ReactivePower = 0.0f;
    }

    /* AC2 simulated measurements */
    if (ac2State)
    {
        ac2Voltage = AC_NOMINAL_VOLTAGE;
        ac2Current = AC2_NOMINAL_CURRENT;

        ac2ApparentPower =
            ac2Voltage * ac2Current;

        ac2Power =
            ac2ApparentPower * AC2_POWER_FACTOR;

        ac2ReactivePower = sqrtf(
            (ac2ApparentPower * ac2ApparentPower) -
            (ac2Power * ac2Power));
    }
    else
    {
        ac2Voltage = 0.0f;
        ac2Current = 0.0f;
        ac2ApparentPower = 0.0f;
        ac2Power = 0.0f;
        ac2ReactivePower = 0.0f;
    }

    /* Initialize AC energy timing */
    if (!acEnergyTimingValid)
    {
        lastACEnergyTick = now;
        acEnergyTimingValid = 1;
        return;
    }

    /* Calculate elapsed time */
    uint32_t dtMs = now - lastACEnergyTick;

    lastACEnergyTick = now;

    /* Accumulate AC energy */
    if (dtMs <= MAX_ENERGY_DT_MS)
    {
        float dtHours =
            (float)dtMs / 3600000.0f;

        if (ac1State)
        {
            ac1EnergyWh += ac1Power * dtHours;
        }

        if (ac2State)
        {
            ac2EnergyWh += ac2Power * dtHours;
        }
    }
}

/* Control simulated AC channel 1 */
void AC1_SetState(uint8_t state)
{
    if (state == 1 &&
        calibrationValid &&
        measurementValid &&
        !calibrationFault &&
        !adcFault &&
        !sensorFault &&
        !ac1Fault &&
        !FaultReset_IsPressed())
    {
        ac1State = 1;
    }
    else
    {
        ac1State = 0;
    }
}


/* Control simulated AC channel 2 */
void AC2_SetState(uint8_t state)
{
    if (state == 1 &&
        calibrationValid &&
        measurementValid &&
        !calibrationFault &&
        !adcFault &&
        !sensorFault &&
        !ac2Fault &&
        !FaultReset_IsPressed())
    {
        ac2State = 1;
    }
    else
    {
        ac2State = 0;
    }
}

/* Simulated AC overcurrent protection */
void AC_Protection_Check(void)
{
    if (adcFault || calibrationFault ||
        sensorFault || !measurementValid ||
        !calibrationValid)
    {
        AC1_SetState(0);
        AC2_SetState(0);
        return;
    }

    /* AC1 overcurrent protection */
    if (ac1State &&
        ac1Current > ac1CurrentLimit)
    {
        ac1OverCount++;

        if (ac1OverCount >= OVERCURRENT_SAMPLE_COUNT)
        {
            ac1Fault = 1;
            AC1_SetState(0);
            ac1OverCount = 0;
        }
    }
    else
    {
        ac1OverCount = 0;
    }

    /* AC2 overcurrent protection */
    if (ac2State &&
        ac2Current > ac2CurrentLimit)
    {
        ac2OverCount++;

        if (ac2OverCount >= OVERCURRENT_SAMPLE_COUNT)
        {
            ac2Fault = 1;
            AC2_SetState(0);
            ac2OverCount = 0;
        }
    }
    else
    {
        ac2OverCount = 0;
    }

    Protection_UpdateAlarm();
}

/* Initialize ESP32 UART communication */
void ESP32_Init(void)
{
    esp32RxIndex = 0;
    esp32CommandReady = 0;
    esp32RxOverflow = 0;
    esp32TxBusy = 0;
    esp32Connected = 0;

    lastESP32RxTick = HAL_GetTick();
    lastESP32TelemetryTick = HAL_GetTick();

    memset(esp32RxBuffer, 0,
           sizeof(esp32RxBuffer));

    if (HAL_UART_Receive_IT(&huart3,
                           &esp32RxByte, 1) != HAL_OK)
    {
        esp32RxErrorCount++;
    }
}

/* Send four-channel telemetry to ESP32 */
void ESP32_SendTelemetry(void)
{
    uint32_t now = HAL_GetTick();

    if (now - lastESP32TelemetryTick <
        ESP32_TELEMETRY_PERIOD_MS)
    {
        return;
    }

    if (esp32TxBusy)
    {
        return;
    }

    lastESP32TelemetryTick = now;

    int length = snprintf(
        esp32TxBuffer,
        sizeof(esp32TxBuffer),

        "DATA,DC1,%.3f,%.3f,%.3f,%.6f,%u,%u,%.2f,%lu\n"
        "DATA,DC2,%.3f,%.3f,%.3f,%.6f,%u,%u,%.2f,%lu\n"
        "DATA,AC1,%.3f,%.3f,%.3f,%.6f,%u,%u,%.2f,%lu\n"
        "DATA,AC2,%.3f,%.3f,%.3f,%.6f,%u,%u,%.2f,%lu\n",

        dc1Voltage, dc1Current,
        dc1Power, dc1EnergyWh,
        (unsigned int)dc1State,
        (unsigned int)dc1Fault,
        dc1CurrentLimit,
        (unsigned long)now,

        dc2Voltage, dc2Current,
        dc2Power, dc2EnergyWh,
        (unsigned int)dc2State,
        (unsigned int)dc2Fault,
        dc2CurrentLimit,
        (unsigned long)now,

        ac1Voltage, ac1Current,
        ac1Power, ac1EnergyWh,
        (unsigned int)ac1State,
        (unsigned int)ac1Fault,
        ac1CurrentLimit,
        (unsigned long)now,

        ac2Voltage, ac2Current,
        ac2Power, ac2EnergyWh,
        (unsigned int)ac2State,
        (unsigned int)ac2Fault,
        ac2CurrentLimit,
        (unsigned long)now
    );

    if (length <= 0 ||
        length >= sizeof(esp32TxBuffer))
    {
        esp32TxErrorCount++;
        return;
    }

    esp32TxBusy = 1;

    if (HAL_UART_Transmit_IT(
            &huart3,
            (uint8_t *)esp32TxBuffer,
            (uint16_t)length) != HAL_OK)
    {
        esp32TxBusy = 0;
        esp32TxErrorCount++;
    }
}

/* Remote channel switching */
uint8_t Remote_SetLoad(const char *channel,
                       uint8_t state)
{
    /* Reject ON requests when communication
       or system safety conditions are invalid */

    if (state == 1 &&
        (!esp32Connected ||
         !calibrationValid ||
         !measurementValid ||
         calibrationFault ||
         adcFault ||
         sensorFault ||
         FaultReset_IsPressed()))
    {
        return 0;
    }

    if (strcmp(channel, "DC1") == 0)
    {
        DC1_SetState(state);
        return (dc1State == state);
    }

    if (strcmp(channel, "DC2") == 0)
    {
        DC2_SetState(state);
        return (dc2State == state);
    }

    if (strcmp(channel, "AC1") == 0)
    {
        AC1_SetState(state);
        return (ac1State == state);
    }

    if (strcmp(channel, "AC2") == 0)
    {
        AC2_SetState(state);
        return (ac2State == state);
    }

    return 0;
}


/* Remote current limit adjustment */
uint8_t Remote_SetLimit(const char *channel,
                        float limit)
{
    if (!isfinite(limit) ||
        limit < MIN_CURRENT_LIMIT ||
        limit > MAX_CURRENT_LIMIT)
    {
        return 0;
    }

    if (strcmp(channel, "DC1") == 0)
    {
        dc1CurrentLimit = limit;
        return 1;
    }

    if (strcmp(channel, "DC2") == 0)
    {
        dc2CurrentLimit = limit;
        return 1;
    }

    if (strcmp(channel, "AC1") == 0)
    {
        ac1CurrentLimit = limit;
        return 1;
    }

    if (strcmp(channel, "AC2") == 0)
    {
        ac2CurrentLimit = limit;
        return 1;
    }

    return 0;
}

/* Queue a response for ESP32 */
void ESP32_QueueResponse(const char *response)
{
    snprintf(esp32Response,
             sizeof(esp32Response),
             "%s\n", response);

    esp32ResponsePending = 1;
}


/* Transmit queued response */
void ESP32_SendResponse(void)
{
    if (!esp32ResponsePending || esp32TxBusy)
    {
        return;
    }

    int length = snprintf(
        esp32TxBuffer,
        sizeof(esp32TxBuffer),
        "%s", esp32Response);

    if (length <= 0 ||
        length >= (int)sizeof(esp32TxBuffer))
    {
        esp32ResponsePending = 0;
        esp32TxErrorCount++;
        return;
    }

    esp32TxBusy = 1;

    if (HAL_UART_Transmit_IT(
            &huart3,
            (uint8_t *)esp32TxBuffer,
            (uint16_t)length) == HAL_OK)
    {
        esp32ResponsePending = 0;
    }
    else
    {
        esp32TxBusy = 0;
        esp32TxErrorCount++;
    }
}

/* Process incoming ESP32 commands */
void ESP32_ProcessCommand(void)
{
    if (!esp32CommandReady ||
        esp32ResponsePending)
    {
        return;
    }

    /* Safely copy received command */
    __disable_irq();

    memcpy(esp32Command,
           esp32RxBuffer,
           sizeof(esp32Command));

    esp32CommandReady = 0;

    __enable_irq();

    esp32Command[ESP32_RX_BUFFER_SIZE - 1U] = '\0';

    char *command;
    char *channel;
    char *value;
    char *extra;
    char *context;

    command = strtok_r(esp32Command, ",", &context);
    channel = strtok_r(NULL, ",", &context);
    value = strtok_r(NULL, ",", &context);
    extra = strtok_r(NULL, ",", &context);

    if (command == NULL || extra != NULL)
    {
        esp32InvalidCommandCount++;
        ESP32_QueueResponse("ERR,INVALID_COMMAND");
        return;
    }

    /* Heartbeat command */
    if (strcmp(command, "PING") == 0 &&
        channel == NULL)
    {
        lastESP32RxTick = HAL_GetTick();
        esp32Connected = 1;

        esp32ValidCommandCount++;
        ESP32_QueueResponse("ACK,PING");
        return;
    }

    /* Emergency all-load shutdown */
    if (strcmp(command, "ALL") == 0 &&
        channel != NULL &&
        strcmp(channel, "OFF") == 0 &&
        value == NULL)
    {
        AllLoadsOff();

        esp32ValidCommandCount++;
        ESP32_QueueResponse("ACK,ALL,OFF");
        return;
    }

    /* Individual load switching */
    if (strcmp(command, "SET") == 0 &&
        channel != NULL &&
        value != NULL)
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
            esp32InvalidCommandCount++;
            ESP32_QueueResponse("ERR,INVALID_STATE");
            return;
        }

        if (Remote_SetLoad(channel, requestedState))
        {
            char response[64];

            snprintf(response, sizeof(response),
                     "ACK,SET,%s,%s",
                     channel, value);

            esp32ValidCommandCount++;
            ESP32_QueueResponse(response);
        }
        else
        {
            esp32InvalidCommandCount++;
            ESP32_QueueResponse("ERR,LOAD_REJECTED");
        }

        return;
    }

    /* Adjustable current limit */
    if (strcmp(command, "LIMIT") == 0 &&
        channel != NULL &&
        value != NULL)
    {

    	char *end;
    	float limit = strtof(value, &end);

    	char debugMsg[128];

    	snprintf(debugMsg, sizeof(debugMsg),
    	         "DEBUG,CHANNEL=[%s],VALUE=[%s],LIMIT=%.4f",
    	         channel, value, limit);

    	ESP32_QueueResponse(debugMsg);

    	// Check 1: Was the number converted?
    	if (end == value)
    	{
    	    esp32InvalidCommandCount++;
    	    ESP32_QueueResponse("ERR,CONVERSION_FAILED");
    	    return;
    	}

    	// Check 2: Are there unexpected characters?
    	if (*end != '\0')
    	{
    	    esp32InvalidCommandCount++;
    	    ESP32_QueueResponse("ERR,TRAILING_CHARACTERS");
    	    return;
    	}

    	// Check 3: Was the limit accepted?
    	if (!Remote_SetLimit(channel, limit))
    	{
    	    esp32InvalidCommandCount++;
    	    ESP32_QueueResponse("ERR,LIMIT_REJECTED");
    	    return;
    	}

    }

    /* Remote fault reset is prohibited */
    if (strcmp(command, "RESET") == 0)
    {
        esp32InvalidCommandCount++;

        ESP32_QueueResponse(
            "ERR,USE_LOCAL_RESET_BUTTON");

        return;
    }

    /* Unrecognized command */
    esp32InvalidCommandCount++;
    ESP32_QueueResponse("ERR,INVALID_COMMAND");
}

/* ESP32 communication failsafe */
void ESP32_CheckTimeout(void)
{
    uint32_t now = HAL_GetTick();

    if (esp32Connected)
    {
        if (now - lastESP32RxTick >= ESP32_TIMEOUT_MS)
        {
            esp32Connected = 0;

            AllLoadsOff();
        }
    }
    else
    {
        AllLoadsOff();
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();

  /* USER CODE BEGIN 2 */

  /* Initialize ESP32 communication */
  ESP32_Init();

  // Maintain safe startup conditions
  AllLoadsOff();

   Alarm_SetState(0);

  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  // Calibrate ADC1 in single-ended mode
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
      AllLoadsOff();
      Alarm_SetState(1);
      Error_Handler();
  }
  ACS712_StartCalibration();
  // Clear pending timer update flag
  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);

  // Start TIM3 interrupt scheduling
  if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
  {
      AllLoadsOff();
      Alarm_SetState(1);
      Error_Handler();
  }

  // Indicate successful initialization
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  // Handle ADC faults
	      if (adcFault)
	      {
	          ADC_HandleFault();

	          // Remain safely OFF until MCU restart
	          while (1)
	          {
	              HAL_Delay(100);
	          }
	      }

	      // Detect incomplete ADC acquisition
	      if (adcBusy &&
	          (HAL_GetTick() - adcFrameStartTick
	           >= ADC_TIMEOUT_MS))
	      {
	          adcTimeoutCount++;
	          adcFault = 1;
	          continue;
	      }

	      // Process completed six-channel frame
	      if (adcFrameReady)
	      {
	          ADC_ProcessFrame();
	      }

	      ESP32_ProcessCommand();
	      ESP32_SendResponse();

	      Telemetry_Send();
	      ESP32_SendTelemetry();

	      // Start the next ADC rank when requested
	      if (adcNextConversion && adcBusy)
	      {
	          adcNextConversion = 0;

	          if (HAL_ADC_Start_IT(&hadc1) != HAL_OK)
	          {
	              adcErrorCount++;
	              adcLastError = HAL_ADC_GetError(&hadc1);
	              adcFault = 1;
	          }
	      }

	      // Start a new frame when TIM3 requests it
	      if (samplingFlag && !adcBusy && !adcFrameReady)
	      {
	          __disable_irq();

	          adcBusy = 1;
	          samplingFlag = 0;

	          __enable_irq();

	          ADC_StartFrame();
	      }

	      /* System safety and communication monitoring */
	      ACS712_CheckCalibrationFault();
	      Protection_ResetButton();
	      ESP32_CheckTimeout();
	      } // Closing bracket of while(1)

  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
// TIM3 periodic interrupt
void HAL_TIM_PeriodElapsedCallback(
    TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        timerInterruptCount++;

        if (samplingFlag || adcBusy || adcFrameReady)
        {
            // Previous sampling operation not finished
            missedSampleCount++;
        }
        else
        {
            // Request a new ADC frame
            samplingFlag = 1;
        }
    }
}


// ADC conversion complete interrupt
void HAL_ADC_ConvCpltCallback(
    ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        // Read completed conversion
        uint16_t result = (uint16_t)HAL_ADC_GetValue(hadc);

        adcConversionCount++;

        if (!adcBusy || adcIndex >= ADC_CHANNEL_COUNT)
        {
            adcErrorCount++;
            adcFault = 1;
            return;
        }

        // Store result in correct rank position
        adcRaw[adcIndex] = result;
        adcIndex++;

        if (adcIndex < ADC_CHANNEL_COUNT)
        {
            // Request next discontinuous conversion
            adcNextConversion = 1;
        }
        else
        {
            // All six ADC ranks completed
            adcFrameCount++;

            adcFrameReady = 1;
            adcBusy = 0;
        }
    }
}


// ADC error interrupt
void HAL_ADC_ErrorCallback(
    ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        adcLastError = HAL_ADC_GetError(hadc);

        if (adcLastError & HAL_ADC_ERROR_OVR)
        {
            adcOverrunCount++;
        }

        adcErrorCount++;
        adcFault = 1;
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    /* USART2 - PC / PuTTY */
    if (huart->Instance == USART2)
    {
        telemetryBusy = 0;
        telemetryTxCount++;
    }

    /* USART3 - ESP32 */
    else if (huart->Instance == USART3)
    {
        esp32TxBusy = 0;
        esp32TxCount++;
    }
}

/* USART3 receive interrupt callback */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        char received = (char)esp32RxByte;

        esp32RxCount++;

        if (received == '\n')
        {
            if (!esp32CommandReady &&
                !esp32RxOverflow &&
                esp32RxIndex > 0)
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
                esp32RxOverflow = 1;
            }
            else if (!esp32RxOverflow)
            {
                if (esp32RxIndex <
                    ESP32_RX_BUFFER_SIZE - 1U)
                {
                    esp32RxBuffer[esp32RxIndex++] =
                        received;
                }
                else
                {
                    esp32RxOverflow = 1;
                    esp32RxErrorCount++;
                }
            }
        }

        /* Enable reception of the next byte */
        if (HAL_UART_Receive_IT(&huart3,
                               &esp32RxByte, 1) != HAL_OK)
        {
            esp32RxErrorCount++;
        }
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
