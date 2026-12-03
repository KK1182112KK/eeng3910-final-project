/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Multi-Channel Smart Energy Monitor - start-up and main loop
  ******************************************************************************
  * Program flow
  *   1. CubeMX init (clock, GPIO, ADC1, TIM3, USART2, USART3).
  *   2. Everything OFF, ESP32 link started, ADC self-calibration, ACS712
  *      zero-current calibration started, TIM3 started (50 Hz).
  *   3. Main loop, every pass:
  *        - ADC fault        -> everything OFF, stop here until reset
  *        - frame ready      -> ProcessFrame(): calibration, DC and AC
  *                              measurements, over-current protection
  *        - ESP32 commands, replies and telemetry, PC debug report
  *        - start the next ADC rank / frame
  *        - calibration watchdog, reset button, ESP32 link timeout
  *
  * Where things live
  *   app_config.h          all thresholds, gains and timings
  *   adc_sampler.c         TIM3 + ADC1 frame acquisition (interrupt driven)
  *   sensor_calibration.c  ACS712 zero-current calibration
  *   dc_meter.c            DC1/DC2 voltage, current, power, energy
  *   ac_model.c            AC1/AC2 software models
  *   protection.c          over-current trips, alarm, reset button
  *   loads.c               ON/OFF control of the four channels
  *   board_io.c            alarm LED, buzzer, status LED, reset button
  *   esp32_link.c          USART3 protocol with the ESP32-S3 bridge
  *   debug_console.c       USART2 text report for PuTTY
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
#include "app_config.h"
#include "board_io.h"
#include "loads.h"
#include "adc_sampler.h"
#include "sensor_calibration.h"
#include "dc_meter.h"
#include "ac_model.h"
#include "protection.h"
#include "esp32_link.h"
#include "debug_console.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void ProcessFrame(void);
static void FatalStartupError(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* One complete ADC frame (every 20 ms): turn it into measurements and
 * run the protection checks. The order matters: calibration first, then
 * measurements, then protection on the new values. */
static void ProcessFrame(void)
{
    ADC_ConvertFrame();
    ACS712_ProcessCalibration();
    DC_UpdateMeasurements();
    AC_UpdateMeasurements();
    Protection_CheckDc();
    Protection_CheckAc();
    ADC_ReleaseFrame();
}

static void FatalStartupError(void)
{
    Loads_AllOff();
    Alarm_SetState(1);
    Error_Handler();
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

  ESP32_Init();

  /* Safe start: every load OFF, alarm OFF, status LED OFF until running. */
  Loads_AllOff();
  Alarm_SetState(0);
  StatusLed_Set(0);

  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
      FatalStartupError();
  }

  ACS712_StartCalibration();

  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);

  if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
  {
      FatalStartupError();
  }

  StatusLed_Set(1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

      if (adcFault)
      {
          /* Acquisition failed: everything OFF and stay here until reset. */
          ADC_HandleFault();
          while (1)
          {
              HAL_Delay(100);
          }
      }

      if (ADC_CheckTimeout())
      {
          continue;     /* adcFault is now set; handled on the next pass */
      }

      if (adcFrameReady)
      {
          ProcessFrame();
      }

      ESP32_ProcessCommand();
      ESP32_SendResponse();

      Telemetry_Send();
      ESP32_SendTelemetry();

      ADC_StartNextRankIfRequested();
      ADC_StartFrameIfRequested();

      ACS712_CheckCalibrationFault();
      Protection_ResetButton();
      ESP32_CheckTimeout();
  }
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

/* HAL interrupt callbacks: each one only forwards to its module. */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        ADC_OnTimerTick();
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        ADC_OnConversionComplete(hadc);
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        ADC_OnError(hadc);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)          /* PC / PuTTY */
    {
        Telemetry_OnTxComplete();
    }
    else if (huart->Instance == USART3)     /* ESP32 */
    {
        ESP32_OnTxComplete();
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        ESP32_OnByteReceived();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        ESP32_OnUartError();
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
