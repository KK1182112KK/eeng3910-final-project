/* Host stand-in for the CubeMX main.h + HAL headers, so the prototype's
 * unchanged Core/Src/main.c compiles on a PC for software-in-the-loop tests. */
#ifndef SIL_MAIN_H
#define SIL_MAIN_H
#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
typedef struct { int id; } GPIO_TypeDef;
typedef struct { int id; } ADC_TypeDef;
typedef struct { int id; } TIM_TypeDef;
typedef struct { int id; } USART_TypeDef;
typedef struct { ADC_TypeDef *Instance; } ADC_HandleTypeDef;
typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;
typedef struct { USART_TypeDef *Instance; } UART_HandleTypeDef;

extern GPIO_TypeDef sil_gpioa, sil_gpiob, sil_gpioc;
extern ADC_TypeDef sil_adc1;
extern TIM_TypeDef sil_tim3;
extern USART_TypeDef sil_usart2, sil_usart3;
#define GPIOA (&sil_gpioa)
#define GPIOB (&sil_gpiob)
#define GPIOC (&sil_gpioc)
#define ADC1 (&sil_adc1)
#define TIM3 (&sil_tim3)
#define USART2 (&sil_usart2)
#define USART3 (&sil_usart3)

#define GPIO_PIN_0  0x0001u
#define GPIO_PIN_1  0x0002u
#define GPIO_PIN_2  0x0004u
#define GPIO_PIN_3  0x0008u
#define GPIO_PIN_4  0x0010u
#define GPIO_PIN_5  0x0020u
#define GPIO_PIN_6  0x0040u
#define GPIO_PIN_7  0x0080u
#define GPIO_PIN_10 0x0400u
#define GPIO_PIN_11 0x0800u
#define GPIO_PIN_13 0x2000u
#define GPIO_PIN_14 0x4000u

/* Pin names exactly as in the CubeMX main.h of the prototype */
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define LD2_Pin GPIO_PIN_5
#define LD2_GPIO_Port GPIOA
#define DC1_CTRL_Pin GPIO_PIN_3
#define DC1_CTRL_GPIO_Port GPIOB
#define DC2_CTRL_Pin GPIO_PIN_4
#define DC2_CTRL_GPIO_Port GPIOB
#define ALARM_LED_Pin GPIO_PIN_5
#define ALARM_LED_GPIO_Port GPIOB
#define BUZZER_CTRL_Pin GPIO_PIN_6
#define BUZZER_CTRL_GPIO_Port GPIOB
#define FAULT_RESET_Pin GPIO_PIN_7
#define FAULT_RESET_GPIO_Port GPIOB

#define HAL_ADC_ERROR_OVR 0x02u
#define ADC_SINGLE_ENDED 0u
#define TIM_FLAG_UPDATE 1u
#define __HAL_TIM_CLEAR_FLAG(h, f) ((void)(h), (void)(f))

/* Clock configuration types: only stored, never used */
typedef struct { uint32_t PLLState, PLLSource, PLLM, PLLN, PLLP, PLLQ, PLLR; } RCC_PLLInitTypeDef;
typedef struct { uint32_t OscillatorType, HSIState, HSICalibrationValue; RCC_PLLInitTypeDef PLL; } RCC_OscInitTypeDef;
typedef struct { uint32_t ClockType, SYSCLKSource, AHBCLKDivider, APB1CLKDivider, APB2CLKDivider; } RCC_ClkInitTypeDef;
#define PWR_REGULATOR_VOLTAGE_SCALE1 0
#define RCC_OSCILLATORTYPE_HSI 0
#define RCC_HSI_ON 0
#define RCC_HSICALIBRATION_DEFAULT 0
#define RCC_PLL_ON 0
#define RCC_PLLSOURCE_HSI 0
#define RCC_PLLP_DIV7 0
#define RCC_PLLQ_DIV2 0
#define RCC_PLLR_DIV2 0
#define RCC_CLOCKTYPE_HCLK 0
#define RCC_CLOCKTYPE_SYSCLK 0
#define RCC_CLOCKTYPE_PCLK1 0
#define RCC_CLOCKTYPE_PCLK2 0
#define RCC_SYSCLKSOURCE_PLLCLK 0
#define RCC_SYSCLK_DIV1 0
#define RCC_HCLK_DIV1 0
#define FLASH_LATENCY_4 0

HAL_StatusTypeDef HAL_Init(void);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h, uint32_t mode);
HAL_StatusTypeDef HAL_ADC_Start_IT(ADC_HandleTypeDef *h);
HAL_StatusTypeDef HAL_ADC_Stop_IT(ADC_HandleTypeDef *h);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h);
uint32_t HAL_ADC_GetError(ADC_HandleTypeDef *h);
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h);
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *h);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *h, const uint8_t *d, uint16_t n);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *d, uint16_t n);
HAL_StatusTypeDef HAL_PWREx_ControlVoltageScaling(uint32_t v);
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *o);
HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *c, uint32_t lat);
void __disable_irq(void);
void __enable_irq(void);
void Error_Handler(void);

void MX_GPIO_Init(void);
void MX_ADC1_Init(void);
void MX_TIM3_Init(void);
void MX_USART2_UART_Init(void);
void MX_USART3_UART_Init(void);
extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart2, huart3;
#endif
