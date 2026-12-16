/* 主机侧验证桩头：只提供 motor.c / input.c 用到的 HAL 符号，不参与固件构建 */
#ifndef __MAIN_H
#define __MAIN_H

#include <stdint.h>

typedef struct { int dummy; } GPIO_TypeDef;
typedef struct { int dummy; } TIM_TypeDef;
typedef struct { int Instance; } TIM_HandleTypeDef;
typedef struct { int dummy; } ADC_HandleTypeDef;
typedef struct { int dummy; } UART_HandleTypeDef;
typedef struct { int dummy; } DMA_HandleTypeDef;

#define GPIOA ((GPIO_TypeDef *)1)
#define GPIOB ((GPIO_TypeDef *)2)
#define GPIO_PIN_0  (1U << 0)
#define GPIO_PIN_1  (1U << 1)
#define GPIO_PIN_2  (1U << 2)
#define GPIO_PIN_3  (1U << 3)
#define GPIO_PIN_4  (1U << 4)
#define GPIO_PIN_5  (1U << 5)
#define GPIO_PIN_6  (1U << 6)
#define GPIO_PIN_7  (1U << 7)
#define GPIO_PIN_8  (1U << 8)
#define GPIO_PIN_9  (1U << 9)
#define GPIO_PIN_10 (1U << 10)
#define GPIO_PIN_11 (1U << 11)
#define GPIO_PIN_12 (1U << 12)
#define GPIO_PIN_13 (1U << 13)
#define GPIO_PIN_14 (1U << 14)
#define GPIO_PIN_15 (1U << 15)
#define GPIO_PIN_SET   1
#define GPIO_PIN_RESET 0

#define TIM3 ((TIM_TypeDef *)0x40000400)
#define HAL_OK 0

extern TIM_HandleTypeDef htim3;
void Error_Handler(void);
void HAL_Delay(uint32_t ms);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, int state);
int  HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
int  HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *htim);

#endif
