/**
  ******************************************************************************
  * @file    main.h
  * @brief   物料转盘控制板（STM32F103C6）——主头文件
  *          本工程由原机固件反汇编还原，行为与出厂固件等效。
  ******************************************************************************
  */
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

void Error_Handler(void);

/* 中断服务程序（stm32f1xx_it.c） */
void SysTick_Handler(void);
void TIM3_IRQHandler(void);
void DMA1_Channel2_IRQHandler(void);
void DMA1_Channel3_IRQHandler(void);
void USART3_IRQHandler(void);

extern TIM_HandleTypeDef htim3;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern DMA_HandleTypeDef hdma_usart3_tx;

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
