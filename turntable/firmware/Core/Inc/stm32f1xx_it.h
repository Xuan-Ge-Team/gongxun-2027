/**
  ******************************************************************************
  * @file    stm32f1xx_it.h
  * @brief   中断服务程序声明
  ******************************************************************************
  */
#ifndef __STM32F1xx_IT_H
#define __STM32F1xx_IT_H

void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void SVC_Handler(void);
void DebugMon_Handler(void);
void PendSV_Handler(void);
void SysTick_Handler(void);
void DMA1_Channel2_IRQHandler(void);
void DMA1_Channel3_IRQHandler(void);
void TIM3_IRQHandler(void);
void USART3_IRQHandler(void);

#endif /* __STM32F1xx_IT_H */
