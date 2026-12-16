/**
  ******************************************************************************
  * @file    stm32f1xx_it.c
  * @brief   中断服务程序：SysTick 时基、TIM3 电机节拍、DMA1 Ch2/3 与 USART3
  ******************************************************************************
  */
#include "main.h"
#include "stm32f1xx_it.h"

void NMI_Handler(void)
{
    while (1)
    {
    }
}

void HardFault_Handler(void)
{
    while (1)
    {
    }
}

void MemManage_Handler(void)
{
    while (1)
    {
    }
}

void BusFault_Handler(void)
{
    while (1)
    {
    }
}

void UsageFault_Handler(void)
{
    while (1)
    {
    }
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

/* 1 ms 时基，供 HAL_Delay / HAL_GetTick 使用（优先级 15，最低） */
void SysTick_Handler(void)
{
    HAL_IncTick();
}

/* DMA1 通道 2：USART3 TX 句柄（原版遗留句柄，仅使能中断，未启动传输） */
void DMA1_Channel2_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart3_tx);
}

/* DMA1 通道 3：USART3 RX 句柄（同上） */
void DMA1_Channel3_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart3_rx);
}

/* TIM3 更新中断：40 kHz，驱动电机相位累加 */
void TIM3_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim3);
}

/* USART3 中断（原版遗留，未启动任何收发） */
void USART3_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart3);
}
