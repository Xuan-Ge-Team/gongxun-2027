/**
 * @file uart_callbacks.c
 * @brief 全局 UART 中断回调分发器
 *
 * HAL 的 HAL_UART_*Callback 是全局唯一符号：多个 UART 各有驱动时，
 * 必须集中在一处分发（按 Instance 路由），否则链接期重复定义。
 * 当前路由：USART1 = MotorBus（电机总线）、USART2 = HWT101（陀螺仪，PA2/PA3）、
 * USART6 = VofaConsole（调参控制台）、UART4 = QR（扫码）、
 * USART3 = JetsonLink（视觉，PB10/PB11）。
 */

#include "main.h"
#include "motorbus.h"
#include "hwt101.h"
#include "vofa_console.h"
#include "qr_scanner.h"
#include "jetson_link_uart.h"
#include "dbg_print.h"

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6) {
        Dbg_OnTxComplete();
    } else {
        MotorBus_OnTxComplete(huart);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        MotorBus_OnRxByte();
    } else if (huart->Instance == USART2) {
        HWT_OnRxByte();
    } else if (huart->Instance == USART6) {
        VofaConsole_OnRxByte();
    } else if (huart->Instance == UART4) {
        QR_OnRxByte();
    } else if (huart->Instance == USART3) {
        JetLink_OnRxByte();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        MotorBus_OnUartError();
    } else if (huart->Instance == USART2) {
        HWT_OnUartError();
    } else if (huart->Instance == USART6) {
        VofaConsole_OnUartError();
    } else if (huart->Instance == UART4) {
        QR_OnUartError();
    } else if (huart->Instance == USART3) {
        JetLink_OnUartError();
    }
}
