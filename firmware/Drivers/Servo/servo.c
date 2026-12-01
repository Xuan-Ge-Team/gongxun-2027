/**
 * @file servo.c
 * @brief 塔吊 S20F 夹爪舵机 TIM4_CH2 PWM 驱动实现（复用 CubeMX htim4）
 *
 * 底层由 CubeMX 生成区负责：tim.c 的 MX_TIM4_Init()（PSC=83 -> 1MHz、
 * ARR=19999 -> 50Hz）+ HAL_TIM_MspPostInit() 配置 PD13/CH2 AF2；
 * 本文件负责 CH2 准备、显式 PWM 启动与脉宽限幅，上电不自动输出开爪脉宽。
 */
#include "servo.h"
#include "tim.h"               /* CubeMX 生成：extern htim4 */

static bool s_enabled;

void Servo_Init(void)
{
    /* 冷启动由静态初始化准备；运行中重复调用不改变既有持料 PWM。 */
}

bool Servo_EnableUs(uint16_t us)
{
    if (us < 500u || us > 2500u) { return false; }
    /* 首次有效脉冲就是显式请求值，不能先发旧 CCR/默认开爪值。 */
    __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_2, (uint32_t)us);
    if (!s_enabled) {
        if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2) != HAL_OK) { return false; }
        s_enabled = true;
    }
    return true;
}

bool Servo_IsEnabled(void)
{
    return s_enabled;
}

void Servo_SetUs(uint16_t us)
{
    if (!s_enabled) { return; }
    if (us < 500u)  { us = 500u; }
    if (us > 2500u) { us = 2500u; }
    __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_2, (uint32_t)us);
}
