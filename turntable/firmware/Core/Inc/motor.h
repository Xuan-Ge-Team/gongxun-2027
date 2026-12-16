/**
  ******************************************************************************
  * @file    motor.h
  * @brief   步进电机控制（TIM3 更新中断 40 kHz 驱动，STEP/DIR 接口）
  ******************************************************************************
  */
#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

/* 上电初始化：输出安全电平、复位全部电机状态、启动 TIM3 更新中断 */
void motor_gpio_input_init(void);

/* 主循环每 10 ms 写入请求档位(0=停,1..6)与方向(0/1)；下一个装段时刻生效 */
void motor_set_gear(uint8_t gear);
void motor_set_direction(uint8_t dir);

/* TIM3 更新中断回调（由 HAL_TIM_PeriodElapsedCallback 转发） */
void motor_tick_isr_callback(void);

#endif /* __MOTOR_H */
