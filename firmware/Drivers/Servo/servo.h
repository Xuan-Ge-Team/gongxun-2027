/**
 * @file servo.h
 * @brief 塔吊 S20F 270度 夹爪舵机驱动，TIM4_CH2 单路 PWM
 *
 * WHEELTEC S20F：50Hz PWM，脉宽 500-2500us 对应 0-270度。
 * 通道：CH2=夹爪(PD13)，AF2_TIM4，复用 CubeMX 生成的 htim4。
 */
#ifndef DRIVERS_SERVO_SERVO_H
#define DRIVERS_SERVO_SERVO_H

#include <stdint.h>
#include <stdbool.h>

void Servo_Init(void);              /* 冷启动软件准备（单一入口）；不启动 PWM、不设默认开爪；重复调用不改变持料 PWM */
bool Servo_EnableUs(uint16_t us);   /* 显式动作：先装载有效脉宽，再启动 PWM；失败返回 false */
bool Servo_IsEnabled(void);
void Servo_SetUs(uint16_t us);      /* 已显式使能后更新；未使能时无输出，限幅 500-2500us */

#endif /* DRIVERS_SERVO_SERVO_H */
