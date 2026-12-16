/**
  ******************************************************************************
  * @file    input.h
  * @brief   档位旋钮（PB4..PB9）与方向开关（PA11）扫描、消抖
  ******************************************************************************
  */
#ifndef __INPUT_H
#define __INPUT_H

#include <stdint.h>

extern uint8_t g_input_gear;   /* 消抖后的档位 0..6 */
extern uint8_t g_input_dir;    /* 消抖后的方向 0/1  */

/* 主循环每 10 ms 调用一次 */
void input_scan(void);

#endif /* __INPUT_H */
