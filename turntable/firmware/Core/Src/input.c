/**
  ******************************************************************************
  * @file    input.c
  * @brief   档位旋钮（PB4..PB9，低有效，PB4→档 1 … PB9→档 6）与方向开关
  *          （PA11，低→1，高→0）的扫描与消抖。主循环每 10 ms 调用一次。
  ******************************************************************************
  */
#include "main.h"
#include "input.h"

#define DEBOUNCE_SAMPLES        3U

uint8_t g_input_gear;
uint8_t g_input_dir;
static uint8_t g_input_dir_shadow;   /* 原版残留变量：写入后全固件无引用，保留不动 */
static uint8_t g_gear_candidate;
static uint8_t g_dir_candidate;
static uint8_t g_prev_gear;
static uint8_t g_prev_dir;
static uint8_t g_gear_stable_cnt;
static uint8_t g_dir_stable_cnt;

void input_scan(void)
{
    /* 档位：按 PB4→PB9 顺序取第一个为低的引脚；全部为高（无档位）时
       g_gear_candidate 保持上次值——原版行为，未改动 */
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_RESET)
    {
        g_gear_candidate = 1;
    }
    else if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) == GPIO_PIN_RESET)
    {
        g_gear_candidate = 2;
    }
    else if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) == GPIO_PIN_RESET)
    {
        g_gear_candidate = 3;
    }
    else if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET)
    {
        g_gear_candidate = 4;
    }
    else if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8) == GPIO_PIN_RESET)
    {
        g_gear_candidate = 5;
    }
    else if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_RESET)
    {
        g_gear_candidate = 6;
    }

    /* 方向：PA11 低 → 1，高 → 0 */
    g_dir_candidate = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_11) == GPIO_PIN_RESET) ? 1 : 0;

    /* 消抖：候选值连续 3 次与上次相同则确认，确认后计数清零 */
    if (g_gear_candidate == g_prev_gear)
    {
        g_gear_stable_cnt++;
    }
    else
    {
        g_gear_stable_cnt = 0;
    }

    if (g_dir_candidate == g_prev_dir)
    {
        g_dir_stable_cnt++;
    }
    else
    {
        g_dir_stable_cnt = 0;
    }

    if (g_gear_stable_cnt >= DEBOUNCE_SAMPLES)
    {
        g_input_gear = g_gear_candidate;
        g_gear_stable_cnt = 0;
    }

    if (g_dir_stable_cnt >= DEBOUNCE_SAMPLES)
    {
        g_input_dir = g_dir_candidate;
        g_dir_stable_cnt = 0;
    }

    g_input_dir_shadow = g_input_dir;
    g_prev_gear = g_gear_candidate;
    g_prev_dir = g_dir_candidate;
}
