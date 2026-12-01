#ifndef BSP_TIME_MS_H
#define BSP_TIME_MS_H

#include <stdint.h>

/* 单调毫秒时钟：基于 FreeRTOS tick（1 ms），仅任务上下文调用，禁止中断内使用 */
uint32_t BSP_Time_GetMs(void);

/* 回绕安全时间差：返回 (now - start)，uint32 溢出取模正确，无需比较大小 */
uint32_t BSP_Time_ElapsedMs(uint32_t start);

#endif /* BSP_TIME_MS_H */