/* 主机侧等效性验证：编译真实 motor.c / input.c，跑状态机并打印引脚事件。
   用法：verify_equiv <gear> <dir> <ticks> [switch_tick:gear:dir ...]
   输出事件（时间单位：TIM3 更新中断 tick = 25us）：
     DIR <pin_state> <tick>       PA7 变化
     R <tick>                     PA6 上升沿
     F <tick>                     PA6 下降沿
     E <tick>                     END 行附带总数 */
#define __USE_MINGW_ANSI_STDIO 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "main.h"
#include "motor.h"
#include "input.h"

TIM_HandleTypeDef htim3;

static int pa6 = 0, pa7 = 0;
static unsigned long long tick = 0;
static unsigned long long pulses = 0;

void Error_Handler(void) { fprintf(stderr, "Error_Handler called\n"); exit(2); }
void HAL_Delay(uint32_t ms) { (void)ms; }

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, int state)
{
    if (port == GPIOA && pin == GPIO_PIN_6)
    {
        int v = state ? 1 : 0;
        if (v != pa6)
        {
            printf(v ? "R %llu\n" : "F %llu\n", tick);
            if (v) pulses++;
            pa6 = v;
        }
    }
    else if (port == GPIOA && pin == GPIO_PIN_7)
    {
        int v = state ? 1 : 0;
        if (v != pa7)
        {
            printf("DIR %d %llu\n", v, tick);
            pa7 = v;
        }
    }
    else if (port == GPIOB && pin == GPIO_PIN_0)
    {
        /* PB0 驱动使能脉冲：主机侧仅记录不比对 */
    }
    else
    {
        fprintf(stderr, "unexpected write port=%p pin=%u\n", (void *)port, pin);
        exit(2);
    }
}

int HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    (void)port; (void)pin;
    return GPIO_PIN_SET;
}

int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *htim) { (void)htim; return HAL_OK; }

/* 在指定 tick 注入换档/换向请求（模拟主循环在 ISR 之外写请求） */
struct Sw { unsigned long long at; int gear; int dir; };

int main(int argc, char **argv)
{
    if (argc < 4) { fprintf(stderr, "usage: %s gear dir ticks [tick:gear:dir ...]\n", argv[0]); return 1; }
    uint8_t gear = (uint8_t)atoi(argv[1]);
    uint8_t dir = (uint8_t)atoi(argv[2]);
    unsigned long long n = strtoull(argv[3], NULL, 10);
    struct Sw sw[16];
    int nsw = 0;
    for (int i = 4; i < argc && nsw < 16; i++)
    {
        if (sscanf(argv[i], "%llu:%d:%d", &sw[nsw].at, &sw[nsw].gear, &sw[nsw].dir) == 3) nsw++;
    }

    motor_gpio_input_init();
    motor_set_gear(gear);
    motor_set_direction(dir);
    printf("S %d %llu\n", nsw, n);
    for (unsigned long long i = 0; i < nsw; i++) printf("SW %llu %d %d\n", sw[i].at, sw[i].gear, sw[i].dir);

    for (tick = 0; tick < n; tick++)
    {
        for (int i = 0; i < nsw; i++)
        {
            if (sw[i].at == tick)
            {
                motor_set_gear((uint8_t)sw[i].gear);
                motor_set_direction((uint8_t)sw[i].dir);
            }
        }
        motor_tick_isr_callback();
    }
    printf("END %llu %llu %d %d\n", tick, pulses, pa6, pa7);
    return 0;
}
