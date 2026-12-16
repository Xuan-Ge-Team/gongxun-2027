/* 主机侧 input.c 验证：编译真实 Core/Src/input.c，喂入旋钮/方向采样序列。
   原版消抖语义（反汇编 0x08002C52..0x08002CD8）：
     - 每 10 ms 扫描一次，候选值 = 当前有效输入（PB4..9 低有效按优先级取 1..6；PA11 低=1 高=0）；
     - 候选值与"上一次候选 prev"相同则计数 +1，否则计数清 0；
     - 计数 >= 3 时把候选写入稳定输出并把计数清 0；
     - 本次扫描末尾把 prev 更新为候选。
   因此上电后输出初值 0；从一次变化到确认需连续 4 次相同采样（第 1 次清计数，后 3 次累加）。 */
#define __USE_MINGW_ANSI_STDIO 1
#include <stdio.h>
#include <stdlib.h>
#include "main.h"
#include "motor.h"
#include "input.h"

TIM_HandleTypeDef htim3;
static unsigned int pb_high = 0x3FF; /* PB0..9 默认高=未选档 */
static int pa11 = 1;
static int failures = 0;

void Error_Handler(void) { exit(2); }
void HAL_Delay(uint32_t ms) { (void)ms; }
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, int s) { (void)p; (void)pin; (void)s; }
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h) { (void)h; return 0; }

int HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    if (port == GPIOB)
        return (pb_high & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    if (port == GPIOA && pin == GPIO_PIN_11)
        return pa11 ? GPIO_PIN_SET : GPIO_PIN_RESET;
    fprintf(stderr, "unexpected read port=%p pin=%u\n", (void *)port, pin);
    exit(2);
}

static void set_gear_lines(unsigned int low_mask)
{
    pb_high = (~low_mask) & 0x3FF;
}

static void check(const char *tag, int got, int want)
{
    if (got != want) { printf("FAIL %s got=%d want=%d\n", tag, got, want); failures++; }
    else printf("ok   %s = %d\n", tag, got);
}

int main(void)
{
    /* 1. 上电全高、PA11 高：连续 6 次不产生任何档位/方向 */
    for (int k = 0; k < 6; k++) input_scan();
    check("init gear", g_input_gear, 0);
    check("init dir", g_input_dir, 0);

    /* 2. PB4 低 → 档 1：前 3 次不确认，第 4 次确认 */
    set_gear_lines(1U << 4);
    input_scan(); input_scan(); input_scan();
    check("gear1 before 4th scan", g_input_gear, 0);
    input_scan();
    check("gear1 at 4th scan", g_input_gear, 1);
    check("gear1 dir unchanged", g_input_dir, 0);

    /* 3. 保持 PB4：确认后计数清零，后续每 3 次扫描重复确认，输出恒为 1 */
    for (int k = 0; k < 9; k++) { input_scan(); if (g_input_gear != 1) { printf("FAIL stable hold k=%d\n", k); failures++; break; } }

    /* 4. 抖动：PB5 只持续 2 次即退回 PB4 → 输出保持 1 */
    set_gear_lines(1U << 5);
    input_scan(); input_scan();
    set_gear_lines(1U << 4);
    input_scan(); input_scan(); input_scan();
    check("jitter keeps gear1", g_input_gear, 1);
    input_scan();
    check("PB4 reconfirm gear1", g_input_gear, 1);

    /* 5. 换到 PB5 → 档 2：需 4 次连续 PB5 */
    set_gear_lines(1U << 5);
    input_scan(); input_scan(); input_scan();
    check("gear2 before 4th scan", g_input_gear, 1);
    input_scan();
    check("gear2 at 4th scan", g_input_gear, 2);

    /* 6. 优先级：PB4 与 PB9 同低 → PB4 优先，档 1（4 次确认） */
    set_gear_lines((1U << 4) | (1U << 9));
    input_scan(); input_scan(); input_scan(); input_scan();
    check("PB4 priority over PB9", g_input_gear, 1);

    /* 7. 逐档 PB5..PB9 → 档 2..6，各需 4 次 */
    for (int g = 2; g <= 6; g++)
    {
        set_gear_lines(1U << (g + 3)); /* PB5=档2 ... PB9=档6 */
        input_scan(); input_scan(); input_scan();
        if (g_input_gear != g - 1 && g > 2) { printf("FAIL gear%d early=%u\n", g, g_input_gear); failures++; }
        input_scan();
        check("gear select", g_input_gear, g);
    }

    /* 8. 方向 PA11 低 → 1：3 次不确认，第 4 次确认 */
    pa11 = 0;
    input_scan(); input_scan(); input_scan();
    check("dir low before 4th", g_input_dir, 0);
    input_scan();
    check("dir low at 4th", g_input_dir, 1);

    /* 9. 方向回到高：2 次不确认，第 4 次确认回 0 */
    pa11 = 1;
    input_scan(); input_scan(); input_scan();
    check("dir high before 4th", g_input_dir, 1);
    input_scan();
    check("dir high at 4th", g_input_dir, 0);

    /* 10. 全部为高（无档位）时候选保持上次值：8 次后输出仍为 6（原版行为） */
    set_gear_lines(0);
    for (int k = 0; k < 8; k++) input_scan();
    check("all-high holds last gear", g_input_gear, 6);

    /* 11. 从全高切回 PB4 → 档 1（4 次确认） */
    set_gear_lines(1U << 4);
    input_scan(); input_scan(); input_scan();
    check("back gear1 before 4th", g_input_gear, 6);
    input_scan();
    check("back gear1 at 4th", g_input_gear, 1);

    printf(failures ? "INPUT FAIL %d\n" : "INPUT PASS\n", failures);
    return failures ? 1 : 0;
}
