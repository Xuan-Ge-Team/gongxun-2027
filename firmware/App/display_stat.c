/**
 * @file display_stat.c
 * @brief 显示统计计数实现（HAL-free）
 */
#include "display_stat.h"

static uint8_t s_grasp;              /* 0..DISPLAY_STAT_GRASP_MAX */
static uint8_t s_place;              /* 0..DISPLAY_STAT_PLACE_MAX */
static uint8_t s_place_fail;         /* 0..DISPLAY_STAT_PLACE_MAX */
static uint8_t s_place_fail_last;    /* 最近一次未放件号 1..12（0=无） */
static volatile uint8_t s_changed;   /* 编排上下文写 / JetsonLinkTask 读（单字节原子） */

void DisplayStat_Init(void)
{
    s_grasp           = 0u;
    s_place           = 0u;
    s_place_fail      = 0u;
    s_place_fail_last = 0u;
    s_changed         = 0u;
}

void DisplayStat_OnGraspOk(void)
{
    if (s_grasp < DISPLAY_STAT_GRASP_MAX) {
        s_grasp++;
        s_changed = 1u;
    }
}

void DisplayStat_OnPlaceOk(void)
{
    if (s_place < DISPLAY_STAT_PLACE_MAX) {
        s_place++;
        s_changed = 1u;
    }
}

void DisplayStat_OnPlaceFail(uint8_t item_num)
{
    if (s_place_fail < DISPLAY_STAT_PLACE_MAX) {
        s_place_fail++;
    }
    if (item_num != 0u) {
        s_place_fail_last = item_num;
    }
    s_changed = 1u;
}

uint8_t DisplayStat_GetGrasp(void)
{
    return s_grasp;
}

uint8_t DisplayStat_GetPlace(void)
{
    return s_place;
}

uint8_t DisplayStat_GetPlaceFail(void)
{
    return s_place_fail;
}

uint8_t DisplayStat_GetPlaceFailLast(void)
{
    return s_place_fail_last;
}

uint8_t DisplayStat_TakeChanged(void)
{
    if (s_changed != 0u) {
        s_changed = 0u;
        return 1u;
    }
    return 0u;
}
