/**
 * @file display_stat.h
 * @brief 显示统计计数（HAL-free，可主机单测）
 *
 * 语义：
 *   - 正确抓取 0..6 ：一次「按任务码顺序抓取 → 稳定放到载台」事务完成确认 +1
 *   - 正确放置 0..12：粗加工区垂直放置 + 暂存区平面放置/码垛 全部计入
 * 递增调用点 = MCU 编排中的事务确认时刻（mission/arm 调用
 * OnGraspOk/OnPlaceOk；失败/重试不重复计数）。
 * 上电清零、不持久化（规则只需现场显示）。
 */
#ifndef APP_DISPLAY_STAT_H
#define APP_DISPLAY_STAT_H

#include <stdint.h>

#define DISPLAY_STAT_GRASP_MAX   6u    /* 两批 × 3 */
#define DISPLAY_STAT_PLACE_MAX  12u    /* 粗加工 3+3 + 暂存/码垛 3+3 */

/** @brief 清零计数与变更标志（上电/复位时调用一次） */
void DisplayStat_Init(void);

/** @brief 抓取事务完成确认：计数 +1（封顶 GRASP_MAX，置变更标志） */
void DisplayStat_OnGraspOk(void);

/** @brief 放置事务完成确认：计数 +1（封顶 PLACE_MAX，置变更标志） */
void DisplayStat_OnPlaceOk(void);

/** @brief 放置失败跳过记录：不记 OnPlaceOk，记录失败件数与最近未放件号 */
void DisplayStat_OnPlaceFail(uint8_t item_num);

uint8_t DisplayStat_GetGrasp(void);
uint8_t DisplayStat_GetPlace(void);
uint8_t DisplayStat_GetPlaceFail(void);
uint8_t DisplayStat_GetPlaceFailLast(void);

/**
 * @brief 取"有变更"标志：返回 1 并清零（供显示推送"变更即发"节流）
 * @return 1=自上次取后发生过变更；0=无
 */
uint8_t DisplayStat_TakeChanged(void);

#endif /* APP_DISPLAY_STAT_H */
