/**
 * @file    reset_diag.h
 * @brief   复位原因自报 + 控制台命令快照 + FreeRTOS 栈溢出钩子（诊断用）
 *
 * 开机打印 RCC_CSR 复位原因解码，栈溢出时通过 USART6 轮询直接输出故障任务名与最后命令。
 * 边界：不改链接脚本、不使用 .noinit 段（跨系统复位原因存于 RTC BKP18R/BKP19R）；
 *       比赛构建下钩子与打印全部关闭（见 COMPETITION_BUILD 门控）。
 */

#ifndef SERVICES_RESET_DIAG_H
#define SERVICES_RESET_DIAG_H

#include <stdint.h>

/* 打印 RCC_CSR 解码后清 RMVF。必须在 Dbg_Init() 之后、任何可能复位的初始化之前调用一次。 */
void ResetDiag_OnBoot(void);

/* 记录"最近一条已派发的控制台命令"（任务上下文写，钩子与活性行读）。 */
void ResetDiag_MarkCmd(const char *cmd);

/* 只读快照，供 [HB] 活性行 / [OVF] 钩子打印。始终 NUL 结尾，未收到命令时为 "-"。 */
const char *ResetDiag_LastCmd(void);

/* 本轮开机的 RCC_CSR 原值快照（OnBoot 打印前保存，清 RMVF 后仍可读）。
 * OnBoot 之前为 0xFFFFFFFF（未知）。供 [HB] 活性行持续自报，
 * 避免自复位后串口接入较晚而漏收开机 [RST] 行。 */
uint32_t ResetDiag_BootCsr(void);

#endif /* SERVICES_RESET_DIAG_H */
