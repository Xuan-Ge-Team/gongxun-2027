#ifndef SERVICES_DBG_PRINT_H
#define SERVICES_DBG_PRINT_H

/* USART6(PC6=TX) 调试打印：115200 8N1，运行期固定队列 + IT 唯一发送者（非 ISR 调用）
   用途：台架验证数值观测（回读转速/位置等）。比赛 Competition 构建不得调用 */

/* 单行缓冲上限：该缓冲位于 Dbg_Printf 栈帧（即调用者任务栈）上，
   增大它会等量增加每个打印任务的栈开销；超长输出应拆行处理。
   GC1_DBG_TIMESTAMP=1（摸底测量构建）预留 "[4294967295] " 共 13 字节前缀，
   比赛构建保持 96 字节；该选项只改日志，不改控制逻辑。 */
#ifndef GC1_DBG_TIMESTAMP
#define GC1_DBG_TIMESTAMP 0
#endif
#if GC1_DBG_TIMESTAMP
#define DBG_TIME_PREFIX_LEN 13
#define DBG_LINE_MAX (96 + DBG_TIME_PREFIX_LEN)
#else
#define DBG_LINE_MAX 96
#endif

/* 一行**正文**的可用字节数 = 实发上限(DBG_LINE_MAX-1，留 1 给 NUL) − 结尾 CRLF。
   自己拼字符串上串口时按这个算，别按 DBG_LINE_MAX：超了会截断，且截断连 CRLF 一起吃掉、
   与下一行粘连（dbg_print.c 会在尾部打 `>>` 标记，但尾部字段已经丢了）。
   ⚠ 长度按 **UTF-8 字节**算 —— 中文每字 3 字节，93 字节只装得下约 30 个汉字。 */
#define DBG_LINE_BODY_MAX (DBG_LINE_MAX - 1 - 2)

/* 打印互斥初始化：调度器启动前（MX_FREERTOS_Init 内）调用一次。
   仅启动前状态（osKernelInactive / osKernelReady）允许无锁发送；
   osKernelRunning 必须持锁才发送，锁不存在或 50 tick 内获取失败则丢弃该行并计数；
   osKernelLocked（CMSIS=3，调度器挂起）及其他异常状态一律拒发并计数，不取锁、不发送。
   64B/version2 诊断结构保留供 SWD 读取；另有轻量队列统计供显式 ? 命令查询，不周期刷屏。 */
void Dbg_Init(void);

void Dbg_Printf(const char *fmt, ...);

#include <stdint.h>
typedef struct {
    uint32_t enqueued, completed, dropped, errors;
    uint32_t queued, active;
} DbgTransportStats_t;

/* 调度器运行后由已有控制台周期调用；ISR 仅调用发送完成入口，不格式化、不取 RTOS 锁。 */
void Dbg_Service(void);
void Dbg_OnTxComplete(void);
void Dbg_GetTransportStats(DbgTransportStats_t *out);

#endif
