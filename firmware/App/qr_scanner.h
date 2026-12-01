#ifndef APP_QR_SCANNER_H
#define APP_QR_SCANNER_H
#include <stdint.h>
#include "task_code.h"
/* XH 2D 扫码: UART4 PC10(TX)/PC11(RX) AF8, 115200 8N1 无流控
   ISR 只存字节+重武装; 回显在任务上下文 QR_Poll (Dbg_Printf 禁 ISR)
   QR_Poll 成行后调 TaskCode_Parse，硬通过（OK/WARN）则锁存 s_code：
   QrPollTask(20ms) 与 Mission_Task 并发 => 行进中侧扫、到点取码 */
void QR_Init(void);
void QR_OnRxByte(void);
void QR_OnUartError(void);
void QR_Poll(void);
/* 取锁存码：1=有码并拷贝到 out（短临界区防撕裂），0=无码 out 不动 */
uint8_t QR_GetCode(TaskCode_t *out);
/* 最近一行的解析状态（含硬失败行，供诊断） */
TaskCodeStatus_t QR_GetStatus(void);
/* 清锁存（发车前/轮次结束防陈旧码） */
void QR_ClearCode(void);
/* 环满丢弃字节计数（诊断；非零=瞬时突发超环容量） */
uint32_t QR_GetDropCount(void);
/* 累计接收字节数（端口活动探针） */
uint32_t QR_GetByteCount(void);
#ifndef GC1_WITH_RUN_QR
#define GC1_WITH_RUN_QR 0
#endif
#if GC1_WITH_RUN_QR
#include <stdbool.h>
typedef struct { uint64_t controller_epoch; uint32_t run_epoch,run_operation_id; } QrRunKey_t;
typedef enum { QR_RUN_NONE=0,QR_RUN_QUEUED,QR_RUN_ACTIVE,QR_RUN_ENDED,QR_RUN_EXPIRED,
    QR_RUN_CANCELED,QR_RUN_BUSY,QR_RUN_CONFLICT,QR_RUN_INVALID,QR_RUN_OVERFLOW } QrRunResult_t;
typedef struct { QrRunKey_t key; uint32_t accepted_ms,deadline_ms; } QrRunRequest_t;
typedef struct {
    uint32_t rx_generation,line_sequence,received_ms;
    TaskCode_t code;
} QrRunEvent_t;
typedef struct {
    QrRunKey_t key;
    QrRunResult_t result;
    uint32_t rx_generation,deadline_ms,discarded_lines,queue_overflow;
    bool boundary_ready;
} QrRunSnapshot_t;
/* 只复制请求；真正建立RX代次/清旧半行由既有QrPollTask完成。 */
QrRunResult_t QR_BeginRun(const QrRunRequest_t *request);
QrRunResult_t QR_EndRun(const QrRunKey_t *key);
bool QR_GetRunSnapshot(QrRunSnapshot_t *out);
bool QR_TakeRunEvent(uint32_t rx_generation,QrRunEvent_t *out);
#endif
#endif
