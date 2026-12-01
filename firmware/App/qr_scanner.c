#include "qr_scanner.h"
#include <string.h>
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#include "dbg_print.h"
#include "usart.h"
#define QR_RING 256u
static uint8_t s_rx_byte;
static volatile uint8_t s_ring[QR_RING];
static volatile uint16_t s_head, s_tail;
static volatile uint32_t s_ring_drop;   /* 环满丢字节计数 */
static volatile uint32_t s_bytes;       /* 累计接收字节数（端口活动探针） */
#if GC1_WITH_RUN_QR
static volatile uint32_t s_run_rx_tick[QR_RING];
static volatile bool s_run_rx_fault;
static void qr_run_poll(void);
#endif
/* ISR 侧：只入环 + 重武装，禁阻塞打印 */
void QR_OnRxByte(void)
{
    s_bytes++;
    uint16_t next = (uint16_t)((s_head + 1u) % QR_RING);
    if (next != s_tail) {
        s_ring[s_head] = s_rx_byte;
#if GC1_WITH_RUN_QR
        s_run_rx_tick[s_head]=HAL_GetTick();
#endif
        s_head = next;
    }
    else { s_ring_drop++; }
#if GC1_WITH_RUN_QR
    if(next==s_tail) { s_run_rx_fault=true; }
#endif
    (void)HAL_UART_Receive_IT(&huart4, &s_rx_byte, 1);
}
void QR_OnUartError(void)
{
#if GC1_WITH_RUN_QR
    s_run_rx_fault=true;
#endif
    /* HAL 默认中止 Receive_IT，必须重新武装 */
    (void)HAL_UART_Receive_IT(&huart4, &s_rx_byte, 1);
}
/* UART4 由 CubeMX 生成（usart.c 的 MX_UART4_Init/MspInit + stm32f4xx_it.c）；
   huart4 在 main() 已初始化，本模块在 QR_Init 武装 RX 中断。 */
void QR_Init(void)
{
    Dbg_Printf("[QR] uart4 up, 115200 8N1\r\n");
    (void)HAL_UART_Receive_IT(&huart4, &s_rx_byte, 1);
}
/* 任务上下文：原始回显 hex+ASCII，\r\n 或 50ms 空闲成行；成行后过 TaskCode_Parse，
   硬通过（OK/WARN）则锁存 s_code（单写 QrPollTask / 单读 Mission，取码拷贝+短临界区） */
#define QR_LINE_MAX 48u
static uint8_t s_line[QR_LINE_MAX];
static uint16_t s_line_len;
#if !GC1_WITH_RUN_QR
static uint32_t s_last_tick;
#endif
static TaskCode_t s_code;
static volatile uint8_t s_have_code;
static volatile TaskCodeStatus_t s_last_status = TASK_CODE_ERR_FORMAT;
/* 原始帧回显的**可见**字节上限。
   行格式 `[QR] %u B | %s| %s\r\n`：固定部分 16 B（`[QR] `5 + `%u`≤2 + ` B | `5 + `| `2 + CRLF2），
   每个帧字节占 4 B（hex "XX " 3 + asc 1）⇒ 16 + 4n ≤ DBG_LINE_BODY_MAX。
   ⚠ 关键：超过这个 n 的部分**本来就发不出去**（vsnprintf 截在 95，尾部连 CRLF 一起丢、
   还会与下一行粘连，见 dbg_print.c 的 `>>` 标记）。所以缓冲按"能发出去的"开、不按
   QR_LINE_MAX=48 开：省下 (145+49)-(58+20)=116 B 栈，而串口上看到的输出**一个字节都不少**。
   帧的真实总长看行首 `%u B` 字段（那里仍打 s_line_len 全值）。 */
#define QR_DUMP_VIS 19u
#define QR_DUMP_FIXED 16u   /* 上面那行的固定部分字节数 */

/* 编译期校验 QR_DUMP_VIS 不超出单行打印预算（DBG_LINE_BODY_MAX）。
   断言消息必须用 ASCII，避免 gcc 将非 ASCII 转成八进制转义。 */
_Static_assert((int)(QR_DUMP_FIXED + 4u * QR_DUMP_VIS) <= DBG_LINE_BODY_MAX,
               "[QR] hex dump exceeds DBG_LINE_BODY_MAX: lower QR_DUMP_VIS or split the line");

#if !GC1_WITH_RUN_QR
static void qr_dump(void)
{
#ifndef COMPETITION_BUILD
    char hex[QR_DUMP_VIS * 3u + 1u], asc[QR_DUMP_VIS + 1u];
    uint16_t n = (s_line_len < (uint16_t)QR_DUMP_VIS) ? s_line_len : (uint16_t)QR_DUMP_VIS;
    uint16_t i;
    for (i = 0; i < n; i++) {
        hex[i*3u] = "0123456789ABCDEF"[s_line[i] >> 4];
        hex[i*3u+1u] = "0123456789ABCDEF"[s_line[i] & 0x0Fu];
        hex[i*3u+2u] = ' ';
        asc[i] = (s_line[i] >= 0x20u && s_line[i] < 0x7Fu) ? (char)s_line[i] : '.';
    }
    hex[i*3u] = '\0';
    asc[n] = '\0';
    Dbg_Printf("[QR] %u B | %s| %s\r\n", (unsigned)s_line_len, hex, asc);
#endif

    /* 解析锁存：硬失败只更新 s_last_status 不碰 s_code；打印在临界区外（阻塞发送） */
    TaskCode_t parsed;
    TaskCodeStatus_t st = TaskCode_Parse((const char *)s_line, s_line_len, &parsed);
    s_last_status = st;
    if (st == TASK_CODE_OK || st == TASK_CODE_WARN) {
        uint32_t prim = __get_PRIMASK();
        __disable_irq();
        s_code = parsed;
        s_have_code = 1u;
        __set_PRIMASK(prim);
#ifndef COMPETITION_BUILD
        Dbg_Printf("[QR] CODE %s st=%d warn=0x%02X\r\n",
                   parsed.raw, (int)st, parsed.warn_mask);
#endif
    }
    s_line_len = 0;
}
#endif
void QR_Poll(void)
{
#if GC1_WITH_RUN_QR
    qr_run_poll();
#else
    uint8_t b;
    while (s_tail != s_head) {
        b = s_ring[s_tail];
        s_tail = (uint16_t)((s_tail + 1u) % QR_RING);
        s_last_tick = HAL_GetTick();
        if (b == '\n' || b == '\r') { if (s_line_len) qr_dump(); }
        else if (s_line_len < QR_LINE_MAX) s_line[s_line_len++] = b;
        else { qr_dump(); s_line[s_line_len++] = b; }
    }
    if (s_line_len && (HAL_GetTick() - s_last_tick) >= 50u) qr_dump();
#endif
}
uint8_t QR_GetCode(TaskCode_t *out)
{
    uint8_t have;
    if (out == NULL) { return 0u; }
    uint32_t prim = __get_PRIMASK();
    __disable_irq();
    have = s_have_code;
    if (have) { *out = s_code; }
    __set_PRIMASK(prim);
    return have;
}
TaskCodeStatus_t QR_GetStatus(void)
{
    return s_last_status;
}
void QR_ClearCode(void)
{
    uint32_t prim = __get_PRIMASK();
    __disable_irq();
    s_have_code = 0u;
    __set_PRIMASK(prim);
}
/* 环满丢弃字节计数（诊断；非零 = 瞬时突发超 256B 环容量的旁证） */
uint32_t QR_GetDropCount(void) { return s_ring_drop; }
uint32_t QR_GetByteCount(void) { return s_bytes; }   /* 端口活动探针 */
#if GC1_WITH_RUN_QR
#include "qr_run.inc"
#endif
