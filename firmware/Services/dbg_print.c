#include "dbg_print.h"
#include "usart.h"
#include "cmsis_os2.h"
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

/* DBG_LINE_MAX / DBG_LINE_BODY_MAX 在 dbg_print.h —— 行预算是**公开契约**，
   调用方要能按它算自己的缓冲（qr_scanner.c 的 QR_DUMP_VIS 就靠 _Static_assert 钉住）。
   不要为了装下长行而加大它：那是调用者任务栈上的缓冲（栈账见 dbg_print.h）。 */

/* 截断标记：`>>` + CRLF，占 4 字符（正文可用 DBG_LINE_BODY_MAX-2） */
#define DBG_TRUNC_MARK_LEN 4

/* ---- 备用调试通道（**默认关闭**）：把同一行镜像到 USART3（板上 CH340G 的 USB 口）----
   ⚠ 正常情况下 USART3 只跑 Jetson V1.5 二进制，ASCII 永不进链路（红线）⇒ 默认不编入；
   只有显式 `-DGC1_DBG_MIRROR_ON` 且非比赛构建时才启用（用于"USART6 也读不到"的极端情况）。 */
#if defined(GC1_DBG_MIRROR_ON) && !defined(COMPETITION_BUILD)
  #define GC1_DBG_MIRROR_USART3 1
#else
  #define GC1_DBG_MIRROR_USART3 0
#endif

/* ---- 发送端诊断（文件级 static，仅 SWD 读回，不运行期打印）----
   目的：区分"锁没拿到/没发送"、"内核处于不可发送状态"、"HAL 返回 BUSY/TIMEOUT/ERROR"
   与"HAL 视角完成但远端仍缺尾"。
   边界：
     · 只记录计数与**第一条** HAL 失败证据；≤256B；不通过 UART 周期打印。
     · `hal_ok` 表示启动期轮询成功或运行期 IT 发送完成回调，**不是远端收到/ACK**。
     · `first_fail_remaining_raw` = 调用后 huart->TxXferCount 的原始值；HAL_BUSY 可能根本没
       开始本次事务，该值不能反推"本次已发字节数"，也不用于任何通过判据。
     · 统计与队列使用极短 IRQ 临界区；格式化/轮询发送/等待都在区外，IT 启动无等待。
     · 只有**真正的启动前状态**（osKernelInactive / osKernelReady）才允许无锁发送；
       osKernelLocked（CMSIS=3，taskSCHEDULER_SUSPENDED 的映射）、osKernelSuspended、
       osKernelError 及任何未知值一律丢弃并计数：**不取锁、不发送**。 */
#define DBG_TX_DIAG_MAGIC   0x44424731u   /* "DBG1" */
#define DBG_TX_DIAG_VERSION 2u

typedef struct {
    uint32_t magic, version;
    uint32_t calls;              /* Dbg_Printf 调用总数（所有路径） */
    uint32_t lock_missing;       /* 运行期 s_lock==NULL：丢弃、未发送 */
    uint32_t lock_fail;          /* 运行期 50tick 取锁失败：丢弃、未发送 */
    uint32_t state_reject;       /* 内核非启动前且非 Running（Locked/Suspended/Error/未知）：丢弃、未发送 */
    uint32_t hal_ok;             /* HAL 返回 HAL_OK（HAL 视角完成，不是远端 ACK） */
    uint32_t hal_busy;
    uint32_t hal_timeout;
    uint32_t hal_error;
    uint32_t other_error;        /* 未识别的 HAL_StatusTypeDef */
    uint32_t first_fail_valid;   /* 1 = 以下五项已锁存 */
    uint32_t first_fail_req_len; /* 本次请求字节数 */
    uint32_t first_fail_remaining_raw; /* 调用后 TxXferCount 原值（HAL_BUSY 时无本次语义） */
    uint32_t first_fail_status;  /* HAL_StatusTypeDef 原值 */
    uint32_t first_fail_elapsed_ms; /* 本次 HAL 调用墙钟耗时（HAL_GetTick 差） */
} DbgTxDiag_t;

static volatile DbgTxDiag_t s_dbg_tx_diag = {
    .magic = DBG_TX_DIAG_MAGIC,
    .version = DBG_TX_DIAG_VERSION,
};

_Static_assert(sizeof(DbgTxDiag_t) == 64u, "DBG TX diag ABI: struct must be 64 bytes");
_Static_assert(offsetof(DbgTxDiag_t, calls) == 8u, "DBG TX diag offset calls");
_Static_assert(offsetof(DbgTxDiag_t, lock_missing) == 12u, "DBG TX diag offset lock_missing");
_Static_assert(offsetof(DbgTxDiag_t, lock_fail) == 16u, "DBG TX diag offset lock_fail");
_Static_assert(offsetof(DbgTxDiag_t, state_reject) == 20u, "DBG TX diag offset state_reject");
_Static_assert(offsetof(DbgTxDiag_t, hal_ok) == 24u, "DBG TX diag offset hal_ok");
_Static_assert(offsetof(DbgTxDiag_t, first_fail_valid) == 44u, "DBG TX diag offset first_fail_valid");
_Static_assert(offsetof(DbgTxDiag_t, first_fail_elapsed_ms) == 60u, "DBG TX diag offset elapsed");

/* 打印互斥：多任务并发时避免 HAL_UART_Transmit 返回 HAL_BUSY 导致整行丢失。
   锁粒度=整行；等待上限 50ms（单行 ≤~10ms）。
   运行期必须持锁才发送；缺锁/取锁失败丢弃并计数。
   仅 osKernelInactive/osKernelReady 的启动前单上下文允许无锁发送；
   Locked/Suspended/Error/未知状态拒发并计数（见 state_reject）。 */
static osMutexId_t s_lock;

/* RAM 段表上限 44：含表头及并发遥测使用 64 槽；满时整条拒收，不覆盖在途缓冲。 */
#define DBG_TX_QUEUE_CAP 64u
#define DBG_TX_STALL_MS 100u /* 97B@115200 约 8.5ms；仅监测本地 IT 停滞，不是无线 ACK 超时。 */
typedef struct { uint8_t bytes[DBG_LINE_MAX + 1u]; uint16_t len; } DbgLine_t;
static DbgLine_t s_lines[DBG_TX_QUEUE_CAP];
static volatile uint8_t s_head, s_tail, s_count, s_active;
static volatile uint32_t s_tx_started;
static volatile DbgTransportStats_t s_transport;

/* 任务与 USART6 ISR 共用极短临界区；不关闭中断进行格式化/轮询发送/等待。 */
static uint32_t Dbg_IrqLock(void)
{
    const uint32_t previous = __get_PRIMASK();
    __disable_irq();
    return previous;
}
static void Dbg_IrqUnlock(uint32_t previous) { __set_PRIMASK(previous); }

/* 统计可由任务和 USART6 完成中断更新，不能在这里调用 RTOS 调度锁。 */
static uint32_t Dbg_TxDiagLock(void)
{
    return Dbg_IrqLock();
}

static void Dbg_TxDiagUnlock(uint32_t locked)
{
    Dbg_IrqUnlock(locked);
}

static void Dbg_TxDiagLockEvent(uint8_t missing)
{
    const uint32_t locked = Dbg_TxDiagLock();
    s_dbg_tx_diag.calls++;
    ++s_transport.dropped;
    if (missing != 0u) {
        s_dbg_tx_diag.lock_missing++;
    } else {
        s_dbg_tx_diag.lock_fail++;
    }
    Dbg_TxDiagUnlock(locked);
}

/* 内核处于 Locked/Suspended/Error/未知状态：本行丢弃，不取打印锁、不碰 HAL。
   osKernelLocked=3 表示调度器挂起，不属于启动前状态，不得走无锁发送。 */
static void Dbg_TxDiagStateRejectEvent(void)
{
    const uint32_t locked = Dbg_TxDiagLock();
    s_dbg_tx_diag.calls++;
    s_dbg_tx_diag.state_reject++;
    ++s_transport.dropped;
    Dbg_TxDiagUnlock(locked);
}

/* 一次 HAL 发送后的记录。HAL_OK 不是远端 ACK；失败不在这里重发/打印。 */
static void Dbg_TxDiagHalEvent(HAL_StatusTypeDef st, uint16_t req_len,
                               uint32_t remaining_raw, uint32_t elapsed_ms, uint8_t count_call)
{
    const uint32_t locked = Dbg_TxDiagLock();
    s_dbg_tx_diag.calls += count_call;
    switch (st) {
    case HAL_OK:      s_dbg_tx_diag.hal_ok++;      break;
    case HAL_BUSY:    s_dbg_tx_diag.hal_busy++;    break;
    case HAL_TIMEOUT: s_dbg_tx_diag.hal_timeout++; break;
    case HAL_ERROR:   s_dbg_tx_diag.hal_error++;   break;
    default:          s_dbg_tx_diag.other_error++; break;
    }
    if (st != HAL_OK && s_dbg_tx_diag.first_fail_valid == 0u) {
        s_dbg_tx_diag.first_fail_valid = 1u;
        s_dbg_tx_diag.first_fail_req_len = (uint32_t)req_len;
        s_dbg_tx_diag.first_fail_remaining_raw = remaining_raw;
        s_dbg_tx_diag.first_fail_status = (uint32_t)st;
        s_dbg_tx_diag.first_fail_elapsed_ms = elapsed_ms;
    }
    Dbg_TxDiagUnlock(locked);
}

void Dbg_Init(void)
{
    if (s_lock == NULL) { s_lock = osMutexNew(NULL); }   /* 单上下文调用期（调度器启动前） */
}

/* 调用者持 IRQ 临界区；仅启动一条 IT，不轮询 UART、不在 ISR 做格式化。 */
static void Dbg_Pump(void)
{
    if (s_active != 0u || s_count == 0u) { return; }
    DbgLine_t *line = &s_lines[s_head];
    s_active = 1u;
    s_tx_started = HAL_GetTick();
    const HAL_StatusTypeDef status = HAL_UART_Transmit_IT(&huart6, line->bytes, line->len);
    if (status != HAL_OK) {
        Dbg_TxDiagHalEvent(status, line->len, huart6.TxXferCount,
                          HAL_GetTick() - s_tx_started, 0u);
        s_active = 0u;
        s_head = (uint8_t)((s_head + 1u) % DBG_TX_QUEUE_CAP);
        --s_count;
        ++s_transport.errors; ++s_transport.dropped;
    }
}

void Dbg_OnTxComplete(void)
{
    const uint32_t previous = Dbg_IrqLock();
    if (s_active != 0u) {
        Dbg_TxDiagHalEvent(HAL_OK, s_lines[s_head].len, 0u, HAL_GetTick() - s_tx_started, 0u);
        s_active = 0u;
        s_head = (uint8_t)((s_head + 1u) % DBG_TX_QUEUE_CAP);
        --s_count;
        ++s_transport.completed;
        Dbg_Pump();
    }
    Dbg_IrqUnlock(previous);
}

void Dbg_Service(void)
{
    const uint32_t previous = Dbg_IrqLock();
    if (s_active != 0u && (uint32_t)(HAL_GetTick() - s_tx_started) > DBG_TX_STALL_MS) {
        const uint32_t remaining_raw = huart6.TxXferCount;
        /* 仅取消 TX，不打断正在接收的命令；废弃残行，后继前置 CRLF 建立新边界。
         * 绝不重发整行：无法知道无线端已收到多少字节。 */
        if (HAL_UART_AbortTransmit(&huart6) == HAL_OK) {
            Dbg_TxDiagHalEvent(HAL_TIMEOUT, s_lines[s_head].len, remaining_raw,
                              HAL_GetTick() - s_tx_started, 0u);
            s_active = 0u;
            s_head = (uint8_t)((s_head + 1u) % DBG_TX_QUEUE_CAP);
            --s_count;
            ++s_transport.errors; ++s_transport.dropped;
        }
    }
    Dbg_Pump();
    Dbg_IrqUnlock(previous);
}

void Dbg_GetTransportStats(DbgTransportStats_t *out)
{
    if (out == NULL) { return; }
    const uint32_t previous = Dbg_IrqLock();
    *out = s_transport;
    out->queued = s_count; out->active = s_active;
    Dbg_IrqUnlock(previous);
}

void Dbg_Printf(const char *fmt, ...)
{
    if (fmt == NULL) { return; }
    if (__get_IPSR() != 0u) { Dbg_TxDiagStateRejectEvent(); return; }
    /* 本缓冲位于调用者任务栈上，栈预算由调用任务承担：
       本函数自身栈帧约 120 B（96 B 缓冲 + 保存寄存器）；
       纯整数格式行（%u/%d/%s）整条调用链峰值约 600 B；
       含浮点格式（如 %.1f）的行峰值约 1116 B（newlib-nano 浮点格式化额外约 516 B）。
       任何打印浮点行的任务栈空间需 >= 1.5 KB。
       格式化在取锁之前完成，各任务使用独立栈缓冲互不覆盖；若改为 static 须把格式化移入锁内。 */
    char buf[DBG_LINE_MAX];
    int n = 0;
#if GC1_DBG_TIMESTAMP
    /* 记录的是日志产生时刻（入队前），不受后面串口排队延迟影响。 */
    n = snprintf(buf, sizeof(buf), "[%lu] ", (unsigned long)HAL_GetTick());
    if (n <= 0 || n >= (int)sizeof(buf)) { return; }
#endif
    va_list ap;
    va_start(ap, fmt);
    const int body = vsnprintf(buf + n, sizeof(buf) - (size_t)n, fmt, ap);
    va_end(ap);
    if (body <= 0) { return; }
    n += body;
    if (n < (int)sizeof(buf)) {
        while (n > 0 && (buf[n - 1] == '\r' || buf[n - 1] == '\n')) { --n; }
    }
    if (n > DBG_LINE_BODY_MAX) {
        /* 截断时 vsnprintf 会连同结尾 CRLF 一并丢弃，导致本行与下一行粘连。
           这里强制把尾部改写成 `>>\r\n`，确保换行且在日志中可识别发生过截断。
           发送按显式长度 n 进行（HAL_UART_Transmit 不依赖 NUL 终止符；
           MinGW 与 newlib 在截断时对 NUL 的处理不同，本逻辑均不依赖）。 */
        n = (int)sizeof(buf) - 1;
        buf[n - DBG_TRUNC_MARK_LEN + 0] = '>';
        buf[n - DBG_TRUNC_MARK_LEN + 1] = '>';
        buf[n - DBG_TRUNC_MARK_LEN + 2] = '\r';
        buf[n - DBG_TRUNC_MARK_LEN + 3] = '\n';
    } else {
        /* 每次调用都是完整文本记录；即使调用者漏写换行也不能与后继拼接。 */
        buf[n++] = '\r'; buf[n++] = '\n';
    }

    const osKernelState_t kstate = osKernelGetState();
    uint8_t locked = 0u;
    if (kstate == osKernelRunning) {
        /* 正常运行态：必须持打印锁才能发送（缺锁/取锁失败丢弃并计数）。 */
        if (s_lock == NULL) {
            Dbg_TxDiagLockEvent(1u);   /* 运行期缺锁：丢弃，不无锁发送 */
            return;
        }
        if (osMutexAcquire(s_lock, 50u) != osOK) {
            Dbg_TxDiagLockEvent(0u);   /* 50tick 取锁失败：丢弃，不无锁发送 */
            return;
        }
        locked = 1u;
    } else if (kstate != osKernelInactive && kstate != osKernelReady) {
        /* Locked(3)=taskSCHEDULER_SUSPENDED 映射；Suspended/Error/未知值同理。
           这里**不能**取可能阻塞的互斥量，也不能绕锁发送：丢弃并计数。 */
        Dbg_TxDiagStateRejectEvent();
        return;
    }
    /* else: osKernelInactive / osKernelReady = 真正的启动前单上下文，保留无锁打印。 */

    if (locked != 0u) {
        const uint32_t previous = Dbg_IrqLock();
        ++s_dbg_tx_diag.calls;
        if (s_count >= DBG_TX_QUEUE_CAP) {
            ++s_transport.dropped;
        } else {
            DbgLine_t *line = &s_lines[s_tail];
            /* 每条记录有独立起始边界，前一条被链路截断时不会吞掉下一条行首。 */
            line->bytes[0] = '\r'; line->bytes[1] = '\n';
            memcpy(line->bytes + 2, buf, (size_t)n);
            line->len = (uint16_t)(n + 2);
            s_tail = (uint8_t)((s_tail + 1u) % DBG_TX_QUEUE_CAP);
            ++s_count; ++s_transport.enqueued;
            Dbg_Pump();
        }
        Dbg_IrqUnlock(previous);
    } else {
        /* 真正启动前保持单上下文轮询；复用静态行槽，不增加调用者栈。 */
        DbgLine_t *line = &s_lines[0];
        line->bytes[0] = '\r'; line->bytes[1] = '\n';
        memcpy(line->bytes + 2, buf, (size_t)n);
        line->len = (uint16_t)(n + 2);
        const uint32_t t0 = HAL_GetTick();
        const HAL_StatusTypeDef st =
            HAL_UART_Transmit(&huart6, line->bytes, line->len, 20);
        const uint32_t elapsed = HAL_GetTick() - t0;
        const uint32_t remaining_raw = (uint32_t)huart6.TxXferCount;
        Dbg_TxDiagHalEvent(st, line->len, remaining_raw, elapsed, 1u);
    }
#if GC1_DBG_MIRROR_USART3
    /* 镜像到 USART3（CH340G/USB）：调试期把线插 PC 就能看到全部打印。
       这是另一个通道；默认关闭，不在本任务诊断统计内。 */
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)buf, (uint16_t)n, 20);
#endif
    if (locked != 0u) { (void)osMutexRelease(s_lock); }
}

#if defined(GC1_DBG_TX_DIAG_HOST_TEST) && (GC1_DBG_TX_DIAG_HOST_TEST == 1)
/* 主机测试专用只读快照/复位入口（固件构建不得定义 GC1_DBG_TX_DIAG_HOST_TEST）。
   不是控制台、不是生产 API；仅供真实 dbg_print.c 的主机桩验证。 */
uint32_t Dbg_TxDiagCopyHost(void *dst, uint32_t cap)
{
    const volatile uint8_t *src = (const volatile uint8_t *)&s_dbg_tx_diag;
    uint8_t *out = (uint8_t *)dst;
    if (dst == NULL || cap < (uint32_t)sizeof(s_dbg_tx_diag)) { return 0u; }
    for (uint32_t i = 0u; i < (uint32_t)sizeof(s_dbg_tx_diag); i++) {
        out[i] = src[i];
    }
    return (uint32_t)sizeof(s_dbg_tx_diag);
}

void Dbg_TxDiagResetHost(void)
{
    s_head = s_tail = s_count = s_active = 0u;
    s_transport = (DbgTransportStats_t){0};
    s_dbg_tx_diag.calls = 0u;
    s_dbg_tx_diag.lock_missing = 0u;
    s_dbg_tx_diag.lock_fail = 0u;
    s_dbg_tx_diag.state_reject = 0u;
    s_dbg_tx_diag.hal_ok = 0u;
    s_dbg_tx_diag.hal_busy = 0u;
    s_dbg_tx_diag.hal_timeout = 0u;
    s_dbg_tx_diag.hal_error = 0u;
    s_dbg_tx_diag.other_error = 0u;
    s_dbg_tx_diag.first_fail_valid = 0u;
    s_dbg_tx_diag.first_fail_req_len = 0u;
    s_dbg_tx_diag.first_fail_remaining_raw = 0u;
    s_dbg_tx_diag.first_fail_status = 0u;
    s_dbg_tx_diag.first_fail_elapsed_ms = 0u;
}
#endif
