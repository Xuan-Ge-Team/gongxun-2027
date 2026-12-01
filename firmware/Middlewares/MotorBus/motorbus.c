#include "motorbus.h"
#include "usart.h"
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"   /* osDelay */
#include "time_ms.h"

#define MOTOR_BUS_MAX_FRAME 16   /* X42 最长命令帧 13 字节（位置模式） */
#define MOTOR_BUS_TX_TIMEOUT_MS 20u  /* WaitIdle 上限：16B@115200≈1.4ms，20ms 足够；超时=TxCplt 丢失/DMA 异常 */
#define MOTOR_BUS_FRAME_IDLE_MS 5   /* 帧间超时：超过 5ms 无新字节 = 一帧结束（帧内间隔 ~86us @115200） */

static uint8_t s_tx_buf[MOTOR_BUS_MAX_FRAME];  /* 全局驻留：DMA 异步发送期间数据必须有效 */
static volatile uint8_t s_busy;                /* 1 = DMA 正在发送 */
#if defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM
static volatile uint32_t s_tx_fault_count;
#endif

/* ---- 接收侧：单字节中断 + 帧间超时判定（软件 IDLE）---- */
static uint8_t s_rx_buf[MOTOR_BUS_MAX_RX];
static volatile uint16_t s_rx_idx;   /* 已收字节数（任务读、ISR 写，单生产者单消费者） */
static volatile uint8_t s_rx_byte;   /* 中断接收单字节中转 */
static volatile uint16_t s_rx_irq_flags; /* HAL读DR之前的SR；IDLE随后会被读序列清掉 */
static volatile uint8_t s_rx_tx_fragment; /* 当前接收片段起始于本机TC=0的发送窗口 */
static uint8_t s_last_rx[MOTOR_BUS_MAX_RX];   /* 最近一帧原始数据（诊断） */
static uint16_t s_last_rx_len;
static volatile uint32_t s_rx_bytes;  /* 上电以来收到的总字节数（RX 链路诊断探针） */
static volatile uint32_t s_rx_err;    /* UART 硬件错误次数（ORE/FE/NE，诊断） */

#if GC1_MOTORBUS_RX_PROBE
/* SWD只读取证：SR须在HAL读取DR之前快照，否则IDLE/FE等标志已随读DR清除。
   不启用新中断、不清SR/DR、不丢接收字节；序号最后发布，最多保存最后64字节。
   tx_busy为软件发送态，SR的TC位保留真实硬件时序，不能单凭busy推断回显。 */
typedef struct {
    uint32_t tick_ms;
    uint16_t uart_flags;
    uint8_t byte;
    uint8_t tx_busy;
} MotorBusRxProbeEvent_t;
static volatile MotorBusRxProbeEvent_t s_rx_probe_events[64];
static volatile uint32_t s_rx_probe_total;
#endif

void MotorBus_OnUartIrq(uint32_t flags)
{
    s_rx_irq_flags = (uint16_t)flags;
}

void MotorBus_Init(void)
{
    s_busy = 0;
#if defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM
    s_tx_fault_count=0;
#endif
    s_rx_idx = 0;
    s_last_rx_len = 0;
    s_rx_bytes = 0;
    s_rx_err = 0;
    s_rx_irq_flags = 0u;
    s_rx_tx_fragment = 0u;
#if GC1_MOTORBUS_RX_PROBE
    s_rx_probe_total = 0u;
#endif
    /* 启动单字节中断接收（每字节一次回调，ISR 只存字节） */
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&s_rx_byte, 1);
}

MotorBusStatus_t MotorBus_Send(const uint8_t *frame, uint16_t len)
{
    if (frame == 0 || len == 0 || len > MOTOR_BUS_MAX_FRAME) { return MOTOR_BUS_INVALID; }
    if (s_busy) {
        /* 上一帧尚未完成时先等待空闲：回调正常则立即清忙放行；
         * 若因 ORE/DMA 异常丢失 TxCplt 回调，WaitIdle 在 20ms 超时后中止残留 DMA
         * 并清忙自愈，避免 s_busy 卡死导致总线永久占线。 */
        (void)MotorBus_WaitIdle();
    }

    for (uint16_t i = 0; i < len; i++) { s_tx_buf[i] = frame[i]; }  /* 拷贝，调用方局部数组即可释放 */
    s_busy = 1;
    if (HAL_UART_Transmit_DMA(&huart1, s_tx_buf, len) != HAL_OK) {
#if defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM
        s_tx_fault_count++;
#endif
        s_busy = 0;   /* DMA 没启动，不会有 TxCplt 回调；必须回滚，否则 WaitIdle 死等 */
        return MOTOR_BUS_ERROR;
    }
    return MOTOR_BUS_OK;
}

/* 阻塞等待上一帧发送完成，带超时自愈：若因 DMA 传输错误/中断异常丢失 TxCplt，
   超时后先中止本次 DMA 发送（防止下一帧覆写 s_tx_buf 时旧 DMA 仍在读取），再清忙并返回超时错误。 */
MotorBusStatus_t MotorBus_WaitIdle(void)
{
    uint32_t start = BSP_Time_GetMs();
    while (s_busy) {
        if (BSP_Time_ElapsedMs(start) >= MOTOR_BUS_TX_TIMEOUT_MS) {
#if defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM
            s_tx_fault_count++;
#endif
            (void)HAL_UART_AbortTransmit(&huart1);
            s_busy = 0;
            return MOTOR_BUS_TIMEOUT;
        }
        osDelay(1);
    }
    return MOTOR_BUS_OK;
}

/* 以下三个 MotorBus_On* 由 App/uart_callbacks.c 的 HAL 回调统一分发
   （工程内多个 UART，各驱动不得重复定义 HAL_UART_*Callback 符号） */

/* DMA 发送完成：清忙，允许发下一帧（参数为 UART_HandleTypeDef*，头文件以 void* 隔离 HAL 依赖） */
void MotorBus_OnTxComplete(void *p_huart)
{
    UART_HandleTypeDef *huart = (UART_HandleTypeDef *)p_huart;
    if (huart->Instance == USART1) { s_busy = 0; }
}

/* 接收完成（每字节）：只存字节，不做解析（ISR 保持轻量） */
void MotorBus_OnRxByte(void)
{
    const uint16_t flags = s_rx_irq_flags;
    s_rx_bytes++;
#if GC1_MOTORBUS_RX_PROBE
    const uint32_t seq = s_rx_probe_total;
    volatile MotorBusRxProbeEvent_t *const event = &s_rx_probe_events[seq & 63u];
    event->tick_ms = HAL_GetTick();
    event->uart_flags = flags;
    event->byte = s_rx_byte;
    event->tx_busy = s_busy;
    s_rx_probe_total = seq + 1u;
#endif
    /* 半双工 RS485 发送窗口内可能混入回显前缀，随后由 IDLE+TC 明确界定正常回包边界。
       仅撤销起始于本机发送窗口的前片段；无 IDLE/TC 证据时仍整段验帧。
       不按 s_busy 丢弃字节：TC 之后、TxCplt 回调之前到达的快速回包须完整保留。 */
    if (s_rx_idx > 0u && s_rx_tx_fragment != 0u &&
        (flags & (UART_FLAG_IDLE | UART_FLAG_TC)) == (UART_FLAG_IDLE | UART_FLAG_TC)) {
        s_rx_idx = 0u;
        s_rx_tx_fragment = 0u;
    }
    if (s_rx_idx == 0u) {
        s_rx_tx_fragment = (s_busy != 0u && (flags & UART_FLAG_TC) == 0u) ? 1u : 0u;
    }
    if (s_rx_idx < MOTOR_BUS_MAX_RX) {
        s_rx_buf[s_rx_idx++] = s_rx_byte;
    }
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&s_rx_byte, 1);   /* 继续收下一字节 */
}

/* UART 硬件错误：HAL 默认中止本次 Receive_IT，必须重新启动接收，
   否则一次 ORE/FE 后 RX 链路会持续失能导致后续回读超时。 */
void MotorBus_OnUartError(void)
{
    s_rx_err++;
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&s_rx_byte, 1);
}
#if defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM
int MotorBus_InspectTransport(MotorBusTransportSnapshot_t *out)
{
    if(out==0) { return 0; }
    const uint32_t prim=__get_PRIMASK(); __disable_irq();
    *out=(MotorBusTransportSnapshot_t){.sampled_ms=BSP_Time_GetMs(),
        .tx_fault_count=s_tx_fault_count,.rx_error_count=s_rx_err,.rx_pending_bytes=s_rx_idx,
        .dma_active=s_busy,.hardware_tx_complete=(__HAL_UART_GET_FLAG(&huart1,UART_FLAG_TC)!=0)};
    __set_PRIMASK(prim); return 1;
}
#endif

/* 保存最近一帧（诊断用） */
static void MotorBus_KeepLastRx(const uint8_t *f, uint16_t len)
{
    s_last_rx_len = (len < MOTOR_BUS_MAX_RX) ? len : MOTOR_BUS_MAX_RX;
    for (uint16_t i = 0; i < s_last_rx_len; i++) { s_last_rx[i] = f[i]; }
}

/* 任务侧原子取出当前帧长并清零接收索引：与 RX ISR 的“读 idx-写字节-写 idx”竞争，
   取长与清零必须在同一临界区，否则 ISR 写入的新字节会被误丢弃 */
static uint16_t MotorBus_RxTake(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint16_t len = s_rx_idx;
    s_rx_idx = 0;
    s_rx_tx_fragment = 0u;
    __set_PRIMASK(primask);
    return len;
}
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
void MotorBus_FlushRx(void)
{
    (void)MotorBus_RxTake();
    s_last_rx_len = 0u;
}
#endif

/* 观察新字节、判断完整、保存快照、撤下缓冲必须在同一短临界区。
   否则ISR可在“完整”与take之间换成新帧首字节，或在take之后覆写解析中的数据。
   按累计字节而非idx判断变化，避免“片段换了但长度恰好相同”漏记新数据。
   最多复制32B；调用方串行持有总线，本函数不等待、不打印、不在临界区解析协议。 */
static uint16_t MotorBus_TryTakeFrame(uint32_t *last_rx_ms, uint32_t *last_rx_bytes)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = BSP_Time_GetMs();
    const uint32_t received = s_rx_bytes;
    if (received != *last_rx_bytes) {
        *last_rx_bytes = received;
        *last_rx_ms = now;
    }
    uint16_t len = 0u;
    if (s_rx_idx > 0u && (now - *last_rx_ms) >= MOTOR_BUS_FRAME_IDLE_MS) {
        len = s_rx_idx;
        MotorBus_KeepLastRx(s_rx_buf, len);
        s_rx_idx = 0u;
        s_rx_tx_fragment = 0u;
    }
    __set_PRIMASK(primask);
    return len;
}

/* 等待 Emm 短帧 ACK：期望 “Addr Cmd 02 6B”（仅 4 字节）；错误帧 Cmd|0x80 */
MotorBusStatus_t MotorBus_WaitAck(uint8_t addr, uint8_t cmd, uint32_t timeout_ms)
{
    uint32_t start = BSP_Time_GetMs();
    uint32_t last_rx_ms = start;
    uint32_t last_rx_bytes = 0u;

    /* 注意：不能在这里清陈旧数据——本函数在 Send 之后调用，二代电机应答延迟
       <1ms，此时 ACK 可能已在接收缓冲里，清掉会误删真 ACK（调用方须在发送前
       自行 MotorBus 清陈旧，见 ReadShort/ReadRegs 的做法） */

    while (1) {
        const uint16_t len = MotorBus_TryTakeFrame(&last_rx_ms, &last_rx_bytes);
        if (len > 0u) {
            const uint8_t *f = s_last_rx;

            /* 错误帧判定仅对 Modbus 功能码（<0x80）有意义：
               Emm 短帧功能码（F3/F6/FD/FE 等）>=0x80，|0x80 会自吞，必须排除 */
            if (cmd < 0x80 && len >= 2 && f[1] == (cmd | 0x80)) { return MOTOR_BUS_NACK; }
            /* 严格匹配 4 字节 ACK：Addr Cmd 02 6B。
               回环回显的是命令帧本身（长度/参数不同），会落入 MISMATCH */
            if (len == 4 && f[0] == addr && f[1] == cmd && f[2] == 0x02 && f[3] == 0x6B) {
                return MOTOR_BUS_OK;
            }
            return MOTOR_BUS_MISMATCH;   /* 收到帧但地址/功能码/帧尾不符 */
        }
        if (BSP_Time_ElapsedMs(start) >= timeout_ms) { return MOTOR_BUS_TIMEOUT; }
        osDelay(1);
    }
}

/* Modbus 读寄存器：响应 "Addr func 字节数 数据... CRC16(2B)"
   func：0x03 读保持寄存器 / 0x04 读输入寄存器（Modbus 固件模式用） */
MotorBusStatus_t MotorBus_ReadRegs(uint8_t addr, uint8_t func, uint16_t reg, uint16_t cnt,
                                   uint8_t *out, uint16_t out_max, uint16_t *out_len,
                                   uint32_t timeout_ms)
{
    uint8_t req[8];
    uint16_t crc;

    if (addr == 0 || out == 0 || out_max < (2 * cnt) ||
        (func != 0x03 && func != 0x04)) { return MOTOR_BUS_INVALID; }

    req[0] = addr;
    req[1] = func;
    req[2] = (uint8_t)(reg >> 8);  req[3] = (uint8_t)(reg & 0xFF);
    req[4] = (uint8_t)(cnt >> 8);  req[5] = (uint8_t)(cnt & 0xFF);
    crc = MotorBus_ModbusCrc16(req, 6);
    req[6] = (uint8_t)(crc & 0xFF);        /* CRC 低字节先发 */
    req[7] = (uint8_t)(crc >> 8);

    /* 必须在发送前清陈旧数据：电机应答延迟 <1ms，若发送后再清，
       会误删已到达的应答帧头字节。 */
    MotorBus_RxTake();

    MotorBusStatus_t snd = MotorBus_Send(req, 8);
    if (snd != MOTOR_BUS_OK) { return snd; }
    MotorBusStatus_t idle = MotorBus_WaitIdle();
    if (idle != MOTOR_BUS_OK) { return idle; }

    uint32_t start = BSP_Time_GetMs();
    uint32_t last_rx_ms = start;
    uint32_t last_rx_bytes = 0u;

    while (1) {
        const uint16_t len = MotorBus_TryTakeFrame(&last_rx_ms, &last_rx_bytes);
        if (len > 0u) {
            const uint8_t *f = s_last_rx;

            /* 校验：Addr func 字节数 数据 CRC16 */
            if (len >= 5 && f[0] == addr && f[1] == func) {
                uint16_t byte_cnt = f[2];
                if (len == (uint16_t)(3 + byte_cnt + 2)) {
                    uint16_t rxcrc = (uint16_t)(f[3 + byte_cnt] | ((uint16_t)f[4 + byte_cnt] << 8));
                    if (rxcrc == MotorBus_ModbusCrc16(f, 3 + byte_cnt)) {
                        if (out_len) { *out_len = byte_cnt; }
                        for (uint16_t i = 0; i < byte_cnt && i < out_max; i++) { out[i] = f[3 + i]; }
                        return MOTOR_BUS_OK;
                    }
                    return MOTOR_BUS_BAD_CRC;
                }
            }
            return MOTOR_BUS_MISMATCH;
        }
        if (BSP_Time_ElapsedMs(start) >= timeout_ms) { return MOTOR_BUS_TIMEOUT; }
        osDelay(1);
    }
}

/* Emm 短帧读参数：发 "Addr func 6B"，收 "Addr func 数据... 6B"（6B 为帧尾） */
MotorBusStatus_t MotorBus_ReadShort(uint8_t addr, uint8_t func,
                                    uint8_t *out, uint16_t out_max, uint16_t *out_len,
                                    uint32_t timeout_ms)
{
    uint8_t req[3];

    if (addr == 0 || out == 0 || out_len == 0) { return MOTOR_BUS_INVALID; }

    req[0] = addr;
    req[1] = func;
    req[2] = 0x6B;

    /* 必须在发送前清陈旧数据：电机应答延迟 <1ms，若发送后再清，
       会误删已到达的应答帧头字节（Addr func）。 */
    MotorBus_RxTake();

    MotorBusStatus_t snd = MotorBus_Send(req, 3);
    if (snd != MOTOR_BUS_OK) { return snd; }
    MotorBusStatus_t idle = MotorBus_WaitIdle();
    if (idle != MOTOR_BUS_OK) { return idle; }

    uint32_t start = BSP_Time_GetMs();
    uint32_t last_rx_ms = start;
    uint32_t last_rx_bytes = 0u;
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    uint8_t saw_mismatch = 0u;
#endif

    while (1) {
        const uint16_t len = MotorBus_TryTakeFrame(&last_rx_ms, &last_rx_bytes);
        if (len > 0u) {
            const uint8_t *f = s_last_rx;

            /* 校验：Addr func 数据... 6B */
            if (len >= 4 && f[0] == addr && f[1] == func && f[len - 1] == 0x6B) {
                uint16_t dlen = (uint16_t)(len - 3);
                if (dlen > out_max) { dlen = out_max; }
                for (uint16_t i = 0; i < dlen; i++) { out[i] = f[2 + i]; }
                if (out_len) { *out_len = dlen; }
                return MOTOR_BUS_OK;
            }
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
            /* 总线偶发残片或错帧时不立即判失败，继续等待有效帧直到超时 */
            saw_mismatch = 1u;
            if (BSP_Time_ElapsedMs(start) >= timeout_ms) { return MOTOR_BUS_MISMATCH; }
            continue;
#else
            return MOTOR_BUS_MISMATCH;
#endif
        }
        if (BSP_Time_ElapsedMs(start) >= timeout_ms) {
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
            return (saw_mismatch != 0u) ? MOTOR_BUS_MISMATCH : MOTOR_BUS_TIMEOUT;
#else
            return MOTOR_BUS_TIMEOUT;
#endif
        }
        osDelay(1);
    }
}

/* Modbus CRC16：多项式 0xA001，初始 0xFFFF，低字节先发 */
uint16_t MotorBus_ModbusCrc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x0001) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

uint16_t MotorBus_GetLastRx(uint8_t *out, uint16_t max)
{
    uint16_t n = (s_last_rx_len < max) ? s_last_rx_len : max;
    for (uint16_t i = 0; i < n; i++) { out[i] = s_last_rx[i]; }
    return n;
}

/* RX 链路诊断探针：总接收字节数 / 硬件错误次数（配合 Dbg_Printf 打印） */
uint32_t MotorBus_GetRxByteCount(void) { return s_rx_bytes; }
uint32_t MotorBus_GetRxErrCount(void)  { return s_rx_err; }
