#ifndef MIDDLEWARE_MOTORBUS_MOTOR_BUS_H
#define MIDDLEWARE_MOTORBUS_MOTOR_BUS_H

#include <stdint.h>

/* 仅台架诊断构建启用；不改变接收受理逻辑，不提供运行时开关。 */
#ifndef GC1_MOTORBUS_RX_PROBE
#define GC1_MOTORBUS_RX_PROBE 0
#endif
/* USART1 IRQ进入时、HAL读DR之前保存SR，保留随后会被清除的IDLE边界。 */
void MotorBus_OnUartIrq(uint32_t flags);

typedef enum
{
    MOTOR_BUS_OK = 0,
    MOTOR_BUS_BUSY,       /* 上一帧未发送完成，拒绝本次发送 */
    MOTOR_BUS_INVALID,    /* 参数非法 */
    MOTOR_BUS_TIMEOUT,    /* 等待应答超时 */
    MOTOR_BUS_MISMATCH,   /* 收到帧但地址/功能码不匹配 */
    MOTOR_BUS_BAD_CRC,    /* Modbus 帧 CRC 校验失败 */
    MOTOR_BUS_NACK,      /* 电机返回错误（功能码 | 0x80） */
    MOTOR_BUS_ERROR       /* HAL 启动 DMA 发送失败（发送通道异常） */
} MotorBusStatus_t;

/* 接收缓冲上限：Emm 短帧最大 13B，Modbus 读返回最大约 10B，留余量 */
#define MOTOR_BUS_MAX_RX 32

void MotorBus_Init(void);
/* 发送一帧：拷贝到内部驻留缓冲后启动 DMA；上一帧未完成时返回 BUSY（不排队不覆盖） */
MotorBusStatus_t MotorBus_Send(const uint8_t *frame, uint16_t len);
/* 阻塞等待上一帧发送完成（任务上下文调用）。带 20ms 超时自愈：TxCplt 丢失时
   中止本次 DMA 并清忙，返回 MOTOR_BUS_TIMEOUT —— 调用方应视为发送通道异常 */
MotorBusStatus_t MotorBus_WaitIdle(void);

/* 等待 Emm 短帧 ACK：期望收到 "Addr Cmd 02 6B"；
   返回 OK / TIMEOUT / MISMATCH / NACK（Cmd|0x80 错误帧） */
MotorBusStatus_t MotorBus_WaitAck(uint8_t addr, uint8_t cmd, uint32_t timeout_ms);
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
/* 发位置/使能帧前清陈旧 RX 缓冲，防止上一帧残余应答污染本次 WaitAck */
void MotorBus_FlushRx(void);
#endif

/* Modbus 读寄存器：发请求后等待响应并校验 CRC。
   func = 功能码（0x03 读保持寄存器 / 0x04 读输入寄存器；
   注意：Emm 固件实测不响应 Modbus 读，此接口依 Modbus 固件模式预留）
   out 至少可容纳 (2 + 2*cnt) 字节，out_len 返回实际数据字节数。
   返回 OK / TIMEOUT / MISMATCH / BAD_CRC */
MotorBusStatus_t MotorBus_ReadRegs(uint8_t addr, uint8_t func, uint16_t reg, uint16_t cnt,
                                   uint8_t *out, uint16_t out_max, uint16_t *out_len,
                                   uint32_t timeout_ms);

/* Emm 短帧读参数：发 "Addr func 6B"，收 "Addr func 数据... 6B"（6B 为帧尾）
   （用户手册 V1.0.5 §5.5：0x35 读实时转速、0x36 读实时位置等）
   out 收到数据区（不含功能码与帧尾），out_len 返回数据字节数。
   返回 OK / TIMEOUT / MISMATCH */
MotorBusStatus_t MotorBus_ReadShort(uint8_t addr, uint8_t func,
                                    uint8_t *out, uint16_t out_max, uint16_t *out_len,
                                    uint32_t timeout_ms);

/* Modbus CRC16（多项式 0xA001，初始 0xFFFF，低字节先发）——纯函数，可主机金向量测试 */
uint16_t MotorBus_ModbusCrc16(const uint8_t *data, uint16_t len);

/* 诊断：取最近一帧原始接收数据（Emm 短帧解析失败排查用），返回字节数 */
uint16_t MotorBus_GetLastRx(uint8_t *out, uint16_t max);

/* RX 链路诊断探针：上电以来总接收字节数 / UART 硬件错误次数 */
uint32_t MotorBus_GetRxByteCount(void);
uint32_t MotorBus_GetRxErrCount(void);
#if defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM
typedef struct {
    uint32_t sampled_ms,tx_fault_count,rx_error_count;
    uint16_t rx_pending_bytes;
    uint8_t dma_active,hardware_tx_complete;
} MotorBusTransportSnapshot_t;
/* 只读当前硬件TC/软件DMA/RX未消费字节；不WaitIdle、不清FIFO、不把ACK当动作完成。 */
int MotorBus_InspectTransport(MotorBusTransportSnapshot_t *out);
#endif

/* UART 中断分发接口（由 App/uart_callbacks.c 的 HAL 回调调用，勿在任务中直接调） */
void MotorBus_OnTxComplete(void *huart);  /* void* = UART_HandleTypeDef*，避免头文件依赖 HAL */
void MotorBus_OnRxByte(void);
void MotorBus_OnUartError(void);

#endif
