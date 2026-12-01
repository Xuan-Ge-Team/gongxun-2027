#ifndef SERVICES_FAULT_H
#define SERVICES_FAULT_H

#include <stdint.h>

/* 故障/复位记录：HardFault 现场快照 + 复位原因 */
typedef struct
{
    uint32_t reset_reason;   /* RCC->CSR 复位标志位（启动时读，仅低几位有效） */
    uint32_t fault_pc;       /* HardFault 故障指令地址 */
    uint32_t fault_lr;       /* 返回地址（谁调用的） */
    uint32_t fault_psr;      /* 程序状态字 */
    uint32_t fault_r0;       /* R0（常是出错的操作数） */
    uint32_t active;         /* 1 = 发生过 HardFault */
} FaultRecord_t;

/* 启动早期调用：读取并保存复位原因（main 里 MX_GPIO_Init 之后调一次） */
void Fault_RecordResetReason(void);

/* HardFault 处理器调用：保存现场（中断上下文，禁止用 RTOS 服务） */
void Fault_OnHardFault(uint32_t pc, uint32_t lr, uint32_t psr, uint32_t r0);

/* 读故障记录（安全上下文用） */
void Fault_GetRecord(FaultRecord_t *out);

#endif /* SERVICES_FAULT_H */