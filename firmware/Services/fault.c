#include "fault.h"
#include "stm32f4xx.h"   /* RCC 寄存器 */

static FaultRecord_t s_fault;

void Fault_RecordResetReason(void)
{
    /* RCC->CSR 复位标志：读后必须软件清除，否则下次复位原因会被污染 */
    s_fault.reset_reason = RCC->CSR & 0x0000001F;   /* 低 5 位：LPWR/POR/PIN/OBR/WDGRST */
    RCC->CSR |= RCC_CSR_RMVF;                       /* 清复位标志 */
    s_fault.active = 0;
}

void Fault_OnHardFault(uint32_t pc, uint32_t lr, uint32_t psr, uint32_t r0)
{
    /* 中断上下文：只用裸变量，不调 RTOS/HAL 高开销服务 */
    s_fault.fault_pc = pc;
    s_fault.fault_lr = lr;
    s_fault.fault_psr = psr;
    s_fault.fault_r0 = r0;
    s_fault.active = 1;
}

void Fault_GetRecord(FaultRecord_t *out)
{
    if (out != 0) { *out = s_fault; }
}