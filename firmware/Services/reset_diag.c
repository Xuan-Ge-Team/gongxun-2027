/**
 * @file    reset_diag.c
 * @brief   复位原因自报 / 命令快照 / 栈溢出钩子实现
 */
#include "reset_diag.h"

#include "dbg_print.h"

#include "FreeRTOS.h"
#include "task.h"
#include "stm32f4xx.h"
#include "usart.h"      /* huart6：钩子里只能用它做轮询发送，见下方 vApplicationStackOverflowHook 注释 */

#include <string.h>

/* RCC->CSR 位定义（stm32f407xx.h：RMVF=24 / BOR=25 / PIN=26 /
   POR=27 / SFT=28 / IWDG=29 / WWDG=30 / LPWR=31）。显式定义位掩码便于直接对照寄存器位。 */
#define CSR_RMVF_BIT      (1uL << 24)
#define CSR_BORRSTF       (1uL << 25)
#define CSR_PINRSTF       (1uL << 26)
#define CSR_PORRSTF       (1uL << 27)
#define CSR_SFTRSTF       (1uL << 28)
#define CSR_IWDGRSTF      (1uL << 29)
#define CSR_WWDGRSTF      (1uL << 30)
#define CSR_LPWRRSTF      (1uL << 31)

#define RSTCMD_MAX  24

/* 复位原因跨系统复位保留：BKP18R=魔法字、BKP19R=上一轮 CSR 快照。
 * 本机无 VBAT 电池，整机断电后备份域清零，prev 输出 0xFFFFFFFF 表示未知；
 * 只要 VDD 未断，MCU 自复位（IWDG/栈溢出/HardFault/软复位）均会保留到下一轮开机自报。
 * 备份寄存器 BKP18R/BKP19R 仅本模块使用；先读旧值再写新值，最后清 RMVF。 */
#define RESET_DIAG_BKP_MAGIC   0x32303237uL   /* "2027" ASCII */
#define RESET_DIAG_BKP_MAGIC_REG  18u
#define RESET_DIAG_BKP_DATA_REG   19u

static volatile char s_last_cmd[RSTCMD_MAX] = "-";

/* 本轮开机原因快照：OnBoot 打印 [RST] 后会清 RMVF，此后 RCC->CSR 标志位已清除。
 * 静态保存一份供 [HB] 活性行持续自报，避免自复位后串口接入较晚导致开机 [RST] 行漏收。
 * 初始化前为 0xFFFFFFFF，表示未知。 */
static uint32_t s_boot_csr = 0xFFFFFFFFuL;

void ResetDiag_MarkCmd(const char *cmd)
{
    if (cmd == 0) { return; }
    strncpy((char *)s_last_cmd, cmd, RSTCMD_MAX - 1u);
    s_last_cmd[RSTCMD_MAX - 1u] = '\0';
}

const char *ResetDiag_LastCmd(void)
{
    return (const char *)s_last_cmd;
}

uint32_t ResetDiag_BootCsr(void)
{
    return s_boot_csr;
}

void ResetDiag_OnBoot(void)
{
    const uint32_t csr = RCC->CSR;
    uint32_t prev = 0xFFFFFFFFuL;   /* 无留证（首次上电/断电后）时的占位 */

    s_boot_csr = csr;   /* 清 RMVF 前留快照：活性行（[HB] rst=）此后只读这一份 */

    /* 备份域访问两步（幂等）：PWR 时钟 → DBP 写保护开。F407 的 RTC 寄存器
       接口挂 APB1 且无独立 RTCAPBEN 使能位（设备头无该位定义），BKP 直接可读写；
       不配置 RTC 本体（LSE/日历零改动），只借 BKP 寄存器。 */
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();

    if (RTC->BKP18R == RESET_DIAG_BKP_MAGIC) { prev = RTC->BKP19R; }
    RTC->BKP18R = RESET_DIAG_BKP_MAGIC;
    RTC->BKP19R = csr;      /* 先存本轮原因再清标志：即使 [RST] 行被串口侧丢弃，
                               下一轮开机仍能自报"上一轮为什么复位"。 */

    /* 注意：BOR 位在普通上电电压爬升经过门限时也会置位，单独 BOR=1 不代表电源跌落；
       POR=0、BOR=0 且 IWDG=1 的组合才表明未掉电而由看门狗触发复位。 */
    Dbg_Printf("[RST] csr=0x%08lX POR=%u PIN=%u SFT=%u IWDG=%u WWDG=%u BOR=%u LPWR=%u\r\n",
               (unsigned long)csr,
               (unsigned)((csr & CSR_PORRSTF)  != 0u),
               (unsigned)((csr & CSR_PINRSTF)  != 0u),
               (unsigned)((csr & CSR_SFTRSTF)  != 0u),
               (unsigned)((csr & CSR_IWDGRSTF) != 0u),
               (unsigned)((csr & CSR_WWDGRSTF) != 0u),
               (unsigned)((csr & CSR_BORRSTF)  != 0u),
               (unsigned)((csr & CSR_LPWRRSTF) != 0u));
    Dbg_Printf("[RST] prev=0x%08lX\r\n", (unsigned long)prev);

    /* 清标志必须仅置位 RMVF（读改写）：整字写（RCC->CSR = CSR_RMVF）会把
       bit0 LSION 一并清零，导致 LSI 停振、IWDG 失去时钟源。SET_BIT 保留其余位不变。 */
    SET_BIT(RCC->CSR, CSR_RMVF_BIT);
}

/**
 * @brief FreeRTOS 栈溢出钩子：覆盖 cmsis_os2.c 的 __WEAK 空实现。
 * @note  本钩子在关中断的上下文切换路径中被调用（由 xTaskResumeAll / vTaskSwitchContext
 *        触发），严禁调用 Dbg_Printf（内部 osMutexAcquire -> xSemaphoreTake 会触发
 *        configASSERT 死循环，导致静默等待 IWDG 复位而无 [OVF] 输出）。
 *        同样不使用 snprintf（newlib 可能取锁或动态分配）。
 *        此处使用阻塞轮询 HAL_UART_Transmit 直接输出，打完整行后自旋等待 IWDG 复位，
 *        下次开机 [RST] 报 IWDG=1 与本条日志互证。
 */
static void raw_out(const char *s, uint16_t n)
{
    if ((s == NULL) || (n == 0u)) { return; }
    /* 致命钩子已停调度/关中断：取消 IT TX，否则 gState=BUSY 会吞掉最后的溢出记录。 */
    (void)HAL_UART_AbortTransmit(&huart6);
    (void)HAL_UART_Transmit(&huart6, (uint8_t *)"\r\n", 2u, 50u);
    (void)HAL_UART_Transmit(&huart6, (uint8_t *)s, n, 50u);
}

static uint16_t copy_bounded(char *dst, uint16_t cap, const char *src)
{
    uint16_t i = 0u;
    if (src == NULL) { return 0u; }
    while ((i < cap) && (src[i] != '\0')) { dst[i] = src[i]; i++; }
    return i;
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, signed char *pcTaskName)
{
    static char line[64];
    uint16_t n = 0u;

    (void)xTask;
    n += copy_bounded(&line[n], (uint16_t)(sizeof(line) - n - 6u), "[OVF] task=");
    n += copy_bounded(&line[n], (uint16_t)(sizeof(line) - n - 6u), (const char *)pcTaskName);
    n += copy_bounded(&line[n], (uint16_t)(sizeof(line) - n - 6u), " last=");
    n += copy_bounded(&line[n], (uint16_t)(sizeof(line) - n - 6u), (const char *)s_last_cmd);
    line[n++] = '\r';
    line[n++] = '\n';
    raw_out(line, n);

    for (;;) { }
}
