#include "time_ms.h"
#include "cmsis_os2.h"   /* osKernelGetTickCount */

uint32_t BSP_Time_GetMs(void)
{
    return (uint32_t)osKernelGetTickCount();
}

uint32_t BSP_Time_ElapsedMs(uint32_t start)
{
    return BSP_Time_GetMs() - start;
}