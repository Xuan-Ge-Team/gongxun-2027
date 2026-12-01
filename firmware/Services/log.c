#include "log.h"
#include "time_ms.h"
#include "cmsis_os2.h"   /* osMutexNew/osMutexAcquire/osMutexRelease */

static LogEntry_t s_buffer[LOG_CAPACITY];
static uint16_t s_count = 0;      /* 已写条数，封顶 LOG_CAPACITY */
static uint16_t s_head = 0;       /* 写指针（环形） */
static osMutexId_t s_mutex;       /* 写保护互斥锁 */

void Log_Init(void)
{
    osMutexAttr_t attr = { .name = "LogMutex" };
    s_mutex = osMutexNew(&attr);
    s_count = 0;
    s_head = 0;
}

void Log_Write(LogModule_t module, LogLevel_t level, LogEvent_t event, uint32_t param)
{
    if (s_mutex == NULL) { return; }   /* 未初始化，静默丢弃（初始化失败也不崩） */

    if (osMutexAcquire(s_mutex, 0U) == osOK)   /* 0 = 不等锁，拿不到就丢，绝不阻塞 */
    {
        s_buffer[s_head].time_ms = BSP_Time_GetMs();
        s_buffer[s_head].module  = (uint16_t)module;
        s_buffer[s_head].level   = (uint8_t)level;
        s_buffer[s_head].event   = (uint8_t)event;
        s_buffer[s_head].param   = param;
        s_head = (s_head + 1) % LOG_CAPACITY;
        if (s_count < LOG_CAPACITY) { s_count++; }
        osMutexRelease(s_mutex);
    }
}

uint16_t Log_GetCount(void)
{
    return s_count;
}

uint16_t Log_Read(uint16_t index, LogEntry_t *out)
{
    if (out == 0 || index >= s_count) { return 0; }
    /* 环形读取：最旧的记录在 s_count>=CAPACITY 时位于 s_head 处 */
    uint16_t start = (s_count >= LOG_CAPACITY) ? s_head : 0;
    *out = s_buffer[(start + index) % LOG_CAPACITY];
    return 1;
}