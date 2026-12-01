#ifndef SERVICES_LOG_H
#define SERVICES_LOG_H

#include <stdint.h>

/* 日志级别 */
typedef enum
{
    LOG_LVL_INFO = 0,
    LOG_LVL_WARN,
    LOG_LVL_ERROR,
    LOG_LVL_FAULT
} LogLevel_t;

/* 模块 ID：新增模块在此追加，勿改已有值 */
typedef enum
{
    MOD_HEARTBEAT = 1,
    MOD_SAFETY,        /* 2 */
    MOD_DEVICE_HEALTH, /* 3 */
    /* 新增模块可在此追加 */
} LogModule_t;

/* 事件码：通用先定义，模块专属事件可后续扩展 */
typedef enum
{
    EVT_INIT = 1,      /* 模块初始化 */
    EVT_HEARTBEAT,     /* 心跳/周期运行 */
    EVT_ERROR,         /* 出错（param=错误码） */
    EVT_STATE_CHANGE   /* 状态切换（param=新状态） */
} LogEvent_t;

/* 单条日志记录 */
typedef struct
{
    uint32_t time_ms;
    uint16_t module;
    uint8_t  level;
    uint8_t  event;
    uint32_t param;
} LogEntry_t;

#define LOG_CAPACITY 64   /* 环形容量：64 条 * 16B = 1KB RAM */

void Log_Init(void);                            /* 在 MX_FREERTOS_Init 的 Init 区调用 */
void Log_Write(LogModule_t module, LogLevel_t level, LogEvent_t event, uint32_t param);
uint16_t Log_GetCount(void);                    /* 已写条数（不超过容量） */
uint16_t Log_Read(uint16_t index, LogEntry_t *out); /* 读第 index 条，越界返回 0 */

#endif /* SERVICES_LOG_H */