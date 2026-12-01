#ifndef SERVICES_DEVICE_HEALTH_H
#define SERVICES_DEVICE_HEALTH_H

#include <stdint.h>
#include "status.h"

/* 设备健康对象：每个设备一个实例，SafetyTask 据此判定新鲜度和是否允许动作 */
typedef struct
{
    uint8_t  online;              /* 1=在线 0=离线（由接收时间判定） */
    uint32_t last_feedback_ms;    /* 最后有效反馈时间（BSP_Time_GetMs） */
    uint16_t consecutive_errors;  /* 连续错误计数 */
    uint16_t fault_code;          /* 当前故障码（0=无故障，预留） */
    uint8_t  motion_allowed;      /* 1=允许动作 0=禁止动作（安全闸门） */
} DeviceHealth_t;

void DeviceHealth_Init(DeviceHealth_t *h);
void DeviceHealth_NoteRx(DeviceHealth_t *h);           /* 收到有效反馈时调用 */
void DeviceHealth_NoteError(DeviceHealth_t *h);        /* 出错时调用 */
void DeviceHealth_SetMotionAllowed(DeviceHealth_t *h, uint8_t allowed);

/* 新鲜度判定：last_feedback 距今超过 stale_ms 毫秒判离线 */
void DeviceHealth_UpdateFreshness(DeviceHealth_t *h, uint32_t now_ms, uint32_t stale_ms);

#endif /* SERVICES_DEVICE_HEALTH_H */