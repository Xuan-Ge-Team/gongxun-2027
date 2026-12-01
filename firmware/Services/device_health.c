#include "device_health.h"
#include "time_ms.h"

void DeviceHealth_Init(DeviceHealth_t *h)
{
    if (h == 0) { return; }
    h->online = 0;
    h->last_feedback_ms = 0;
    h->consecutive_errors = 0;
    h->fault_code = 0;
    h->motion_allowed = 0;    /* 初始化默认禁止动作，安全侧 */
}

void DeviceHealth_NoteRx(DeviceHealth_t *h)
{
    if (h == 0) { return; }
    h->last_feedback_ms = BSP_Time_GetMs();
    h->consecutive_errors = 0;
    h->online = 1;
}

void DeviceHealth_NoteError(DeviceHealth_t *h)
{
    if (h == 0) { return; }
    h->consecutive_errors++;
    if (h->consecutive_errors >= 3) {   /* 连续 3 次错误判故障，阈值可配置 */
        h->fault_code = STATUS_ERR_TIMEOUT;
        h->motion_allowed = 0;          /* 故障自动禁止动作 */
    }
}

void DeviceHealth_SetMotionAllowed(DeviceHealth_t *h, uint8_t allowed)
{
    if (h == 0) { return; }
    h->motion_allowed = allowed;
}

void DeviceHealth_UpdateFreshness(DeviceHealth_t *h, uint32_t now_ms, uint32_t stale_ms)
{
    if (h == 0) { return; }
    if (h->online != 0u) {
        if ((now_ms - h->last_feedback_ms) > stale_ms) {
            h->online = 0;
            h->motion_allowed = 0;
        }
    }
}