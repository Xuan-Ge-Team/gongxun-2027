/* 时钟区间计算。owner负责单在途、回显确认和会话退休；本模块无IO。 */
#ifndef FOLLOW_TIME_MAP_H
#define FOLLOW_TIME_MAP_H
#include "jetson_follow_codec.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    bool valid; /* 实测采样误差、漂移和时延界齐备才允许true。 */
    uint32_t max_round_trip_ms, max_age_ms, sample_error_us;
    uint32_t drift_ppm, max_error_us;
} FollowTimeLimits_t;
/* request的J2/J3必须为0；response精确回显epoch/sync/T1。
 * error含整个max_age内的最坏漂移，不能在使用时再遗漏或扣掉这部分。
 * base固定原T1，重发/回显不能改变基准或期限。失败清空out。 */
bool FollowTime_Build(const JetTimeExchange_t *request,
    const JetTimeExchange_t *response, uint32_t received_ms, uint32_t map_id,
    const FollowTimeLimits_t *limits, JetTimeMap_t *out);
/* 将同MCU时基的一点转换为Jetson时刻区间；仅允许原同步寿命内、无溢出。 */
bool FollowTime_Project(const JetTimeMap_t *map, uint32_t mcu_ms,
    uint64_t *lower_us, uint64_t *upper_us);
#ifdef __cplusplus
}
#endif
#endif
