/* 0x17/0x18 时交唯一 owner：统一负责接收、确认与原文重发。
 *
 * 约束：
 *   · 使用 0x17/0x18 codec 与 FollowTime_Build/Project，不另建时钟。
 *   · 唯一 SiLink 时交槽 taker：NAV 准备与 Follow 均只经本 owner 的只读消费口
 *     取已确认映射。
 *   · 单在途 sync：原 T1 与期限（T1+max_round_trip）冻结；回显（0x18）与原文
 *     逐字节一致后才可消费。
 *   · 原映射寿命不因重发延长：TX 失败重发的是同一 0x18 原文、同一 base/期限；
 *     丢回显/超龄/会话变化立刻撤资格（CONFIRMED 即失效，需重新同步）。
 *   · map_id/sync_id 从唯一单调分配账取得，耗尽拒绝，不在每个 work 从 1 重用。
 *   · 启动前准备态可推进：FollowTimeOwner_Request（幂等）即可驱动同步，
 *     不等第一次 FOLLOW_BIND；取消/时钟坏值/会话退休优先于扫描/规划
 *     （Tick 先于跟随执行器推进）。
 *   · 沿既有 FollowOwner/唯一 LineOut 处理对端回应（tx 缝=SiLink 跟随队列）。
 */
#ifndef APP_FOLLOW_TIME_OWNER_H
#define APP_FOLLOW_TIME_OWNER_H
#include <stdint.h>
#include <stdbool.h>
#include "jetson_link.h"          /* JetLinkFrame_t（take 缝原文载体） */
#include "jetson_follow_codec.h"
#include "follow_time_map.h"

/* TX=唯一 LineOut（生产=SiLink_QueueFollowFrame 薄包装，boot 键不冒充 work）；
 * take=SiLink 时交槽（生产=SiLink_TakeTimeExchange/TakeTimeMap，唯一 taker）。 */
typedef struct {
    bool (*tx_exchange)(const JetTimeExchange_t *t);
    bool (*tx_map)(const JetTimeMap_t *m);
    bool (*take_exchange)(JetLinkFrame_t *out, uint32_t *received_ms);
    bool (*take_map)(JetLinkFrame_t *out, uint32_t *received_ms);
} FollowTimeOwnerSeams_t;

/* 撤销/拒绝码（FollowTimeOwner_Reject 只读诊断） */
enum {
    FTO_OK = 0u, FTO_NOCONFIG = 1u, FTO_NOSEAM = 2u, FTO_NO_DEMAND = 3u,
    FTO_EXHAUSTED = 4u,      /* 单调账耗尽：不再发起同步 */
    FTO_TX_FAIL = 5u,        /* 0x17/0x18 入队失败（原文下拍重试） */
    FTO_TIMEOUT = 6u,        /* sync 超原期限（T1 冻结口径） */
    FTO_BAD_CLOCK = 7u,      /* FollowTime_Build 拒（回应超时窗/域错） */
    FTO_ECHO = 8u,           /* 0x18 回显与原文不一致（丢回显撤资格） */
    FTO_OVERAGE = 9u,        /* 已确认映射超龄（不因重发延长） */
    FTO_SESSION = 10u        /* 会话变化（NotifyEpoch 不匹配） */
};

bool FollowTimeOwner_Configure(const FollowTimeLimits_t *limits, uint64_t controller_epoch);
bool FollowTimeOwner_BindSeams(const FollowTimeOwnerSeams_t *seams);
/* 需求源：跟随会话活跃（si_runtime 每拍报）与 NAV 准备态请求（幂等锁存），
 * 任一为真才推进同步；两皆假时只排空迟到帧，不发起 0x17。 */
void FollowTimeOwner_SetDemand(bool follow_active);
void FollowTimeOwner_Request(void);
/* 会话变化立刻撤资格（生产=工厂唯一 epoch 变更口；不匹配即回 IDLE）。 */
void FollowTimeOwner_NotifyEpoch(uint64_t controller_epoch);
/* 唯一 owner 每拍一次（si_runtime follow_owner_tick 最前）。 */
void FollowTimeOwner_Tick(uint32_t now_ms);
/* 只读消费：CONFIRMED 且未超龄才出映射（false=需等待/已撤）。
 * Follow 与 NAV 准备都走这里，不各自持槽。 */
bool FollowTimeOwner_GetConfirmed(JetTimeMap_t *out, uint32_t now_ms);
uint32_t FollowTimeOwner_MapId(void);   /* 当前确认映射代次（0=无） */
uint32_t FollowTimeOwner_Reject(void);
/* 仅 SI_HOST_TEST 启用：状态机回 IDLE，单调账不清。 */
#ifdef SI_HOST_TEST
void FollowTimeOwner_TestReset(void);
#endif
#endif
