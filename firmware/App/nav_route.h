#ifndef APP_NAV_ROUTE_H
#define APP_NAV_ROUTE_H
#include <stddef.h>
#include "nav_upload.h"
#include "nav_pose.h"

/* 真实owner装配点。无默认桩，全部必需；任何NULL使Init拒绝。
 * motion_*必须转接同一个MotionRoute逐拍核，禁止阻塞Motion_Move。
 * validate_route必须核profile、最终goal、本机例外段、全扫掠及总时间上界。
 * 收到新许可时 accepted 为 NULL，从当前真实扫描取证。续核已接纳的许可时
 * 保留 accepted 的扫描身份和时刻，只按当前位姿/时交更新扣距。
 */
typedef struct {
    uint32_t source_session, scan_seq, time_map_id;
    uint32_t additional_progress_cmm, local_error_cmm;
    uint32_t scan_observed_ms;
    uint16_t scan_source_age_ms, scan_time_error_ms;
} NavRouteLeaseEvidence_t;
/* 上传帧已接纳事实（0x44 ACK 的 route 侧半边；帧级 key/mask/crc/
 * plan/status 全部来自上传账原样，不含发布端加工）。snapshot_generation 由
 * owner 侧从最近 0x48 真实帧补全，不在这里伪造。 */
typedef struct {
    Nav08Key_t key;
    uint8_t receipt;      /* DBG05_RUNNING(2)=BEGIN 已收 / DBG05_DONE(3)=COMMIT 全收 */
    uint64_t received_mask;
    uint32_t route_crc32, pose_epoch, plan_revision, remaining_ms, now_ms;
} NavRouteUploadAck_t;
typedef struct {
    uint32_t (*clock_now)(void);
    bool (*request_context)(JetNavRequest_t *request);
    bool (*send_request)(const JetNavRequest_t *request);
    bool (*validate_route)(const Nav08Route_t *route);
    bool (*live_context)(const Nav08Key_t *key,uint32_t pose_epoch,uint32_t map_revision);
    bool (*lease_evidence)(const Nav08Lease_t *lease,uint32_t now_ms,
                           const NavRouteLeaseEvidence_t *accepted,NavRouteLeaseEvidence_t *out);
    bool (*claim)(const Nav08Key_t *key);
    void (*release)(const Nav08Key_t *key);
    bool (*stopped)(const Nav08Key_t *key); /* 真实轮/机构稳定、新鲜补读且stop全清 */
    /* 预览与 begin 核同一 kind/几何——入参=本次将执行的段/profile/起点,
     * 不能在 begin 前猜下一段;TURN 段 candidate 恒 0(线速度 cap 固定 0)。 */
    bool (*preview_stop)(const Nav08Segment_t *segment,uint16_t profile_id,
                         const Nav08Pose_t *start,uint16_t candidate_cap_mm_s,
                         uint32_t *distance_cmm,uint32_t *angle_mdeg);
    bool (*motion_begin)(const Nav08Key_t *key,const Nav08Segment_t *segment,
                         const Nav08Pose_t *start,uint32_t deadline_ms);
    bool (*motion_cap)(const Nav08Key_t *key,uint16_t cap_mm_s);
    void (*motion_tick)(uint32_t now_ms);
    Dbg05Receipt_t (*motion_receipt)(const Nav08Key_t *key);
    uint32_t (*motion_generation)(const Nav08Key_t *key);
    void (*motion_stop)(const Nav08Key_t *key,Nav08Error_t reason);
    /* 可选（NULL=不发布 0x44）：每帧被 NavUpload 原样接纳（幂等重复
     * 含内）即回调一次；owner 补全最近 0x48 的 snapshot_generation 后经唯一 TX
     * 发送。拒绝/身份不符帧不产生 ACK（V 侧无新 ACK 不盲发）。 */
    void (*upload_ack)(const NavRouteUploadAck_t *ack);
    /* Explicit frozen-static-map path; optional for legacy-only owners. */
    bool (*static_context)(const Nav08Route_t *route);
    bool (*trajectory_begin)(const Nav08Route_t *route,const Nav08Pose_t *start,uint32_t now_ms);
    Dbg05Receipt_t (*trajectory_update)(const Nav08Pose_t *pose,uint32_t now_ms,uint16_t *segment_index);
} NavRouteOps_t;
bool NavRoute_BindOps(const NavRouteOps_t *ops);
bool NavRoute_Init(const Nav08Config_t *cfg);
/* Read-only admission probe; does not allocate a key or send a request. */
bool NavRoute_CanPrepareCache(uint16_t envelope_id);
Dbg05Receipt_t NavRoute_PrepareCache(const Nav08Key_t *key,uint16_t envelope_id,uint32_t deadline_ms);
Dbg05Receipt_t NavRoute_Request(const Nav08Key_t *key,uint8_t route_kind,
    uint16_t goal_id,uint16_t envelope_id,uint32_t deadline_ms);
/* 调用者先核实际RX外层version/flags/session。只收固定64B；ISR可投递，不执行动作。 */
bool NavRoute_PostFrame(uint8_t type,const uint8_t *payload,size_t length);
Dbg05Receipt_t NavRoute_Start(const Nav08Key_t *key);
Dbg05Receipt_t NavRoute_Cancel(const Nav08Key_t *key);
void NavRoute_Tick(uint32_t now_ms);
bool NavRoute_GetSnapshot(Nav08Snapshot_t *out);
/* BOOT/HOME 例外(本机独立请求,不走网络上传):BOOT_EXIT/HOME_ENTRY 全参数
 * 匹配本机专用 profile 时映射既有 MOTION_ROUTE_MOVE(原 Motion_Move/MotionLocal
 * 逐拍核,斜行不拆 L 形);BOOT_SCAN_ROTATE 只允许本机原地 ±90°,映射既有
 * MOTION_ROUTE_TURN(route_step_turn 原核)。目标位姿=调用者已登记的本机 plan
 * 几何(不从常量造);平移段不转车头(end_yaw==start yaw),ROTATE 段必须原地且
 * |Δyaw|=90°。水位/期限/位姿/停稳与普通请求同门。 */
Dbg05Receipt_t NavRoute_RequestBootstrap(const Nav08Key_t *key,
    Nav08SegmentKind_t kind,uint16_t profile_id,
    int32_t end_x_cmm,int32_t end_y_cmm,int32_t end_yaw_mdeg,uint32_t deadline_ms);
#endif
