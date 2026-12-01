/* NavRoute 的 owner 装配接口。
 *
 * 装配面（缺源项显式 fail-closed，不造近似）：
 *   clock_now      = HAL_GetTick（唯一 MCU 时基）。
 *   motion_*       = MotionRoute 逐拍入口（Motion_RouteBegin/Tick/Cancel/
 *                    GetSnapshot）；世界轴段→车体基元映射在 owner 内做
 *                    （yaw 旋转投影；X 主导=STRAIGHT，Y 主导=LATERAL；不斜行，
 *                    普通段不主动转车头）。速度用选中保守档 cap，而非段标称 v_cap。
 *   preview_stop   = 停止距离上界，公式与上位机 navigation/motion_preview.py 同源
 *                    （参照 App/motion_stop.h MotionStop_Duration、三分量折轮端与
 *                    MOTION_ACCEL_MM_S2）：
 *                    V=|vx|+|vy|+(a+b)·|ω|（上一拍已下发 twist，Chassis_GetLastTwist）；
 *                    T=MotionStop_Duration(V,MOTION_ACCEL_MM_S2,vel_jerk)；
 *                    dist=V·T+V·t_resp+α·t_resp²/2+tracking_err。
 *                    t_resp/err 必须来自标定配置（0 视为无效并拒绝，不返回 0 距离）。
 *   lease_evidence/live_context/request_context/validate_route
 *                  = 配置门：map/scan 身份为 0 时拒绝；由装配方提供。
 *   pose 供给      = MCU 里程计/IMU 全局位姿适配，经 OfferPose 注入；
 *                    0x46 仅上行 Jetson，不允许下行帧改写 MCU 位姿；
 *                    anchor（重锚）需独立标定与真实停稳证明，未配置则拒绝。
 *   claim/release  = owner 内静态占用账（键一致才放行）；与业务互斥的最终仲裁
 *                    在 Mission 编排层。
 * 调用契约：NavRouteOwner_Assemble() 一次性完成 BindOps+BindConfig；
 * Tick 由 freertos X42Task（GC1_NAV 门内）每拍调用一次。 */
#ifndef NAV_ROUTE_OWNER_H
#define NAV_ROUTE_OWNER_H
#include <stdbool.h>
#include <stdint.h>
#include "nav_route.h"
#include "motion_route.h"
#include "chassis_still.h"
#include "jetson_link.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool valid;                       /* false=整体 fail-closed(不装配) */
    uint16_t config_version, machine_id, vision_session;
    uint32_t map_revision;            /* 0=地图来源未接 ⇒ request/live 拒 */
    uint32_t scan_source_session, scan_seq, time_map_id;  /* 0=同上 ⇒ lease 拒 */
    uint32_t additional_progress_cmm, local_error_cmm;    /* 发布端未计入扣距 */
    uint16_t motion_profile, home_entry_profile;
    /* 本机例外段专用 profile(0=该例外未配 ⇒ RequestBootstrap 拒):
     * token=profile 位本身,段/profile/方向错位一律拒绝。 */
    uint16_t startup_exit_profile, startup_rotate_profile;
    uint16_t max_v_mm_s;
    /* 保留字段，不参与停止模型；真实加减速/jerk 从 motion.c 读取。 */
    float vel_jerk_mm_s3, worst_response_s, tracking_error_cmm;
    MotionRouteStopEvidence_t stop_evidence;
    float turn_max_rad_s, turn_accel_rad_s2, turn_jerk_rad_s3;
    /* 本机固定禁区表(世界系轴对齐保守矩形;0 条=validate 拒 ⇒ NAV 全拒,
     * 缺源 fail-closed,不把"没配表"当"无禁区")。 */
    Nav08Rect_t keepout[NAV08_MAX_FIXED_RECTS];
    uint8_t keepout_count;
    uint32_t upload_bound_ms, planning_bound_ms, lease_bound_ms;
    uint32_t stop_service_bound_ms, max_pose_age_ms;
    uint16_t max_position_error_cmm, max_yaw_error_mdeg;
    bool continuous_enabled;
    uint32_t continuous_radius_cmm; /* measured full vehicle/arm/load bound, including errors */
} NavRouteOwnerConfig_t;

/* 本机唯一证据 owner 的只读接缝；全部必填，未绑定则 Assemble 拒绝。
 * validate_route：本机 profile/目标/例外段/扫掠/总时间逐项核对；不能固定 true。
 * lease_evidence：本次真实 scan/time-map 身份与未计入发布端的误差，不从cfg常量造。
 * stopped：当拍真实轮/机构稳定、新鲜补读、停止未决全清；没有Motion owner不等于停稳。
 * 回调不得等待、规划或发运动命令；由同一电机owner上下文调用。 */
typedef struct {
    bool (*request_context)(JetNavRequest_t *request);
    bool (*validate_route)(const Nav08Route_t *route);
    bool (*live_context)(const Nav08Key_t *key, uint32_t pose_epoch, uint32_t map_revision);
    bool (*lease_evidence)(const Nav08Lease_t *lease, uint32_t now_ms,
                           const NavRouteLeaseEvidence_t *accepted, NavRouteLeaseEvidence_t *out);
    bool (*stopped)(const Nav08Key_t *key);
} NavRouteOwnerEvidenceOps_t;

bool NavRouteOwner_BindEvidence(const NavRouteOwnerEvidenceOps_t *ops);
/* 纯几何：只能由现有STRAIGHT/LATERAL准确表达的世界轴段才成功，非基元方向拒绝。
 * 不舍去正交分量、不改车头；成功输出body kind及带符号mm，无任何执行副作用。 */
bool NavRouteOwner_ProjectAxis(const Nav08Segment_t *segment, const Nav08Pose_t *start,
                              MotionRouteKind_t *kind, float *distance_mm);

/* 上行 0x40 发送接缝(唯一;串口任务接线时注入;未注入=Assemble 拒=整机 fail-closed) */
void NavRouteOwner_SetTransport(bool (*tx)(const JetNavRequest_t *request));
/* 0x44/0x46/0x47 上行发布接缝（同一唯一 TX 出口的三个组帧器）。
 * 未注入 = 对应发布静默跳过（本地 NavPose 仍照常更新）；生产装配在 X42Task
 * 初始化注入 JetLink_SendNav{Ack,Pose,State}Frame。 */
void NavRouteOwner_SetUplink(bool (*tx_pose)(const JetNavPose_t *),
                             bool (*tx_ack)(const JetNavAck_t *),
                             bool (*tx_state)(const JetNavState_t *));
/* 真实位姿源只读取缝（唯一 MCU 适配器 App/nav_pose_source.c）。
 * get=缓存原戳读（false=无有效位姿）；time_map_id=已确认时交映射代次
 * （0=未确认 ⇒ 0x46 不发送，本地 NavPose 照常更新、lease fail-closed）。 */
void NavRouteOwner_BindPoseFeed(bool (*get)(Nav08Pose_t *out),
                                uint32_t (*time_map_id)(void));
/* PREPARED 准备 key 只读缝（NavRoute IDLE 态的 0x46 身份；
 * 生产=MissionStartOwner_PreparedKey；准备退休=返 NULL=不发假身份）。 */
void NavRouteOwner_BindPreparedKey(const Nav08Key_t *(*get)(void));
/* 装配(一次):BindOps + Motion_RouteBindConfig(路线限幅面)。cfg 无效=false。 */
bool NavRouteOwner_Assemble(const NavRouteOwnerConfig_t *cfg);
/* 每拍只调NavRoute_Tick，由其ops.motion_tick推进共享Motion至多一次。 */
void NavRouteOwner_Tick(uint32_t now_ms);
/* 串口完整帧入口：严格核版本/长度/方向，只收41/42/43/45/48、flags=2。 */
bool NavRouteOwner_OnWireFrame(const JetLinkFrame_t *frame);
/* 已核外层的下行payload入口；0x46不属于下行。 */
bool NavRouteOwner_OnFrame(uint8_t type, const uint8_t *payload64);
/* MCU采样owner的本地只读输入；保留实际采样戳/误差/时基，绝不接远端位姿。 */
bool NavRouteOwner_OfferPose(const JetNavPose_t *pose);
/* 诊断/测试口:直接驱动 preview_stop(同 ops 表;装配后可用;段/起点=本次将
 * begin 的段与位姿,不允许无段预览)。 */
bool NavRouteOwner_PreviewStop(const Nav08Segment_t *segment, uint16_t profile_id,
                               const Nav08Pose_t *start, uint16_t cap_mm_s,
                               uint32_t *distance_cmm, uint32_t *angle_mdeg);
/* 诊断只读:当前配置是否已装配 + preview 最近一次拒绝原因(0=OK)。 */
bool NavRouteOwner_Assembled(void);
uint32_t NavRouteOwner_LastPreviewReject(void);
/* 生产五接缝(真实源,内部实现):request/live/lease 读最近 0x48/0x46 真实
 * 帧;validate 逐段核 profile/轴向/航向/禁区扫掠/例外用途/总期限;stopped 核
 * 无 route owner、无在途操作与真实停稳证据(BindStill 注入的停稳证据源,
 * 缺失 ⇒ 拒)。生产装配 = BindEvidence(ProductionEvidence())+BindStill。 */
const NavRouteOwnerEvidenceOps_t *NavRouteOwner_ProductionEvidence(void);
/* 停稳证据源注入(生产=ChassisStill 适配;一次,装配前)。fill 当拍评估,
 * 返回 CHASSIS_STILL_WHEEL_STOPPED 才算真实停稳;未注入=恒拒。 */
bool NavRouteOwner_BindStill(ChassisStillState_t (*fill)(uint32_t now_ms));
#ifdef __cplusplus
}
#endif
#endif
