/**
 * @file motion_route.h
 * @brief 逐拍路线共享核：公共 API、契约类型与内部状态机上下文。
 *
 * 模块分工：
 *   · 公共 API 与契约类型在本头定义；
 *   · 各 kind 的 step 状态机与控制逻辑在 App/motion.c；
 *   · 带 kind 的静态 union 上下文、next_due 调度与 owner 仲裁在 App/motion_route.c。
 *
 * 行为合同：
 *   · Tick 一次只 step 一拍；早到 Tick 不重复执行也不补跑多拍。
 *   · 显式等待相（prep 100/300ms、基线 10ms 片、柔停 20ms、停稳证据 20ms、
 *     settle 150/300ms）按期唤醒。
 *   · CONTROL 相逾期超过服务上界（MOTION_ROUTE_CONTROL_OVERDUE_MS，见 .c）
 *     走停车核，不把长间隔当短 dt。
 *   · 操作代次由统一入口 Motion_OpBegin/OpEnd 分配；Route、Local、阻塞模式
 *     互斥（同一时刻仅一个 owner）；Cancel 先置独立停止请求，FAULT 服务停车核。
 *   · ARC 不接入本路线核。
 */
#ifndef APP_MOTION_ROUTE_H
#define APP_MOTION_ROUTE_H

#include <stdint.h>
#include <stdbool.h>

#include "motion.h"        /* MotionStatus_t / Motion_GetOpState 等 */
#include "motion_geom.h"   /* MotionGeom_Np_t */
#include "chassis.h"       /* ChassisTwist_t / MotorBusStatus_t */

#ifdef __cplusplus
extern "C" {
#endif

/* ══ 契约类型 ══ */
#ifndef DBG05_KEY_T_DEFINED
#define DBG05_KEY_T_DEFINED
typedef struct {
    uint32_t epoch;
    uint32_t operation_id;
} Dbg05Key_t;
#endif /* DBG05_KEY_T_DEFINED */

#ifndef DBG05COMMAND_T_DEFINED
#define DBG05COMMAND_T_DEFINED
typedef struct {
    uint64_t controller_epoch;
    Dbg05Key_t run;
    uint32_t command_id;
    uint16_t config_version;
    uint16_t machine_id;
} Dbg05Command_t;
#endif /* DBG05COMMAND_T_DEFINED */

#ifndef DBG05RECEIPT_T_DEFINED
#define DBG05RECEIPT_T_DEFINED
typedef enum {
    DBG05_NONE = 0, DBG05_QUEUED = 1, DBG05_RUNNING = 2,
    DBG05_DONE = 3, DBG05_BUSY = 4, DBG05_REJECTED = 5,
    DBG05_FAILED = 6
} Dbg05Receipt_t;
#endif /* DBG05RECEIPT_T_DEFINED */

#ifndef DBG05ERROR_T_DEFINED
#define DBG05ERROR_T_DEFINED
typedef enum {
    DBG05_E_NONE = 0, DBG05_E_ARGUMENT = 1, DBG05_E_MODE = 2,
    DBG05_E_BUSY = 3, DBG05_E_CONFLICT = 4, DBG05_E_CONFIG = 5,
    DBG05_E_SESSION = 6, DBG05_E_TASK_CODE = 7, DBG05_E_MOTION = 8,
    DBG05_E_TOOL = 9, DBG05_E_EVIDENCE = 10, DBG05_E_TIMEOUT = 11,
    DBG05_E_CANCELED = 12, DBG05_E_CONTEXT = 13, DBG05_E_RANGE = 14
} Dbg05Error_t;
#endif /* DBG05ERROR_T_DEFINED */

/* ══ 契约类型 ══ */
typedef enum {
    MOTION_ROUTE_NONE = 0, MOTION_ROUTE_STRAIGHT = 1,
    MOTION_ROUTE_LATERAL = 2, MOTION_ROUTE_TURN = 3,
    MOTION_ROUTE_MOVE = 4, MOTION_ROUTE_MTURN = 5
} MotionRouteKind_t;

typedef enum {
    MOTION_ROUTE_IDLE = 0, MOTION_ROUTE_PRECHECK = 1,
    MOTION_ROUTE_BASELINE = 2, MOTION_ROUTE_START = 3,
    MOTION_ROUTE_CONTROL = 4, MOTION_ROUTE_STOPPING = 5,
    MOTION_ROUTE_SETTLE = 6, MOTION_ROUTE_FINAL_READ = 7,
    MOTION_ROUTE_DONE = 8, MOTION_ROUTE_FAILED = 9
} MotionRoutePhase_t;

typedef struct {
    bool valid;
    uint16_t profile_id;
    uint16_t config_version;
    uint16_t machine_id;
    uint8_t allowed_kind_mask; /* bit(kind - 1); no unknown bits. */
    float max_distance_mm;
    float max_angle_deg;
    float max_speed_mm_s;
    uint32_t max_duration_ms;
} MotionRouteConfig_t;

typedef struct {
    Dbg05Command_t command;
    MotionRouteKind_t kind;
    float distance_mm;        /* Signed forward; zero for TURN. */
    float lateral_mm;         /* MOVE only; STRAIGHT is not remapped to MOVE. */
    float angle_deg;          /* TURN/MTURN only. */
    float speed_mm_s;         /* Positive for translation; zero for TURN. */
    uint16_t profile_id;
    uint32_t deadline_ms;
} MotionRouteRequest_t;

typedef struct {
    Dbg05Command_t command;
    MotionRouteKind_t kind;
    MotionRoutePhase_t phase;
    Dbg05Receipt_t receipt;
    Dbg05Error_t error;
    uint32_t motion_generation;
    uint32_t sampled_ms;
    bool feedback_valid;
    bool stop_pending;
    float progress_mm;
    float progress_deg;
} MotionRouteSnapshot_t;

/* ══ 公共 API（契约原型；Owner context only. Config is copied;
       binding while active is rejected.）══ */
bool Motion_RouteBindConfig(const MotionRouteConfig_t *cfg);
Dbg05Receipt_t Motion_RouteBegin(const MotionRouteRequest_t *req);
void Motion_RouteTick(uint32_t now_ms);
Dbg05Receipt_t Motion_RouteCancel(const Dbg05Command_t *command);
bool Motion_RouteGetSnapshot(MotionRouteSnapshot_t *out);

/* 停止证据合同：只给出误差/响应界，控制参数仍从 motion.c 读取。
 * valid 表示各上界已有当前配置的有效来源；全零初始化不构成有效证据。
 * cmm=0.01mm，mdeg=0.001deg。零误差仅在 valid 合同中有意义。 */
typedef struct {
    bool valid;
    uint16_t config_version;
    uint32_t response_delay_ms;
    uint32_t tracking_error_cmm, position_error_cmm, angular_error_mdeg;
} MotionRouteStopEvidence_t;

bool Motion_RouteGetConfig(MotionRouteConfig_t *out);
/* 仅 owner 调用；当前支持距离律 STRAIGHT/LATERAL/MOVE + 有效 sj 的真实 jerk 链。
 * 七段候选/其他 kind 明确拒绝。只改目标上限，不重建段、不重置加速度或截止。
 * 制动惯性可能使已交付速度暂时高于新 cap；停止预览必须继续覆盖该实际状态。 */
bool Motion_RouteSetSpeedCap(const Dbg05Command_t *command, float cap_mm_s);
/* 只读、固定量计算；成功才写输出。未受理前可预览下一段候选，仍核绑定配置及
 * 完整 command；有在途段时 command 必须逐字段匹配，不能借新 key 预览旧 owner。
 * 参数缺证、候选 profile 尚无可证入口、溢出等均 false，不能把失败当零距离。 */
bool Motion_RoutePreviewStop(const Dbg05Command_t *command, float candidate_cap_mm_s,
    const MotionRouteStopEvidence_t *evidence, uint32_t *distance_cmm, uint32_t *angle_mdeg);
/* TURN 段停止预览：线速度 cap 固定 0，只核真实角状态/平移残余。
 * 在途时 command 必须逐字段匹配且当前 work kind==TURN；未在途时只允许在
 * 无任何 owner 占用下预览（begin 前的下一拍候选上界）。 */
bool Motion_RoutePreviewStopTurn(const Dbg05Command_t *command,
    const MotionRouteStopEvidence_t *evidence, uint32_t *distance_cmm, uint32_t *angle_mdeg);

/* ══ 内部契约（仅 motion.c <-> motion_route.c 内部使用，非业务接口）══
 *
 * 受理校验口径（Begin 的拒绝码，全部 fail-closed、不 clamp 放行）：
 *   · req==NULL / command_id==0 / kind 越界 / 数值非有限 => REJECTED + E_ARGUMENT；
 *   · 未 BindConfig => REJECTED + E_MODE；
 *   · command.config_version 或 request.profile_id 与绑定配置不符 => REJECTED + E_CONFIG；
 *   · kind 不在 allowed_kind_mask => REJECTED + E_RANGE；
 *   · 超 max_distance_mm / max_angle_deg / max_speed_mm_s / max_duration_ms =>
 *     REJECTED + E_RANGE（MOVE 同时核 |fwd|、|lat| 与合成程长）；
 *   · 平移类 speed<=0、TURN speed!=0、deadline 已过或回绕 => REJECTED + E_ARGUMENT；
 *   · 撞活跃 owner（Route/Local/阻塞/IN_FLIGHT）=> BUSY + E_BUSY。
 * 快照口径：kind 回报请求 kind（MTURN fwd=0 委托 TURN 是内部实现，身份不变）；
 *   motion_generation = Begin 时统一入口分配的 Motion_GetOpGeneration()；
 *   sampled_ms = 最近一次反馈采样时刻；progress_mm/deg 由各 kind 控制拍缓存。
 */
/* 各 kind 的跨拍局部量（全部放入 union 上下文）。 */

/* 机器内部步（phase 的细化；phase 快照由机器在每步维护）。步的取值只在本对
   实现文件内有意义；契约相（MotionRoutePhase_t）才是对外口径。 */
typedef enum {
    MR_CHECK = 0, MR_PREP_RESET, MR_PREP_WAIT, MR_IMU_WAIT, MR_PREP_READ,
    MR_BASELINE, MR_START, MR_CONTROL, MR_CONTROL2,
    MR_STOP_BEGIN, MR_SOFT, MR_SOFT_SEND, MR_SOFT_READ,
    MR_HALT, MR_DRAIN, MR_SETTLE, MR_FINAL, MR_STILL, MR_FINISHED
} MotionRouteStep_t;

/* DRAIN 之后的去向（停车核三出口）：
   FAULT   = 故障出口：等 300ms + 轮统计（除非 rd_suppress）-> FAILED；
   NORMAL  = 完成/中止 break 出口：等 s_settle_ms -> 终值补读 + STOP 行 + 终局判据；
   FINISH  = 终值段内失证出口：halt/drain 后直接终局（终值失证/StillGate 失败路径）。 */
#define MR_AFTER_SETTLE_FAULT  0u
#define MR_AFTER_SETTLE_NORMAL 1u
#define MR_AFTER_DRAIN_FINISH  2u

typedef struct {
    /* 调度/簿记（与 MotionMoveCtx_t 同风格） */
    uint8_t  active, failed, cancel;
    uint8_t  rd_suppress;        /* 1 = 故障出口不再补打轮统计 */
    uint8_t  fb_valid;
    uint8_t  prof;               /* 候选计划状态（MOTION_PROFILE_SEG_*，0=关闭） */
    uint8_t  k;                  /* 诊断打印/读成功率守卫的拍计数 */
    MotionRouteStep_t step;
    uint8_t  phase;              /* MotionRoutePhase_t 契约相 */
    uint8_t  result;             /* MotionStatus_t */
    uint8_t  exit_kind;          /* 0 = 完成判据 break；1 = need_zero 中止 break */
    uint8_t  after_drain;        /* DRAIN 之后去向（motion.c 内部常量） */
    uint8_t  stop_result;        /* 停车事务累计结果（MotorBusStatus_t） */
    uint8_t  halt_st;            /* 最终 FE98 结果（MotorBusStatus_t） */
    uint32_t wait_start, wait_ms;
    uint32_t t0, t_prev, baseline_t0, soft_t0;
    uint32_t control_last_ms;    /* 上次 CONTROL 拍完成时刻（逾期门基准） */
    uint32_t sample_ms;
    uint32_t operation_generation;
    float    h0;
    float    soft_duration, soft_scale, soft_yaw;
    float    progress_mm, progress_deg;
    ChassisTwist_t tw, initial, soft_tw;
    MotionGeom_Np_t np;
    float    yaw_guard_prev;
} MotionRouteHead_t;

typedef struct {
    MotionRouteHead_t h;
    float dist_mm, vel_mm_s;
    float s, goal, coast, stop_at;
#if defined(GC1_S1E_BENCH_CANDIDATE) && (GC1_S1E_BENCH_CANDIDATE == 1)
    float prog_prev;             /* 进度同步减速用的上一拍实测进度（候选镜像） */
#endif
} MotionRouteStraightCtx_t;

typedef struct {
    MotionRouteHead_t h;
    float dist_mm, vel_mm_s;
    float s, goal;
    uint32_t dur_ms;             /* 兜底预算（2×名义 + 梯形项 + 500ms） */
    float wprev[4];              /* 滑移前兆观测：上一打印点四轮累计位移 */
    uint32_t tprev_fe;
} MotionRouteLateralCtx_t;

typedef struct {
    MotionRouteHead_t h;
    float delta_deg;
    float dir, ref0, target_abs;
    uint8_t o;                   /* 里程计 4 拍轮询计数 */
    uint8_t stall, stall_chk;
    float yaw_prev, err, w_cmd;
} MotionRouteTurnCtx_t;

typedef struct {
    MotionRouteHead_t h;
    float fwd_mm, yaw_delta_deg, vel_mm_s;
    float dir, dist, stop_at, yaw_start, yaw_target;
    float prog, d_prev, l_prev, field_fwd, field_lat;
    float p_break, od_break;     /* break 时刻快照（STOP mt 行用） */
} MotionRouteMturnCtx_t;

typedef union {
    MotionRouteStraightCtx_t st;
    MotionRouteLateralCtx_t  la;
    MotionRouteTurnCtx_t     tu;
    MotionRouteMturnCtx_t    mt;
} MotionRouteUnion_t;

/* 执行一拍；返回（MTURN fwd=0 委托 TURN 之后的）生效 work kind。 */
uint8_t MotionRoute_KindStep(uint8_t kind, MotionRouteUnion_t *u);
/* KindStep 的 defer 包装（MotionMove_Advance 同款纪律）；调度方一律走本入口。 */
uint8_t MotionRoute_KindAdvance(uint8_t kind, MotionRouteUnion_t *u);

/* 操作代次统一入口（Motion_OpBegin/OpEnd）的跨文件转发：route 的 Begin/终局
   登记走同一路径。 */
void MotionRoute_OpBegin(void);
MotionStatus_t MotionRoute_OpEnd(MotionStatus_t st);

/* 阻塞包装的循环调 step 直到完成/失败（motion_route.c 提供；
   不设 deadline/逾期门，由 need_zero 链路打断）。 */
MotionStatus_t MotionRoute_RunBlocking(uint8_t kind, float p0, float p1, float p2);

/* owner 互斥探针：motion.c 提供（s_move 活跃与否），route 在 Begin 用。 */
uint8_t MotionRoute_OtherOwnerActive(void);
/* route 侧探针：motion.c 的包装器与 Motion_LocalBegin 用（route 活跃即拒绝）。 */
bool Motion_RouteOwnerActive(void);

/* 仅测试可观测：当前显式等待的到期时刻（无等待返回 0）。生产零调用者；
   next_due 语义本身由 Tick 行为承载（契约快照字段不扩）。 */
uint32_t Motion_RouteDebugNextDueMs(void);

/* 同源码内部适配；业务方必须经上方完整身份的 Route API。 */
bool MotionRoute_TransCapAvailable(void);
float MotionRoute_ActiveSpeedCap(void);
bool MotionRoute_MoveState(float *request_speed_mm_s, bool *cancelled);
bool MotionRoute_StopPreviewCore(float candidate_cap_mm_s, float request_speed_mm_s,
    const MotionRouteStopEvidence_t *evidence, uint32_t *distance_cmm, uint32_t *angle_mdeg);
/* TURN 角域停止预览同核（实现在 motion.c，沿 s_wjerk/s_turn_alpha/s_omega_jerk）；
 * 线速度 cap 恒 0，平移残余单独核。 */
bool MotionRoute_TurnStopPreviewCore(float request_omega_rad_s,
    const MotionRouteStopEvidence_t *evidence, uint32_t *distance_cmm, uint32_t *angle_mdeg);

#ifdef __cplusplus
}
#endif

#endif /* APP_MOTION_ROUTE_H */
