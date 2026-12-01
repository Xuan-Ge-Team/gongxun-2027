/**
 * @file motion_route.c
 * @brief 逐拍路线共享核：带 kind 的静态 union 上下文 + next_due 调度 + owner 仲裁。
 *
 * 分工：状态机与适配（各 kind 的 step 函数体、全部控制数学、守卫、打印）
 * 在 App/motion.c 的 MotionRoute_KindStep；本文件承担：
 *   · 一个带 kind 的静态 union 上下文（五 kind；MOVE 复用 MotionLocal 共享核，
 *     ARC 不接入）；
 *   · next_due 调度：一次 Tick 至多一拍；早到不执行、不补跑；显式等待按期唤醒；
 *     CONTROL 相逾期超服务上界走停车核；
 *   · owner 仲裁：Route/Local/阻塞模式互斥；Begin 撞 owner 返回 BUSY；
 *     操作代次由统一入口 Motion_OpBegin/OpEnd 分配。
 */
#include "motion_route.h"

#include "cmsis_os.h"          /* osDelay：仅阻塞循环 RunBlocking 使用 */
#include "time_ms.h"
#include <string.h>
#include <math.h>

/* CONTROL 相逾期上界（与 motion.c MOTION_PROFILE_DT_MAX_MS = 250ms 同口径）：
 * 名义控制拍 28~48ms、单轮读超时 100ms，最坏单拍约 165ms，取 1.5 倍 = 250ms。
 * 服务方（Tick 调用者）逾此未喂下一控制拍时 fail-closed 走停车核，
 * 不把长间隔当短 dt 喂给控制数学。 */
#define MOTION_ROUTE_CONTROL_OVERDUE_MS 250u

static MotionRouteUnion_t s_rctx;
static uint8_t s_rwork;            /* 生效 work kind（MTURN fwd=0 委托后切 TURN） */
static uint8_t s_ractive;
static uint8_t s_rstarted;         /* Begin 后是否已至少跑过一拍（QUEUED/RUNNING） */
static uint8_t s_rhas_deadline;    /* 阻塞循环无 deadline */
static MotionRouteConfig_t s_rcfg;
static uint8_t s_rcfg_bound;
static MotionRouteRequest_t s_rreq;
static Dbg05Error_t s_rerror;
static uint32_t s_rgen;
static float s_rspeed_cap;        /* 0=未启用 NAV cap；原请求与 profile 保持原文 */

static MotionRouteHead_t *route_head(uint8_t kind, MotionRouteUnion_t *u)
{
    switch (kind) {
    case MOTION_ROUTE_STRAIGHT: return &u->st.h;
    case MOTION_ROUTE_LATERAL:  return &u->la.h;
    case MOTION_ROUTE_TURN:     return &u->tu.h;
    case MOTION_ROUTE_MTURN:    return &u->mt.h;
    default: return (MotionRouteHead_t *)0;
    }
}

bool Motion_RouteOwnerActive(void) { return s_ractive != 0u; }

uint32_t Motion_RouteDebugNextDueMs(void)
{
    const MotionRouteHead_t *h = route_head(s_rwork, &s_rctx);
    if (s_ractive == 0u || h == (const MotionRouteHead_t *)0 || h->wait_ms == 0u) { return 0u; }
    return h->wait_start + h->wait_ms;
}

/* 独立停止请求：cancel / deadline / 未来戳 / 代次顶替 / CONTROL 逾期共用的
   fail-closed 入口——直接进入停车核（HALT/DRAIN/SETTLE），不产生新命令。
   rd_suppress = 该路径不补打轮统计；
   “Cancel 后持续停车”由 HALT/DRAIN/SETTLE 步继续服务保证。 */
static void route_request_stop(MotionRouteHead_t *h)
{
    if (h->failed != 0u) { return; }        /* 已在故障停车核内，不重复转向 */
    h->failed = 1u;
    h->rd_suppress = 1u;
    h->result = (uint8_t)MOTION_TIMEOUT;
    h->halt_st = (uint8_t)MOTOR_BUS_OK;
    h->after_drain = MR_AFTER_SETTLE_FAULT;
    h->step = MR_HALT;
    h->wait_ms = 0u;
    h->phase = MOTION_ROUTE_STOPPING;
}

/* ── MOVE 分支：复用 MotionLocal 共享核，不复制第二份 Move 状态机。
   当 Local 外部入口关闭时，Motion_LocalBegin 保持 REJECTED，路线分支不放开它。 ── */
static Dbg05Receipt_t route_map_local_receipt(MotionLocalReceipt_t r)
{
    switch (r) {
    case MOTION_LOCAL_QUEUED:          return DBG05_QUEUED;
    case MOTION_LOCAL_RUNNING:         return DBG05_RUNNING;
    case MOTION_LOCAL_RECEIPT_DONE:    return DBG05_DONE;
    case MOTION_LOCAL_BUSY:            return DBG05_BUSY;
    case MOTION_LOCAL_REJECTED:        return DBG05_REJECTED;
    case MOTION_LOCAL_RECEIPT_FAILED:  return DBG05_FAILED;
    default:                           return DBG05_NONE;
    }
}

static bool route_cmd_eq(const Dbg05Command_t *a, const Dbg05Command_t *b)
{
    return a != (const Dbg05Command_t *)0 && b != (const Dbg05Command_t *)0 &&
           a->controller_epoch == b->controller_epoch &&
           a->run.epoch == b->run.epoch &&
           a->run.operation_id == b->run.operation_id &&
           a->command_id == b->command_id &&
           a->config_version == b->config_version &&
           a->machine_id == b->machine_id;
}

bool Motion_RouteBindConfig(const MotionRouteConfig_t *cfg)
{
    if (cfg == NULL || !cfg->valid) { return false; }
    if (s_ractive != 0u) { return false; }            /* binding while active is rejected */
    /* bit(kind-1)，kind ∈ 1..5 ⇒ 合法位 0x1F；0 = 无任何可用 kind = 无效配置。 */
    if (cfg->allowed_kind_mask == 0u || (cfg->allowed_kind_mask & (uint8_t)~0x1Fu) != 0u) { return false; }
    /* 否定式比较：NaN/Inf 落拒绝；上限必须显式为正，不给隐含默认（禁猜）。 */
    if (!(cfg->max_distance_mm > 0.0f) || !(cfg->max_angle_deg > 0.0f) ||
        !(cfg->max_speed_mm_s > 0.0f) || cfg->max_duration_ms == 0u) { return false; }
    s_rcfg = *cfg;
    s_rcfg_bound = 1u;
    return true;
}

bool Motion_RouteGetConfig(MotionRouteConfig_t *out)
{
    if (out == NULL || s_rcfg_bound == 0u) { return false; }
    *out = s_rcfg;
    return true;
}

float MotionRoute_ActiveSpeedCap(void)
{
    return (s_ractive != 0u && s_rhas_deadline != 0u &&
            (s_rwork == MOTION_ROUTE_STRAIGHT || s_rwork == MOTION_ROUTE_LATERAL ||
             s_rwork == MOTION_ROUTE_MOVE || s_rwork == MOTION_ROUTE_MTURN))
               ? s_rspeed_cap : 0.0f;
}

bool Motion_RouteSetSpeedCap(const Dbg05Command_t *command, float cap_mm_s)
{
    if (s_ractive == 0u || !route_cmd_eq(command, &s_rreq.command) ||
        !isfinite(cap_mm_s) || !(cap_mm_s > 0.0f) ||
        cap_mm_s > s_rreq.speed_mm_s || !MotionRoute_TransCapAvailable() ||
        (s_rwork != MOTION_ROUTE_STRAIGHT && s_rwork != MOTION_ROUTE_LATERAL &&
         s_rwork != MOTION_ROUTE_MOVE && s_rwork != MOTION_ROUTE_MTURN)) {
        return false;
    }
    if (s_rwork == MOTION_ROUTE_MOVE) {
        float request_speed; bool cancelled;
        if (!MotionRoute_MoveState(&request_speed, &cancelled) || cancelled) { return false; }
        /* MOVE 已共用 Motion_VShape；只更新目标，不重启沿程 jerk 状态。 */
        s_rspeed_cap = cap_mm_s;
        return true;
    }
    /* 自然 STOP_END 仍由同一个停车核完成；此时不重写已经锁定的柔停入口。 */
    const MotionRouteHead_t *h = route_head(s_rwork, &s_rctx);
    if (h == NULL || h->cancel != 0u) { return false; }
    if (h->phase < MOTION_ROUTE_STOPPING) { s_rspeed_cap = cap_mm_s; }
    return true;
}

bool Motion_RoutePreviewStop(const Dbg05Command_t *command, float candidate_cap_mm_s,
    const MotionRouteStopEvidence_t *evidence, uint32_t *distance_cmm, uint32_t *angle_mdeg)
{
    if (command == NULL || evidence == NULL || distance_cmm == NULL || angle_mdeg == NULL ||
        s_rcfg_bound == 0u || !evidence->valid ||
        command->controller_epoch == 0u || command->run.epoch == 0u ||
        command->run.operation_id == 0u || command->command_id == 0u ||
        command->config_version != s_rcfg.config_version ||
        command->machine_id != s_rcfg.machine_id ||
        evidence->config_version != s_rcfg.config_version ||
        !isfinite(candidate_cap_mm_s) || candidate_cap_mm_s < 0.0f ||
        candidate_cap_mm_s > s_rcfg.max_speed_mm_s || !MotionRoute_TransCapAvailable()) {
        return false;
    }
    float requested = candidate_cap_mm_s;
    if (s_ractive != 0u) {
        if (!route_cmd_eq(command, &s_rreq.command) ||
            (s_rwork != MOTION_ROUTE_STRAIGHT && s_rwork != MOTION_ROUTE_LATERAL &&
             s_rwork != MOTION_ROUTE_MOVE && s_rwork != MOTION_ROUTE_MTURN)) {
            return false;
        }
        /* 当前已经组装、尚可能待发的请求，不拿名义巡航值冒充当前命令。 */
        if (s_rwork == MOTION_ROUTE_MOVE) {
            bool cancelled;
            if (!MotionRoute_MoveState(&requested, &cancelled)) { return false; }
        } else {
            const MotionRouteHead_t *h = route_head(s_rwork, &s_rctx);
            if (h == NULL) { return false; }
            requested = fabsf(h->tw.vx) + fabsf(h->tw.vy);
        }
    } else if (MotionRoute_OtherOwnerActive() != 0u || Motion_GetOpState() == MOTION_OP_IN_FLIGHT) {
        return false;
    }
    return MotionRoute_StopPreviewCore(candidate_cap_mm_s, requested, evidence,
                                        distance_cmm, angle_mdeg);
}

/* TURN 段停止预览：线速度 cap 固定 0；在途核 TURN + 完整 command，
 * 原角请求取当前控制拍 w_cmd；未在途仅在无 owner 占用时给 begin 前上界。 */
bool Motion_RoutePreviewStopTurn(const Dbg05Command_t *command,
    const MotionRouteStopEvidence_t *evidence, uint32_t *distance_cmm, uint32_t *angle_mdeg)
{
    if (command == NULL || evidence == NULL || distance_cmm == NULL || angle_mdeg == NULL ||
        s_rcfg_bound == 0u || !evidence->valid ||
        command->controller_epoch == 0u || command->run.epoch == 0u ||
        command->run.operation_id == 0u || command->command_id == 0u ||
        command->config_version != s_rcfg.config_version ||
        command->machine_id != s_rcfg.machine_id ||
        evidence->config_version != s_rcfg.config_version) {
        return false;
    }
    float request_omega = 0.0f;
    if (s_ractive != 0u) {
        if (!route_cmd_eq(command, &s_rreq.command) || s_rwork != MOTION_ROUTE_TURN) {
            return false;
        }
        request_omega = fabsf(s_rctx.tu.w_cmd);      /* 原角请求 = 当前控制拍角命令 */
        if (!isfinite(request_omega)) { return false; }
    } else if (MotionRoute_OtherOwnerActive() != 0u ||
               Motion_GetOpState() == MOTION_OP_IN_FLIGHT) {
        return false;
    }
    return MotionRoute_TurnStopPreviewCore(request_omega, evidence,
                                            distance_cmm, angle_mdeg);
}

/* 机器原生参数 → 上下文（RunBlocking 的阻塞包装路径）。 */
static void route_fill_params(uint8_t kind, float p0, float p1, float p2)
{
    switch (kind) {
    case MOTION_ROUTE_STRAIGHT:
        s_rctx.st.dist_mm = p0;  s_rctx.st.vel_mm_s = p1;
        break;
    case MOTION_ROUTE_LATERAL:
        s_rctx.la.dist_mm = p0;  s_rctx.la.vel_mm_s = p1;
        break;
    case MOTION_ROUTE_TURN:
        s_rctx.tu.delta_deg = p0;
        break;
    case MOTION_ROUTE_MTURN:
        s_rctx.mt.fwd_mm = p0;  s_rctx.mt.yaw_delta_deg = p1;  s_rctx.mt.vel_mm_s = p2;
        break;
    default:
        break;
    }
}

/* 契约请求字段 → 机器上下文（Route 的 Begin 路径；字段各归各位，不共用位置参数）。 */
static void route_fill_req(uint8_t kind, const MotionRouteRequest_t *req)
{
    switch (kind) {
    case MOTION_ROUTE_STRAIGHT:
        s_rctx.st.dist_mm = req->distance_mm;  s_rctx.st.vel_mm_s = req->speed_mm_s;
        break;
    case MOTION_ROUTE_LATERAL:
        s_rctx.la.dist_mm = req->distance_mm;  s_rctx.la.vel_mm_s = req->speed_mm_s;
        break;
    case MOTION_ROUTE_TURN:
        s_rctx.tu.delta_deg = req->angle_deg;
        break;
    case MOTION_ROUTE_MTURN:
        s_rctx.mt.fwd_mm = req->distance_mm;
        s_rctx.mt.yaw_delta_deg = req->angle_deg;
        s_rctx.mt.vel_mm_s = req->speed_mm_s;
        break;
    default:
        break;
    }
}

Dbg05Receipt_t Motion_RouteBegin(const MotionRouteRequest_t *req)
{
    s_rerror = DBG05_E_NONE;
    if (req == NULL || req->command.command_id == 0u ||
        req->kind <= MOTION_ROUTE_NONE || req->kind > MOTION_ROUTE_MTURN ||
        !isfinite(req->distance_mm) || !isfinite(req->lateral_mm) ||
        !isfinite(req->angle_deg) || !isfinite(req->speed_mm_s)) {
        s_rerror = DBG05_E_ARGUMENT;
        return DBG05_REJECTED;
    }
    if (s_rcfg_bound == 0u) {
        s_rerror = DBG05_E_MODE;
        return DBG05_REJECTED;
    }
    if (req->command.config_version != s_rcfg.config_version ||
        req->profile_id != s_rcfg.profile_id) {
        s_rerror = DBG05_E_CONFIG;
        return DBG05_REJECTED;
    }
    if ((s_rcfg.allowed_kind_mask & (uint8_t)(1u << ((uint8_t)req->kind - 1u))) == 0u) {
        s_rerror = DBG05_E_RANGE;                 /* 未绑定/未允许的 kind 拒绝 */
        return DBG05_REJECTED;
    }
    if (req->kind != MOTION_ROUTE_TURN) {
        if (req->speed_mm_s <= 0.0f) { s_rerror = DBG05_E_ARGUMENT; return DBG05_REJECTED; }
        if (req->speed_mm_s > s_rcfg.max_speed_mm_s) { s_rerror = DBG05_E_RANGE; return DBG05_REJECTED; }
    } else {
        if (req->speed_mm_s != 0.0f) { s_rerror = DBG05_E_ARGUMENT; return DBG05_REJECTED; }
    }
    if (req->kind == MOTION_ROUTE_TURN || req->kind == MOTION_ROUTE_MTURN) {
        if (fabsf(req->angle_deg) > s_rcfg.max_angle_deg) { s_rerror = DBG05_E_RANGE; return DBG05_REJECTED; }
    }
    if (req->kind == MOTION_ROUTE_STRAIGHT || req->kind == MOTION_ROUTE_LATERAL ||
        req->kind == MOTION_ROUTE_MTURN) {
        if (fabsf(req->distance_mm) > s_rcfg.max_distance_mm) { s_rerror = DBG05_E_RANGE; return DBG05_REJECTED; }
    }
    if (req->kind == MOTION_ROUTE_MOVE) {
        const float len = MotionGeom_MoveLen(req->distance_mm, req->lateral_mm);
        if (!isfinite(len) || len <= 0.0f ||
            fabsf(req->distance_mm) > s_rcfg.max_distance_mm ||
            fabsf(req->lateral_mm) > s_rcfg.max_distance_mm ||
            len > s_rcfg.max_distance_mm) {
            s_rerror = DBG05_E_RANGE;
            return DBG05_REJECTED;
        }
    }
    if (MotionRoute_OtherOwnerActive() != 0u ||
        Motion_GetOpState() == MOTION_OP_IN_FLIGHT ||
        s_ractive != 0u) {
        s_rerror = DBG05_E_BUSY;
        return DBG05_BUSY;
    }
    {
        const uint32_t remaining = req->deadline_ms - BSP_Time_GetMs();
        if (remaining == 0u || remaining >= 0x80000000u) {
            s_rerror = DBG05_E_ARGUMENT;
            return DBG05_REJECTED;
        }
        if (remaining > s_rcfg.max_duration_ms) {
            s_rerror = DBG05_E_RANGE;
            return DBG05_REJECTED;
        }
    }

    s_rreq = *req;
    s_rspeed_cap = 0.0f;
    s_rstarted = 0u;
    s_rhas_deadline = 1u;
    s_rerror = DBG05_E_NONE;
    if (req->kind == MOTION_ROUTE_MOVE) {
        const MotionLocalRequest_t lreq = {
            .command_id = req->command.command_id,
            .fwd_mm = req->distance_mm,
            .lat_mm = req->lateral_mm,
            .vel_mm_s = req->speed_mm_s,
            .deadline_ms = req->deadline_ms,
            .limits_version = req->profile_id,   /* 档位版本经 FreezeLocalLimits 校验 */
        };
        const MotionLocalReceipt_t r = Motion_LocalBegin(&lreq);
        if (r == MOTION_LOCAL_QUEUED) {
            s_ractive = 1u;
            s_rwork = MOTION_ROUTE_MOVE;
            s_rgen = Motion_GetOpGeneration();
            return DBG05_QUEUED;
        }
        s_rerror = (r == MOTION_LOCAL_BUSY) ? DBG05_E_BUSY : DBG05_E_ARGUMENT;
        return route_map_local_receipt(r);
    }

    memset(&s_rctx, 0, sizeof(s_rctx));
    route_fill_req((uint8_t)req->kind, req);
    MotionRoute_OpBegin();                  /* 操作代次仍由统一入口分配 */
    s_rgen = Motion_GetOpGeneration();
    {
        MotionRouteHead_t *h = route_head((uint8_t)req->kind, &s_rctx);
        h->operation_generation = s_rgen;
        h->phase = MOTION_ROUTE_PRECHECK;
        h->active = 1u;
    }
    s_ractive = 1u;
    s_rwork = (uint8_t)req->kind;
    return DBG05_QUEUED;
}

Dbg05Receipt_t Motion_RouteCancel(const Dbg05Command_t *command)
{
    if (s_ractive == 0u) {
        s_rerror = DBG05_E_CONTEXT;
        return DBG05_REJECTED;
    }
    if (!route_cmd_eq(command, &s_rreq.command)) {
        s_rerror = DBG05_E_ARGUMENT;
        return DBG05_REJECTED;
    }
    if (s_rwork == MOTION_ROUTE_MOVE) {
        return route_map_local_receipt(Motion_LocalCancel(command->command_id));
    }
    /* 先置独立停止请求；下一次 Tick 把机器送进停车核（HALT/DRAIN/SETTLE）。 */
    {
        MotionRouteHead_t *h = route_head(s_rwork, &s_rctx);
        if (h != (MotionRouteHead_t *)0 && h->active != 0u) { h->cancel = 1u; }
    }
    return (s_rstarted != 0u) ? DBG05_RUNNING : DBG05_QUEUED;
}

static Dbg05Error_t route_map_motion_error(uint8_t canceled, MotionStatus_t res, bool failed)
{
    if (canceled != 0u)              { return DBG05_E_CANCELED; }
    if (!failed && res == MOTION_OK) { return DBG05_E_NONE; }
    if (res == MOTION_PARAM)         { return DBG05_E_ARGUMENT; }
    if (res == MOTION_TIMEOUT)       { return DBG05_E_TIMEOUT; }
    return DBG05_E_MOTION;
}

void Motion_RouteTick(uint32_t now_ms)
{
    if (s_ractive == 0u) { return; }
    if (s_rwork == MOTION_ROUTE_MOVE) {
        s_rstarted = 1u;  /* MOVE 终局同其他 kind 保留可读回执，不回落 IDLE。 */
        Motion_LocalTick(now_ms);
        {
            MotionLocalSnapshot_t ls;
            if (Motion_LocalGetSnapshot(&ls)) {
                const Dbg05Receipt_t r = route_map_local_receipt(ls.receipt);
                /* Local 首错立即可读；停车未结算仍由本 owner 持续 Tick。 */
                if ((r == DBG05_DONE || r == DBG05_FAILED) && !ls.stop_pending &&
                    Motion_GetOpState() != MOTION_OP_IN_FLIGHT) {
                    s_ractive = 0u;
                    s_rerror = route_map_motion_error(0u, ls.result, r == DBG05_FAILED);
                }
            }
        }
        return;
    }
    {
        MotionRouteHead_t *h = route_head(s_rwork, &s_rctx);
        if (h == (MotionRouteHead_t *)0) { s_ractive = 0u; return; }
        /* 与 Motion_LocalTick 同口径：当前 owner 使用 BSP 同钟，拒绝未来戳
         * （含跨时基相位护栏，见 motion.h MOTION_NOW_AHEAD_GUARD_MS）。 */
        if ((int32_t)(now_ms - BSP_Time_GetMs()) > MOTION_NOW_AHEAD_GUARD_MS) { h->cancel = 1u; }
        if (s_rhas_deadline != 0u &&
            (int32_t)(BSP_Time_GetMs() - s_rreq.deadline_ms) >= 0) { h->cancel = 1u; }
        if (Motion_GetOpGeneration() != h->operation_generation) { h->cancel = 1u; }
        /* 独立停止请求转停车核；停车序已开始（>= MR_STOP_BEGIN）则继续服务。 */
        if (h->cancel != 0u && h->step < MR_STOP_BEGIN && h->active != 0u) {
            route_request_stop(h);
        }
        if (h->wait_ms != 0u) {
            if ((uint32_t)(now_ms - h->wait_start) < h->wait_ms) {
                return;                     /* 早到 Tick：不执行、不补跑 */
            }
            h->wait_ms = 0u;
        }
        if (h->step == MR_CONTROL && h->control_last_ms != 0u &&
            (uint32_t)(BSP_Time_GetMs() - h->control_last_ms) > MOTION_ROUTE_CONTROL_OVERDUE_MS) {
            route_request_stop(h);          /* 逾期：不把长间隔当短 dt，直接走停车核 */
        }
        s_rwork = MotionRoute_KindAdvance(s_rwork, &s_rctx);
        h = route_head(s_rwork, &s_rctx);
        s_rstarted = 1u;
        if (h == (MotionRouteHead_t *)0) {
            s_ractive = 0u;
            return;
        }
        if (h->active == 0u) {
            s_ractive = 0u;
            (void)MotionRoute_OpEnd((MotionStatus_t)h->result);
            s_rerror = route_map_motion_error(h->cancel, (MotionStatus_t)h->result,
                                              h->result != (uint8_t)MOTION_OK);
        }
    }
}

bool Motion_RouteGetSnapshot(MotionRouteSnapshot_t *out)
{
    MotionRouteSnapshot_t s;
    if (out == NULL) { return false; }
    memset(&s, 0, sizeof(s));
    s.command = s_rreq.command;
    s.kind = s_rreq.kind;
    s.error = s_rerror;
    if (s_ractive != 0u) {
        if (s_rwork == MOTION_ROUTE_MOVE) {
            MotionLocalSnapshot_t ls;
            if (Motion_LocalGetSnapshot(&ls)) {
                s.phase = (MotionRoutePhase_t)ls.phase;   /* 契约相与 Local 枚举逐值同构 */
                s.receipt = route_map_local_receipt(ls.receipt);
                s.motion_generation = ls.operation_generation;
                s.sampled_ms = ls.sample_ms;
                s.feedback_valid = ls.sample_valid;
                s.stop_pending = ls.stop_pending;
                s.progress_mm = ls.progress_mm;
                s.progress_deg = 0.0f;
                *out = s;
                return true;
            }
            s.phase = MOTION_ROUTE_IDLE;
            s.receipt = DBG05_NONE;
            *out = s;
            return true;
        }
        {
            const MotionRouteHead_t *h = route_head(s_rwork, &s_rctx);
            if (h != (const MotionRouteHead_t *)0) {
                s.phase = (MotionRoutePhase_t)h->phase;
                s.receipt = (s_rstarted != 0u) ? DBG05_RUNNING : DBG05_QUEUED;
                s.motion_generation = h->operation_generation;
                s.sampled_ms = h->sample_ms;
                s.feedback_valid = (h->fb_valid != 0u);
                s.stop_pending = (h->step >= MR_STOP_BEGIN) || (h->cancel != 0u);
                s.progress_mm = h->progress_mm;
                s.progress_deg = h->progress_deg;
                *out = s;
                return true;
            }
        }
        s.phase = MOTION_ROUTE_IDLE;
        s.receipt = DBG05_NONE;
        *out = s;
        return true;
    }
    /* 终局/空闲快照：最后一次操作的 DONE/FAILED 保持可读，直到下一次 Begin。 */
    if (s_rcfg_bound != 0u && s_rstarted != 0u && s_rreq.kind >= MOTION_ROUTE_STRAIGHT) {
        if (s_rreq.kind == MOTION_ROUTE_MOVE) {
            MotionLocalSnapshot_t ls;
            if (Motion_LocalGetSnapshot(&ls)) {
                s.phase = (MotionRoutePhase_t)ls.phase;
                s.receipt = route_map_local_receipt(ls.receipt);
                s.motion_generation = ls.operation_generation;
                s.sampled_ms = ls.sample_ms;
                s.feedback_valid = ls.sample_valid;
                s.stop_pending = ls.stop_pending;
                s.progress_mm = ls.progress_mm;
                s.progress_deg = 0.0f;
                *out = s;
                return true;
            }
        } else {
            const MotionRouteHead_t *h = route_head(s_rwork, &s_rctx);
            if (h != (const MotionRouteHead_t *)0) {
                s.phase = (MotionRoutePhase_t)h->phase;
                s.receipt = (h->result == (uint8_t)MOTION_OK) ? DBG05_DONE : DBG05_FAILED;
                s.motion_generation = h->operation_generation;
                s.sampled_ms = h->sample_ms;
                s.feedback_valid = (h->fb_valid != 0u);
                s.progress_mm = h->progress_mm;
                s.progress_deg = h->progress_deg;
                *out = s;
                return true;
            }
        }
    }
    s.phase = MOTION_ROUTE_IDLE;
    s.receipt = DBG05_NONE;
    *out = s;
    return true;
}

MotionStatus_t MotionRoute_RunBlocking(uint8_t kind, float p0, float p1, float p2)
{
    uint8_t work = kind;
    s_rspeed_cap = 0.0f;
    memset(&s_rctx, 0, sizeof(s_rctx));
    route_fill_params(kind, p0, p1, p2);
    {
        MotionRouteHead_t *h = route_head(kind, &s_rctx);
        if (h == (MotionRouteHead_t *)0) { return MOTION_PARAM; }
        h->operation_generation = Motion_GetOpGeneration();
        h->phase = MOTION_ROUTE_PRECHECK;
        h->active = 1u;
    }
    for (;;) {
        MotionRouteHead_t *h;
        work = MotionRoute_KindAdvance(work, &s_rctx);
        h = route_head(work, &s_rctx);
        if (h == (MotionRouteHead_t *)0) { return MOTION_TIMEOUT; }
        if (h->active == 0u) { return (MotionStatus_t)h->result; }
        if (h->wait_ms != 0u) {
            const uint32_t elapsed = BSP_Time_GetMs() - h->wait_start;
            if (elapsed < h->wait_ms) { osDelay(h->wait_ms - elapsed); }
        }
    }
}
