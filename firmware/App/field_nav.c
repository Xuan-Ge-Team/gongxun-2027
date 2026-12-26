/**
 * @file field_nav.c
 * @brief A_FIELD_LIGHT 轻量化位姿估计 + 折线拐点/固定路线非阻塞执行器实现
 */
#include "field_nav.h"
#include "field_params.h"
#include "field_link.h"
#include "odometry.h"
#include "hwt101.h"
#include "dbg_print.h"
#include <math.h>
#include <string.h>

#define FNAV_PI              3.14159265358979f
#define FNAV_PROFILE_ID      1u
#define FNAV_WP_ARRIVE_MM    18.0f
#define FNAV_WP_PASS_MM      42.0f
#define FNAV_YAW_ARRIVE_DEG  2.5f
#define FNAV_MAX_FIXED_LEGS  12u

typedef enum {
    FNAV_MODE_NONE = 0,
    FNAV_MODE_FIXED,
    FNAV_MODE_LIDAR,
} FieldNavMode_t;

static struct {
    FieldPose_t     pose;
    float           yaw_bias_deg;    /* 场地系 yaw = wrap(yaw_bias + HWT_GetYawDeg) */
    bool            use_lidar;
    bool            map_locked;      /* false=赛前/补扫建图开放；true=补扫后锁定地图 */

    /* 里程计跨批增量跟踪（不因单帧缺轮或阻塞步长 >半圈 丢位移） */
    uint32_t        last_odom_gen;
    float           last_total_mm[4];
    bool            have_total;

    /* 当前导航任务状态 */
    FieldNavState_t state;
    FieldNavMode_t  mode;
    uint8_t         req_id;
    uint32_t        cmd_seq;
    Dbg05Command_t  active_cmd;
    bool            seg_active;
    bool            seg_cancelling;
    uint32_t        seg_t0_ms;

    /* 固定腿模式 */
    FieldLeg_t      fixed_legs[FNAV_MAX_FIXED_LEGS];
    uint8_t         fixed_count;
    uint8_t         fixed_idx;
    bool            fixed_started;
    uint32_t        fixed_start_t0_ms;
    float           fixed_orig_x_mm;   /* 段发起时的起点位姿（用于判车是否已移动，防半途重放整张固定表） */
    float           fixed_orig_y_mm;
    float           fixed_orig_yaw_deg;
    float           end_x_mm;
    float           end_y_mm;
    float           end_yaw_deg;

    /* 雷达折线模式 */
    float           goal_x_mm;
    float           goal_y_mm;
    float           goal_yaw_deg;
    FieldNavWaypoints_t active_plan;
    uint8_t         wp_idx;
    bool            plan_loaded;
    bool            final_turn_done;
    uint32_t        wait_plan_t0_ms;
    uint32_t        last_warn_ms;
    bool            out_of_bounds;
    uint32_t        last_rej_ms;
    uint8_t         plan_retry_cnt; /* 本轮 StartGoTo 内规划超时重试次数（比赛构建最多原地重试1次，不盲走固定路线） */
} s_nav;

/* fm=spd 现场可调的导航直行速度（mm/s）。 */
static float s_nav_speed = FIELD_MOTION_NAV_SPEED_MM_S;
float FieldNav_Speed(void) { return s_nav_speed; }
bool FieldNav_SetSpeed(float v)
{
    if (!(v >= FIELD_NAV_SPEED_MIN_MM_S && v <= FIELD_NAV_SPEED_MAX_MM_S)) { return false; }
    s_nav_speed = v;
    return true;
}

/* fm=wmax 现场可调的转向角速度上限（rad/s）。 */
static float s_turn_wmax = FIELD_MOTION_TURN_WMAX_RAD_S;
static float s_turn_kp   = FIELD_MOTION_TURN_KP;
static float s_omega_kd  = FIELD_MOTION_OMEGA_KD;
bool FieldNav_SetTurnWMax(float v)
{
    if (!(v >= FIELD_TURN_WMAX_MIN_RAD_S && v <= FIELD_TURN_WMAX_MAX_RAD_S)) { return false; }
    Motion_SetTurnWMax(v);
    s_turn_wmax = v;
    return true;
}
float FieldNav_TurnWMax(void) { return s_turn_wmax; }
bool FieldNav_SetTurnPd(float kp, float kd)
{
    if (!(kp >= 0.02f && kp <= 0.15f && kd >= 0.0f && kd <= 0.20f)) { return false; }
    Motion_SetTurnKp(kp);
    Motion_SetOmegaKd(kd);
    s_turn_kp  = kp;
    s_omega_kd = kd;
    return true;
}
float FieldNav_TurnKp(void)  { return s_turn_kp; }
float FieldNav_OmegaKd(void) { return s_omega_kd; }

/* 底盘直行的航向基准 = 走廊标准角（场地系）− 陀螺仪偏置，换到 IMU 系再交给运动内核。 */
void FieldNav_LockCorridorYaw(float std_yaw_deg)
{
    Motion_FieldSyncYawRef(std_yaw_deg - s_nav.yaw_bias_deg);
}

static const MotionRouteConfig_t s_route_cfg = {
    .valid             = true,
    .profile_id        = FNAV_PROFILE_ID,
    .config_version    = 1u,
    .machine_id        = 1u,
    .allowed_kind_mask = (uint8_t)((1u << (MOTION_ROUTE_STRAIGHT - 1u)) |
                                   (1u << (MOTION_ROUTE_LATERAL - 1u))  |
                                   (1u << (MOTION_ROUTE_TURN - 1u))     |
                                   (1u << (MOTION_ROUTE_MOVE - 1u))     |
                                   (1u << (MOTION_ROUTE_MTURN - 1u))),
    .max_distance_mm   = 2500.0f,
    .max_angle_deg     = 180.0f,
    .max_speed_mm_s    = FIELD_NAV_SPEED_MAX_MM_S,  /* 路线校验速度上限与 fm=spd 同步 */
    .max_duration_ms   = 60000u,
};

static float wrap_deg(float deg)
{
    while (deg >= 180.0f) { deg -= 360.0f; }
    while (deg < -180.0f) { deg += 360.0f; }
    return deg;
}

static void publish_pose_goal(void)
{
    FieldNavPoseGoal_t pg;
    pg.x_mm       = (int32_t)lroundf(s_nav.pose.x_mm);
    pg.y_mm       = (int32_t)lroundf(s_nav.pose.y_mm);
    pg.yaw_cdeg   = (int16_t)lroundf(s_nav.pose.yaw_deg * 100.0f);
    pg.goal_x_mm  = (int32_t)lroundf(s_nav.goal_x_mm);
    pg.goal_y_mm  = (int32_t)lroundf(s_nav.goal_y_mm);
    pg.req_id     = s_nav.req_id;
    /* bit0=nav_active(规划跟随中), bit1=map_locked(补扫后锁定障碍图，仅保留赛前+补扫障碍) */
    uint8_t flags = (s_nav.state == FNAV_RUNNING && s_nav.mode == FNAV_MODE_LIDAR) ? 1u : 0u;
    if (s_nav.map_locked) { flags |= 2u; }
    pg.nav_active = flags;
    FieldLink_PublishPoseGoal(&pg);
}

/* 轻量化位姿融合：消费跨 Reset 连续四轮累计弧长 + HWT101 航向；缺轮拍保留基准于下拍合并积分，绝不丢位移或半圈折返 */
static void update_pose(void)
{
    if (HWT_IsValid() && HWT_GetYawAgeMs() <= HWT_YAW_STALE_MS) {
        s_nav.pose.yaw_deg = wrap_deg(s_nav.yaw_bias_deg + HWT_GetYawDeg());
    }

    OdomRawCapture_t cap;
    (void)Odom_CaptureRaw(&cap);
    float tot[4];
    uint32_t gen = 0u;
    if (!Odom_GetTotalWheelMm(tot, &gen) || gen == 0u || gen == s_nav.last_odom_gen) {
        return;
    }
    s_nav.last_odom_gen = gen;

    if (cap.ok_mask != 0x0Fu) {
        /* 缺轮拍不改写 last_total_mm，下一拍读齐后把跳过期间两拍以上的真实位移一并积分 */
        return;
    }

    if (!s_nav.have_total) {
        memcpy(s_nav.last_total_mm, tot, sizeof(s_nav.last_total_mm));
        s_nav.have_total = true;
        return;
    }

    float ds[4];
    for (uint8_t i = 0u; i < 4u; i++) {
        ds[i] = tot[i] - s_nav.last_total_mm[i];
        if (!isfinite(ds[i]) || fabsf(ds[i]) > 600.0f) { return; }
    }
    memcpy(s_nav.last_total_mm, tot, sizeof(s_nav.last_total_mm));

    /* 与 odometry.c s_lat_w = {-1, +1, +1, -1} 同口径 */
    const float dfwd = 0.25f * (ds[0] + ds[1] + ds[2] + ds[3]);
    const float dlat = 0.25f * (-ds[0] + ds[1] + ds[2] - ds[3]);
    const float rad  = s_nav.pose.yaw_deg * (FNAV_PI / 180.0f);
    const float c = cosf(rad), s = sinf(rad);
    s_nav.pose.x_mm += dfwd * c - dlat * s;
    s_nav.pose.y_mm += dfwd * s + dlat * c;
    /* 物理转盘底座 (970..1430, y>2070) 为不可穿越实体，对弧顶靠轮打滑的假北移即时钳住 */
    if (s_nav.pose.x_mm >= 970.0f && s_nav.pose.x_mm <= 1430.0f && s_nav.pose.y_mm > 2060.0f) {
        s_nav.pose.y_mm = 2060.0f;
    }
}

void FieldNav_ClampPoseAtRaw(void)
{
    if (s_nav.pose.y_mm > 1750.0f) {
        if (s_nav.pose.y_mm > 2055.0f) { s_nav.pose.y_mm = 2055.0f; }
        if (s_nav.pose.y_mm < 1930.0f) { s_nav.pose.y_mm = 1930.0f; }
        if (s_nav.pose.x_mm > 1340.0f) { s_nav.pose.x_mm = 1340.0f; }
        if (s_nav.pose.x_mm < 1060.0f) { s_nav.pose.x_mm = 1060.0f; }
        publish_pose_goal();
    }
}

void FieldNav_ReanchorStation(float true_x_mm, float true_y_mm)
{
    const long dx = (long)lroundf(true_x_mm - s_nav.pose.x_mm);
    const long dy = (long)lroundf(true_y_mm - s_nav.pose.y_mm);
    if (dx > 50 || dx < -50 || dy > 50 || dy < -50) {
        Dbg_Printf("[FNAV] WARN anchor jump (%ld,%ld) > 50mm\r\n", dx, dy);
    }
    s_nav.pose.x_mm = true_x_mm;
    s_nav.pose.y_mm = true_y_mm;
    s_nav.out_of_bounds = false;
    publish_pose_goal();
    Dbg_Printf("[FNAV] anchor (%d,%d) err=(%d,%d)\r\n",
               (int)lroundf(true_x_mm), (int)lroundf(true_y_mm), (int)dx, (int)dy);
}

static bool begin_motion_leg(const FieldLeg_t *leg, uint32_t now_ms)
{
    if (leg->kind == MOTION_ROUTE_STRAIGHT || leg->kind == MOTION_ROUTE_LATERAL ||
        leg->kind == MOTION_ROUTE_MOVE || leg->kind == MOTION_ROUTE_MTURN) {
        const float rad = s_nav.pose.yaw_deg * (FNAV_PI / 180.0f);
        const float c = cosf(rad), s = sinf(rad);
        const float px = s_nav.pose.x_mm + leg->dist_mm * c - leg->lat_mm * s;
        const float py = s_nav.pose.y_mm + leg->dist_mm * s + leg->lat_mm * c;
        if (px < FIELD_ARENA_OOB_MIN_MM || px > FIELD_ARENA_OOB_MAX_MM ||
            py < FIELD_ARENA_OOB_MIN_MM || py > FIELD_ARENA_OOB_MAX_MM) {
            Dbg_Printf("[FNAV] OOB block (%ld,%ld)->(%ld,%ld)\r\n",
                       (long)lroundf(s_nav.pose.x_mm), (long)lroundf(s_nav.pose.y_mm),
                       (long)lroundf(px), (long)lroundf(py));
            s_nav.out_of_bounds = true;
            return false;
        }
    }

    MotionRouteRequest_t req;
    memset(&req, 0, sizeof(req));
    s_nav.cmd_seq++;
    if (s_nav.cmd_seq == 0u) { s_nav.cmd_seq = 1u; }
    req.command.controller_epoch = 1u;
    req.command.run.epoch        = 1u;
    req.command.run.operation_id = 1u;
    req.command.command_id       = s_nav.cmd_seq;
    req.command.config_version   = 1u;
    req.command.machine_id       = 1u;
    req.kind        = leg->kind;
    req.distance_mm = leg->dist_mm;
    req.lateral_mm  = leg->lat_mm;
    req.angle_deg   = leg->angle_deg;
    req.speed_mm_s  = leg->speed_mm_s;
    req.profile_id  = FNAV_PROFILE_ID;
    req.deadline_ms = now_ms + FIELD_LEG_TIMEOUT_MS;

    Dbg05Receipt_t rc = Motion_RouteBegin(&req);
    if (rc != DBG05_QUEUED && rc != DBG05_RUNNING) {
        if (s_nav.last_rej_ms == 0u || (uint32_t)(now_ms - s_nav.last_rej_ms) >= 500u) {
            s_nav.last_rej_ms = (now_ms != 0u) ? now_ms : 1u;
            Dbg_Printf("[FNAV] rej rc=%u k=%u d=%ld l=%ld v=%ld\r\n",
                       (unsigned)rc, (unsigned)leg->kind,
                       (long)lroundf(leg->dist_mm), (long)lroundf(leg->lat_mm),
                       (long)lroundf(leg->speed_mm_s));
        }
        return false;
    }
    s_nav.active_cmd     = req.command;
    s_nav.seg_active     = true;
    s_nav.seg_cancelling = false;
    s_nav.seg_t0_ms      = now_ms;
    return true;
}

void FieldNav_Init(void)
{
    memset(&s_nav, 0, sizeof(s_nav));
    s_nav.use_lidar = (FIELD_DEFAULT_USE_LIDAR_NAV != 0u);
    /* 采用闭环减速停机（关闭开环长柔停）；正常段尾 settle=0，取消段间停稳死等。 */
    Motion_SetTurnWMax(s_turn_wmax);
    Motion_SetTurnKp(s_turn_kp);
    Motion_SetOmegaKd(s_omega_kd);
    Motion_SetTurnLead(FIELD_MOTION_TURN_LEAD_DEG);
    Motion_SetCoastK(FIELD_MOTION_COAST_K);
    Motion_SetTurnAlpha(FIELD_MOTION_TURN_ALPHA_RAD_S2);
    Motion_SetOmegaJerk(FIELD_MOTION_TURN_JERK_RAD_S3);
    Motion_SetVelJerk(FIELD_MOTION_VEL_JERK_MM_S3);
    Motion_SetSettleMs(FIELD_MOTION_SETTLE_MS);
    (void)Motion_RouteBindConfig(&s_route_cfg);
    FieldNav_SetPose((float)FIELD_NORTH_START_X_MM, (float)FIELD_NORTH_START_Y_MM,
                     (float)FIELD_NORTH_START_YAW_DEG);
}

void FieldNav_SetPose(float x_mm, float y_mm, float yaw_deg)
{
    s_nav.pose.x_mm    = x_mm;
    s_nav.pose.y_mm    = y_mm;
    s_nav.pose.yaw_deg = wrap_deg(yaw_deg);
    float imu_yaw = (HWT_IsValid()) ? HWT_GetYawDeg() : 0.0f;
    s_nav.yaw_bias_deg = wrap_deg(yaw_deg - imu_yaw);
    if (HWT_IsValid()) {
        Motion_FieldSyncYawRef(imu_yaw);
    }
    s_nav.have_total    = false;
    s_nav.out_of_bounds = false;
    publish_pose_goal();
}

void FieldNav_GetPose(FieldPose_t *out)
{
    if (out != NULL) { *out = s_nav.pose; }
}

void FieldNav_SetUseLidar(bool enable)  { s_nav.use_lidar = enable; }
bool FieldNav_GetUseLidar(void)         { return s_nav.use_lidar; }
void FieldNav_SetMapLocked(bool locked) { s_nav.map_locked = locked; publish_pose_goal(); }
bool FieldNav_GetMapLocked(void)        { return s_nav.map_locked; }

static bool seg_crosses_island_or_tt(float x0, float y0, float x1, float y1)
{
    /* 四黄岛、转盘核心、白色作业台面条（暂存 x0..150,y910..1490；粗加工 x910..1490,y0..150）外扩 140mm */
    static const float boxes[7][4] = {
        { 410.0f, 1260.0f, 1140.0f, 1990.0f },
        {1260.0f, 1260.0f, 1990.0f, 1990.0f },
        { 410.0f,  410.0f, 1140.0f, 1140.0f },
        {1260.0f,  410.0f, 1990.0f, 1140.0f },
        { 885.0f, 2065.0f, 1515.0f, 2400.0f },
        {   0.0f,  770.0f,  290.0f, 1630.0f },
        { 770.0f,    0.0f, 1630.0f,  290.0f },
    };
    for (int k = 0; k <= 24; k++) {
        const float t = (float)k / 24.0f;
        const float px = x0 + (x1 - x0) * t;
        const float py = y0 + (y1 - y0) * t;
        for (int b = 0; b < 7; b++) {
            if (px > boxes[b][0] && px < boxes[b][2] && py > boxes[b][1] && py < boxes[b][3]) {
                return true;
            }
        }
    }
    return false;
}

static void append_ortho_segment(float *vx, float *vy, float *vyaw,
                                 float tx, float ty, float next_x, float next_y,
                                 float goal_yaw_deg, bool is_last,
                                 FieldLeg_t out[FNAV_MAX_FIXED_LEGS], uint8_t *n)
{
    const float dx = tx - *vx;
    const float dy = ty - *vy;
    const float dist = hypotf(dx, dy);
    if (dist < FNAV_WP_ARRIVE_MM || *n >= FNAV_MAX_FIXED_LEGS) { return; }

    const float tgt_yaw = atan2f(dy, dx) * (180.0f / FNAV_PI);
    const float dyaw_fwd = wrap_deg(tgt_yaw - *vyaw);
    const float dyaw_rev = wrap_deg(tgt_yaw + 180.0f - *vyaw);
    bool reverse = fabsf(dyaw_rev) < fabsf(dyaw_fwd);
    if (is_last && fabsf(goal_yaw_deg) <= 360.0f) {
        const float cost_fwd = fabsf(dyaw_fwd) + fabsf(wrap_deg(goal_yaw_deg - tgt_yaw));
        const float cost_rev = fabsf(dyaw_rev) + fabsf(wrap_deg(goal_yaw_deg - (tgt_yaw + 180.0f)));
        reverse = (cost_rev + 5.0f < cost_fwd);
    } else if (!is_last && hypotf(next_x - tx, next_y - ty) >= FNAV_WP_ARRIVE_MM) {
        const float nyaw = atan2f(next_y - ty, next_x - tx) * (180.0f / FNAV_PI);
        const float nf = fminf(fabsf(wrap_deg(nyaw - tgt_yaw)),
                               fabsf(wrap_deg(nyaw + 180.0f - tgt_yaw)));
        const float nr = fminf(fabsf(wrap_deg(nyaw - (tgt_yaw + 180.0f))),
                               fabsf(wrap_deg(nyaw + 180.0f - (tgt_yaw + 180.0f))));
        reverse = (fabsf(dyaw_rev) + nr + 5.0f < fabsf(dyaw_fwd) + nf);
    }
    const float dyaw = reverse ? dyaw_rev : dyaw_fwd;
    if (fabsf(dyaw) >= FNAV_YAW_ARRIVE_DEG && *n + 1u < FNAV_MAX_FIXED_LEGS) {
        out[(*n)++] = (FieldLeg_t){ MOTION_ROUTE_TURN, 0.0f, 0.0f, dyaw, 0.0f };
        *vyaw = wrap_deg(*vyaw + dyaw);
    }
    if (*n < FNAV_MAX_FIXED_LEGS) {
        out[(*n)++] = (FieldLeg_t){ MOTION_ROUTE_STRAIGHT, reverse ? -dist : dist,
                                    0.0f, 0.0f, FieldNav_Speed() };
        *vx = tx;
        *vy = ty;
    }
}

static uint8_t build_safe_fallback_legs(float goal_x_mm, float goal_y_mm, float goal_yaw_deg,
                                        FieldLeg_t out[FNAV_MAX_FIXED_LEGS])
{
    float pts[6][2];
    uint8_t pt_n = 0u;
    const float sx = s_nav.pose.x_mm;
    const float sy = s_nav.pose.y_mm;

    /* 只走横平竖直：先竖后横 / 先横后竖两种 L 形，都不通再经中央十字；严禁两点直达斜行 */
    if (!seg_crosses_island_or_tt(sx, sy, sx, goal_y_mm) &&
        !seg_crosses_island_or_tt(sx, goal_y_mm, goal_x_mm, goal_y_mm)) {
        pts[pt_n][0] = sx;        pts[pt_n][1] = goal_y_mm; pt_n++;
        pts[pt_n][0] = goal_x_mm; pts[pt_n][1] = goal_y_mm; pt_n++;
    } else if (!seg_crosses_island_or_tt(sx, sy, goal_x_mm, sy) &&
               !seg_crosses_island_or_tt(goal_x_mm, sy, goal_x_mm, goal_y_mm)) {
        pts[pt_n][0] = goal_x_mm; pts[pt_n][1] = sy;        pt_n++;
        pts[pt_n][0] = goal_x_mm; pts[pt_n][1] = goal_y_mm; pt_n++;
    } else {
        /* 经中央十字车道 (1200, 1200) 正交绕行，严禁斜穿黄岛或转盘 */
        if (!seg_crosses_island_or_tt(sx, sy, sx, 1200.0f)) {
            pts[pt_n][0] = sx; pts[pt_n][1] = 1200.0f; pt_n++;
        } else if (!seg_crosses_island_or_tt(sx, sy, 1200.0f, sy) &&
                   !seg_crosses_island_or_tt(1200.0f, sy, 1200.0f, 1200.0f)) {
            /* 横到 (1200,sy) 后还要竖走到 (1200,1200)，这一腿也须不穿框，否则起点在转盘以北会直穿转盘；(sx,1200) 入口横走沿 y=1200 空档，天然不穿 */
            pts[pt_n][0] = 1200.0f; pts[pt_n][1] = sy; pt_n++;
        } else {
            const float ox = (sx >= 1200.0f) ? 2063.0f : 337.0f;
            pts[pt_n][0] = ox; pts[pt_n][1] = sy;      pt_n++;
            pts[pt_n][0] = ox; pts[pt_n][1] = 1200.0f; pt_n++;
        }
        pts[pt_n][0] = 1200.0f; pts[pt_n][1] = 1200.0f; pt_n++;
        if (!seg_crosses_island_or_tt(1200.0f, 1200.0f, 1200.0f, goal_y_mm) &&
            !seg_crosses_island_or_tt(1200.0f, goal_y_mm, goal_x_mm, goal_y_mm)) {
            pts[pt_n][0] = 1200.0f;   pts[pt_n][1] = goal_y_mm; pt_n++;
        } else if (!seg_crosses_island_or_tt(1200.0f, 1200.0f, goal_x_mm, 1200.0f) &&
                   !seg_crosses_island_or_tt(goal_x_mm, 1200.0f, goal_x_mm, goal_y_mm)) {
            pts[pt_n][0] = goal_x_mm; pts[pt_n][1] = 1200.0f;   pt_n++;
        } else {
            const float gx_lane = (goal_x_mm >= 1200.0f) ? 2063.0f : 337.0f;
            pts[pt_n][0] = gx_lane; pts[pt_n][1] = 1200.0f;   pt_n++;
            pts[pt_n][0] = gx_lane; pts[pt_n][1] = goal_y_mm; pt_n++;
        }
        pts[pt_n][0] = goal_x_mm; pts[pt_n][1] = goal_y_mm; pt_n++;
    }

    /* 吸附：拐点某轴距上一点不足 18mm 时贴到上一点（含终点，最多挪 <18mm），否则它会被 append_ortho_segment 跳过、下一段变成近斜行 */
    float rx = sx, ry = sy;
    for (uint8_t i = 0u; i < pt_n; i++) {
        if (fabsf(pts[i][0] - rx) < FNAV_WP_ARRIVE_MM) { pts[i][0] = rx; }
        if (fabsf(pts[i][1] - ry) < FNAV_WP_ARRIVE_MM) { pts[i][1] = ry; }
        rx = pts[i][0]; ry = pts[i][1];
    }
    uint8_t n = 0u;
    float vx = sx, vy = sy, vyaw = s_nav.pose.yaw_deg;
    for (uint8_t i = 0u; i < pt_n; i++) {
        const bool last = (i + 1u == pt_n);
        const float nx = last ? goal_x_mm : pts[i + 1u][0];
        const float ny = last ? goal_y_mm : pts[i + 1u][1];
        append_ortho_segment(&vx, &vy, &vyaw, pts[i][0], pts[i][1], nx, ny,
                             goal_yaw_deg, last, out, &n);
    }
    if (fabsf(goal_yaw_deg) <= 360.0f && n < FNAV_MAX_FIXED_LEGS) {
        const float dyaw = wrap_deg(goal_yaw_deg - vyaw);
        if (fabsf(dyaw) >= FNAV_YAW_ARRIVE_DEG) {
            out[n++] = (FieldLeg_t){ MOTION_ROUTE_TURN, 0.0f, 0.0f, dyaw, 0.0f };
        }
    }
    return n;
}

bool FieldNav_StartFixedLegs(const FieldLeg_t *legs, uint8_t count,
                             float end_x_mm, float end_y_mm, float end_yaw_deg,
                             uint32_t now_ms)
{
    if (legs == NULL || count == 0u || count > FNAV_MAX_FIXED_LEGS) { return false; }
    FieldNav_Abort();
    if (legs != s_nav.fixed_legs) {
        memcpy(s_nav.fixed_legs, legs, (size_t)count * sizeof(FieldLeg_t));
    }
    s_nav.fixed_count        = count;
    s_nav.fixed_idx          = 0u;
    s_nav.fixed_started      = false;
    s_nav.fixed_start_t0_ms  = now_ms;
    s_nav.fixed_orig_x_mm    = s_nav.pose.x_mm;
    s_nav.fixed_orig_y_mm    = s_nav.pose.y_mm;
    s_nav.fixed_orig_yaw_deg = s_nav.pose.yaw_deg;
    s_nav.end_x_mm           = end_x_mm;
    s_nav.end_y_mm           = end_y_mm;
    s_nav.end_yaw_deg        = (fabsf(end_yaw_deg) > 360.0f) ? FIELD_NAV_SKIP_YAW_DEG : wrap_deg(end_yaw_deg);
    s_nav.goal_x_mm          = end_x_mm;
    s_nav.goal_y_mm          = end_y_mm;
    s_nav.goal_yaw_deg       = s_nav.end_yaw_deg;
    s_nav.mode               = FNAV_MODE_FIXED;
    s_nav.state              = FNAV_RUNNING;
    s_nav.seg_active         = false;
    if (!Motion_RouteOwnerActive() && Motion_GetOpState() != MOTION_OP_IN_FLIGHT) {
        if (begin_motion_leg(&s_nav.fixed_legs[0], now_ms)) {
            s_nav.fixed_started = true;
        }
    }
    publish_pose_goal();
    return true;
}

bool FieldNav_RetryCurrent(uint32_t now_ms)
{
    if (s_nav.mode == FNAV_MODE_LIDAR) {
        if (s_nav.seg_active) {
            (void)Motion_RouteCancel(&s_nav.active_cmd);
        }
        s_nav.seg_active      = false;
        s_nav.seg_cancelling  = false;
        s_nav.req_id++;
        if (s_nav.req_id == 0u) { s_nav.req_id = 1u; }
        FieldLink_ClearWaypoints();
        memset(&s_nav.active_plan, 0, sizeof(s_nav.active_plan));
        s_nav.wp_idx          = 0u;
        s_nav.plan_loaded     = false;
        s_nav.final_turn_done = false;
        s_nav.wait_plan_t0_ms = now_ms;
        s_nav.last_warn_ms    = now_ms;
        s_nav.state           = FNAV_RUNNING;
        publish_pose_goal();
        Dbg_Printf("[FNAV] retry lidar req=%u\r\n", (unsigned)s_nav.req_id);
        return true;
    }
    if (s_nav.mode == FNAV_MODE_FIXED && s_nav.fixed_idx < s_nav.fixed_count) {
        if (s_nav.seg_active) {
            (void)Motion_RouteCancel(&s_nav.active_cmd);
        }
        s_nav.seg_active        = false;
        s_nav.seg_cancelling    = false;
        s_nav.fixed_started     = false;
        s_nav.fixed_start_t0_ms = now_ms;
        s_nav.state             = FNAV_RUNNING;
        publish_pose_goal();
        Dbg_Printf("[FNAV] retry fixed leg=%u/%u\r\n",
                   (unsigned)s_nav.fixed_idx, (unsigned)s_nav.fixed_count);
        return true;
    }
    return false;
}

bool FieldNav_FallbackToFixed(uint32_t now_ms)
{
    /* 仅车尚未明显离开本段起点（位置<=40mm 且航向<=10°）时才用整张固定路线；
       车一旦走过半途，必须按当前实时位姿构造 L 形正交+转向，绝不从半途重放全程腿表。 */
    const bool at_orig =
        hypotf(s_nav.pose.x_mm - s_nav.fixed_orig_x_mm, s_nav.pose.y_mm - s_nav.fixed_orig_y_mm) <= 40.0f &&
        fabsf(wrap_deg(s_nav.pose.yaw_deg - s_nav.fixed_orig_yaw_deg)) <= 10.0f;
    if (at_orig && s_nav.fixed_count > 0u && s_nav.fixed_count <= FNAV_MAX_FIXED_LEGS) {
        return FieldNav_StartFixedLegs(s_nav.fixed_legs, s_nav.fixed_count,
                                       s_nav.end_x_mm, s_nav.end_y_mm,
                                       s_nav.end_yaw_deg, now_ms);
    }
    FieldLeg_t direct[FNAV_MAX_FIXED_LEGS];
    uint8_t n = build_safe_fallback_legs(s_nav.goal_x_mm, s_nav.goal_y_mm, s_nav.goal_yaw_deg, direct);
    if (n == 0u) {
        FieldNav_Abort();
        s_nav.state = FNAV_DONE;
        publish_pose_goal();
        return true;
    }
    return FieldNav_StartFixedLegs(direct, n, s_nav.goal_x_mm, s_nav.goal_y_mm,
                                   s_nav.goal_yaw_deg, now_ms);
}

bool FieldNav_StartGoTo(float goal_x_mm, float goal_y_mm, float goal_yaw_deg,
                        const FieldLeg_t *fallback_legs, uint8_t fallback_count,
                        uint32_t now_ms)
{
    if (!s_nav.use_lidar) {
        if (fallback_legs != NULL && fallback_count > 0u) {
            return FieldNav_StartFixedLegs(fallback_legs, fallback_count,
                                           goal_x_mm, goal_y_mm, goal_yaw_deg, now_ms);
        }
        FieldLeg_t direct[FNAV_MAX_FIXED_LEGS];
        uint8_t n = build_safe_fallback_legs(goal_x_mm, goal_y_mm, goal_yaw_deg, direct);
        if (n == 0u) {
            s_nav.state = FNAV_DONE;
            return true;
        }
        return FieldNav_StartFixedLegs(direct, n, goal_x_mm, goal_y_mm, goal_yaw_deg, now_ms);
    }

    /* 雷达 3 步直连模式：发 0x50 请求拐点，同时保存固定路线备援与当前起点（规划超时 3s 或失败自动降级） */
    FieldNav_Abort();
    if (fallback_legs != NULL && fallback_count > 0u && fallback_count <= FNAV_MAX_FIXED_LEGS) {
        memcpy(s_nav.fixed_legs, fallback_legs, (size_t)fallback_count * sizeof(FieldLeg_t));
        s_nav.fixed_count = fallback_count;
    } else {
        s_nav.fixed_count = 0u;
    }
    const float yaw_tgt = (fabsf(goal_yaw_deg) > 360.0f) ? FIELD_NAV_SKIP_YAW_DEG : wrap_deg(goal_yaw_deg);
    s_nav.fixed_orig_x_mm    = s_nav.pose.x_mm;
    s_nav.fixed_orig_y_mm    = s_nav.pose.y_mm;
    s_nav.fixed_orig_yaw_deg = s_nav.pose.yaw_deg;
    s_nav.end_x_mm           = goal_x_mm;
    s_nav.end_y_mm           = goal_y_mm;
    s_nav.end_yaw_deg        = yaw_tgt;
    s_nav.req_id++;
    if (s_nav.req_id == 0u) { s_nav.req_id = 1u; }
    FieldLink_ClearWaypoints();
    memset(&s_nav.active_plan, 0, sizeof(s_nav.active_plan));
    s_nav.goal_x_mm       = goal_x_mm;
    s_nav.goal_y_mm       = goal_y_mm;
    s_nav.goal_yaw_deg    = yaw_tgt;
    s_nav.wp_idx          = 0u;
    s_nav.plan_loaded     = false;
    s_nav.final_turn_done = false;
    s_nav.plan_retry_cnt  = 0u;
    s_nav.wait_plan_t0_ms = now_ms;
    s_nav.last_warn_ms    = now_ms;
    s_nav.mode            = FNAV_MODE_LIDAR;
    s_nav.state           = FNAV_RUNNING;
    publish_pose_goal();
    Dbg_Printf("[FNAV] lidar req=%u goal=(%ld,%ld) yaw=%ld\r\n",
               (unsigned)s_nav.req_id, (long)lroundf(goal_x_mm),
               (long)lroundf(goal_y_mm), (long)lroundf(yaw_tgt));
    return true;
}

void FieldNav_Abort(void)
{
    if (s_nav.seg_active) {
        (void)Motion_RouteCancel(&s_nav.active_cmd);
    }
    s_nav.seg_active     = false;
    s_nav.seg_cancelling = false;
    s_nav.mode           = FNAV_MODE_NONE;
    s_nav.state          = FNAV_IDLE;
    publish_pose_goal();
}

static bool launch_next_lidar_leg(uint32_t now_ms)
{
    while (s_nav.wp_idx < s_nav.active_plan.wp_count) {
        float tx = (float)s_nav.active_plan.wp[s_nav.wp_idx].x_mm;
        float ty = (float)s_nav.active_plan.wp[s_nav.wp_idx].y_mm;
        float dx = tx - s_nav.pose.x_mm;
        float dy = ty - s_nav.pose.y_mm;
        float dist = hypotf(dx, dy);
        const bool is_last_wp = (uint8_t)(s_nav.wp_idx + 1u) >= s_nav.active_plan.wp_count;
        const float arrive_tol = is_last_wp ? FNAV_WP_ARRIVE_MM : FNAV_WP_PASS_MM;
        if (dist < arrive_tol) {
            s_nav.wp_idx++;
            continue;
        }
        if (dist > 180.0f) {
            /* 长过渡段 (>180mm) 先转头对准再纯直行（尽量走直线，禁长斜行）。
             * 末段按总转角（行进转向+到站转向）选正走/倒车，消除转盘前 180° 掉头。 */
            const float tgt_yaw = atan2f(dy, dx) * (180.0f / FNAV_PI);
            const float dyaw_fwd = wrap_deg(tgt_yaw - s_nav.pose.yaw_deg);
            const float dyaw_rev = wrap_deg(tgt_yaw + 180.0f - s_nav.pose.yaw_deg);
            const bool last_wp = (uint8_t)(s_nav.wp_idx + 1u) >= s_nav.active_plan.wp_count;
            bool reverse = fabsf(dyaw_rev) < fabsf(dyaw_fwd);
            if (last_wp && fabsf(s_nav.goal_yaw_deg) <= 360.0f) {
                const float cost_fwd = fabsf(dyaw_fwd) + fabsf(wrap_deg(s_nav.goal_yaw_deg - tgt_yaw));
                const float cost_rev = fabsf(dyaw_rev) + fabsf(wrap_deg(s_nav.goal_yaw_deg - (tgt_yaw + 180.0f)));
                reverse = (cost_rev + 5.0f < cost_fwd);
            } else if (!last_wp) {
                /* 全路径两步前瞻：把下一段方向（含末站 goal_yaw）一并计入总转角，消除进站前大掉头 */
                const float nx = (float)s_nav.active_plan.wp[s_nav.wp_idx + 1u].x_mm;
                const float ny = (float)s_nav.active_plan.wp[s_nav.wp_idx + 1u].y_mm;
                if (hypotf(nx - tx, ny - ty) > 60.0f) {
                    const float next_yaw = atan2f(ny - ty, nx - tx) * (180.0f / FNAV_PI);
                    const bool next_is_last = (uint8_t)(s_nav.wp_idx + 2u) >= s_nav.active_plan.wp_count;
                    float next_cost_fwd = 0.0f, next_cost_rev = 0.0f;
                    if (next_is_last && fabsf(s_nav.goal_yaw_deg) <= 360.0f) {
                        const float n2f = fabsf(wrap_deg(next_yaw - tgt_yaw)) +
                                          fabsf(wrap_deg(s_nav.goal_yaw_deg - next_yaw));
                        const float n2r = fabsf(wrap_deg(next_yaw + 180.0f - tgt_yaw)) +
                                          fabsf(wrap_deg(s_nav.goal_yaw_deg - (next_yaw + 180.0f)));
                        next_cost_fwd = (n2f < n2r) ? n2f : n2r;
                        const float r2f = fabsf(wrap_deg(next_yaw - (tgt_yaw + 180.0f))) +
                                          fabsf(wrap_deg(s_nav.goal_yaw_deg - next_yaw));
                        const float r2r = fabsf(wrap_deg(next_yaw + 180.0f - (tgt_yaw + 180.0f))) +
                                          fabsf(wrap_deg(s_nav.goal_yaw_deg - (next_yaw + 180.0f)));
                        next_cost_rev = (r2f < r2r) ? r2f : r2r;
                    } else {
                        next_cost_fwd = fminf(fabsf(wrap_deg(next_yaw - tgt_yaw)),
                                              fabsf(wrap_deg(next_yaw + 180.0f - tgt_yaw)));
                        next_cost_rev = fminf(fabsf(wrap_deg(next_yaw - (tgt_yaw + 180.0f))),
                                              fabsf(wrap_deg(next_yaw + 180.0f - (tgt_yaw + 180.0f))));
                    }
                    const float cost_fwd = fabsf(dyaw_fwd) + next_cost_fwd;
                    const float cost_rev = fabsf(dyaw_rev) + next_cost_rev;
                    reverse = (cost_rev + 5.0f < cost_fwd);
                }
            }
            const float dyaw = reverse ? dyaw_rev : dyaw_fwd;
            if (fabsf(dyaw) > 4.0f) {
                /* 转前同步 s_yaw_ref=当前真实 IMU，转后 s_yaw_ref 自动落在精确目标场地角，
                 * 杜绝双基准反向累加歪走 */
                if (HWT_IsValid()) { Motion_FieldSyncYawRef(HWT_GetYawDeg()); }
                FieldLeg_t turn = { MOTION_ROUTE_TURN, 0.0f, 0.0f, dyaw, 0.0f };
                return begin_motion_leg(&turn, now_ms);
            }
            const float travel_yaw = reverse ? wrap_deg(tgt_yaw + 180.0f) : tgt_yaw;
            if (HWT_IsValid()) {
                Motion_FieldSyncYawRef(wrap_deg(travel_yaw - s_nav.yaw_bias_deg));
            }
            FieldLeg_t leg = { MOTION_ROUTE_STRAIGHT, reverse ? -dist : dist,
                               0.0f, 0.0f, FieldNav_Speed() };
            return begin_motion_leg(&leg, now_ms);
        }
        float rad = s_nav.pose.yaw_deg * (FNAV_PI / 180.0f);
        float fwd =  dx * cosf(rad) + dy * sinf(rad);
        float lat = -dx * sinf(rad) + dy * cosf(rad);
        /* 注意：fwd/lat 已是当前车头系投影，目标在车后时 fwd 天然为负，严禁二次取反 */
        FieldLeg_t leg;
        if (fabsf(lat) < (dist > 180.0f ? 25.0f : 8.0f)) {
            leg = (FieldLeg_t){ MOTION_ROUTE_STRAIGHT, fwd, 0.0f, 0.0f, FieldNav_Speed() };
        } else if (fabsf(fwd) < 8.0f) {
            leg = (FieldLeg_t){ MOTION_ROUTE_LATERAL, lat, 0.0f, 0.0f, FieldNav_Speed() };
        } else {
            leg = (FieldLeg_t){ MOTION_ROUTE_MOVE, fwd, lat, 0.0f, FieldNav_Speed() };
        }
        return begin_motion_leg(&leg, now_ms);
    }

    /* 所有拐点已到，对准目标朝向（>360° 哨兵如回库明确跳过末端原地转向） */
    if (!s_nav.final_turn_done) {
        s_nav.final_turn_done = true;
        if (fabsf(s_nav.goal_yaw_deg) <= 360.0f) {
            float dyaw = wrap_deg(s_nav.goal_yaw_deg - s_nav.pose.yaw_deg);
            if (fabsf(dyaw) >= FNAV_YAW_ARRIVE_DEG) {
                if (HWT_IsValid()) { Motion_FieldSyncYawRef(HWT_GetYawDeg()); }
                FieldLeg_t turn = { MOTION_ROUTE_TURN, 0.0f, 0.0f, dyaw, 0.0f };
                return begin_motion_leg(&turn, now_ms);
            }
        }
    }
    s_nav.state = FNAV_DONE;
    publish_pose_goal();
    return true;
}

void FieldNav_Tick(uint32_t now_ms)
{
    Motion_RouteTick(now_ms);
    update_pose();
    publish_pose_goal();

    if (s_nav.state != FNAV_RUNNING) { return; }

    if (s_nav.pose.x_mm < FIELD_ARENA_POSE_OOB_MIN_MM ||
        s_nav.pose.x_mm > FIELD_ARENA_POSE_OOB_MAX_MM ||
        s_nav.pose.y_mm < FIELD_ARENA_POSE_OOB_MIN_MM ||
        s_nav.pose.y_mm > FIELD_ARENA_POSE_OOB_MAX_MM) {
        Dbg_Printf("[FNAV] pose OOB (%ld,%ld) -> abort\r\n",
                   (long)lroundf(s_nav.pose.x_mm), (long)lroundf(s_nav.pose.y_mm));
        FieldNav_Abort();
        s_nav.out_of_bounds = true;
        return;
    }

    /* 1. 检查当前运动段状态：必须确认 stop_pending==0 且底层 owner 已释放再结束本段，
     *    彻底杜绝切段时 Motion_RouteBegin 返回 DBG05_BUSY(4) 误判 NAV_FAIL。 */
    bool seg_finished = false;
    bool seg_failed   = false;
    if (s_nav.seg_active) {
        MotionRouteSnapshot_t snap;
        if (Motion_RouteGetSnapshot(&snap) &&
            !snap.stop_pending && !Motion_RouteOwnerActive() &&
            Motion_GetOpState() != MOTION_OP_IN_FLIGHT) {
            if (snap.phase == MOTION_ROUTE_DONE || snap.phase == MOTION_ROUTE_IDLE) {
                s_nav.seg_active     = false;
                s_nav.seg_cancelling = false;
                seg_finished = true;
            } else if (snap.phase == MOTION_ROUTE_FAILED) {
                bool was_cancel = s_nav.seg_cancelling;
                s_nav.seg_active     = false;
                s_nav.seg_cancelling = false;
                if (was_cancel) {
                    seg_finished = true;
                } else {
                    Dbg_Printf("[FNAV] seg fail err=%u\r\n", (unsigned)snap.error);
                    seg_failed = true;
                }
            }
        }
    }

    /* 2. 固定路线模式 */
    if (s_nav.mode == FNAV_MODE_FIXED) {
        if (!s_nav.fixed_started) {
            if (!Motion_RouteOwnerActive() && Motion_GetOpState() != MOTION_OP_IN_FLIGHT) {
                if (begin_motion_leg(&s_nav.fixed_legs[s_nav.fixed_idx], now_ms)) {
                    s_nav.fixed_started = true;
                    return;
                }
            }
            if ((uint32_t)(now_ms - s_nav.fixed_start_t0_ms) >= 2000u) {
                Dbg_Printf("[FNAV] fixed start tmo idx=%u\r\n", (unsigned)s_nav.fixed_idx);
                s_nav.state = FNAV_FAILED;
            }
            return;
        }
        if (seg_failed) { s_nav.state = FNAV_FAILED; return; }
        if (!s_nav.seg_active && seg_finished) {
            s_nav.fixed_idx++;
            if (s_nav.fixed_idx >= s_nav.fixed_count) {
                /* 到达工位名义锚点，轻微同步参考位姿供雷达建图 */
                s_nav.pose.x_mm = s_nav.end_x_mm;
                s_nav.pose.y_mm = s_nav.end_y_mm;
                s_nav.state     = FNAV_DONE;
                publish_pose_goal();
                return;
            }
            s_nav.fixed_started     = false;
            s_nav.fixed_start_t0_ms = now_ms;
            if (!Motion_RouteOwnerActive() && Motion_GetOpState() != MOTION_OP_IN_FLIGHT &&
                begin_motion_leg(&s_nav.fixed_legs[s_nav.fixed_idx], now_ms)) {
                s_nav.fixed_started = true;
            }
        }
        return;
    }

    /* 3. 雷达 0x50/0x51 折线直连模式（发车前取定折线；3s 无有效路径自动退回固定路线） */
    if (s_nav.mode == FNAV_MODE_LIDAR) {
        if (!s_nav.plan_loaded) {
            FieldNavWaypoints_t latest;
            if (FieldLink_GetWaypoints(&latest) && latest.req_id == s_nav.req_id) {
                if (latest.status == FIELD_WP_OK && latest.wp_count > 0u) {
                    s_nav.active_plan     = latest;
                    s_nav.wp_idx          = 0u;
                    s_nav.plan_loaded     = true;
                    s_nav.final_turn_done = false;
                    Dbg_Printf("[FNAV] plan seq=%u wp=%u obs=%u\r\n",
                               (unsigned)latest.plan_seq, (unsigned)latest.wp_count,
                               (unsigned)latest.obs_count);
                } else if ((uint32_t)(now_ms - s_nav.last_warn_ms) >= 1500u) {
                    s_nav.last_warn_ms = now_ms;
                    Dbg_Printf("[FNAV] no path st=%u req=%u obs=%u lidar=%u p=(%d,%d) yaw=%d\r\n",
                               (unsigned)latest.status, (unsigned)s_nav.req_id,
                               (unsigned)latest.obs_count, (unsigned)latest.lidar_ok,
                               (int)lroundf(s_nav.pose.x_mm), (int)lroundf(s_nav.pose.y_mm),
                               (int)lroundf(s_nav.pose.yaw_deg));
                }
            }
            if (!s_nav.plan_loaded) {
                if ((uint32_t)(now_ms - s_nav.wait_plan_t0_ms) >= FIELD_NAV_PLAN_TIMEOUT_MS) {
#ifdef COMPETITION_BUILD
                    /* 比赛规则：离开启停区只能走灰道、不能盲撞随机障碍。规划超时绝不降级盲走固定路线；
                       原地重试 1 次（累计约 6s，远低于 15s 静止红线），仍无有效路径则报 FNAV_FAILED 交任务层跳站。 */
                    if (s_nav.plan_retry_cnt == 0u) {
                        s_nav.plan_retry_cnt = 1u;
                        s_nav.req_id++;
                        if (s_nav.req_id == 0u) { s_nav.req_id = 1u; }
                        s_nav.wait_plan_t0_ms = now_ms;
                        publish_pose_goal();
                        Dbg_Printf("[FNAV] plan tmo -> re-req %u (no blind fixed)\r\n", (unsigned)s_nav.req_id);
                    } else {
                        Dbg_Printf("[FNAV] plan tmo -> FAILED (no blind fixed)\r\n");
                        FieldNav_Abort();
                        s_nav.state = FNAV_FAILED;
                    }
#else
                    Dbg_Printf("[FNAV] plan tmo -> fixed req=%u p=(%d,%d) yaw=%d\r\n",
                               (unsigned)s_nav.req_id, (int)lroundf(s_nav.pose.x_mm),
                               (int)lroundf(s_nav.pose.y_mm), (int)lroundf(s_nav.pose.yaw_deg));
                    (void)FieldNav_FallbackToFixed(now_ms);
#endif
                }
                return;
            }
        }

        if (seg_failed) {
            s_nav.state = FNAV_FAILED;
            return;
        }
        if (!s_nav.seg_active && !Motion_RouteOwnerActive() &&
            Motion_GetOpState() != MOTION_OP_IN_FLIGHT) {
            if (!launch_next_lidar_leg(now_ms)) {
                s_nav.state = FNAV_FAILED;
            }
        }
    }
}

FieldNavState_t FieldNav_State(void)         { return s_nav.state; }
bool            FieldNav_IsOutOfBounds(void) { return s_nav.out_of_bounds; }
void            FieldNav_ClearOutOfBounds(void) { s_nav.out_of_bounds = false; }
uint8_t         FieldNav_ReqId(void)         { return s_nav.req_id; }
uint8_t         FieldNav_WpIndex(void) { return s_nav.wp_idx; }
uint8_t         FieldNav_WpCount(void) { return s_nav.plan_loaded ? s_nav.active_plan.wp_count : 0u; }
