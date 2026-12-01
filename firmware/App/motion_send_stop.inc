/* ------------------------------------------------------------------
 * 速度下发、停车时长预览、路线事务收尾
 * 本文件由 motion.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* A failed streaming update must not leave the previous speed running. */
static MotorBusStatus_t Motion_SendTwist(const ChassisTwist_t *tw, bool sync)
{
    if (s_need_zero != 0u || !HWT_IsValid() || HWT_GetYawAgeMs() > FIELD_IMU_STALE_FAIL_MS) {
        Dbg_Printf("TWIST BLOCKED imu/abort\r\n");
        Motion_HaltChassis();
        return MOTOR_BUS_TIMEOUT;
    }
    MotorBusStatus_t st = Chassis_SetTwist(tw, sync);
    if (st == MOTOR_BUS_OK) {
        s_motion_twist = *tw;
        s_fl_twist_fail_t0 = 0u;
    } else {
        /* 单拍/短暂 TX 失败下拍重发，持续 >=1s 仍发不出才故障停车 */
        const uint32_t now = BSP_Time_GetMs();
        if (s_fl_twist_fail_t0 == 0u) {
            s_fl_twist_fail_t0 = (now != 0u) ? now : 1u;
        }
        if ((uint32_t)(now - s_fl_twist_fail_t0) < FIELD_TWIST_FAIL_LIMIT_MS) {
            Dbg_Printf("TWIST retry st=%d\r\n", (int)st);
            return MOTOR_BUS_OK;
        }
        s_fl_twist_fail_t0 = 0u;
        Dbg_Printf("TWISTFAIL st=%d\r\n", (int)st);
        Motion_HaltChassis();
        if (s_move_defer_io == 0u) { (void)MotorBus_WaitIdle(); osDelay(300); }
    }
    return st;
}

/* Candidate terminal tail: sj for pure translation, al+wj for TURN.
 * MTURN/ARC deliberately retain hard-stop semantics until their geometry
 * and combined wheel/angle limits have a separately verified planner.
 */
static float Motion_StopDuration(uint8_t angular)
{
    if (angular != 0u) {
        if (s_turn_alpha <= 0.0f || s_omega_jerk <= 0.0f) { return 0.0f; }
        return MotionStop_Duration(s_motion_twist.w < 0.0f ? -s_motion_twist.w :
                                   s_motion_twist.w, s_turn_alpha, s_omega_jerk);
    }
    if (s_vel_jerk <= 0.0f) { return 0.0f; }
    const float wheel_bound =
        (s_motion_twist.vx < 0.0f ? -s_motion_twist.vx : s_motion_twist.vx) +
        (s_motion_twist.vy < 0.0f ? -s_motion_twist.vy : s_motion_twist.vy) +
        (CHASSIS_HALF_TRACK_MM + CHASSIS_HALF_WHEELBASE_MM) *
        (s_motion_twist.w < 0.0f ? -s_motion_twist.w : s_motion_twist.w);
    return MotionStop_Duration(wheel_bound, MOTION_ACCEL_MM_S2, s_vel_jerk);
}

static float Motion_StopPreview(float speed, uint8_t angular)
{
    const float duration = Motion_StopDuration(angular);
    /* Too-small jerk settings cannot introduce an unbounded slow stop. */
    if (duration > MOTION_SOFT_STOP_MAX_S) { return 0.0f; }
    return MotionStop_Preview(speed, duration);
}

bool MotionRoute_TransCapAvailable(void)
{
    /* 七段参考/尾段目前不经过 Motion_VShape，不能直接截断来假装限 jerk。 */
    return s_prof_cand.enabled == 0u && s_prof_active == 0u &&
           isfinite(s_vel_jerk) && s_vel_jerk > 0.0f;
}

bool MotionRoute_StopPreviewCore(float candidate_cap_mm_s, float request_speed_mm_s,
    const MotionRouteStopEvidence_t *evidence, uint32_t *distance_cmm, uint32_t *angle_mdeg)
{
    if (evidence == NULL || !evidence->valid || distance_cmm == NULL || angle_mdeg == NULL ||
        !MotionRoute_TransCapAvailable() || !isfinite(candidate_cap_mm_s) ||
        !isfinite(request_speed_mm_s) || candidate_cap_mm_s < 0.0f || request_speed_mm_s < 0.0f ||
        !isfinite(s_motion_twist.vx) || !isfinite(s_motion_twist.vy) || !isfinite(s_motion_twist.w) ||
        !isfinite(s_vjerk.v) || !isfinite(s_vjerk.a) || !isfinite(s_wjerk.v) ||
        !isfinite(s_wjerk.a) || fabsf(s_vjerk.a) > MOTION_ACCEL_MM_S2) { return false; }

    /* 同一 JerkStep 的释放包络：现有加速度退回零仍可增加 a²/(2j)。
     * 同时保留旧请求、当前交付量和下一档，降 cap 绝不抹掉当前惯性。 */
    const double accel = MOTION_ACCEL_MM_S2;
    const double jerk = s_vel_jerk;
    const double a_now = fabs((double)s_vjerk.a);
    double primary = fabs((double)s_vjerk.v) + a_now * a_now / (2.0 * jerk);
    if (primary < request_speed_mm_s) { primary = request_speed_mm_s; }
    if (primary < candidate_cap_mm_s) { primary = candidate_cap_mm_s; }
    const double actual_xy = fabs((double)s_motion_twist.vx) + fabs((double)s_motion_twist.vy);
    if (primary < actual_xy) { primary = actual_xy; }
    const double radius = CHASSIS_HALF_TRACK_MM + CHASSIS_HALF_WHEELBASE_MM;
    const double quantum = MOTION_PROFILE_MM_PER_RPM;
    if (!(radius > 0.0) || !(quantum > 0.0)) { return false; }
    double omega = fabs((double)s_motion_twist.w);
    if ((candidate_cap_mm_s > 0.0f || request_speed_mm_s > 0.0f) && omega < YAW_W_MAX) {
        omega = YAW_W_MAX;                 /* 下一拍 HeadingWCorr 的同源码硬上限 */
    }
    /* 三分量各自向上量化，覆盖实际已交付轮端的整数 RPM 格。横向纠偏也计入。 */
    double lateral = LAT_VY_VX_RATIO * primary;
    if (lateral > LAT_VY_ABS_MAX) { lateral = LAT_VY_ABS_MAX; }
    double bound = ceil(primary / quantum) * quantum +
                   ceil(lateral / quantum) * quantum + ceil(radius * omega / quantum) * quantum;
    float wheels[4];
    Chassis_GetLastWheelLin(wheels);     /* 只读命令账本，无 HAL/总线操作 */
    for (unsigned i = 0u; i < 4u; ++i) {
        if (!isfinite(wheels[i])) { return false; }
        if (bound < fabs((double)wheels[i])) { bound = fabs((double)wheels[i]); }
    }
    const double response = (double)evidence->response_delay_ms * 0.001;
    /* 响应期同时受 |a|<=A 和 |da/dt|<=J 约束，取两种有效包络的较小者。
     * 纠偏幅度随沿程速度最多增加一半，角修正已用全域硬上限覆盖。 */
    const double dv_jerk = a_now * response + 0.5 * jerk * response * response;
    const double dv_accel = accel * response;
    const double dv = (dv_jerk < dv_accel) ? dv_jerk : dv_accel;
    const double peak = bound + (1.0 + LAT_VY_VX_RATIO) * dv;
    if (!isfinite(peak) || peak >= 1.0e20 || !isfinite(response)) { return false; }
    const float peak_up = nextafterf((float)peak, INFINITY);
    const float duration = nextafterf(MotionStop_Duration(peak_up, MOTION_ACCEL_MM_S2,
                                                         s_vel_jerk), INFINITY);
    if (!isfinite(duration) || duration < 0.0f || duration > MOTION_SOFT_STOP_MAX_S) { return false; }
    const double extra_jerk = 0.5 * a_now * response * response +
                              jerk * response * response * response / 6.0;
    const double extra_accel = 0.5 * accel * response * response;
    const double extra = (extra_jerk < extra_accel) ? extra_jerk : extra_accel;
    const double distance = ceil((peak * duration + bound * response +
                                  (1.0 + LAT_VY_VX_RATIO) * extra) * 100.0 +
                                 evidence->tracking_error_cmm + evidence->position_error_cmm);
    const double angle = ceil((ceil(radius * omega / quantum) * quantum / radius) *
                               ((double)duration + response) * (180000.0 / 3.14159265358979323846) +
                              evidence->angular_error_mdeg);
    if (!isfinite(distance) || distance < 0.0 || distance > UINT32_MAX ||
        !isfinite(angle) || angle < 0.0 || angle > UINT32_MAX) { return false; }
    *distance_cmm = (uint32_t)distance;
    *angle_mdeg = (uint32_t)angle;
    return true;
}

/* TURN 段停止预览（角域同核，固定量只读）：沿 s_wjerk/s_turn_alpha/s_omega_jerk 计算：
 * W0 = max(实际角交付, 原角请求, 下一拍角上限 YAW_W_MAX, |wjerk.v|+|wjerk.a|^2/(2J))，
 * 再向上贴轮 RPM 等效角格；响应期 Wpeak = W0 + min(A·τ, |a|·τ + J·τ^2/2)；
 * T = MotionStop_Duration(Wpeak, A, J)；角上界 = ceil(Wpeak·(T+τ)·180000/π + angular_error_mdeg)。
 * 平移残余按两轴/轮命令经 StopPreviewCore 单独核（TURN 不返回 0 距离）。
 * A/J 缺失、非有限、T 超 3s 上限或数值溢出均拒绝。 */
bool MotionRoute_TurnStopPreviewCore(float request_omega_rad_s,
    const MotionRouteStopEvidence_t *evidence, uint32_t *distance_cmm, uint32_t *angle_mdeg)
{
    if (evidence == NULL || !evidence->valid || distance_cmm == NULL || angle_mdeg == NULL ||
        !MotionRoute_TransCapAvailable() ||
        !isfinite(request_omega_rad_s) || request_omega_rad_s < 0.0f ||
        !isfinite(s_motion_twist.vx) || !isfinite(s_motion_twist.vy) ||
        !isfinite(s_motion_twist.w) ||
        !isfinite(s_wjerk.v) || !isfinite(s_wjerk.a) || !isfinite(s_vjerk.a) ||
        !isfinite(s_turn_alpha) || !isfinite(s_omega_jerk) ||
        s_turn_alpha <= 0.0f || s_omega_jerk <= 0.0f ||
        fabsf(s_vjerk.a) > MOTION_ACCEL_MM_S2) { return false; }
    const double radius = CHASSIS_HALF_TRACK_MM + CHASSIS_HALF_WHEELBASE_MM;
    const double quantum = MOTION_PROFILE_MM_PER_RPM;
    if (!(radius > 0.0) || !(quantum > 0.0)) { return false; }
    const double accel = (double)s_turn_alpha;
    const double jerk = (double)s_omega_jerk;
    const double a_now = fabs((double)s_wjerk.a);
    const double jerk_reach = fabs((double)s_wjerk.v) + a_now * a_now / (2.0 * jerk);
    double w0 = fabs((double)s_motion_twist.w);              /* 实际角交付 */
    if (w0 < fabs((double)request_omega_rad_s)) { w0 = fabs((double)request_omega_rad_s); }
    if (w0 < (double)YAW_W_MAX) { w0 = (double)YAW_W_MAX; }  /* 下一拍 HeadingWCorr 硬上限 */
    if (w0 < jerk_reach) { w0 = jerk_reach; }
    const double w_quantum = quantum / radius;               /* 轮 1RPM 等效角 rad/s */
    if (!(w_quantum > 0.0)) { return false; }
    w0 = ceil(w0 / w_quantum) * w_quantum;                   /* 向上贴轮 RPM 等效角格 */
    const double tau = (double)evidence->response_delay_ms * 0.001;
    const double peak_ramp = a_now * tau + jerk * tau * tau / 2.0;
    const double peak_accel = accel * tau;
    const double wpeak = w0 + ((peak_ramp < peak_accel) ? peak_ramp : peak_accel);
    if (!isfinite(wpeak) || wpeak >= 1.0e20 || !isfinite(tau)) { return false; }
    const float wpeak_up = nextafterf((float)wpeak, INFINITY);
    const float duration = nextafterf(MotionStop_Duration(wpeak_up, s_turn_alpha,
                                                           s_omega_jerk), INFINITY);
    if (!isfinite(duration) || duration < 0.0f || duration > MOTION_SOFT_STOP_MAX_S) { return false; }
    const double angle = ceil(wpeak * ((double)duration + tau) *
                              (180000.0 / 3.14159265358979323846) +
                              (double)evidence->angular_error_mdeg);
    if (!isfinite(angle) || angle < 0.0 || angle > UINT32_MAX) { return false; }
    uint32_t dist = 0u, ang_unused = 0u;
    if (!MotionRoute_StopPreviewCore(0.0f, 0.0f, evidence, &dist, &ang_unused)) { return false; }
    *distance_cmm = dist;
    *angle_mdeg = (uint32_t)angle;
    return true;
}


/* ══ STRAIGHT/LATERAL/TURN/MTURN 逐拍共享核（状态机与适配）══
   带 kind 的静态 union 上下文、next_due 调度与 owner 仲裁在 motion_route.c；
   本节为各 kind 的 step 状态机，跨拍局部量全部进 union 上下文。
   除步内 I/O（VofaConsole_Process / Odom_Update / MotorBus）外无阻塞延时，
   显式等待全部转 next_due。
   故障出口 rd_inline：1 = 故障点已打印轮统计或无需补打，SETTLE 段不重复打印；
   0 = SETTLE 300ms 等待后打印轮统计。 */

static void MR_Finish(MotionRouteHead_t *h)
{
  h->phase = (h->result == (uint8_t)MOTION_OK) ? (uint8_t)MOTION_ROUTE_DONE
                                               : (uint8_t)MOTION_ROUTE_FAILED;
  h->step = MR_FINISHED;
  h->active = 0u;
}

/* 完成/中止 break 出口：进 STOPPING 相，由 STOP_BEGIN 决定是否进入柔停。 */
static void MR_ToStop(MotionRouteHead_t *h, uint8_t exit_kind)
{
  h->exit_kind = exit_kind;                 /* 0 = 完成判据；1 = need_zero 中止 */
  h->phase = (uint8_t)MOTION_ROUTE_STOPPING;
  h->step = MR_STOP_BEGIN;
  h->wait_ms = 0u;
}

/* 故障出口：经 MR_HALT / MR_DRAIN / MR_SETTLE 按序执行停车、排空、300ms 等待与轮统计。 */
static void MR_Fault(MotionRouteHead_t *h, uint8_t rd_inline)
{
  if (rd_inline != 0u) { h->rd_suppress = 1u; }
  h->failed = 1u;
  h->result = (uint8_t)MOTION_TIMEOUT;
  h->halt_st = (uint8_t)MOTOR_BUS_OK;
  h->after_drain = MR_AFTER_SETTLE_FAULT;
  h->phase = (uint8_t)MOTION_ROUTE_STOPPING;
  h->step = MR_HALT;
  h->wait_ms = 0u;
}

/* 终值段内失证出口（-END / StillGate 失败 / 到程门失败）：
   Halt -> WaitIdle -> TIMEOUT，无 300ms 等待与轮统计补打。 */
static void MR_FinalFail(MotionRouteHead_t *h)
{
  h->failed = 1u;
  h->result = (uint8_t)MOTION_TIMEOUT;
  h->after_drain = MR_AFTER_DRAIN_FINISH;
  h->phase = (uint8_t)MOTION_ROUTE_STOPPING;
  h->step = MR_HALT;
  h->wait_ms = 0u;
}
