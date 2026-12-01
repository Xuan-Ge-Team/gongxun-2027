/* ------------------------------------------------------------------
 * 路线段公共步：准备、里程计基准、停车事务、软停、排空
 * 本文件由 motion.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* 运动段准备拆步（lat_seq 收尾累计 / Odom_Reset / ct 清零 / IMU 就绪与基准检查 /
   建立静止里程计基准读）。 */
static void MR_StepPrep(MotionRouteHead_t *h)
{
  switch (h->step) {
  case MR_PREP_RESET:
    s_lat_seq += Odom_GetLateral();         /* 收尾累计（仅上段横向） */
    Odom_Reset();
    s_ct_mm = 0.0f;                         /* cross-track 段内清零（有界权限） */
    s_ct_d_prev = 0.0f;
    /* IMU 有效时直接进入读取静止里程计基准，不额外空等 */
    h->wait_start = BSP_Time_GetMs();
    h->wait_ms = (HWT_IsValid() == 0u) ? 300u : 0u;
    h->step = MR_IMU_WAIT;
    return;
  case MR_PREP_WAIT:
    h->step = MR_IMU_WAIT;
    if (HWT_IsValid() == 0u) { h->wait_start = BSP_Time_GetMs(); h->wait_ms = 300u; }
    return;
  case MR_IMU_WAIT:
    if (s_need_zero != 0u && HWT_IsValid() != 0u && HWT_GetYawAgeMs() <= HWT_YAW_STALE_MS) {
      HWT_ZeroYaw();
      s_need_zero = 0u;
      Dbg_Printf("PREP imu auto-zero\r\n");
    }
    if (s_need_zero != 0u) {             /* 无准备参考时拒绝启动（不暗中归零） */
      Dbg_Printf("PREP no imu ref\r\n");
      MR_Fault(h, 0u);
      return;
    }
    h->h0 = Wrap180(HWT_GetYawDeg() - s_yaw_ref);
    h->step = MR_PREP_READ;
    return;
  case MR_PREP_READ:
    /* Odom_Reset 只清累计量和“已建基准”标志；必须在第一帧运动指令之前先读一次
       建立静止基准。 */
    Odom_Update();
    h->baseline_t0 = BSP_Time_GetMs();
    h->phase = (uint8_t)MOTION_ROUTE_BASELINE;
    h->step = MR_BASELINE;
    return;
  default:
    return;
  }
}

/* 段前四轮基准有界预检（10ms 分片；失败打印 "WHEELPRE miss="）；返回 1 = 放行。 */
static uint8_t MR_StepBaseline(MotionRouteHead_t *h)
{
  /* MR_PREP_READ 已建齐四轮基准时直接放行，仅缺轮时有界重试 */
  if (Odom_GetBaselinedMask() == 0x0Fu) { return 1u; }
  uint32_t now = BSP_Time_GetMs();
  if ((uint32_t)(now - h->baseline_t0) > MOTION_WHEEL_PRESTART_MS) {
    s_wheel_pre_miss = (uint8_t)(~Odom_GetBaselinedMask() & 0x0Fu);
    Dbg_Printf("WHEELPRE-LATE elapsed=%u\r\n", (unsigned)(now - h->baseline_t0));
    Dbg_Printf("WHEELPRE miss=0x%02x\r\n", (unsigned)s_wheel_pre_miss);
    (void)Motion_HaltChassis();
    MR_Fault(h, 0u);
    return 0u;
  }
  Odom_Update();
  now = BSP_Time_GetMs();
  s_wheel_pre_miss = (uint8_t)(~Odom_GetBaselinedMask() & 0x0Fu);
  {
    uint8_t i;
    for (i = 0u; i < 4u; i++) {
      const uint32_t age = Odom_WheelLastOkAgeMs(i, now);
      if (age == ODOM_AGE_NEVER || age > MOTION_WHEEL_FRESH_FAST_MS) { s_wheel_pre_miss |= (uint8_t)(1u << i); }
    }
  }
  if (s_wheel_pre_miss != 0u) { h->wait_start = now; h->wait_ms = 10u; return 0u; }
  if ((uint32_t)(now - h->baseline_t0) > MOTION_WHEEL_PRESTART_MS) {
    Dbg_Printf("WHEELPRE-LATE elapsed=%u\r\n", (unsigned)(now - h->baseline_t0));
    Dbg_Printf("WHEELPRE miss=0x%02x\r\n", (unsigned)s_wheel_pre_miss);
    (void)Motion_HaltChassis();
    MR_Fault(h, 0u);
    return 0u;
  }
  return 1u;
}

/* STOP_BEGIN（STRAIGHT/LATERAL）：
   七段轨迹模式（prof!=0）自带制动相直接 FE98；距离律正常完成走柔停候选
   （sj 驱动，含 SOFTSTOP LIMIT 守卫）；中止不进柔停。 */
static void MR_StepStopBeginTrans(MotionRouteHead_t *h, uint8_t prof)
{
  h->stop_result = (uint8_t)MOTOR_BUS_OK;
  h->soft_duration = 0.0f;
  if (s_need_zero != 0u) {
    h->stop_result = (uint8_t)MOTOR_BUS_TIMEOUT;
  } else if (prof == 0u && h->exit_kind == 0u) {
    const float duration = Motion_StopDuration(0u);
    if (duration > 0.0f) {
      if (duration > MOTION_SOFT_STOP_MAX_S) {
        Dbg_Printf("SOFTSTOP LIMIT\r\n");
        h->stop_result = (uint8_t)MOTOR_BUS_TIMEOUT;
      } else {
        h->soft_duration = duration;
        h->initial = s_motion_twist;
        h->soft_t0 = BSP_Time_GetMs();
        h->soft_yaw = HWT_GetYawDeg();
        Dbg_Printf("SOFTSTOP ms=%u\r\n", (unsigned)(duration * 1000.0f));
        h->step = MR_SOFT;
        return;
      }
    }
  }
  h->after_drain = MR_AFTER_SETTLE_NORMAL;
  h->phase = (uint8_t)MOTION_ROUTE_STOPPING;
  h->step = MR_HALT;
  h->wait_ms = 0u;
}

/* STOP_BEGIN（TURN）：角域柔停接入点（先柔停判决，后 need_zero 终判）。 */
static void MR_StepStopBeginResult1(MotionRouteHead_t *h)
{
  const float duration = Motion_StopDuration(1u);
  h->stop_result = (uint8_t)MOTOR_BUS_OK;
  h->soft_duration = 0.0f;
  if (s_need_zero == 0u && duration > 0.0f) {
    if (duration > MOTION_SOFT_STOP_MAX_S) {
      Dbg_Printf("SOFTSTOP LIMIT\r\n");
      h->stop_result = (uint8_t)MOTOR_BUS_TIMEOUT;
    } else {
      h->soft_duration = duration;
      h->initial = s_motion_twist;
      h->soft_t0 = BSP_Time_GetMs();
      h->soft_yaw = HWT_GetYawDeg();
      Dbg_Printf("SOFTSTOP ms=%u\r\n", (unsigned)(duration * 1000.0f));
      h->step = MR_SOFT;
      return;
    }
  }
  if (s_need_zero != 0u) { h->stop_result = (uint8_t)MOTOR_BUS_TIMEOUT; }
  h->after_drain = MR_AFTER_SETTLE_NORMAL;
  h->phase = (uint8_t)MOTION_ROUTE_STOPPING;
  h->step = MR_HALT;
  h->wait_ms = 0u;
}

/* STOP_BEGIN（MTURN）：不接柔停，直接 FE98。 */
static void MR_StepStopBeginHalt(MotionRouteHead_t *h)
{
  h->stop_result = (s_need_zero != 0u) ? (uint8_t)MOTOR_BUS_TIMEOUT : (uint8_t)MOTOR_BUS_OK;
  h->soft_duration = 0.0f;
  h->after_drain = MR_AFTER_SETTLE_NORMAL;
  h->phase = (uint8_t)MOTION_ROUTE_STOPPING;
  h->step = MR_HALT;
  h->wait_ms = 0u;
}

/* 柔停相步：fresh_ms 按运动类选（平移 FAST / 角域 SLOW）；
   失败或中止出口仍走 NORMAL 尾序完成 settle、终值读取与判据。 */
static void MR_StepSoft(MotionRouteHead_t *h, uint32_t fresh_ms)
{
  switch (h->step) {
  case MR_SOFT: {
    VofaConsole_Process();
    {
      const uint32_t elapsed = BSP_Time_ElapsedMs(h->soft_t0);
      const float yaw = HWT_GetYawDeg();
      if (s_need_zero != 0u || h->cancel != 0u ||
          elapsed > (uint32_t)(MOTION_SOFT_STOP_MAX_S * 1000.0f) ||
          Motion_YawGuard(h->soft_yaw, yaw, elapsed) != 0u) {
        h->stop_result = (uint8_t)MOTOR_BUS_TIMEOUT;
        h->after_drain = MR_AFTER_SETTLE_NORMAL;
        h->phase = (uint8_t)MOTION_ROUTE_STOPPING;
        h->step = MR_HALT;
        h->wait_ms = 0u;
        return;
      }
      h->soft_yaw = yaw;
      h->soft_scale = MotionStop_Scale((float)elapsed * 0.001f, h->soft_duration);
      h->soft_tw = (ChassisTwist_t){ h->initial.vx * h->soft_scale,
                                     h->initial.vy * h->soft_scale,
                                     h->initial.w * h->soft_scale };
    }
    h->step = MR_SOFT_SEND;
    return;
  }
  case MR_SOFT_SEND: {
    const MotorBusStatus_t r = Motion_SendTwist(&h->soft_tw, false);
    if (r != MOTOR_BUS_OK) { h->stop_result = (uint8_t)r; }
    if (r != MOTOR_BUS_OK || h->soft_scale == 0.0f) {
      h->after_drain = MR_AFTER_SETTLE_NORMAL;
      h->phase = (uint8_t)MOTION_ROUTE_STOPPING;
      h->step = MR_HALT;
      h->wait_ms = 0u;
      return;
    }
    h->step = MR_SOFT_READ;
    return;
  }
  case MR_SOFT_READ:
    Odom_Update();
    /* 柔停阶段同样受轮新鲜度合同约束 */
    if (Motion_WheelFreshFail(fresh_ms, "-SOFT")) {
      h->stop_result = (uint8_t)MOTOR_BUS_TIMEOUT;
      h->after_drain = MR_AFTER_SETTLE_NORMAL;
      h->phase = (uint8_t)MOTION_ROUTE_STOPPING;
      h->step = MR_HALT;
      h->wait_ms = 0u;
      return;
    }
    h->step = MR_SOFT;
    h->wait_start = BSP_Time_GetMs();
    h->wait_ms = 20u;
    return;
  default:
    return;
  }
}

/* 停车 / 排空 / settle 相步：HALT 失败优先，柔停或中止累计的失败与 FE98 失败互不掩盖。 */
static void MR_StepHaltDrain(MotionRouteHead_t *h)
{
  switch (h->step) {
  case MR_HALT: {
    const MotorBusStatus_t halt = Motion_HaltChassisImmediate();
    h->halt_st = (uint8_t)(h->stop_result != MOTOR_BUS_OK ? h->stop_result : halt);
    h->step = MR_DRAIN;
    return;
  }
  case MR_DRAIN:
    (void)MotorBus_WaitIdle();
    if (h->after_drain == MR_AFTER_DRAIN_FINISH) { MR_Finish(h); return; }
    h->wait_start = BSP_Time_GetMs();
    h->wait_ms = (h->failed != 0u) ? 300u : s_settle_ms;   /* 失败固定 300ms */
    h->phase = (uint8_t)MOTION_ROUTE_SETTLE;
    h->step = MR_SETTLE;
    return;
  case MR_SETTLE:
    if (h->after_drain == MR_AFTER_SETTLE_FAULT) {
      if (h->rd_suppress == 0u) { print_rd_stats(); }
      MR_Finish(h);
      return;
    }
    h->phase = (uint8_t)MOTION_ROUTE_FINAL_READ;
    h->step = MR_FINAL;
    return;
  default:
    return;
  }
}
