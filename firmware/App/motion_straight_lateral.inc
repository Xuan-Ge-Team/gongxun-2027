/* ------------------------------------------------------------------
 * 直行与横移的逐拍路线步
 * 本文件由 motion.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* ── STRAIGHT ── */
static void route_step_straight(MotionRouteUnion_t *u)
{
  MotionRouteStraightCtx_t *ctx = &u->st;
  MotionRouteHead_t *h = &ctx->h;
  const float dist_mm = ctx->dist_mm;
  const float vel_mm_s = ctx->vel_mm_s;
  const float s = ctx->s;
  const float goal = ctx->goal;
  const float stop_at = ctx->stop_at;
  const uint8_t prof = h->prof;
  float lat = 0.0f;
  switch (h->step) {
  case MR_CHECK:
    if (!isfinite(dist_mm) || !isfinite(vel_mm_s)) { h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return; }
    if (dist_mm == 0.0f) { h->result = (uint8_t)MOTION_OK; MR_Finish(h); return; }  /* 0 距离 = 空操作 */
    if (vel_mm_s <= 0.0f) { h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return; }
    /* 短段三角峰限速：小残差段按 sqrt(a*L) 降速，避免首拍即超 stop_at 早停 */
    {
      const float g_abs = (dist_mm >= 0.0f) ? dist_mm : -dist_mm;
      float v_cap = sqrtf(MOTION_ACCEL_MM_S2 * g_abs);
      if (v_cap < 80.0f) { v_cap = 80.0f; }
      if (ctx->vel_mm_s > v_cap) { ctx->vel_mm_s = v_cap; }
    }
    /* 起步签名入口合同：sj>0 且宽限窗内凑不出起步量子的配置在首次运动前拒绝 */
    if (Motion_StartContractOk() == 0u) {
      Dbg_Printf("START JERK sj=%lu min=%lu\r\n",
                 (unsigned long)lroundf(s_vel_jerk),
                 (unsigned long)lroundf((float)MOTION_START_JERK_MIN_MM_S3));
      h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return;
    }
    h->step = MR_PREP_RESET;
    return;
  case MR_PREP_RESET:
  case MR_PREP_WAIT:
  case MR_IMU_WAIT:
  case MR_PREP_READ:
    MR_StepPrep(h);
    return;
  case MR_BASELINE:
    /* 段前预检：四轮反馈基准有界等待，缺轮拒绝启动 */
    if (MR_StepBaseline(h) == 0u) { return; }
    {
      const float sgn = (dist_mm >= 0.0f) ? 1.0f : -1.0f;
      ctx->s = sgn;
      ctx->goal = sgn * dist_mm;   /* |goal| = 目标距离；反向累计由 STRAIGHT_REVERSE_MM 判故障 */
    }
    /* 七段轨迹模式：段首规划一次（未启用返回 OFF）；计划失败则在首次运动前返回 MOTION_PARAM。 */
    h->prof = Motion_ProfilePlanSegment("S", ctx->goal, vel_mm_s);
    if (h->prof == MOTION_PROFILE_SEG_REJECT) { h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return; }
    /* 滑行补偿：判停阈值提前 coast = s_coast_k·v（kc=0 时 coast=0）。
       防短段过补：coast 上限 |goal|-1mm。候选模式 coast 恒 0。 */
    {
      float coast = (h->prof != 0u) ? 0.0f : s_coast_k * vel_mm_s;
      if (coast > ctx->goal - 1.0f) { coast = ctx->goal - 1.0f; }
      if (coast > ctx->goal * 0.1f) { coast = ctx->goal * 0.1f; }
      if (coast < 0.0f)        { coast = 0.0f; }
      ctx->stop_at = ctx->goal - coast;     /* 提前 coast 判停，停车滑行补足到 goal */
    }
    if (h->prof == 0u) { Motion_VShapeReset(vel_mm_s); }   /* S 曲线状态段首重置（候选不叠 sj） */
    h->phase = (uint8_t)MOTION_ROUTE_START;
    h->step = MR_START;
    return;
  case MR_START: {
    ChassisTwist_t tw = { 0 };
    /* Match the first control command: floor without sj; zero with sj.
       候选模式首帧 = 参考 v(0) = 0（缓起步；不套 0.2v 地板）。 */
    tw.vx = (prof != 0u) ? 0.0f : s * Motion_StartSpeed(vel_mm_s);
    /* 首发前重验启动证据 */
    if (Motion_WheelStartEvidenceOk() == 0u) {
      (void)Motion_HaltChassis();
      MR_Fault(h, 0u);
      return;
    }
    {
      const MotorBusStatus_t st = Motion_SendTwist(&tw, true);
      Dbg_Printf("GO straight d=%d v=%d h0=%d st=%d\r\n", (int)dist_mm, (int)vel_mm_s,
                 (int)h->h0, (int)st);
      if (st != MOTOR_BUS_OK) {
        (void)Motion_HaltChassis();
        MR_Fault(h, 1u);
        return;
      }
    }
    h->t0 = BSP_Time_GetMs();
    h->t_prev = 0u;                         /* S 曲线 dt 用（与 t0 同源） */
    h->k = 0u;
    MotionGeom_NpInit(&h->np);              /* 无进展探针：里程基，与指令积分无关 */
    h->yaw_guard_prev = HWT_GetYawDeg();    /* IMU 守卫基准（段首读一次，车静止） */
    h->phase = (uint8_t)MOTION_ROUTE_CONTROL;
    h->step = MR_CONTROL;
    return;
  }
  case MR_CONTROL: {
    VofaConsole_Process();                /* 调参命令响应（任务上下文，防 ISR 争用打印） */
    if (s_need_zero != 0u) {              /* 标定重置（s=/z=）打断当前动作：立即安全停车 */
      Dbg_Printf("ABORT straight (rescale)\r\n");
      MR_ToStop(h, 1u);
      return;
    }
    {   /* IMU 航向健康守卫（六原语同款）：排在 s_need_zero 之后 ⇒ z=/s= 的标定重置
           优先于 IMU 故障报告；放在所有控制计算之前 ⇒ 冻结/跳变不进 HeadingWCorr。 */
      const float yaw_chk = HWT_GetYawDeg();
      if (Motion_YawGuard(h->yaw_guard_prev, yaw_chk, BSP_Time_ElapsedMs(h->t0)) != 0u) {
        (void)Motion_HaltChassis();
        MR_Fault(h, 0u);
        return;
      }
      h->yaw_guard_prev = yaw_chk;
    }
    /* 速度规划：七段轨迹模式按时间律采样，距离律模式走梯形速度规划。 */
    if (prof != 0u) {
      uint8_t pf_fault = MOTION_PROFILE_NONE;
      const float v_ref = Motion_ProfileStep(BSP_Time_ElapsedMs(h->t0), &pf_fault);
      if (pf_fault != MOTION_PROFILE_NONE) {
        Motion_ProfileEvidence();
        Dbg_Printf("PF fault c=%d t=%u\r\n", (int)pf_fault,
                   (unsigned)BSP_Time_ElapsedMs(h->t0));
        Motion_ProfileFailDiag("time");
        MR_Fault(h, 1u);
        return;
      }
      h->tw.vx = s * v_ref;
      /* 本拍参考是否已结束（预判尾段进入拍） */
      s_prof_tail_enter = Motion_ProfileRefDoneNow();
    } else {
      const uint32_t t_now_sh = BSP_Time_ElapsedMs(h->t0);
      const float dt_sh = (float)(t_now_sh - h->t_prev) / 1000.0f;
      h->t_prev = t_now_sh;
      const float trav_s = MotionGeom_StartRampInputMm(s * Odom_GetDistance(),
                                                       DECEL_V_MIN_RATIO * vel_mm_s,
                                                       MOTION_ACCEL_MM_S2);
      h->tw.vx = s * Motion_VShape(MotionGeom_TrapSpeed(trav_s, stop_at - trav_s, vel_mm_s,
                                                        MOTION_ACCEL_MM_S2,
                                                        DECEL_V_MIN_RATIO * vel_mm_s),
                                   dt_sh);
    }
    /* cross-track 一周期积分：Δd·sin(航向残差)。Odom/HWT 读取均为纯读取无总线 I/O。 */
    {
      const float d_now = Odom_GetDistance();
      s_ct_mm = MotionGeom_CrossTrackStep(s_ct_mm,
                                          Wrap180(HWT_GetYawDeg() - s_yaw_ref),
                                          d_now - s_ct_d_prev);
      s_ct_d_prev = d_now;
    }
    /* 退化观测门：麦轮 4×3 逆解任取 3 行满秩，有效增量轮 <3 时平移两轴不可分辨
       （对角双轮的 Odom_GetLateral 为 vx±vy 混叠），此拍横修环不消费（vy=0），
       直行照常；有效观测恢复后自动接续。ct 模式（cx=）走 IMU+d 增量，不受此门影响。 */
    if (s_ct_mode != 0) {
      lat = (float)s_ct_mode * s_ct_mm;
    } else if (!Odom_HasLateralObservation()) {
      lat = 0.0f;
    } else {
      lat = Odom_GetLateral();
    }
    h->tw.w = HeadingWCorr();
    /* 横向位置闭环 + 限幅：|vy| <= min(0.5·|vx|, 100)，kl=0 时恒 0；
       用本周期实际下发的 tw.vx 做 cap。 */
    h->tw.vy = MotionGeom_LatVy(lat, s_lat_kp, h->tw.vx);
    /* 参考结束后的有界终端收尾：本调用只整形，完成裁决在下方。 */
    if (prof != 0u) {
      const uint32_t t_sh = BSP_Time_ElapsedMs(h->t0);
      Motion_ProfileTailPeakTrack(&h->tw, t_sh);
      /* 返回 2 = H4 拒绝：TailShape 已在下发之前故障停车，本拍不再发命令 */
      if (Motion_ProfileTailShape(&h->tw, t_sh) == 2u) { MR_Fault(h, 1u); return; }
    }
    {
      if (Motion_SendTwist(&h->tw, false) != MOTOR_BUS_OK) { MR_Fault(h, 1u); return; }
    }
    Odom_Update();                        /* 4 轮阻塞读约 25ms */
    /* 运行中新鲜度门：任一轮距最近成功读回超窗即停车返回失败 */
    if (Motion_WheelFreshFail(MOTION_WHEEL_FRESH_FAST_MS, "")) {
      (void)Motion_HaltChassis();
      MR_Fault(h, 0u);
      return;
    }
    {
      const float d = Odom_GetDistance();
      /* 反向截停（见 STRAIGHT_REVERSE_MM 注）：排在无进展探针之前 */
      if (s * d <= -STRAIGHT_REVERSE_MM) {
        Dbg_Printf("REVERSE d=%d t=%u\r\n", (int)d, (unsigned)BSP_Time_ElapsedMs(h->t0));
        (void)Motion_HaltChassis();
        MR_Fault(h, 0u);
        return;
      }
      /* 沿程进度裁决（候选专属）：超界或跟随偏差越预算立即故障停 */
      if (prof != 0u &&
          Motion_ProfileProgressCheck(s * d, goal, BSP_Time_ElapsedMs(h->t0)) != 0u) {
        MR_Fault(h, 1u);
        return;
      }
      /* 无进展探针：看里程增量本身，与段长/速度/挡位无关 */
      if (MotionGeom_NpStep(&h->np, (d >= 0.0f) ? d : -d, BSP_Time_ElapsedMs(h->t0)) != 0u) {
        /* 起步卡滞（武装前宽限超时）与段中卡滞分别报告 */
        Dbg_Printf("NPSTALL%s d=%d t=%u\r\n",
                   (h->np.trip_kind == 1u) ? "-START" : "",
                   (int)d, (unsigned)BSP_Time_ElapsedMs(h->t0));
        (void)Motion_HaltChassis();
        MR_Fault(h, 0u);
        return;
      }
      h->k = (uint8_t)(h->k + 1u);
      if (h->k >= 4u) {
        h->k = 0;
        Dbg_Printf("d=%d y=%d wc=%d ly=%d t=%u\r\n",
                   (int)d, (int)HWT_GetYawDeg(), (int)(h->tw.w * 1000.0f),
                   (int)lat, (unsigned)BSP_Time_ElapsedMs(h->t0));
      }
      if (prof != 0u) {
        /* 候选：判停 = **参考结束** + 有界终端尾段；H3 出口当拍即完成。 */
        if (Motion_ProfileDone() != 0u) {
          const uint8_t term = Motion_ProfileTerminalStep(s_prof_axis_tag, BSP_Time_ElapsedMs(h->t0));
          if (term == 1u) { Motion_ProfileTailFinish(); MR_ToStop(h, 0u); return; }
          if (term == 2u) { MR_Fault(h, 1u); return; }
        }
      } else if (s * d >= stop_at - Motion_StopPreview(s * h->tw.vx, 0u)) {
        /* 预览按命令域建模，超滚由 kc 吸收 */
        MR_ToStop(h, 0u);
        return;
      }
      {
        const uint32_t t_lim = (prof != 0u) ? s_prof_timeout_ms : (uint32_t)STRAIGHT_TIMEOUT_MS;
        if (BSP_Time_ElapsedMs(h->t0) > t_lim) {
          Dbg_Printf("TIMEOUT!\r\n");
          (void)Motion_HaltChassis();
          MR_Fault(h, 0u);
          return;
        }
      }
    }
    h->progress_mm = s * Odom_GetDistance();
    h->sample_ms = BSP_Time_GetMs();
    h->fb_valid = 1u;
    h->control_last_ms = h->sample_ms;
    /* 无显式延时：控制周期由步内 I/O（SetTwist 流式 + Odom_Update）决定，
       wait 0，下一拍由调度方按 next_due=now 喂入（无补跑、无追赶）。 */
    return;
  }
  case MR_STOP_BEGIN:
    MR_StepStopBeginTrans(h, prof);
    return;
  case MR_SOFT:
  case MR_SOFT_SEND:
  case MR_SOFT_READ:
    MR_StepSoft(h, MOTION_WHEEL_FRESH_FAST_MS);
    return;
  case MR_HALT:
  case MR_DRAIN:
  case MR_SETTLE:
    MR_StepHaltDrain(h);
    return;
  case MR_FINAL: {
    const MotorBusStatus_t halt_st = (MotorBusStatus_t)h->halt_st;
    s_ct_mm = MotionGeom_CrossTrackStep(s_ct_mm,
                                        Wrap180(HWT_GetYawDeg() - s_yaw_ref),
                                        Odom_GetDistance() - s_ct_d_prev);
    /* 三行 STOP 诊断打印（字段名与顺序保持一致） */
    Dbg_Printf("STOP d=%d y=%d ly=%d ct=%d\r\n",
               (int)Odom_GetDistance(), (int)HWT_GetYawDeg(),
               (int)Odom_GetLateral(), (int)s_ct_mm);
    Dbg_Printf("STOP ds vy_lat=%d LY=%d a=%d wok=%d\r\n",
               (int)h->tw.vy, (int)s_lat_seq,
               (int)Odom_GetAliveWheels(),
               (int)Odom_GetTrustedWheels());
    Dbg_Printf("STOP dw (w %d/%d/%d/%d)\r\n",
               (int)Odom_GetWheelDistance(0), (int)Odom_GetWheelDistance(1),
               (int)Odom_GetWheelDistance(2), (int)Odom_GetWheelDistance(3));
    print_rd_stats();
    if (prof != 0u) { Motion_ProfileEvidence(); }   /* 轨迹证据行（成功失败都打） */
    h->sample_ms = BSP_Time_GetMs();
    h->fb_valid = 1u;
    h->progress_mm = s * Odom_GetDistance();
    if (halt_st != MOTOR_BUS_OK || s_need_zero != 0u) {
      h->result = (uint8_t)MOTION_TIMEOUT;
      MR_Finish(h);
      return;
    }
    h->result = (uint8_t)MOTION_OK;
    MR_Finish(h);
    return;
  }
  case MR_STILL: {
    /* 完成证据门分片步进（StillBegin 已在 FINAL 调用） */
    const uint8_t prior = s_still.phase;
    const uint8_t result = Motion_StillStep();
    if (result == 2u) {
      if (prior != 0u) { h->wait_start = BSP_Time_GetMs(); h->wait_ms = MOTION_PROFILE_STILL_POLL_MS; }
      return;
    }
    if (result == 0u) {
      (void)Motion_HaltChassis();
      MR_FinalFail(h);
      return;
    }
    /* 候选到程门（在停车事务与停稳证据之后裁决：先有停稳证据，再谈到位）。 */
    if (Motion_ProfileArrivalOk(s * Odom_GetDistance(), goal) == 0u) {
      MR_FinalFail(h);
      return;
    }
    h->result = (uint8_t)MOTION_OK;
    MR_Finish(h);
    return;
  }
  case MR_FINISHED:
  default:
    return;
  }
}

/* ── LATERAL ── */
static void route_step_lateral(MotionRouteUnion_t *u)
{
  MotionRouteLateralCtx_t *ctx = &u->la;
  MotionRouteHead_t *h = &ctx->h;
  const float dist_mm = ctx->dist_mm;
  const float vel_mm_s = ctx->vel_mm_s;
  const float s = ctx->s;
  const float goal = ctx->goal;
  const uint8_t prof = h->prof;
  switch (h->step) {
  case MR_CHECK:
    if (!isfinite(dist_mm) || !isfinite(vel_mm_s)) { h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return; }
    /* 0 距离 = 空操作：先于 vel 守卫返回 OK */
    if (dist_mm == 0.0f) { h->result = (uint8_t)MOTION_OK; MR_Finish(h); return; }
    if (vel_mm_s <= 0.0f) { h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return; }
    /* 起步签名入口合同（与 Straight 同款） */
    if (Motion_StartContractOk() == 0u) {
      Dbg_Printf("START JERK sj=%lu min=%lu\r\n",
                 (unsigned long)lroundf(s_vel_jerk),
                 (unsigned long)lroundf((float)MOTION_START_JERK_MIN_MM_S3));
      h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return;
    }
    h->step = MR_PREP_RESET;
    return;
  case MR_PREP_RESET:
  case MR_PREP_WAIT:
  case MR_IMU_WAIT:
  case MR_PREP_READ:
    MR_StepPrep(h);
    return;
  case MR_BASELINE:
    /* 段前预检（与 Straight 同款）：四轮基准有界等待，缺轮拒绝启动 */
    if (MR_StepBaseline(h) == 0u) { return; }
    ctx->s = (dist_mm >= 0.0f) ? 1.0f : -1.0f;
    ctx->goal = ctx->s * dist_mm;         /* |dist| = 目标横向位移 */
    /* 七段轨迹模式：段首规划一次（未启用返回 OFF） */
    h->prof = Motion_ProfilePlanSegment("L", ctx->goal, vel_mm_s);
    if (h->prof == MOTION_PROFILE_SEG_REJECT) { h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return; }
    /* 兜底预算 = **宽裕背衬**（职责已让给无进展探针；取 2× 名义 + 梯形项 + 500ms）*/
    {
      const float v_floor = DECEL_V_MIN_RATIO * vel_mm_s;
      const uint32_t ramp_ms = (uint32_t)(((vel_mm_s / MOTION_ACCEL_MM_S2)
                                          + ((vel_mm_s - v_floor) / MOTION_ACCEL_MM_S2)) * 1000.0f);
      ctx->dur_ms = 2u * (uint32_t)((ctx->s * dist_mm) / vel_mm_s * 1000.0f) + ramp_ms + 500u;
    }
    if (h->prof == 0u) { Motion_VShapeReset(vel_mm_s); }   /* S 曲线状态段首重置（候选不叠 sj） */
    h->phase = (uint8_t)MOTION_ROUTE_START;
    h->step = MR_START;
    return;
  case MR_START: {
    ChassisTwist_t tw = { 0 };
    tw.vy = (prof != 0u) ? 0.0f : s * Motion_StartSpeed(vel_mm_s);   /* 候选首帧 = v(0) = 0 */
    /* 首发前重验启动证据 */
    if (Motion_WheelStartEvidenceOk() == 0u) {
      (void)Motion_HaltChassis();
      MR_Fault(h, 0u);
      return;
    }
    {
      const MotorBusStatus_t st = Motion_SendTwist(&tw, true);
      Dbg_Printf("GO lateral d=%d v=%d st=%d\r\n", (int)dist_mm, (int)vel_mm_s, (int)st);
      if (st != MOTOR_BUS_OK) {
        (void)Motion_HaltChassis();
        MR_Fault(h, 1u);
        return;
      }
    }
    h->t0 = BSP_Time_GetMs();
    h->t_prev = 0u;                     /* S 曲线 dt 用（与 t0 同源） */
    h->k = 0u;
    MotionGeom_NpInit(&h->np);          /* 无进展探针：里程基 = |Odom_GetLateral()| */
    h->yaw_guard_prev = HWT_GetYawDeg();
    ctx->wprev[0] = ctx->wprev[1] = ctx->wprev[2] = ctx->wprev[3] = 0.0f;
    ctx->tprev_fe = 0u;
    h->phase = (uint8_t)MOTION_ROUTE_CONTROL;
    h->step = MR_CONTROL;
    return;
  }
  case MR_CONTROL: {
    VofaConsole_Process();                /* 调参命令响应 */
    if (s_need_zero != 0u) {              /* 标定重置打断 */
      Dbg_Printf("ABORT lateral (rescale)\r\n");
      MR_ToStop(h, 1u);
      return;
    }
    {   /* IMU 航向健康守卫（六原语同款） */
      const float yaw_chk = HWT_GetYawDeg();
      if (Motion_YawGuard(h->yaw_guard_prev, yaw_chk, BSP_Time_ElapsedMs(h->t0)) != 0u) {
        (void)Motion_HaltChassis();
        MR_Fault(h, 0u);
        return;
      }
      h->yaw_guard_prev = yaw_chk;
    }
    /* 速度规划：距离律走梯形+可选 jerk 限制，七段轨迹模式按时间律采样。 */
    if (prof != 0u) {
      uint8_t pf_fault = MOTION_PROFILE_NONE;
      const float v_ref = Motion_ProfileStep(BSP_Time_ElapsedMs(h->t0), &pf_fault);
      if (pf_fault != MOTION_PROFILE_NONE) {
        Motion_ProfileEvidence();
        Dbg_Printf("PF fault c=%d t=%u\r\n", (int)pf_fault,
                   (unsigned)BSP_Time_ElapsedMs(h->t0));
        Motion_ProfileFailDiag("time");
        MR_Fault(h, 1u);
        return;
      }
      h->tw.vy = s * v_ref;
      s_prof_tail_enter = Motion_ProfileRefDoneNow();   /* 参考末拍预判（同直行） */
    } else {
      const uint32_t t_now_sh = BSP_Time_ElapsedMs(h->t0);
      const float dt_sh = (float)(t_now_sh - h->t_prev) / 1000.0f;
      h->t_prev = t_now_sh;
      const float traveled = MotionGeom_StartRampInputMm(s * Odom_GetLateral(),
                                                         DECEL_V_MIN_RATIO * vel_mm_s,
                                                         MOTION_ACCEL_MM_S2);
      /* 起步地板同 Motion_Straight：减小横移起步瞬态打滑 */
      h->tw.vy = s * Motion_VShape(MotionGeom_TrapSpeed(traveled, goal - traveled, vel_mm_s,
                                                        MOTION_ACCEL_MM_S2,
                                                        DECEL_V_MIN_RATIO * vel_mm_s),
                                   dt_sh);
    }
    h->tw.w = HeadingWCorr();                  /* 横移中保持航向锁 */
    /* 参考结束后的有界终端收尾：衰减航向修正 w */
    if (prof != 0u) {
      const uint32_t t_sh = BSP_Time_ElapsedMs(h->t0);
      Motion_ProfileTailPeakTrack(&h->tw, t_sh);
      /* 返回 2 = H4 拒绝：TailShape 已在下发之前故障停车，本拍不再发命令 */
      if (Motion_ProfileTailShape(&h->tw, t_sh) == 2u) { MR_Fault(h, 1u); return; }
    }
    if (Motion_SendTwist(&h->tw, false) != MOTOR_BUS_OK) { MR_Fault(h, 1u); return; }
    Odom_Update();                          /* 4 轮阻塞读约 25ms（横向闭环必需） */
    /* 运行中新鲜度门（与 Straight 同款，快拍窗口） */
    if (Motion_WheelFreshFail(MOTION_WHEEL_FRESH_FAST_MS, "")) {
      (void)Motion_HaltChassis();
      MR_Fault(h, 0u);
      return;
    }
    /* 控制周期 20ms 转 next_due 等待，下一相步读 lat 并判停 */
    h->wait_start = BSP_Time_GetMs();
    h->wait_ms = 20u;
    h->step = MR_CONTROL2;
    return;
  }
  case MR_CONTROL2: {
    const float lat = Odom_GetLateral();
    /* 候选模式反向截停 */
    if (prof != 0u && (s * lat) <= -MOTION_PROFILE_REVERSE_MM) {
      Motion_ProfileEvidence();
      Dbg_Printf("PF REVERSE p=%d t=%u\r\n", (int)(s * lat),
                 (unsigned)BSP_Time_ElapsedMs(h->t0));
      Motion_ProfileFailDiag("reverse");
      MR_Fault(h, 1u);
      return;
    }
    /* 沿程进度裁决（候选专属）：超界或跟随偏差越预算立即故障停 */
    if (prof != 0u &&
        Motion_ProfileProgressCheck(s * lat, goal, BSP_Time_ElapsedMs(h->t0)) != 0u) {
      MR_Fault(h, 1u);
      return;
    }
    /* 无进展兜底（与 Straight 同款实现）：判"还在不在走"，而非"该走多久"。 */
    if (MotionGeom_NpStep(&h->np, (lat >= 0.0f) ? lat : -lat, BSP_Time_ElapsedMs(h->t0)) != 0u) {
      Dbg_Printf("NPSTALL%s lat ly=%d t=%u\r\n",
                 (h->np.trip_kind == 1u) ? "-START" : "",
                 (int)lat, (unsigned)BSP_Time_ElapsedMs(h->t0));
      (void)Motion_HaltChassis();
      MR_Fault(h, 0u);
      return;
    }
    h->k = (uint8_t)(h->k + 1u);
    if (h->k >= 8u) {
      h->k = 0;
      {
        const uint32_t t_now = BSP_Time_ElapsedMs(h->t0);
        Dbg_Printf("lat y=%d ly=%d t=%u\r\n", (int)HWT_GetYawDeg(), (int)lat,
                   (unsigned)t_now);
        /* 滑移前兆观测量：四轮实测达成速率，由里程计读数差分得到 */
        if (ctx->tprev_fe != 0u) {
          const float dt = (float)(t_now - ctx->tprev_fe) / 1000.0f;
          if (dt > 0.001f) {
            Dbg_Printf("latw v=%d w=%d/%d/%d/%d\r\n", (int)h->tw.vy,
                       (int)((Odom_GetWheelDistance(0) - ctx->wprev[0]) / dt),
                       (int)((Odom_GetWheelDistance(1) - ctx->wprev[1]) / dt),
                       (int)((Odom_GetWheelDistance(2) - ctx->wprev[2]) / dt),
                       (int)((Odom_GetWheelDistance(3) - ctx->wprev[3]) / dt));
          }
        }
        {
          int i;
          for (i = 0; i < 4; i++) { ctx->wprev[i] = Odom_GetWheelDistance((uint8_t)i); }
        }
        ctx->tprev_fe = t_now;
      }
    }
    if (prof != 0u) {
      /* 候选：判停 = **参考结束** + 有界终端尾段（到位/停稳由段末的门裁决） */
      if (Motion_ProfileDone() != 0u) {
        const uint8_t term = Motion_ProfileTerminalStep(s_prof_axis_tag, BSP_Time_ElapsedMs(h->t0));
        if (term == 1u) { MR_ToStop(h, 0u); return; }
        if (term == 2u) { MR_Fault(h, 1u); return; }
      }
    } else if (s * lat >= goal - Motion_StopPreview(s * h->tw.vy, 0u)) {
      /* 柔停超滚由 kc 吸收 */
      MR_ToStop(h, 0u);
      return;
    }
    {
      const uint32_t t_lim = (prof != 0u) ? s_prof_timeout_ms : ctx->dur_ms;
      if (BSP_Time_ElapsedMs(h->t0) >= t_lim) { /* 兜底超时：里程计失效 → 按失败处理 */
        Dbg_Printf("TIMEOUT lat (odometry not arrived)\r\n");
        (void)Motion_HaltChassis();
        MR_Fault(h, 0u);
        return;
      }
    }
    h->progress_mm = s * lat;
    h->sample_ms = BSP_Time_GetMs();
    h->fb_valid = 1u;
    h->control_last_ms = h->sample_ms;
    h->step = MR_CONTROL;                 /* 回控制半步（无显式等待） */
    return;
  }
  case MR_STOP_BEGIN:
    MR_StepStopBeginTrans(h, prof);
    return;
  case MR_SOFT:
  case MR_SOFT_SEND:
  case MR_SOFT_READ:
    MR_StepSoft(h, MOTION_WHEEL_FRESH_FAST_MS);
    return;
  case MR_HALT:
  case MR_DRAIN:
  case MR_SETTLE:
    MR_StepHaltDrain(h);
    return;
  case MR_FINAL: {
    const MotorBusStatus_t halt_st = (MotorBusStatus_t)h->halt_st;
    Dbg_Printf("STOP lat y=%d ly=%d\r\n", (int)HWT_GetYawDeg(), (int)Odom_GetLateral());
    if (prof != 0u) { Motion_ProfileEvidence(); }
    h->sample_ms = BSP_Time_GetMs();
    h->fb_valid = 1u;
    h->progress_mm = s * Odom_GetLateral();
    if (halt_st != MOTOR_BUS_OK || s_need_zero != 0u) {
      h->result = (uint8_t)MOTION_TIMEOUT;
      MR_Finish(h);
      return;
    }
    h->result = (uint8_t)MOTION_OK;
    MR_Finish(h);
    return;
  }
  case MR_STILL: {
    const uint8_t prior = s_still.phase;
    const uint8_t result = Motion_StillStep();
    if (result == 2u) {
      if (prior != 0u) { h->wait_start = BSP_Time_GetMs(); h->wait_ms = MOTION_PROFILE_STILL_POLL_MS; }
      return;
    }
    if (result == 0u) {
      (void)Motion_HaltChassis();
      MR_FinalFail(h);
      return;
    }
    if (Motion_ProfileArrivalOk(s * Odom_GetLateral(), goal) == 0u) {
      MR_FinalFail(h);
      return;
    }
    h->result = (uint8_t)MOTION_OK;
    MR_Finish(h);
    return;
  }
  case MR_FINISHED:
  default:
    return;
  }
}

static MotionStatus_t motion_straight_impl(float dist_mm, float vel_mm_s)
{
  /* 阻塞 API：循环调 step 直到完成/失败（循环体在 motion_route.c） */
  return MotionRoute_RunBlocking(MOTION_ROUTE_STRAIGHT, dist_mm, vel_mm_s, 0.0f);
}

static MotionStatus_t motion_lateral_impl(float dist_mm, float vel_mm_s)
{
  return MotionRoute_RunBlocking(MOTION_ROUTE_LATERAL, dist_mm, vel_mm_s, 0.0f);
}
