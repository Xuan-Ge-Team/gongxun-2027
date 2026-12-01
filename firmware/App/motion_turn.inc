/* ------------------------------------------------------------------
 * 直行旋转与原地转的逐拍路线步、路线类型调度
 * 本文件由 motion.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* ── MTURN ──
   返回值 = 生效 kind：fwd=0 纯旋转委托 TURN（union 同体切换，保持同代次单操作）。 */
static uint8_t route_step_mturn(MotionRouteUnion_t *u)
{
  MotionRouteMturnCtx_t *ctx = &u->mt;
  MotionRouteHead_t *h = &ctx->h;
  const float fwd_mm = ctx->fwd_mm;
  const float yaw_delta_deg = ctx->yaw_delta_deg;
  const float vel_mm_s = ctx->vel_mm_s;
  const float dir = ctx->dir;
  const float stop_at = ctx->stop_at;
  const float yaw_start = ctx->yaw_start;
  switch (h->step) {
  case MR_CHECK:
    if (!isfinite(fwd_mm) || !isfinite(yaw_delta_deg) || !isfinite(vel_mm_s)) {
      h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return MOTION_ROUTE_MTURN;
    }
    /* 空操作判据：两参数都 0（对齐 SEG_MTURN 段语义）；fwd=0 纯旋转委托 Turn。 */
    if ((fwd_mm == 0.0f) && (yaw_delta_deg == 0.0f)) {
      h->result = (uint8_t)MOTION_OK; MR_Finish(h); return MOTION_ROUTE_MTURN;
    }
    if (fwd_mm == 0.0f) {
      /* 委托：同 union / 同代次切换至 TURN 状态机 */
      {
        MotionRouteHead_t *th = &u->tu.h;
        const uint8_t cancel = h->cancel;
        const uint32_t gen = h->operation_generation;
        const uint8_t phase = h->phase;
        memset(&u->tu, 0, sizeof(u->tu));
        th->active = 1u;                    /* 委托后机器继续在途 */
        th->operation_generation = gen;
        th->cancel = cancel;
        th->phase = phase;
      }
      u->tu.delta_deg = yaw_delta_deg;
      return MOTION_ROUTE_TURN;
    }
    if (vel_mm_s <= 0.0f) { h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return MOTION_ROUTE_MTURN; }
    /* 起步签名入口合同（与 Straight 同款） */
    if (Motion_StartContractOk() == 0u) {
      Dbg_Printf("START JERK sj=%lu min=%lu\r\n",
                 (unsigned long)lroundf(s_vel_jerk),
                 (unsigned long)lroundf((float)MOTION_START_JERK_MIN_MM_S3));
      h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return MOTION_ROUTE_MTURN;
    }
    ctx->dir = (fwd_mm > 0.0f) ? 1.0f : -1.0f;   /* +1 前向 / −1 倒退（沿出发车头方向） */
    ctx->dist = fwd_mm * ctx->dir;               /* 行程 |fwd| */
    h->step = MR_PREP_RESET;
    return MOTION_ROUTE_MTURN;
  case MR_PREP_RESET:
  case MR_PREP_WAIT:
  case MR_IMU_WAIT:
  case MR_PREP_READ:
    MR_StepPrep(h);
    return MOTION_ROUTE_MTURN;
  case MR_BASELINE:
    /* 段前预检（与 Straight 同款）：四轮基准有界等待，缺轮拒绝启动 */
    if (MR_StepBaseline(h) == 0u) { return MOTION_ROUTE_MTURN; }
    ctx->yaw_start = s_yaw_ref;                   /* 场系直线 = 出发车头方向 */
    ctx->yaw_target = ctx->yaw_start + yaw_delta_deg;
    /* 旋转日程 = 全段线性 */
    {
      float coast = s_coast_move * vel_mm_s;
      if (coast > ctx->dist - 1.0f) { coast = ctx->dist - 1.0f; }
      if (coast < 0.0f)        { coast = 0.0f; }
      ctx->stop_at = ctx->dist - coast;
    }
    Motion_VShapeReset(vel_mm_s);           /* S 曲线状态段首重置（sj=0 时无副作用） */
    h->phase = (uint8_t)MOTION_ROUTE_START;
    h->step = MR_START;
    return MOTION_ROUTE_MTURN;
  case MR_START: {
    ChassisTwist_t tw = { 0 };
    tw.vx = dir * Motion_StartSpeed(vel_mm_s);
    /* 首发前重验启动证据 */
    if (Motion_WheelStartEvidenceOk() == 0u) {
      (void)Motion_HaltChassis();
      MR_Fault(h, 0u);
      return MOTION_ROUTE_MTURN;
    }
    {
      const MotorBusStatus_t st = Motion_SendTwist(&tw, true);
      Dbg_Printf("GO mturn f=%d dy=%d v=%d h0=%d st=%d\r\n",
                 (int)fwd_mm, (int)yaw_delta_deg, (int)vel_mm_s, (int)h->h0, (int)st);
      if (st != MOTOR_BUS_OK) {
        (void)Motion_HaltChassis();
        MR_Fault(h, 1u);
        return MOTION_ROUTE_MTURN;
      }
    }
    /* dt 必须同一时基：t_now = ElapsedMs(t0)（相对值），t_prev 初值 0，防混算回绕。 */
    h->t0 = BSP_Time_GetMs();
    h->t_prev = 0u;
    ctx->prog = 0.0f;                     /* 朝目标方向的进度（指令积分，抗空转多计） */
    ctx->d_prev = 0.0f; ctx->l_prev = 0.0f;
    ctx->field_fwd = 0.0f;                /* 场系沿程累计（物理进展校验用） */
    ctx->field_lat = 0.0f;                /* 场系横向累计偏差（闭环输入兼 STOP 探针 fl=） */
    MotionGeom_NpInit(&h->np);            /* 无进展探针，里程基 = dir·field_fwd */
    h->k = 0u;
    h->yaw_guard_prev = HWT_GetYawDeg();
    h->phase = (uint8_t)MOTION_ROUTE_CONTROL;
    h->step = MR_CONTROL;
    return MOTION_ROUTE_MTURN;
  }
  case MR_CONTROL: {
    VofaConsole_Process();
    if (s_need_zero != 0u) {
      Dbg_Printf("ABORT mturn (rescale)\r\n");
      MR_ToStop(h, 1u);
      return MOTION_ROUTE_MTURN;
    }
    {   /* IMU 航向健康守卫（六原语同款）：yaw 冻结时 prog 照常推进、段会"空转到判停"。 */
      const float yaw_chk = HWT_GetYawDeg();
      if (Motion_YawGuard(h->yaw_guard_prev, yaw_chk, BSP_Time_ElapsedMs(h->t0)) != 0u) {
        (void)Motion_HaltChassis();
        MR_Fault(h, 0u);
        return MOTION_ROUTE_MTURN;
      }
      h->yaw_guard_prev = yaw_chk;
    }
    /* t_now/dt 上提本拍开头：S 曲线与指令积分共用同一个拍时刻（时基纪律见段首注）。 */
    {
      const uint32_t t_now = BSP_Time_ElapsedMs(h->t0);
      const float dt = (float)(t_now - h->t_prev) / 1000.0f;
      const float yaw_now = HWT_GetYawDeg();
      const float phi   = Wrap180(yaw_now - yaw_start);       /* 已转角 */
      /* 旋转日程 = 全段线性；归一化分母为 stop_at。 */
      float s = (stop_at > 0.5f) ? (ctx->prog / stop_at) : 1.0f;
      if (s > 1.0f) { s = 1.0f; }
      if (s < 0.0f) { s = 0.0f; }
      const float tgt = yaw_start + yaw_delta_deg * s;
      float w = s_turn_kp * Wrap180(tgt - yaw_now);           /* 转弯 P 环同款 */
      if (w > s_turn_w_max)      { w = s_turn_w_max; }
      else if (w < -s_turn_w_max){ w = -s_turn_w_max; }
      h->t_prev = t_now;
      const float prog_sh_mt = MotionGeom_StartRampInputMm(ctx->prog,
                                                           DECEL_V_MIN_RATIO * vel_mm_s,
                                                           MOTION_ACCEL_MM_S2);
      const float v_along = Motion_VShape(
          MotionGeom_TrapSpeed(prog_sh_mt, stop_at - prog_sh_mt, vel_mm_s,
                               MOTION_ACCEL_MM_S2, DECEL_V_MIN_RATIO * vel_mm_s),
          dt);
      const float a_f = dir * v_along;
      const float d_now = Odom_GetDistanceRaw();
      const float l_now = Odom_GetLateralRaw();
      const float dd = d_now - ctx->d_prev;
      const float dl = l_now - ctx->l_prev;
      const float c  = MotionGeom_CosDeg(phi);
      const float sn = MotionGeom_SinDeg(phi);
      ctx->d_prev = d_now; ctx->l_prev = l_now;
      ctx->field_fwd += dd * c  - dl * sn;              /* 体→场：R(φ)·(Δd,Δl) 沿程分量 */
      ctx->field_lat += dd * sn + dl * c;               /* 体→场：R(φ)·(Δd,Δl) 横向分量 */
      /* 场系横向闭环：原始里程的体坐标增量旋转到场系累计，再用与直行同一条 kl 环修正
         （限幅口径按本周期实际下发的 a_f）。 */
      const float v_lat = MotionGeom_LatVy(ctx->field_lat, s_lat_kp, a_f);
      /* 场系速度 = (dir·vel_local, v_lat)（沿出发车头方向 + 横向纠偏）⇒ 车体系分解 R(−φ) */
      h->tw.vx = a_f * c + v_lat * sn;
      h->tw.vy = -a_f * sn + v_lat * c;
      h->tw.w  = w;
      if (Motion_SendTwist(&h->tw, false) != MOTOR_BUS_OK) { MR_Fault(h, 1u); return MOTION_ROUTE_MTURN; }
      Odom_Update();
      /* 运行中新鲜度门（与 Straight 同款，快拍窗口） */
      if (Motion_WheelFreshFail(MOTION_WHEEL_FRESH_FAST_MS, "")) {
        (void)Motion_HaltChassis();
        MR_Fault(h, 0u);
        return MOTION_ROUTE_MTURN;
      }
      /* 朝目标的进度：指令积分 prog += dir·(vx·cosφ − vy·sinφ)·dt（代数恒 = ∫v_along·dt）。 */
      ctx->prog += dir * (h->tw.vx * c - h->tw.vy * sn) * dt;
      /* 无进展探针：看 dir·field_fwd 的增量本身，被挡 2s 即停。 */
      if (MotionGeom_NpStep(&h->np, dir * ctx->field_fwd, t_now) != 0u) {
        Dbg_Printf("NPSTALL%s od=%d fl=%d t=%u\r\n",
                   (h->np.trip_kind == 1u) ? "-START" : "",
                   (int)(dir * ctx->field_fwd), (int)ctx->field_lat, (unsigned)t_now);
        (void)Motion_HaltChassis();
        MR_Fault(h, 0u);
        return MOTION_ROUTE_MTURN;
      }
      /* 读成功率守卫（与 Motion_Move 同）：某轮应答 < 峰值 70% ⇒ 位移不可信 ⇒ 安全停车。 */
      if ((h->k % 4u) == 3u) {
        uint16_t rd_ok[4], rd_to[4], rd_mm[4], rd_cr[4];
        uint16_t mx = 0u, mn = 0xFFFFu;
        uint8_t ww;
        for (ww = 0u; ww < 4u; ww++) {
          Odom_GetReadStats(ww, &rd_ok[ww], &rd_to[ww], &rd_mm[ww], &rd_cr[ww]);
          if (rd_ok[ww] > mx) { mx = rd_ok[ww]; }
          if (rd_ok[ww] < mn) { mn = rd_ok[ww]; }
        }
        if ((mx >= 20u) && ((uint32_t)mn * 10u < (uint32_t)mx * 7u)) {
          Dbg_Printf("ODOM FAULT r=%u/%u/%u/%u\r\n",
                     (unsigned)rd_ok[0], (unsigned)rd_ok[1],
                     (unsigned)rd_ok[2], (unsigned)rd_ok[3]);
          (void)Motion_HaltChassis();
          MR_Fault(h, 0u);
          return MOTION_ROUTE_MTURN;
        }
      }
      /* 物理进展校验：指令积分 vs 里程计沿程投影。 */
      if (MotionGeom_MturnSlipFault(ctx->prog, dir * ctx->field_fwd, stop_at) != 0u) {
        Dbg_Printf("MTSLIP p=%d od=%d fl=%d\r\n",
                   (int)ctx->prog, (int)(dir * ctx->field_fwd), (int)ctx->field_lat);
        (void)Motion_HaltChassis();
        MR_Fault(h, 0u);
        return MOTION_ROUTE_MTURN;
      }
      h->k = (uint8_t)(h->k + 1u);
      if (h->k >= 4u) {
        h->k = 0;
        Dbg_Printf("mt d=%d p=%d phi=%d fl=%d w=%d t=%u\r\n",
                   (int)Odom_GetDistanceRaw(), (int)ctx->prog, (int)phi, (int)ctx->field_lat,
                   (int)(w * 1000.0f), (unsigned)t_now);
      }
      if (ctx->prog >= stop_at) {
        /* 终值：停车前快照（p=/pf= 分别为指令积分与里程计投影）。 */
        ctx->p_break = ctx->prog;
        ctx->od_break = dir * ctx->field_fwd;
        MR_ToStop(h, 0u);
        return MOTION_ROUTE_MTURN;
      }
      if (t_now > STRAIGHT_TIMEOUT_MS) {
        Dbg_Printf("TIMEOUT!\r\n");
        (void)Motion_HaltChassis();
        MR_Fault(h, 0u);
        return MOTION_ROUTE_MTURN;
      }
      h->progress_mm = ctx->prog;
      h->progress_deg = phi;
      h->sample_ms = BSP_Time_GetMs();
      h->fb_valid = 1u;
      h->control_last_ms = h->sample_ms;
    }
    return MOTION_ROUTE_MTURN;
  }
  case MR_STOP_BEGIN:
    MR_StepStopBeginHalt(h);
    return MOTION_ROUTE_MTURN;
  case MR_HALT:
  case MR_DRAIN:
  case MR_SETTLE:
    MR_StepHaltDrain(h);
    return MOTION_ROUTE_MTURN;
  case MR_FINAL: {
    const MotorBusStatus_t halt_st = (MotorBusStatus_t)h->halt_st;
    const float p_break = ctx->p_break;
    const float od_break = ctx->od_break;
    Dbg_Printf("STOP mt p=%d pf=%d yaw=%d dy=%d fl=%d\r\n",
               (int)p_break, (int)od_break,
               (int)HWT_GetYawDeg(), (int)Wrap180(HWT_GetYawDeg() - yaw_start),
               (int)ctx->field_lat);
    Dbg_Printf("STOP mtw a=%d wok=%d (w %d/%d/%d/%d)\r\n",
               (int)Odom_GetAliveWheels(), (int)Odom_GetTrustedWheels(),
               (int)Odom_GetWheelDistance(0), (int)Odom_GetWheelDistance(1),
               (int)Odom_GetWheelDistance(2), (int)Odom_GetWheelDistance(3));
    print_rd_stats();
    h->sample_ms = BSP_Time_GetMs();
    h->fb_valid = 1u;
    if (halt_st != MOTOR_BUS_OK || s_need_zero != 0u) {
      h->result = (uint8_t)MOTION_TIMEOUT;
      MR_Finish(h);
      return MOTION_ROUTE_MTURN;
    }
    /* 走廊随体转进（与 Motion_Turn 同契约）——只在**正常到位**路径推进。 */
    if (s_need_zero == 0u) { s_yaw_ref = ctx->yaw_target; }
    h->result = (uint8_t)MOTION_OK;
    MR_Finish(h);
    return MOTION_ROUTE_MTURN;
  }
  case MR_SOFT:
  case MR_SOFT_SEND:
  case MR_SOFT_READ:
  case MR_STILL:
  case MR_FINISHED:
  default:
    /* MTURN 不接柔停、无候选停稳门 */
    return MOTION_ROUTE_MTURN;
  }
}

/* ── TURN ── */
static void route_step_turn(MotionRouteUnion_t *u)
{
  MotionRouteTurnCtx_t *ctx = &u->tu;
  MotionRouteHead_t *h = &ctx->h;
  const float delta_deg = ctx->delta_deg;
  const float ref0 = ctx->ref0;
  const float target_abs = ctx->target_abs;
  switch (h->step) {
  case MR_CHECK:
    if (!isfinite(delta_deg)) { h->result = (uint8_t)MOTION_PARAM; MR_Finish(h); return; }
    if (delta_deg == 0.0f) { h->result = (uint8_t)MOTION_OK; MR_Finish(h); return; }
    if (s_turn_alpha > 0.0f && s_omega_jerk > 0.0f &&
        MotionStop_Duration(s_turn_w_max, s_turn_alpha, s_omega_jerk) >
        MOTION_SOFT_STOP_MAX_S) {
      /* Do not suppress preview at cruise and suddenly enable it near the
       * endpoint: that creates a discontinuous braking horizon. */
      Dbg_Printf("SOFTSTOP CONFIG kw/al/wj\r\n");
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
    /* 段前预检（与 Straight 同款）：原地转轮端反馈用于对账，预检同时拦截起步前失联。 */
    if (MR_StepBaseline(h) == 0u) { return; }
    h->phase = (uint8_t)MOTION_ROUTE_START;
    h->step = MR_START;
    return;
  case MR_START:
    /* 首发前重验启动证据 */
    if (Motion_WheelStartEvidenceOk() == 0u) {
      (void)Motion_HaltChassis();
      MR_Fault(h, 0u);
      return;
    }
    ctx->dir = (delta_deg > 0.0f) ? 1.0f : -1.0f;
    ctx->ref0 = s_yaw_ref;
    ctx->target_abs = ctx->ref0 + delta_deg - ctx->dir * s_turn_lead;  /* 预扣停机滞后 */
    h->t0 = BSP_Time_GetMs();
    /* dt 必须与 t0 同一相对时基，t_prev 初值 0 */
    h->t_prev = 0u;
    h->k = 0u;
    ctx->o = 0u;
    ctx->yaw_prev = 0.0f;    /* 堵转探针：上次打印时的转角 */
    ctx->stall = 0u;         /* 连续无进展次数 */
    ctx->stall_chk = 0u;     /* 首次打印无基准，跳过比较 */
    Dbg_Printf("GO turn=%d h0=%d\r\n", (int)delta_deg, (int)h->h0);
    h->yaw_guard_prev = HWT_GetYawDeg();
    /* wj+al starts from rest; wj=0 retains the existing angular floor. */
    Motion_WShapeReset((s_omega_jerk > 0.0f && s_turn_alpha > 0.0f) ?
                       0.0f : ctx->dir * Motion_GetTurnWMin());
    h->phase = (uint8_t)MOTION_ROUTE_CONTROL;
    h->step = MR_CONTROL;
    return;
  case MR_CONTROL: {
    VofaConsole_Process();                /* 调参命令响应 */
    if (s_need_zero != 0u) {              /* 标定重置（s=/z=）打断 */
      Dbg_Printf("ABORT turn (rescale)\r\n");
      MR_ToStop(h, 1u);
      return;
    }
    {   /* IMU 航向健康守卫（六原语同款）：转弯的进度反馈就是 yaw 本身。 */
      const float yaw_chk = HWT_GetYawDeg();
      if (Motion_YawGuard(h->yaw_guard_prev, yaw_chk, BSP_Time_ElapsedMs(h->t0)) != 0u) {
        (void)Motion_HaltChassis();
        MR_Fault(h, 0u);
        return;
      }
      h->yaw_guard_prev = yaw_chk;
    }
    {
      /* ω 通道 S 曲线的 dt（与 t0 同源、t_prev 初值 0 —— 时基纪律见段首注）。 */
      const uint32_t t_now_w = BSP_Time_ElapsedMs(h->t0);
      const float dt_w = (float)(t_now_w - h->t_prev) / 1000.0f;
      const float err = Wrap180(target_abs - HWT_GetYawDeg());   /* 剩余角（wrap 安全） */
      const float w_max = s_turn_w_max;
      const float w_min = Motion_GetTurnWMin();            /* 下限随上限比例缩放，恒 ≤ max（单一真源） */
      const float alpha = s_turn_alpha;
      const float a_err   = (err < 0.0f) ? -err : err;
      const float a_delta = (delta_deg < 0.0f) ? -delta_deg : delta_deg;
      /* 已转角必须去掉 l= 的预扣（见 MotionGeom_TurnProgressDeg） */
      const float turned  = MotionGeom_TurnProgressDeg(a_delta, s_turn_lead, a_err);
      float w_cmd;
      h->t_prev = t_now_w;
      if (alpha > 0.0f) {
        /* 角域梯形整形（α=0 时走下方纯 P 路径） */
        w_cmd = MotionGeom_TrapOmega(MotionGeom_TurnRampInputDeg(turned, w_min, alpha),
                                     a_err, w_max, alpha, w_min);
        if (err < 0.0f) { w_cmd = -w_cmd; }
      } else {
        w_cmd = s_turn_kp * err;
        if (w_cmd > w_max) { w_cmd = w_max; }
        else if (w_cmd < -w_max) { w_cmd = -w_max; }
        if (w_cmd > 0.0f && w_cmd < w_min) { w_cmd = w_min; }      /* 近目标防爬行 */
        else if (w_cmd < 0.0f && w_cmd > -w_min) { w_cmd = -w_min; }
      }
      /* ω 通道 S 曲线（wj=0 直通）：整形在前、wd= 阻尼在后 */
      w_cmd = Motion_WShape(w_cmd, dt_w);
      /* 输出复限幅（wj=0 时无副作用） */
      if (w_cmd > w_max)       { w_cmd = w_max; }
      else if (w_cmd < -w_max) { w_cmd = -w_max; }
      /* 角速度阻尼（kd=0 时跳过）：先求和再限幅 */
      if (s_omega_kd > 0.0f) {
        w_cmd -= s_omega_kd * HWT_GetOmega() * MOTION_DEG2RAD;
        if (w_cmd > w_max) { w_cmd = w_max; }
        else if (w_cmd < -w_max) { w_cmd = -w_max; }
      }
      ctx->err = err;
      ctx->w_cmd = w_cmd;
      {
        ChassisTwist_t tw = { 0 };
        tw.w = w_cmd;
        if (Motion_SendTwist(&tw, false) != MOTOR_BUS_OK) { MR_Fault(h, 1u); return; }
      }
    }
    /* 控制周期 20ms 转 next_due 等待 */
    h->wait_start = BSP_Time_GetMs();
    h->wait_ms = 20u;
    h->step = MR_CONTROL2;
    return;
  }
  case MR_CONTROL2: {
    /* 里程计轮询（每 4 周期 ≈250ms 一次）：单次增量 ≈0.18 圈，在跨圈判据安全区内 */
    ctx->o = (uint8_t)(ctx->o + 1u);
    if (ctx->o >= 4u) { ctx->o = 0; Odom_Update(); }
    /* 运行中新鲜度门：每拍用缓存戳只读检查（慢拍窗） */
    if (Motion_WheelFreshFail(MOTION_WHEEL_FRESH_SLOW_MS, "")) {
      (void)Motion_HaltChassis();
      MR_Fault(h, 0u);
      return;
    }
    h->k = (uint8_t)(h->k + 1u);
    if (h->k >= 4u) {
      const float yaw_now = Wrap180(HWT_GetYawDeg() - ref0);
      const float err = ctx->err;
      const float w_cmd = ctx->w_cmd;
      h->k = 0;
      Dbg_Printf("yaw=%d wc=%d t=%u\r\n", (int)yaw_now,
                 (int)(w_cmd * 1000.0f), (unsigned)BSP_Time_ElapsedMs(h->t0));
      /* 堵转探针：满指令但航向不动 */
      if (ctx->stall_chk != 0u) {
        float dyaw = Wrap180(yaw_now - ctx->yaw_prev);   /* 先 wrap：跨 ±180 卷绕点防漏报 */
        const float aw   = (w_cmd < 0.0f) ? -w_cmd : w_cmd;
        if (dyaw < 0.0f) { dyaw = -dyaw; }
        {
          const float w_max = s_turn_w_max;
          const float alpha = s_turn_alpha;
          const float a_err = (err < 0.0f) ? -err : err;
          const float a_delta = (delta_deg < 0.0f) ? -delta_deg : delta_deg;
          const float turned = MotionGeom_TurnProgressDeg(a_delta, s_turn_lead, a_err);
          uint8_t armed;
          if (alpha > 0.0f) {
            armed = MotionGeom_TurnStallArmed(turned,
                      MotionGeom_TurnSchedDeg(BSP_Time_ElapsedMs(h->t0), w_max, alpha), a_err);
          } else {
            armed = (aw >= 0.9f * w_max) ? 1u : 0u;
          }
          if (dyaw < 1.0f && armed != 0u) {
            ctx->stall = (uint8_t)(ctx->stall + 1u);
            if (ctx->stall == 5u) {
              Dbg_Printf("STALL yaw=%d err=%d wc=%d t=%u\r\n", (int)yaw_now, (int)err,
                         (int)(w_cmd * 1000.0f), (unsigned)BSP_Time_ElapsedMs(h->t0));
              /* STALL 伴随行：输出角速度与堵转计数（保持原 STALL 行字段顺序不变） */
              Dbg_Printf("STW w=%d n=%u\r\n", (int)(HWT_GetOmega() * 10.0f),
                         (unsigned)HWT_GetOmegaFrameCount());
            }
            /* 自动退出：连续 ≈2.9s 满指令无进展 ⇒ 判死堵转（**绝不能只 break**）。 */
            if (ctx->stall > 12u) {
              Dbg_Printf("TURN ABORT stall\r\n");
              (void)Motion_HaltChassis();
              MR_Fault(h, 0u);
              return;
            }
          } else {
            ctx->stall = 0;
          }
        }
      }
      ctx->yaw_prev = yaw_now;
      ctx->stall_chk = 1u;
    }
    {
      const float err = ctx->err;
      const float w_cmd = ctx->w_cmd;
      if (MotionGeom_TurnDone(err, s_turn_lead +
            Motion_StopPreview(w_cmd < 0.0f ? -w_cmd : w_cmd, 1u) *
            MOTIONGEOM_OMEGA_RAD2DEG) != 0u) { MR_ToStop(h, 0u); return; }
    }
    /* 判停走残差幅值进入容差，不得改用 dir * err <= 0（防折绕首拍误退） */
    if (BSP_Time_ElapsedMs(h->t0) > TURN_TIMEOUT_MS) {
      Dbg_Printf("TIMEOUT!\r\n");
      /* 与 Motion_Straight 超时同款处置：停车后返回 TIMEOUT；**不推进** s_yaw_ref。 */
      (void)Motion_HaltChassis();
      MR_Fault(h, 0u);
      return;
    }
    h->progress_deg = Wrap180(HWT_GetYawDeg() - ref0);
    h->sample_ms = BSP_Time_GetMs();
    h->fb_valid = 1u;
    h->control_last_ms = h->sample_ms;
    h->step = MR_CONTROL;                 /* 下一拍回到控制半步（无显式等待） */
    return;
  }
  case MR_STOP_BEGIN:
    MR_StepStopBeginResult1(h);
    return;
  case MR_SOFT:
  case MR_SOFT_SEND:
  case MR_SOFT_READ:
    MR_StepSoft(h, MOTION_WHEEL_FRESH_SLOW_MS);
    return;
  case MR_HALT:
  case MR_DRAIN:
  case MR_SETTLE:
    MR_StepHaltDrain(h);
    return;
  case MR_FINAL: {
    const MotorBusStatus_t halt_st = (MotorBusStatus_t)h->halt_st;
    /* 转弯健康度探针（不含平移）：imu/odom/abs/df/ly 字段顺序固定 */
    Dbg_Printf("STOP imu=%d odom=%d abs=%d df=%d ly=%d a=%d wok=%d\r\n",
               (int)Wrap180(HWT_GetYawDeg() - ref0),
               (int)(Odom_GetYawChange() * 57.29578f), (int)Wrap180(HWT_GetYawDeg()),
               (int)Odom_GetDistance(), (int)Odom_GetLateral(), (int)Odom_GetAliveWheels(),
               (int)Odom_GetTrustedWheels());
    print_rd_stats();
    h->sample_ms = BSP_Time_GetMs();
    {
      /* 转角校验（miss 用 Wrap180 取差，180° 档不误报） */
      const float turned = Wrap180(HWT_GetYawDeg() - ref0);
      const float miss   = Wrap180(delta_deg - turned);
      h->fb_valid = 1u;
      h->progress_deg = turned;
      if (halt_st != MOTOR_BUS_OK || s_need_zero != 0u) {
        h->result = (uint8_t)MOTION_TIMEOUT;
        MR_Finish(h);
        return;
      }
      if (miss > TURN_MISS_DEG || miss < -TURN_MISS_DEG) {
        Dbg_Printf("TURN MISS cmd=%d got=%d miss=%d -> abort\r\n",
                   (int)delta_deg, (int)turned, (int)miss);
        h->result = (uint8_t)MOTION_TIMEOUT;
        MR_Finish(h);
        return;
      }
    }
    s_yaw_ref += delta_deg;   /* 走廊基准按"指令角"推进：转弯误差留待下段直行自动纠正 */
    h->result = (uint8_t)MOTION_OK;
    MR_Finish(h);
    return;
  }
  case MR_STILL:                           /* Turn 无候选停稳门 */
  case MR_FINISHED:
  default:
    return;
  }
}

/* 调度入口（motion_route.c 的 Tick / RunBlocking 调用；返回生效 kind）。 */
uint8_t MotionRoute_KindStep(uint8_t kind, MotionRouteUnion_t *u)
{
  switch (kind) {
  case MOTION_ROUTE_STRAIGHT: route_step_straight(u); return kind;
  case MOTION_ROUTE_LATERAL:  route_step_lateral(u);  return kind;
  case MOTION_ROUTE_TURN:     route_step_turn(u);     return kind;
  case MOTION_ROUTE_MTURN:    return route_step_mturn(u);
  default:                    return kind;
  }
}

/* 每次最多一个 Chassis/Odom/WaitIdle 有界批操作：
   步内 Halt 延后登记；步后 halt_requested 且尚未进停车段则转入停车核。
   底层批操作自身的有界等待保留，不宣称单轮事务或硬实时。 */
uint8_t MotionRoute_KindAdvance(uint8_t kind, MotionRouteUnion_t *u)
{
  MotionRouteHead_t *h;
  s_move_defer_io = 1u;
  s_move_halt_requested = 0u;
  kind = MotionRoute_KindStep(kind, u);
  s_move_defer_io = 0u;
  switch (kind) {
  case MOTION_ROUTE_STRAIGHT: h = &u->st.h; break;
  case MOTION_ROUTE_LATERAL:  h = &u->la.h; break;
  case MOTION_ROUTE_TURN:     h = &u->tu.h; break;
  case MOTION_ROUTE_MTURN:    h = &u->mt.h; break;
  default: return kind;
  }
  if (s_move_halt_requested != 0u && h->active != 0u && h->failed == 0u &&
      h->step < MR_STOP_BEGIN) {
    if (h->result == (uint8_t)MOTION_OK) { h->result = (uint8_t)MOTION_TIMEOUT; }
    h->failed = 1u;
    h->halt_st = (uint8_t)MOTOR_BUS_OK;
    h->after_drain = MR_AFTER_SETTLE_FAULT;
    h->phase = (uint8_t)MOTION_ROUTE_STOPPING;
    h->step = MR_HALT;
    h->wait_ms = 0u;
  }
  return kind;
}

/* 操作代次统一入口的跨文件转发（route 的 Begin/终局登记用） */
void MotionRoute_OpBegin(void) { Motion_OpBegin(); }
MotionStatus_t MotionRoute_OpEnd(MotionStatus_t st) { return Motion_OpEnd(st); }

/* owner 互斥探针：检查 Follow/Move/Local 是否活跃（route 的 Begin/预览仲裁用）。
   s_follow.owner_held 必须并入判定：Follow 正常停稳后全局态离开 IN_FLIGHT，
   但在上层显式 Release 前 owner_held 仍为 true，期间与 Route/NAV/Local 全互斥。 */
uint8_t MotionRoute_OtherOwnerActive(void)
{
  return (s_follow.owner_held || s_move.active != 0u || s_move.stop_pending != 0u) ? 1u : 0u;
}

static MotionStatus_t motion_moveturn_impl(float fwd_mm, float yaw_delta_deg, float vel_mm_s)
{
  /* 阻塞 API：循环调 step 直到完成/失败；fwd=0 委托语义在状态机 CHECK 内保持。 */
  return MotionRoute_RunBlocking(MOTION_ROUTE_MTURN, fwd_mm, yaw_delta_deg, vel_mm_s);
}

static MotionStatus_t motion_turn_impl(float delta_deg)
{
  return MotionRoute_RunBlocking(MOTION_ROUTE_TURN, delta_deg, 0.0f, 0.0f);
}
