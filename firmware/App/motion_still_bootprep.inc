/* ------------------------------------------------------------------
 * 停稳判定、段首准备与 IMU 航向基准
 * 本文件由 motion.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* ── 完成证据门：停车事务之后、发布 OK 之前 ──
   取真实四轮两拍证据交 ChassisStill_EvaluatePreComplete 判定。顺序不可换：
     停车事务成功 -> 参考拍（四轮全读回，ok_mask==0x0F）
     -> 真实时间推进 >= CHASSIS_STILL_WINDOW_MS（分片轮询，窗内可中止）
     -> 评估拍（四轮全读回）-> 现读重验中止/代次/IMU -> 时序/新鲜度/有限性/差分
     -> WHEEL_STOPPED 才允许发布 OK。
   拒绝即 fail-closed：显式停车 + MOTION_TIMEOUT，操作记 FAIL。
   观察窗三条界：
     · 合格出口：真实墙钟 elapsed >= 窗长（从参考拍读毕起算）；
     · 失败界 2：spent >= STILL_BUDGET_MS（从门入口起算累计真实开销，评估读毕后复核）；
     · 失败界 3：attempts >= STILL_ATTEMPTS_MAX（读钟冻结兜底，不作时间证据）。
   层级声明：只证明轮侧静止，不证明地面防滑、车体不滑、臂不摆。 */
typedef struct {
  uint8_t phase, stop_only;
  uint32_t t0, bound, attempts;
  OdomCapture_t ref, now;
} MotionStillCtx_t;
static MotionStillCtx_t s_still;

static void Motion_StillBegin(void)
{
  memset(&s_still, 0, sizeof(s_still));
  s_still.bound = Motion_GetOpGeneration();
  s_still.t0 = BSP_Time_GetMs();
}

/* 0失败，1完成，2仍在途。每次最多一批Odom_Capture，无等待循环。 */
static uint8_t Motion_StillStep(void)
{
  ChassisStillEvidence_t ev;
  float worst = 0.0f;
  uint32_t spent;
  if (s_still.phase == 0u) {
    if (HWT_IsValid() == 0u) { Dbg_Printf("PF still imu\r\n"); return 0u; }
    if (Odom_Capture(&s_still.ref) != 0x0Fu) {
      Dbg_Printf("PF still refread m=%u\r\n", (unsigned)s_still.ref.ok_mask);
      return 0u;
    }
    for (uint8_t i=0u; i<4u; i++) {
      if ((int32_t)(s_still.ref.sample_ms[i]-s_still.ref.done_ms)>0 ||
          (uint32_t)(s_still.ref.done_ms-s_still.ref.sample_ms[i])>CHASSIS_STILL_FRESH_MS) {
        Dbg_Printf("PF still timing\r\n"); return 0u;
      }
    }
    s_still.phase=1u;
    return 2u;
  }
  if (s_need_zero != 0u && s_still.stop_only==0u) { Dbg_Printf("PF still abort\r\n"); return 0u; }
  const uint32_t elapsed=BSP_Time_GetMs()-s_still.ref.done_ms;
  spent=BSP_Time_GetMs()-s_still.t0;
  if (elapsed<CHASSIS_STILL_WINDOW_MS) {
    if (s_still.attempts>=MOTION_PROFILE_STILL_ATTEMPTS_MAX || spent>=MOTION_PROFILE_STILL_BUDGET_MS) {
      Dbg_Printf("PF still timing a=%u e=%u g=%u\r\n", (unsigned)s_still.attempts,
                 (unsigned)elapsed, (unsigned)spent);
      return 0u;
    }
    s_still.attempts++;
    return 2u;
  }
  if (Odom_Capture(&s_still.now) != 0x0Fu) {
    Dbg_Printf("PF still evalread m=%u\r\n", (unsigned)s_still.now.ok_mask);
    return 0u;
  }
  /* 评估采集的真实成本一并入账：若窗满但两次四轮采集总开销超预算，
     拒绝完成（不重开窗、不缩窗）。 */
  spent = (uint32_t)(BSP_Time_GetMs() - s_still.t0);
  if (spent >= MOTION_PROFILE_STILL_BUDGET_MS) {
    Dbg_Printf("PF still timing a=%u e=%u g=%u\r\n", (unsigned)s_still.attempts,
               (unsigned)(s_still.now.done_ms - s_still.ref.done_ms), (unsigned)spent);
    return 0u;
  }
  /* 评估读**之后**逐项现读重验（复位/新命令会推进代次或置中止标志） */
  if (s_need_zero != 0u && s_still.stop_only==0u) {
    Dbg_Printf("PF still abort\r\n");
    return 0u;
  }
  if (Motion_GetOpGeneration() != s_still.bound) {
    Dbg_Printf("PF still intent\r\n");
    return 0u;
  }
  if (HWT_IsValid() == 0u) {
    Dbg_Printf("PF still imu\r\n");
    return 0u;
  }
  ev.bound_generation = s_still.bound;
  ev.generation       = s_still.bound;          /* 上面已现读核过相等 */
  ev.in_flight        = 1u;             /* 预发布：本原语仍在途（本门过后才发布 OK） */
  ev.op_result        = (uint8_t)CHASSIS_STILL_OP_NONE;  /* 预发布门不读它（见合同注） */
  ev.imu_valid        = 1u;
  ev.ref_valid        = 1u;
  ev.ref_ms           = s_still.ref.done_ms;    /* 读回**完成之后**的真实采样时刻 */
  ev.now_ms           = s_still.now.done_ms;
  ev.op_done_ms       = 0u;             /* 完成时刻尚未写入（发布后由 OpEnd 记录） */
  ev.hold_ms          = 0u;
  for (uint8_t i = 0u; i < 4u; i++) {
    ev.wheel_age_ms[i]     = s_still.now.done_ms - s_still.now.sample_ms[i];
    ev.wheel_pos_ref_mm[i] = s_still.ref.pos_mm[i];
    ev.wheel_pos_now_mm[i] = s_still.now.pos_mm[i];
    /* 每轮各自的观察窗与顺序：从该轮参考样本到评估样本 >= WINDOW_MS，
       且评估样本不得早于参考拍读毕。 */
    if ((uint32_t)(s_still.now.sample_ms[i] - s_still.ref.sample_ms[i]) < CHASSIS_STILL_WINDOW_MS ||
        (int32_t)(s_still.now.sample_ms[i] - s_still.ref.done_ms) < 0) {
      Dbg_Printf("PF still timing\r\n");
      return 0u;
    }
  }
  for (uint8_t i = 0u; i < 4u; i++) {   /* 诊断量：窗内最大轮端位移（有限性先核） */
    const float d = s_still.now.pos_mm[i] - s_still.ref.pos_mm[i];
    const float a = (d < 0.0f) ? -d : d;
    if (isfinite(a) && a > worst) { worst = a; }
  }
  switch (ChassisStill_EvaluatePreComplete(&ev)) {
  case CHASSIS_STILL_WHEEL_STOPPED:
    Dbg_Printf("PF still ok w=%u d=%u\r\n",
               (unsigned)(s_still.now.done_ms - s_still.ref.done_ms), Motion_ProfileStillPrint(worst));
    return 1u;
  case CHASSIS_STILL_NOT_STOPPED:
    Dbg_Printf("PF still move d=%u\r\n", Motion_ProfileStillPrint(worst));
    return 0u;
  case CHASSIS_STILL_STALE:
    Dbg_Printf("PF still stale\r\n");
    return 0u;
  default:
    Dbg_Printf("PF still unknown\r\n");
    return 0u;
  }
}

/* ================= 冷启动停止准备事务（合同见 motion.h）====================
 * 与 Motion_StillStep 同核不同源：本事务服务上电两次真实 Chassis_Stop 之后的
 * 首份轮侧停稳资格。要点：
 *  · 参考批 started_ms 必须晚于停车事务完成时刻；
 *  · 评估批与参考批为两次强制新批（不同真实 generation）；
 *  · 通过 PreComplete 后首次 IMU 归零一次（清 s_need_zero + 锁参考代次），
 *    再 Motion_OpEnd(MOTION_OK) 发布；
 *  · 停车 TX 非 OK 或代次耗尽保持 IN_FLIGHT；超时重发真实停车并发布 FAIL。 */
typedef struct {
  MotionBootPrepState_t state;
  MotorBusStatus_t first_st, second_st;
  uint32_t stop_done_ms;
  uint32_t bound;                /* 分配到的 Motion 代次 */
  uint32_t t0, attempts;
  OdomCapture_t ref, now;
  uint8_t phase;                 /* 0=等参考批 1=观察窗 2=已评估 */
  uint32_t imu_ref_epoch;        /* 首次归零锁定的参考代次 */
} MotionBootPrepCtx_t;
static MotionBootPrepCtx_t s_bootprep;

static void bootprep_fail_hold(uint32_t now, const char *why)
{
  /* 超时/证据失败 ⇒ 原停止保持：重发真实停车 + 发布 FAIL；首因一条打印。 */
  if (s_bootprep.state == MOTION_BOOTPREP_IN_FLIGHT) {
    (void)Chassis_Stop();
    (void)Motion_OpEnd(MOTION_TIMEOUT);
    s_bootprep.state = MOTION_BOOTPREP_FAIL;
  }
  Dbg_Printf("BOOTPREP fail %s t=%u\r\n", why, (unsigned)now);
}

void Motion_BootPrepBegin(MotorBusStatus_t first_st, MotorBusStatus_t second_st,
                          uint32_t second_stop_done_ms)
{
  memset(&s_bootprep, 0, sizeof(s_bootprep));
  s_bootprep.first_st = first_st;
  s_bootprep.second_st = second_st;
  s_bootprep.stop_done_ms = second_stop_done_ms;
  Dbg_Printf("BOOTPREP begin st=%d/%d t=%u\r\n", (int)first_st,
             (int)second_st, (unsigned)second_stop_done_ms);
  if (s_op_gen == UINT32_MAX) {           /* 先判耗尽：不给假代次 */
    s_bootprep.state = MOTION_BOOTPREP_FAIL;
    Dbg_Printf("BOOTPREP gen exhausted\r\n");
    return;
  }
  Motion_OpBegin();                        /* 同一个代次分配入口 */
  s_bootprep.bound = s_op_gen;
  if (second_st != MOTOR_BUS_OK) {         /* 停车发送失败：保持 IN_FLIGHT，无资格 */
    s_bootprep.state = MOTION_BOOTPREP_FAIL;
    Dbg_Printf("BOOTPREP stop tx not ok\r\n");
    return;
  }
  s_bootprep.state = MOTION_BOOTPREP_IN_FLIGHT;
  s_bootprep.t0 = BSP_Time_GetMs();
}

void Motion_BootPrepTick(uint32_t now_ms)
{
  ChassisStillEvidence_t ev;
  if (s_bootprep.state != MOTION_BOOTPREP_IN_FLIGHT) { return; }
  if (Motion_GetOpGeneration() != s_bootprep.bound) {  /* 被新命令顶替 ⇒ 事务作废 */
    s_bootprep.state = MOTION_BOOTPREP_FAIL;
    Dbg_Printf("BOOTPREP replaced\r\n");
    return;
  }
  if (s_bootprep.phase == 0u) {
    /* 参考批：全轮 + started_ms 晚于停车完成（缓存太早 ⇒ 等下一合法批，不将就） */
    if (Odom_Capture(&s_bootprep.ref) != 0x0Fu) {
      bootprep_fail_hold(now_ms, "refread"); return;
    }
    if (s_bootprep.ref.started_ms <= s_bootprep.stop_done_ms) { return; }
    for (uint8_t i = 0u; i < 4u; i++) {
      if ((int32_t)(s_bootprep.ref.sample_ms[i] - s_bootprep.ref.done_ms) > 0 ||
          (uint32_t)(s_bootprep.ref.done_ms - s_bootprep.ref.sample_ms[i]) > CHASSIS_STILL_FRESH_MS) {
        bootprep_fail_hold(now_ms, "ref timing"); return;
      }
    }
    s_bootprep.phase = 1u;
    return;
  }
  if (s_bootprep.phase == 1u) {
    const uint32_t elapsed = now_ms - s_bootprep.ref.done_ms;
    const uint32_t spent = now_ms - s_bootprep.t0;
    if (elapsed < CHASSIS_STILL_WINDOW_MS) {
      if (s_bootprep.attempts >= MOTION_PROFILE_STILL_ATTEMPTS_MAX ||
          spent >= MOTION_PROFILE_STILL_BUDGET_MS) {
        bootprep_fail_hold(now_ms, "window"); return;
      }
      s_bootprep.attempts++;
      return;
    }
    /* 评估批：强制新批（不同真实 generation），读毕即核预算与代次未替换 */
    if (Odom_Capture(&s_bootprep.now) != 0x0Fu) {
      bootprep_fail_hold(now_ms, "evalread"); return;
    }
    if ((uint32_t)(s_bootprep.now.done_ms - s_bootprep.t0) >= MOTION_PROFILE_STILL_BUDGET_MS) {
      bootprep_fail_hold(now_ms, "budget"); return;
    }
    if (Motion_GetOpGeneration() != s_bootprep.bound) {
      s_bootprep.state = MOTION_BOOTPREP_FAIL;
      Dbg_Printf("BOOTPREP replaced\r\n");
      return;
    }
    memset(&ev, 0, sizeof(ev));
    ev.bound_generation = s_bootprep.bound;
    ev.generation = s_bootprep.bound;
    ev.in_flight = 1u;                    /* 预发布门（本门过后才 OpEnd） */
    ev.op_result = (uint8_t)CHASSIS_STILL_OP_NONE;
    ev.imu_valid = 1u;
    ev.ref_valid = 1u;
    ev.ref_ms = s_bootprep.ref.done_ms;
    ev.now_ms = s_bootprep.now.done_ms;
    ev.op_done_ms = 0u;
    ev.hold_ms = 0u;
    for (uint8_t i = 0u; i < 4u; i++) {
      ev.wheel_age_ms[i] = s_bootprep.now.done_ms - s_bootprep.now.sample_ms[i];
      ev.wheel_pos_ref_mm[i] = s_bootprep.ref.pos_mm[i];
      ev.wheel_pos_now_mm[i] = s_bootprep.now.pos_mm[i];
      if ((uint32_t)(s_bootprep.now.sample_ms[i] - s_bootprep.ref.sample_ms[i]) < CHASSIS_STILL_WINDOW_MS ||
          (int32_t)(s_bootprep.now.sample_ms[i] - s_bootprep.ref.done_ms) < 0) {
        bootprep_fail_hold(now_ms, "eval timing"); return;
      }
    }
    if (ChassisStill_EvaluatePreComplete(&ev) != CHASSIS_STILL_WHEEL_STOPPED) {
      bootprep_fail_hold(now_ms, "not stopped"); return;
    }
    s_bootprep.phase = 2u;
    /* 首次 IMU 归零一次：真实轮侧停止 + 新鲜有效 IMU 才做；同拍快照取参考代次。
     * 已被清（如序列前置）则只锁当前参考，不再暗中归零。 */
    {
      HwtSnapshot_t imu;
      (void)HWT_GetSnapshot(&imu);
      if (!imu.valid || imu.yaw_age_ms > HWT_YAW_STALE_MS) {
        bootprep_fail_hold(now_ms, "imu"); return;
      }
      if (s_need_zero != 0u) {
        HWT_ZeroYaw();
        s_need_zero = 0;
        (void)HWT_GetSnapshot(&imu);      /* 归零后同拍重取（zero_epoch 已 +1） */
        Dbg_Printf("BOOTPREP imu zero locked\r\n");
      }
      s_bootprep.imu_ref_epoch = imu.zero_epoch;
    }
    /* 发布：真实代次与完成时刻（工厂按原 ChassisStill_Evaluate 消费此后事实） */
    (void)Motion_OpEnd(MOTION_OK);
    s_bootprep.state = MOTION_BOOTPREP_OK;
    Dbg_Printf("BOOTPREP ok g=%u t=%u\r\n", (unsigned)s_bootprep.bound,
               (unsigned)Motion_GetOpDoneMs());
    return;
  }
}

MotionBootPrepState_t Motion_BootPrepState(void) { return s_bootprep.state; }
uint32_t Motion_BootPrepImuRefEpoch(void) { return s_bootprep.imu_ref_epoch; }

bool Motion_FieldImuReady(void)
{
  return (s_need_zero == 0u) && (HWT_IsValid() != 0u) &&
         (HWT_GetYawAgeMs() <= HWT_YAW_STALE_MS);
}

bool Motion_FieldEnsureImuRef(void)
{
  if (HWT_IsValid() == 0u || HWT_GetYawAgeMs() > HWT_YAW_STALE_MS) {
    return false;
  }
  if (s_need_zero != 0u) {
    HWT_ZeroYaw();
    s_need_zero = 0u;
    Dbg_Printf("[FM] IMU ref locked\r\n");
  }
  return true;
}

void Motion_FieldSyncYawRef(float ref_deg)
{
  if (isfinite(ref_deg)) {
    s_yaw_ref = Wrap180(ref_deg);
  }
}


/* 段末轨迹证据（无论成功失败均打印两条短行）：
   - n / 终端参考速度 vt / 峰值 vm；
   - 拍间隔极值 dt=min/max / 参考钟单步上限 rs / 钳位拍数 / 参考结束计数。
   轴向由上方 GO 行识别，本行不带 %s 以控制行长。 */
static void Motion_ProfileEvidence(void)
{
  MotionProfileTraceStats_t st;
  MotionProfile_TraceStats(&st);
  Dbg_Printf("PF tr n=%u vt=%d vm=%d\r\n", (unsigned)st.n, (int)st.v_last, (int)st.v_max_abs);
  Dbg_Printf("PF td dt=%u/%u rs=%u cl=%u dn=%u\r\n",
             (unsigned)st.dt_min_ms, (unsigned)st.dt_max_ms,
             (unsigned)st.ref_step_max_ms, (unsigned)st.clamped, (unsigned)st.done);
  /* 终端收尾证据：进入尾段时的实际 twist（vx/vy mm/s，w mrad/s）、时长与整形拍数；
     四轮量化命令分 RPM 与轮端线速度 lmm 两行输出，与参考速度分开标注不互代。
     PF tailc 字段：
       pf= 尾段内相邻两拍已下发轮端命令最大变化率（mm/s^2，含量化步）；
       mr= α 三分量统一速率上界（轮端等效 mm/s^2，w 按 a+b=215 折算）；
       cl= 被合同上界夹持的拍数（诊断量，非故障）；
       st= 整形调用数（含收敛后停留拍）。 */
  if (s_prof_tail != 0u) {
    Dbg_Printf("PF tail ms=%u n=%u vx=%d vy=%d w=%d\r\n",
               (unsigned)(s_prof_tail_T_s * 1000.0f), (unsigned)s_prof_tail_n,
               (int)s_prof_tail_vx, (int)s_prof_tail_vy,
               (int)(s_prof_tail_w * 1000.0f));
    Dbg_Printf("PF tail rpm=%d/%d/%d/%d\r\n",
               (int)s_prof_tail_rpm[0], (int)s_prof_tail_rpm[1],
               (int)s_prof_tail_rpm[2], (int)s_prof_tail_rpm[3]);
    Dbg_Printf("PF tail lmm=%d/%d/%d/%d\r\n",
               (int)s_prof_tail_lmm[0], (int)s_prof_tail_lmm[1],
               (int)s_prof_tail_lmm[2], (int)s_prof_tail_lmm[3]);
    {
      float amp_sum = 0.0f;
      for (uint8_t k = 0u; k < 3u; k++) { amp_sum += s_prof_tail_amp[k]; }
      /* a= 合同绝对权限天花板之和（三分量 amp 相加，轮端等效 mm/s，向上贴格），
         用于核对尾段命令未超过参考段已发出量级。 */
      Dbg_Printf("PF tailc %c pf=%d mr=%d cl=%u st=%u a=%d\r\n", s_prof_tail_axis[0],
                 (int)s_prof_tail_peak_rate, (int)s_prof_tail_rate,
                 (unsigned)s_prof_tail_clamped, (unsigned)s_prof_tail_steps,
                 (int)amp_sum);
    }
  }
}
