/* ------------------------------------------------------------------
 * 斜行 MOVE 的逐拍内核与非阻塞本地入口
 * 本文件由 motion.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* 唯一 MOVE 逐拍内核（阻塞与非阻塞模式共用同一状态机与控制公式）。 */
typedef enum {
  MM_CHECK, MM_PREP_RESET, MM_PREP_WAIT, MM_IMU_WAIT, MM_PREP_READ,
  MM_BASELINE, MM_START, MM_CONTROL, MM_SEND, MM_READ,
  MM_STOP_BEGIN, MM_SOFT, MM_SOFT_SEND, MM_SOFT_READ,
  MM_HALT, MM_DRAIN, MM_SETTLE, MM_FINAL, MM_STILL, MM_ARRIVAL, MM_FINISHED
} MotionMoveStep_t;
typedef struct {
  uint8_t active, local, failed, cancel, prof, k, stop_pending, sample_valid;
  MotionMoveStep_t step;
  MotionStatus_t result;
  float fwd_mm, lat_mm, vel_mm_s, len, ux, uy, stop_at, h0;
  float prog, v_along, yaw_guard_prev, soft_duration, soft_scale, soft_yaw;
  float observed_progress;
  uint32_t t0, t_prev, wait_start, wait_ms, baseline_t0, soft_t0, sample_ms;
  uint32_t operation_generation;
  ChassisTwist_t tw, initial;
  MotionGeom_Np_t np;
  MotionLocalRequest_t request;
  SiLocalLimits_t limits;
} MotionMoveCtx_t;
static MotionMoveCtx_t s_move;
static uint32_t s_local_high_command;

/* Route 的 MOVE 复用本机 MOVE 上下文；只读当前待发两轴请求及取消状态，
 * 降速预览仍计入真实 jerk/轮命令账，不把新的 cap 冒充已经制动到位。 */
bool MotionRoute_MoveState(float *request_speed_mm_s, bool *cancelled)
{
  if (request_speed_mm_s==NULL || cancelled==NULL || !s_move.local || !s_move.active) { return false; }
  const float speed=fabsf(s_move.tw.vx)+fabsf(s_move.tw.vy);
  if (!isfinite(speed)) { return false; }
  *request_speed_mm_s=speed;
  *cancelled=s_move.cancel!=0u || s_move.failed!=0u;
  return true;
}

static void MotionMove_Wait(uint32_t ms)
{
  s_move.wait_start=BSP_Time_GetMs(); s_move.wait_ms=ms;
}
static void MotionMove_Stop(uint8_t failed)
{
  if (failed!=0u) { s_move.failed=1u; s_move.result=MOTION_TIMEOUT; }
  s_move.step=MM_STOP_BEGIN;
  s_move.wait_ms=0u;
  s_move.stop_pending=1u;
}
static void MotionMove_Finish(void)
{
  s_move.step=MM_FINISHED;
  s_move.active=0u;
  if (s_move.failed!=0u) { s_move.result=MOTION_TIMEOUT; }
  if (s_move.local!=0u) { (void)Motion_OpEnd(s_move.result); }
}
static void MotionMove_Control(void)
{
    if (s_need_zero != 0u) {              /* 标定重置打断（s=/z=） */
      Dbg_Printf("ABORT move (rescale)\r\n");
      MotionMove_Stop(1u); return;
    }
    {   /* IMU 航向健康守卫（六原语同款，见 Motion_YawGuard 注） */
      const float yaw_chk = HWT_GetYawDeg();
      if (Motion_YawGuard(s_move.yaw_guard_prev, yaw_chk, BSP_Time_ElapsedMs(s_move.t0)) != 0u) {
        (void)Motion_HaltChassis();

        MotionMove_Stop(1u); return;
      }
      s_move.yaw_guard_prev = yaw_chk;
    }
    /* 速度规划：沿程投影口径。
       进度用原始存活轮口径（Odom_Get*Raw），不走可信掩码：短斜行处于速度斜坡瞬态时
       四轮位移比例偏离指令比例，按形态归一化的掩码会误剔轮导致进度失真。
       纯轴段（Straight/Lateral）仍走可信掩码路径。 */
    s_move.prog = MotionGeom_MoveProgress(s_move.fwd_mm, s_move.lat_mm,
                                   Odom_GetDistanceRaw(), Odom_GetLateralRaw());
    /* 候选模式反向截停（仅作用于七段轨迹模式） */
    if (s_move.prof != 0u && s_move.prog <= -MOTION_PROFILE_REVERSE_MM) {
      Motion_ProfileEvidence();
      Dbg_Printf("PF REVERSE p=%d t=%u\r\n", (int)s_move.prog,
                 (unsigned)BSP_Time_ElapsedMs(s_move.t0));
      Motion_ProfileFailDiag("reverse");
      MotionMove_Stop(1u); return;
    }
    /* 沿程进度裁决（候选专属）：超界或跟随偏差越预算立即故障停。
       本轴 prog 在循环顶读（上一次 Odom_Update 之后），s_prof_ref_pos 为上一拍采样值，
       两者同拍对齐。 */
    if (s_move.prof != 0u &&
        Motion_ProfileProgressCheck(s_move.prog, s_move.len, BSP_Time_ElapsedMs(s_move.t0)) != 0u) {
      MotionMove_Stop(1u); return;
    }
    /* 无进展探针：与 MTSLIP 互补——MTSLIP 需 prog 过半才武装，本探针直接看里程增量，
       被挡 2s 即停。 */
    if (MotionGeom_NpStep(&s_move.np, s_move.prog, BSP_Time_ElapsedMs(s_move.t0)) != 0u) {
      Dbg_Printf("NPSTALL%s p=%d t=%u\r\n",
                 (s_move.np.trip_kind == 1u) ? "-START" : "",
                 (int)s_move.prog, (unsigned)BSP_Time_ElapsedMs(s_move.t0));
      (void)Motion_HaltChassis();

      MotionMove_Stop(1u); return;
    }
    /* 读成功率守卫：某轮应答次数掉到峰值 70% 以下时位移不可信，安全停车。 */
    if ((s_move.k % 4u) == 3u) {
      uint16_t rd_ok[4], rd_to[4], rd_mm[4], rd_cr[4];
      uint16_t mx = 0u, mn = 0xFFFFu;
      for (uint8_t w = 0u; w < 4u; w++) {
        Odom_GetReadStats(w, &rd_ok[w], &rd_to[w], &rd_mm[w], &rd_cr[w]);
        if (rd_ok[w] > mx) { mx = rd_ok[w]; }
        if (rd_ok[w] < mn) { mn = rd_ok[w]; }
      }
      if ((mx >= 20u) && ((uint32_t)mn * 10u < (uint32_t)mx * 7u)) {
        Dbg_Printf("ODOM FAULT r=%u/%u/%u/%u\r\n",
                   (unsigned)rd_ok[0], (unsigned)rd_ok[1],
                   (unsigned)rd_ok[2], (unsigned)rd_ok[3]);
        (void)Motion_HaltChassis();

        MotionMove_Stop(1u); return;
      }
    }
    /* TrapSpeed 返回绝对速度（<= vel_mm_s，不需再乘 vel_mm_s）；
       sj>0 时再经 jerk 限制（S 曲线），sj=0 直通。 */
    const uint32_t t_now_sh = BSP_Time_ElapsedMs(s_move.t0);
    const float dt_sh = (float)(t_now_sh - s_move.t_prev) / 1000.0f;
    s_move.t_prev = t_now_sh;

    if (s_move.prof != 0u) {
      uint8_t pf_fault = MOTION_PROFILE_NONE;
      s_move.v_along = Motion_ProfileStep(t_now_sh, &pf_fault);
      if (pf_fault != MOTION_PROFILE_NONE) {
        Motion_ProfileEvidence();
        Dbg_Printf("PF fault c=%d t=%u\r\n", (int)pf_fault, (unsigned)t_now_sh);
        Motion_ProfileFailDiag("time");
        MotionMove_Stop(1u); return;
      }
      s_prof_tail_enter = Motion_ProfileRefDoneNow();   /* 参考末拍预判 */
    } else {
    /* 起步地板只作用于整形输入，不覆盖 prog 本身（判停、MTSLIP 与日志须用真实沿程投影）。 */
    const float prog_sh = MotionGeom_StartRampInputMm(s_move.prog,
                                                      DECEL_V_MIN_RATIO * s_move.vel_mm_s,
                                                      MOTION_ACCEL_MM_S2);
    s_move.v_along = Motion_VShape(
        MotionGeom_TrapSpeed(prog_sh, s_move.stop_at - prog_sh, s_move.vel_mm_s,
                             MOTION_ACCEL_MM_S2, DECEL_V_MIN_RATIO * s_move.vel_mm_s),
        dt_sh);
    }
    s_move.tw.vx = s_move.ux * s_move.v_along;
    s_move.tw.vy = s_move.uy * s_move.v_along;
    s_move.tw.w  = HeadingWCorr();               /* 航向锁：与直行/横移同一条走廊基准 */
    /* 参考结束后的有界终端收尾：沿程分量已归零，衰减航向修正 w。 */
    if (s_move.prof != 0u) {
      const uint32_t t_sh = BSP_Time_ElapsedMs(s_move.t0);
      Motion_ProfileTailPeakTrack(&s_move.tw, t_sh);
      /* 返回 2 = H4 拒绝：TailShape 已在**下发之前**故障停车，本拍不再发命令 */
      if (Motion_ProfileTailShape(&s_move.tw, t_sh) == 2u) { MotionMove_Stop(1u); return; }
    }

  s_move.step=MM_SEND;
}

static void MotionMove_Read(void)
{
    Odom_Update();
    s_move.observed_progress=MotionGeom_MoveProgress(s_move.fwd_mm,s_move.lat_mm,
                                                    Odom_GetDistanceRaw(),Odom_GetLateralRaw());
    /* 判停使用本拍实测反馈（s_move.observed_progress），避免短步滞后一拍造成过冲。 */
    s_move.prog=s_move.observed_progress;
    s_move.sample_ms=BSP_Time_GetMs();
    s_move.sample_valid=(uint8_t)isfinite(s_move.observed_progress);
    /* 运行中新鲜度门（与 Straight 同款，快拍窗口） */
    if (Motion_WheelFreshFail(MOTION_WHEEL_FRESH_FAST_MS, "")) {
      s_move.sample_valid=0u;
      (void)Motion_HaltChassis();

      MotionMove_Stop(1u); return;
    }

    if (++s_move.k >= 4u) {
      s_move.k = 0;
      Dbg_Printf("mv d=%d l=%d p=%d y=%d t=%u\r\n",
                 (int)Odom_GetDistanceRaw(), (int)Odom_GetLateralRaw(), (int)s_move.prog,
                 (int)HWT_GetYawDeg(), (unsigned)BSP_Time_ElapsedMs(s_move.t0));
    }
    if (s_move.prof != 0u) {
      /* 候选：判停 = 参考结束 + 有界终端尾段（到位/停稳由段末门裁决） */
      if (Motion_ProfileDone() != 0u) {
        const uint8_t term = Motion_ProfileTerminalStep(s_prof_axis_tag, BSP_Time_ElapsedMs(s_move.t0));
        if (term == 1u) { MotionMove_Stop(0u); return; }
        if (term == 2u) { MotionMove_Stop(1u); return; }
      }
    } else if (s_move.prog >= s_move.stop_at - Motion_StopPreview(s_move.v_along, 0u)) { MotionMove_Stop(0u); return; }
    /* 柔停超滚由 kc 吸收 */
    const uint32_t t_lim = (s_move.prof != 0u) ? s_prof_timeout_ms : STRAIGHT_TIMEOUT_MS;
    if (BSP_Time_ElapsedMs(s_move.t0) > t_lim) {
      Dbg_Printf("TIMEOUT!\r\n");
      (void)Motion_HaltChassis();

      MotionMove_Stop(1u); return;
    }
  s_move.sample_valid=(uint8_t)isfinite(s_move.observed_progress);
  s_move.sample_ms=BSP_Time_GetMs();
  s_move.step=MM_CONTROL;
}

/* 每次最多一个Chassis/Odom/WaitIdle有界批操作；固定等待由owner下次调用推进。
 * 底层批操作自身的有界等待保留，不宣称单轮事务或硬实时。 */
static void MotionMove_Step(void)
{
  uint32_t now=BSP_Time_GetMs();
  if (s_move.active==0u) { return; }
  if (s_move.local!=0u && s_move.step<MM_STOP_BEGIN &&
      (s_move.cancel!=0u || (int32_t)(now-s_move.request.deadline_ms)>=0 ||
       Motion_GetOpGeneration()!=s_move.operation_generation)) {
    MotionMove_Stop(1u);
  }
  if (s_move.wait_ms!=0u) {
    if ((uint32_t)(now-s_move.wait_start)<s_move.wait_ms) { return; }
    s_move.wait_ms=0u;
  }
  switch (s_move.step) {
  case MM_CHECK: {
    if (!isfinite(s_move.fwd_mm) || !isfinite(s_move.lat_mm) || !isfinite(s_move.vel_mm_s)) {
      s_move.result=MOTION_PARAM; MotionMove_Finish(); return;
    }
    if (s_move.fwd_mm==0.0f && s_move.lat_mm==0.0f) { MotionMove_Finish(); return; }
    if (s_move.vel_mm_s<=0.0f || Motion_StartContractOk()==0u) {
      s_move.result=MOTION_PARAM; MotionMove_Finish(); return;
    }
    s_move.len=MotionGeom_MoveLen(s_move.fwd_mm,s_move.lat_mm);
    if (!isfinite(s_move.len)) { s_move.result=MOTION_PARAM; MotionMove_Finish(); return; }
    if (s_move.len<=0.0f) { MotionMove_Finish(); return; }
    /* 短步三角峰限速：按本段长度取可停巡航上限 sqrt(a*L)（加减速恰好吃满全程），
       减速地板 DECEL_V_MIN_RATIO*vel 随之降低，小残差自然减速；长段不受影响。 */
    {
      const float v_cap=sqrtf(MOTION_ACCEL_MM_S2*s_move.len);
      if (s_move.vel_mm_s>v_cap) { s_move.vel_mm_s=v_cap; }
    }
    s_move.ux=s_move.fwd_mm/s_move.len; s_move.uy=s_move.lat_mm/s_move.len;
    s_move.prof=Motion_ProfilePlanSegment("M",s_move.len,s_move.vel_mm_s);
    if (s_move.prof==MOTION_PROFILE_SEG_REJECT) { s_move.result=MOTION_PARAM; MotionMove_Finish(); return; }
    s_move.step=MM_PREP_RESET; return;
  }
  case MM_PREP_RESET:
    s_lat_seq+=Odom_GetLateral(); Odom_Reset(); s_ct_mm=0.0f; s_ct_d_prev=0.0f;
    s_move.step=MM_IMU_WAIT;
    if (!HWT_IsValid()) { MotionMove_Wait(300u); }
    return;
  case MM_PREP_WAIT:
    s_move.step=MM_IMU_WAIT;
    if (!HWT_IsValid()) { MotionMove_Wait(300u); }
    return;
  case MM_IMU_WAIT:
    if (s_need_zero != 0u && HWT_IsValid() != 0u && HWT_GetYawAgeMs() <= HWT_YAW_STALE_MS) {
      HWT_ZeroYaw();
      s_need_zero = 0u;
      Dbg_Printf("PREP imu auto-zero\r\n");
    }
    if (s_need_zero!=0u) {               /* 无准备参考时拒绝（不暗中归零） */
      Dbg_Printf("PREP no imu ref\r\n");
      MotionMove_Stop(1u);
      return;
    }
    s_move.h0=Wrap180(HWT_GetYawDeg()-s_yaw_ref);
    s_move.step=MM_PREP_READ; return;
  case MM_PREP_READ:
    Odom_Update(); s_move.baseline_t0=BSP_Time_GetMs(); s_move.step=MM_BASELINE; return;
  case MM_BASELINE: {
    /* MM_PREP_READ 已建齐四轮基准时直接放行，仅缺轮时有界重试 */
    if (Odom_GetBaselinedMask() != 0x0Fu)
    {
      if ((uint32_t)(now-s_move.baseline_t0)>MOTION_WHEEL_PRESTART_MS) {
        s_wheel_pre_miss=(uint8_t)(~Odom_GetBaselinedMask()&0x0Fu);
        Dbg_Printf("WHEELPRE-LATE elapsed=%u\r\n",(unsigned)(now-s_move.baseline_t0));
        MotionMove_Stop(1u); return;
      }
      Odom_Update();
      s_wheel_pre_miss=(uint8_t)(~Odom_GetBaselinedMask()&0x0Fu);
      now=BSP_Time_GetMs();
      for (uint8_t i=0u;i<4u;i++) {
        uint32_t age=Odom_WheelLastOkAgeMs(i,now);
        if (age==ODOM_AGE_NEVER || age>MOTION_WHEEL_FRESH_FAST_MS) { s_wheel_pre_miss|=(uint8_t)(1u<<i); }
      }
      if (s_wheel_pre_miss!=0u) { MotionMove_Wait(10u); return; }
      if ((uint32_t)(now-s_move.baseline_t0)>MOTION_WHEEL_PRESTART_MS) {
        Dbg_Printf("WHEELPRE-LATE elapsed=%u\r\n",(unsigned)(now-s_move.baseline_t0));
        MotionMove_Stop(1u); return;
      }
    }
    float coast=(s_move.prof!=0u)?0.0f:s_coast_move*s_move.vel_mm_s;
    if (coast>s_move.len-1.0f) { coast=s_move.len-1.0f; }
    /* coast 为柔停尾巴余量：短步按段长比例收敛（<=10% 段长），与可停速度上限配套；
       长段保持不变。 */
    if (coast>s_move.len*0.1f) { coast=s_move.len*0.1f; }
    if (coast<0.0f) { coast=0.0f; }
    s_move.stop_at=s_move.len-coast;
    if (s_move.prof==0u) { Motion_VShapeReset(s_move.vel_mm_s); }
    const float v0=(s_move.prof!=0u)?0.0f:Motion_StartSpeed(s_move.vel_mm_s);
    s_move.tw=(ChassisTwist_t){s_move.ux*v0,s_move.uy*v0,0.0f};
    s_move.step=MM_START; return;
  }
  case MM_START: {
    if (Motion_WheelStartEvidenceOk()==0u) { MotionMove_Stop(1u); return; }
    const MotorBusStatus_t status=Motion_SendTwist(&s_move.tw,true);
    Dbg_Printf("GO move f=%d l=%d v=%d h0=%d st=%d\r\n",(int)s_move.fwd_mm,
               (int)s_move.lat_mm,(int)s_move.vel_mm_s,(int)s_move.h0,(int)status);
    if (status!=MOTOR_BUS_OK) { MotionMove_Stop(1u); return; }
    s_move.t0=BSP_Time_GetMs(); s_move.t_prev=0u; s_move.k=0u;
    MotionGeom_NpInit(&s_move.np); s_move.yaw_guard_prev=HWT_GetYawDeg();
    s_move.step=MM_CONTROL; return;
  }
  case MM_CONTROL: MotionMove_Control(); return;
  case MM_SEND:
    if (s_need_zero!=0u || Motion_WheelFreshFail(MOTION_WHEEL_FRESH_FAST_MS,"")) {
      MotionMove_Stop(1u); return;
    }
    if (Motion_SendTwist(&s_move.tw,false)!=MOTOR_BUS_OK) { MotionMove_Stop(1u); return; }
    s_move.step=MM_READ; return;
  case MM_READ: MotionMove_Read(); return;
  case MM_STOP_BEGIN:
    s_move.soft_duration=(s_move.prof!=0u || s_move.failed!=0u)?0.0f:Motion_StopDuration(0u);
    if (s_need_zero!=0u) { s_move.failed=1u; s_move.soft_duration=0.0f; }
    if (s_move.soft_duration>MOTION_SOFT_STOP_MAX_S) {
      Dbg_Printf("SOFTSTOP LIMIT\r\n"); s_move.failed=1u; s_move.soft_duration=0.0f;
    }
    if (s_move.soft_duration>0.0f) {
      s_move.initial=s_motion_twist; s_move.soft_t0=now; s_move.soft_yaw=HWT_GetYawDeg();
      Dbg_Printf("SOFTSTOP ms=%u\r\n",(unsigned)(s_move.soft_duration*1000.0f));
      s_move.step=MM_SOFT;
    } else { s_move.step=MM_HALT; }
    return;
  case MM_SOFT: {
    const uint32_t elapsed=BSP_Time_ElapsedMs(s_move.soft_t0);
    const float yaw=HWT_GetYawDeg();
    if (s_need_zero!=0u || s_move.cancel!=0u || elapsed>(uint32_t)(MOTION_SOFT_STOP_MAX_S*1000.0f) ||
        Motion_YawGuard(s_move.soft_yaw,yaw,elapsed)!=0u ||
        (s_move.local!=0u && (int32_t)(now-s_move.request.deadline_ms)>=0)) {
      s_move.failed=1u; s_move.step=MM_HALT; return;
    }
    s_move.soft_yaw=yaw;
    s_move.soft_scale=MotionStop_Scale((float)elapsed*0.001f,s_move.soft_duration);
    s_move.tw=(ChassisTwist_t){s_move.initial.vx*s_move.soft_scale,
                              s_move.initial.vy*s_move.soft_scale,s_move.initial.w*s_move.soft_scale};
    s_move.step=MM_SOFT_SEND; return;
  }
  case MM_SOFT_SEND:
    if (s_move.cancel!=0u || s_need_zero!=0u ||
        (s_move.local!=0u && (int32_t)(now-s_move.request.deadline_ms)>=0)) {
      s_move.failed=1u; s_move.step=MM_HALT; return;
    }
    if (Motion_SendTwist(&s_move.tw,false)!=MOTOR_BUS_OK) {
      s_move.failed=1u; s_move.step=MM_HALT; return;
    }
    s_move.step=(s_move.soft_scale==0.0f)?MM_HALT:MM_SOFT_READ; return;
  case MM_SOFT_READ:
    Odom_Update();
    if (Motion_WheelFreshFail(MOTION_WHEEL_FRESH_FAST_MS,"-SOFT")) {
      s_move.failed=1u; s_move.step=MM_HALT;
    } else { s_move.step=MM_SOFT; MotionMove_Wait(20u); }
    return;
  case MM_HALT:
    if (Motion_HaltChassisImmediate()!=MOTOR_BUS_OK) {
      s_move.failed=1u;
      if (s_move.local!=0u && (int32_t)(now-s_move.request.deadline_ms)<0) { MotionMove_Wait(20u); return; }
    }
    s_move.step=MM_DRAIN; return;
  case MM_DRAIN:
    if (MotorBus_WaitIdle()!=MOTOR_BUS_OK) {
      s_move.failed=1u;
      if (s_move.local!=0u && (int32_t)(now-s_move.request.deadline_ms)<0) { s_move.step=MM_HALT; MotionMove_Wait(20u); return; }
    }
    if (s_move.local==0u) { s_move.stop_pending=0u; }
    s_move.step=MM_SETTLE; MotionMove_Wait(s_move.failed!=0u?300u:s_settle_ms); return;
  case MM_SETTLE:
    if (s_move.failed!=0u && s_move.local==0u) { print_rd_stats(); MotionMove_Finish(); return; }
    s_move.step=MM_FINAL; return;
  case MM_FINAL: {
    const float d_end=Odom_GetDistanceRaw(),lat_end=Odom_GetLateralRaw();
    const float prog_end=MotionGeom_MoveProgress(s_move.fwd_mm,s_move.lat_mm,d_end,lat_end);
    s_move.observed_progress=prog_end;
    Dbg_Printf("STOP mv d=%d l=%d p=%d pf=%d y=%d\r\n",(int)d_end,(int)lat_end,
               (int)s_move.prog,(int)prog_end,(int)HWT_GetYawDeg());
    Dbg_Printf("STOP mvw a=%d wok=%d (w %d/%d/%d/%d)\r\n",(int)Odom_GetAliveWheels(),
               (int)Odom_GetTrustedWheels(),(int)Odom_GetWheelDistance(0),(int)Odom_GetWheelDistance(1),
               (int)Odom_GetWheelDistance(2),(int)Odom_GetWheelDistance(3));
    print_rd_stats(); if (s_move.prof!=0u) { Motion_ProfileEvidence(); }
    /* 正常到位跳过末拍补读失证，避免停稳瞬间偶发丢读误判段失败 */
    s_move.sample_valid=(uint8_t)(isfinite(prog_end));
    s_move.sample_ms=BSP_Time_GetMs();
    if (s_need_zero!=0u) { s_move.failed=1u; }
    /* 无论成功或失败直接进 MM_ARRIVAL 结束本段，避免失败且轮子断电时在
       MM_STILL 与 MM_HALT 之间死循环。 */
    s_move.stop_pending=0u;
    s_move.step=MM_ARRIVAL;
    return;
  }
  case MM_STILL: {
    const uint8_t prior=s_still.phase;
    const uint8_t result=Motion_StillStep();
    if (result==2u) { if (prior!=0u) { MotionMove_Wait(MOTION_PROFILE_STILL_POLL_MS); } return; }
    if (result==0u) {
      s_move.failed=1u;
      if (s_move.local!=0u) { s_move.step=MM_HALT; MotionMove_Wait(20u); }
      else { MotionMove_Stop(1u); }
      return;
    }
    s_move.stop_pending=0u; s_move.step=MM_ARRIVAL; return;
  }
  case MM_ARRIVAL:
    MotionMove_Finish(); return;
  default: s_move.failed=1u; MotionMove_Finish(); return;
  }
}

static void MotionMove_Advance(void)
{
  s_move_defer_io=1u; s_move_halt_requested=0u;
  MotionMove_Step();
  s_move_defer_io=0u;
  if (s_move_halt_requested!=0u && s_move.active!=0u && s_move.step<MM_STOP_BEGIN) {
    MotionMove_Stop(1u);
  }
}

static MotionStatus_t motion_move_impl(float fwd_mm,float lat_mm,float vel_mm_s)
{
  memset(&s_move,0,sizeof(s_move));
  s_move.active=1u; s_move.fwd_mm=fwd_mm; s_move.lat_mm=lat_mm; s_move.vel_mm_s=vel_mm_s;
  s_move.operation_generation=Motion_GetOpGeneration();
  for (;;) {
    if (s_move.step==MM_CONTROL || s_move.step==MM_SOFT) { VofaConsole_Process(); }
    MotionMove_Advance();
    if (s_move.active==0u) { return s_move.result; }
    if (s_move.wait_ms!=0u) {
      const uint32_t elapsed=BSP_Time_GetMs()-s_move.wait_start;
      if (elapsed<s_move.wait_ms) { osDelay(s_move.wait_ms-elapsed); }
    }
  }
}

static MotionLocalReceipt_t MotionLocal_Receipt(void)
{
  if (s_move.result!=MOTION_OK || s_move.failed!=0u) { return MOTION_LOCAL_RECEIPT_FAILED; }
  if (s_move.active==0u) { return MOTION_LOCAL_RECEIPT_DONE; }
  return s_move.step==MM_CHECK?MOTION_LOCAL_QUEUED:MOTION_LOCAL_RUNNING;
}

MotionLocalReceipt_t Motion_LocalBegin(const MotionLocalRequest_t *req)
{
  if (req==NULL || req->command_id==0u || !isfinite(req->fwd_mm) || !isfinite(req->lat_mm) ||
      !isfinite(req->vel_mm_s) || req->vel_mm_s<=0.0f) { return MOTION_LOCAL_REJECTED; }
  if (s_move.local!=0u && req->command_id==s_move.request.command_id) {
    const MotionLocalRequest_t *old=&s_move.request;
    if (memcmp(&old->fwd_mm,&req->fwd_mm,sizeof(float))!=0 ||
        memcmp(&old->lat_mm,&req->lat_mm,sizeof(float))!=0 ||
        memcmp(&old->vel_mm_s,&req->vel_mm_s,sizeof(float))!=0 ||
        old->deadline_ms!=req->deadline_ms || old->limits_version!=req->limits_version) { return MOTION_LOCAL_REJECTED; }
    return MotionLocal_Receipt();
  }
  /* owner 互斥校验：Follow 停稳未 Release 期间全局态已离 IN_FLIGHT，
     须同时显式核对 s_follow.owner_held。 */
  if (s_follow.owner_held || s_move.active!=0u || s_move.stop_pending!=0u ||
      s_op_state==MOTION_OP_IN_FLIGHT || Motion_RouteOwnerActive()) { return MOTION_LOCAL_BUSY; }
  /* command_id由唯一runtime单调分配；耗尽要求新controller会话，不能回绕复活旧命令。 */
  if (req->command_id<=s_local_high_command) { return MOTION_LOCAL_REJECTED; }
  SiLocalLimits_t limits;
  limits = (SiLocalLimits_t){
      .valid = true, .version = req->limits_version,
      .max_fwd_mm = 2500.0f, .max_lat_mm = 2500.0f, .max_path_mm = 3000.0f,
      .max_velocity_mm_s = FIELD_NAV_SPEED_MAX_MM_S, .max_budget_ms = 60000u,
  };
  const uint32_t remaining=req->deadline_ms-BSP_Time_GetMs();
  const float length=MotionGeom_MoveLen(req->fwd_mm,req->lat_mm);
  if (remaining==0u || remaining>=0x80000000u || remaining>limits.max_budget_ms ||
      !isfinite(length) || length<=0.0f || length>limits.max_path_mm ||
      fabsf(req->fwd_mm)>limits.max_fwd_mm || fabsf(req->lat_mm)>limits.max_lat_mm ||
      req->vel_mm_s>limits.max_velocity_mm_s) { return MOTION_LOCAL_REJECTED; }
  memset(&s_move,0,sizeof(s_move));
  s_move.active=1u; s_move.local=1u; s_move.request=*req; s_move.limits=limits;
  s_move.fwd_mm=req->fwd_mm; s_move.lat_mm=req->lat_mm; s_move.vel_mm_s=req->vel_mm_s;
  s_local_high_command=req->command_id;
  Motion_OpBegin(); s_move.operation_generation=Motion_GetOpGeneration();
  return MOTION_LOCAL_QUEUED;
}

void Motion_LocalTick(uint32_t now_ms)
{
  if (s_move.local==0u || s_move.active==0u) { return; }
  /* 当前 owner 使用 BSP 同钟，拒绝大偏差未来戳（允许 MOTION_NOW_AHEAD_GUARD_MS
     覆盖 HAL TIM1 与 BSP SysTick 跨时基相位差，见 motion.h）。 */
  if ((int32_t)(now_ms-BSP_Time_GetMs())>MOTION_NOW_AHEAD_GUARD_MS) { s_move.cancel=1u; }
  if (s_move.cancel!=0u || (int32_t)(BSP_Time_GetMs()-s_move.request.deadline_ms)>=0) {
    s_move.failed=1u; s_move.result=MOTION_TIMEOUT;
  }
  MotionMove_Advance();
}

MotionLocalReceipt_t Motion_LocalCancel(uint32_t command_id)
{
  if (s_move.local==0u || command_id==0u || command_id!=s_move.request.command_id) { return MOTION_LOCAL_REJECTED; }
  if (s_move.active!=0u) { s_move.cancel=1u; }
  return MotionLocal_Receipt();
}

bool Motion_LocalGetSnapshot(MotionLocalSnapshot_t *out)
{
  if (out==NULL || s_move.local==0u) { return false; }
  MotionLocalPhase_t phase=MOTION_LOCAL_CONTROL;
  if (s_move.active==0u) { phase=s_move.result==MOTION_OK?MOTION_LOCAL_DONE:MOTION_LOCAL_FAILED; }
  else if (s_move.failed!=0u) { phase=MOTION_LOCAL_FAILED; }
  else if (s_move.step<=MM_IMU_WAIT) { phase=MOTION_LOCAL_PRECHECK; }
  else if (s_move.step<=MM_BASELINE) { phase=MOTION_LOCAL_BASELINE; }
  else if (s_move.step==MM_START) { phase=MOTION_LOCAL_START; }
  else if (s_move.step>=MM_STOP_BEGIN && s_move.step<=MM_DRAIN) { phase=MOTION_LOCAL_STOPPING; }
  else if (s_move.step==MM_SETTLE || s_move.step==MM_STILL) { phase=MOTION_LOCAL_SETTLE; }
  else if (s_move.step>=MM_FINAL) { phase=MOTION_LOCAL_FINAL_READ; }
  *out=(MotionLocalSnapshot_t){.command_id=s_move.request.command_id,.operation_generation=s_move.operation_generation,
    .phase=phase,.receipt=MotionLocal_Receipt(),.result=s_move.result,.stop_pending=s_move.stop_pending!=0u,
    .sample_valid=s_move.sample_valid!=0u,.sample_ms=s_move.sample_ms,.progress_mm=s_move.observed_progress,
    .target_fwd_mm=s_move.fwd_mm,.target_lat_mm=s_move.lat_mm};
  return true;
}
