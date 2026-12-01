/* ------------------------------------------------------------------
 * 轨迹接口、参数读写、初始化与序列复位
 * 本文件由 motion.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

static bool Motion_TrajectoryKeySame(const MotionTrajectoryKey_t *a,const MotionTrajectoryKey_t *b)
{
  return a && b && a->controller_epoch==b->controller_epoch && a->run_epoch==b->run_epoch &&
      a->run_operation_id==b->run_operation_id && a->route_generation==b->route_generation &&
      a->request_id==b->request_id;
}

bool Motion_TrajectoryBegin(const MotionTrajectoryBegin_t *r)
{
  if(!r || !r->key.controller_epoch || !r->key.run_epoch || !r->key.run_operation_id ||
     !r->key.route_generation || !r->key.request_id || !r->pose_epoch ||
     !isfinite(r->world_yaw_deg) || !MotionRoute_TransCapAvailable() ||
     !isfinite(s_turn_alpha) || s_turn_alpha<=0.0f ||
     !isfinite(s_omega_jerk) || s_omega_jerk<=0.0f ||
     !isfinite(s_turn_w_max) || s_turn_w_max<=0.0f || s_trajectory.active) { return false; }
  if(!Motion_LocalFollowBegin(r->deadline_ms)) { return false; }
  memset(&s_trajectory,0,sizeof(s_trajectory));
  s_trajectory.active=true; s_trajectory.request=*r;
  s_trajectory.world_to_imu_offset_deg=Wrap180(r->world_yaw_deg-HWT_GetYawDeg());
  s_trajectory.accel=MOTION_ACCEL_MM_S2; s_trajectory.jerk=s_vel_jerk;
  s_trajectory.angular_accel=s_turn_alpha; s_trajectory.angular_jerk=s_omega_jerk;
  s_trajectory.angular_max=s_turn_w_max; s_trajectory.shaped_ms=BSP_Time_GetMs();
  return true;
}

bool Motion_TrajectorySetReference(const MotionTrajectoryKey_t *key,const MotionTrajectoryReference_t *r)
{
  if(!s_trajectory.active || !Motion_TrajectoryKeySame(key,&s_trajectory.request.key) ||
     s_trajectory.stopping || s_follow.phase!=MOTION_FOLLOW_CLAIMED) { return false; }
  const uint32_t now=BSP_Time_GetMs();
  if(!r || r->pose_epoch!=s_trajectory.request.pose_epoch ||
     (uint32_t)(now-r->sampled_ms)>=UINT32_C(0x80000000) ||
     !Motion_FollowFuture(r->valid_until_ms,now) ||
     !Motion_FollowFuture(r->valid_until_ms,r->sampled_ms) ||
     (uint32_t)(s_trajectory.request.deadline_ms-r->valid_until_ms)>=UINT32_C(0x80000000) ||
     !isfinite(r->world_vx_mm_s) || !isfinite(r->world_vy_mm_s) ||
     !isfinite(hypotf(r->world_vx_mm_s,r->world_vy_mm_s)) ||
     !isfinite(r->desired_yaw_deg) || !isfinite(r->desired_yaw_rate_rad_s) ||
     !isfinite(r->measured_yaw_deg) || !isfinite(r->speed_cap_mm_s) ||
     r->speed_cap_mm_s<=0.0f || r->speed_cap_mm_s>MOTION_MOVE_V_MAX) {
    (void)Motion_TrajectoryStop(key,true); return false;
  }
  s_trajectory.reference=*r; s_trajectory.has_reference=true;
  s_local_follow.valid_until_ms=r->valid_until_ms;
  return true;
}

void Motion_TrajectoryTick(uint32_t now_ms)
{
  if(!s_trajectory.active) { return; }
  s_trajectory.servicing=true;
  Motion_LocalFollowTick(now_ms);
  s_trajectory.servicing=false;
}

bool Motion_TrajectoryStop(const MotionTrajectoryKey_t *key,bool failed)
{
  if(!s_trajectory.active || !Motion_TrajectoryKeySame(key,&s_trajectory.request.key)) { return false; }
  s_trajectory.stopping=true;
  if(failed) {
    s_trajectory.servicing=true; Motion_LocalFollowStop(true); s_trajectory.servicing=false;
  } else if(s_follow.phase==MOTION_FOLLOW_CLAIMED) { s_follow.stop_pending=true; }
  return true;
}

bool Motion_TrajectoryGetSnapshot(MotionTrajectorySnapshot_t *out)
{
  if(!out || !s_trajectory.active) { return false; }
  *out=(MotionTrajectorySnapshot_t){.key=s_trajectory.request.key,.follow=s_follow,
    .ready=s_local_follow.ready,.sampled_ms=s_trajectory.shaped_ms,
    .world_vx_mm_s=s_trajectory.x.v,.world_vy_mm_s=s_trajectory.y.v,
    .world_ax_mm_s2=s_trajectory.x.a,.world_ay_mm_s2=s_trajectory.y.a,
    .omega_rad_s=s_trajectory.w.v,.alpha_rad_s2=s_trajectory.w.a};
  return true;
}

bool Motion_TrajectoryRelease(const MotionTrajectoryKey_t *key)
{
  if(!s_trajectory.active || !Motion_TrajectoryKeySame(key,&s_trajectory.request.key)) { return false; }
  s_trajectory.servicing=true;
  const bool released=Motion_LocalFollowRelease();
  s_trajectory.servicing=false;
  if(!released) { return false; }
  if(s_follow.first_error==MOTION_FOLLOW_E_NONE && s_trajectory.has_reference) {
    s_yaw_ref=Wrap180(s_trajectory.reference.desired_yaw_deg-s_trajectory.world_to_imu_offset_deg);
  }
  s_trajectory.active=false;
  return true;
}

float Motion_GetAccel(void) { return MOTION_ACCEL_MM_S2; }

/* ---- 停稳合同证据源 getter（只读；ChassisStill_Evaluate 消费）---- */
uint32_t Motion_GetOpGeneration(void) { return s_op_gen; }
MotionOpState_t Motion_GetOpState(void) { return s_op_state; }
uint32_t Motion_GetOpDoneMs(void) { return s_op_done_ms; }

void Motion_Init(void)
{
  if(s_follow.owner_held) { return; }
  memset(&s_trajectory,0,sizeof(s_trajectory));
  memset(&s_local_follow,0,sizeof(s_local_follow));
  memset(&s_move,0,sizeof(s_move)); s_local_high_command=0u;
  s_move_defer_io=0u; s_move_halt_requested=0u;
  s_lat_seq = 0.0f;     /* 序列级横向探针清零 */
  s_yaw_ref = 0.0f;     /* 走廊基准清零（首次 Prepare 时重新零位） */
  s_need_zero = 1;
  HWT_Init();           /* 启动 USART2 IT 接收（帧解析在 RX 中断） */
  /* 程序启动时将操作代次与结果显式清零（0 = 从未执行），
     区别于 Motion_ResetSequence（任务重置只推进代次、绝不归零，防旧代次复用）。 */
  s_op_gen = 0u;
  s_op_state = MOTION_OP_NONE;
  s_op_done_ms = 0u;
}

/* ---- 运行时调参（VOFA+ 控制台调用，立即生效）---- */
void Motion_SetYawKp(float kp)   { if (kp > 0.0f && kp < MOTION_YAW_KP_MAX) { s_yaw_kp = kp; } }
/* 角速度阻尼（VOFA+ wd=，单位=秒；ω 为 °/s、w 为 rad/s，π/180 在乘式内）。
   默认 0 = 跳过阻尼项；合法域 [0, MOTION_OMEGA_KD_MAX]（0.25，与控制台共用单源宏）。
   近目标处 w_min=0.225 rad/s，kd > 0.195~0.230 会使制导项反号，上界 0.25 防止误用。
   比赛构建下 wd= 被整类 NAK，赛中恒为编译默认值。 */
void  Motion_SetOmegaKd(float kd) { if (kd >= 0.0f && kd <= MOTION_OMEGA_KD_MAX) { s_omega_kd = kd; } }
float Motion_GetOmegaKd(void)     { return s_omega_kd; }
void Motion_SetTurnKp(float kp)  { if (kp > 0.0f && kp < MOTION_YAW_KP_MAX) { s_turn_kp = kp; } }
void Motion_SetTurnLead(float d) { if (d > 0.0f && d < MOTION_TURN_LEAD_MAX) { s_turn_lead = d; } }
void Motion_SetTurnDeg(float d)  { if (d > -180.0f && d < 180.0f) { s_turn_deg = d; } }
void Motion_SetLatKp(float kp)   { if (kp >= 0.0f && kp < MOTION_LAT_KP_MAX) { s_lat_kp = kp; } }
/* cross-track 输入选择（VOFA cx=）：-1/0/+1，0=ly 输入 */
void Motion_SetCtMode(int8_t m)  { if (m >= -1 && m <= 1)          { s_ct_mode = m; } }
void Motion_SetCoastK(float k)   { if (k >= 0.0f && k < MOTION_COAST_K_MAX) { s_coast_k = k; } }
/* 段间停稳等待 ms（VOFA+ sm= 可调，合法 0~1000）：0 = 完全不等待直接衔接下一段。
   仅改正常到位路径；超时/堵转/中止仍固定等 300ms（安全路径不可调）。 */
void Motion_SetSettleMs(uint32_t ms) { if (ms <= 1000u) { s_settle_ms = ms; } }
uint32_t Motion_GetSettleMs(void)     { return s_settle_ms; }
/* 斜行沿程速度（VOFA sv=）：上限 600 mm/s（约对应 150rpm 纯沿程，未含差速分量） */
void Motion_SetMoveV(float v) { if (v > 0.0f && v <= MOTION_MOVE_V_MAX) { s_move_v = v; } }
float Motion_GetMoveV(void)   { return s_move_v; }
/* 转弯角速度上限（rad/s）：下限 0.2 保证高于抬底比例死区，上限 2.5 供实验调节。
   停机过冲角 ∝ ω，改本值须同步调整预扣 l=，见 motion.h。 */
void Motion_SetTurnWMax(float v) { if (v >= 0.2f && v <= 2.5f)      { s_turn_w_max = v; } }   /* 上限 2.5（默认 1.2） */
/* 角域整形的角加速度上限（rad/s^2）：上界 0.6 rad/s^2 为规划安全上限，
   非有限数被闭区间比较拒收。 */
void Motion_SetTurnAlpha(float v) { if (v >= 0.0f && v <= MOTION_TURN_ALPHA_MAX) { s_turn_alpha = v; } }

/* v 通道 S 曲线加加速度（VOFA+ sj=）：mm/s^3，0 = 关（直通）。
   合法域 [0, MOTION_VEL_JERK_MAX]（与控制台共用单源宏）。
   参考：a=600 时三角形加速度段速度增量 a^2/j（j=2000 约 180mm/s，j=20000 约 18mm/s）。
   开启后须与 kc= 配套标定。 */
void  Motion_SetVelJerk(float j) { if (j >= 0.0f && j <= MOTION_VEL_JERK_MAX) { s_vel_jerk = j; } }
float Motion_GetVelJerk(void)    { return s_vel_jerk; }

/* ω 通道 S 曲线加加速度（VOFA+ wj=）：rad/s^3，默认 0 = 关（直通）。
   合法域 [0, MOTION_OMEGA_JERK_MAX]（0..20，与控制台共用单源宏）。
   依赖 al>0（加速度上限取 s_turn_alpha，α=0 时 Motion_WShape 直通，控制台会打印 WARN）。
   比赛构建下 wj= 随 'w' 首字母整类 NAK，赛中恒为编译默认 0。 */
void  Motion_SetOmegaJerk(float j) { if (j >= 0.0f && j <= MOTION_OMEGA_JERK_MAX) { s_omega_jerk = j; } }
float Motion_GetOmegaJerk(void)    { return s_omega_jerk; }

float Motion_GetYawKp(void)   { return s_yaw_kp; }
float Motion_GetTurnKp(void)  { return s_turn_kp; }
float Motion_GetTurnLead(void){ return s_turn_lead; }
float Motion_GetTurnDeg(void)  { return s_turn_deg; }
float Motion_GetLatKp(void)    { return s_lat_kp; }
int8_t Motion_GetCtMode(void)  { return s_ct_mode; }
float Motion_GetCoastK(void)    { return s_coast_k; }
float Motion_GetTurnWMax(void) { return s_turn_w_max; }
float Motion_GetTurnAlpha(void) { return s_turn_alpha; }   /* 0 = 整形关闭 */
/* 当前生效的近目标最低角速度（= max · TURN_MIN_RATIO）：供 VOFA+ 回显，
   避免把比例在 vofa_console.c 再写一遍、改宏后回显与实际不一致 */
float Motion_GetTurnWMin(void) { return s_turn_w_max * TURN_MIN_RATIO; }

/* 标定重置（VOFA+ s=/z=、Mission_Abort 调用）：清走廊基准、强制下个动作重新零位，
   并立即撤销旧停稳许可：操作代次 +1（不归零，防旧代次复用），结果记 NONE，
   绑定旧代次的停稳判定失效（NOT_STOPPED），直到下一条原语完成。
   在途原语被 s_need_zero 打断后返回 MOTION_TIMEOUT，OpEnd 记 FAIL。 */
void Motion_ResetSequence(void)
{
  if(s_follow.owner_held) {
    if(s_trajectory.active) { (void)Motion_TrajectoryStop(&s_trajectory.request.key,true); }
    else if(s_local_follow.local) { Motion_LocalFollowStop(true); }
    else { (void)Motion_FollowStop(&s_follow.claim.key,0u,s_follow.claim.deadline_ms); }
    return;
  }
  s_yaw_ref = 0.0f;
  s_need_zero = 1;
  s_lat_seq = 0.0f;
  s_op_gen++;
  s_op_state = MOTION_OP_NONE;
}
