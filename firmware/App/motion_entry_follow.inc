/* ------------------------------------------------------------------
 * 五个对外动作入口与跟随事务（Follow）
 * 本文件由 motion.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* 阻塞原语入口占用守卫：跟随持有 / 斜行在途 / 停车未决 / 路线 owner 任一占用即拒绝。 */
static int motion_entry_busy(void)
{
    return s_follow.owner_held || s_move.active!=0u || s_move.stop_pending!=0u || Motion_RouteOwnerActive();
}

/* ---- 动作原语外壳（登记代次/在途/完成）---- */
MotionStatus_t Motion_Straight(float dist_mm, float vel_mm_s)
{
    if (motion_entry_busy()) { return MOTION_TIMEOUT; }
    Motion_OpBegin();
    return Motion_OpEnd(motion_straight_impl(dist_mm, vel_mm_s));
}
MotionStatus_t Motion_Lateral(float dist_mm, float vel_mm_s)
{
    if (motion_entry_busy()) { return MOTION_TIMEOUT; }
    Motion_OpBegin();
    return Motion_OpEnd(motion_lateral_impl(dist_mm, vel_mm_s));
}
MotionStatus_t Motion_Move(float fwd_mm, float lat_mm, float vel_mm_s)
{
    if (motion_entry_busy()) { return MOTION_TIMEOUT; }
    Motion_OpBegin();
    return Motion_OpEnd(motion_move_impl(fwd_mm, lat_mm, vel_mm_s));
}
MotionStatus_t Motion_MoveTurn(float fwd_mm, float yaw_delta_deg, float vel_mm_s)
{
    if (motion_entry_busy()) { return MOTION_TIMEOUT; }
    Motion_OpBegin();
    return Motion_OpEnd(motion_moveturn_impl(fwd_mm, yaw_delta_deg, vel_mm_s));
}
MotionStatus_t Motion_Turn(float delta_deg)
{
    if (motion_entry_busy()) { return MOTION_TIMEOUT; }
    Motion_OpBegin();
    return Motion_OpEnd(motion_turn_impl(delta_deg));
}

/* 唯一跟随事务：Stop TX 和轮侧静止为独立事实，首错不可被晚到停稳覆盖。 */
static bool Motion_FollowKeySame(const MotionFollowKey_t *a,const MotionFollowKey_t *b)
{
  return a->controller_epoch==b->controller_epoch && a->work_epoch==b->work_epoch &&
         a->work_id==b->work_id && a->follow_generation==b->follow_generation;
}
static bool Motion_FollowFuture(uint32_t deadline,uint32_t now)
{ const uint32_t d=deadline-now; return d!=0u && d<UINT32_C(0x80000000); }
static void Motion_FollowError(MotionFollowError_t e)
{ if(s_follow.first_error==MOTION_FOLLOW_E_NONE) { s_follow.first_error=e; } }
/* Follow 内部代次失配/耗尽时的持续安全停车：锁存 EPOCH 后撤交付（stop_pending=1），
   保留 owner 与原 job 截止，复用 STOP_TX/STOP_STILL 核。
   不调用 OpBegin（不覆盖或回绕异常代次），stop_generation 保持 0（永不签正常完成）；
   迟到安全停稳只清物理未决，EPOCH 与业务失败保持。身份故障（E_IDENTITY）不走此分支。 */
static void Motion_FollowEpochSafetyStop(void)
{
  Motion_FollowError(MOTION_FOLLOW_E_EPOCH);
  s_follow.stop_command_id=0u;                          /* 本地故障停车意图（不可发布正常完成） */
  s_follow.stop_deadline_ms=s_follow.claim.deadline_ms; /* 沿原 job 截止，不延长业务 */
  s_follow.stop_generation=0u;                          /* 无合法停车代次 */
  s_follow.stop_pending=true;                           /* 物理未决保持 */
  s_follow.phase=MOTION_FOLLOW_STOP_TX;                 /* 转入持续安全停车 */
}
bool Motion_FollowClaim(const MotionFollowClaim_t *r)
{
  uint32_t now=BSP_Time_GetMs();
  if(s_local_follow.local) { return false; }
  if(!r || !r->key.controller_epoch || !r->key.work_epoch || !r->key.work_id ||
     !r->key.follow_generation || !Motion_FollowFuture(r->deadline_ms,now)) { return false; }
  if(s_follow.owner_held) {
    return s_follow.phase==MOTION_FOLLOW_CLAIMED && Motion_FollowKeySame(&s_follow.claim.key,&r->key) &&
           s_follow.claim.baseline_generation==r->baseline_generation && s_follow.claim.deadline_ms==r->deadline_ms;
  }
  if(s_follow_retired.controller_epoch &&
     (r->key.controller_epoch!=s_follow_retired.controller_epoch || r->key.work_epoch!=s_follow_retired.work_epoch ||
      r->key.work_id<s_follow_retired.work_id ||
      (r->key.work_id==s_follow_retired.work_id && r->key.follow_generation<=s_follow_retired.follow_generation))) { return false; }
  if(s_op_state!=MOTION_OP_OK || s_op_gen==0u || s_op_gen==UINT32_MAX ||
     r->baseline_generation!=s_op_gen || s_need_zero || s_move.active || s_move.stop_pending ||
     Motion_RouteOwnerActive()) { return false; }
  memset(&s_follow,0,sizeof(s_follow)); s_follow.claim=*r;
  s_follow.phase=MOTION_FOLLOW_CLAIMED; s_follow.owner_held=true;
  s_follow_tick_valid=false; s_op_state=MOTION_OP_IN_FLIGHT;
  return true;
}
static bool Motion_FollowStopCurrent(uint32_t command,uint32_t deadline)
{
  if(s_follow.phase!=MOTION_FOLLOW_CLAIMED) {
    return s_follow.stop_command_id==command && s_follow.stop_deadline_ms==deadline;
  }
  if(s_op_gen!=s_follow.claim.baseline_generation || s_op_gen==UINT32_MAX) {
    Motion_FollowEpochSafetyStop(); return false;      /* 不停在 CLAIMED 空转，立即持续停车 */
  }
  if(!Motion_FollowFuture(deadline,BSP_Time_GetMs())) { Motion_FollowError(MOTION_FOLLOW_E_TIMEOUT); }
  if((uint32_t)(deadline-s_follow.claim.deadline_ms)<UINT32_C(0x80000000) &&
     deadline!=s_follow.claim.deadline_ms) { return false; }
  s_follow.stop_command_id=command; s_follow.stop_deadline_ms=deadline;
  Motion_OpBegin(); s_follow.stop_generation=s_op_gen;
  s_follow.stop_pending=true; s_follow.phase=MOTION_FOLLOW_STOP_TX;
  return true;
}
bool Motion_FollowStop(const MotionFollowKey_t *key,uint32_t command,uint32_t deadline)
{
  if(s_local_follow.local || !key || !s_follow.owner_held ||
     !Motion_FollowKeySame(key,&s_follow.claim.key)) { return false; }
  return Motion_FollowStopCurrent(command,deadline);
}
void Motion_FollowTick(uint32_t now)
{
  /* 本地流由 Arm 同一 owner 调用 LocalFollowTick；运行时的远端 Tick 不重复推进。 */
  if(s_local_follow.local && !s_local_follow.servicing) { return; }
  if(!s_follow.owner_held || (s_follow_tick_valid && s_follow_last_tick==now)) { return; }
  s_follow_tick_valid=true; s_follow_last_tick=now;
  if(s_follow.phase==MOTION_FOLLOW_CLAIMED) {
    if(s_op_gen!=s_follow.claim.baseline_generation || s_op_gen==UINT32_MAX) {
      /* Tick 每拍核实际代次，失配/耗尽立即转安全停车，当拍落到下方 STOP_TX 执行停车。 */
      Motion_FollowEpochSafetyStop();
    }
    else if(!Motion_FollowFuture(s_follow.claim.deadline_ms,now)) {
      Motion_FollowError(MOTION_FOLLOW_E_TIMEOUT);
      (void)Motion_FollowStopCurrent(0u,s_follow.claim.deadline_ms);
      return;
    }
    else { return; }
  }
  if(s_follow.phase!=MOTION_FOLLOW_STOP_TX && s_follow.phase!=MOTION_FOLLOW_STOP_STILL) { return; }
  if(s_op_gen!=s_follow.stop_generation) { Motion_FollowError(MOTION_FOLLOW_E_EPOCH); }
  if(!Motion_FollowFuture(s_follow.stop_deadline_ms,now)) { Motion_FollowError(MOTION_FOLLOW_E_TIMEOUT); }
  if(s_follow.phase==MOTION_FOLLOW_STOP_TX) {
    MotorBusStatus_t st=Chassis_Stop();
    if(!Motion_FollowFuture(s_follow.stop_deadline_ms,BSP_Time_GetMs())) { Motion_FollowError(MOTION_FOLLOW_E_TIMEOUT); }
    if(st!=MOTOR_BUS_OK) { Motion_FollowError(MOTION_FOLLOW_E_TX); return; }
    s_follow.tx_complete=true; Motion_StillBegin(); s_still.stop_only=1u;
    s_follow.phase=MOTION_FOLLOW_STOP_STILL; return;
  }
  uint8_t result=Motion_StillStep();
  if(!Motion_FollowFuture(s_follow.stop_deadline_ms,BSP_Time_GetMs())) { Motion_FollowError(MOTION_FOLLOW_E_TIMEOUT); }
  if(result==2u) { return; }
  if(result==0u) { Motion_FollowError(MOTION_FOLLOW_E_EVIDENCE); s_follow.phase=MOTION_FOLLOW_STOP_TX; return; }
  s_follow.physical_stopped=true; s_follow.stop_pending=false; s_follow.phase=MOTION_FOLLOW_STOPPED;
  if(s_op_gen==s_follow.stop_generation) {
    (void)Motion_OpEnd(s_follow.first_error==MOTION_FOLLOW_E_NONE?MOTION_OK:MOTION_TIMEOUT);
  }
}
bool Motion_FollowGetSnapshot(MotionFollowSnapshot_t *out)
{ if(!out) { return false; } *out=s_follow; return s_follow.phase!=MOTION_FOLLOW_NONE; }
bool Motion_FollowRelease(const MotionFollowKey_t *key)
{
  if(s_local_follow.local || !key || !s_follow.owner_held || !Motion_FollowKeySame(key,&s_follow.claim.key) ||
     !s_follow.physical_stopped || s_follow.stop_pending || s_op_gen!=s_follow.stop_generation) { return false; }
  s_follow_retired=*key; s_follow.owner_held=false; return true;
}
