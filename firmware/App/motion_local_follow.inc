/* ------------------------------------------------------------------
 * 连续速度跟随（LocalFollow）与轨迹速度换算
 * 本文件由 motion.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

static void Motion_LocalFollowAccount(uint32_t now)
{
  const float dt=(float)(now-s_local_follow.accounted_ms)*0.001f;
  s_local_follow.fwd_used+=fabsf(s_local_follow.delivered_fwd)*dt;
  s_local_follow.lat_used+=fabsf(s_local_follow.delivered_lat)*dt;
  s_local_follow.accounted_ms=now;
}

/* 四轮分时 TX 的批内上界；发送/停车失败也读取实际成功轮的命令账，不能虚清。 */
static void Motion_LocalFollowDelivery(const float before[4],uint32_t started)
{
  float after[4];
  Chassis_GetLastWheelLin(after);
  const uint32_t now=BSP_Time_GetMs();
  float fwd=0.25f*(before[0]+before[1]+before[2]+before[3]);
  float lat=0.25f*(-before[0]+before[1]+before[2]-before[3]);
  float fwd_bound=fabsf(fwd),lat_bound=fabsf(lat);
  /* Chassis 固定按0..3发送；每个已发送前缀都是可能的瞬时轮命令组合。
   * 对这些组合逐轴取上界，保留分时TX余量，同时不把恒定自转冒充平移。 */
  for(unsigned i=0u;i<4u;i++) {
    const float delta=0.25f*(after[i]-before[i]);
    fwd+=delta; lat+=(i==0u || i==3u)?-delta:delta;
    fwd_bound=fmaxf(fwd_bound,fabsf(fwd)); lat_bound=fmaxf(lat_bound,fabsf(lat));
  }
  const float dt=(float)(now-started)*0.001f;
  s_local_follow.fwd_used+=fwd_bound*dt; s_local_follow.lat_used+=lat_bound*dt;
  s_local_follow.accounted_ms=now;
  s_local_follow.delivered_fwd=0.25f*(after[0]+after[1]+after[2]+after[3]);
  s_local_follow.delivered_lat=0.25f*(-after[0]+after[1]+after[2]-after[3]);
  s_local_follow.delivered_ms=now;
}

bool Motion_LocalFollowBegin(uint32_t deadline_ms)
{
  if(s_follow.owner_held || s_move.active || s_move.stop_pending || Motion_RouteOwnerActive() ||
     s_op_state!=MOTION_OP_OK || s_op_gen==0u || s_op_gen==UINT32_MAX || s_need_zero ||
     !HWT_IsValid() || HWT_GetYawAgeMs()>HWT_YAW_STALE_MS ||
     !Motion_FollowFuture(deadline_ms,BSP_Time_GetMs())) { return false; }
  memset(&s_local_follow,0,sizeof(s_local_follow));
  s_local_follow.local=true;
  s_local_follow.accounted_ms=s_local_follow.delivered_ms=BSP_Time_GetMs();
  s_local_follow.started_ms=BSP_Time_GetMs(); s_local_follow.yaw_prev=HWT_GetYawDeg();
  memset(&s_follow,0,sizeof(s_follow));
  s_follow.claim.baseline_generation=s_op_gen; s_follow.claim.deadline_ms=deadline_ms;
  s_follow.owner_held=true; s_follow.phase=MOTION_FOLLOW_CLAIMED;
  s_follow_tick_valid=false; s_op_state=MOTION_OP_IN_FLIGHT;
  return true;
}

bool Motion_LocalFollowSetVelocity(float fwd,float lat,uint32_t valid_until_ms)
{
  if(s_trajectory.active && !s_trajectory.servicing) { return false; }
  if(!s_local_follow.local || !s_follow.owner_held || s_follow.phase!=MOTION_FOLLOW_CLAIMED) { return false; }
  if(!isfinite(fwd) || !isfinite(lat)) {
    Motion_FollowError(MOTION_FOLLOW_E_ARGUMENT); Motion_LocalFollowStop(true); return false;
  }
  s_local_follow.fwd=fwd; s_local_follow.lat=lat;
  s_local_follow.valid_until_ms=valid_until_ms;
  return true;
}

void Motion_LocalFollowStop(bool failed)
{
  if(s_trajectory.active && !s_trajectory.servicing) { return; }
  if(!s_local_follow.local || !s_follow.owner_held) { return; }
  if(failed) { Motion_FollowError(MOTION_FOLLOW_E_EVIDENCE); }
  s_local_follow.fwd=s_local_follow.lat=0.0f;
  (void)Motion_FollowStopCurrent(0u,s_follow.claim.deadline_ms);
}

/* 与 MoveTurn 相同的场→体变换；整条路线共用速度状态，节点处不重置。
 * 两平移轴各用 A/sqrt(2)、J/sqrt(2)，因此向量范数也不超过原 A/J。 */
static bool Motion_TrajectoryTwist(ChassisTwist_t *tw)
{
  const uint32_t now=BSP_Time_GetMs(), elapsed=now-s_trajectory.shaped_ms;
  if(elapsed>MOTION_PROFILE_DT_MAX_MS) { Motion_LocalFollowStop(true); return false; }
  const float dt=(float)elapsed*0.001f;
  float vx=0.0f,vy=0.0f,w=0.0f;
  const MotionTrajectoryReference_t *r=&s_trajectory.reference;
  if(!s_trajectory.stopping) {
    vx=r->world_vx_mm_s; vy=r->world_vy_mm_s;
    const float speed=hypotf(vx,vy);
    if(speed>r->speed_cap_mm_s) { const float scale=r->speed_cap_mm_s/speed; vx*=scale; vy*=scale; }
    w=r->desired_yaw_rate_rad_s+s_turn_kp*Wrap180(r->desired_yaw_deg-r->measured_yaw_deg);
    if(w>s_trajectory.angular_max) { w=s_trajectory.angular_max; }
    else if(w < -s_trajectory.angular_max) { w=-s_trajectory.angular_max; }
  }
  const float inv_sqrt2=0.7071067811865475f;
  MotionGeom_JerkStep(&s_trajectory.x,vx,dt,s_trajectory.accel*inv_sqrt2,s_trajectory.jerk*inv_sqrt2);
  MotionGeom_JerkStep(&s_trajectory.y,vy,dt,s_trajectory.accel*inv_sqrt2,s_trajectory.jerk*inv_sqrt2);
  MotionGeom_JerkStep(&s_trajectory.w,w,dt,s_trajectory.angular_accel,s_trajectory.angular_jerk);
  s_trajectory.shaped_ms=now;
  if(s_trajectory.stopping && s_trajectory.x.v==0.0f && s_trajectory.y.v==0.0f &&
     s_trajectory.w.v==0.0f && s_trajectory.x.a==0.0f && s_trajectory.y.a==0.0f && s_trajectory.w.a==0.0f) {
    Motion_LocalFollowStop(false); return false;
  }
  /* 车身继续转动时仍按当前真实 IMU 和固定世界锚转换，避免把采样后角位移丢掉。 */
  const float yaw=HWT_GetYawDeg()+s_trajectory.world_to_imu_offset_deg;
  const float c=MotionGeom_CosDeg(yaw), sn=MotionGeom_SinDeg(yaw);
  tw->vx=c*s_trajectory.x.v+sn*s_trajectory.y.v;
  tw->vy=-sn*s_trajectory.x.v+c*s_trajectory.y.v;
  tw->w=s_trajectory.w.v;
  return true;
}

void Motion_LocalFollowTick(uint32_t now_ms)
{
  if(s_trajectory.active && !s_trajectory.servicing) { return; }
  if(!s_local_follow.local || !s_follow.owner_held ||
     (s_local_follow.tick_valid && now_ms==s_local_follow.last_tick)) { return; }
  s_local_follow.tick_valid=true; s_local_follow.last_tick=now_ms;
  Motion_LocalFollowAccount(BSP_Time_GetMs());
  float before[4]; Chassis_GetLastWheelLin(before);
  const uint32_t started=BSP_Time_GetMs();
  const MotionFollowPhase_t phase=s_follow.phase;
  s_local_follow.servicing=true;
  Motion_FollowTick(now_ms);
  s_local_follow.servicing=false;
  if(phase!=MOTION_FOLLOW_CLAIMED || s_follow.phase!=MOTION_FOLLOW_CLAIMED) {
    if(phase==MOTION_FOLLOW_STOP_TX ||
       (phase==MOTION_FOLLOW_CLAIMED && s_follow.phase==MOTION_FOLLOW_STOP_STILL)) {
      Motion_LocalFollowDelivery(before,started);
    }
    else { Motion_LocalFollowAccount(BSP_Time_GetMs()); }
    return;
  }
  if((int32_t)(now_ms-BSP_Time_GetMs())>0 || s_need_zero || !HWT_IsValid() ||
     HWT_GetYawAgeMs()>HWT_YAW_STALE_MS) { Motion_LocalFollowStop(true); return; }
  const float yaw_now=HWT_GetYawDeg();
  if(Motion_YawGuard(s_local_follow.yaw_prev,yaw_now,
                     BSP_Time_GetMs()-s_local_follow.started_ms)!=0u) {
    Motion_LocalFollowStop(true); return;
  }
  s_local_follow.yaw_prev=yaw_now;
  const bool fresh=s_trajectory.active && s_trajectory.stopping ? true :
      Motion_FollowFuture(s_local_follow.valid_until_ms,BSP_Time_GetMs());
  if(s_trajectory.active && !s_trajectory.stopping && (!s_trajectory.has_reference || !fresh)) {
    Motion_FollowError(MOTION_FOLLOW_E_TIMEOUT); Motion_LocalFollowStop(true); return;
  }
  const bool moving=before[0]!=0.0f || before[1]!=0.0f || before[2]!=0.0f || before[3]!=0.0f;
  const bool zero_due=(!fresh || (!s_trajectory.active &&
      s_local_follow.fwd==0.0f && s_local_follow.lat==0.0f)) && moving;
  /* 丢帧撤速度优先于下一轮读回，不能在失证后先花一批读超时继续沿旧命令走。 */
  if(!zero_due && (!s_local_follow.ready || s_local_follow.read_next)) {
    /* 跨 Tick 建立轮证据：每拍只读一轮，不阻塞同任务臂推进。
       瞬时 BUSY 或未收齐不判永久失败（首拍 ready 保持 false 下一拍续做，不伪造基准）；
       运行期持续失证超新鲜度窗才触发停车。 */
    Odom_Update();
    Motion_LocalFollowAccount(BSP_Time_GetMs());
    if(Odom_GetBaselinedMask()==0x0Fu &&
       Motion_WheelFreshTrip(MOTION_WHEEL_FRESH_FAST_MS,0,0)==0u) {
      s_local_follow.ready=true; s_local_follow.read_next=false; return;
    }
    if(s_local_follow.ready) { Motion_LocalFollowStop(true); return; }
    if((uint32_t)(BSP_Time_GetMs()-s_local_follow.started_ms)>=1000u) {
      Dbg_Printf("LF evid mask=0x%02x timeout\r\n", (unsigned)Odom_GetBaselinedMask());
      Motion_LocalFollowStop(true); return;
    }
    return;   /* 首拍证据未齐：下一Tick续做 */
  }
  if(!zero_due && Motion_WheelStartEvidenceOk()==0u) { Motion_LocalFollowStop(true); return; }
  ChassisTwist_t tw={fresh?s_local_follow.fwd:0.0f,fresh?s_local_follow.lat:0.0f,0.0f};
  /* 跟随平移沿原走廊参考锁航向；无框/零速不单独旋转底盘。 */
  if(s_trajectory.active) { if(!Motion_TrajectoryTwist(&tw)) { return; } }
  else if(tw.vx!=0.0f || tw.vy!=0.0f) { tw.w=HeadingWCorr(); }
  /* 无隐藏故障停车/300ms等待：本拍只做原速度批，失败交现有停车核下一拍处理。 */
  const MotorBusStatus_t st=Chassis_SetTwist(&tw,false);
  Motion_LocalFollowDelivery(before,started);
  s_local_follow.read_next=true;
  /* 与 Arm 序列共享 X42 单事务总线：单次 BUSY 表示臂侧在途帧未走完，速度保留在邮箱、
     逐轮去重态已清，下一拍重发；其余真实 TX 故障仍走停车核。 */
  if(st!=MOTOR_BUS_OK && st!=MOTOR_BUS_BUSY) { Motion_FollowError(MOTION_FOLLOW_E_TX); Motion_LocalFollowStop(true); }
}

bool Motion_LocalFollowGetSnapshot(MotionLocalFollowSnapshot_t *out)
{
  if(!out || !s_local_follow.local) { return false; }
  const float dt=(float)(BSP_Time_GetMs()-s_local_follow.accounted_ms)*0.001f;
  *out=(MotionLocalFollowSnapshot_t){.follow=s_follow,.ready=s_local_follow.ready,
    .delivered_fwd_mm_s=s_local_follow.delivered_fwd,.delivered_lat_mm_s=s_local_follow.delivered_lat,
    .delivered_ms=s_local_follow.delivered_ms,
    .fwd_used_mm=s_local_follow.fwd_used+fabsf(s_local_follow.delivered_fwd)*dt,
    .lat_used_mm=s_local_follow.lat_used+fabsf(s_local_follow.delivered_lat)*dt};
  return true;
}

bool Motion_LocalFollowRelease(void)
{
  if(s_trajectory.active && !s_trajectory.servicing) { return false; }
  if(!s_local_follow.local || !s_follow.owner_held || !s_follow.physical_stopped ||
     s_follow.stop_pending || s_op_gen!=s_follow.stop_generation) { return false; }
  s_follow.owner_held=false; s_local_follow.local=false; return true;
}
