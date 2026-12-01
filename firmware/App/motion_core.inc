/* ------------------------------------------------------------------
 * 基础：可调参数、航向修正、急停、轮反馈新鲜度门、操作代次、起步曲线
 * 本文件由 motion.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* 航向闭环（直行/横移共用）：w 修正 = -Kp·yaw */
static float s_yaw_kp = 0.04f;              /* VOFA+ 命令 k= 可调 */
#define YAW_W_MAX            0.5f

/* 角速度阻尼增益（VOFA+ wd=，默认 0 = 跳过该项）。
   航向环与转弯环为纯 P，引入实测角速度 ω 后制导项正比于当前角速度，使快速转向与
   慢速逼近获得不同的刹车量。
   量纲：ω 为控制系 °/s，w 为 rad/s，阻尼项 = kd[秒] * ω * π/180。
   kd=0 时不调用 HWT_GetOmega()，确保关闭时控制路径不依赖浮点边界。 */
static float s_omega_kd = 0.0f;

/* 原地转（IMU P 环）：近目标自动减速，滞后预扣压过冲。
   与 s_turn_lead 成对调节（过冲角 ∝ ω），命令 kw=/l= 可调。 */
static float s_turn_w_max = 1.2f;            /* 角速度上限（rad/s）；命令 kw= 可调 */
#define TURN_MIN_RATIO       0.1875f        /* 近目标最低角速度 = 0.1875·max（防爬行卡死）。
   按 max 比例跟随而非固定 0.15：避免低 max 时近目标区间占比过大或 min > max
   吃掉限幅值。0.1875 = 0.15 / 0.8。 */
static float s_turn_kp   = 0.04f;           /* w = Kp·剩余角（rad/s per °）；命令 kt= 可调 */
static float s_turn_lead = 2.3f;           /* 停机滞后预扣（deg）；落点对此参数敏感约 13mm/°，与 kw 成对，命令 l= 可调 */
static float s_turn_deg  = 90.0f;           /* 标定转弯目标角；命令 t= 可调（freertos 读它） */
#define TURN_TIMEOUT_MS      15000u
#define TURN_MISS_DEG        25.0f          /* 转角校验阈值（见 Motion_Turn 末段校验） */
#define MOTION_DEG2RAD       0.01745329f    /* π/180；阻尼项角速度换算用（不为此引入 math.h） */

/* 直行到位/超时保护 */
#define STRAIGHT_TIMEOUT_MS  30000u
/* 直行反向截停：判停只认指令方向 s·d >= stop_at，无进展探针看 |d|；
   轮向/编码器符号错误或车被推回时，沿指令反方向累计 >= 一个进展量子（NP_MIN_MM）
   即触发故障停车并中止本段（打印 REVERSE 行）。段首基准在静止时读取，
   正常起步不应出现 10mm 净反向。 */
#define STRAIGHT_REVERSE_MM  NP_MIN_MM

/* 横向位置闭环（全向底盘）：vy 修正 = -K * 段内横向偏移（Odom_GetLateral），
   默认 0.6（0 = 关），VOFA+ 命令 kl= 可调，输出经 MotionGeom_LatVy 限幅。
   观测量局限：Odom_GetLateral() 与 Chassis_Inverse 共用同一麦轮权重表，
   纯滚轮打滑（轴不转、滚轮滚动）编码器不可见，编码器自洽不代表地面无滑移。
   因偏航导致的直行斜走漂移由下方场坐标 cross-track 积分器（ct）观测。 */
static float s_lat_kp = 0.6f;    /* mm/s per mm；建议 0.5~1.0，kl= 可调，0=关 */

/* 段内场坐标系 cross-track 积分器：
   直行段偏航斜走时车体系 ly 不可见，ct = Σ ds·sin(航向残差) 用于重建场坐标横向偏移。
   三态 cx=：0 = 喂 ly；+1/-1 = 喂 ct·sign。每段 Prepare 清零，输出经 MotionGeom_LatVy 限幅。
   STOP 行恒打印 ct（关闭时也作诊断探针）。 */
static float   s_ct_mm = 0.0f;     /* 段内场坐标横向累计（探针兼闭环输入） */
static int8_t  s_ct_mode = 0;      /* 0=ly  +1/-1=ct·sign */
static float   s_ct_d_prev = 0.0f; /* 上周期里程读数（算本周期 Δd） */

/* 直行判停滑行补偿：coast = s_coast_k * v（判停提前量，mm），0 = 关，
   VOFA+ 命令 kc= 可调，用于抵消判停后的惯性/斜坡滑行尾巴。 */
static float s_coast_k = 0.08f;     /* s（秒）；coast=k·v；与 acc 档及速度规划参数耦合，动一须重标其余 */

#define MOTION_ACCEL_MM_S2 600.0f /* 现用梯形加速度，减速距离由√(2as)决定。 */
#define DECEL_V_MIN_RATIO  0.2f  /* 减速末段最低速度比例：防爬行失速；0.2·v 硬刹冲击已比满速小 5× */

/* 角域整形的规划角加速度上限默认值（rad/s^2），语义为规划安全上限。
   默认 0 = 关闭整形（纯 P 行为）。
   整形期堵转武装改用 MotionGeom_TurnStallArmed（调度角与实际角进展差），
   不再依赖 |w_cmd| >= 0.9*w_max；运行时可用 al= 调节（见 s_turn_alpha）。 */
#define MOTION_TURN_ALPHA_RAD_S2_DEFAULT  0.0f

/* 运行时角加速度（rad/s^2，al= 可调，0 = 关整形）。
   只影响 SEG_TURN（Motion_Turn），不影响 SEG_MTURN。 */
static float s_turn_alpha = MOTION_TURN_ALPHA_RAD_S2_DEFAULT;

/* 斜行（SEG_MOVE）沿程速度 mm/s：MOVE 段参数为两轴位移分量，速度走本全局量。
   命令 sv= 可调，合法 (0, 600]。 */
static float s_move_v = 250.0f;

/* 斜行/MTURN 专用滑行系数：与纯轴不同源，配合速度规划与 acc 档标定。 */
static float s_coast_move = 0.10f;  /* 斜行与 MTURN 共用滑行系数（s） */

/* MTURN旋转目标随整段路径进度线性变化，无独立日程长度参数。 */

/* 段间停稳等待（只作用于正常到位路径，sm= 可调）：FE98 停车后等待 s_settle_ms
   再补读里程计终值并进入下一段。
   超时/堵转/中止等安全路径固定等 300ms，不受本值影响。
   sm 低于 300ms 时滑行可能未完全停稳，需同步调整 coast 补偿。 */
static uint32_t s_settle_ms = 150u;

/* 序列级横向累计探针：跨动作累加。不含转弯平移——Odom_GetLateral() 为轮速积分，
   纯原地转时四轮对称反转、输出约为 0。 */
static float s_lat_seq = 0.0f;

/* 走廊锁（绝对航向基准）：零位仅发车时设一次，s_yaw_ref 记录序列期望航向（指令角累计）。
   直行/横移锁定 s_yaw_ref 而非当前朝向，转弯误差在下段开头一次性纠正，不逐段累积。
   代价：陀螺漂移在整个序列内不重置（分钟级 <1°）。 */
static float  s_yaw_ref = 0.0f;
/* volatile 必需：本标志由 Motion_ResetSequence() 跨路径置位（VOFA 命令/中止），
   各运动原语控制循环持续轮询读取；单字节标志在本平台读写原子。 */
static volatile uint8_t s_need_zero = 1;

/* 角度卷绕到 [-180, 180]：转发至 motion_geom.h 共用实现。 */
static float Wrap180(float a)
{
  return MotionGeom_Wrap180(a);
}

/* 航向修正量（直行/横移）：w = -Kp·(yaw - 走廊基准)，限幅 */
static float HeadingWCorr(void)
{
  float w = -s_yaw_kp * Wrap180(HWT_GetYawDeg() - s_yaw_ref);
  /* 角速度阻尼（kd=0 时跳过）。符号为减：ω 与控制系 yaw 同符号（由 HWT_YAW_SIGN 决定），
     车往修正方向转时 ω 与 w 同号，减去 ω 项即提供刹车阻尼。
     方向异常应排查 HWT_YAW_SIGN 或链路读数，不要在此处反转符号。 */
  if (s_omega_kd > 0.0f) { w -= s_omega_kd * HWT_GetOmega() * MOTION_DEG2RAD; }
  if (w > YAW_W_MAX) { w = YAW_W_MAX; }
  else if (w < -YAW_W_MAX) { w = -YAW_W_MAX; }
  return w;
}

/* 本段 0x36 读回分类计数（仅在存在失败时打印，避免常态刷屏）。
   用于区分"不应答 TIMEOUT"与"应答但对不上 MISMATCH/坏 CRC"：
   前者查线束/供电，后者查帧格式/地址/总线竞争。 */
static void print_rd_stats(void)
{
  uint16_t ok[4], to[4], mm[4], cr[4];
  uint32_t fail = 0u;
  for (uint8_t i = 0u; i < 4u; i++) {
    Odom_GetReadStats(i, &ok[i], &to[i], &mm[i], &cr[i]);
    fail += (uint32_t)to[i] + (uint32_t)mm[i] + (uint32_t)cr[i];
  }
  if (fail == 0u) { return; }
  /* 首次非超时失败的原始帧：一次定性【回环 = 收到的就是我的请求】/【抢答 = 别的地址】/【脏帧】 */
  {
    static const char *const lbl[4] = { "FL", "FR", "RL", "RR" };
    static const char d[] = "0123456789ABCDEF";
    for (uint8_t i = 0u; i < 4u; i++) {
      uint8_t rb[12], n = 0u;
      char hex[3u * 12u + 1u];
      Odom_GetFailRx(i, rb, &n);
      if (n == 0u) { continue; }
      if (n > 12u) { n = 12u; }
      for (uint8_t j = 0u; j < n; j++) {
        hex[j * 3u + 0u] = d[(rb[j] >> 4) & 0x0Fu];
        hex[j * 3u + 1u] = d[rb[j] & 0x0Fu];
        hex[j * 3u + 2u] = ' ';
      }
      hex[n * 3u] = '\0';
      Dbg_Printf("RXFAIL %s n=%u %s\r\n", lbl[i], (unsigned)n, hex);
    }
  }
  /* to=超时(无应答) / mm=帧不符 / cr=坏 CRC(信号质量) */
  Dbg_Printf("RDSTAT to=%u/%u/%u/%u mm=%u/%u/%u/%u cr=%u/%u/%u/%u ok=%u/%u/%u/%u (FL/FR/RL/RR)\r\n",
             (unsigned)to[0], (unsigned)to[1], (unsigned)to[2], (unsigned)to[3],
             (unsigned)mm[0], (unsigned)mm[1], (unsigned)mm[2], (unsigned)mm[3],
             (unsigned)cr[0], (unsigned)cr[1], (unsigned)cr[2], (unsigned)cr[3],
             (unsigned)ok[0], (unsigned)ok[1], (unsigned)ok[2], (unsigned)ok[3]);
}

/* 停车封装：Chassis_Stop 内部已带退避重试（CHASSIS_STOP_MAX_ATTEMPTS，见 chassis.h），
   仅在最终失败时打印 STOPFAIL（st=最终失败状态，cs=累计故障轮数）。
   逐拍核（MOVE/STRAIGHT/LATERAL/TURN/MTURN）内部只登记故障停车，
   由独立 STOP 拍（MR_HALT/MM_HALT）执行四轮有界批次，不在控制拍内暗发整批停车。 */
static uint8_t s_move_defer_io;
static uint8_t s_move_halt_requested;
static uint32_t s_fl_twist_fail_t0;
static MotorBusStatus_t Motion_HaltChassisImmediate(void)
{
    s_fl_twist_fail_t0 = 0u;
    MotorBusStatus_t st = Chassis_Stop();
    if (st != MOTOR_BUS_OK) {
        Dbg_Printf("STOPFAIL st=%d cs=%u\r\n", (int)st,
                   (unsigned)Chassis_GetStopFaultCount());
    }
    return st;
}

static MotorBusStatus_t Motion_HaltChassisResult(void)
{
    if (s_move_defer_io != 0u) {
        s_move_halt_requested = 1u;
        return MOTOR_BUS_TIMEOUT;
    }
    return Motion_HaltChassisImmediate();
}

/* 错误路径使用的 best-effort 停车封装；正常到位路径使用上面的返回值版本。 */
static void Motion_HaltChassis(void)
{
    (void)Motion_HaltChassisResult();
}

/* ── 轮反馈新鲜度门 ──
   · X42 短帧读超时统一为 15ms（正常 ~6ms，一轮四轮全静默最多 60ms，见 x42.c）；
   · 偶发单拍/数拍丢读沿用上一拍读数继续走，持续超时无反馈才触发保护停车，
     并附打 [WD] 串口错误计数与四轮状态位；
   · 阈值从 field_params.h 统一调参。 */
#define MOTION_WHEEL_FRESH_FAST_MS FIELD_WHEEL_FRESH_FAST_MS
#define MOTION_WHEEL_FRESH_SLOW_MS FIELD_WHEEL_FRESH_SLOW_MS
#define MOTION_WHEEL_PRESTART_MS   500u   /* 段前预检：等全四轮首次应答的预算 */

static uint8_t s_wheel_pre_miss;          /* 预检失败时仍不合格的轮位图（缺基准∪过期，诊断打印用） */


/* 运行中新鲜度检查：任一轮距最近成功读回超过 fresh_ms（或从未读回）触发。
   返回 1 = 触发（idx/age 回填肇事轮）；0 = 四轮新鲜。只读算术，无总线访问，
   Turn 等原语可每控制拍调用而不改变 250ms 轮询节奏。 */
static uint8_t Motion_WheelFreshTrip(uint32_t fresh_ms, uint8_t *idx_out, uint32_t *age_out)
{
    const uint32_t now = BSP_Time_GetMs();
    for (uint8_t i = 0u; i < 4u; i++) {
        const uint32_t age = Odom_WheelLastOkAgeMs(i, now);
        if (age == ODOM_AGE_NEVER || age > fresh_ms) {
            if (idx_out != (uint8_t *)0) { *idx_out = i; }
            if (age_out != (uint32_t *)0) { *age_out = age; }
            return 1u;
        }
    }
    return 0u;
}

/* 新鲜度检查 + 诊断打印合一：tag 首字母区分调用场合（'S'=柔停 / 'E'=完成 / 'G'=首发前 /
   其它=主段）。打印按前缀字面量分分支输出。返回 1 = 触发（调用方走故障停车路径）。 */
static uint8_t Motion_WheelFreshFail(uint32_t fresh_ms, const char *tag)
{
    uint8_t i = 0u; uint32_t age = 0u;
    if (Motion_WheelFreshTrip(fresh_ms, &i, &age) == 0u) { return 0u; }
    if (tag[0] == '-' && tag[1] == 'S') {
        Dbg_Printf("WHEELSTALE-SOFT i=%u age=%u fresh=%u\r\n",
                   (unsigned)i, (unsigned)age, (unsigned)fresh_ms);
    } else if (tag[0] == '-' && tag[1] == 'E') {
        Dbg_Printf("WHEELSTALE-END i=%u age=%u fresh=%u\r\n",
                   (unsigned)i, (unsigned)age, (unsigned)fresh_ms);
    } else if (tag[0] == '-' && tag[1] == 'G') {
        Dbg_Printf("WHEELSTALE-GO i=%u age=%u fresh=%u\r\n",
                   (unsigned)i, (unsigned)age, (unsigned)fresh_ms);
    } else {
        Dbg_Printf("WHEELSTALE i=%u age=%u fresh=%u\r\n",
                   (unsigned)i, (unsigned)age, (unsigned)fresh_ms);
    }
    /* 失联时抓一行总线错误计数与四轮状态位（0xFF=无应答）便于定位 */
    {
        uint8_t sf[4] = {0xFFu, 0xFFu, 0xFFu, 0xFFu};
        for (uint8_t k = 0u; k < 4u; k++) {
            (void)X42_ReadStatusFlag(Chassis_GetWheelAddr(k), &sf[k]);
        }
        Dbg_Printf("[WD] rx=%lu err=%lu sf=%02X/%02X/%02X/%02X\r\n",
                   (unsigned long)MotorBus_GetRxByteCount(),
                   (unsigned long)MotorBus_GetRxErrCount(),
                   (unsigned)sf[0], (unsigned)sf[1],
                   (unsigned)sf[2], (unsigned)sf[3]);
    }
    return 1u;
}

/* 首条运动命令前的启动证据重验（预留钩子） */
static uint8_t Motion_WheelStartEvidenceOk(void)
{
    /* 发车前不因单轮偶发未应答拒发；行进中仍保留新鲜度保护 */
    return 1u;
}


/* ---- 停稳合同证据源（纯观测登记，不改变控制行为）----
   动作原语外壳统一登记：入口代次 +1、状态 IN_FLIGHT；出口按返回值记 OK/FAIL 与
   完成时刻，供 ChassisStill_Evaluate 按代次判定"新命令顶替旧许可"。
   MoveTurn(fwd=0) 委托 turn 的 impl（不穿壳），保证单操作单代次。
   PARAM 拒绝也推进代次并记 FAIL，撤销旧停稳许可。 */
static MotionStatus_t motion_straight_impl(float dist_mm, float vel_mm_s);
static MotionStatus_t motion_lateral_impl(float dist_mm, float vel_mm_s);
static MotionStatus_t motion_move_impl(float fwd_mm, float lat_mm, float vel_mm_s);
static MotionStatus_t motion_moveturn_impl(float fwd_mm, float yaw_delta_deg, float vel_mm_s);
static MotionStatus_t motion_turn_impl(float delta_deg);

static uint32_t       s_op_gen;                 /* 操作代次（1 起；0 = 从未执行） */
static MotionOpState_t s_op_state = MOTION_OP_NONE;
static uint32_t       s_op_done_ms;             /* 最近完成时刻（tick） */
static MotionFollowSnapshot_t s_follow;
static MotionFollowKey_t s_follow_retired;
static uint32_t s_follow_last_tick;
static bool s_follow_tick_valid;
static struct {
  bool local, ready, read_next, tick_valid, servicing;
  uint32_t last_tick, valid_until_ms, accounted_ms, delivered_ms, started_ms;
  float fwd, lat, delivered_fwd, delivered_lat, fwd_used, lat_used, yaw_prev;
} s_local_follow;
static struct {
  bool active, servicing, has_reference, stopping;
  MotionTrajectoryBegin_t request;
  MotionTrajectoryReference_t reference;
  MotionGeom_Jerk_t x, y, w;
  float world_to_imu_offset_deg;
  float accel, jerk, angular_accel, angular_jerk, angular_max;
  uint32_t shaped_ms;
} s_trajectory;

static void Motion_OpBegin(void)
{
    s_op_gen++;
    s_op_state = MOTION_OP_IN_FLIGHT;
}

static MotionStatus_t Motion_OpEnd(MotionStatus_t st)
{
    s_op_state = (st == MOTION_OK) ? MOTION_OP_OK : MOTION_OP_FAIL;
    s_op_done_ms = BSP_Time_GetMs();
    return st;
}

/* 起步签名入口合同：sj>0 且软到宽限窗内凑不出起步量子的配置在首次运动前以
   MOTION_PARAM 拒绝。纯 jerk 相位移 s(T)=j·T^3/6，凑足 NP_START_PROGRESS_MM 需
   j >= 6·Q/T^3 = 3.56 mm/s^3（T=1.5s, Q=2mm）；sj=0 地板起步不经此界。
   实现见下方 Motion_StartContractOk。 */

/* IMU 航向健康守卫：
   HWT_IsValid() 是一次性闩锁，IMU 中途掉线时 HWT_GetYawDeg() 会冻结在最后一帧。
   两条守卫任一触发即打印 + 停车 + MOTION_TIMEOUT，中止当前路径：
   · 帧龄：HWT_GetYawAgeMs() > HWT_YAW_STALE_MS(300) => 角度链路失效；
   · 跳变：|Wrap180(Δyaw)| > MOTION_YAW_JUMP_DEG => 读数异常（跨 ±180° 正常卷绕不误报）。 */
#define MOTION_YAW_JUMP_DEG   25.0f
/* 25° 推导（不是猜的）：合法最大角速度 = kw 守卫上限 2.5 rad/s（Motion_SetTurnWMax），
   最大控制周期 ≈90ms（chassis.c 流式去重注"运动循环每 ~90ms"口径）
   ⇒ 合法单拍最大转角 = 2.5 × 0.09 × 57.3 ≈ 12.9°，取 25° ≈ 1.9× 余量
   （容忍 ~175ms 的单拍抖动不误报）；真重启的跳变落点近似均匀分布，
   落在 ±25° 内漏检的概率仅 ~14%，且"冻结"类由帧龄门兜住，两类互补。 */

/* 返回 0=健康；1=帧龄超阈（IMU LOST）；2=跳变（IMU JUMP）。日志本函数打，停车调用方做。
   prev_yaw = 上一拍 HWT_GetYawDeg()（各原语在段首初始化一次；车段间静止，
   段间漂移 <0.01°，不会误触发跳变）。先判帧龄后判跳变：链路死了 yaw 必然冻结，
   冻结本身不构成跳变，但"死了"是更根本的故障，报告它而不是报一个 0° 跳变。 */
static uint8_t Motion_YawGuard(float prev_yaw, float now_yaw, uint32_t t_ms)
{
    const uint32_t age = HWT_GetYawAgeMs();
    if (age > HWT_YAW_STALE_MS) {
        Dbg_Printf("IMU LOST age=%u t=%u\r\n", (unsigned)age, (unsigned)t_ms);
        return 1u;
    }
    if (MotionGeom_YawStepOk(prev_yaw, now_yaw, MOTION_YAW_JUMP_DEG) == 0u) {
        Dbg_Printf("IMU JUMP dy=%d t=%u\r\n",
                   (int)MotionGeom_Wrap180(now_yaw - prev_yaw), (unsigned)t_ms);
        return 2u;
    }
    return 0u;
}

/* ---- v 通道 S 曲线（VOFA+ sj=，0 = 关 / 直通）----
   在 TrapSpeed 速度梯形之上再包一层加加速度限制（MotionGeom_JerkStep），
   将梯形交接拍的加速度阶跃平滑为 S 曲线。
   同步启动帧统一用 Motion_StartSpeed；sj>0 从零起步，Straight/Lateral/Move 带
   前瞻与正常收尾柔停，MTURN 不接柔停。
   开启后改变到位末速，须与 kc 配套标定。
   s_vjerk 为文件级单例，由各原语段首 Motion_VShapeReset 重置，权限有界。 */
static float s_vel_jerk = 20000.0f;    /* mm/s^3；0=关；当前标定 20000（a/J=30ms 柔停，滞后约 8mm） */
static MotionGeom_Jerk_t s_vjerk;      /* 沿程速度 + 加速度状态（段首重置） */

/* 起步签名入口合同（推导见 NP_START_GRACE_MS 注）：sj>0 且宽限窗内凑不出
   起步量子的配置在首次运动前以 MOTION_PARAM 拒绝。 */
#define MOTION_START_JERK_MIN_MM_S3 \
    (6.0f * NP_START_PROGRESS_MM * 1.0e9f / \
     ((float)NP_START_GRACE_MS * (float)NP_START_GRACE_MS * (float)NP_START_GRACE_MS))
static uint8_t Motion_StartContractOk(void)
{
    if (s_vel_jerk <= 0.0f) { return 1u; }   /* sj=0：地板起步，固定宽限覆盖 */
    return (s_vel_jerk >= MOTION_START_JERK_MIN_MM_S3) ? 1u : 0u;
}

/* Same initial value as the synchronized start frame. */
static float Motion_StartSpeed(float vel_mm_s)
{
    return (s_vel_jerk > 0.0f) ? 0.0f : DECEL_V_MIN_RATIO * vel_mm_s;
}

static void Motion_VShapeReset(float vel_mm_s)
{
    MotionGeom_JerkInit(&s_vjerk, Motion_StartSpeed(vel_mm_s));
}

/* 每拍把 TrapSpeed 的目标速度过一遍 jerk 限制；sj=0 直接返回目标。 */
static float Motion_VShape(float target_v, float dt_s)
{
    /* NAV 只降低参考目标，再交原 jerk 状态积分；不把 cap 冒充已交付速度。
     * 默认 cap=0，原阻塞/未启用 NAV 的路线逐拍数学保持原样。 */
    const float nav_cap = MotionRoute_ActiveSpeedCap();
    if (nav_cap > 0.0f && target_v > nav_cap) { target_v = nav_cap; }
    if (s_vel_jerk <= 0.0f) { return target_v; }
    return MotionGeom_JerkStep(&s_vjerk, target_v, dt_s,
                               MOTION_ACCEL_MM_S2, s_vel_jerk);
}

/* ---- ω 通道 S 曲线（VOFA+ wj=，默认 0 = 关 / 直通）----
   与 v 通道同构：在 TrapOmega 角速度梯形之上包一层加加速度限制（JerkStep）。
   两条旁路：
     · s_omega_jerk <= 0 => 直通；
     · s_turn_alpha <= 0 => 直通（jerk 限制器以 al= 作为角加速度上限）。
   安全不变量：wj>0 必然要求 al>0，此时 Motion_Turn 堵转武装走
   MotionGeom_TurnStallArmed，避免 S 曲线缓升期间停用堵转保护。
   顺序：整形在前、wd= 阻尼在后（反馈项不被磨平）。
   s_wjerk 为文件级单例，每段段首 Motion_WShapeReset 重置，权限有界。 */
static float s_omega_jerk = 0.0f;        /* rad/s³；0 = 关（旁路：输出 = TrapOmega/纯 P 原值） */
static MotionGeom_Jerk_t s_wjerk;        /* 角速度 + 角加速度状态（段首重置） */

/* 段首重置。w0 必须带符号（= dir·w_min）：转弯方向可为负，JerkStep 的释放预测
   与误差判断均为符号敏感，初值符号错误会导致首拍反向冲击。
   取首拍目标值作初值避免指令阶跃（α>0 时首拍 TrapOmega 经地板恰好给出 w_min）。 */
static void Motion_WShapeReset(float w0_rad_s)
{
    MotionGeom_JerkInit(&s_wjerk, w0_rad_s);
}

static float Motion_WShape(float target_w, float dt_s)
{
    if (s_omega_jerk <= 0.0f) { return target_w; }
    if (s_turn_alpha  <= 0.0f) { return target_w; }   /* wj 依赖 al */
    return MotionGeom_JerkStep(&s_wjerk, target_w, dt_s, s_turn_alpha, s_omega_jerk);
}
