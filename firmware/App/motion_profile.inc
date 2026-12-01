/* ------------------------------------------------------------------
 * 限 jerk 的平移速度规划（候选）：状态、分段计划、终端收尾
 * 本文件由 motion.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

static ChassisTwist_t s_motion_twist;

/* ── 平移七段限 jerk 轨迹模式（默认关闭，模式契约见 motion.h）──
   状态放文件作用域静态而非原语局部变量，以控制调用链栈帧开销；
   各原语在同一任务顺序执行，段首重置、权限有界。
   enabled=0 时下列变量除 s_prof_cand 外均不读写。 */
static MotionProfileCandidate_t s_prof_cand = { 0u, {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 0.0f };
static MotionProfile_t s_prof;            /* 本段计划（段首 Plan 一次，控制拍只采样） */
static uint32_t s_prof_ref_ms;            /* 有界参考钟：只按钳位后的 dt 推进 */
static uint32_t s_prof_last_ms;           /* 上一拍墙钟（算 dt / 跳变 / 滞后） */
static uint32_t s_prof_timeout_ms;        /* 本段总时限（由计划时长推导，封 STRAIGHT_TIMEOUT_MS） */
static uint8_t  s_prof_active;            /* 本段是否走候选（诊断读回） */
static const char *s_prof_axis_tag = "S"; /* 诊断行里的轴向标签（S/L/M） */

/* ── 平移轨迹模式终端收尾、沿程裁决与完成证据状态 ──
   - 终端收尾：标量 v_ref=0 不等于最终轮命令为 0（末段航向/横向修正仍可产生差速），
     尾段逐分量按双向速率合同连续收到全零后再走停车事务；
   - 沿程裁决：实测越过 goal+tol 或欠跟随超预算立即故障停；
   - 完成证据：停车事务后取真实四轮两拍证据，过预发布停稳门才返回 OK。 */
static uint8_t  s_prof_tail;            /* 0=未进入 1=尾段进行 2=尾段完成（twist 已全零） */
static uint8_t  s_prof_tail_enter;      /* 1 = 本拍参考已结束（尾段进入当拍：本拍命令
                                           必须在下发前先过合同，见 TailShape） */
static uint32_t s_prof_tail_t0;         /* 尾段起点（段内相对 tick） */
static float    s_prof_tail_T_s;        /* 尾段时长（秒；有界，推导见 Motion_ProfileTailBegin） */
static uint32_t s_prof_tail_n;          /* 尾段已整形拍数（证据行） */
static float    s_prof_tail_vx, s_prof_tail_vy, s_prof_tail_w;   /* 进入尾段时的 twist */
static float    s_prof_tail_rpm[4];     /* 进入尾段时四轮**量化后**命令（RPM 整数口径） */
static float    s_prof_tail_lmm[4];     /* 同上，轮端线速度 mm/s（同一帧的两种单位，不互相代签） */
static uint8_t  s_prof_dev_armed;       /* 跟随偏差门武装（实测进度 ≥ NP_MIN_MM，同 NP 量子） */
static float    s_prof_follow_ramp;     /* 跟随偏差的斜坡项 mm（规划时算一次，有源推导） */
static float    s_prof_ref_pos;         /* 本拍参考位置（|mm|）——只进偏差**预算**，不替代测量 */

/* ── 终端命令/变化率合同（逐分量、逐拍、双向）──
   三个分量统一折算到轮端等效 mm/s：eq = {|vx|, |vy|, (a+b)·|w|}
   （a+b = 215mm，与 chassis.c 逆解 ω 项系数一致，避免 rad/s 与 mm/s 混比）。
     H0 进入连续：首拍合同中心 = 上一拍已下发 twist，进入当拍不产生向上台阶。
     H1 方向锁定：沿中心符号（零时取请求方向）；请求跨零按“要零”收窄，不反向。
     H2 双向速率：每拍 |Δeq| <= α·dt，α = max(decel, start/T)，上下行受同一 α 约束。
     H3 可行区间与出口：模长受 [max(0, |v_prev|-α·dt), min(|v_prev|+α·dt, α·(T-t))] 约束，
        末拍 α·(T-t)->0 使三分量归零且 |Δ| <= α·dt。
     量化：四轮整数 RPM 命令每步 |Δ| <= α·dt + 1 量化格（<=4.142mm/s @ R=39.55）。
     H4 拒绝：T 越出 [150ms, 1500ms]、非有限或区间为空时在下发前故障停车（PF TAILLIM）；
        尾段内超合同幅度的反馈请求夹到区间上界并计入 cl=。
   尾段期间修正环仍在线；T 由进入当拍实际量级经 MotionStop_Duration 定出。 */
static float    s_prof_tail_rate;       /* α：双向速率上界（= max(配置 decel, amp/T)），
                                           单位 mm/s(轮端等效)/s —— 三分量都已折算到该口径 */
static float    s_prof_tail_vmin;       /* 进入尾段时|w|（mrad/s，仅诊断口径换算用） */
static float    s_prof_tail_amp[3];     /* 合同量级上界（轮端等效 mm/s，向上取整到量化格）：
                                           = max(账本进入量级, 进入当拍请求, 参考段峰值)
                                           —— 用于 α 推导与证据，**不是**包络起点（起点=H0） */
static float    s_prof_tail_pk[3];      /* 参考段各分量**已请求过**的等效轮端峰值（mm/s）
                                           ⇒ 尾段内的请求不会超过参考段已发出的量级 */
static float    s_prof_tail_v[3];       /* 上一拍合同后的分量模长与方向（**有符号**，
                                           轮端等效 mm/s）= 本拍区间 [lo,hi] 的中心（H2/H3） */
static uint8_t  s_prof_tail_latched;    /* 1 = 合同状态已锁定（首拍锁，见 TailLatch） */
static uint32_t s_prof_tail_clamped;    /* 尾段内被合同夹过的**拍数**（诊断：反馈被拒的幅度权限） */
static uint32_t s_prof_tail_steps;      /* 尾段整形调用次数（含收敛后停留拍） */
static uint32_t s_prof_tail_last_ms;    /* 上次整形的墙钟：同一拍的重复调用去重
                                            （进入当拍会调两次：build 前置整形 + 结束复核） */
static uint32_t s_prof_tail_prev_ms;    /* 上一控制拍的墙钟（PeakTrack 每拍推进）⇒
                                           进入拍的 dt = 与上一条已下发命令的真实间隔 */
static uint32_t s_prof_tail_tick_ms;    /* 本拍墙钟（PeakTrack 的时刻游标） */
static uint32_t s_prof_tail_rate_dt_ms; /* 上一次速率核算用的拍间隔（账本滞后一拍，见 TailShape） */
static int8_t   s_prof_tail_dir[3];     /* H1 锁定方向（±1）；账本量级不足一格时取本拍请求方向 */
static float    s_prof_tail_peak_rate;  /* 证据：实测最大轮端命令变化率（mm/s²，含量化步） */
static float    s_prof_tail_prev_lmm[4];/* 上一拍的账本四轮命令（测速率用） */
static const char *s_prof_tail_axis = "S";  /* 尾段所属原语的轴标签（诊断） */
/* TailBegin 求"三分量等效和"的私有临时缓冲（只读入参、只在这条控制任务里用） */
static float s_prof_tail_eq_tmp[3];

/* 三分量 ↔ 轮端等效 mm/s 的唯一换算（chassis.c 逆解里 ω 项的系数就是 a+b） */
#define MOTION_TAIL_ARM_MM  (CHASSIS_HALF_TRACK_MM + CHASSIS_HALF_WHEELBASE_MM)

static void Motion_ProfileTwistEq(const ChassisTwist_t *tw, float out[3])
{
  out[0] = fabsf(tw->vx);
  out[1] = fabsf(tw->vy);
  out[2] = MOTION_TAIL_ARM_MM * fabsf(tw->w);
}

/* 带符号的等效模长（方向保留，单位 mm/s eq）：w 分量乘 arm 后方向不变 */
static void Motion_ProfileTwistEqSigned(const ChassisTwist_t *tw, float out[3])
{
  out[0] = tw->vx;
  out[1] = tw->vy;
  out[2] = MOTION_TAIL_ARM_MM * tw->w;
}

/* ── 终端收尾与完成证据预算常数 ──
   尾段下限 150ms：约 3~5 个控制拍，保证连续收敛可分辨（非单拍切削）。
   尾段上限 1500ms：最坏 |w|=YAW_W_MAX(0.5 rad/s) 轮端约 107.5mm/s，
     MotionStop_Duration 约 0.59s，1.5s 留足余量，越界判故障。
   完成证据预算 = 1500ms（取上界，不是等满）：
     · 观察窗 200ms（CHASSIS_STILL_WINDOW_MS）
     · 两次四轮采集最坏 800ms（4 轮 × 100ms 读超时 × 2 次）
     · 分片轮询粒度 20ms
     合计最坏 1020ms，取 1500ms（1.47x 余量）；按门内累计真实开销核算，
     在窗满及评估拍读毕后分别判预算。 */
#define MOTION_PROFILE_TAIL_MIN_MS      150u
#define MOTION_PROFILE_TAIL_MAX_MS     1500u
#define MOTION_PROFILE_STILL_BUDGET_MS (CHASSIS_STILL_WINDOW_MS + 1300u)
/* 完成观察窗的门内自限：
   · 合格出口：真实墙钟 elapsed >= 窗长（从参考拍读毕起算）；
   · 失败界 2：真实开销预算用尽（从门入口起算，含参考与评估采集成本）；
   · 失败界 3：尝试次数上限 128（读钟冻结时的循环终止兜底）。
   尝试数不是时间证据，任一失败界用尽即 fail-closed 拒绝完成。 */
#define MOTION_PROFILE_STILL_POLL_MS          20u
#define MOTION_PROFILE_STILL_ATTEMPTS_MAX    128u
/* RPM→轮端线速度 mm/s（2πR/60，R=CHASSIS_WHEEL_RADIUS_MM ⇒ ≈4.1417@39.55，
   与离线单位工具 mm_per_rpm 同一换算；X42 Emm 的 vel 字段单位就是 RPM）。 */
#define MOTION_PROFILE_MM_PER_RPM \
    (2.0f * 3.14159265f * CHASSIS_WHEEL_RADIUS_MM / 60.0f)
/* 可行投影的数值容差（仅覆盖 float 累加舍入误差，不放松物理判据）：
   EPS = 1e-4 mm/s，REL = 1e-5，避免数学边界解因浮点舍入被误拒为 H4 故障。 */
#define MOTION_TAIL_FEAS_EPS  1.0e-4f   /* mm/s：三段 |·| 求和的最坏舍入量级 */
#define MOTION_TAIL_FEAS_REL  1.0e-5f   /* 相对项：α·τ 乘积链的误差 */

/* 时间门常数：
   · DT_MAX = 250ms：覆盖健康最坏单拍约 165ms（1.5x），单拍慢读不钳位、真跳拍才钳位；
     钳位使参考变慢（保守方向，不追赶）。
   · TIMEJUMP = 1000ms：单拍超 1s 视为任务阻塞/时钟跳变，拒绝且不追赶。
   · LAG_MAX = 500ms（2*DT_MAX）：允许计划比参考最多滞后 0.5s，超限判失败。 */
#define MOTION_PROFILE_DT_MAX_MS    250u
#define MOTION_PROFILE_TIMEJUMP_MS 1000u
#define MOTION_PROFILE_LAG_MAX_MS   500u

/* 候选模式反向量子：复用直行反向截停的 NP_MIN_MM（10mm），统一覆盖三条平移轴。 */
#define MOTION_PROFILE_REVERSE_MM   NP_MIN_MM

/* 起步地板：候选参考从 v=0 起步，X42 零速段存在约 144ms 死区；
   直行候选在加速相（参考钟 <= time_s[3]）且参考速度低于 50mm/s 时将下发命令抬至地板，
   参考位置、预算与到程判据保持不变；横向/斜行仍从 0 起步。 */
#define MOTION_PROFILE_START_FLOOR_MM_S 50.0f

enum {
  MOTION_PROFILE_NONE = 0,     /* 本拍无故障 */
  MOTION_PROFILE_JUMP,         /* 时间跳变（单拍超限或钟倒退） */
  MOTION_PROFILE_LAG,          /* 累计调度滞后超限 */
  MOTION_PROFILE_SAMPLE,       /* 采样失败（计划无效/时刻非法）——防御性 */
};

void Motion_ProfileCandidateInit(MotionProfileCandidate_t *cfg)
{
  if (cfg == NULL) { return; }
  *cfg = (MotionProfileCandidate_t){0};   /* 零初始化复合字面量：不为此引入 string.h */
}

uint8_t Motion_SetProfileCandidate(const MotionProfileCandidate_t *cfg)
{
  if (cfg == NULL || cfg->enabled > 1u) { return 0u; }
  if (cfg->enabled == 1u) {
    const MotionProfileLimits_t *l = &cfg->limits;
    if (!isfinite(l->cruise_mm_s)      || l->cruise_mm_s      <= 0.0f ||
        !isfinite(l->accel_mm_s2)      || l->accel_mm_s2      <= 0.0f ||
        !isfinite(l->decel_mm_s2)      || l->decel_mm_s2      <= 0.0f ||
        !isfinite(l->accel_jerk_mm_s3) || l->accel_jerk_mm_s3 <= 0.0f ||
        !isfinite(l->decel_jerk_mm_s3) || l->decel_jerk_mm_s3 <= 0.0f ||
        !isfinite(cfg->arrival_tol_mm) || cfg->arrival_tol_mm <= 0.0f ||
        cfg->arrival_tol_mm > MOTION_PROFILE_TOL_MAX_MM) {
      return 0u;   /* 整体拒收：不部分应用（宁可不启用，也不带着半个配置跑） */
    }
  }
  s_prof_cand = *cfg;
  /* 三条短行（行长闸门按类型上限估宽：单行 ≤95B ⇒ 拆开，不加大 DBG_LINE_MAX） */
  Dbg_Printf("PF cand en=%u tol=%d\r\n",
             (unsigned)s_prof_cand.enabled, (int)s_prof_cand.arrival_tol_mm);
  Dbg_Printf("PF lim As=%d Js=%d\r\n",
             (int)s_prof_cand.limits.accel_mm_s2, (int)s_prof_cand.limits.accel_jerk_mm_s3);
  Dbg_Printf("PF lim Ab=%d Jb=%d\r\n",
             (int)s_prof_cand.limits.decel_mm_s2, (int)s_prof_cand.limits.decel_jerk_mm_s3);
  return 1u;
}

uint8_t Motion_GetProfileCandidate(MotionProfileCandidate_t *out)
{
  if (out == NULL) { return 0u; }
  *out = s_prof_cand;
  return 1u;
}

uint8_t Motion_ProfileLastSegActive(void) { return s_prof_active; }

/* 段首规划（三条平移原语共用）返回码：OFF = 未启用；ON = 就绪；
   REJECT = 计划被拒，调用方在首次运动前返回 MOTION_PARAM。
   入参为沿程目标距离、段请求速度与诊断标签，不区分轴向。 */
#define MOTION_PROFILE_SEG_OFF     0u
#define MOTION_PROFILE_SEG_ON      1u
#define MOTION_PROFILE_SEG_REJECT  2u

/* 跟随偏差的斜坡项：
   来源 = ZDT X42 手册 acc 档公式“每 (256-acc)*50us 增减 1RPM”（acc=0 无斜坡）。
   A_x42[mm/s^2] = 1/((256-acc)*50us) * MOTION_PROFILE_MM_PER_RPM。
   当 A_x42 < A_sw（软件参考 accel 上限）时，位置跟随差闭式上界 =
   (v^2/2) * (1/A_x42 - 1/A_sw)。本项仅建模驱动器内部斜坡，不含地面滑移。 */
static float Motion_ProfileRampLag(float peak_mm_s)
{
  const uint8_t acc_ramp = Chassis_GetAccelRamp();
  if (acc_ramp == 0u || !(peak_mm_s > 0.0f)) { return 0.0f; }
  const float steps_per_s = 1.0f / ((float)(256u - acc_ramp) * 50.0e-6f);
  const float a_x42 = steps_per_s * MOTION_PROFILE_MM_PER_RPM;
  const float a_sw = s_prof_cand.limits.accel_mm_s2;
  if (!(a_x42 > 0.0f) || !(a_sw > 0.0f) || a_x42 >= a_sw) { return 0.0f; }
  return 0.5f * peak_mm_s * peak_mm_s * (1.0f / a_x42 - 1.0f / a_sw);
}

/* 段首规划（三条平移原语共用）：
   计划时长不得超 (STRAIGHT_TIMEOUT_MS - 2*LAG_MAX - 1s - 尾段上限 - 完成证据预算)；
   段总时限 = 计划时长 + 2*LAG_MAX + 1s + 尾段上限 + 完成证据预算，并封顶于
   STRAIGHT_TIMEOUT_MS，保证故障总时限有界且不挤占尾段与停稳窗。 */
static uint8_t Motion_ProfilePlanSegment(const char *tag, float goal, float cruise_mm_s)
{
  s_prof_active = 0u;
  s_prof_axis_tag = tag;
  /* 本段终端与进度门状态清零（防止上段中止残留） */
  s_prof_tail = 0u;
  s_prof_tail_enter = 0u;
  s_prof_tail_latched = 0u;
  s_prof_tail_n = 0u;
  s_prof_tail_T_s = 0.0f;
  s_prof_dev_armed = 0u;
  s_prof_follow_ramp = 0.0f;
  s_prof_ref_pos = 0.0f;
  /* 尾段合同状态清零，进入尾段时重新定 */
  s_prof_tail_rate = 0.0f;
  s_prof_tail_steps = 0u;
  s_prof_tail_clamped = 0u;
  s_prof_tail_latched = 0u;
  s_prof_tail_enter = 0u;
  s_prof_tail_peak_rate = 0.0f;
  s_prof_tail_amp[0] = s_prof_tail_amp[1] = s_prof_tail_amp[2] = 0.0f;
  s_prof_tail_pk[0] = s_prof_tail_pk[1] = s_prof_tail_pk[2] = 0.0f;
  s_prof_tail_v[0] = s_prof_tail_v[1] = s_prof_tail_v[2] = 0.0f;
  s_prof_tail_last_ms = 0u;
  s_prof_tail_prev_ms = 0u;
  s_prof_tail_tick_ms = 0u;        /* 时刻游标按**段内相对时间**复位：跨段残留会让
                                      进入拍的 dt 变成负数（t0 每段重新起算） */
  s_prof_tail_rate_dt_ms = 0u;
  s_prof_tail_vx = s_prof_tail_vy = s_prof_tail_w = 0.0f;
  s_prof_tail_vmin = 0.0f;
  s_prof_tail_lmm[0] = s_prof_tail_lmm[1] = 0.0f;
  s_prof_tail_lmm[2] = s_prof_tail_lmm[3] = 0.0f;
  s_prof_tail_prev_lmm[0] = s_prof_tail_prev_lmm[1] = 0.0f;
  s_prof_tail_prev_lmm[2] = s_prof_tail_prev_lmm[3] = 0.0f;
  if (s_prof_cand.enabled == 0u || goal <= 0.0f) { return MOTION_PROFILE_SEG_OFF; }

  MotionProfileLimits_t lim = s_prof_cand.limits;
  lim.cruise_mm_s = cruise_mm_s;   /* 巡航取自**段请求速度**（段表所有权不动） */
  const float budget_s = ((float)STRAIGHT_TIMEOUT_MS
                          - 2.0f * (float)MOTION_PROFILE_LAG_MAX_MS - 1000.0f
                          - (float)MOTION_PROFILE_TAIL_MAX_MS
                          - (float)MOTION_PROFILE_STILL_BUDGET_MS) / 1000.0f;
  const MotionProfilePlanStatus_t st = MotionProfile_Plan(goal, &lim, budget_s, &s_prof);
  if (st != MOTION_PROFILE_PLAN_OK) {
    Dbg_Printf("PF planfail c=%d\r\n", (int)st);
    return MOTION_PROFILE_SEG_REJECT;
  }
  uint32_t tmo = (uint32_t)(s_prof.duration_s * 1000.0f)
                 + 2u * MOTION_PROFILE_LAG_MAX_MS + 1000u
                 + MOTION_PROFILE_TAIL_MAX_MS + MOTION_PROFILE_STILL_BUDGET_MS;
  if (tmo > STRAIGHT_TIMEOUT_MS) { tmo = STRAIGHT_TIMEOUT_MS; }
  s_prof_timeout_ms = tmo;
  s_prof_ref_ms = 0u;
  s_prof_last_ms = 0u;
  s_prof_follow_ramp = Motion_ProfileRampLag(s_prof.peak_mm_s);   /* 见函数注（有源） */
  MotionProfile_TraceReset();
  s_prof_active = 1u;
  /* 计划与模式契约短行（供日志判读本段走七段轨迹且 kc/sj 惰性） */
  Dbg_Printf("PF plan %s pk=%d T=%u\r\n", tag, (int)s_prof.peak_mm_s,
             (unsigned)(s_prof.duration_s * 1000.0f));
  Dbg_Printf("PF mode kc=0 sj=0\r\n");
  return MOTION_PROFILE_SEG_ON;
}

/* 每拍参考采样 + 时间门。返回值 = 带符号参考速度；fault_out 非 0 时调用方走故障路径
   （此时返回值不可用）。钳位只让参考**变慢**，从不追赶：漏掉的拍不补。 */
static float Motion_ProfileStep(uint32_t wall_ms, uint8_t *fault_out)
{
  MotionProfileSample_t sp;
  *fault_out = MOTION_PROFILE_NONE;
  const int32_t dt_raw = (int32_t)(wall_ms - s_prof_last_ms);
  uint8_t flags = 0u;
  uint32_t dt = 0u;
  if (dt_raw < 0 || (uint32_t)dt_raw > MOTION_PROFILE_TIMEJUMP_MS) {
    *fault_out = MOTION_PROFILE_JUMP;   /* 钟倒退或单拍跳变：拒绝，不追赶 */
  } else {
    dt = (uint32_t)dt_raw;
    if (dt > MOTION_PROFILE_DT_MAX_MS) { dt = MOTION_PROFILE_DT_MAX_MS; flags |= MOTION_PROFILE_TRACE_FLAG_CLAMP; }
  }
  s_prof_last_ms = wall_ms;
  s_prof_ref_ms += dt;
  if (*fault_out == MOTION_PROFILE_NONE &&
      (uint32_t)(wall_ms - s_prof_ref_ms) > MOTION_PROFILE_LAG_MAX_MS) {
    *fault_out = MOTION_PROFILE_LAG;
  }
  if (MotionProfile_Sample(&s_prof, (float)s_prof_ref_ms * 0.001f, &sp) == 0u) {
    if (*fault_out == MOTION_PROFILE_NONE) { *fault_out = MOTION_PROFILE_SAMPLE; }
    return 0.0f;
  }
  s_prof_ref_pos = sp.position_mm;   /* 只进跟随偏差预算，不替代测量 */
  /* 相位号（1..7；参考结束后记 7）：用于事后核对七个相位是否按序走完。 */
  {
    const float now_s = (float)s_prof_ref_ms * 0.001f;
    uint8_t ph = 7u;
    if (sp.reference_done == 0u) {
      for (uint8_t i = 0u; i < 7u; i++) {
        if (now_s < s_prof.time_s[i + 1u]) { ph = (uint8_t)(i + 1u); break; }
      }
    }
    if (sp.reference_done != 0u) { flags |= MOTION_PROFILE_TRACE_FLAG_DONE; }
    MotionProfile_TracePush(wall_ms, s_prof_ref_ms, sp.velocity_mm_s, ph, flags);
  }
  return sp.velocity_mm_s;
}

/* 参考是否已结束（计划有效时才可能为真） */
static uint8_t Motion_ProfileDone(void)
{
  return (s_prof.valid != 0u &&
          (float)s_prof_ref_ms * 0.001f >= s_prof.duration_s) ? 1u : 0u;
}

/* 时间/到程故障的公共出口：打印 + 故障停车 + 轮统计行，返回 MOTION_TIMEOUT 用的
   前序状态。共 4 处调用（三条原语的跳变/滞后 + 到程），集中一份口径。 */
static void Motion_ProfileFailDiag(const char *tag)
{
  (void)Motion_HaltChassis();
  if (s_move_defer_io == 0u) { (void)MotorBus_WaitIdle(); osDelay(300); }
  print_rd_stats();
  Dbg_Printf("PF fail %s\r\n", tag);
}

/* 到程门（候选模式）：参考结束 != OK，实测进度必须落在 goal ± tol 内。
   返回 1 = 通过；0 = 未通过（已发故障停车与诊断）。 */
static uint8_t Motion_ProfileArrivalOk(float prog_end, float goal)
{
  const float tol = s_prof_cand.arrival_tol_mm;
  if (prog_end < goal - tol) {
    Dbg_Printf("PF UNDER p=%d g=%d tol=%d\r\n", (int)prog_end, (int)goal, (int)tol);
    (void)Motion_HaltChassis();
    if (s_move_defer_io == 0u) { (void)MotorBus_WaitIdle(); }
    return 0u;
  }
  if (prog_end > goal + tol) {
    Dbg_Printf("PF OVER p=%d g=%d tol=%d\r\n", (int)prog_end, (int)goal, (int)tol);
    (void)Motion_HaltChassis();
    if (s_move_defer_io == 0u) { (void)MotorBus_WaitIdle(); }
    return 0u;
  }
  return 1u;
}

/* ── 沿程进度裁决（三条平移原语共用）──
   返回 0 = 通过；1 = 已按故障路径处置（打印 + 停车 + 轮统计，调用方返回 MOTION_TIMEOUT）。
   - 超界：本拍实测进度 > goal + arrival_tol 时立即停，不等参考结束。
   - 跟随偏差（欠跟随方向）：参考位置 - 实测进度 > 预算时立即停。
     预算 = arrival_tol + 斜坡项（Motion_ProfileRampLag）
          + 量化漂移项（0.5RPM 轮端速度 * 参考已用时长）
          + 进展量子（NP_MIN_MM）。
     参考位置只进预算、不替代测量；越界即失败，不做追赶运动。
     超前方向归超界门，本门只判落后；武装条件为实测进度 >= NP_MIN_MM。
   全部比较走否定式，NaN/Inf 落拒绝。 */
static uint8_t Motion_ProfileProgressCheck(float prog_mm, float goal_mm, uint32_t t_ms)
{
  const float tol = s_prof_cand.arrival_tol_mm;
  if (prog_mm > goal_mm + tol) {
    Dbg_Printf("PF OVER p=%d g=%d\r\n", (int)prog_mm, (int)goal_mm);
    Motion_ProfileFailDiag("over");
    return 1u;
  }
  if (s_prof_dev_armed == 0u) {
    if (prog_mm >= NP_MIN_MM) { s_prof_dev_armed = 1u; }
    return 0u;
  }
  const float allow = tol + s_prof_follow_ramp + MOTION_PROFILE_REVERSE_MM +
                      (0.5f * MOTION_PROFILE_MM_PER_RPM) * (float)s_prof_ref_ms * 0.001f;
  const float dev = prog_mm - s_prof_ref_pos;
  /* 只判**欠跟随**（dev 为负 = 实测落后参考）：否定式比较 ⇒ NaN 落拒绝。
     超前方向归超界门（goal+tol），见函数头"分工"注。 */
  if (!(dev >= -allow)) {
    Dbg_Printf("PF FOLLOW d=%d a=%d t=%u\r\n", (int)dev, (int)allow, (unsigned)t_ms);
    Motion_ProfileFailDiag("follow");
    return 1u;
  }
  return 0u;
}

/* ── 终端收尾（三条平移原语共用）：尾段时长 T 推导 ──
   入参 req 为本拍整形前实际请求（NULL 表示不参与）；返回 0 表示越界/非法（H4 故障）。
   时长来源 = 已下发四轮量化命令与本拍请求折算的轮端速度上界，经候选制动上限
   (decel/jerk) 套 MotionStop_Duration 定出。
   本函数只管时间预算 T；合同中心/方向见 TailLatch，逐拍速率 α 见 TailShape。
   尾段结束仍走 FE98 停车事务，不走 sj 柔停路径。 */
static uint8_t Motion_ProfileTailBegin(const char *tag, uint32_t t_ms,
                                       const ChassisTwist_t *req)
{
  float lin[4];
  float bound = 0.0f;
  Chassis_GetLastWheelLin(lin);
  for (uint8_t i = 0u; i < 4u; i++) {
    const float a = fabsf(lin[i]);
    if (a > bound) { bound = a; }
    s_prof_tail_lmm[i] = lin[i];
    s_prof_tail_rpm[i] = lin[i] / MOTION_PROFILE_MM_PER_RPM;
    s_prof_tail_prev_lmm[i] = lin[i];
  }
  s_prof_tail_vx = s_motion_twist.vx;
  s_prof_tail_vy = s_motion_twist.vy;
  s_prof_tail_w  = s_motion_twist.w;
  s_prof_tail_vmin  = fabsf(s_motion_twist.w) * 1000.0f;
  s_prof_tail_n  = 0u;
  s_prof_tail_steps = 0u;
  s_prof_tail_clamped = 0u;
  s_prof_tail_peak_rate = 0.0f;
  s_prof_tail_latched = 0u;   /* ⚠ 合同状态在**进入当拍**由 Latch 取新鲜值 */
  s_prof_tail_axis = (tag != NULL) ? tag : "S";
  /* 时长来源 = max(轮端账本上界, 上一拍已下发 twist 三分量和, 本拍请求三分量和)，
     均按 (a+b)·ω 折算成轮端等效 mm/s。纳入本拍请求可覆盖进入当拍的大修正，
     超出 1500ms 上限一律按 H4 拒绝。 */
  {
    float body = 0.0f, req_body = 0.0f;
    Motion_ProfileTwistEq(&s_motion_twist, s_prof_tail_eq_tmp);
    body = s_prof_tail_eq_tmp[0] + s_prof_tail_eq_tmp[1] + s_prof_tail_eq_tmp[2];
    if (req != NULL) {
      Motion_ProfileTwistEq(req, s_prof_tail_eq_tmp);
      req_body = s_prof_tail_eq_tmp[0] + s_prof_tail_eq_tmp[1] + s_prof_tail_eq_tmp[2];
    }
    if (req_body > body) { body = req_body; }
    if (body > bound) { bound = body; }
  }
  float tail_s = MotionStop_Duration(bound, s_prof_cand.limits.decel_mm_s2,
                                     s_prof_cand.limits.decel_jerk_mm_s3);
  if (!isfinite(tail_s) || tail_s < 0.0f) { return 0u; }
  const float min_s = (float)MOTION_PROFILE_TAIL_MIN_MS * 0.001f;
  const float max_s = (float)MOTION_PROFILE_TAIL_MAX_MS * 0.001f;
  if (bound > 0.0f && tail_s < min_s) { tail_s = min_s; }   /* 下限：不是单拍切削 */
  if (tail_s > max_s) { return 0u; }                        /* 上限：越界即故障 */
  s_prof_tail_T_s = tail_s;
  s_prof_tail_t0 = t_ms;
  s_prof_tail = 1u;
  return 1u;
}

/* 参考段命令峰值跟踪 + 控制拍时刻推进（每拍在 twist 组装后、下发前调用一次）。
   · 峰值单位 = **轮端等效 mm/s**（与合同同口径）⇒ 尾段内"反馈要得更多"只抬高
     amp/α 的记账，不抬高本拍命令（上行权限仍由 H2 的 α·dt 逐拍给出）。
   · 时刻推进必须**每拍**做（进入拍也要用它求 dt）：进入拍的 dt = 与上一条**已下发**
     命令的真实间隔 ⇒ H0 的"不产生向上台阶"才有可核算的时间基准；若进入拍取 dt=0，
     允许区间塌成一条线，合同会被解释成"先冻结一拍"。 */
static void Motion_ProfileTailPeakTrack(const ChassisTwist_t *tw, uint32_t t_ms)
{
  if (t_ms != s_prof_tail_tick_ms) {
    s_prof_tail_prev_ms = s_prof_tail_tick_ms;
    s_prof_tail_tick_ms = t_ms;
  }
  if (s_prof_tail != 0u) { return; }        /* 尾段内不再抬高峰值 */
  float eq[3];
  Motion_ProfileTwistEq(tw, eq);
  for (uint8_t k = 0u; k < 3u; k++) {
    if (eq[k] > s_prof_tail_pk[k]) { s_prof_tail_pk[k] = eq[k]; }
  }
}

/* 尾段进入当拍的合同状态锁定（raw = 本拍整形前 twist）；全部折算到轮端等效 mm/s。
   返回 0 = 输入非有限（H4）。
   - 中心 v_prev[3] = 上一拍已下发 twist（s_motion_twist），保证 H0 进入连续，
     避免用四轮账本反解引入额外取整噪声；
   - 方向 dir[3] = 中心自身符号（仅中心恰为 0 时取请求方向），独立存方向数组避免
     -0.0f 符号误判；
   - amp[3] = max(中心量级, 本拍请求, 参考段峰值) 向上贴量化格，作尾段绝对天花板；
   - α = max(配置 decel, start/T)，作为上下行统一的速率上界。
   比较均采用否定式，NaN/Inf 落拒绝。 */
static uint8_t Motion_ProfileTailLatch(const ChassisTwist_t *raw)
{
  Chassis_GetLastWheelLin(s_prof_tail_prev_lmm);   /* 变化率见证基线 = 已下发命令 */
  float cen_eq[3], raw_eq[3];
  Motion_ProfileTwistEqSigned(&s_motion_twist, cen_eq);   /* 上一拍命令（中心） */
  Motion_ProfileTwistEqSigned(raw, raw_eq);               /* 本拍请求（带符号） */
  const float q = MOTION_PROFILE_MM_PER_RPM;
  float start_max = 0.0f;
  for (uint8_t k = 0u; k < 3u; k++) {
    if (!isfinite(cen_eq[k]) || !isfinite(raw_eq[k]) || !isfinite(s_prof_tail_pk[k])) {
      return 0u;                             /* H4：数据链坏了不是"当 0 处理"的理由 */
    }
    const float start = fabsf(cen_eq[k]);
    float a = (start > fabsf(raw_eq[k])) ? start : fabsf(raw_eq[k]);
    if (s_prof_tail_pk[k] > a) { a = s_prof_tail_pk[k]; }
    const float aq = ((float)(uint32_t)(a / q + 0.5f)) * q;   /* 向上贴到量化格 */
    s_prof_tail_amp[k] = (aq < a) ? (aq + q) : aq;
    /* 方向 = 中心自己的符号（中心恰为 0 才看请求）；v 直接取带符号中心 ⇒ H0 连续，
       绝不因为"量级小于一格"就把中心取反（那是 2·|中心| 的单轮台阶）。 */
    const float dir_src = (cen_eq[k] != 0.0f) ? cen_eq[k] : raw_eq[k];
    s_prof_tail_dir[k] = (int8_t)((dir_src >= 0.0f) ? 1 : -1);
    s_prof_tail_v[k] = cen_eq[k];
    if (start > start_max) { start_max = start; }
  }
  const float rate_need = (s_prof_tail_T_s > 0.0f) ? (start_max / s_prof_tail_T_s) : 0.0f;
  const float decel = s_prof_cand.limits.decel_mm_s2;
  const float alpha = (rate_need > decel) ? rate_need : decel;
  if (!(alpha > 0.0f) || !isfinite(alpha)) { return 0u; }
  s_prof_tail_rate = alpha;
  s_prof_tail_latched = 1u;
  return 1u;
}

/* 尾段整形（在 twist 组装后、下发前调用）：
   返回 0 = 不在尾段；1 = 本拍命令已落在合同区间内；2 = H4 拒绝（已打印 PF TAILLIM
   并故障停车，调用方直接返回 MOTION_TIMEOUT，不发未过合同的原始命令）。
   逐分量允许区间（轮端等效 mm/s，方向由 H1 锁定）：
     lo = max(0, |v_prev| - α·dt)
     hi = min(|v_prev| + α·dt, α·(T - t), amp)
   请求跨零按“要零”收窄（不反向）；非有限输入走否定式落拒绝。
   尾段期间修正环仍在线，超出区间的幅度被夹持并计入 cl=。 */
static uint8_t Motion_ProfileTailShape(ChassisTwist_t *tw, uint32_t t_ms)
{
  if (tw == NULL) { return 0u; }
  if (s_prof_tail == 2u) { return 1u; }              /* 已到 H3 出口：形状已在当拍应用 */
  if (s_prof_tail_last_ms == t_ms) { return 1u; }    /* 同一拍的重复调用：形状已应用 */
  if (s_prof_tail == 0u) {
    if (s_prof_tail_enter == 0u) { return 0u; }      /* 未进入尾段（尚在参考段或未启用） */
    if (Motion_ProfileTailBegin(s_prof_axis_tag, t_ms, tw) == 0u) {
      Dbg_Printf("PF TAILLIM\r\n");                  /* H4：在下发之前判决 */
      Motion_ProfileFailDiag("tail");
      return 2u;
    }
    if (Motion_ProfileTailLatch(tw) == 0u) {
      Dbg_Printf("PF TAILLIM\r\n");                  /* H4：进入量级非有限 */
      Motion_ProfileFailDiag("taillock");
      return 2u;
    }
  }
  s_prof_tail_last_ms = t_ms;
  const int32_t el_raw = (int32_t)(t_ms - s_prof_tail_t0);
  const int32_t dt_raw = (int32_t)(t_ms - s_prof_tail_prev_ms);
  /* 时间不可信（tick 倒退或同刻重入）时保持上一条合同值下发（Δ=0 满足 H0/H2），
     避免原样发出未过合同的 raw twist。 */
  if (el_raw < 0 || dt_raw <= 0) {
    tw->vx = s_prof_tail_v[0];
    tw->vy = s_prof_tail_v[1];
    tw->w  = s_prof_tail_v[2] / MOTION_TAIL_ARM_MM;
    return 1u;
  }
  const float dt_s = (float)dt_raw * 0.001f;   /* dt_raw > 0 已由上面的保持分支保证 */
  const float elapsed_s = (float)el_raw * 0.001f;
  const float alpha = s_prof_tail_rate;
  float out_eq[3];
  if (elapsed_s >= s_prof_tail_T_s) {
    out_eq[0] = out_eq[1] = out_eq[2] = 0.0f;
    for (uint8_t k = 0u; k < 3u; k++) { s_prof_tail_v[k] = 0.0f; }
    s_prof_tail = 2u;   /* 本拍发出的就是"最后一条命令"（精确零），TerminalStep 据此 break */
  } else {
    /* 单一可行投影：逐步裁剪（先步预算再期限帽）会互相破坏约束，改为沿线段
       p(s) = v_prev + s·(tgt - v_prev) 在 s∈[0,1] 上二分求最大可行 s，同时满足：
       逐分量 |p_k| <= amp_k、符号不跨零、Σ|p| <= cap、Σ|p - v_prev| <= step。
       各约束均为凸集，线段交集为区间，二分可求边界解；若 s=0 已不可行（cap 小于
       上一拍模长）则走下方有界退化分支并仍经同四条约束核验。 */
    const float step = alpha * dt_s;
    const float cap = alpha * (s_prof_tail_T_s - elapsed_s);
    /* 先验合同量本身（在做任何除法之前）：NaN/Inf ⇒ H4 拒绝，不进入整形 */
    if (!isfinite(step) || !isfinite(cap) || !(cap >= 0.0f)) {
      Dbg_Printf("PF TAILLIM\r\n");                      /* H4：合同量坏了/已过期限 */
      Motion_ProfileFailDiag("tailband");
      return 2u;
    }
    float tgt[3];
    float req_eq[3];
    uint8_t bound_hit = 0u;   /* 诊断：本拍是否贴到某条约束 */
    Motion_ProfileTwistEqSigned(tw, req_eq);
    /* 本拍硬界 lim[k] = min(锁定幅值, 期限帽 cap)：
       同时约束瞬态幅值与剩余时间可达性，确保可行集恒含原点；仅当期限帽小于
       上一拍模长时需要下方有界退化分支。 */
    float lim[3];
    for (uint8_t k = 0u; k < 3u; k++) {
      const float locked = (float)s_prof_tail_dir[k];
      const uint8_t same_dir = ((req_eq[k] >= 0.0f) == (locked >= 0.0f)) ? 1u : 0u;
      float m = same_dir ? fabsf(req_eq[k]) : 0.0f;      /* 跨零请求 ⇒ 当"要零"处理 */
      const float a_lim = (s_prof_tail_amp[k] < cap) ? s_prof_tail_amp[k] : cap;
      lim[k] = a_lim;
      if (m > a_lim) { m = a_lim; }
      tgt[k] = locked * m;
    }
    /* 单趟：在 p(s) = v_prev + s·(tgt − v_prev) 上取**最大可行** s。
       四条约束（逐分量 ±amp、不跨零、Σ|p| ≤ cap、Σ|p − v_prev| ≤ step）都是凸集，
       交集凸 ⇒ 线段上的可行集是一个区间 ⇒ 二分端点即可得边界点（24 次足够）。 */
    float s_hi = 1.0f;
    {   /* 目标点先核验：不可行则把区间收进 [0,1)（s=0 可行性另判） */
      float sum_p = 0.0f, sum_d = 0.0f;
      uint8_t ok = 1u;
      for (uint8_t k = 0u; k < 3u; k++) {
        if (!isfinite(tgt[k]) || fabsf(tgt[k]) > lim[k] + 1e-3f ||
            tgt[k] * (float)s_prof_tail_dir[k] < 0.0f) { ok = 0u; }
        sum_p += fabsf(tgt[k]);
        sum_d += fabsf(tgt[k] - s_prof_tail_v[k]);
      }
      if (ok != 0u && sum_p <= cap && sum_d <= step) { s_hi = 1.0f; }
      else {
        float lo = 0.0f, hi = 1.0f;
        for (uint8_t it = 0u; it < 24u; it++) {
          const float mid = 0.5f * (lo + hi);
          float sp = 0.0f, sd = 0.0f;
          uint8_t mok = 1u;
          for (uint8_t k = 0u; k < 3u; k++) {
            const float p = s_prof_tail_v[k] + mid * (tgt[k] - s_prof_tail_v[k]);
            if (!isfinite(p) || fabsf(p) > lim[k] + 1e-3f ||
                p * (float)s_prof_tail_dir[k] < 0.0f) { mok = 0u; break; }
            sp += fabsf(p);
            sd += fabsf(p - s_prof_tail_v[k]);
          }
          if (mok != 0u && sp <= cap && sd <= step) { lo = mid; } else { hi = mid; }
        }
        s_hi = lo;
      }
    }
    /* 候选 = p(s_hi)；再做一次**同判据**的数值夹持（安全网，不是第二次投影）：
       s=0 已不可行（期限帽 < 上一拍模长）时按比例收 + 步预算夹，属**有界退化**。 */
    float cand[3];
    for (uint8_t k = 0u; k < 3u; k++) {
      cand[k] = s_prof_tail_v[k] + s_hi * (tgt[k] - s_prof_tail_v[k]);
    }
    {
      float sum_p = 0.0f, sum_d = 0.0f;
      for (uint8_t k = 0u; k < 3u; k++) { sum_p += fabsf(cand[k]); }
      if (sum_p > cap) {                 /* 只在 s=0 不可行时触发：按比例收 */
        const float g = (sum_p > 0.0f) ? (cap / sum_p) : 0.0f;
        for (uint8_t k = 0u; k < 3u; k++) { cand[k] *= g; }
      }
      /* 步预算夹无条件执行（幂等：二分解已在预算内时无副作用），
         确保有界退化分支同样满足步预算约束。 */
      for (uint8_t k = 0u; k < 3u; k++) {
        sum_d += fabsf(cand[k] - s_prof_tail_v[k]);
      }
      if (sum_d > step) {
        const float f = step / sum_d;
        for (uint8_t k = 0u; k < 3u; k++) {
          cand[k] = s_prof_tail_v[k] + f * (cand[k] - s_prof_tail_v[k]);
        }
      }
      /* 末检：四条**同时**成立；不成立 ⇒ H4 拒绝（绝不静默下发越界命令） */
      sum_p = 0.0f; sum_d = 0.0f;
      for (uint8_t k = 0u; k < 3u; k++) {
        if (!isfinite(cand[k]) || fabsf(cand[k]) > lim[k] + MOTION_TAIL_FEAS_EPS ||
            cand[k] * (float)s_prof_tail_dir[k] < 0.0f) {
          Dbg_Printf("PF TAILLIM\r\n");
          Motion_ProfileFailDiag("tailproj");
          return 2u;
        }
        sum_p += fabsf(cand[k]);
        sum_d += fabsf(cand[k] - s_prof_tail_v[k]);
      }
      /* 边界判断带显式浮点容差（三段求和舍入误差 <1e-3 mm/s），
         避免数学上的边界最优解因舍入误差被误拒。 */
      if (!(sum_p <= cap * (1.0f + MOTION_TAIL_FEAS_REL) + MOTION_TAIL_FEAS_EPS) ||
          !(sum_d <= step * (1.0f + MOTION_TAIL_FEAS_REL) + MOTION_TAIL_FEAS_EPS)) {
        Dbg_Printf("PF TPC cp=%d cap=%d sd=%d st=%d\r\n", (int)(sum_p * 1000.0f),
                   (int)(cap * 1000.0f), (int)(sum_d * 1000.0f), (int)(step * 1000.0f));
        Dbg_Printf("PF TAILLIM\r\n");
        Motion_ProfileFailDiag("tailproj");
        return 2u;
      }
    }
    {   /* 诊断：是否真的贴到了某条约束（"有界/削顶"比"自由跟随"更常见） */
      float sum_p = 0.0f, sum_d = 0.0f;
      for (uint8_t k = 0u; k < 3u; k++) {
        sum_p += fabsf(cand[k]);
        sum_d += fabsf(cand[k] - s_prof_tail_v[k]);
        if (fabsf(cand[k]) >= lim[k] - 1e-3f) { bound_hit = 1u; }
      }
      if (sum_p >= cap - 1e-3f || sum_d >= step - 1e-3f) { bound_hit = 1u; }
    }
    for (uint8_t k = 0u; k < 3u; k++) { s_prof_tail_v[k] = cand[k]; }
    if (bound_hit != 0u) { s_prof_tail_clamped++; }
    out_eq[0] = s_prof_tail_v[0];
    out_eq[1] = s_prof_tail_v[1];
    out_eq[2] = s_prof_tail_v[2];
  }
  /* 折算回各分量原生单位（w 除以 arm ⇒ 与 chassis.c 逆解的 ω 项系数互逆） */
  tw->vx = out_eq[0];
  tw->vy = out_eq[1];
  tw->w  = out_eq[2] / MOTION_TAIL_ARM_MM;
  /* 证据：实测轮端已下发命令的变化率（账本口径，含量化步）。
     本调用时刻账本为上一拍刚下发的帧，因此 Δ 对应上一次调用的 dt（rate_dt_ms）。 */
  {
    float cur[4];
    Chassis_GetLastWheelLin(cur);
    if (s_prof_tail_rate_dt_ms > 0u) {
      const float win_s = (float)s_prof_tail_rate_dt_ms * 0.001f;
      for (uint8_t i = 0u; i < 4u; i++) {
        const float rate = fabsf(cur[i] - s_prof_tail_prev_lmm[i]) / win_s;
        if (rate > s_prof_tail_peak_rate) { s_prof_tail_peak_rate = rate; }
      }
    }
    for (uint8_t i = 0u; i < 4u; i++) { s_prof_tail_prev_lmm[i] = cur[i]; }
    s_prof_tail_rate_dt_ms = (uint32_t)dt_raw;
  }
  if (s_prof_tail != 0u) {
    s_prof_tail_steps++;
    s_prof_tail_n++;
    /* 尾段进入的可观测诊断标记 */
    if (s_prof_tail_n == 1u) { Dbg_Printf("PFSTART\r\n"); }
  }
  return 1u;
}

/* 参考是否已结束（参考钟达到计划时长）；在 twist 组装前求值，
   使参考末拍即按尾段合同整形，避免先发一拍原始反馈尖峰。 */
static uint8_t Motion_ProfileRefDoneNow(void)
{
  return Motion_ProfileDone();
}

/* 参考结束后的每拍完成裁决（进入与整形在 TailShape 下发前完成）：
   返回 0=继续循环；1=尾段完成（调用方 break）；2=合同不可行（已故障停车）。
   TailShape 在 elapsed >= T 当拍将 twist 置零并置 s_prof_tail=2，本函数据此 break。
   若走到此处 s_prof_tail 仍为 0，说明漏了进入拍，按 H4 fail-closed 故障停车。 */
static uint8_t Motion_ProfileTerminalStep(const char *tag, uint32_t t_ms)
{
  (void)tag; (void)t_ms;
  if (s_prof_tail == 0u) {
    Dbg_Printf("PF TAILLIM\r\n");
    Motion_ProfileFailDiag("tailenter");
    return 2u;
  }
  return (s_prof_tail == 2u) ? 1u : 0u;
}

/* 尾段结束标志置位入口：仅由 TerminalStep 在 H3 出口当拍调用。
   TailShape 负责整形与尾段状态，完成裁决归 TerminalStep。 */
static void Motion_ProfileTailFinish(void)
{
  if (s_prof_tail == 1u) { s_prof_tail = 2u; }
  s_prof_tail_enter = 0u;   /* 进入当拍标志用掉即清（下段由 PlanSegment 复位） */
}

/* 诊断用：窗内最大轮端位移打成 0.01mm 整数（非有限/超量程封顶，不把 NaN/Inf
   塞进整数转换——那不是“读数正常”，是数据链坏了，调用方另有 STALE 判据）。 */
static unsigned Motion_ProfileStillPrint(float worst_mm)
{
  if (!(worst_mm >= 0.0f)) { return 0u; }
  if (worst_mm > 999.0f) { return 99999u; }
  return (unsigned)(worst_mm * 100.0f);
}
