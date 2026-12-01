/**
 * @file motion_geom.h
 * @brief 动作原语的纯几何/限幅助手（无 HAL、无 RTOS、无副作用）
 *
 * 为什么单独成文件：Motion_Arc 的三条不变量（半径守恒、判停过零、参数合法性）与
 * Motion_Straight 的横向修正限幅必须能在主机侧被单元测试钉住 —— 实机一次跑只能看到
 * 混合结果，无法归因。motion.c 依赖 HAL/FreeRTOS 不可主机编译，故把纯逻辑抽到这里，
 * 固件与 test/test_motion_geom.c 共用同一份定义（避免"测试测的是副本"）。
 *
 * 口径与单位（全工程基准，见 chassis.h）：
 *   角度 deg、+ 逆时针；角速度 rad/s、+ 逆时针；距离/速度 mm 与 mm/s，+x = 车头方向。
 * 全部函数可在任意上下文调用（纯计算，无阻塞、无共享状态、不用 math.h）。
 */
#ifndef APP_MOTION_GEOM_H
#define APP_MOTION_GEOM_H

#include <stdint.h>

/* 弧线转角合法性（deg）：
   下限 0.5° —— 更小的转角应写成 0（空操作）而不是弧线；
   上限 120° —— 180° 不允许走弧线：目标角 ref0±180 正好落在 Wrap180 残差的
   ±180 卷绕点上，必须走 SEG_TURN 原地转。 */
#define ARC_DELTA_MIN_DEG   0.5f
#define ARC_DELTA_MAX_DEG   120.0f

/* 横向修正限幅：|vy| <= min(0.5·|vx|, 100mm/s)，防止大偏差产生饱和横移输出。 */
#define LAT_VY_ABS_MAX      100.0f
#define LAT_VY_VX_RATIO     0.5f

/* 角度卷绕到 [-180, 180] */
static inline float MotionGeom_Wrap180(float a)
{
  while (a > 180.0f)  { a -= 360.0f; }
  while (a < -180.0f) { a += 360.0f; }
  return a;
}

/* 弧线转角参数合法性：1=可用，0=非法（调用方返回 MOTION_PARAM，Mission 中止整条路径） */
static inline uint8_t MotionGeom_ArcParamOk(float delta_deg, float radius_mm)
{
  float ad = (delta_deg < 0.0f) ? -delta_deg : delta_deg;
  if (ad < ARC_DELTA_MIN_DEG) { return 0u; }
  if (ad > ARC_DELTA_MAX_DEG) { return 0u; }
  if (radius_mm <= 0.0f)      { return 0u; }
  return 1u;
}

/* 弧线角速度环：w = kp·剩余角，先夹到 ±w_limit，再用 ±w_min 抬底防末段爬行。
   与 Motion_Turn 同款律，差别只在 w_limit 由 ρ 与切速共同决定。返回带符号 w。 */
static inline float MotionGeom_ArcOmega(float err_deg, float kp, float w_limit, float w_min)
{
  float w = kp * err_deg;
  if (w >  w_limit) { w =  w_limit; }
  if (w < -w_limit) { w = -w_limit; }
  if (w > 0.0f && w <  w_min)        { w =  w_min; }   /* 抬底保号：过零后给反向量 */
  else if (w < 0.0f && w > -w_min)   { w = -w_min; }
  return w;
}

/* 半径守恒：前向速度由**实际下发的角速度**反算 vx = |w|·ρ（恒 >= 0，弧线不倒车）。
   这是本原语的关键不变量 —— 若 vx、w 各自独立限幅，P 环末段减速时车仍以满 vx 前冲，
   弧线会退化成直线切出车道。 */
static inline float MotionGeom_ArcVx(float w_cmd, float radius_mm)
{
  float aw = (w_cmd < 0.0f) ? -w_cmd : w_cmd;
  return aw * radius_mm;
}

/* 半径一致性还原：ρ_actual = 里程计弧长 / |Δψ_rad|。
   |Δψ| < 1e-6 返回 0（除零守卫；调用方把 0 视为"尚不可判"而不进告警分支）。 */
static inline float MotionGeom_ArcRho(float arc_len_mm, float dyaw_rad)
{
  float ad = (dyaw_rad < 0.0f) ? -dyaw_rad : dyaw_rad;
  float al = (arc_len_mm < 0.0f) ? -arc_len_mm : arc_len_mm;
  if (ad < 1e-6f) { return 0.0f; }
  return al / ad;
}

/* 判停（原地转）：残差幅值进入容差即到位。
   不得改用 dir·err <= 0（残差过零）：当 delta - h0 折绕后变号时（如 180° 掉头、
   或前序航向使残差落在另一侧），过零判据在首拍即成立导致未动作直接退出。
   wrap 残差天然给出最短路径，控制器据此决定转向。 */
static inline uint8_t MotionGeom_TurnDone(float err_deg, float lead_deg)
{
  return (err_deg <= lead_deg && err_deg >= -lead_deg) ? 1u : 0u;
}

/* 判停（弧线）：语义同 MotionGeom_TurnDone —— 残差幅值进入容差即到位。 */
static inline uint8_t MotionGeom_ArcDone(float dir, float err_deg, float tol_deg)
{
  (void)dir;
  return (err_deg <= tol_deg && err_deg >= -tol_deg) ? 1u : 0u;
}

/* 直行横向位置环输出（含限幅）：vy = -kp·lat，再夹到 ±min(0.5·|vx|, 100)。
   kp=0 时恒返回 0（关闭横向纠偏）。 */
static inline float MotionGeom_LatVy(float lat_mm, float lat_kp, float vx_mm_s)
{
  float vy  = -lat_kp * lat_mm;
  float avx = (vx_mm_s < 0.0f) ? -vx_mm_s : vx_mm_s;
  float cap = LAT_VY_VX_RATIO * avx;
  if (cap > LAT_VY_ABS_MAX) { cap = LAT_VY_ABS_MAX; }
  if (vy >  cap) { vy =  cap; }
  if (vy < -cap) { vy = -cap; }
  return vy;
}

/* 无 math.h 三角函数（速度分解与 cross-track 共用，纯内联、主机可测）。
   必须归约：7 阶泰勒在 ±90° 内误差 <2e-4，超出 ±90° 后误差急剧增大。
   归约步骤：Wrap180 -> [-180, 180]，再折到 [-90, 90]（sin(θ)=sin(180-θ)=sin(-180-θ)）。
   本函数定义在所有调用者（含 CrossTrackStep）之前，共用同一全域归约实现。 */
static inline float MotionGeom_SinDeg(float deg)
{
  deg = MotionGeom_Wrap180(deg);
  if (deg > 90.0f)       { deg = 180.0f - deg; }
  else if (deg < -90.0f) { deg = -180.0f - deg; }
  const float r  = deg * (3.14159265f / 180.0f);
  const float r2 = r * r;
  return r * (1.0f - r2 * (1.0f/6.0f) * (1.0f - r2 * (1.0f/20.0f) * (1.0f - r2 * (1.0f/42.0f))));
}

/* cos(θ) = sin(90° − θ)（归约已在 SinDeg 内） */
static inline float MotionGeom_CosDeg(float deg)
{
  return MotionGeom_SinDeg(90.0f - deg);
}

/* 段内场坐标系 cross-track 积分一步：
   直行段存在偏航角 δ 而轮子纯前滚时，车体系横速 ly 不可见，但场坐标横向位移
   ds·sin(δ) 在真实累积；本函数将该位移重建为可测/可闭环量。
   yaw_err_deg = Wrap180(yaw - 走廊基准)；ds_mm 带符号（前进为正）。
   sin 走 MotionGeom_SinDeg（全域归约，|δ|<=30° 误差 <1e-6），纯函数无状态。 */
static inline float MotionGeom_CrossTrackStep(float ct_mm, float yaw_err_deg, float ds_mm)
{
  return ct_mm + ds_mm * MotionGeom_SinDeg(yaw_err_deg);
}

/* ===== 斜行（SEG_MOVE / Motion_Move）===== */

/* 无 math.h 平方根（纯内联、主机可测）。
   先把 x 归一到 [0.25, 4)，初值 1 做 6 次牛顿迭代（相对误差 <1e-6），再按 2^k 还原。
   输入域：方向向量模长平方与前向距离，非负；x <= 0 返回 0。
   非有限值守卫：两个归一化 while 对 +inf 或 x=0 会进入无界循环，因此两条守卫
   缺一不可且顺序固定：!(x > 0.0f) 一次挡掉 x <= 0 与 NaN；x >= 1e30f 挡掉 +inf
   与超大量级。返回 0 为安全方向（调用方见 len <= 0 拒绝执行该段）。 */
static inline float MotionGeom_Sqrt(float x)
{
  if (!(x > 0.0f))    { return 0.0f; }   /* x ≤ 0 / NaN（NaN 的任何比较都是假） */
  if (x >= 1.0e30f)   { return 0.0f; }   /* +inf 与超大量级：归一化 while 会无界 */
  int scale = 0;
  while (x >= 4.0f)   { x *= 0.25f; scale++; }
  while (x < 0.25f)   { x *= 4.0f;  scale--; }
  float r = 1.0f;
  for (int i = 0; i < 6; i++) { r = 0.5f * (r + x / r); }
  while (scale > 0) { r *= 2.0f;  scale--; }
  while (scale < 0) { r *= 0.5f;  scale++; }
  return r;
}

/* 斜行沿程进度：把 (d, lat) 两个里程计读数投影到指令方向 (fwd, lat_cmd) 上。
   ⇒ prog = (d·fwd + lat·lat_cmd) / |(fwd, lat_cmd)|。
   判停/减速区都用它（L = 指令长度时 prog→L 即到位）；纯直行（lat_cmd=0）退化为 d；
   纯横移（fwd=0）退化为 lat。⚠ d 与 lat 的读数可信性由命令形态感知判据保证
   （odom_geom_trust_mask_cmd，斜行时四轮全保留——它是本函数可用的前提）。 */
static inline float MotionGeom_MoveProgress(float fwd_mm, float lat_mm, float d_mm, float lat_now)
{
  const float len2 = fwd_mm * fwd_mm + lat_mm * lat_mm;
  const float len  = MotionGeom_Sqrt(len2);
  if (len <= 0.0f) { return 0.0f; }
  return (d_mm * fwd_mm + lat_now * lat_mm) / len;
}

/* 斜行指令长度 |(fwd, lat)|（mm）：判停阈值 L − coast 与 STOP 行打印用。 */
static inline float MotionGeom_MoveLen(float fwd_mm, float lat_mm)
{
  return MotionGeom_Sqrt(fwd_mm * fwd_mm + lat_mm * lat_mm);
}

/* ===== 直行旋转段的物理进展校验（SEG_MTURN / Motion_MoveTurn）===== */

/* 判"欠交付"的两条门槛：
   MTURN 的 prog 是指令积分（抗轮子空转多计），对"车根本没走"不可见，需要结合
   里程计投影校验物理进展。
   · ARM 门槛：X42 速度斜坡期间指令积分必然跑在实际位移前面（匀加速下 ratio <= 0.5），
     过一半行程（0.5 * stop_at）才开始判，避开起步斜坡误判。
   · MIN_DELIVERY = 0.25：粗故障门槛（只抓根本没走或走反了），不是滑移标定值。 */
#define MTURN_SLIP_ARM_RATIO     0.5f   /* prog ≥ 本比例 × stop_at 才开始判（避开起步斜坡） */
#define MTURN_SLIP_MIN_DELIVERY  0.25f  /* 里程投影 < 本比例 × 指令积分 ⇒ 判欠交付故障 */
#define MTURN_SLIP_ARM_MIN_MM    40.0f  /* stop_at 低于此值的短段不武装（斜坡占比过大，判不准） */

/* 返回 1 = 判"物理进展不足"（调用方停车 + MOTION_TIMEOUT，Mission 中止整条路径）。
   prog_cmd_mm：指令积分进度（恒 ≥0）；prog_odom_mm：沿指令方向的**里程计**投影
   （倒退段已按 dir 归一，故也恒 ≥0 口径）；stop_at_mm：本段判停阈值。纯函数。 */
static inline uint8_t MotionGeom_MturnSlipFault(float prog_cmd_mm, float prog_odom_mm,
                                                float stop_at_mm)
{
  if (stop_at_mm < MTURN_SLIP_ARM_MIN_MM)                     { return 0u; }
  if (prog_cmd_mm < MTURN_SLIP_ARM_RATIO * stop_at_mm)        { return 0u; }
  if (prog_cmd_mm <= 0.0f)                                    { return 0u; }
  return (prog_odom_mm < MTURN_SLIP_MIN_DELIVERY * prog_cmd_mm) ? 1u : 0u;
}

/* ===== 无进展探针（Straight / Move / MoveTurn 共用）===== */

/* 与 MotionGeom_MturnSlipFault 互补：本探针监控里程增量本身，车只要还在动就
   复位计时，一旦 2 秒内未走满 10mm 即判卡死，与段长、速度、被挡位置无关。
   门槛推导：段内最慢 = 减速区末 0.2×250 = 50mm/s，2s 合法位移 100mm，
   取 10mm 为进展门槛（10x 余量）；2s 超时远小于比赛 15s 判负线。
   武装条件 = 累计里程 >= 10mm（避开起步速度斜坡）。
   计时基要求：now_ms 必须与 last_ms 同源（同 BSP_Time_GetMs 或同 ElapsedMs），
   避免混算回绕。
   双相起步宽限：武装前以滚动锚点判净进展——prog 相对锚点净增 >= NP_START_PROGRESS_MM
   （2mm，约编码器单 count 0.0038mm 的 500 倍）即把锚点与宽限截止一并前移；
   截止（NP_START_GRACE_MS=1500ms）到期仍无足够净进展则判起步卡滞（trip_kind=1）。
   起步签名入口合同：sj > 0 且 j·T^3/6 < Q（即 sj < 6Q/T^3 ≈ 3.56 mm/s^3）的配置
   在宽限内凑不出量子，由 motion.c 在运动前以 MOTION_PARAM 拒绝；sj=0 地板起步
   不受此界。武装后判段中卡滞（trip_kind=2）。 */
#define NP_MIN_MM           10.0f   /* 里程增量 ≥ 此值视为"有进展"，复位计时 */
#define NP_TIMEOUT_MS       2000u   /* 超过此时长无 10mm 增量 ⇒ 判卡死（段中） */
#define NP_START_GRACE_MS   1500u   /* 起步宽限窗：锚点前移后重新计时 */
#define NP_START_PROGRESS_MM 2.0f   /* 起步续期量子：窗内净进展 ≥ 此值 = 真实运动 */

typedef struct {
    float    last_mm;       /* 上次"有进展"时的里程读数 */
    uint32_t last_ms;       /* 上次"有进展"的时刻（与 now_ms 同源） */
    uint8_t  armed;         /* 累计里程 ≥ NP_MIN_MM 后才开始计时（避开起步斜坡） */
    uint8_t  trip_kind;     /* 最近一次返回 1 的类别：1=起步宽限超时 2=段中卡滞（诊断打印用） */
    uint32_t start_ms;      /* 起步宽限截止基（与 now_ms 同源；锚点前移时刷新） */
    float    start_ref_mm;  /* 起步续期锚点：上次续期时的 prog */
} MotionGeom_Np_t;

static inline void MotionGeom_NpInit(MotionGeom_Np_t *w)
{
    if (w == (MotionGeom_Np_t *)0) { return; }
    w->last_mm      = 0.0f;
    w->last_ms      = 0u;
    w->armed        = 0u;
    w->trip_kind    = 0u;
    w->start_ms     = 0u;
    w->start_ref_mm = 0.0f;
}

/* 每控制周期调一次。prog_now_mm = 本原语的**里程计**进度（不是指令积分！）；
   now_ms = 当前时刻（与 last_ms 同源）。返回 1 = 判卡死（调用方停车 + MOTION_TIMEOUT），
   类别在 w->trip_kind（1=起步宽限超时 / 2=段中卡滞），调用方分别打印。 */
static inline uint8_t MotionGeom_NpStep(MotionGeom_Np_t *w, float prog_now_mm, uint32_t now_ms)
{
    if (w == (MotionGeom_Np_t *)0) { return 0u; }
    w->trip_kind = 0u;
    if (w->armed == 0u) {
        if (prog_now_mm >= NP_MIN_MM) {
            w->armed   = 1u;
            w->last_mm = prog_now_mm;
            w->last_ms = now_ms;
            return 0u;
        }
        /* 起步续期：窗内净进展 >= 量子，锚点与截止一并前移；
           prog 是累计值，抖动/重读清不了已记账的净量；d==0 永不续期，1500ms 报出。 */
        if (prog_now_mm - w->start_ref_mm >= NP_START_PROGRESS_MM) {
            w->start_ref_mm = prog_now_mm;
            w->start_ms     = now_ms;
            return 0u;
        }
        if ((uint32_t)(now_ms - w->start_ms) > NP_START_GRACE_MS) {
            w->trip_kind = 1u;
            return 1u;
        }
        return 0u;
    }
    if ((prog_now_mm - w->last_mm) >= NP_MIN_MM) {
        w->last_mm = prog_now_mm;
        w->last_ms = now_ms;
        return 0u;
    }
    if ((now_ms - w->last_ms) > NP_TIMEOUT_MS) {
        w->trip_kind = 2u;
        return 1u;
    }
    return 0u;
}


/* ── 梯形速度规划 ──
   v = min(cruise, sqrt(2·accel·traveled), max(sqrt(2·accel·remaining), v_min_out))
   · 起步 sqrt(2as) = 物理匀加速上限
   · 减速侧 v_min_out 保底 = DECEL_V_MIN_RATIO·cruise，与 kc 滑行补偿衔接
   · 短段自动退化为三角形（两头都到不了 cruise）
   · accel <= 0 => 恒速（关掉整形）
   纯函数，主机可测。 */
static inline float MotionGeom_TrapSpeed(float traveled, float remaining,
                                         float cruise, float accel, float v_min_out)
{
    if ((accel <= 0.0f) || (cruise <= 0.0f)) { return cruise; }
    if (traveled  < 0.0f) { traveled  = 0.0f; }
    if (remaining < 0.0f) { remaining = 0.0f; }
    float v = cruise;
    const float v_in = MotionGeom_Sqrt(2.0f * accel * traveled);
    if (v_in < v) { v = v_in; }
    float v_out = MotionGeom_Sqrt(2.0f * accel * remaining);
    if (v_out < v_min_out) { v_out = v_min_out; }
    if (v_out < v) { v = v_out; }
    return v;
}

/* ── 梯形起步下限（线通道；与角通道 MotionGeom_TurnRampInputDeg 同构）──
   保持 TrapSpeed 纯 sqrt(2as) 契约不变，在调用点为 traveled 施加输入地板：
   段首 Motion_Prepare（内含 Odom_Reset）后首拍 traveled 为 0，若直接送入
   TrapSpeed 会输出 0，导致与同步启动帧形成"起步->零速"指令往返。
   地板高度 s0 = v_min_out^2 / (2·accel)，使首拍 v_in = sqrt(2·accel·s0)
   恰好等于 v_min_out（与角通道 θ0 = w_min^2/(2α) 同解）。
   accel <= 0 或 v_min_out <= 0 或非有限输入时原样返回（安全交给下游守卫）。
   纯函数无状态，主机可测。 */
static inline float MotionGeom_StartRampInputMm(float traveled_mm, float v_min_out,
                                                float accel)
{
  if (!(accel > 0.0f) || !(v_min_out > 0.0f)) { return traveled_mm; }
  if (!(traveled_mm > -1.0e30f && traveled_mm < 1.0e30f)) { return traveled_mm; }
  const float s0 = (v_min_out * v_min_out) / (2.0f * accel);
  return (traveled_mm > s0) ? traveled_mm : s0;
}

/* ── 角域梯形速度规划 ──
   对纯 P 转弯首拍满舵阶跃做梯形整形：
   w = min(w_max, sqrt(2α·θ_done), max(sqrt(2α·θ_left), w_min))，
   θ 按度输入，内部换弧度，返回 rad/s 幅值（方向由调用点按 sign(err) 乘回）。
   α <= 0 时关整形，退回纯 P 行为；w_min 传 TURN_MIN_RATIO·w_max 保住近目标下限。
   纯函数，主机可测。 */
#define MOTIONGEOM_OMEGA_DEG2RAD 0.01745329f   /* π/180（与 motion.c 的 MOTION_DEG2RAD 同值） */

static inline float MotionGeom_TrapOmega(float turned_deg, float remaining_deg,
                                         float w_max, float alpha_rad_s2, float w_min)
{
    return MotionGeom_TrapSpeed(turned_deg * MOTIONGEOM_OMEGA_DEG2RAD,
                                remaining_deg * MOTIONGEOM_OMEGA_DEG2RAD,
                                w_max, alpha_rad_s2, w_min);
}

/* ===== 角域整形生效时的堵转武装参照 ===== */

#define MOTIONGEOM_OMEGA_RAD2DEG  57.29578f   /* 1/0.01745329（与上行 DEG2RAD 互逆） */

/* 堵转武装门槛：
   · TURN_STALL_LAG_DEG = 10°：允许的调度滞后角，保证整形期间堵转检测及时武装；
   · TURN_STALL_ARM_MIN_REMAIN = 10°：段末 TrapOmega 以 w_min 爬行时调度角超前
     实际角，剩余角小于此值不再武装，避免收尾误报堵转。 */
#define TURN_STALL_LAG_DEG        10.0f
#define TURN_STALL_ARM_MIN_REMAIN 10.0f

/* 梯形调度在 t 时刻"应已转过"的角度（度域，与 turned 同口径）。
   爬升段 θ = 1/2·α·t^2；t_ramp = w_max/α 之后 θ = w_max·t - 1/2·w_max^2/α。
   α <= 0 或 w_max <= 0 返回 0（无调度参照，调用方回退到 |w_cmd| >= 0.9·w_max）。 */
static inline float MotionGeom_TurnSchedDeg(uint32_t elapsed_ms, float w_max, float alpha_rad_s2)
{
    if ((alpha_rad_s2 <= 0.0f) || (w_max <= 0.0f)) { return 0.0f; }
    const float t = (float)elapsed_ms / 1000.0f;
    const float rad = (t <= w_max / alpha_rad_s2)
                    ? (0.5f * alpha_rad_s2 * t * t)
                    : (w_max * t - 0.5f * w_max * w_max / alpha_rad_s2);
    return rad * MOTIONGEOM_OMEGA_RAD2DEG;
}

/* 返回 1 = 本拍允许把"航向不动"计入堵转次数。turned/sched 恒取幅值口径
   （调用方已按 sign 归一），remaining = 剩余角幅值。纯函数。 */
static inline uint8_t MotionGeom_TurnStallArmed(float turned_deg, float sched_deg,
                                                float remaining_deg)
{
    if (remaining_deg < TURN_STALL_ARM_MIN_REMAIN) { return 0u; }
    return (sched_deg - turned_deg >= TURN_STALL_LAG_DEG) ? 1u : 0u;
}

/* ── 已转角的"去预扣"口径 ──
   调用点 err 的目标角里已预扣停机滞后 lead（s_turn_lead）：
     |err| = |delta| - lead - φ  （φ = 车头真实已转角）
   若按 |delta| - |err| 算进度会多出常数偏移 lead，导致起步速度卡在低值。
   因此真实已转角必须按 |delta| - lead - |err| 计算并钳到 >= 0（lead=0 时退化）。 */
static inline float MotionGeom_TurnProgressDeg(float abs_delta_deg, float lead_deg,
                                               float abs_remaining_deg)
{
    const float span = (abs_delta_deg > lead_deg) ? (abs_delta_deg - lead_deg) : 0.0f;
    return (span > abs_remaining_deg) ? (span - abs_remaining_deg) : 0.0f;
}

/* ── 梯形起步下限：把"首拍指令 = 0"抬成"首拍指令 = w_min" ──
   若进度为 0 直接送入 sqrt(2α·0) = 0，航向稳定时车轮无指令会造成自锁。
   下限取 θ0 = w_min^2/(2α)（换算到角度域），使首拍指令恰好等于 w_min，
   既消除起步满速阶跃，又不引入额外常数；α <= 0 时原样返回。 */
static inline float MotionGeom_TurnRampInputDeg(float turned_true_deg, float w_min,
                                                float alpha_rad_s2)
{
    if ((alpha_rad_s2 <= 0.0f) || (w_min <= 0.0f)) { return turned_true_deg; }
    const float floor_deg = (w_min * w_min) / (2.0f * alpha_rad_s2) * MOTIONGEOM_OMEGA_RAD2DEG;
    return (turned_true_deg > floor_deg) ? turned_true_deg : floor_deg;
}

/* ===== IMU 航向跳变守卫（帧龄守卫见 hwt101.c）===== */

/* 相邻两拍航向"物理上可能"判据：|Wrap180(now - prev)| <= jump_deg => 1 = 正常。
   防止 IMU 重启或受扰产生跳变时走廊环/转弯环满舵追假航向。
   必须走 Wrap180：跨 ±180° 卷绕点时直差约 360° 实际为小角度转动。
   NaN 判故障：!(d <= jump_deg) 对 NaN 恒真。
   jump_deg 量级由调用方指定（见 motion.c MOTION_YAW_JUMP_DEG）。 */
static inline uint8_t MotionGeom_YawStepOk(float prev_yaw_deg, float now_yaw_deg,
                                           float jump_deg)
{
    const float d = MotionGeom_Wrap180(now_yaw_deg - prev_yaw_deg);
    return (d <= jump_deg && d >= -jump_deg) ? 1u : 0u;
}

/* ===== jerk（加加速度）限制单步规划器（标量 S 曲线）=====

   在速度整形之上限制加速度变化率，得到梯形加速度（S 曲线）；本函数为状态机式
   单步规划，由调用方保存 (v, a) 状态逐拍推进。

   算法步骤：
     - 释放预测：先算按当前加速度继续、靠 jerk 退回零期间的速度漂移
       predicted = v + a·|a|/(2j)，避免目标降低时旧加速度推过头。
     - 期望加速度：sign(error)·min(sqrt(j·|error|), max_accel)（时间最优
       S 曲线解析形式，sqrt 走 MotionGeom_Sqrt）。
     - 加速度限步：本拍加速度向期望值移动，步长 <= max_jerk·dt。
     - 速度积分：梯形积分 v += (a_old + a_new)/2·dt。
     - 末段吸附：误差与加速度都进入单拍内即归位，防数值极限环。
   契约：
     · max_accel <= 0 或 max_jerk <= 0：关整形，立即贴合目标、加速度清零。
     · target 非有限（NaN/±inf/超 1e30）或 dt 非有限/<=0：冻结状态原样返回。
     · 带满加速度换目标时，释放段过冲解析上界为 a^2/(2j)。 */
typedef struct {
    float v;   /* 已整形的速度（与 target 同单位：mm/s 或 rad/s 均可，函数不关心量纲） */
    float a;   /* 当前加速度（单位 = 速度单位/秒） */
} MotionGeom_Jerk_t;

static inline void MotionGeom_JerkInit(MotionGeom_Jerk_t *s, float v0)
{
    if (s == (MotionGeom_Jerk_t *)0) { return; }
    s->v = v0;
    s->a = 0.0f;
}

/* 推进一个控制周期，返回本拍整形后的速度。s 为空指针时原样返回 target 由调用方兜底
   —— 但本工程调用点全部传静态状态，空指针分支只为纯函数可测性兜底。 */
static inline float MotionGeom_JerkStep(MotionGeom_Jerk_t *s, float target_v,
                                        float dt_s, float max_accel, float max_jerk)
{
    if (s == (MotionGeom_Jerk_t *)0) { return target_v; }
    if (!(target_v > -1.0e30f && target_v < 1.0e30f)) { return s->v; }  /* NaN/±inf ⇒ 冻结 */
    if (!(dt_s > 0.0f) || (dt_s >= 1.0e30f)) { return s->v; }           /* NaN/≤0/±inf ⇒ 冻结 */
    if ((max_accel <= 0.0f) || (max_jerk <= 0.0f)) {                    /* 关整形 ⇒ 立即贴合 */
        s->v = target_v;
        s->a = 0.0f;
        return target_v;
    }

    /* 释放预测：a 以 jerk 退到 0 期间速度继续变化 a^2/(2j)（方向与 a 同向），
       预测对象是速度 v：predicted = v + a·|a|/(2j)。 */
    const float a_old = s->a;   /* 本拍起点加速度：释放预测与梯形积分都要用（必须先存） */
    float predicted = s->v + a_old * ((a_old < 0.0f) ? -a_old : a_old) / (2.0f * max_jerk);
    float error = target_v - predicted;
    /* 时间最优期望加速度（幅值 sqrt(j·|err|)，截到 max_accel） */
    const float a_err = (error < 0.0f) ? -error : error;
    float desired = MotionGeom_Sqrt(max_jerk * a_err);
    if (desired > max_accel) { desired = max_accel; }
    if (error < 0.0f) { desired = -desired; }
    /* jerk 限步：|Δa| <= j·dt（NaN desired 已被 Sqrt 守卫挡成有限） */
    const float max_delta = max_jerk * dt_s;
    const float da = desired - a_old;
    if (da >  max_delta)      { s->a = a_old + max_delta; }
    else if (da < -max_delta) { s->a = a_old - max_delta; }
    else                      { s->a = desired; }
    /* 梯形积分：速度增量 = 新旧加速度均值 × dt */
    s->v += 0.5f * (a_old + s->a) * dt_s;

    /* 末段吸附：误差与加速度都已在一个拍内时归位，
       防止 sqrt 形期望加速度在极小误差处产生数值极限环 */
    {
        const float v_err = target_v - s->v;
        const float a_abs = (s->a < 0.0f) ? -s->a : s->a;
        if (v_err <= max_jerk * dt_s * dt_s * 0.10f &&
            v_err >= -max_jerk * dt_s * dt_s * 0.10f &&
            a_abs <= max_jerk * dt_s * 0.51f) {
            s->v = target_v;
            s->a = 0.0f;
        }
    }
    return s->v;
}

#endif /* APP_MOTION_GEOM_H */
