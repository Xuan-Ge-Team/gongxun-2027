/**
 * @file motion.h
 * @brief 阻塞式动作原语：直行 / 横移 / 原地转（Mission 状态机的执行层）
 *
 * 走廊锁设计：航向零位仅序列首次设定，直行/横移锁定出发时的绝对航向（指令角累计），
 * 转弯误差在下段直行开头自动纠正，不逐段累积成横向位置漂移。
 * 全部函数必须在任务上下文调用（内部 osDelay 阻塞），不可用于中断。
 */
#ifndef MOTION_H
#define MOTION_H

#include <stdint.h>
#include <stdbool.h>
#include "motion_profile.h"   /* 七段平移参考上限/结构（纯几何头，无固件依赖） */
#include "motorbus.h"        /* BootPrep 停车结果类型（HAL-free 纯枚举头） */

typedef enum
{
  MOTION_OK = 0,       /* 动作正常完成；不是地面绝对位置/机构停稳证明 */
  MOTION_TIMEOUT,      /* 超时/故障/中止：已尝试停车，失败另有 STOPFAIL 诊断 */
  MOTION_PARAM,        /* 入参非法（如 vel<=0），未执行任何动作 */
} MotionStatus_t;

/* Follow 事务约束：SiRuntime BIND 登记 Claim，每次非零底盘交付前核
 * owner/key/CLAIMED，停车走 Motion_FollowStop，owner 拍服务 Tick，
 * 工厂读回只读本事务。 */
typedef struct { uint64_t controller_epoch; uint32_t work_epoch, work_id, follow_generation; } MotionFollowKey_t;
typedef struct { MotionFollowKey_t key; uint32_t baseline_generation, deadline_ms; } MotionFollowClaim_t;
typedef enum { MOTION_FOLLOW_NONE=0, MOTION_FOLLOW_CLAIMED, MOTION_FOLLOW_STOP_TX,
  MOTION_FOLLOW_STOP_STILL, MOTION_FOLLOW_STOPPED } MotionFollowPhase_t;
typedef enum { MOTION_FOLLOW_E_NONE=0, MOTION_FOLLOW_E_ARGUMENT, MOTION_FOLLOW_E_IDENTITY,
  MOTION_FOLLOW_E_BUSY, MOTION_FOLLOW_E_TX, MOTION_FOLLOW_E_EVIDENCE,
  MOTION_FOLLOW_E_TIMEOUT, MOTION_FOLLOW_E_EPOCH } MotionFollowError_t;
typedef struct {
  MotionFollowClaim_t claim;
  uint32_t stop_command_id, stop_generation, stop_deadline_ms;
  MotionFollowPhase_t phase;
  MotionFollowError_t first_error;
  bool owner_held, stop_pending, tx_complete, physical_stopped;
} MotionFollowSnapshot_t;
bool Motion_FollowClaim(const MotionFollowClaim_t *request);
bool Motion_FollowStop(const MotionFollowKey_t *key, uint32_t stop_command_id, uint32_t deadline_ms);
void Motion_FollowTick(uint32_t now_ms);
bool Motion_FollowGetSnapshot(MotionFollowSnapshot_t *out);
bool Motion_FollowRelease(const MotionFollowKey_t *key);

/* 本机视觉连续平移：与 Follow 共用唯一 owner / 停车核，不建立远端 work 身份。
 * Begin 只在真实 BootPrep/上一动作已完成后受理；不暗中归零。SetVelocity 只更新
 * 邮箱，valid_until_ms 是视觉原帧截止（过期输出零速）；平移时沿原走廊参考锁
 * 航向，零速不单独旋转。同一 X42 owner 每拍 Tick，
 * 每拍最多一批原有 Chassis/Odom 有界 I/O，非硬实时。停止后仍须 Tick 到停稳再
 * Release；业务失败必须读取 first_error，不能被迟到停稳抹去。
 * delivered_* 是量化后轮命令逆解，不是实测速度；used_* 是绝对命令路径预算，
 * 四轮分时发送期间按各发送前缀的轴投影计上界，不能用于签地面位移。 */
typedef struct {
  MotionFollowSnapshot_t follow;
  bool ready;
  float delivered_fwd_mm_s, delivered_lat_mm_s;
  uint32_t delivered_ms;
  float fwd_used_mm, lat_used_mm;
} MotionLocalFollowSnapshot_t;
bool Motion_LocalFollowBegin(uint32_t deadline_ms);
bool Motion_LocalFollowSetVelocity(float fwd_mm_s, float lat_mm_s, uint32_t valid_until_ms);
void Motion_LocalFollowStop(bool failed);
void Motion_LocalFollowTick(uint32_t now_ms);
bool Motion_LocalFollowGetSnapshot(MotionLocalFollowSnapshot_t *out);
bool Motion_LocalFollowRelease(void);

/* NAV 整条连续轨迹：场系平移与车身朝向独立，单事务跨越全部中间节点。
 * yaw 用度、角速度用 rad/s、平移用 mm/s；pose_epoch 固定本次世界锚。
 * Begin 的 world_yaw_deg 与当次 MCU IMU 对齐，只保存坐标偏移，不归零。
 * 引用有效期沿真实位姿/任务账；过期、换锚或异常输入进入原停车核。
 * 正常 Stop 先按现有 A/J 减到零，再取真实停稳；失败 Stop 立即撤销交付。
 * speed_cap 是参考目标上限；下调时原速度/加速度继续成形，不能当作瞬时交付上限。
 * 与 LocalFollow 共用同一 owner、轮 I/O、停稳核，二者接口不能交叉驱动。 */
typedef struct {
  uint64_t controller_epoch;
  uint32_t run_epoch, run_operation_id, route_generation, request_id;
} MotionTrajectoryKey_t;
typedef struct {
  MotionTrajectoryKey_t key;
  uint32_t pose_epoch, deadline_ms;
  float world_yaw_deg;
} MotionTrajectoryBegin_t;
typedef struct {
  uint32_t pose_epoch, sampled_ms, valid_until_ms;
  float world_vx_mm_s, world_vy_mm_s;
  float desired_yaw_deg, desired_yaw_rate_rad_s, measured_yaw_deg;
  float speed_cap_mm_s;
} MotionTrajectoryReference_t;
typedef struct {
  MotionTrajectoryKey_t key;
  MotionFollowSnapshot_t follow;
  bool ready;
  uint32_t sampled_ms;
  float world_vx_mm_s, world_vy_mm_s, world_ax_mm_s2, world_ay_mm_s2;
  float omega_rad_s, alpha_rad_s2;
} MotionTrajectorySnapshot_t;
bool Motion_TrajectoryBegin(const MotionTrajectoryBegin_t *request);
bool Motion_TrajectorySetReference(const MotionTrajectoryKey_t *key,
                                   const MotionTrajectoryReference_t *reference);
void Motion_TrajectoryTick(uint32_t now_ms);
bool Motion_TrajectoryStop(const MotionTrajectoryKey_t *key, bool failed);
bool Motion_TrajectoryGetSnapshot(MotionTrajectorySnapshot_t *out);
bool Motion_TrajectoryRelease(const MotionTrajectoryKey_t *key);
float Motion_GetAccel(void); /* 同一平移控制核的加速度上限，mm/s²。 */

/* 同一 Move 内核的单 owner 接口；跨任务使用 SiRuntime 槽，不直接调用。 */
typedef struct {
  uint32_t command_id;
  float fwd_mm, lat_mm, vel_mm_s;
  uint32_t deadline_ms;
  uint16_t limits_version;
} MotionLocalRequest_t;
typedef enum {
  MOTION_LOCAL_IDLE=0, MOTION_LOCAL_PRECHECK=1, MOTION_LOCAL_BASELINE=2,
  MOTION_LOCAL_START=3, MOTION_LOCAL_CONTROL=4, MOTION_LOCAL_STOPPING=5,
  MOTION_LOCAL_SETTLE=6, MOTION_LOCAL_FINAL_READ=7,
  MOTION_LOCAL_DONE=8, MOTION_LOCAL_FAILED=9
} MotionLocalPhase_t;
typedef enum {
  MOTION_LOCAL_QUEUED=1, MOTION_LOCAL_RUNNING=2, MOTION_LOCAL_RECEIPT_DONE=3,
  MOTION_LOCAL_BUSY=4, MOTION_LOCAL_REJECTED=5, MOTION_LOCAL_RECEIPT_FAILED=6
} MotionLocalReceipt_t;
typedef struct {
  uint32_t command_id, operation_generation;
  MotionLocalPhase_t phase;
  MotionLocalReceipt_t receipt;
  MotionStatus_t result;
  bool stop_pending, sample_valid;
  uint32_t sample_ms;
  float progress_mm, target_fwd_mm, target_lat_mm;
} MotionLocalSnapshot_t;

MotionLocalReceipt_t Motion_LocalBegin(const MotionLocalRequest_t *req);
void Motion_LocalTick(uint32_t now_ms);
MotionLocalReceipt_t Motion_LocalCancel(uint32_t command_id);
bool Motion_LocalGetSnapshot(MotionLocalSnapshot_t *out);

/* 初始化：启动 HWT101 IT 接收（任务启动时调用一次） */
void Motion_Init(void);

/* ---- 冷启动停止准备事务（公开契约）----
 * 固定顺序：两次 Chassis_Stop -> Motion_Init -> BootPrepBegin（分配 Motion
 * 同一代次）-> owner 拍 Tick：参考批（started_ms 晚于停车完成）-> 观察窗 ->
 * 评估批（不同真实 generation）-> ChassisStill_EvaluatePreComplete -> 首次
 * IMU 归零一次 + s_need_zero 清除 + 锁定参考代次 -> Motion_OpEnd(MOTION_OK)
 * 发布实际代次与完成时刻；上层按 ChassisStill_Evaluate 消费发布后的事实。
 * 停车发送失败/代次耗尽/被新命令替换/差分超限/缺轮/IMU 失效均不产生成功资格
 * （首因保留）；超时进入停车保持（重发真实停车 + 发布 FAIL）。
 * 不加上电平移/转动/机构动作；预算沿 MOTION_PROFILE_STILL_* 配置。 */
typedef enum {
  MOTION_BOOTPREP_IDLE = 0,     /* 未开始（Begin 前） */
  MOTION_BOOTPREP_IN_FLIGHT,    /* 在途：停车 TX 已证 OK，等待停稳证据 */
  MOTION_BOOTPREP_OK,           /* 已发布：Motion 代次=OK，可取首锚/首段 */
  MOTION_BOOTPREP_FAIL          /* 失败/被替换：不产生成功资格（首因见打印） */
} MotionBootPrepState_t;

/* first_st=第一次 best-effort 停车结果（仅诊断）；second_st/second_stop_done_ms
 * =第二次真实停车返回值与完成当刻 tick（调用方在 Chassis_Stop 返回后立即取）。 */
void Motion_BootPrepBegin(MotorBusStatus_t first_st, MotorBusStatus_t second_st,
                          uint32_t second_stop_done_ms);
/* 唯一 owner 每逻辑拍推进（IN_FLIGHT 时工作；其余态幂等）。 */
void Motion_BootPrepTick(uint32_t now_ms);
MotionBootPrepState_t Motion_BootPrepState(void);
/* 首次 IMU 归零锁定的参考代次（0=尚未锁定；HWT_GetZeroEpoch 口径）。 */
uint32_t Motion_BootPrepImuRefEpoch(void);
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
/* 极简 IMU 参考就绪与自愈锁零（防复位后 BootPrep 偶发失败致 s_need_zero 永卡 1） */
bool Motion_FieldImuReady(void);
bool Motion_FieldEnsureImuRef(void);
/* 唯一绝对航向对齐：发转弯前把 s_yaw_ref 同步为当前真实 IMU 角，消除双基准冲突 */
void Motion_FieldSyncYawRef(float ref_deg);
#endif

/* 直行：dist_mm 带符号（+ = 车头方向），vel_mm_s 为速度大小；
   里程计到位 + HWT 航向闭环（w = -Kp·yaw） */
MotionStatus_t Motion_Straight(float dist_mm, float vel_mm_s);

/* 横移：dist_mm 带符号（+ = +vy 沿车头横向，扫码侧），vel_mm_s 为速度大小；
   横向里程计闭环到位（Odom_GetLateral），开环定时降级为超时兜底，保留航向闭环 */
MotionStatus_t Motion_Lateral(float dist_mm, float vel_mm_s);

/* 斜行（SEG_MOVE 的执行层）：沿 (fwd_mm, lat_mm) 合成方向一次走完全程，
   vx 与 vy 同时下发。
   fwd_mm：车头方向分量（同 Motion_Straight 符号约定）；lat_mm：车体横向分量
   （同 Motion_Lateral 符号约定，+ = 车体左舷）。vel_mm_s = 沿程速度（vx=v·ux, vy=v·uy）。
   判停 = 沿程投影 prog = (d·ux + lat_odom·uy) >= L - coast（coast = kc·v）；
   L = |(fwd, lat)|。航向环照常闭环，不叠加 kl/cx 横向闭环（合成方向已占用 vy）。
   fwd==0 且 lat==0 = 空操作；单轴为 0 即纯直行/纯横移等价形态。
   长斜行段需注意硬件限幅：四轮线速度 |vx|±|vy| 不超单轮上限。 */
MotionStatus_t Motion_Move(float fwd_mm, float lat_mm, float vel_mm_s);

/* 直行旋转段（SEG_MTURN 的执行层）：沿出发车头方向的场系直线平移 fwd_mm
   （负 = 倒退），同时车身旋转 yaw_delta_deg（+ = 逆时针，同 Motion_Turn）。
   旋转日程为全段线性：自段首起按 s = prog/stop_at 匀速微调，到判停点刚好转完。
   场系速度恒 vel（车体系 vx/vy 随转角实时分解 R(-φ)，三自由度同时下发）；
   横向纠偏走 MotionGeom_LatVy（kl=，cap 按本周期实际前向分量算）。
   进度采用指令积分（抗轮子空转多计），配合里程计物理进展校验：里程计沿程投影
   < 0.25×指令积分（过一半行程后武装）触发 MTSLIP + MOTION_TIMEOUT。
   减速区与读成功率守卫同 MOVE。成功后 s_yaw_ref += yaw_delta（走廊随体转进）；
   STOP 行的 p=/pf= 分别是指令积分与里程计投影。
   fwd=0 且 Δyaw=0 = 空操作；fwd=0 纯旋转委托 Motion_Turn。
   轮速约束：全段线性日程的转率 = |Δyaw|·vel/|fwd|，叠加 |vx|+|vy| 后不得超单轮上限。 */
MotionStatus_t Motion_MoveTurn(float fwd_mm, float yaw_delta_deg, float vel_mm_s);

/* 原地转：delta_deg 带符号（+ = 逆时针，与 HWT yaw 同向）；
   HWT P 环（w = Kp·剩余角）+ 停机滞后预扣（TURN_LEAD_DEG），里程计转角交叉验证 */
MotionStatus_t Motion_Turn(float delta_deg);


/* ---- 运行时调参（VOFA+ 控制台调用，立即生效；带限幅保护）---- */
/* 跨时基"拒未来戳"护栏：本工程 HAL 时基为 TIM1、BSP 时钟为 RTOS SysTick，
   两个独立 1kHz 计数器相位自由跑；Mission 层传 HAL_GetTick() 进 Motion 层与
   BSP_Time_GetMs() 比较时，允许 5ms 覆盖 ISR 相位差与偶发丢拍，大偏差未来戳仍拒绝。 */
#define MOTION_NOW_AHEAD_GUARD_MS 5
/* 调参旋钮范围单一真源：vofa_console 守卫与 motion.c setter 共用同一宏。
   kw= 有意分层不并入（控制台 1.2 常规门 vs setter 2.5 试验门）。 */
#define MOTION_YAW_KP_MAX        0.5f     /* k=/kt=：(0, MAX) 开区间 */
#define MOTION_TURN_LEAD_MAX     10.0f    /* l=：(0, MAX) 开区间 */
#define MOTION_LAT_KP_MAX        3.0f     /* kl=：[0, MAX) 半开（0=off） */
#define MOTION_COAST_K_MAX       0.5f     /* kc=：[0, MAX) 半开（0=off） */
#define MOTION_MOVE_V_MAX        600.0f   /* sv=：(0, MAX] 左开右闭 */
#define MOTION_TURN_ALPHA_MAX    0.6f     /* al=：[0, MAX] 闭区间 */
/* 角速度阻尼增益上界（单一真源，motion.c setter 与 vofa_console.c wd= 共用）。
   近目标处 P 项被抬底钉在 w_min=0.225 rad/s，制导项 = kd·ω·π/180；
   kd > 0.195~0.230 时会在目标处使指令反号，上界取 0.25 兼顾调参余量与防误用。
   比赛构建下 wd= 被整类 NAK，赛中恒为编译默认 0。 */
#define MOTION_OMEGA_KD_MAX    0.25f

/* v 通道 S 曲线（sj=）加加速度上界（单一真源，setter 与控制台守卫共用）。
   20000 mm/s^3 ≈ 加速度阶跃 600 在 30ms 内补完，对 40~90ms 控制周期近乎透明，
   仅作溢出守卫，不是建议值。 */
#define MOTION_VEL_JERK_MAX    20000.0f

/* ω 通道 S 曲线（wj=）加加速度上界（单一真源，setter 与控制台守卫共用）。
   按与 v 通道同一 30ms 口径推导：α 上界 0.6 rad/s^2 / 0.03s = 20 rad/s^3。
   调参量级参考（Δω = α^2/j，α=0.6、w_max=1.2）：
     j=1 -> 0.36 rad/s（强 S）；j=5 -> 0.072（温和）；j=20 -> 0.018（透明）。
   wj>0 需要 al>0 才生效（Motion_WShape 把 α 当作 jerk 限制器的加速度上限；
   α=0 时 JerkStep 直通）。控制台在 al==0 时收 wj>0 会打印 WARN。
   比赛构建下 wj= 随 'w' 首字母整类 NAK，赛中恒为编译默认 0。 */
#define MOTION_OMEGA_JERK_MAX  20.0f

void  Motion_SetYawKp(float kp);    /* 直行/横移航向环 Kp（默认 0.04） */
void  Motion_SetOmegaKd(float kd);  /* 角速度阻尼增益（VOFA+ wd=，单位=秒）：
                                       航向环与转弯环各减 kd * HWT_GetOmega() * π/180。
                                       默认 0 = 跳过该项；合法域 [0, MOTION_OMEGA_KD_MAX]。
                                       比赛构建下 wd= 被整类 NAK，赛中恒为编译默认值。 */
float Motion_GetOmegaKd(void);      /* 当前阻尼增益（? 查询与 wd= ACK 回显用） */
void  Motion_SetTurnKp(float kp);   /* 转弯 P 环 Kp（默认 0.04） */
void  Motion_SetLatKp(float kp);    /* 直行横向位置环 Kp（默认 0.6；0=关；
                                       输出限幅 |vy| <= min(0.5·|vx|, 100)，见 MotionGeom_LatVy；
                                       kl= 可调，建议 0.5~1.0） */
void  Motion_SetCtMode(int8_t m);   /* 直行横向闭环输入选择（VOFA cx=）：-1/0/+1。
                                       0=ly 车体横速积分；
                                       ±1=段内场坐标 cross-track 积分 Σds·sin(航向残差)·sign
                                       ——修正斜走型横向漂移（ly 结构性不可见）。
                                       若 ct 增大时 vy 修正与漂移同向则取反。STOP 行恒打印 ct */
void  Motion_SetCoastK(float k);    /* 直行判停滑行补偿系数 coast=k·v（默认 0.085s；
                                       0=关；kc= 可调，建议 0.08~0.10s） */
void  Motion_SetTurnWMax(float v);  /* 转弯角速度上限 rad/s（默认 1.2；kw= 可调，合法 0.2~2.5）。
                                       近目标最低角速度按 TURN_MIN_RATIO(0.1875) 随 max 比例跟随。
                                       停机过冲角 ∝ max，改角速度需同步改预扣 l=，用 STOP imu= 判 */
void  Motion_SetTurnAlpha(float v); /* 角域梯形整形的规划角加速度 rad/s^2（默认 0 = 关整形；
                                       al= 可调，合法 [0, 0.6]；0 = 退回纯 P）。
                                       只作用 SEG_TURN；非有限值拒收。 */
void  Motion_SetTurnLead(float d);  /* 转弯停机滞后预扣（默认 2.3°；与 kw 成对调节，
                                       命令 l= 可调） */
void  Motion_SetTurnDeg(float d);   /* 标定转弯目标角（默认 90°） */
void  Motion_SetSettleMs(uint32_t ms); /* 段间停稳等待 ms（默认 150）。
                                          只改正常到位路径的等待，超时/堵转/中止仍固定 300ms。
                                          低于 300ms 时不等够滑行停止，需同步调整 coast；
                                          比赛构建下 sm= 被 NAK */
void  Motion_SetMoveV(float v);   /* 斜行/直行旋转段沿程速度 mm/s（默认 250；
                                     sv= 可调，合法 (0, 600]） */
float Motion_GetYawKp(void);
float Motion_GetTurnKp(void);
float Motion_GetLatKp(void);
int8_t Motion_GetCtMode(void);
float Motion_GetCoastK(void);
float Motion_GetTurnWMax(void);
float Motion_GetTurnAlpha(void);   /* 当前角域整形角加速度 rad/s²（0 = 关整形；? / al= 回显用） */
float Motion_GetTurnWMin(void);   /* 当前生效的近目标最低角速度 = max·TURN_MIN_RATIO，供回显核对 */
void  Motion_SetVelJerk(float j); /* v 通道 S 曲线加加速度 mm/s^3（默认 0 = 关 = TrapSpeed
                                     输出直通；sj= 可调，合法域 [0, MOTION_VEL_JERK_MAX]）。
                                     作用四原语（STRAIGHT/LATERAL/MOVE/MTURN）沿程速度指令流，
                                     将梯形交接拍加速度阶跃转为 S 曲线。
                                     sj>0 从零起步；Straight/Lateral/Move 正常结束带前瞻柔停
                                     （最多 3s，之后仍 FE98）；MTURN 不含柔停；故障/中止立即 FE98。
                                     默认 sj=0：起步帧统一 0.2v，末端硬停。
                                     与 kc= 相互作用，开启后须重标停车点；比赛构建下 sj= 被 NAK。 */
float Motion_GetVelJerk(void);    /* 当前 S 曲线 jerk（? 查询与 sj= ACK 回显用） */
void  Motion_SetOmegaJerk(float j); /* ω 通道 S 曲线加加速度 rad/s^3（默认 0 = 关 = w 指令直通；
                                       wj= 可调，合法域 [0, MOTION_OMEGA_JERK_MAX]）。
                                       作用范围 = Motion_Turn：从零起步、目标整形，正常结束带
                                       前瞻柔停，之后仍 FE98。
                                       需 al>0 才生效（以 α 作加速度上限）；不作用于 MTURN；
                                       整形在前、wd= 阻尼在后（反馈项不被磨平）。 */
float Motion_GetOmegaJerk(void);  /* 当前 ω 通道 jerk（? 查询与 wj= ACK 回显用） */
float Motion_GetTurnLead(void);
float Motion_GetTurnDeg(void);
uint32_t Motion_GetSettleMs(void);  /* 当前段间停稳等待 ms（VOFA+ sm= 回显用） */
float Motion_GetMoveV(void);      /* 当前斜行沿程速度（VOFA+ ? 回显用） */

/* 序列状态重置（标定命令 s=/z=、Mission_Abort、启动键分步调用）：
   清走廊基准 + 强制下个动作重新零位 + 撤销旧停稳许可：
   操作代次 +1、结果记 NONE，绑定旧代次的停稳判定立即失效（NOT_STOPPED），
   新代次在下一条原语完成前无有效结果（UNKNOWN）；代次只推进、不归零。 */
void Motion_ResetSequence(void);

/* ---- 停稳合同证据源（纯观测，不改变控制行为）----
   动作原语在入口登记操作代次并置 IN_FLIGHT，出口按返回值记 OK/FAIL 与完成时刻；
   消费方 = App/chassis_still.h 的 ChassisStill_Evaluate（轮侧停稳判定）。
   每条原语调用（含参数拒绝）均为新代次；Motion_ResetSequence 也推进代次并记 NONE。
   0 = 从未执行（仅 Motion_Init 清零；任务重置不归零）。 */
typedef enum {
    MOTION_OP_NONE = 0,     /* 从未执行（或尚未有任何原语返回） */
    MOTION_OP_IN_FLIGHT,    /* 有原语在途（六原语入口到出口之间） */
    MOTION_OP_OK,           /* 最近完成的代次停车事务成功（MOTION_OK） */
    MOTION_OP_FAIL,         /* 最近完成的代次失败/中止（含 PARAM 拒绝 = 新意图被拒） */
} MotionOpState_t;
uint32_t Motion_GetOpGeneration(void);   /* 当前操作代次（每原语入口 +1） */
MotionOpState_t Motion_GetOpState(void); /* 当前状态（IN_FLIGHT / 最近完成结果） */
uint32_t Motion_GetOpDoneMs(void);       /* 最近完成代次的完成时刻（BSP tick） */

/* ══ 平移七段限 jerk 轨迹模式（时间律；默认关闭）══
   作用范围：Straight / Lateral / Move 三个平移原语的正常规划；
   Turn / MoveTurn 不使用本模式（角通道由 al=/wj= 独立整形）。

   ══ 模式契约（启用时下列距离律参数整段惰性，不叠加）══
   · kc=（滑行补偿 s_coast_k）：不叠加。时间律制动相自行将速度收到 0，stop_at = goal。
   · sj=（v 通道 S 曲线）：不叠加。七段参考本身已限 jerk。
   · 起步地板（0.2v 同步启动帧）：不适用，参考 v(0)=0 首帧零速起步。
   · 正常收尾柔停（MotionStop_* 的 sj 路径）：不叠加；有界尾段仅复用 MotionStop_Duration
     求时长量级，形状走逐拍允许区间合同。
   · 不受影响：航向环 k=/kt=、横向环 kl=/cx=、角速度阻尼 wd=、IMU 守卫、段前预检与
     轮新鲜度门、反向截停、无进展探针、停车失败语义。

   ══ 到程门（参考结束 != OK）══
   参考结束后仍要求里程计实测进度落在 [goal - arrival_tol_mm, goal + arrival_tol_mm] 内
   （超界打印 PF UNDER / PF OVER 并沿故障路径返回 MOTION_TIMEOUT）。
   该门观测轮端进度，对轮子空转/地面滑移不可见，不作为地面绝对落点保证。

   ══ 沿程进度裁决（每控制拍，三条平移轴）══
   - 超界：实测进度 > goal + arrival_tol 时立即故障停（PF OVER），不等参考结束。
   - 跟随偏差（欠跟随）：参考位置 - 实测进度 > 预算时立即故障停（PF FOLLOW）。
     预算四项相加：到程容差 + X42 内部斜坡滞后项 + 0.5RPM 量化漂移累计上界 + NP_MIN_MM。
     越界即失败，不做追赶运动；武装条件为实测进度 >= NP_MIN_MM。

   ══ 终端命令/变化率合同（有界尾段）══
   标量参考速度 v_ref=0 不等于最终轮命令为 0（末段航向/横向修正仍可产生差速命令）。
   参考结束后进入有界尾段，每拍对最终下发命令逐分量施加允许区间：
   · 统一折算到轮端等效 mm/s：eq = {|vx|, |vy|, (a+b)·|w|}（a+b = 215mm）。
   · 进入连续：合同中心 = 上一拍已下发 twist，进入当拍不产生向上台阶。
   · 方向锁定：符号沿中心符号（零时取请求方向）；请求跨零按“要零”收窄，不反向。
   · 双向速率：每拍三分量 L1 和变化 <= α·dt，α = max(decel, Σ|进入量级|/T)，
     由三角不等式保证四轮单拍变化均受 α 约束。
   · 期限帽：Σ|eq| <= α·(T - t)，保证 T 到时归零（在步预算之后再次投影）。
   · 下发前拒绝：T 越出 [150ms, 1500ms]、非有限或区间为空时打印 PF TAILLIM 并走故障停，
     本拍不再发出速度帧；超合同幅度的反馈请求夹到区间上界并计入 cl=。
   · 量化容差：四轮整数 RPM 命令每步 |Δ| <= α·dt + 1 量化格（<=4.142mm/s @ R=39.55）。
   · T 由进入当拍已下发命令经 MotionStop_Duration(decel, decel_jerk) 定出；
     尾段期间修正环仍在线；故障/中止不走尾段，立即停车。
   · 证据行（段末 PF tr/PF td 之后）：PF tail / PF tail rpm / PF tail lmm / PF tailc，
     各自标注参考速度、车体 twist、驱动器 RPM 三种单位口径。

   ══ 完成证据门 ══
   停车事务成功之后、发布 MOTION_OK 之前取真实四轮两拍证据，交
   ChassisStill_EvaluatePreComplete 判定：参考拍（四轮全读回）-> 真实时间推进 >= 200ms
   -> 评估拍（四轮全读回）-> 现读重验中止/代次/IMU/时序/新鲜度/有限性/|Δ| <= 2mm。
   观察窗三条界：
     · 合格出口：真实墙钟 elapsed >= 窗长（从参考拍读毕起算）；
     · 界 2：门内累计真实开销 spent >= MOTION_PROFILE_STILL_BUDGET_MS（1500ms，
       推导：窗 200 + 两次 4 轮读超时最坏 800 + 轮询粒度 20 = 1020，取 1500）；
     · 界 3：尝试次数 >= STILL_ATTEMPTS_MAX（读钟冻结时的兜底，不作为时间证据）。
   未过门打印 PF still 分型并显式停车返回 MOTION_TIMEOUT；过门打印 PF still ok。
   事务顺序（不可换）：停车事务 -> 本门 -> 到程门 -> 发布 OK（门内仍为 IN_FLIGHT）。

   ══ 时间门 ══
   参考钟按钳位后每拍增量推进（<= MOTION_PROFILE_DT_MAX_MS），单拍墙钟跳变超
   TIMEJUMP_MS 或累计调度滞后超 LAG_MAX_MS 时打印 PF TIMEJUMP / PF LAG 并失败。
   故障/中止/发送失败/IMU/轮侧失联仍走原故障停车，不等待轨迹收尾。

   ══ 默认关闭 ══
   enabled=0 时三个原语走距离律分支，全部上限需显式配置，不经控制台命令启用。 */
typedef struct {
    uint8_t enabled;                    /* 0 = 关闭（默认）；1 = 启用（受理条件见下） */
    MotionProfileLimits_t limits;       /* 七段参考上限（全部必须显式给出，禁猜） */
    float   arrival_tol_mm;             /* 到程门半宽 mm（>0，需显式标定） */
} MotionProfileCandidate_t;

void    Motion_ProfileCandidateInit(MotionProfileCandidate_t *cfg);   /* 填"全关"（NULL 空操作） */
/* 设置候选：非法输入**整体拒收**（返回 0，保持原配置，不部分应用）。
   拒收条件：NULL / enabled>1 / enabled=1 时任一上限非有限或 ≤0 /
   arrival_tol 非有限、≤0 或 > MOTION_PROFILE_TOL_MAX_MM（误用上限，见宏注）。 */
uint8_t Motion_SetProfileCandidate(const MotionProfileCandidate_t *cfg);
uint8_t Motion_GetProfileCandidate(MotionProfileCandidate_t *out);    /* 1 = 已填充 */
/* 最近一次**实际执行**的平移原语段是否走了候选（诊断/测试用）。
   ⚠ 语义边界（别当"当前配置"读）：0 距离空操作、参数非法拒绝、以及 Turn/Arc/MTURN
   都不改写本值 ⇒ 读到的可能是**更早一次**平移段的结论；配置本身用
   Motion_GetProfileCandidate() 读。 */
uint8_t Motion_ProfileLastSegActive(void);

/* 到程门半宽上限 mm：误用守卫（不是物理阈值），防止半宽过大失去到位判别能力。 */
#define MOTION_PROFILE_TOL_MAX_MM  500.0f

#endif /* MOTION_H */
