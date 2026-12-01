/**
 * @file motion_profile.h
 * @brief 平移七段限 jerk 参考（float 版）
 *
 * 用途：缓起步 -> 中段巡航 -> 提前柔减速到零。
 * 与 MotionGeom_TrapSpeed 的区别在于规划律不同：
 *   · TrapSpeed = 距离律 v = min(cruise, sqrt(2as), max(sqrt(2a*remain), 0.2v))，
 *     末段硬刹（kc 补偿滑行）；
 *   · 本模块 = 时间律七段（jerk 上升 / 恒加速 / jerk 回零 / 巡航 /
 *     jerk 下降 / 恒减速 / jerk 回零），起末速度与加速度都是 0，制动距离由
 *     decel/decel_jerk 自己规划，不需要 kc 前缀补偿。
 *
 * 纯函数 + 有界静态：无总线、无时钟、无固件依赖（主机可测）；不产默认参数、
 * 不自动调用任何原语。reference_done 只表示参考结束，不是 MOTION_OK、不是
 * 物理到位、不是地面停稳。
 *
 * 实现要点：
 *   1. 使用单精度浮点（适配 M4 FPU）；
 *   2. 短段降峰的二分固定 24 次，峰值分辨率 <= cruise/2^24 ≈ 3.6e-5 mm/s@600，
 *      最坏计算量有界（每次迭代 2 次 sqrt，整段仅规划一次）；
 *   3. 不在控制拍上重规划——段首 Plan 一次，每拍仅做 7 段查表与三次多项式求值；
 *   4. sqrt 走 motion_geom 的 MotionGeom_Sqrt（与 TrapSpeed 共用）。
 */
#ifndef APP_MOTION_PROFILE_H
#define APP_MOTION_PROFILE_H

#include <stdint.h>

/* 七段参考的输入上限：全部必须显式给出（本模块无部署默认值）。
   启动（accel/accel_jerk）与制动（decel/decel_jerk）独立，便于分别调节
   起步与制动平滑度。 */
typedef struct {
    float cruise_mm_s;       /* 巡航平台上限（>0）；短段实际峰值可能低于它 */
    float accel_mm_s2;       /* 启动段加速度上限（>0） */
    float decel_mm_s2;       /* 制动段减速度上限（>0，独立于启动） */
    float accel_jerk_mm_s3;  /* 启动段加加速度上限（>0） */
    float decel_jerk_mm_s3;  /* 制动段加加速度上限（>0，独立于启动） */
} MotionProfileLimits_t;

/* 段首规划结果（段内常驻；每拍按时间采样，不在控制拍上重算）。
   相位定义：1 jerk 上升 / 2 恒加速 / 3 jerk 回零 / 4 巡航 /
             5 制动 jerk 下降 / 6 恒减速 / 7 制动 jerk 回零。 */
typedef struct {
    uint8_t valid;               /* 1 = 可用（0 = 规划失败，不得采样） */
    float   direction;           /* +1 / -1（由带符号距离定；0 距离时为 +1） */
    float   distance_mm;         /* |带符号距离| */
    float   peak_mm_s;           /* 实际峰值（短段降峰后的值；长段 = cruise） */
    float   duration_s;          /* 参考总时长 = time_s[7] */
    float   duration_s7[7];      /* 七段时长 */
    float   jerk_mm_s3[7];       /* 七段 jerk（相位边界可跳变，段内恒定且有界） */
    float   time_s[8];           /* 8 个相位边界时刻（t[0]=0） */
    float   pos_mm[8];           /* 各边界累计位移（|distance| 记，方向在外层乘） */
    float   vel_mm_s[8];         /* 各边界速度 */
    float   acc_mm_s2[8];        /* 各边界加速度 */
} MotionProfile_t;

typedef struct {
    float   position_mm;         /* 带符号参考位置（方向已乘） */
    float   velocity_mm_s;       /* 带符号参考速度 */
    float   acceleration_mm_s2;  /* 带符号参考加速度 */
    float   jerk_mm_s3;          /* 当前相位 jerk（带符号） */
    uint8_t reference_done;      /* 1 = 参考已结束（≠ 物理到位；见文件头） */
} MotionProfileSample_t;

typedef enum {
    MOTION_PROFILE_PLAN_OK = 0,
    MOTION_PROFILE_PLAN_INVALID,  /* 入参非有限 / 上限非正 / 病态输入 */
    MOTION_PROFILE_PLAN_BUDGET,   /* 计划时长超过调用方给的时限预算（拒绝，不静默截断） */
} MotionProfilePlanStatus_t;

/* 段首规划：带符号距离（+ = 车头/指令正方向，负 = 反向同构）+ 显式上限 + 时限预算。
   out 先整体清零（失败路径 valid 恒 0，调用方不得采样）；out 为空返回 INVALID。
   0 距离 = 合法空操作（valid=1、时长 0、采样立即 reference_done）。 */
MotionProfilePlanStatus_t MotionProfile_Plan(float signed_distance_mm,
                                             const MotionProfileLimits_t *limits,
                                             float max_duration_s,
                                             MotionProfile_t *out);

/* 按参考时刻采样（elapsed_s 从段首起，单位秒；负/非有限 ⇒ 返回 0）。
   返回 1 = 已填充；0 = 参数非法或计划无效（调用方按故障处理，不得当成零速度）。 */
uint8_t MotionProfile_Sample(const MotionProfile_t *profile, float elapsed_s,
                             MotionProfileSample_t *out);

/* ── 时间戳命令轨迹（有界环形 + 全段流式统计）──
   命令域 jerk/加速度不能拿低频打印行差分评估（打印间隔抖动大）。
   每控制拍记一条 (墙钟, 参考钟, 参考速度, 相位, 标志)，环满覆盖最旧，
   内存有界（48×16B），同时通过流式统计保留全段极值：
   n / dt_min / dt_max / 参考钟单步上限 / v_first / v_last / v_max / 钳位计数。 */
#define MOTION_PROFILE_TRACE_DEPTH   48u
#define MOTION_PROFILE_TRACE_FLAG_CLAMP 0x01u  /* 本拍参考钟推进被 DT 上限钳位 */
#define MOTION_PROFILE_TRACE_FLAG_DONE  0x02u  /* 本拍参考已结束 */

typedef struct {
    uint32_t t_ms;      /* 墙钟（BSP tick） */
    uint32_t ref_ms;    /* 有界参考钟（只按钳位后的 dt 推进） */
    float    v_ref;     /* 本拍参考速度（带符号） */
    uint8_t  phase;     /* 1..7；0 = 未进入参考 */
    uint8_t  flags;     /* MOTION_PROFILE_TRACE_FLAG_* */
} MotionProfileTrace_t;

typedef struct {
    uint32_t n;             /* 累计样本数（不因环覆盖减少） */
    uint16_t dt_min_ms;     /* 拍间隔最小值（首拍不计；饱和到 65535） */
    uint16_t dt_max_ms;     /* 拍间隔最大值 */
    uint32_t ref_step_max_ms; /* 参考钟单步推进上限（有界采样的实证量） */
    float    v_first;       /* 首样本参考速度 */
    float    v_last;        /* 末样本参考速度（终端零证据） */
    float    v_max_abs;     /* 参考速度绝对峰值 */
    uint16_t clamped;       /* 被钳位的拍数 */
    uint16_t done;          /* 参考结束标志出现次数 */
} MotionProfileTraceStats_t;

void MotionProfile_TraceReset(void);
void MotionProfile_TracePush(uint32_t t_ms, uint32_t ref_ms, float v_ref,
                             uint8_t phase, uint8_t flags);
uint16_t MotionProfile_TraceStored(void);   /* 环内当前条数（≤ DEPTH） */
uint32_t MotionProfile_TraceTotal(void);    /* 累计条数 */
uint8_t  MotionProfile_TraceAt(uint16_t from_newest, MotionProfileTrace_t *out);
                                            /* 0 = 最新；返回 0 = 越界/无样本 */
void MotionProfile_TraceStats(MotionProfileTraceStats_t *out);

#endif /* APP_MOTION_PROFILE_H */