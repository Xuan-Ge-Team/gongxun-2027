/**
 * @file motion_profile.c
 * @brief 七段限 jerk 平移参考 + 时间戳命令轨迹（float 实现）
 * 见 motion_profile.h 文件头：纯函数、无默认参数、reference_done != 物理到位。
 */
#include "motion_profile.h"
#include "motion_geom.h"   /* MotionGeom_Sqrt（与 TrapSpeed 同一份，不引入 libm 分支差异） */

#include <math.h>
#include <string.h>

/* 短段降峰的二分次数（固定，最坏计算量有界；分辨率 = cruise/2^24，
   600mm/s 档 ≈ 3.6e-5 mm/s，远低于 X42 的整数 RPM 量化步 ≈ 4.1mm/s）。 */
#define MOTION_PROFILE_SOLVE_ITER  24u

static uint8_t positive_finite(float v)
{
    return (isfinite(v) && v > 0.0f) ? 1u : 0u;
}

/* 一段速度斜坡（0→speed）在"加速度上限 accel、加加速度上限 jerk"下的时间分解：
   短斜坡到不了加速度上限 ⇒ 三角形（tj = √(speed/jerk)、ta = 0）；
   否则 tj = accel/jerk（升到上限所需时间）、ta = speed/accel - tj。 */
static void ramp_times(float speed, float accel, float jerk,
                       float *jerk_time, float *constant_time)
{
    const float triangular = MotionGeom_Sqrt(speed / jerk);
    const float capped = accel / jerk;
    if (triangular <= capped) {
        *jerk_time = triangular;
        *constant_time = 0.0f;
    } else {
        *jerk_time = capped;
        *constant_time = (speed / accel) - capped;
    }
}

/* 峰值 = speed 时，启动段 + 制动段的总位移（长段判"能不能升到巡航"用；
   同时也是短段二分的目标函数：对 speed 单调递增）。 */
static float ramps_distance(float speed, const MotionProfileLimits_t *limits)
{
    float tj_up, ta_up, tj_down, ta_down;
    ramp_times(speed, limits->accel_mm_s2, limits->accel_jerk_mm_s3,
               &tj_up, &ta_up);
    ramp_times(speed, limits->decel_mm_s2, limits->decel_jerk_mm_s3,
               &tj_down, &ta_down);
    return 0.5f * speed * (2.0f * tj_up + ta_up + 2.0f * tj_down + ta_down);
}

MotionProfilePlanStatus_t MotionProfile_Plan(float signed_distance_mm,
                                             const MotionProfileLimits_t *limits,
                                             float max_duration_s,
                                             MotionProfile_t *out)
{
    if (out == NULL) { return MOTION_PROFILE_PLAN_INVALID; }
    memset(out, 0, sizeof(*out));
    if (limits == NULL || !isfinite(signed_distance_mm) ||
        !positive_finite(limits->cruise_mm_s) ||
        !positive_finite(limits->accel_mm_s2) ||
        !positive_finite(limits->decel_mm_s2) ||
        !positive_finite(limits->accel_jerk_mm_s3) ||
        !positive_finite(limits->decel_jerk_mm_s3) ||
        !positive_finite(max_duration_s)) {
        return MOTION_PROFILE_PLAN_INVALID;
    }

    out->direction = (signed_distance_mm < 0.0f) ? -1.0f : 1.0f;
    out->distance_mm = fabsf(signed_distance_mm);
    if (out->distance_mm == 0.0f) {   /* 0 段 = 空操作（对齐 Motion 的 0 值段约定） */
        out->valid = 1u;
        return MOTION_PROFILE_PLAN_OK;
    }

    float peak = limits->cruise_mm_s;
    float ramp_distance = ramps_distance(peak, limits);
    if (!isfinite(ramp_distance)) { return MOTION_PROFILE_PLAN_INVALID; }
    if (ramp_distance > out->distance_mm) {
        /* 短段：有界求降低峰值（对峰值单调 => 二分；保留下界 = 可行峰值）。
           不把巡航硬塞进短段，也不缩小段长。 */
        float low = 0.0f, high = peak;
        for (unsigned i = 0u; i < MOTION_PROFILE_SOLVE_ITER; i++) {
            const float mid = low + 0.5f * (high - low);
            const float required = ramps_distance(mid, limits);
            if (!isfinite(required)) { return MOTION_PROFILE_PLAN_INVALID; }
            if (required <= out->distance_mm) { low = mid; } else { high = mid; }
        }
        peak = low;
        ramp_distance = ramps_distance(peak, limits);
    }
    if (!positive_finite(peak)) { return MOTION_PROFILE_PLAN_INVALID; }

    float tj_up, ta_up, tj_down, ta_down;
    ramp_times(peak, limits->accel_mm_s2, limits->accel_jerk_mm_s3,
               &tj_up, &ta_up);
    ramp_times(peak, limits->decel_mm_s2, limits->decel_jerk_mm_s3,
               &tj_down, &ta_down);
    float cruise_distance = out->distance_mm - ramp_distance;
    if (cruise_distance < 0.0f) { cruise_distance = 0.0f; }   /* 二分残差（≥ -分辨率） */

    const float durations[7] = {
        tj_up, ta_up, tj_up, cruise_distance / peak,
        tj_down, ta_down, tj_down
    };
    const float jerks[7] = {
        limits->accel_jerk_mm_s3, 0.0f, -limits->accel_jerk_mm_s3, 0.0f,
        -limits->decel_jerk_mm_s3, 0.0f, limits->decel_jerk_mm_s3
    };

    out->peak_mm_s = peak;
    for (unsigned i = 0u; i < 7u; i++) {
        const float t = durations[i];
        const float j = jerks[i];
        const float a = out->acc_mm_s2[i];
        const float v = out->vel_mm_s[i];
        if (!isfinite(t) || t < 0.0f) { return MOTION_PROFILE_PLAN_INVALID; }
        out->duration_s7[i] = t;
        out->jerk_mm_s3[i] = j;
        out->time_s[i + 1u] = out->time_s[i] + t;
        out->pos_mm[i + 1u] =
            out->pos_mm[i] + v * t + 0.5f * a * t * t + j * t * t * t / 6.0f;
        out->vel_mm_s[i + 1u] = v + a * t + 0.5f * j * t * t;
        out->acc_mm_s2[i + 1u] = a + j * t;
        if (!isfinite(out->pos_mm[i + 1u]) || !isfinite(out->vel_mm_s[i + 1u]) ||
            !isfinite(out->acc_mm_s2[i + 1u]) || !isfinite(out->time_s[i + 1u])) {
            return MOTION_PROFILE_PLAN_INVALID;
        }
        /* 时限预算：超预算**整体拒绝**（valid 保持 0），不截断、不放松。
           调用方据"路程与配置推导"给出预算 ⇒ 故障总时限不随段长无限放大。 */
        if (out->time_s[i + 1u] > max_duration_s) {
            return MOTION_PROFILE_PLAN_BUDGET;
        }
    }
    out->duration_s = out->time_s[7];
    out->valid = 1u;
    return MOTION_PROFILE_PLAN_OK;
}

uint8_t MotionProfile_Sample(const MotionProfile_t *profile, float elapsed_s,
                             MotionProfileSample_t *out)
{
    if (out == NULL) { return 0u; }
    memset(out, 0, sizeof(*out));
    if (profile == NULL || profile->valid == 0u ||
        !isfinite(elapsed_s) || elapsed_s < 0.0f) {
        return 0u;
    }
    if (elapsed_s >= profile->time_s[7]) {
        out->position_mm = profile->direction * profile->distance_mm;
        out->reference_done = 1u;
        return 1u;
    }
    for (unsigned i = 0u; i < 7u; i++) {
        if (elapsed_s < profile->time_s[i + 1u]) {
            const float t = elapsed_s - profile->time_s[i];
            const float a = profile->acc_mm_s2[i];
            const float v = profile->vel_mm_s[i];
            const float j = profile->jerk_mm_s3[i];
            out->position_mm = profile->direction *
                (profile->pos_mm[i] + v * t + 0.5f * a * t * t +
                 j * t * t * t / 6.0f);
            out->velocity_mm_s = profile->direction * (v + a * t + 0.5f * j * t * t);
            out->acceleration_mm_s2 = profile->direction * (a + j * t);
            out->jerk_mm_s3 = profile->direction * j;
            return 1u;
        }
    }
    return 0u;   /* time_s 单调时不可达；防御 */
}

/* ── 时间戳命令轨迹 ── */
static MotionProfileTrace_t s_trace[MOTION_PROFILE_TRACE_DEPTH];
static uint16_t s_trace_head;      /* 下一个写入槽（环） */
static uint32_t s_trace_total;     /* 累计样本数 */
static MotionProfileTraceStats_t s_stats;

static uint16_t clamp_u16(uint32_t v)
{
    return (v > 65535u) ? (uint16_t)65535u : (uint16_t)v;
}

void MotionProfile_TraceReset(void)
{
    memset(s_trace, 0, sizeof(s_trace));
    memset(&s_stats, 0, sizeof(s_stats));
    s_trace_head = 0u;
    s_trace_total = 0u;
}

void MotionProfile_TracePush(uint32_t t_ms, uint32_t ref_ms, float v_ref,
                             uint8_t phase, uint8_t flags)
{
    if (s_stats.n == 0u) {
        s_stats.v_first = v_ref;
    } else {
        const uint32_t dt = t_ms - s_trace[(s_trace_head + MOTION_PROFILE_TRACE_DEPTH - 1u) %
                                           MOTION_PROFILE_TRACE_DEPTH].t_ms;
        if (s_stats.n == 1u || dt < s_stats.dt_min_ms) { s_stats.dt_min_ms = clamp_u16(dt); }
        if (dt > s_stats.dt_max_ms) { s_stats.dt_max_ms = clamp_u16(dt); }
    }
    /* 参考钟单步推进上限：有界采样的实证量（调用方每拍推进量不得超上限） */
    if (s_stats.n > 0u) {
        const uint32_t prev_ref = s_trace[(s_trace_head + MOTION_PROFILE_TRACE_DEPTH - 1u) %
                                          MOTION_PROFILE_TRACE_DEPTH].ref_ms;
        const uint32_t step = ref_ms - prev_ref;
        if (step > s_stats.ref_step_max_ms) { s_stats.ref_step_max_ms = step; }
    }
    const float av = fabsf(v_ref);
    if (av > s_stats.v_max_abs) { s_stats.v_max_abs = av; }
    if ((flags & MOTION_PROFILE_TRACE_FLAG_CLAMP) != 0u) { s_stats.clamped++; }
    if ((flags & MOTION_PROFILE_TRACE_FLAG_DONE) != 0u) { s_stats.done++; }
    s_stats.v_last = v_ref;
    s_stats.n++;

    s_trace[s_trace_head].t_ms   = t_ms;
    s_trace[s_trace_head].ref_ms = ref_ms;
    s_trace[s_trace_head].v_ref  = v_ref;
    s_trace[s_trace_head].phase  = phase;
    s_trace[s_trace_head].flags  = flags;
    s_trace_head = (uint16_t)((s_trace_head + 1u) % MOTION_PROFILE_TRACE_DEPTH);
    s_trace_total++;
}

uint16_t MotionProfile_TraceStored(void)
{
    return (uint16_t)((s_trace_total < MOTION_PROFILE_TRACE_DEPTH)
                          ? s_trace_total : MOTION_PROFILE_TRACE_DEPTH);
}

uint32_t MotionProfile_TraceTotal(void) { return s_trace_total; }

uint8_t MotionProfile_TraceAt(uint16_t from_newest, MotionProfileTrace_t *out)
{
    if (out == NULL || from_newest >= MotionProfile_TraceStored()) { return 0u; }
    const uint16_t idx = (uint16_t)((s_trace_head + MOTION_PROFILE_TRACE_DEPTH - 1u -
                                     from_newest) % MOTION_PROFILE_TRACE_DEPTH);
    *out = s_trace[idx];
    return 1u;
}

void MotionProfile_TraceStats(MotionProfileTraceStats_t *out)
{
    if (out == NULL) { return; }
    *out = s_stats;
}