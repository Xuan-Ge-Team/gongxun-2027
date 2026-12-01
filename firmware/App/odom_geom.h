/**
 * @file    odom_geom.h
 * @brief   里程计"可信轮"判据（纯函数，主机可测；无 HAL 依赖）。
 */
#ifndef ODOM_GEOM_H
#define ODOM_GEOM_H

#include <stdint.h>

#define ODOM_GEOM_WHEEL_N 4u

/* 参照值绝对门槛：存活轮里 |位移| 最大者小于此值 ⇒ 不做任何剔除。
   依据：段首四轮位移都接近 0，此时任意小差异都会超过下面的比例判据
   （例：0.3mm 对 0.1mm 是 3 倍），必须用绝对门槛兜底，否则段首会误剔。
   代价：越过该门槛时除数会一次性变小 ⇒ `d` 有一次 ~5mm 的正向跳变（20mm/2 − 20mm/4），
   对"判停点"的影响是提前 ≤5mm 停，可接受。 */
#define ODOM_GEOM_REF_MIN_MM 20.0f

/* 剔除比例：|位移| < 参照值 × 本比例 的存活轮视为"读数不可信"。
   门槛取 0.8：读数成功率不足 ~80%（含半数应答失败）的轮子一律剔除。
   方向性取舍：宁可误剔一个好轮，也不放一个坏轮进平均——误剔的代价是 d 略偏，
   放进坏轮的代价是 17%~100% 的判停误差。
   已知局限：紧弧线等内外轮真实弧长差异极大的运动会触发误剔，此时需按期望路径比
   或读取成功次数判据处理。 */
#define ODOM_GEOM_MIN_RATIO 0.8f

/* 指令形态近零门槛（mm/s，指 Chassis_Inverse 前的**单轮线速度**形态值）。
   |expect_i| 低于此值视为"该轮本轮期指令近零"（如 45° 斜行时 vx−vy≈0 的两轮），
   走下面的近零期望分支而不是归一化比值分支。取 10mm/s ≈ 段速 250 的 4%。 */
#define ODOM_GEOM_EXPECT_EPS_MM_S 10.0f

/* 期望路径判据的"非近零轮"门槛（mm）。小于此值的轮可能是 45° 斜行中
   的理论零速轮，不能拿它参加路径比值；其实际路径只允许落在绝对容差内。 */
#define ODOM_GEOM_EXPECT_PATH_MIN_MM 20.0f
#define ODOM_GEOM_EXPECT_ZERO_TOL_MM 20.0f

static inline float odom_geom_absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

static inline uint8_t odom_geom_count(uint8_t mask)
{
    uint8_t n = 0u;
    for (uint8_t i = 0u; i < ODOM_GEOM_WHEEL_N; i++) {
        if ((mask & (uint8_t)(1u << i)) != 0u) { n++; }
    }
    return n;
}

/**
 * @brief 由"存活位图"派生"可信位图"（纯函数，无副作用）。
 * @param dist  四轮本段累计位移 mm（带符号），顺序 FL/FR/RL/RR
 * @param alive 存活位图：bit i = 该轮本段内至少成功读到过一次 0x36 应答
 * @return 可信位图（alive 的子集）。参照值小于绝对门槛时原样返回 alive。
 * @note 判据只做**幅值一致性**，不看符号 —— 原地转时四轮幅值相等而符号两两相反，
 *       必须全部保留（除数=4 才与"每轮弧长 = 力臂 × Δθ"的模型一致）。
 */
static inline uint8_t odom_geom_trust_mask(const float dist[ODOM_GEOM_WHEEL_N], uint8_t alive)
{
    float ref = 0.0f;
    for (uint8_t i = 0u; i < ODOM_GEOM_WHEEL_N; i++) {
        if ((alive & (uint8_t)(1u << i)) == 0u) { continue; }
        const float a = odom_geom_absf(dist[i]);
        if (a > ref) { ref = a; }
    }
    if (ref < ODOM_GEOM_REF_MIN_MM) { return alive; }

    const float floor_mm = ref * ODOM_GEOM_MIN_RATIO;
    uint8_t mask = 0u;
    for (uint8_t i = 0u; i < ODOM_GEOM_WHEEL_N; i++) {
        if ((alive & (uint8_t)(1u << i)) == 0u) { continue; }
        if (odom_geom_absf(dist[i]) >= floor_mm) { mask |= (uint8_t)(1u << i); }
    }
    return mask;
}

/**
 * @brief 用同一时间尺度的实际/期望轮端路径判断可信轮。
 * @param actual_path 四轮本段编码器绝对路径 mm（不带方向）
 * @param expected_path 四轮本段已下发指令的绝对路径积分 mm（不带方向）
 * @param alive 存活位图
 * @return 可信位图（alive 的子集）
 *
 * 生产里程计使用本函数。`actual_path` 和 `expected_path` 都是本段累计值，
 * 因此 q=actual/expected 是无量纲的交付比；它不会把"历史累计位移"和
 * "当前一拍指令形态"混在一起。期望路径很小的轮（例如 45° 斜行理论零速轮）
 * 不参加 q 比值，只要实际路径仍在绝对容差内就保留。
 */
static inline uint8_t odom_geom_trust_mask_expected(
    const float actual_path[ODOM_GEOM_WHEEL_N],
    const float expected_path[ODOM_GEOM_WHEEL_N],
    uint8_t alive)
{
    float expected_ref = 0.0f;
    for (uint8_t i = 0u; i < ODOM_GEOM_WHEEL_N; i++) {
        if ((alive & (uint8_t)(1u << i)) == 0u) { continue; }
        const float e = odom_geom_absf(expected_path[i]);
        if (e > expected_ref) { expected_ref = e; }
    }
    if (expected_ref < ODOM_GEOM_REF_MIN_MM) { return alive; }

    float q_max = 0.0f;
    for (uint8_t i = 0u; i < ODOM_GEOM_WHEEL_N; i++) {
        if ((alive & (uint8_t)(1u << i)) == 0u) { continue; }
        const float e = odom_geom_absf(expected_path[i]);
        if (e < ODOM_GEOM_EXPECT_PATH_MIN_MM) { continue; }
        const float q = odom_geom_absf(actual_path[i]) / e;
        if (q > q_max) { q_max = q; }
    }
    if (q_max <= 0.0f) { return alive; }

    uint8_t mask = 0u;
    const float floor_q = ODOM_GEOM_MIN_RATIO * q_max;
    for (uint8_t i = 0u; i < ODOM_GEOM_WHEEL_N; i++) {
        if ((alive & (uint8_t)(1u << i)) == 0u) { continue; }
        const float e = odom_geom_absf(expected_path[i]);
        if (e >= ODOM_GEOM_EXPECT_PATH_MIN_MM) {
            const float q = odom_geom_absf(actual_path[i]) / e;
            if (q >= floor_q) { mask |= (uint8_t)(1u << i); }
        } else if (odom_geom_absf(actual_path[i]) <= ODOM_GEOM_EXPECT_ZERO_TOL_MM) {
            mask |= (uint8_t)(1u << i);
        }
    }
    return mask;
}

/**
 * @brief 命令形态感知的可信轮判据（纯函数）：按指令轮速形态归一化后再做一致性剔除。
 *
 * @deprecated 生产代码请使用 odom_geom_trust_mask_expected()：本函数把本段累计
 * 位移与当前一拍指令形态相除，命令形态改变时会误剔正常轮。
 *
 * 原理：q_i = |dist_i| / |expect_i|（指令形态归一化后的"时间尺度"），
 * 剔除 q_i < 0.8·max_q 的轮——四轮跟随时 q 一致，双轴混合（如 45° 斜行）
 * 不误剔慢速对；半读数轮 q 减半照常剔除。近零期望轮（|expect_i| < EPS）
 * 走"读数大才剔"分支。
 *
 * @param dist   四轮本段累计位移 mm（带符号），顺序 FL/FR/RL/RR
 * @param alive  存活位图
 * @param expect 四轮指令线速度形态（mm/s，未限幅；Chassis_GetLastWheelLin 产出）
 * @return 可信位图。
 * @note 纯 vx / 纯 vy / 纯 w 运动下 expect 各轮幅值相等，本判据与
 *       odom_geom_trust_mask 数值等价；expect 近零（静置/停车后收尾）或全零时
 *       自动退回幅值一致性判据。
 */
static inline uint8_t odom_geom_trust_mask_cmd(const float dist[ODOM_GEOM_WHEEL_N],
                                               uint8_t alive,
                                               const float expect[ODOM_GEOM_WHEEL_N])
{
    /* 段首绝对门槛：参照位移 < 20mm 时不做剔除（见 ODOM_GEOM_REF_MIN_MM） */
    float ref_disp = 0.0f;
    float max_e = 0.0f;
    for (uint8_t i = 0u; i < ODOM_GEOM_WHEEL_N; i++) {
        if ((alive & (uint8_t)(1u << i)) == 0u) { continue; }
        const float a = odom_geom_absf(dist[i]);
        if (a > ref_disp) { ref_disp = a; }
        const float e = odom_geom_absf(expect[i]);
        if (e > max_e) { max_e = e; }
    }
    if (max_e < ODOM_GEOM_EXPECT_EPS_MM_S) {
        return odom_geom_trust_mask(dist, alive);   /* 指令近零（静置）：退回幅值判据 */
    }
    if (ref_disp < ODOM_GEOM_REF_MIN_MM) { return alive; }

    /* 归一化参照：只在"非近零期望轮"里取 q 的最大值 */
    float q_max = 0.0f;
    for (uint8_t i = 0u; i < ODOM_GEOM_WHEEL_N; i++) {
        if ((alive & (uint8_t)(1u << i)) == 0u) { continue; }
        const float e = odom_geom_absf(expect[i]);
        if (e < ODOM_GEOM_EXPECT_EPS_MM_S) { continue; }
        const float q = odom_geom_absf(dist[i]) / e;
        if (q > q_max) { q_max = q; }
    }
    if (q_max <= 0.0f) { return alive; }   /* 全部轮位移为 0（异常组合）：不剔 */

    uint8_t mask = 0u;
    for (uint8_t i = 0u; i < ODOM_GEOM_WHEEL_N; i++) {
        if ((alive & (uint8_t)(1u << i)) == 0u) { continue; }
        const float e = odom_geom_absf(expect[i]);
        if (e >= ODOM_GEOM_EXPECT_EPS_MM_S) {
            if ((odom_geom_absf(dist[i]) / e) >= ODOM_GEOM_MIN_RATIO * q_max) {
                mask |= (uint8_t)(1u << i);
            }
        } else {
            /* 近零期望轮：理论位移≈0 ⇒ 读数小（正常）保留；读数大到 eps 量级阈值以上才剔
               （防 45° 斜行把 vx−vy≈0 的轮误剔 ⇒ 除数缺两轮时 d 会翻倍） */
            if (odom_geom_absf(dist[i]) < ODOM_GEOM_MIN_RATIO * q_max * ODOM_GEOM_EXPECT_EPS_MM_S) {
                mask |= (uint8_t)(1u << i);
            }
        }
    }
    return mask;
}

/**
 * @brief 只累加可信轮（与 odom_geom_trust_mask 配套使用）。
 * @param dist 四轮本段累计位移 mm（带符号），顺序 FL/FR/RL/RR
 * @param mask 可信位图（trust_mask 的输出）
 * @return 可信轮的带符号位移之和 mm。
 * @note 必须与"可信轮数"配对做除法：若分母用可信轮数而分子仍累加全部四轮，
 *       被剔除轮的残值会被均摊进结果导致高估。
 */
static inline float odom_geom_masked_sum(const float dist[ODOM_GEOM_WHEEL_N], uint8_t mask)
{
    float s = 0.0f;
    for (uint8_t i = 0u; i < ODOM_GEOM_WHEEL_N; i++) {
        if ((mask & (uint8_t)(1u << i)) != 0u) { s += dist[i]; }
    }
    return s;
}

/**
 * @brief 只对可信轮做带权求和（横向/转角的符号组合用；与 trust_mask 配套）。
 * @param dist 四轮本段累计位移 mm（带符号），顺序 FL/FR/RL/RR
 * @param w    每轮权重（横向 {-1,+1,+1,-1}；转角用 Chassis_GetWSign）
 * @param mask 可信位图
 * @return Σ dist[i]·w[i]（仅可信轮）
 */
static inline float odom_geom_masked_dot(const float dist[ODOM_GEOM_WHEEL_N],
                                         const float w[ODOM_GEOM_WHEEL_N], uint8_t mask)
{
    float s = 0.0f;
    for (uint8_t i = 0u; i < ODOM_GEOM_WHEEL_N; i++) {
        if ((mask & (uint8_t)(1u << i)) != 0u) { s += dist[i] * w[i]; }
    }
    return s;
}

#endif /* ODOM_GEOM_H */
