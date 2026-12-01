#include "odometry.h"
#include "chassis.h"
#include "x42.h"
#include "odom_geom.h"
#include "device_health.h"
#include "time_ms.h"   /* Odom_Capture 的真实采样时刻（与 Motion 同源 BSP tick） */
#include <string.h>      /* Odom_CaptureRaw 纯快照清零 */

#define ODOM_FULL_REV_COUNTS 65536.0f   /* 单圈计数（Emm 0x36：0-65535 = 0-360°） */
#define ODOM_WHEEL_N         4u
/* 横向投影系数（左前/右前/左后/右后 = -1/+1/+1/-1；与 chassis.c k_vy_sign 互逆）。 */
static const float s_lat_w[ODOM_WHEEL_N] = { -1.0f, 1.0f, 1.0f, -1.0f };

/* 每轮累计状态 */
static uint16_t s_last_pos[ODOM_WHEEL_N];    /* 上次单圈原始计数 */
static uint8_t  s_inited;                    /* 位图：各轮已取到基准值 */
static uint8_t  s_alive;                     /* 位图：本段内至少成功读到过一次回应的轮（=参与平均的轮数） */
static float    s_wheel_dist[ODOM_WHEEL_N];  /* 累计位移 mm（带符号，前进为正） */
static float    s_wheel_path[ODOM_WHEEL_N];  /* 累计轮端绝对路径 mm（只用于可信判据） */
/* 跨 Odom_Reset 的连续多圈积分状态（供场地位姿融合在长阻塞微调与缺轮恢复时不丢失/不折半圈） */
static uint16_t s_cont_pos[ODOM_WHEEL_N];
static uint8_t  s_cont_inited;
static float    s_total_wheel_mm[ODOM_WHEEL_N];

/* ---- 段账：增量积分、当批分类 ----
   每批（odom_produce，唯一采样点）按累计实际/期望路径分类一次可信掩码，
   只把本批增量按当批掩码累加进段账 s_seg_*。掩码切换只影响未来增量，
   不改写已入账历史，对掩码翻转天然连续。
   健康四轮同窗时增量积分等价于累计均值；三轮时采用固定缺轮逆解；
   本批没有增量数据的轮不进当批均值。 */
static float   s_seg_dist;   /* 段内累计前进距离 mm（可信轮增量均值和） */
static float   s_seg_lat;    /* 段内累计横向偏移 mm（lat_w 加权和均值，≥3 可信增量轮才入账） */
static float   s_seg_yaw;    /* 段内累计自转角 rad（原地转模型，≥3 可信增量轮才入账） */
static uint8_t s_trust;      /* 最近一批分类的可信位图（Odom_GetTrustedWheels 读缓存，
                                批内一致） */
static bool s_lateral_observed; /* 最近一批实际完成横向逆解；不以历史 alive 代替本批观测 */
static uint32_t s_prev_batch_ms = 0xFFFFFFFFu;   /* 上一批 done_ms（增量入账的批间窗；
                                                    0xFFFFFFFF=尚无上批；上电即哨兵，
                                                    Reset 同步重置——首批必为建基准批） */
#define ODOM_NO_PREV_BATCH 0xFFFFFFFFu

/* 每轮反馈健康：NoteRx/NoteError 由 odom_produce 在每轮 0x36 读回成败当刻调用，
   last_feedback_ms 是最近一次成功读回的真实时刻，consecutive_errors 是连续失败拍数。
   DeviceHealth_NoteError 内部的 >=3 次自动置 fault 不参与本层判停——判停边界
   在 motion.c 的时间新鲜度门（时间为主、连续次数仅进诊断打印），两处职责不混。 */
static DeviceHealth_t s_wh[ODOM_WHEEL_N];

/* 本段 0x36 读回结果的分类计数（诊断；Odom_Reset 清零）。
   用途：区分"不应答（TIMEOUT）"与"应答但对不上（MISMATCH/BAD_CRC）"——
   前者查线束/供电/收发器，后者查帧格式/地址/总线竞争。 */
static uint16_t s_rd_ok[ODOM_WHEEL_N];
static uint16_t s_rd_to[ODOM_WHEEL_N];   /* MOTOR_BUS_TIMEOUT：没等到应答 */
static uint16_t s_rd_mm[ODOM_WHEEL_N];   /* MOTOR_BUS_MISMATCH（帧结构/地址/回环不符）；INVALID/BUSY 同桶 */
static uint16_t s_rd_cr[ODOM_WHEEL_N];   /* MOTOR_BUS_BAD_CRC：收到帧但校验不过 ⇒ 信号质量/接触 */

/* 本段"第一个非超时失败"的原始字节（每轮一份）。
   必须在出错当刻抓：MotorBus 的 last-rx 缓冲区会被后续好帧覆盖。
   用途：定性 MISMATCH/BAD_CRC 是回环、抢答还是脏帧。 */
#define ODOM_FAIL_RX_MAX 12u
static uint8_t s_fail_rx[ODOM_WHEEL_N][ODOM_FAIL_RX_MAX];
static uint8_t s_fail_rx_n[ODOM_WHEEL_N];   /* 0 = 本段未记录 */

static uint8_t Odom_TrustMask(void)
{
    /* 生产判据比较同一段内的两种路径长度：
       · s_wheel_path = 编码器实际绝对增量；
       · expected = 已下发 twist 按持续时间积分的期望绝对路径。
       不能把历史累计 s_wheel_dist 除以当前一拍轮速形态，否则切到斜行或横向修正时
       会误剔正常轮。
       本函数只在 odom_produce 的批末调用一次：调用会顺带把 chassis.c 的期望路径
       积分器结算到当前时刻；消费者（GetDistance 等）读 s_trust 缓存。 */
    float expected[ODOM_WHEEL_N];
    Chassis_GetExpectedWheelDistance(expected);
    return odom_geom_trust_mask_expected(s_wheel_path, expected, s_alive);
}

uint8_t Odom_GetAliveWheels(void)
{
    uint8_t n = 0u;
    for (uint8_t i = 0u; i < ODOM_WHEEL_N; i++) {
        if ((s_alive & (uint8_t)(1u << i)) != 0u) { n++; }
    }
    return n;
}

uint8_t Odom_GetTrustedWheels(void)
{
    /* 最近一批分类的缓存值（批内一致）；首批之前 s_trust=0 返回 0。 */
    return odom_geom_count(s_trust);
}

bool Odom_HasLateralObservation(void)
{
    return s_lateral_observed;
}

/* ---- 轮反馈新鲜度（接口契约见 odometry.h）---- */
uint8_t Odom_GetBaselinedMask(void)
{
    return s_inited;
}

uint32_t Odom_WheelLastOkAgeMs(uint8_t idx, uint32_t now_ms)
{
    if (idx >= ODOM_WHEEL_N) { return ODOM_AGE_NEVER; }
    if (s_wh[idx].online == 0u) { return ODOM_AGE_NEVER; }   /* Odom_Reset 后从未成功读回 */
    /* 无符号差：单次 tick 回绕安全（与 motion_geom.h 同源时基一致） */
    return now_ms - s_wh[idx].last_feedback_ms;
}

uint16_t Odom_GetConsecFail(uint8_t idx)
{
    return (idx < ODOM_WHEEL_N) ? s_wh[idx].consecutive_errors : 0u;
}

void Odom_GetFailRx(uint8_t idx, uint8_t *out, uint8_t *len)
{
    if (idx >= ODOM_WHEEL_N) { return; }
    const uint8_t n = s_fail_rx_n[idx];
    if (out != 0) { for (uint8_t i = 0u; i < n; i++) { out[i] = s_fail_rx[idx][i]; } }
    if (len != 0) { *len = n; }
}

void Odom_GetReadStats(uint8_t idx, uint16_t *ok, uint16_t *timeout, uint16_t *mismatch,
                       uint16_t *bad_crc)
{
    if (idx >= ODOM_WHEEL_N) { return; }
    if (ok != 0)       { *ok = s_rd_ok[idx]; }
    if (timeout != 0)  { *timeout = s_rd_to[idx]; }
    if (mismatch != 0) { *mismatch = s_rd_mm[idx]; }
    if (bad_crc != 0)  { *bad_crc = s_rd_cr[idx]; }
}

void Odom_Reset(void)
{
    s_inited = 0;
    s_alive  = 0;
    s_seg_dist = 0.0f;
    s_seg_lat  = 0.0f;
    s_seg_yaw  = 0.0f;
    s_trust    = 0u;
    s_lateral_observed = false;
    s_prev_batch_ms = ODOM_NO_PREV_BATCH;
    for (uint8_t i = 0; i < ODOM_WHEEL_N; i++) {
        s_wheel_dist[i] = 0.0f;
        s_wheel_path[i] = 0.0f;
        s_rd_ok[i] = 0u;
        s_rd_to[i] = 0u;
        s_rd_mm[i] = 0u;
        s_rd_cr[i] = 0u;
        s_fail_rx_n[i] = 0u;
        DeviceHealth_Init(&s_wh[i]);   /* 健康态一并清零 ⇒ age 回 ODOM_AGE_NEVER（从未读回） */
    }
    Chassis_ResetExpectedWheelDistance();
    /* 段账/段基准清零；批代次与批原文不清——
     * 消费者（NavPose 旁路）的全局连续性不依赖段账。 */
}

/* ---- 批快照账（唯一 producer 落账；消费者只读）---- */
static struct {
    OdomRawCapture_t batch;      /* 最近一批原文（generation 严格单调非零） */
    uint32_t cycle_ms;           /* 本批所属逻辑拍（BSP 毫秒）；0=从未采集 */
} s_snap;
#define ODOM_NO_BATCH 0u

/* 四轮读回 + 累计的唯一实现（唯一采样 producer）：
   cap == NULL = 只落批快照与段账（Odom_Update/Odom_ProduceBatch 路径）；
   cap != NULL = 额外填充停稳采集视图（Odom_Capture 强制新批路径）。
   每次执行都是一次真实 4 轮采集：批代次++、批原文/戳/健康计数在此落账；
   批末用当批判据分类一次可信掩码（s_trust），并将本批增量按当批掩码入账段账
   s_seg_*——消费者只读缓存，掩码切换不改写历史。 */
static uint8_t odom_produce(OdomCapture_t *cap)
{
    /* 每圈弧长：2πR / 65536 counts（R 来自 chassis.h 实测标定值） */
    const float k_mm_per_count = (2.0f * 3.14159265f * CHASSIS_WHEEL_RADIUS_MM)
                                 / ODOM_FULL_REV_COUNTS;
    float  step_buf[ODOM_WHEEL_N];           /* 本批各轮增量 mm（仅 stepped 位有效） */
    uint8_t stepped = 0u;                    /* 本批真正产生增量数据的轮（读回成功且已有基准） */
    const uint8_t prev_inited = s_inited;    /* 基准在本批才建立的轮：本批无位移观测 */
    /* 各轮**上一次**成功读回时刻（本批读循环会经 NoteRx 覆盖，先快照）。
       与该轮本批 sample_ms 之差 = 本批增量覆盖的时间窗（恢复轮窗更长）。 */
    uint32_t prev_ok_ms[ODOM_WHEEL_N];
    for (uint8_t i = 0u; i < ODOM_WHEEL_N; i++) {
        prev_ok_ms[i] = (s_wh[i].online != 0u) ? s_wh[i].last_feedback_ms : 0u;
        step_buf[i] = 0.0f;
    }

    if (cap != (OdomCapture_t *)0) {
        cap->ok_mask = 0u;
        cap->done_ms = 0u;
        cap->started_ms = 0u;
        cap->sample_generation = 0u;
        for (uint8_t i = 0u; i < ODOM_WHEEL_N; i++) {
            cap->pos_mm[i] = 0.0f;
            cap->sample_ms[i] = 0u;
        }
    }
    s_snap.batch.sample_generation++;          /* 严格单调非零（Odom_Reset 不清） */
    s_snap.batch.started_ms = BSP_Time_GetMs();
    s_snap.batch.ok_mask = 0u;
    s_snap.batch.done_ms = 0u;
    for (uint8_t i = 0u; i < ODOM_WHEEL_N; i++) {
        s_snap.batch.raw_counts[i] = 0u;
        s_snap.batch.sample_ms[i] = 0u;
    }

    for (uint8_t i = 0; i < ODOM_WHEEL_N; i++) {
        uint16_t raw = 0;
        const MotorBusStatus_t st = X42_ReadPositionRaw(Chassis_GetWheelAddr(i), &raw);
        if (st != MOTOR_BUS_OK) {
            if (st == MOTOR_BUS_TIMEOUT)      { s_rd_to[i]++; }
            else if (st == MOTOR_BUS_BAD_CRC) { s_rd_cr[i]++; }
            else                              { s_rd_mm[i]++; }
            if (st != MOTOR_BUS_TIMEOUT && s_fail_rx_n[i] == 0u) {
                uint8_t rb[ODOM_FAIL_RX_MAX];
                const uint16_t n = MotorBus_GetLastRx(rb, (uint16_t)ODOM_FAIL_RX_MAX);
                s_fail_rx_n[i] = (uint8_t)n;
                for (uint16_t j = 0u; j < n; j++) { s_fail_rx[i][j] = rb[j]; }
            }
            DeviceHealth_NoteError(&s_wh[i]);   /* 连续失败拍数 +1（成功即清零） */
            continue;   /* 单轮读失败：本批无该轮增量（不进当批均值）；cap 该轮 ok 位保持 0 */
        }
        s_rd_ok[i]++;
        s_alive |= (uint8_t)(1u << i);   /* 读到回应即计入除数（首次建基准也算） */
        DeviceHealth_NoteRx(&s_wh[i]);   /* 成功当刻盖时间戳：时间新鲜度的记录点 */

        if ((s_cont_inited & (1u << i)) == 0u) {
            s_cont_pos[i] = raw;
            s_cont_inited |= (uint8_t)(1u << i);
        } else {
            int32_t cd = (int32_t)raw - (int32_t)s_cont_pos[i];
            if (cd > 32768)       { cd -= 65536; }
            else if (cd < -32768) { cd += 65536; }
            s_cont_pos[i] = raw;
            s_total_wheel_mm[i] += (float)cd * (float)Chassis_GetWheelDirSign(i) * k_mm_per_count;
        }

        if ((prev_inited & (1u << i)) == 0u) {
            s_last_pos[i] = raw;             /* 首次读数作基准，不计位移 */
            s_inited |= (uint8_t)(1u << i);
        } else {
            /* 跨圈判据：|delta| > 半圈视为反向跨越（50ms 周期内实际 <0.13 圈） */
            int32_t delta = (int32_t)raw - (int32_t)s_last_pos[i];
            if (delta > 32768)       { delta -= 65536; }
            else if (delta < -32768) { delta += 65536; }
            s_last_pos[i] = raw;

            /* dir=1 的轮前进时电机自身反转（位置递减），乘方向符号统一为"前进为正" */
            const float step_mm = (float)delta * (float)Chassis_GetWheelDirSign(i) * k_mm_per_count;
            s_wheel_dist[i] += step_mm;
            s_wheel_path[i] += odom_geom_absf(step_mm);
            step_buf[i] = step_mm;
            stepped |= (uint8_t)(1u << i);
        }

        if (cap != (OdomCapture_t *)0) {
            cap->ok_mask |= (uint8_t)(1u << i);
            cap->pos_mm[i] = s_wheel_dist[i];        /* 本拍读回成功后的真实累计值 */
            cap->sample_ms[i] = BSP_Time_GetMs();    /* 本轮的**真实采样时刻** */
        }
        s_snap.batch.ok_mask |= (uint8_t)(1u << i);
        s_snap.batch.raw_counts[i] = raw;                 /* 本批单圈原始计数（成功当刻） */
        s_snap.batch.sample_ms[i] = BSP_Time_GetMs();
    }

    s_snap.batch.done_ms = BSP_Time_GetMs();

    /* ---- 段账入账：当批一次分类，本批增量按当批掩码 + 各自时间窗加权入账 ----
       · inc_mask = 本批有增量数据的轮 ∩ 当批可信轮。本批没读到或刚建基准的轮
         没有位移观测，不进当批均值。
       · 时间窗加权：各轮增量的覆盖窗 span_i = 该轮本批采样时刻 - 该轮上次成功
         读回时刻；批间窗 dt = 本批 done_ms - 上批 done_ms。入账分量 =
         inc_i * (dt / span_i)（该轮在覆盖窗内的均速 * 本批窗长）：
           - 健康批 span_i == dt，权重 1；
           - 失联一拍后恢复轮 span = 2dt，权重 0.5，追赶增量只归因本批窗
             （盲窗位移已由其余三轮入账，避免重复计）；
           - 三轮全盲单轮恢复时按该轮历史均速续推。
       · 可信增量轮 >=3：四轮用正交投影，三轮按缺轮的固定逆解求 vx/vy/ω；
         三轮不能直接 sum/n，否则纯前进也会残留 ±vx/3 的假横向量。
       · 可信增量轮 ==2（对角对）：均值 = vx±vy，平移两轴不可分辨，lat/yaw
         停止入账；距离仍以对角均值推进作为直行进度估计（混有横向分量，不作横移进度）。
         LATERAL 读独立 lat 段账，持续盲超过 NP_TIMEOUT_MS(2s) 由 NPSTALL 报卡滞。
       · <=1 轮：不入账 lat/yaw；距离仅作单轮进度估计，不作三轴位姿。
       · 全盲批不推进已结算窗终点，避免恢复时 dt/span 裁掉未入账盲窗；
         主动被可信判据拒绝的批次仍结窗，不把已拒绝的历史重新灌回。 */
    {
        s_trust = Odom_TrustMask();   /* 批末结算期望积分器并分类一次（唯一调用点） */
        s_lateral_observed = false;
        const uint8_t inc_mask = (uint8_t)(stepped & s_trust);
        const uint8_t n_inc = odom_geom_count(inc_mask);
        if ((s_prev_batch_ms != ODOM_NO_PREV_BATCH) && (n_inc > 0u)) {
            /* 批间窗：无符号差回绕安全；首排批（Reset 后）必为建基准批
               （stepped=0）⇒ 不会以未定义 dt 入账。dt=0（同毫秒连批）⇒ 本批
               窗长 0，增量不归属任何窗 ⇒ 贡献 0，下批照常。 */
            const uint32_t dt_ms = s_snap.batch.done_ms - s_prev_batch_ms;
            if (dt_ms > 0u) {
                const float dt_s = (float)dt_ms;
                float sum_d = 0.0f;
                float sum_lat = 0.0f;
                float sum_yaw = 0.0f;
                float wheel_step[ODOM_WHEEL_N] = {0.0f};
                const float arm = CHASSIS_HALF_TRACK_MM + CHASSIS_HALF_WHEELBASE_MM;
                for (uint8_t i = 0u; i < ODOM_WHEEL_N; i++) {
                    if ((inc_mask & (uint8_t)(1u << i)) == 0u) { continue; }
                    /* span 至少 1ms：同毫秒连批的增量近似 0，不除零 */
                    const uint32_t span_ms = (uint32_t)(s_snap.batch.sample_ms[i] - prev_ok_ms[i]);
                    const float w = dt_s / (float)((span_ms > 0u) ? span_ms : 1u);
                    wheel_step[i] = step_buf[i] * w;
                    sum_d   += wheel_step[i];
                    sum_lat += wheel_step[i] * s_lat_w[i];
                    sum_yaw += wheel_step[i] * (float)Chassis_GetWSign(i);
                }
                if (n_inc == 3u) {
                    /* 固定麦轮矩阵：FL=x-y-z, FR=x+y+z, RL=x+y-z, RR=x-y+z。
                       其约束 FL+FR=RL+RR 重建缺失的代数分量，再按四轮逆解。
                       这里只用于逆解，不回填 raw/健康/可信位图，不能冒充读回。 */
                    if ((inc_mask & 0x01u) == 0u) {
                        wheel_step[0] = wheel_step[2] + wheel_step[3] - wheel_step[1];
                    } else if ((inc_mask & 0x02u) == 0u) {
                        wheel_step[1] = wheel_step[2] + wheel_step[3] - wheel_step[0];
                    } else if ((inc_mask & 0x04u) == 0u) {
                        wheel_step[2] = wheel_step[0] + wheel_step[1] - wheel_step[3];
                    } else {
                        wheel_step[3] = wheel_step[0] + wheel_step[1] - wheel_step[2];
                    }
                    sum_d = sum_lat = sum_yaw = 0.0f;
                    for (uint8_t i = 0u; i < ODOM_WHEEL_N; i++) {
                        sum_d += wheel_step[i];
                        sum_lat += wheel_step[i] * s_lat_w[i];
                        sum_yaw += wheel_step[i] * (float)Chassis_GetWSign(i);
                    }
                }
                if (n_inc >= 3u) {
                    s_seg_dist += sum_d / (float)ODOM_WHEEL_N;
                    s_seg_lat += sum_lat / (float)ODOM_WHEEL_N;
                    s_seg_yaw += (sum_yaw / (float)ODOM_WHEEL_N) / arm;
                    s_lateral_observed = true;
                } else {
                    s_seg_dist += sum_d / (float)n_inc;
                }
            }
        }
        if (s_snap.batch.ok_mask != 0u || s_prev_batch_ms == ODOM_NO_PREV_BATCH) {
            s_prev_batch_ms = s_snap.batch.done_ms;
        }
    }

    if (cap != (OdomCapture_t *)0) {
        cap->started_ms = s_snap.batch.started_ms;
        cap->done_ms = s_snap.batch.done_ms;
        cap->sample_generation = s_snap.batch.sample_generation;
        return cap->ok_mask;
    }
    return s_snap.batch.ok_mask;
}

void Odom_Update(void)
{
    (void)Odom_ProduceBatch();
}

bool Odom_ProduceBatch(void)
{
    const uint32_t now = BSP_Time_GetMs();
    if (s_snap.cycle_ms != ODOM_NO_BATCH && s_snap.cycle_ms == now) {
        return false;            /* 同一逻辑拍已有批：复用，不重复读/不重复积分 */
    }
    odom_produce((OdomCapture_t *)0);
    s_snap.cycle_ms = now;       /* producer 完成时刻归拍（批 done_ms≥now） */
    return true;
}

uint8_t Odom_CaptureRaw(OdomRawCapture_t *out)
{
    if (out == (OdomRawCapture_t *)0) { return 0u; }
    if (s_snap.cycle_ms == ODOM_NO_BATCH) {
        memset(out, 0, sizeof(*out));
        return 0u;               /* 从未采集：纯快照不触发总线 */
    }
    *out = s_snap.batch;
    return out->ok_mask;
}

bool Odom_GetTotalWheelMm(float out[4], uint32_t *gen_out)
{
    if (out == (float *)0 || s_snap.cycle_ms == ODOM_NO_BATCH || s_cont_inited != 0x0Fu) {
        return false;
    }
    for (uint8_t i = 0u; i < ODOM_WHEEL_N; i++) {
        out[i] = s_total_wheel_mm[i];
    }
    if (gen_out != (uint32_t *)0) { *gen_out = s_snap.batch.sample_generation; }
    return true;
}

uint32_t Odom_BatchGeneration(void)
{
    return (s_snap.cycle_ms == ODOM_NO_BATCH) ? 0u : s_snap.batch.sample_generation;
}

uint8_t Odom_Capture(OdomCapture_t *out)
{
    if (out == (OdomCapture_t *)0) { return 0u; }
    /* 停稳参考/评估：窗口两端必须不同真实 generation ⇒ 强制新批
     * （不受同拍复用约束；每次调用=一次真实 4 轮采集）。 */
    odom_produce(out);
    s_snap.cycle_ms = BSP_Time_GetMs();
    return out->ok_mask;
}

/* 跨圈归约+轮方向+每count弧长：与 odom_produce 公式逐字同源。
   恰为 ±32768 的不可判定差在此照旧归约为自身量纲；"±半圈不可判定"的拒判
   责任在调用方（nav_pose_source 撤资格），本函数不吞判据。 */
float Odom_RawDeltaMm(uint8_t idx, int32_t delta_counts)
{
    if (idx >= ODOM_WHEEL_N) { return 0.0f; }
    const float k_mm_per_count = (2.0f * 3.14159265f * CHASSIS_WHEEL_RADIUS_MM)
                                 / ODOM_FULL_REV_COUNTS;
    int32_t delta = delta_counts;
    if (delta > 32768)       { delta -= 65536; }
    else if (delta < -32768) { delta += 65536; }
    return (float)delta * (float)Chassis_GetWheelDirSign(idx) * k_mm_per_count;
}

float Odom_GetDistance(void)
{
    /* 段账已在 odom_produce 批末增量入账（当批掩码只作用于当批增量），
       本函数 O(1) 纯读。 */
    return s_seg_dist;
}

float Odom_GetWheelDistance(uint8_t idx)
{
    return (idx < ODOM_WHEEL_N) ? s_wheel_dist[idx] : 0.0f;
}

/* ---- 原始（不经可信掩码）口径：仅供斜行 MOVE 使用 ----
   短斜行段全程处于速度斜坡瞬态，四轮实际位移比例偏离指令比例，按指令形态/幅值
   的掩码会把其中一对轮判为离群导致进度失真。MOVE 改用存活轮原始运动学（本函数），
   配合读成功率守卫（见 motion.c Motion_Move）；纯轴段仍走可信掩码路径。 */
float Odom_GetDistanceRaw(void)
{
    float sum = 0.0f;
    uint8_t n = 0u;
    for (uint8_t i = 0; i < ODOM_WHEEL_N; i++) {
        if ((s_alive & (uint8_t)(1u << i)) != 0u) { sum += s_wheel_dist[i]; n++; }
    }
    return (n > 0u) ? (sum / n) : 0.0f;
}

float Odom_GetLateralRaw(void)
{
    float sum = 0.0f;
    uint8_t n = 0u;
    for (uint8_t i = 0; i < ODOM_WHEEL_N; i++) {
        if ((s_alive & (uint8_t)(1u << i)) != 0u) { sum += s_wheel_dist[i] * s_lat_w[i]; n++; }
    }
    return (n > 0u) ? (sum / n) : 0.0f;
}

float Odom_GetLateral(void)
{
    /* 麦轮正解横向分量：vy = (-s_FL + s_FR + s_RL - s_RR) / 参与轮数
       （与逆解 k_vy_sign {-1,+1,+1,-1} 互逆；旋转项在组合中抵消）
       注：纯滚轮打滑（轴不转、滚轮滚动）编码器不可见，估计含此盲区。
       段账增量入账，只统计可信增量轮 >=3 的批次（任取 3 行满秩，vy 可分辨）；
       对角双轮批次的均值 = vx±vy，不是横向观测，不入账。
       消费侧：直行横修环另以 Odom_HasLateralObservation() 判本批观测（motion.c），
       LATERAL 段进度在 >=3 轮批次照常推进，持续盲由 NPSTALL 兜底。 */
    return s_seg_lat;
}

float Odom_GetYawChange(void)
{
    /* 原地自转模型：每轮弧长 s_i = w_sign_i · (a+b) · Δθ
       （逆解 k_w_sign：+ω 时 FL/RL 反滚、FR/RR 正滚），按参与轮数平均抗打滑。
       与 GetLateral 同规则，仅可信增量轮 >=3 的批次入账（诊断消费，
       真值源是 HWT 航向，本量只作轮侧对照）。 */
    return s_seg_yaw;
}
