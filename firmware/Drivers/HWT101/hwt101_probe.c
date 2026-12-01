/**
 * @file    hwt101_probe.c
 * @brief   HWT101 帧型/帧长直方图、旁路帧诊断捕获与角速度定标实现（ISR 安全）。
 */
#include "hwt101_probe.h"

void HwtProbe_Init(HwtProbe_t *p)
{
    if (p == 0) { return; }
    for (uint8_t i = 0u; i < HWT_PROBE_SLOTS; i++) {
        p->slot[i].type    = 0u;
        p->slot[i].count   = 0u;
        p->slot[i].min_len = 0u;
        p->slot[i].max_len = 0u;
    }
    p->n            = 0u;
    p->dropped      = 0u;
    p->last_hdr     = 0u;
    p->pending_type = 0u;
    p->has_pending  = 0u;
}

void HwtProbe_OnHeader(HwtProbe_t *p, uint32_t byte_idx)
{
    if (p == 0) { return; }
    /* 只有"上一个帧头后面真的跟过一个帧型字节"才构成一条可测的帧。
       连续两个 0x55（0x55 出现在帧体内/噪声）不提交，避免造出 1~2 字节的伪帧长。 */
    if (p->has_pending != 0u) {
        (void)HwtProbe_Record(p, p->pending_type, byte_idx - p->last_hdr);
        p->has_pending = 0u;
    }
    p->last_hdr = byte_idx;
}

void HwtProbe_OnTypeByte(HwtProbe_t *p, uint8_t type)
{
    if (p == 0) { return; }
    p->pending_type = type;
    p->has_pending  = 1u;
}

uint8_t HwtProbe_Record(HwtProbe_t *p, uint8_t type, uint32_t len_bytes)
{
    if (p == 0) { return 0u; }
    /* 低于下界表示连续 0x55 或假同步，非完整帧，不记账（仅针对帧同步状态机，非协议字段取值限制）。 */
    if (len_bytes < (uint32_t)HWT_PROBE_MIN_GAP_B) { return 0u; }

    const uint16_t len = (len_bytes > (uint32_t)HWT_PROBE_LEN_SAT)
                             ? (uint16_t)HWT_PROBE_LEN_SAT
                             : (uint16_t)len_bytes;

    for (uint8_t i = 0u; i < p->n; i++) {
        if (p->slot[i].type == type) {
            p->slot[i].count++;
            if (len < p->slot[i].min_len) { p->slot[i].min_len = len; }
            if (len > p->slot[i].max_len) { p->slot[i].max_len = len; }
            return 1u;
        }
    }

    if (p->n < HWT_PROBE_SLOTS) {
        p->slot[p->n].type    = type;
        p->slot[p->n].count   = 1u;
        p->slot[p->n].min_len = len;
        p->slot[p->n].max_len = len;
        p->n++;
        return 1u;
    }

    /* 槽满：只丢这一条新帧型的观测，已有槽一律不动（污染了就分不清是哪一发弄脏的）。 */
    p->dropped++;
    return 2u;
}

/* ---------------- 0x52 旁路帧捕获 ---------------- */

uint8_t HwtAlt_Wants(uint8_t type)
{
    /* 只认实测到的那一种；角度型（0x53/0x61）走到这里必然返回 0 ⇒ 不可能被抢。 */
    return (type == (uint8_t)HWT_ALT_TYPE) ? 1u : 0u;
}

void HwtAlt_Init(HwtAlt_t *c, uint8_t type)
{
    if (c == 0) { return; }
    c->type  = type;
    c->count = 0u;
    for (uint8_t i = 0u; i < 3u; i++) {
        c->last[i] = 0;
        c->mn[i]   = 0;
        c->mx[i]   = 0;
    }
}

uint8_t HwtAlt_OnFrame(HwtAlt_t *c, const uint8_t *f)
{
    if (c == 0 || f == 0) { return 0u; }

    /* 与角度路径一致的校验和门控：校验失败整帧丢弃，避免单帧错包永久污染极值统计。 */
    uint8_t sum = 0u;
    for (uint8_t i = 0u; i < 10u; i++) { sum += f[i]; }
    if (sum != f[10]) { return 0u; }

    int16_t v[3];
    v[0] = HwtProbe_I16LE(f, 2u);
    v[1] = HwtProbe_I16LE(f, 4u);
    v[2] = HwtProbe_I16LE(f, 6u);

    for (uint8_t i = 0u; i < 3u; i++) {
        c->last[i] = v[i];
        if (c->count == 0u) {
            c->mn[i] = v[i];          /* 首帧：min/max 都从实测值起步，不按 0 锚 */
            c->mx[i] = v[i];
        } else {
            if (v[i] < c->mn[i]) { c->mn[i] = v[i]; }   /* 有符号比较 */
            if (v[i] > c->mx[i]) { c->mx[i] = v[i]; }
        }
    }
    c->count++;
    return 1u;
}

/* ---------------- 整帧原文 + 逐字节极值 ---------------- */

void HwtRaw_Init(HwtRaw_t *c, uint8_t type)
{
    if (c == 0) { return; }
    c->type  = type;
    c->count = 0u;
    for (uint8_t i = 0u; i < HWT_RAW_LEN; i++) {
        c->raw[i]  = 0u;
        c->bmin[i] = 0u;
        c->bmax[i] = 0u;
    }
}

uint8_t HwtRaw_OnFrame(HwtRaw_t *c, const uint8_t *f)
{
    if (c == 0 || f == 0) { return 0u; }

    uint8_t sum = 0u;
    for (uint8_t i = 0u; i < 10u; i++) { sum += f[i]; }
    if (sum != f[10]) { return 0u; }          /* 与旁路同款：宁可丢一帧，不可信一帧 */

    for (uint8_t i = 0u; i < HWT_RAW_LEN; i++) {
        const uint8_t v = f[i];
        c->raw[i] = v;
        if (c->count == 0u) {
            c->bmin[i] = v;                    /* 首帧按实测锚，不按 0 锚 */
            c->bmax[i] = v;
        } else {
            if (v < c->bmin[i]) { c->bmin[i] = v; }
            if (v > c->bmax[i]) { c->bmax[i] = v; }
        }
    }
    c->count++;
    return 1u;
}

/* ---------------- (角度, 速率) 成对环形缓冲 ---------------- */

void HwtRing_Init(HwtRing_t *r)
{
    if (r == 0) { return; }
    for (uint8_t i = 0u; i < HWT_RING_N; i++) {
        r->s[i].yaw_raw = 0;
        r->s[i].a       = 0;
        r->s[i].b       = 0;
    }
    r->head   = 0u;
    r->filled = 0u;
    r->armed  = 0u;
    r->full   = 0u;
    r->pairs  = 0u;
    r->since  = 0u;
}

uint8_t HwtRing_OnPair(HwtRing_t *r, int16_t yaw_raw, int16_t a, int16_t b)
{
    if (r == 0) { return 0u; }
    r->pairs++;                       /* 帧率统计不受触发影响 */
    if (r->full != 0u) { return 0u; } /* 冻结：保住已抓到的那次运动 */

    const int16_t aa = (a < 0) ? (int16_t)-a : a;
    const int16_t bb = (b < 0) ? (int16_t)-b : b;

    if (r->armed == 0u) {
        if (aa <= (int16_t)HWT_RING_TRIG_DB && bb <= (int16_t)HWT_RING_TRIG_DB) { return 0u; }
        r->armed = 1u;                /* 触发条当场存入 ⇒ 窗口起点就是运动起点 */
        r->since = 0u;
    } else {
        r->since++;
        if ((r->since % (uint32_t)HWT_RING_DECIM) != ((uint32_t)HWT_RING_DECIM - 1u)) {
            return 0u;                /* 抽样本：每 DECIM 对存 1 条 */
        }
    }

    r->s[r->head].yaw_raw = yaw_raw;
    r->s[r->head].a       = a;
    r->s[r->head].b       = b;
    r->head++;
    if (r->head >= HWT_RING_N) { r->head = 0u; }
    if (r->filled < HWT_RING_N) { r->filled++; }
    if (r->filled == HWT_RING_N) { r->full = 1u; }
    return 1u;
}

int16_t HwtProbe_I16LE(const uint8_t *f, uint8_t off)
{
    /* 低字节在前（小端 int16），与角度帧 yaw 字节序一致 */
    return (int16_t)(((uint16_t)f[off + 1u] << 8) | (uint16_t)f[off]);
}

/* ============ 角速度通道（不受 GC1_IMU_PROBE 裁剪，见头文件说明）=========== */

float HwtProbe_OmegaDps(int16_t field, float yaw_sign, float yaw_scale)
{
    /* 三个因子相乘，不加额外的负号、死区或限幅：
       · 符号完全由 yaw_sign 承担（翻面安装只需改 HWT_YAW_SIGN 一处）；
       · 死区会把小幅真实角速度置零，影响小误差处的阻尼作用；
       · 限幅属于控制律职责（motion.c 已按 w_max 限幅），不属于定标。
       int16 -> float 精确（2^15 < 2^24 有效位），乘积量级 <= 2000，无舍入隐患。 */
    return yaw_sign * yaw_scale * (float)field * HWT_OMEGA_LSB_DPS;
}

float HwtProbe_OmegaGuard(float omega_dps, uint32_t age_ms, uint32_t max_age_ms)
{
    /* 无符号差保证 tick 回绕安全。不要改成 `if (now > last)`，
       否则在 49.7 天回绕点后会恒判为新鲜而使门控失效。 */
    if (age_ms <= max_age_ms) { return omega_dps; }
    return 0.0f;
}
