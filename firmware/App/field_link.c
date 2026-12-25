/**
 * @file field_link.c
 * @brief A_FIELD_LIGHT 极简无锁 4 帧串口协议实现（SOF 0xAA 0x55 + CRC16）
 */
#include "field_link.h"
#include "jetson_link_uart.h"
#include <string.h>

#if defined(__arm__) || defined(__thumb__)
#include "stm32f4xx.h"
#define FL_LOCK()   uint32_t _pm = __get_PRIMASK(); __disable_irq()
#define FL_UNLOCK() __set_PRIMASK(_pm)
#else
#define FL_LOCK()   ((void)0)
#define FL_UNLOCK() ((void)0)
#endif

typedef enum {
    FL_RX_SOF0 = 0,
    FL_RX_SOF1,
    FL_RX_TYPE,
    FL_RX_LEN,
    FL_RX_PAYLOAD,
    FL_RX_CRC0,
    FL_RX_CRC1,
} FlRxState_t;

/* 解析状态（仅 JetsonLinkTask 单任务访问，无需加锁） */
static FlRxState_t s_rx_st;
static uint8_t     s_rx_buf[2u + FL_MAX_PAYLOAD]; /* [0]=type, [1]=len, [2..]=payload */
static uint8_t     s_rx_len;
static uint8_t     s_rx_idx;
static uint8_t     s_rx_crc0;

/* 跨任务邮箱（X42Task ↔ JetsonLinkTask，仅极短关中断拷贝） */
static FieldNavWaypoints_t s_wp;
static FieldNavPoseGoal_t  s_pg_pub;
static volatile uint8_t    s_pg_valid;
static FieldVisionObs_t    s_vis;
static volatile uint8_t    s_start_pending;
static volatile uint8_t    s_start_side;

static volatile uint8_t    s_want_vmode;
static volatile uint8_t    s_want_tcls;
static volatile uint8_t    s_want_prof;
static volatile uint8_t    s_tx_dirty;

static FieldLinkStats_t    s_stats;

static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint16_t get_le16u(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t get_le16s(const uint8_t *p)
{
    return (int16_t)get_le16u(p);
}

void FieldLink_Init(void)
{
    FL_LOCK();
    s_rx_st = FL_RX_SOF0;
    s_rx_len = 0u;
    s_rx_idx = 0u;
    memset(&s_wp, 0, sizeof(s_wp));
    memset(&s_pg_pub, 0, sizeof(s_pg_pub));
    memset(&s_vis, 0, sizeof(s_vis));
    memset(&s_stats, 0, sizeof(s_stats));
    s_pg_valid      = 0u;
    s_start_pending = 0u;
    s_start_side    = 1u;
    s_want_vmode    = 0u;
    s_want_tcls     = 0u;
    s_want_prof     = 0u;
    s_tx_dirty      = 1u;
    FL_UNLOCK();
}

static void handle_frame(uint8_t msg_type, const uint8_t *pl, uint8_t len, uint32_t now_ms)
{
    s_stats.rx_ok++;
    s_stats.last_rx_ms = now_ms;

    if (msg_type == FL_MSG_VISION_OBS &&
        (len == FL_VISION_OBS_PAYLOAD_LEN || len == FL_VISION_OBS_V2_PAYLOAD_LEN)) {
        FieldVisionObs_t v;
        v.cam_ok         = pl[0];
        v.found          = pl[1];
        v.detected_class = pl[2];
        v.align_stage    = pl[3];
        v.dx_px          = get_le16s(&pl[4]);
        v.dy_px          = get_le16s(&pl[6]);
        v.confidence     = get_le16u(&pl[8]);
        v.frame_age_ms   = get_le16u(&pl[10]);
        v.ring_pitch_px  = (len >= FL_VISION_OBS_V2_PAYLOAD_LEN) ? get_le16u(&pl[12]) : 0u;
        v.rx_tick_ms     = now_ms;
        v.valid          = true;
        FL_LOCK();
        s_vis          = v;
        s_stats.cam_ok = (v.cam_ok != 0u);
        s_stats.rx_vis++;
        FL_UNLOCK();
        return;
    }

    if (msg_type == FL_MSG_NAV_WAYPOINTS && len >= 4u) {
        const uint8_t count = pl[3];
        if (count > FIELD_NAV_MAX_WAYPOINTS) { return; }
        const uint8_t base_len = (uint8_t)(4u + count * 4u);
        if (len != base_len && len != (uint8_t)(base_len + 3u)) { return; }
        FieldNavWaypoints_t tmp;
        memset(&tmp, 0, sizeof(tmp));
        tmp.req_id     = pl[0];
        tmp.plan_seq   = pl[1];
        tmp.status     = pl[2];
        tmp.wp_count   = count;
        tmp.rx_tick_ms = now_ms;
        for (uint8_t i = 0u; i < count; i++) {
            const uint8_t *pt = &pl[4u + (uint16_t)i * 4u];
            tmp.wp[i].x_mm = get_le16s(&pt[0]);
            tmp.wp[i].y_mm = get_le16s(&pt[2]);
        }
        if (len == (uint8_t)(base_len + 3u)) {
            tmp.obs_count = get_le16u(&pl[base_len]);
            tmp.lidar_ok  = pl[base_len + 2u];
        } else {
            tmp.lidar_ok  = 1u;
        }
        tmp.valid = true;
        FL_LOCK();
        s_wp = tmp;
        s_stats.rx_nav++;
        FL_UNLOCK();
        return;
    }

    if (msg_type == FL_MSG_UI_START && len >= FL_UI_START_PAYLOAD_LEN) {
        const uint8_t side = (pl[0] == 2u) ? 2u : 1u;
        FL_LOCK();
        s_start_side    = side;
        s_start_pending = 1u;
        s_stats.rx_start++;
        FL_UNLOCK();
    }
}

void FieldLink_FeedByte(uint8_t b, uint32_t now_ms)
{
    switch (s_rx_st) {
    case FL_RX_SOF0:
        if (b == FL_SOF0) { s_rx_st = FL_RX_SOF1; }
        break;
    case FL_RX_SOF1:
        if (b == FL_SOF1)      { s_rx_st = FL_RX_TYPE; }
        else if (b == FL_SOF0) { s_rx_st = FL_RX_SOF1; }
        else                   { s_rx_st = FL_RX_SOF0; }
        break;
    case FL_RX_TYPE:
        s_rx_buf[0] = b;
        s_rx_st = FL_RX_LEN;
        break;
    case FL_RX_LEN:
        if (b > FL_MAX_PAYLOAD) {
            s_rx_st = FL_RX_SOF0;
            break;
        }
        s_rx_buf[1] = b;
        s_rx_len = b;
        s_rx_idx = 0u;
        s_rx_st = (b > 0u) ? FL_RX_PAYLOAD : FL_RX_CRC0;
        break;
    case FL_RX_PAYLOAD:
        s_rx_buf[2u + s_rx_idx] = b;
        s_rx_idx++;
        if (s_rx_idx >= s_rx_len) { s_rx_st = FL_RX_CRC0; }
        break;
    case FL_RX_CRC0:
        s_rx_crc0 = b;
        s_rx_st = FL_RX_CRC1;
        break;
    case FL_RX_CRC1: {
        const uint16_t rx_crc = (uint16_t)((uint16_t)s_rx_crc0 | ((uint16_t)b << 8));
        const uint16_t calc   = JetLink_Crc16(s_rx_buf, (uint16_t)(2u + s_rx_len));
        s_rx_st = FL_RX_SOF0;
        if (rx_crc == calc) {
            handle_frame(s_rx_buf[0], &s_rx_buf[2], s_rx_len, now_ms);
        } else {
            s_stats.rx_crc_err++;
        }
        break;
    }
    default:
        s_rx_st = FL_RX_SOF0;
        break;
    }
}

uint16_t FieldLink_EncodeMcuStatus(const FieldMcuStatus_t *st, uint8_t *out, uint16_t out_max)
{
    const uint16_t total = (uint16_t)(6u + FL_MCU_STATUS_PAYLOAD_LEN); /* 50B */
    if (st == NULL || out == NULL || out_max < total) { return 0u; }

    out[0] = FL_SOF0;
    out[1] = FL_SOF1;
    out[2] = FL_MSG_MCU_STATUS;
    out[3] = FL_MCU_STATUS_PAYLOAD_LEN;

    uint8_t *pl = &out[4];
    memset(pl, 0, FL_MCU_STATUS_PAYLOAD_LEN);
    put_le32(&pl[0],  (uint32_t)st->nav.x_mm);
    put_le32(&pl[4],  (uint32_t)st->nav.y_mm);
    put_le16(&pl[8],  (uint16_t)st->nav.yaw_cdeg);
    put_le32(&pl[10], (uint32_t)st->nav.goal_x_mm);
    put_le32(&pl[14], (uint32_t)st->nav.goal_y_mm);
    pl[18] = st->nav.req_id;
    pl[19] = st->nav.nav_active;
    pl[20] = st->run_state;
    pl[21] = st->step_idx;
    pl[22] = st->vision_mode;
    pl[23] = st->target_class;
    pl[24] = st->vision_profile;
    pl[25] = st->grasp_cnt;
    pl[26] = st->place_cnt;
    pl[27] = st->ready_for_start;
    memcpy(&pl[28], st->task_code, 16u);
    pl[43] = 0u;
    pl[44] = st->place_fail_cnt;
    pl[45] = st->place_fail_last;

    const uint16_t crc = JetLink_Crc16(&out[2], (uint16_t)(2u + FL_MCU_STATUS_PAYLOAD_LEN));
    put_le16(&out[4u + FL_MCU_STATUS_PAYLOAD_LEN], crc);
    return total;
}

bool FieldLink_SendMcuStatus(const FieldMcuStatus_t *st)
{
    uint8_t buf[6u + FL_MCU_STATUS_PAYLOAD_LEN];
    const uint16_t n = FieldLink_EncodeMcuStatus(st, buf, (uint16_t)sizeof(buf));
    if (n == 0u) { return false; }
    return JetLink_SendOwnedBytes(buf, n) != 0;
}

bool FieldLink_TakeStart(uint8_t *side_out)
{
    bool got = false;
    uint8_t side = 1u;
    FL_LOCK();
    if (s_start_pending != 0u) {
        got = true;
        side = s_start_side;
        s_start_pending = 0u;
    }
    FL_UNLOCK();
    if (got && side_out != NULL) { *side_out = side; }
    return got;
}

void FieldLink_ClearStart(void)
{
    FL_LOCK();
    s_start_pending = 0u;
    FL_UNLOCK();
}

bool FieldLink_GetWaypoints(FieldNavWaypoints_t *out)
{
    if (out == NULL) { return false; }
    FL_LOCK();
    *out = s_wp;
    FL_UNLOCK();
    return out->valid;
}

void FieldLink_ClearWaypoints(void)
{
    FL_LOCK();
    memset(&s_wp, 0, sizeof(s_wp));
    FL_UNLOCK();
}

bool FieldLink_GetVisionObs(FieldVisionObs_t *out)
{
    if (out == NULL) { return false; }
    FL_LOCK();
    *out = s_vis;
    FL_UNLOCK();
    return out->valid;
}

void FieldLink_SetVisionWant(uint8_t mode, uint8_t target_class, uint8_t profile_id)
{
    FL_LOCK();
    if (s_want_vmode != mode || s_want_tcls != target_class || s_want_prof != profile_id) {
        s_want_vmode = mode;
        s_want_tcls  = target_class;
        s_want_prof  = profile_id;
        s_tx_dirty   = 1u;
    }
    FL_UNLOCK();
}

void FieldLink_GetVisionWant(uint8_t *mode, uint8_t *target_class, uint8_t *profile_id)
{
    FL_LOCK();
    if (mode != NULL)         { *mode = s_want_vmode; }
    if (target_class != NULL) { *target_class = s_want_tcls; }
    if (profile_id != NULL)   { *profile_id = s_want_prof; }
    FL_UNLOCK();
}

bool FieldLink_TakeTxDirty(void)
{
    bool d;
    FL_LOCK();
    d = (s_tx_dirty != 0u);
    s_tx_dirty = 0u;
    FL_UNLOCK();
    return d;
}

void FieldLink_PublishPoseGoal(const FieldNavPoseGoal_t *pg)
{
    if (pg == NULL) { return; }
    FL_LOCK();
    if (!s_pg_valid || pg->req_id != s_pg_pub.req_id || pg->nav_active != s_pg_pub.nav_active) {
        s_tx_dirty = 1u;
    }
    s_pg_pub   = *pg;
    s_pg_valid = 1u;
    FL_UNLOCK();
}

bool FieldLink_ReadPublishedPoseGoal(FieldNavPoseGoal_t *out)
{
    if (out == NULL) { return false; }
    bool ok = false;
    FL_LOCK();
    if (s_pg_valid != 0u) {
        *out = s_pg_pub;
        ok = true;
    }
    FL_UNLOCK();
    return ok;
}

bool FieldLink_IsOnline(uint32_t now_ms)
{
    uint32_t ok, last;
    FL_LOCK();
    ok   = s_stats.rx_ok;
    last = s_stats.last_rx_ms;
    FL_UNLOCK();
    return (ok > 0u) && ((uint32_t)(now_ms - last) <= 1500u);
}

void FieldLink_GetStats(FieldLinkStats_t *out)
{
    if (out == NULL) { return; }
    FL_LOCK();
    *out = s_stats;
    FL_UNLOCK();
}
