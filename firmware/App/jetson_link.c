/**
 * @file jetson_link.c
 * @brief JetsonLink V1.5 帧解析核心实现（HAL-free，供 USART3 RX ISR 逐字节调用）
 *
 * 状态机：SOF0→SOF1→HEADER(7B)→PAYLOAD(N)→CRC(2B)；每帧收完/出错自动重同步。
 * CRC-16/CCITT-FALSE 覆盖 version→payload（不含 SOF），小端比对。
 * 校验顺序：payload_len 上限 → CRC → version。
 * 业务判定（纯函数）：DecodeHeartbeat（HB 12B）/ IsHbOnline（1000ms 离线）/
 * CheckGraspGate（抓取门槛，含 coord_mode 自洽与时效校验）。
 */
#include "jetson_link.h"
#include <string.h>   /* memcpy */

#define CRC_REGION_MAX      (JETLINK_HEADER_LEN + JETLINK_MAX_PAYLOAD)  /* 71 */
#define RESULT_PAYLOAD_LEN  32u   /* V1.5 VISION_RESULT = 32B */

typedef enum {
    RX_SOF0 = 0,   /* 等 0xA5 */
    RX_SOF1,       /* 等 0x5A */
    RX_HEADER,     /* 收 version..payload_len（7B） */
    RX_PAYLOAD,    /* 收 payload（payload_len B） */
    RX_CRC,        /* 收 CRC（2B，小端） */
} rx_state_t;

static rx_state_t s_state       = RX_SOF0;
static uint8_t    s_region[CRC_REGION_MAX];  /* version..payload（CRC 覆盖区） */
static uint16_t   s_region_len  = 0;         /* 已收 region 字节数 */
static uint16_t   s_payload_len = 0;         /* 本帧 payload 长度（header 解析出） */
static uint8_t    s_crc_rx[JETLINK_CRC_LEN];
static uint8_t    s_crc_idx     = 0;

/* ---- 小端逐字节还原（不裸传结构体，避免填充/对齐/端序差异） ---- */
static uint16_t rd_u16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static int16_t rd_i16(const uint8_t *p) { return (int16_t)rd_u16(p); }
static uint32_t rd_u32(const uint8_t *p) {
    return ((uint32_t)p[0])        | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16)  | ((uint32_t)p[3] << 24);
}
static int32_t rd_i32(const uint8_t *p) { return (int32_t)rd_u32(p); }

/* ---- 小端逐字节写入（编码用；不裸传结构体） ---- */
static void wr_u16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu); p[1] = (uint8_t)(v >> 8);
}
static void wr_u32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);         p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu); p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint64_t rd_u64(const uint8_t *p)
{
    return (uint64_t)rd_u32(p) | ((uint64_t)rd_u32(p + 4) << 32);
}

static void wr_u64(uint8_t *p, uint64_t v)
{
    wr_u32(p, (uint32_t)v);
    wr_u32(p + 4, (uint32_t)(v >> 32));
}

uint16_t JetLink_Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint16_t i = 0; i < len; i++) {
        crc = (uint16_t)(crc ^ ((uint16_t)data[i] << 8));
        for (uint8_t bit = 0; bit < 8u; bit++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;   /* refin/refout=false, xorout=0 */
}

void JetLink_Reset(void)
{
    s_state       = RX_SOF0;
    s_region_len  = 0;
    s_payload_len = 0;
    s_crc_idx     = 0;
}

/* 收完 CRC 2 字节：按 CRC → version 顺序校验，成功则产出帧（ Reset 前读 s_region） */
static JetLinkRxStatus_t finish_frame(JetLinkFrame_t *out)
{
    uint16_t calc = JetLink_Crc16(s_region, s_region_len);
    uint16_t recv = rd_u16(s_crc_rx);
    JetLinkRxStatus_t st;

    if (calc != recv) {
        st = JETLINK_RX_ERR_CRC;                    /* CRC 错直接丢弃不回复 */
    } else if (s_region[0] != JETLINK_VERSION) {
        st = JETLINK_RX_ERR_VERSION;                /* 版本不符拒收（帧可信才判版本） */
    } else {
        if (out != 0) {                             /* 防御：无输出槽时仍校验+重同步，不解帧 */
            out->version     = s_region[0];
            out->msg_type    = s_region[1];
            out->flags       = s_region[2];
            out->sequence    = rd_u16(&s_region[3]);
            out->payload_len = rd_u16(&s_region[5]);
            if (out->payload_len > 0u) {
                memcpy(out->payload, &s_region[JETLINK_HEADER_LEN], out->payload_len);
            }
        }
        st = JETLINK_RX_OK;
    }
    JetLink_Reset();                                /* 无论成败都重同步到 SOF */
    return st;
}

JetLinkRxStatus_t JetLink_FeedByte(uint8_t b, JetLinkFrame_t *out)
{
    switch (s_state) {
    case RX_SOF0:
        if (b == JETLINK_SOF0) { s_state = RX_SOF1; }
        return JETLINK_RX_MORE;

    case RX_SOF1:
        if (b == JETLINK_SOF1)      { s_region_len = 0; s_state = RX_HEADER; }
        else if (b == JETLINK_SOF0) { s_state = RX_SOF1; }   /* 连续 A5：保持等 5A */
        else                        { s_state = RX_SOF0; }
        return JETLINK_RX_MORE;

    case RX_HEADER:
        s_region[s_region_len++] = b;
        if (s_region_len < JETLINK_HEADER_LEN) { return JETLINK_RX_MORE; }
        s_payload_len = rd_u16(&s_region[5]);
        if (s_payload_len > JETLINK_MAX_PAYLOAD) {   /* 先校验上限 */
            JetLink_Reset();
            return JETLINK_RX_ERR_LEN;
        }
        if (s_payload_len > 0u) { s_state = RX_PAYLOAD; }
        else                    { s_crc_idx = 0; s_state = RX_CRC; }
        return JETLINK_RX_MORE;

    case RX_PAYLOAD:
        s_region[s_region_len++] = b;
        if (s_region_len < (uint16_t)(JETLINK_HEADER_LEN + s_payload_len)) {
            return JETLINK_RX_MORE;
        }
        s_crc_idx = 0;
        s_state   = RX_CRC;
        return JETLINK_RX_MORE;

    case RX_CRC:
        s_crc_rx[s_crc_idx++] = b;
        if (s_crc_idx < JETLINK_CRC_LEN) { return JETLINK_RX_MORE; }
        return finish_frame(out);

    default:
        JetLink_Reset();
        return JETLINK_RX_MORE;
    }
}

int JetLink_DecodeVisionResult(const JetLinkFrame_t *f, JetLinkVisionResult_t *out)
{
    if (!f || !out) { return 0; }
    if (f->msg_type != JETLINK_MSG_VISION_RESULT) { return 0; }
    if (f->payload_len != RESULT_PAYLOAD_LEN) { return 0; }

    const uint8_t *p = f->payload;
    out->status              = p[0];
    out->coordinate_frame    = p[1];
    out->algorithm_source    = p[2];
    out->detected_class      = p[3];
    out->dx                  = rd_i32(&p[4]);
    out->dy                  = rd_i32(&p[8]);
    out->yaw_error           = rd_i16(&p[12]);
    out->confidence          = rd_u16(&p[14]);
    out->frame_age_ms        = rd_u32(&p[16]);
    out->processing_ms       = rd_u16(&p[20]);
    out->calibration_version = rd_u16(&p[22]);
    out->tower_yaw_mrad      = rd_i32(&p[24]);
    out->session_id          = rd_u16(&p[28]);
    out->coord_mode          = p[30];
    out->align_stage         = p[31];
    return 1;
}

int JetLink_DecodeHeartbeat(const JetLinkFrame_t *f, JetLinkHeartbeat_t *out)
{
    if (!f || !out) { return 0; }
    if (f->msg_type != JETLINK_MSG_HEARTBEAT) { return 0; }
    if (f->payload_len != JETLINK_HB_PAYLOAD_LEN) { return 0; }

    const uint8_t *p = f->payload;
    out->role           = p[0];
    out->run_state      = p[1];
    out->health_flags   = rd_u16(&p[2]);
    out->uptime_ms      = rd_u32(&p[4]);
    out->config_version = rd_u16(&p[8]);
    out->session_id     = rd_u16(&p[10]);
    return 1;
}

int JetLink_IsHbOnline(uint32_t now_ms, uint32_t last_hb_ms)
{
    /* 无符号差值，回绕安全；=1000ms 边界仍在线，>1000 离线 */
    return ((uint32_t)(now_ms - last_hb_ms) <= JETLINK_HB_OFFLINE_MS) ? 1 : 0;
}

JetLinkGateResult_t JetLink_CheckGraspGate(const JetLinkFrame_t *f,
                                           const JetLinkVisionResult_t *r,
                                           const JetLinkGateCtx_t *ctx)
{
    if (f == NULL || r == NULL || ctx == NULL) { return JETLINK_GATE_REJ_NO_REQ; }

    /* 1) 请求配对：无未完成请求 / sequence 不匹配 → 迟到或未请求结果，丢弃 */
    if (ctx->req_pending == 0u)                   { return JETLINK_GATE_REJ_NO_REQ; }
    if (f->sequence != ctx->req_sequence)         { return JETLINK_GATE_REJ_SEQUENCE; }

    /* 2) 会话代际：未登记或不匹配 → 旧会话结果不得触发动作 */
    if (r->session_id == 0u ||
        r->session_id != ctx->jetson_session_id)  { return JETLINK_GATE_REJ_SESSION; }

    /* 3) 结果状态：仅 SUCCESS 进入后续（低置信度以 status=2 交付，不触发抓放） */
    if (r->status != JETLINK_ST_SUCCESS)          { return JETLINK_GATE_REJ_STATUS; }

    /* 4) coord_mode 合法且属当前阶段允许集（未知值 2..255 一律拒） */
    if (r->coord_mode > JETLINK_COORD_PIXEL_CENTER) { return JETLINK_GATE_REJ_COORD_MODE; }
    if ((ctx->allowed_coord_mask & (uint8_t)(1u << r->coord_mode)) == 0u) {
        return JETLINK_GATE_REJ_COORD_MODE;
    }

    /* 5) 自洽校验：PIXEL 强制 CAMERA+calib=0+yaw/tower=0；MM 要求 calib≥1 */
    if (r->coord_mode == JETLINK_COORD_PIXEL_CENTER) {
        if (r->coordinate_frame != 0u || r->calibration_version != 0u ||
            r->yaw_error != 0 || r->tower_yaw_mrad != 0) {
            return JETLINK_GATE_REJ_SELF_CHECK;
        }
    } else {
        if (r->calibration_version == 0u) { return JETLINK_GATE_REJ_SELF_CHECK; }
    }

    /* 6) 对中进度：必须 GRASP_READY（与 status 正交） */
    if (r->align_stage != JETLINK_STAGE_GRASP_READY) { return JETLINK_GATE_REJ_STAGE; }

    /* 7) 时效校验：frame_age 与本地总耗时均不得超过原请求 deadline_ms */
    if (r->frame_age_ms > (uint32_t)ctx->req_deadline_ms ||
        ctx->req_elapsed_ms > (uint32_t)ctx->req_deadline_ms) {
        return JETLINK_GATE_REJ_AGE;
    }

    return JETLINK_GATE_OK;
}

uint16_t JetLink_EncodeVisionRequest(const JetLinkRequestParams_t *p, uint16_t sequence,
                                     uint8_t *out, uint16_t out_max)
{
    if (p == NULL || out == NULL || out_max < JETLINK_REQ_FRAME_LEN) { return 0u; }

    out[0] = JETLINK_SOF0;
    out[1] = JETLINK_SOF1;
    out[2] = JETLINK_VERSION;
    out[3] = JETLINK_MSG_VISION_REQUEST;
    out[4] = (uint8_t)(JETLINK_FLAG_REQUEST | JETLINK_FLAG_ACK_REQUIRED);  /* 0x05 */
    wr_u16(&out[5], sequence);
    wr_u16(&out[7], JETLINK_REQ_PAYLOAD_LEN);

    uint8_t *pl = &out[JETLINK_HEADER_LEN + 2u];   /* 跳过 SOF：payload 起始 = 2+7 = 9 */
    pl[0] = p->vision_task;
    pl[1] = p->target_class;
    pl[2] = p->target_index;
    pl[3] = p->output_frame;
    pl[4] = p->profile_id;
    pl[5] = 0u;                                    /* reserved 必须 0 */
    wr_u16(&pl[6], p->deadline_ms);
    wr_u32(&pl[8], p->uptime_ms);
    wr_u32(&pl[12], (uint32_t)p->tower_yaw_mrad);   /* i32 按补码位型写入（C99 模算术） */

    uint16_t crc = JetLink_Crc16(&out[2],
                                 (uint16_t)(JETLINK_HEADER_LEN + JETLINK_REQ_PAYLOAD_LEN));
    wr_u16(&out[JETLINK_HEADER_LEN + 2u + JETLINK_REQ_PAYLOAD_LEN], crc);   /* 9+16=25 */
    return JETLINK_REQ_FRAME_LEN;
}

uint16_t JetLink_EncodeCheckRequest(const JetLinkCheckRequest_t *p,
                                  uint8_t *out, uint16_t out_max)
{
    if (p == NULL || out == NULL || out_max < JETLINK_CHECK_REQ_FRAME_LEN) { return 0u; }
    if (p->kind < JETLINK_CHECK_HOLD || p->kind > JETLINK_CHECK_RELEASE ||
        p->phase < JETLINK_CHECK_BASELINE || p->phase > JETLINK_CHECK_CANCEL ||
        p->controller_epoch == 0u || p->work_epoch == 0u || p->work_operation_id == 0u ||
        p->command_id == 0u || p->check_id == 0u || p->jetson_session == 0u ||
        p->cal_version == 0u || p->profile_id == 0u || p->material_class < 1u ||
        p->material_class > 6u || p->target_index == 0u || p->endpoint_index < 1u ||
        p->endpoint_index > 3u || p->window_ms == 0u ||
        (p->phase == JETLINK_CHECK_BASELINE && p->baseline_token != 0u) ||
        (p->phase == JETLINK_CHECK_EVALUATE && p->baseline_token == 0u)) { return 0u; }
    out[0] = JETLINK_SOF0; out[1] = JETLINK_SOF1;
    out[2] = JETLINK_VERSION; out[3] = JETLINK_MSG_CHECK_REQUEST;
    out[4] = JETLINK_FLAG_REQUEST | JETLINK_FLAG_ACK_REQUIRED;
    wr_u16(&out[5], (uint16_t)p->command_id);
    wr_u16(&out[7], JETLINK_CHECK_REQ_PAYLOAD_LEN);
    uint8_t *b = out + 9;
    b[0] = JETLINK_CHECK_SCHEMA; b[1] = p->kind; b[2] = p->phase; b[3] = 0u;
    wr_u64(b + 4, p->controller_epoch);
    wr_u32(b + 12, p->work_epoch); wr_u32(b + 16, p->work_operation_id);
    wr_u32(b + 20, p->command_id); wr_u32(b + 24, p->check_id);
    wr_u16(b + 28, p->jetson_session); wr_u16(b + 30, p->scene);
    wr_u16(b + 32, p->cal_version); wr_u16(b + 34, p->machine_id);
    wr_u16(b + 36, p->profile_id);
    b[38] = p->material_class; b[39] = p->target_index; b[40] = p->endpoint_index; b[41] = 0u;
    wr_u16(b + 42, p->window_ms); wr_u64(b + 44, p->baseline_token);
    wr_u16(out + 61, JetLink_Crc16(out + 2, JETLINK_HEADER_LEN + JETLINK_CHECK_REQ_PAYLOAD_LEN));
    return JETLINK_CHECK_REQ_FRAME_LEN;
}

int JetLink_DecodeCheckObservation(const JetLinkFrame_t *f, JetLinkCheckObservation_t *out)
{
    if (out == NULL) { return 0; }
    memset(out, 0, sizeof(*out));
    if (f == NULL || f->version != JETLINK_VERSION || f->msg_type != JETLINK_MSG_CHECK_OBSERVATION ||
        f->flags != 0u || f->payload_len != JETLINK_CHECK_OBS_PAYLOAD_LEN) { return 0; }
    const uint8_t *b = f->payload;
    JetLinkCheckObservation_t v = {0};
    if (b[0] != JETLINK_CHECK_SCHEMA || b[1] < 1u || b[1] > 2u || b[2] < 1u || b[2] > 3u ||
        b[3] > JETLINK_CHECK_ID_MISMATCH || (b[55] & 0xF0u) != 0u) { return 0; }
    v.kind = b[1]; v.phase = b[2]; v.status = b[3];
    v.controller_epoch = rd_u64(b + 4);
    v.work_epoch = rd_u32(b + 12); v.work_operation_id = rd_u32(b + 16);
    v.command_id = rd_u32(b + 20); v.check_id = rd_u32(b + 24);
    v.jetson_session = rd_u16(b + 28); v.profile_id = rd_u16(b + 30);
    v.cal_version = rd_u16(b + 32); v.machine_id = rd_u16(b + 34);
    v.baseline_token = rd_u64(b + 36);
    v.first_frame_id = rd_u32(b + 44); v.last_frame_id = rd_u32(b + 48);
    v.frame_count = rd_u16(b + 52); v.detected_class = b[54]; v.valid_flags = b[55];
    v.latest_frame_age_ms = rd_u16(b + 56); v.confidence_min_permille = rd_u16(b + 58);
    v.area_ratio_permille = rd_u16(b + 60); v.center_shift_max_px = rd_u16(b + 62);
    if (v.controller_epoch == 0u || v.work_epoch == 0u || v.work_operation_id == 0u ||
        v.command_id == 0u || v.check_id == 0u || v.jetson_session == 0u ||
        v.cal_version == 0u || v.profile_id == 0u || f->sequence != (uint16_t)v.command_id ||
        v.confidence_min_permille > 1000u) { return 0; }
    if (v.status <= JETLINK_CHECK_BASELINE_READY) {
        if (v.baseline_token == 0u || v.frame_count == 0u ||
            v.detected_class < 1u || v.detected_class > 6u ||
            (v.status == JETLINK_CHECK_BASELINE_READY && v.phase != JETLINK_CHECK_BASELINE) ||
            (v.status == JETLINK_CHECK_OBSERVED && v.phase != JETLINK_CHECK_EVALUATE) ||
            (uint32_t)(v.last_frame_id - v.first_frame_id) < (uint32_t)(v.frame_count - 1u)) { return 0; }
    } else {
        /* 失败状态不能把旧图像数值带成“零位移/抓空”或继续使用的观察事实。 */
        for (uint16_t i = 44u; i < JETLINK_CHECK_OBS_PAYLOAD_LEN; ++i) {
            if (b[i] != 0u) { return 0; }
        }
    }
    *out = v;
    return 1;
}

/* ---- 启动与状态增量消息编解码 ----
 * 全部逐字段小端读写，禁止 memcpy 结构体作为 payload。 */

int JetLink_DecodeUiStart(const JetLinkFrame_t *f, JetLinkUiStart_t *out)
{
    if (f == NULL || out == NULL) { return 0; }
    if (f->version != JETLINK_VERSION) { return 0; }
    if (f->msg_type != JETLINK_MSG_UI_START_REQUEST) { return 0; }
    if (f->payload_len != JETLINK_UI_START_PAYLOAD_LEN) { return 0; }
    /* flags 固定 REQUEST|ACK_REQUIRED = 0x05 */
    if (f->flags != (uint8_t)(JETLINK_FLAG_REQUEST | JETLINK_FLAG_ACK_REQUIRED)) { return 0; }

    const uint8_t *b = f->payload;
    JetLinkUiStart_t v;
    v.ext_version      = b[0];
    v.operation        = b[1];
    v.jetson_session   = rd_u16(b + 2);
    v.request_id       = rd_u32(b + 4);
    v.controller_epoch = rd_u64(b + 8);
    v.offer_generation = rd_u32(b + 16);
    v.side             = b[20];

    if (v.ext_version != JETLINK_UI_EXT_VERSION) { return 0; }
    if (v.operation != JETLINK_UI_OP_START) { return 0; }
    if (v.request_id == 0u) { return 0; }
    if (v.controller_epoch == 0u) { return 0; }
    if (v.side < 1u || v.side > 2u) { return 0; }
    *out = v;
    return 1;
}

uint16_t JetLink_EncodeArm03State(const JetLinkArm03State_t *p,
                                  uint16_t sequence,
                                  uint8_t *out, uint16_t out_max)
{
    if (p == NULL || out == NULL || out_max < JETLINK_ARM03_STATE_FRAME_LEN) { return 0u; }

    out[0] = JETLINK_SOF0;
    out[1] = JETLINK_SOF1;
    out[2] = JETLINK_VERSION;
    out[3] = JETLINK_MSG_ARM03_STATE;
    out[4] = 0u;                                       /* flags=0（状态帧，非 REQUEST） */
    wr_u16(&out[5], sequence);
    wr_u16(&out[7], JETLINK_ARM03_STATE_PAYLOAD_LEN);

    uint8_t *b = &out[JETLINK_HEADER_LEN + 2u];        /* payload 起始 = 9 */
    b[0] = JETLINK_UI_EXT_VERSION;
    b[1] = p->state;
    b[2] = p->mode;
    b[3] = p->receipt;
    wr_u16(b + 4, p->error);
    wr_u16(b + 6, p->readiness_mask);
    wr_u16(b + 8, p->flags);
    b[10] = p->active_mask;
    b[11] = p->done_mask;
    wr_u64(b + 12, p->controller_epoch);
    wr_u16(b + 20, p->request_session);
    b[22] = p->request_source;
    b[23] = 0u;                                        /* reserved 必须 0 */
    wr_u32(b + 24, p->request_id);
    wr_u32(b + 28, p->action_generation);
    wr_u32(b + 32, p->controller_uptime_ms);
    wr_u32(b + 36, p->offer_generation);
    wr_u32(b + 40, p->fault_mask);
    wr_u32(b + 44, p->sampled_ms);

    uint16_t crc = JetLink_Crc16(&out[2],
                                 (uint16_t)(JETLINK_HEADER_LEN + JETLINK_ARM03_STATE_PAYLOAD_LEN));
    wr_u16(&out[JETLINK_HEADER_LEN + 2u + JETLINK_ARM03_STATE_PAYLOAD_LEN], crc);
    return JETLINK_ARM03_STATE_FRAME_LEN;
}

#if defined(GC1_NAV) && GC1_NAV
/* NAV 上行 0x40 请求唯一发送接缝(与 si_link 同一 UART 出口;
 * JetLink_SendOwnedBytes 为当前唯一发送者)。sequence=本 boot 内单调计数;
 * 失败如实 false(重传语义在 NavRoute 上传层,本层不补发)。 */
#include "nav_wire.h"
#include "jetson_link_uart.h"   /* JetLink_SendOwnedBytes(唯一发送者声明) */
bool JetLink_SendNavRequestFrame(const JetNavRequest_t *q)
{
    static uint16_t s_nav_seq;
    uint8_t payload[STAGED_NAV_REQUEST_BYTES];
    uint8_t raw[11u + STAGED_NAV_REQUEST_BYTES];
    if (q == NULL || JetLink_EncodeNavRequest(q, payload, (uint16_t)sizeof(payload)) !=
                         STAGED_NAV_REQUEST_BYTES) { return false; }
    raw[0] = JETLINK_SOF0; raw[1] = JETLINK_SOF1; raw[2] = JETLINK_VERSION;
    raw[3] = STAGED_MSG_NAV_REQUEST; raw[4] = JETLINK_FLAG_REQUEST;
    raw[5] = (uint8_t)s_nav_seq; raw[6] = (uint8_t)(s_nav_seq >> 8);
    raw[7] = STAGED_NAV_REQUEST_BYTES; raw[8] = 0u;
    memcpy(&raw[9], payload, STAGED_NAV_REQUEST_BYTES);
    const uint16_t crc = JetLink_Crc16(&raw[2], (uint16_t)(STAGED_NAV_REQUEST_BYTES + 7u));
    raw[9 + STAGED_NAV_REQUEST_BYTES] = (uint8_t)crc;
    raw[10 + STAGED_NAV_REQUEST_BYTES] = (uint8_t)(crc >> 8);
    s_nav_seq++;
    return JetLink_SendOwnedBytes(raw, (uint16_t)(11u + STAGED_NAV_REQUEST_BYTES));
}

/* 0x44 ACK / 0x46 POSE / 0x47 EXEC_STATE 上行唯一发送接缝（同款组帧）。
 * 外层 flags 按方向位契约：0x44/0x47=RESPONSE(2)、0x46=REQUEST(1)；payload 64B；
 * schema 校验在各自 Encode* 内（身份/flags mask/yaw 域），失败如实 false。
 * sequence 共用 NAV 上行单调计数（同族帧不倒退）。 */
static bool nav_send_frame(uint8_t msg_type, uint8_t outer_flags,
                           const uint8_t *payload64)
{
    static uint16_t s_nav_seq;
    uint8_t raw[11u + 64u];
    if (payload64 == NULL) { return false; }
    raw[0] = JETLINK_SOF0; raw[1] = JETLINK_SOF1; raw[2] = JETLINK_VERSION;
    raw[3] = msg_type; raw[4] = outer_flags;
    raw[5] = (uint8_t)s_nav_seq; raw[6] = (uint8_t)(s_nav_seq >> 8);
    raw[7] = 64u; raw[8] = 0u;
    memcpy(&raw[9], payload64, 64u);
    const uint16_t crc = JetLink_Crc16(&raw[2], (uint16_t)(64u + 7u));
    raw[9 + 64u] = (uint8_t)crc;
    raw[10 + 64u] = (uint8_t)(crc >> 8);
    s_nav_seq++;
    return JetLink_SendOwnedBytes(raw, (uint16_t)(11u + 64u));
}
bool JetLink_SendNavPoseFrame(const JetNavPose_t *p)
{
    uint8_t payload[STAGED_NAV_POSE_BYTES];
    if (p == NULL || JetLink_EncodeNavPose(p, payload, (uint16_t)sizeof(payload)) !=
                         STAGED_NAV_POSE_BYTES) { return false; }
    return nav_send_frame(STAGED_MSG_NAV_POSE, JETLINK_FLAG_REQUEST, payload);
}
bool JetLink_SendNavAckFrame(const JetNavAck_t *a)
{
    uint8_t payload[STAGED_NAV_ACK_BYTES];
    if (a == NULL || JetLink_EncodeNavAck(a, payload, (uint16_t)sizeof(payload)) !=
                     STAGED_NAV_ACK_BYTES) { return false; }
    return nav_send_frame(STAGED_MSG_NAV_ACK, JETLINK_FLAG_RESPONSE, payload);
}
bool JetLink_SendNavStateFrame(const JetNavState_t *s)
{
    uint8_t payload[STAGED_NAV_STATE_BYTES];
    if (s == NULL || JetLink_EncodeNavState(s, payload, (uint16_t)sizeof(payload)) !=
                     STAGED_NAV_STATE_BYTES) { return false; }
    return nav_send_frame(STAGED_MSG_NAV_STATE, JETLINK_FLAG_RESPONSE, payload);
}
#endif
