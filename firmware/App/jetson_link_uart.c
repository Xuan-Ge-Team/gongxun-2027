/**
 * @file jetson_link_uart.c
 * @brief JetsonLink USART3 HAL glue 实现
 *
 * s_huart=&huart3，单字节 HAL_UART_Receive_IT，
 * OnRxByte 在 USART3 RX 中断上下文喂 JetLink_FeedByte，收完存最新帧并重武装。
 */
#include "jetson_link_uart.h"
#include "usart.h"    /* huart3（CubeMX 生成）+ HAL/CMSIS（via main.h） */
#include <string.h>   /* memset（Init 清门槛上下文） */
#include <stdio.h>    /* snprintf（V|mode| 场景命令行） */
#if GC1_WITH_SINGLE_ITEM
#include "si_link.h"
#endif
#if defined(GC1_NAV) && GC1_NAV
#include "nav_route_owner.h"   /* NAV 下行帧唯一入口(NavRouteOwner_OnFrame) */
#endif
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
#include "field_link.h"
#include "dbg_print.h"
#endif
#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
#include "arm.h"      /* JetLink_BindControlEpoch / Arm03_GetControlEpoch（会话令牌） */
#include "arm03_control_ready.h"
#endif

#define JETLINK_STAT_NUM  13u

/* CH340G 接 USART3（PB10/PB11），与 HWT101 串口分离 */
static UART_HandleTypeDef *const s_huart = &huart3;
#if GC1_WITH_SINGLE_ITEM || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
int JetLink_SendOwnedBytes(const uint8_t *bytes,uint16_t count)
{ return bytes && count && HAL_UART_Transmit(s_huart,(uint8_t*)bytes,count,50u)==HAL_OK; }
#endif
#if !defined(GC1_FIELD_LIGHT) || !GC1_FIELD_LIGHT
static uint8_t           s_rx_byte;       /* 单字节 IT 接收缓冲 */
static JetLinkFrame_t    s_last_frame;    /* 最新可信帧：ISR 写、任务 Poll 读 */
#endif
static volatile uint8_t  s_frame_ready;   /* 有未取走的新帧 */
static volatile uint32_t s_last_rx_tick;  /* 最后收帧 HAL tick（ms） */
static volatile uint32_t s_stat[JETLINK_STAT_NUM];
static volatile uint32_t s_rx_bytes;      /* 累计接收字节数（端口活动探针） */

/* 0x30 使用独立固定容量 1 的控制待取槽，与正常 latest 槽分开：
 * HB/RESULT 每 200/100ms 刷新一次 latest 槽，分槽可避免启动请求被后续 HB 覆盖。
 * 槽满时不覆盖旧请求：新请求只记 BUSY 计数，由任务报告。 */
#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
static JetLinkFrame_t          s_ctrl_frame;
static volatile uint8_t        s_ctrl_ready;
static volatile uint32_t       s_ctrl_overflow;   /* 槽占用期间又来的 0x30 条数 */
static JetLinkUiStart_t        s_ui_start;        /* 最近一条已解码启动请求（任务侧） */
static volatile uint8_t        s_ui_start_valid;
static uint16_t                s_state_seq;       /* ARM03_STATE 自增 sequence */
#endif

/* 链路业务状态（任务上下文独占读写：OnFrame/Get* 均在 JetsonLinkTask 调用） */
static JetLinkHeartbeat_t    s_hb;         /* 最近 HB（s_hb_valid=1 时有效） */
static volatile uint8_t      s_hb_valid;
static volatile uint32_t     s_hb_tick;    /* 最近 HB 接收 tick（ms，在线判定用） */
static JetLinkGateCtx_t      s_gate_ctx;   /* 请求上下文（SendRequest 登记 / Poll 推进超时） */
static JetLinkGateResult_t   s_last_gate = JETLINK_GATE_REJ_NO_REQ;
static uint16_t              s_req_seq;        /* VISION_REQUEST 序号（自增；0 保留哨兵） */
static uint32_t              s_req_sent_tick;  /* 请求首次发送 tick（elapsed 计算基准） */
static uint8_t               s_req_answered;   /* 本窗口是否已收到匹配 RESULT（rto 只计“零响应”窗口） */
#if (GC1_DBG04_MODE == 1 || GC1_TT_LEG) && (!defined(GC1_FIELD_LIGHT) || !GC1_FIELD_LIGHT)
/* 最近一帧 VISION_RESULT 的原始帧快照：single-item 构建下
 * SiLink_StoreFrame() 在中断里截走 VISION_RESULT，帧不会到达 Poll/OnFrame，
 * 因此本快照在 RX 中断里只拷帧、不解析；解码放到 GetLastVision 的任务上下文做。 */
static JetLinkFrame_t   s_bench_vr;
static uint32_t         s_bench_vr_tick;
static volatile uint8_t s_bench_vr_valid;
#if defined(GC1_TT_LEG) && GC1_TT_LEG
static volatile uint8_t s_tt_vision_claimed;
#endif
#endif

#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
/* 参考 XAUT 2025 串口 DMA 思路，采用硬件 Circular DMA1_Stream1(Ch4=USART3_RX)：
 * - 零逐字节中断、零 HAL_UART_Receive_IT 重武装竞态、零 EIE/ORE 静默清状态机；
 * - 即使任务关中断数毫秒，硬件 DMA 仍以 20ns 级延迟把字节搬进 512B 环形缓冲（~44ms 容量）；
 * - 全部字节在 JetsonLinkTask 中直接喂给极简 4 帧协议 FieldLink_FeedByte（零锁、零 session）。 */
#define JETLINK_DMA_RX_LEN  512u  /* 必须为 2 的幂 */
static uint8_t           s_dma_rx_buf[JETLINK_DMA_RX_LEN];
static uint16_t          s_dma_rx_rd;
static uint8_t           s_rx_tail[8];
static uint8_t           s_rx_tail_idx;
static uint32_t          s_rx_rearm_cnt;
static uint32_t          s_rx_ore_cnt;
static uint32_t          s_rx_diag_ms;

static void jetlink_start_dma_rx(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* 关闭 USART3 逐字节/错误中断与旧 DMA 请求，防止 HAL IRQ 干扰 */
    CLEAR_BIT(s_huart->Instance->CR1,
              USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_IDLEIE);
    CLEAR_BIT(s_huart->Instance->CR3, USART_CR3_EIE | USART_CR3_DMAR);

    /* 停止 DMA1_Stream1 并等待硬件关闭完成 */
    DMA1_Stream1->CR &= ~DMA_SxCR_EN;
    for (uint32_t t = 0u; t < 10000u && (DMA1_Stream1->CR & DMA_SxCR_EN) != 0u; t++) {
    }
    /* 清 Stream1 全部标志位（RM0090 LIFCR bit6/8/9/10/11） */
    DMA1->LIFCR = DMA_LIFCR_CFEIF1 | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CTEIF1 |
                  DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTCIF1;

    /* STM32F407 RM0090 Table 42：DMA1_Stream1 Channel 4 = USART3_RX，硬件循环模式 */
    DMA1_Stream1->PAR  = (uint32_t)&s_huart->Instance->DR;
    DMA1_Stream1->M0AR = (uint32_t)s_dma_rx_buf;
    DMA1_Stream1->NDTR = JETLINK_DMA_RX_LEN;
    DMA1_Stream1->FCR  = 0u;
    DMA1_Stream1->CR   = DMA_CHANNEL_4 | DMA_SxCR_PL_1 | DMA_SxCR_MINC | DMA_SxCR_CIRC;

    /* 清复位期残留 ORE/FE/NE/RXNE 与 LBD 标志 */
    volatile uint32_t sr = s_huart->Instance->SR;
    volatile uint32_t dr = s_huart->Instance->DR;
    (void)sr;
    (void)dr;
    s_huart->Instance->SR = ~(USART_SR_LBD | USART_SR_CTS);

    s_dma_rx_rd        = 0u;
    s_huart->ErrorCode = HAL_UART_ERROR_NONE;
    s_huart->RxState   = HAL_UART_STATE_BUSY_RX;

    /* 先开 DMA，再开 USART3 DMAR */
    DMA1_Stream1->CR |= DMA_SxCR_EN;
    SET_BIT(s_huart->Instance->CR3, USART_CR3_DMAR);
}
#endif

void JetLink_Init(void)
{
    JetLink_Reset();
    s_frame_ready  = 0;
    s_last_rx_tick = 0;
    s_hb_valid     = 0;
    s_hb_tick      = 0;
    s_last_gate    = JETLINK_GATE_REJ_NO_REQ;
    s_req_seq      = 0u;
    s_req_sent_tick = 0u;
    s_req_answered = 0u;
#if defined(GC1_TT_LEG) && GC1_TT_LEG
    s_tt_vision_claimed = 0u;
    s_bench_vr_valid = 0u;
    memset(&s_bench_vr, 0, sizeof(s_bench_vr));
    s_bench_vr_tick = 0u;
#endif
#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
    /* 控制槽与状态流计数器随链路初始化清零 */
    s_ctrl_ready = 0;
    s_ctrl_overflow = 0u;
    s_ui_start_valid = 0;
    s_state_seq = 0u;
    memset(&s_ctrl_frame, 0, sizeof(s_ctrl_frame));
    memset(&s_ui_start, 0, sizeof(s_ui_start));
#endif
    memset(&s_gate_ctx, 0, sizeof(s_gate_ctx));
    /* bring-up 阶段默认允许集 = {PIXEL_CENTER}；标定完成后
       由业务切 JETLINK_GATE_ALLOW_MM_0P1（JetLink_SetAllowedCoordMask） */
    s_gate_ctx.allowed_coord_mask = JETLINK_GATE_ALLOW_PIXEL_CENTER;
    for (uint8_t i = 0; i < JETLINK_STAT_NUM; i++) { s_stat[i] = 0; }
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    s_rx_bytes     = 0u;
    s_rx_tail_idx  = 0u;
    memset(s_rx_tail, 0, sizeof(s_rx_tail));
    s_rx_rearm_cnt = 0u;
    s_rx_ore_cnt   = 0u;
    s_rx_diag_ms   = 0u;
    jetlink_start_dma_rx();
#else
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
#endif
}

/* 累计接收字节数（端口活动探针） */
uint32_t JetLink_GetRxByteCount(void) { return s_rx_bytes; }

void JetLink_OnRxByte(void)
{
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    /* FIELD_LIGHT 走 DMA1_Stream1 循环接收，不启用逐字节 RXNE 中断 */
    return;
#else
    s_rx_bytes++;
#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
    /* 0x30 落入独立控制待取槽：用临时帧解析，判类型后再决定投哪个槽：
     * 普通帧进 s_last_frame（latest 覆盖语义）；0x30 复制进 s_ctrl_frame，
     * 不会被随后的 HB/RESULT 顶掉。 */
    JetLinkFrame_t f;
    JetLinkRxStatus_t st = JetLink_FeedByte(s_rx_byte, &f);
    switch (st) {
    case JETLINK_RX_OK:
        s_last_rx_tick = HAL_GetTick();
        s_stat[JETLINK_STAT_OK]++;
#if GC1_DBG04_MODE == 1 || GC1_TT_LEG || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
#if defined(GC1_TT_LEG) && GC1_TT_LEG
        if (f.msg_type == JETLINK_MSG_VISION_RESULT && s_tt_vision_claimed) {
            s_bench_vr       = f;
            s_bench_vr_tick  = s_last_rx_tick;
            s_bench_vr_valid = 1u;
            break; /* TT owner 消费 RESULT，SiLink 不得截走 */
        }
#else
        if (f.msg_type == JETLINK_MSG_VISION_RESULT) {
            s_bench_vr       = f;
            s_bench_vr_tick  = s_last_rx_tick;
            s_bench_vr_valid = 1u;
        }
#endif
#endif
#if GC1_WITH_SINGLE_ITEM
        if (SiLink_StoreFrame(&f,s_last_rx_tick)) { break; }
#endif
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
        /* FIELD_LIGHT 构建由 FieldLink 统一消费 UI_START(0x30) 与 0x51。 */
        if (f.msg_type == JETLINK_MSG_FIELD_NAV_WAYPOINTS ||
            f.msg_type == JETLINK_MSG_UI_START_REQUEST) {
            FieldLink_OnFrame(&f, s_last_rx_tick);
            break;
        }
#endif
#if !defined(GC1_FIELD_LIGHT) || !GC1_FIELD_LIGHT
        if (f.msg_type == JETLINK_MSG_UI_START_REQUEST &&
            f.payload_len == JETLINK_UI_START_PAYLOAD_LEN) {
            if (s_ctrl_ready) { s_ctrl_overflow++; }   /* 槽满：不覆盖旧请求 */
            else { s_ctrl_frame = f; s_ctrl_ready = 1; }
            break;
        }
#endif
        s_last_frame  = f;
        s_frame_ready = 1;
        break;
    case JETLINK_RX_ERR_CRC:     s_stat[JETLINK_STAT_ERR_CRC]++; break;
    case JETLINK_RX_ERR_VERSION: s_stat[JETLINK_STAT_ERR_VER]++; break;
    case JETLINK_RX_ERR_LEN:     s_stat[JETLINK_STAT_ERR_LEN]++; break;
    default: break;              /* JETLINK_RX_MORE：帧未收完 */
    }
#else
    /* 常规构建：逐字节直接写入 s_last_frame（不额外占用临时帧） */
    JetLinkRxStatus_t st = JetLink_FeedByte(s_rx_byte, &s_last_frame);
    switch (st) {
    case JETLINK_RX_OK:
        s_frame_ready  = 1;
        s_last_rx_tick = HAL_GetTick();
        s_stat[JETLINK_STAT_OK]++;
        break;
    case JETLINK_RX_ERR_CRC:     s_stat[JETLINK_STAT_ERR_CRC]++; break;
    case JETLINK_RX_ERR_VERSION: s_stat[JETLINK_STAT_ERR_VER]++; break;
    case JETLINK_RX_ERR_LEN:     s_stat[JETLINK_STAT_ERR_LEN]++; break;
    default: break;              /* JETLINK_RX_MORE：帧未收完 */
    }
#endif
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);   /* 重武装下一字节 */
#endif
}

void JetLink_OnUartError(void)
{
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    /* FIELD_LIGHT 走 DMA1_Stream1 循环接收，不启用 EIE，不在此清解析器 */
    return;
#else
    /* HAL 出错默认中止 Receive_IT，必须重武装；
       链路抖动后复位解析器，避免半帧状态残留 */
    JetLink_Reset();
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
#endif
}

#if !defined(GC1_FIELD_LIGHT) || !GC1_FIELD_LIGHT
/* 请求窗口推进（Poll 每轮调用；任务上下文）：elapsed 更新 + 到期关闭。
   到期后 req_pending=0 → 迟到 RESULT 转判 REJ_NO_REQ（超时禁止继续抓放）。
   rto 只统计“零响应”窗口（窗口内一个匹配 RESULT 都没收到）；
   正常情况（视觉持续回帧直到 deadline）不涨 rto（一请求多响应直到超时）。 */
static void gate_advance(void)
{
    if (s_gate_ctx.req_pending == 0u) { return; }
    uint32_t el = HAL_GetTick() - s_req_sent_tick;
    s_gate_ctx.req_elapsed_ms = (el > 0xFFFFu) ? (uint16_t)0xFFFFu : (uint16_t)el;
    if (el > (uint32_t)s_gate_ctx.req_deadline_ms) {
        s_gate_ctx.req_pending = 0u;
        if (s_req_answered == 0u) { s_stat[JETLINK_STAT_REQ_TO]++; }
    }
}
#endif

int JetLink_Poll(JetLinkFrame_t *out)
{
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    (void)out;
    /* XAUT 式 Circular DMA 消费：把 DMA1_Stream1 512B 环全部新字节直接喂给极简 4 帧协议 FieldLink。 */
    if ((DMA1_Stream1->CR & DMA_SxCR_EN) == 0u ||
        (s_huart->Instance->CR3 & USART_CR3_DMAR) == 0u) {
        jetlink_start_dma_rx();
        s_rx_rearm_cnt++;
        Dbg_Printf("[FL] dma rearm #%lu sr=0x%lx cr3=0x%lx\r\n",
                   (unsigned long)s_rx_rearm_cnt,
                   (unsigned long)s_huart->Instance->SR,
                   (unsigned long)s_huart->Instance->CR3);
    }
    {
        const uint32_t now = HAL_GetTick();
        for (uint16_t budget = 0u; budget < JETLINK_DMA_RX_LEN; budget++) {
            const uint16_t ndtr = (uint16_t)(DMA1_Stream1->NDTR & 0xFFFFu);
            const uint16_t wr = (ndtr <= JETLINK_DMA_RX_LEN)
                              ? (uint16_t)((JETLINK_DMA_RX_LEN - ndtr) & (JETLINK_DMA_RX_LEN - 1u))
                              : s_dma_rx_rd;
            if (s_dma_rx_rd == wr) { break; }
            const uint8_t b = s_dma_rx_buf[s_dma_rx_rd];
            s_dma_rx_rd = (uint16_t)((s_dma_rx_rd + 1u) & (JETLINK_DMA_RX_LEN - 1u));
            s_rx_bytes++;
            s_rx_tail[s_rx_tail_idx & 7u] = b;
            s_rx_tail_idx++;
            FieldLink_FeedByte(b, now);
        }
        const uint32_t sr = s_huart->Instance->SR;
        if ((sr & USART_SR_ORE) != 0u) {
            volatile uint32_t dr = s_huart->Instance->DR;
            (void)dr;
            s_rx_ore_cnt++;
        }
        FieldLinkStats_t st;
        FieldLink_GetStats(&st);
        if (st.rx_ok == 0u && (uint32_t)(now - s_rx_diag_ms) >= 5000u) {
            s_rx_diag_ms = now;
            uint8_t t[8];
            for (uint8_t i = 0u; i < 8u; i++) {
                t[i] = s_rx_tail[(uint8_t)(s_rx_tail_idx + i) & 7u];
            }
            uint32_t h0 = ((uint32_t)t[0] << 24) | ((uint32_t)t[1] << 16)
                        | ((uint32_t)t[2] << 8)  | (uint32_t)t[3];
            uint32_t h1 = ((uint32_t)t[4] << 24) | ((uint32_t)t[5] << 16)
                        | ((uint32_t)t[6] << 8)  | (uint32_t)t[7];
            Dbg_Printf("[FL] d0 b=%lu s=%x r=%x n=%u h=%08lx%08lx\r\n",
                       (unsigned long)s_rx_bytes,
                       (unsigned)(sr & 0xFFFFu),
                       (unsigned)(s_huart->Instance->BRR & 0xFFFFu),
                       (unsigned)(DMA1_Stream1->NDTR & 0xFFFFu),
                       (unsigned long)h0, (unsigned long)h1);
        }
    }
    return 0;
#else
    gate_advance();
    JetLinkFrame_t snap;
    if (!s_frame_ready) { return 0; }

    /* s_last_frame 由 USART3 ISR 写、任务读：短暂屏蔽 USART3 中断取快照防撕裂。
       拷贝 ~71B 仅数 µs，远小于 115200 单字节 ≈87µs，不会丢字节或触发 ORE。 */
    HAL_NVIC_DisableIRQ(USART3_IRQn);
    snap          = s_last_frame;
    s_frame_ready = 0;
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    if (out) { *out = snap; }

    /* 仅按 msg_type 分类计数；业务分发（HB 刷新 / RESULT 门槛）在 JetLink_OnFrame */
    switch (snap.msg_type) {
    case JETLINK_MSG_HEARTBEAT:      s_stat[JETLINK_STAT_HEARTBEAT]++; break;
    case JETLINK_MSG_VISION_RESULT:  s_stat[JETLINK_STAT_RESULT]++;    break;
    case JETLINK_MSG_VISION_REQUEST: s_stat[JETLINK_STAT_REQUEST]++;   break;
    default:                         s_stat[JETLINK_STAT_OTHER]++;     break;
    }
    return 1;
#endif
}

uint32_t JetLink_GetLastRxTick(void)
{
    return s_last_rx_tick;
}

uint32_t JetLink_GetStat(uint8_t which)
{
    return (which < JETLINK_STAT_NUM) ? s_stat[which] : 0u;
}

/* ---- 帧业务分发实现 ---- */
void JetLink_OnFrame(const JetLinkFrame_t *f)
{
    if (!f) { return; }

    if (f->msg_type == JETLINK_MSG_HEARTBEAT) {
        JetLinkHeartbeat_t hb;
        if (JetLink_DecodeHeartbeat(f, &hb)) {
#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT) && defined(__arm__)
            const uint32_t hb_irq = __get_PRIMASK();
            __disable_irq();
#endif
            s_hb       = hb;
            s_hb_valid = 1;
            s_hb_tick  = HAL_GetTick();
            /* 会话代际跟踪：门槛用最新 HB 的 session_id（Jetson 重启即旧结果作废） */
            s_gate_ctx.jetson_session_id = hb.session_id;
#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT) && defined(__arm__)
            __set_PRIMASK(hb_irq);
#endif
        }
    } else if (f->msg_type == JETLINK_MSG_VISION_RESULT) {
        JetLinkVisionResult_t vr;
        if (JetLink_DecodeVisionResult(f, &vr)) {
            if (s_gate_ctx.req_pending != 0u &&
                f->sequence == s_gate_ctx.req_sequence) {
                s_req_answered = 1u;   /* 窗口内已收到匹配响应 */
            }
            JetLinkGateResult_t g = JetLink_CheckGraspGate(f, &vr, &s_gate_ctx);
            s_last_gate = g;
            if (g == JETLINK_GATE_OK) { s_stat[JETLINK_STAT_GATE_OK]++; }
            else                      { s_stat[JETLINK_STAT_GATE_REJ]++; }
        }
    }
#if defined(GC1_NAV) && GC1_NAV
    else if (f->msg_type >= 0x40u && f->msg_type <= 0x48u && f->payload_len == 64u &&
             f->version == JETLINK_VERSION) {
        /* 固定schema：41/42/43/45/48下行且flags=2；46位姿为MCU上行。
         * 完整帧交owner核方向，不能把远端位姿写入MCU采样账。 */
        (void)NavRouteOwner_OnWireFrame(f);
    }
#endif
    /* 其他 msg_type：Poll 已按类型计数，业务不处理 */
}

int JetLink_GetHb(JetLinkHeartbeat_t *out)
{
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    FieldLinkStats_t st;
    FieldLink_GetStats(&st);
    if (st.rx_ok == 0u) { return 0; }
    if (out) {
        memset(out, 0, sizeof(*out));
        out->role         = JETLINK_ROLE_JETSON;
        out->run_state    = JETLINK_RUN_READY;
        out->session_id   = 1u;
        out->health_flags = (uint16_t)(JETLINK_HBFLAG_PROTOCOL_LINK | JETLINK_HBFLAG_UART
                                       | (st.cam_ok ? JETLINK_HBFLAG_BUS : 0u));
    }
    return 1;
#else
    if (!s_hb_valid) { return 0; }
    if (out) { *out = s_hb; }
    return 1;
#endif
}

int JetLink_GetHbOnline(uint32_t now_ms)
{
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    return FieldLink_IsOnline(now_ms) ? 1 : 0;
#else
    return JetLink_IsHbOnline(now_ms, s_hb_tick);
#endif
}

#if GC1_DBG04_MODE == 1 || GC1_TT_LEG || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
#if defined(GC1_TT_LEG) && GC1_TT_LEG
void JetLink_ClaimTtVision(bool claimed)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    s_tt_vision_claimed = claimed ? 1u : 0u;
    s_bench_vr_valid = 0u;
    memset(&s_bench_vr, 0, sizeof(s_bench_vr));
    s_bench_vr_tick = 0u;
    __set_PRIMASK(irq);
}
#endif

int JetLink_GetLastVision(JetLinkVisionResult_t *out, uint16_t *seq, uint32_t *tick)
{
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    FieldVisionObs_t obs;
    if (!FieldLink_GetVisionObs(&obs)) { return 0; }
    if (out) {
        memset(out, 0, sizeof(*out));
        out->status           = obs.found ? JETLINK_ST_SUCCESS : JETLINK_ST_NO_TARGET;
        out->coordinate_frame = JETLINK_FRAME_CAMERA;
        out->algorithm_source = 2u;
        out->detected_class   = obs.detected_class;
        out->dx               = (int32_t)obs.dx_px;
        out->dy               = (int32_t)obs.dy_px;
        out->confidence       = obs.confidence;
        out->frame_age_ms     = obs.frame_age_ms;
        out->session_id       = 1u;
        out->coord_mode       = JETLINK_COORD_PIXEL_CENTER;
        out->align_stage      = obs.align_stage;
    }
    if (seq)  { *seq  = (s_req_seq != 0u) ? s_req_seq : 1u; }
    if (tick) { *tick = obs.rx_tick_ms; }
    return 1;
#else
#if defined(GC1_TT_LEG) && GC1_TT_LEG
    if (!s_tt_vision_claimed) { return 0; }
#endif
    if (!s_bench_vr_valid) { return 0; }
    JetLinkFrame_t f;
    JetLinkVisionResult_t vr;
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    f = s_bench_vr;
    const uint32_t tk = s_bench_vr_tick;
    __set_PRIMASK(irq);
    if (!JetLink_DecodeVisionResult(&f, &vr)) { return 0; }
    if (out)  { *out = vr; }
    if (seq)  { *seq = f.sequence; }
    if (tick) { *tick = tk; }
    return 1;
#endif
}
#endif

#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
bool Arm03Control_ReadReady(Arm03Source_t source, uint16_t session)
{
    uint64_t epoch = 0u;
#if defined(__arm__)
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
#endif
    /* Both reader and HB publisher use the same short critical section.
     * No UART, logging, allocation, or delay while interrupts are masked. */
    bool ready = Arm03_GetControlEpoch(&epoch) && epoch != 0u && s_hb_valid &&
                 s_hb.session_id != 0u && JetLink_IsHbOnline(HAL_GetTick(), s_hb_tick);
    if (source == ARM03_SCREEN) {
        ready = ready && (session == 0u || session == s_hb.session_id);
    } else if (source == ARM03_PA5 || source == ARM03_BENCH) {
        ready = ready && session == 1u;
    } else { ready = false; }
#if defined(__arm__)
    __set_PRIMASK(irq);
#endif
    return ready;
}
#endif

JetLinkGateResult_t JetLink_GetLastGate(void)
{
    return s_last_gate;
}

void JetLink_SetGateCtx(const JetLinkGateCtx_t *ctx)
{
    if (ctx) { s_gate_ctx = *ctx; }
}

/* ---- 发送侧实现：REQUEST 发送器 + 场景命令 ---- */

int JetLink_SendRequest(const JetLinkRequestParams_t *p)
{
    if (p == NULL) { return 0; }
    if (++s_req_seq == 0u) { s_req_seq = 1u; }
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    /* 极简无锁直连：只更新视觉需求邮箱，由 JetsonLinkTask 随 0x01 统一帧发出（零跨任务串口阻塞、不碰 s_gate_ctx）；
     * profile=254 时用 target_class 高 4 位携带持料颜色 target_index (1..6)、低 4 位保持目标环号 (1..3)。 */
    uint8_t vmode = (p->vision_task == JETLINK_TASK_RING) ? 2u
                  : ((p->profile_id == 252u) ? 3u : 1u);
    uint8_t tcls = p->target_class;
    if (p->profile_id == 254u || p->profile_id == 250u ||
        p->profile_id == 2u || p->profile_id == 12u) {
        tcls = (uint8_t)((p->target_class & 0x0Fu) | ((p->target_index & 0x0Fu) << 4));
    }
    FieldLink_SetVisionWant(vmode, tcls, p->profile_id);
    s_stat[JETLINK_STAT_REQ_TX]++;
    return 1;
#else
    uint8_t buf[JETLINK_REQ_FRAME_LEN];
    JetLinkRequestParams_t pp;
    uint16_t n;

    pp = *p;
    pp.uptime_ms = HAL_GetTick();   /* 仅日志字段；重发时须冻结首帧值 */

    n = JetLink_EncodeVisionRequest(&pp, s_req_seq, buf, sizeof(buf));
    if (n == 0u) { return 0; }

    /* 阻塞发送 ~2.4ms@115200（任务上下文；HAL gState 自身防并发，RX IT 不受影响） */
    if (HAL_UART_Transmit(s_huart, buf, n, 50u) != HAL_OK) {
        s_stat[JETLINK_STAT_REQ_FAIL]++;
        return 0;
    }

    /* 登记请求窗口（同一时刻最多 1 个未完成请求——新请求直接覆盖旧窗口；
       session 由 OnFrame 的 HB 分支持续跟踪，不在此快照，避免跨任务读 HB 结构体） */
    s_req_sent_tick = HAL_GetTick();
    s_req_answered  = 0u;
    s_gate_ctx.req_pending     = 1u;
    s_gate_ctx.req_sequence    = s_req_seq;
    s_gate_ctx.req_deadline_ms = p->deadline_ms;
    s_gate_ctx.req_elapsed_ms  = 0u;
    s_stat[JETLINK_STAT_REQ_TX]++;
    return 1;
#endif
}

int JetLink_SendVisionMode(uint8_t mode)
{
    if (mode > JETLINK_VMODE_TURNTABLE) { return 0; }
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    uint8_t m = 0u;
    if (mode == JETLINK_VMODE_MAT || mode == JETLINK_VMODE_MAT_ORDER) { m = 1u; }
    else if (mode == JETLINK_VMODE_RING)      { m = 2u; }
    else if (mode == JETLINK_VMODE_TURNTABLE) { m = 3u; }
    FieldLink_SetVisionWant(m, 0u, (m == 3u) ? 252u : 0u);
    return 1;
#else
    static const char *const name[] = { "idle", "mat", "ring", "mat_order", "turntable" };
    char line[24];
    int n;

    n = snprintf(line, sizeof(line), "V|mode|%s\n", name[mode]);
    if (n <= 0 || (size_t)n >= sizeof(line)) { return 0; }

    /* 视觉侧为 512B 滚动窗口 regex 匹配（vision_common.LineOut.poll_command），
       无特定终止符要求；按文档发一行 '\n' 结尾 */
    if (HAL_UART_Transmit(s_huart, (uint8_t *)line, (uint16_t)n, 50u) != HAL_OK) { return 0; }
    return 1;
#endif
}

/* ---- 显示推送：任务码/计数 ASCII 行 ----
   节流策略（读码即发/变更即发/1Hz 保活）由调用方（JetsonLinkTask）实现；
   本层只做「构造 + 阻塞发送」，单行 <25B ≈ 2ms@115200。 */
int JetLink_SendDisplayTc(const char *code15)
{
    char line[24];
    int n;

    if (code15 == NULL) { return 0; }
    n = snprintf(line, sizeof(line), "V|tc|%s\n", code15);
    if (n <= 0 || (size_t)n >= sizeof(line)) { return 0; }
    if (HAL_UART_Transmit(s_huart, (uint8_t *)line, (uint16_t)n, 50u) != HAL_OK) { return 0; }
    return 1;
}

int JetLink_SendDisplayStat(uint8_t grasp, uint8_t place)
{
    char line[24];
    int n;

    n = snprintf(line, sizeof(line), "V|stat|%u|%u\n", (unsigned)grasp, (unsigned)place);
    if (n <= 0 || (size_t)n >= sizeof(line)) { return 0; }
    if (HAL_UART_Transmit(s_huart, (uint8_t *)line, (uint16_t)n, 50u) != HAL_OK) { return 0; }
    return 1;
}

uint16_t JetLink_GetPendingReqSeq(void)
{
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    return (s_req_seq != 0u) ? s_req_seq : 1u;
#else
    return (s_gate_ctx.req_pending != 0u) ? s_gate_ctx.req_sequence : 0u;
#endif
}

void JetLink_SetAllowedCoordMask(uint8_t mask)
{
    s_gate_ctx.allowed_coord_mask = mask;
}

/* ============================================================================
 * 启动链路：控制槽取出 + ARM03_STATE 发送
 * ========================================================================== */

#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)

/* 取走控制待取槽里的启动请求（任务上下文）。返回 1 = 取到并已解码到 *out；
 * 0 = 无新请求。解码失败也算"已取走"（不阻塞后续请求），但返回 0 并计 OTHER。
 * 槽在 ISR 侧置位、任务侧清位：这里短暂屏蔽 USART3 中断取快照防撕裂。 */
int JetLink_TakeUiStart(JetLinkUiStart_t *out)
{
    JetLinkFrame_t f;
    if (!s_ctrl_ready) { return 0; }

    HAL_NVIC_DisableIRQ(USART3_IRQn);
    f = s_ctrl_frame;
    s_ctrl_ready = 0;
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    if (JetLink_DecodeUiStart(&f, &s_ui_start) == 0) {
        s_stat[JETLINK_STAT_OTHER]++;
        s_ui_start_valid = 0;
        return 0;
    }
    s_ui_start_valid = 1;
    s_stat[JETLINK_STAT_OTHER]++;        /* 0x30 归入 OTHER 统计 */
    if (out) { *out = s_ui_start; }
    return 1;
}

/* 槽溢出计数（任务侧用它报 BUSY；不覆盖旧请求） */
uint32_t JetLink_GetCtrlOverflow(void) { return s_ctrl_overflow; }

/* 最近一条已解码的启动请求（供控制台/诊断只读查询） */
int JetLink_GetLastUiStart(JetLinkUiStart_t *out)
{
    if (!s_ui_start_valid) { return 0; }
    if (out) { *out = s_ui_start; }
    return 1;
}

/* 发送一帧 ARM03_STATE（48B payload）。消费方 = JetsonLinkTask（与其它帧同一发送者，
 * 满足"单串口所有者"）；返回 1 = 已写出，0 = 参数错/发送失败。 */
int JetLink_SendArm03State(const JetLinkArm03State_t *p)
{
    uint8_t buf[JETLINK_ARM03_STATE_FRAME_LEN];
    uint16_t n;

    if (p == NULL) { return 0; }
    s_state_seq++;                                  /* 状态流自增 u16，允许回绕 */
    n = JetLink_EncodeArm03State(p, s_state_seq, buf, (uint16_t)sizeof(buf));
    if (n == 0u) { return 0; }
    if (HAL_UART_Transmit(s_huart, buf, n, 50u) != HAL_OK) { return 0; }
    return 1;
}

/* 当前控制会话令牌是否已绑定（供状态帧填 controller_epoch；未绑定不伪造） */
int JetLink_GetBoundControlEpoch(uint64_t *out)
{
    return Arm03_GetControlEpoch(out) ? 1 : 0;
}

/* 在 MCU 侧绑定控制会话令牌（唯一入口，只在初始化阶段调一次）。 */
int JetLink_BindControlEpochUart(uint64_t epoch)
{
    return JetLink_BindControlEpoch(epoch) ? 1 : 0;
}

#endif /* GC1_DBG03_MODE != 0 */
