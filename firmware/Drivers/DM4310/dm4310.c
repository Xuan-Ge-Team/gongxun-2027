/**
 * @file dm4310.c
 * @brief 达妙 DM-J4310P-2EC CAN 驱动实现（θ 回转，位置速度模式）
 *
 * 复用 CubeMX 生成的 hcan1（CAN1 PD0/PD1 AF9 1Mbps，HAL_CAN_Init 与 GPIO/NVIC
 * 由 MX_CAN1_Init + HAL_CAN_MspInit 完成）；DM_Init 仅补全通滤波与启动，
 * SINGLE_ITEM 模式下由 RX0 IRQ 收帧。
 * 位置速度指令与特殊命令帧（FC/FD/FE/FB）均使用 0x100+ID（0x101）前缀，
 * float 按小端内存序直传，发送采用三邮箱重试。详见 dm4310.h。
 */
#include "dm4310.h"
#include "main.h"              /* Error_Handler */
#include "can.h"               /* extern hcan1（CubeMX 生成，MX_CAN1_Init 已在 main.c 调用）*/
#include <math.h>
#include <string.h>            /* memcpy */

static int32_t s_position_frame_turns;
static bool s_position_frame_bound;

#define DM_CAN_ID  0x01u                /* 达妙电机 CAN ID（单电机总线）*/
#if (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
static volatile DmFeedbackSnapshot_t s_feedback_snapshot;
static uint32_t s_tx_fault_count;
static uint32_t s_poll_generation;
static volatile uint32_t s_rx_overrun_count;
#endif
#define DM_ID_POS  (0x100u + DM_CAN_ID) /* 0x101 位置速度指令 ID；特殊命令帧（FC/FD/FE/FB）
                                           也使用此前缀（对应官方例程 motor_id + mode_id） */

/* 参照官方 bsp_can.c canx_send_data()：三邮箱依次尝试发送，避免邮箱暂满时丢失使能等单发命令。 */
static bool dm_cmd(uint32_t id, const uint8_t *d, uint8_t size)
{
    CAN_TxHeaderTypeDef h = {0};
    uint32_t mb = 0;
    h.StdId = id; h.IDE = CAN_ID_STD; h.RTR = CAN_RTR_DATA; h.DLC = size;
#if (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
    /* 三邮箱满时给硬件一次发送机会；不调用AddTx造出锁存PARAM错误。
     * 沿原三次尝试，至多等两次1ms；CAN接收IRQ在等待期间照常服务。 */
    for (unsigned attempt = 0; attempt < 3u; attempt++) {
        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 0u) {
            if (HAL_CAN_AddTxMessage(&hcan1, &h, d, &mb) == HAL_OK) { return true; }
            break;  /* 有邮箱仍发送失败是真错误，不靠重试改写原因。 */
        }
        if (attempt < 2u) { HAL_Delay(1u); }
    }
    s_tx_fault_count++;
    return false;
#else
    if (HAL_CAN_AddTxMessage(&hcan1, &h, d, &mb) == HAL_OK) { return true; }
    if (HAL_CAN_AddTxMessage(&hcan1, &h, d, &mb) == HAL_OK) { return true; }
    bool sent=HAL_CAN_AddTxMessage(&hcan1, &h, d, &mb) == HAL_OK;
    return sent;
#endif
}

static bool dm_ctrl(uint8_t tail)
{
    uint8_t d[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, tail};
    return dm_cmd(DM_ID_POS, d, 8u);
}

void DM_Init(void)
{
    s_position_frame_turns=0; s_position_frame_bound=false;
    /* CAN1 已由 CubeMX MX_CAN1_Init(hcan1) + MspInit(GPIO PD0/PD1 AF9 + NVIC) 初始化，
       此处只补 CubeMX 未做的：全通滤波 + Start（勿重复 HAL_CAN_Init / 勿建第二句柄）*/
    CAN_FilterTypeDef f = {0};
    f.FilterIdHigh         = 0;
    f.FilterIdLow          = 0;
    f.FilterMaskIdHigh     = 0;
    f.FilterMaskIdLow      = 0;   /* 全收（单电机总线无需仲裁）*/
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterBank           = 0;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterActivation     = CAN_FILTER_ENABLE;
    f.SlaveStartFilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK) { Error_Handler(); }
    if (HAL_CAN_Start(&hcan1) != HAL_OK) { Error_Handler(); }
#if (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
    s_feedback_snapshot = (DmFeedbackSnapshot_t){0};
    s_poll_generation = 0u;
    s_rx_overrun_count = 0u;
    s_tx_fault_count = 0u;
    if (HAL_CAN_ActivateNotification(&hcan1,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN) != HAL_OK) { Error_Handler(); }
#endif
}

/* 官方motor-sdk refresh_motor_status：仅请求状态，不使能/清错/改变位置目标。 */
bool DM_RequestFeedback(void)
{
    const uint8_t request[8] = {DM_CAN_ID, 0u, 0xCCu, 0u};
    return dm_cmd(0x7FFu, request, 4u);
}

bool DM_ClearErr(void) { return dm_ctrl(0xFB); }   /* 官方例程 clear_err() 同款尾字节 */
bool DM_Enable(void)   { return dm_ctrl(0xFC); }
bool DM_Disable(void)  { return dm_ctrl(0xFD); }
bool DM_SaveZero(void) { return dm_ctrl(0xFE); }

/* 显式会话标定：raw = canonical + turns*360。无自动wrap/存零/电机输出。
 * 只由Arm03 WAIT的确认入口调用；整次会话冻结，重复同值幂等。 */
bool DM_BindPositionFrame(int32_t turns)
{
    if (turns < -4 || turns > 4) { return false; } /* 两侧±12.5rad可表示域 */
    if (s_position_frame_bound) { return turns==s_position_frame_turns; }
    s_position_frame_turns=turns; s_position_frame_bound=true;
    return true;
}
int32_t DM_PositionFrameTurns(void) { return s_position_frame_turns; }
bool DM_PositionFrameConfirmed(void) { return s_position_frame_bound; }

static float dm_position_rad(float deg)
{
    return (deg + (float)s_position_frame_turns * 360.0f) * 0.017453293f;
}

bool DM_PositionInRange(float deg)
{
    const float p = dm_position_rad(deg);
    return isfinite(p) && p >= -12.5f && p <= 12.5f;
}

bool DM_SetPosDeg(float deg, float speed_deg_s)
{
    if (!DM_PositionInRange(deg)) { return false; }
    float p = dm_position_rad(deg);         /* 与发送前检查使用同一会话帧 */
    float v = speed_deg_s * 0.017453293f;
    uint8_t d[8];
    memcpy(d, &p, 4);                      /* float 小端内存序直传（参照 XAUT tower.c）*/
    memcpy(d + 4, &v, 4);
    return dm_cmd(DM_ID_POS, d, 8u);
}

static bool dm_decode_feedback(const CAN_RxHeaderTypeDef *header,const uint8_t d[8],float *deg_out)
{
    const CAN_RxHeaderTypeDef h=*header;
    /* Only an entire standard data frame can provide the packed position.
     * A short/RTR frame otherwise exposes uninitialised bytes as fresh angle. */
    if (h.IDE != CAN_ID_STD || h.RTR != CAN_RTR_DATA || h.DLC != 8u) { return false; }

    /* 反馈帧 ID（官方 u2can 例程 damiao.h receive() 同款两分支）：
       Master ID=0x00 时电机以 ID 0x000 发反馈（电机号在 D0 低 4 位）；
       Master ID≠0 时以电机 CAN ID 发送。本机 Master ID=0x00（DMTool 实读）。 */
    uint8_t motor_id;
    if (h.StdId == 0x000u)         { motor_id = (uint8_t)(d[0] & 0x0Fu); }
    else if (h.StdId == DM_CAN_ID) { motor_id = DM_CAN_ID; }
    else                           { return false; }
    if (motor_id != DM_CAN_ID)     { return false; }

    /* 反馈数据布局（与官方例程一致）：D0[7:4]=ERR，D0[3:0]=电机号，
       D1..D2 = 位置 uint16 大端；位置 = uint_to_float(q, -PMAX, +PMAX, 16)，
       其中 PMAX = 12.5 rad（对应 DMTool 参数配置）。 */
    uint16_t q = (uint16_t)(((uint16_t)d[1] << 8) | d[2]);
    float rad = ((float)q / 65535.0f) * 25.0f - 12.5f;   /* 2*PMAX = 25 rad */
    if (deg_out != NULL) { *deg_out = rad * 57.2957795f; }
    return true;
}
bool DM_PollPosDeg(float *deg_out)
{
#if (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
    /* 兼容旧“有新帧”查询；接收只由IRQ解析。读取不抢走实际反馈快照。 */
    DmFeedbackSnapshot_t sample;
    if (!DM_GetFeedbackSnapshot(&sample) || sample.generation == s_poll_generation) { return false; }
    s_poll_generation = sample.generation;
    if (deg_out != NULL) { *deg_out = sample.theta_deg; }
    return true;
#else
    CAN_RxHeaderTypeDef h; uint8_t d[8];
    if(HAL_CAN_GetRxFifoFillLevel(&hcan1,CAN_RX_FIFO0)==0) { return false; }
    if(HAL_CAN_GetRxMessage(&hcan1,CAN_RX_FIFO0,&h,d)!=HAL_OK) { return false; }
    float raw;
    if (!dm_decode_feedback(&h,d,&raw)) { return false; }
    if (deg_out) { *deg_out=raw-(float)s_position_frame_turns*360.0f; }
    return true;
#endif
}
#if (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
    if (can != &hcan1) { return; }
    /* IRQ及时收帧，避免30ms发/120ms读挤满深度3的FIFO。
     * 只解析已有最多3帧，不发命令、不调用RTOS、不推进业务。 */
    for (unsigned i = 0; i < 3u && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0); i++) {
        CAN_RxHeaderTypeDef header;
        uint8_t data[8];
        float deg;
        if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, data) != HAL_OK) {
            s_feedback_snapshot.valid = 0u;
            break;
        }
        if (!dm_decode_feedback(&header, data, &deg)) { continue; }
        if (s_feedback_snapshot.generation == UINT32_MAX) { s_feedback_snapshot.valid = 0u; continue; }
        s_feedback_snapshot = (DmFeedbackSnapshot_t){
            .generation=s_feedback_snapshot.generation+1u, .sampled_ms=HAL_GetTick(),
            .theta_deg=deg, .motor_status=(uint8_t)(data[0]>>4),
            .valid=HAL_CAN_GetError(can)==0u};
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *can)
{
    if (can != &hcan1) { return; }
    s_feedback_snapshot.valid = 0u;
    if ((HAL_CAN_GetError(can) & HAL_CAN_ERROR_RX_FOV0) != 0u) { s_rx_overrun_count++; }
    /* FIFO丢帧不重启CAN/不改State；HAL已清硬件FOV，只清这个单独的历史错误。
     * 被溢出污染的快照仍无效，下一帧真实IRQ才重新发布。其他错误不清。 */
    if (HAL_CAN_GetError(can) == HAL_CAN_ERROR_RX_FOV0) { (void)HAL_CAN_ResetError(can); }
}

bool DM_GetFeedbackSnapshot(DmFeedbackSnapshot_t *out)
{
    if(!out) { return false; }
#if defined(__arm__) || defined(__thumb__)
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
#endif
    *out=s_feedback_snapshot;
#if defined(__arm__) || defined(__thumb__)
    __set_PRIMASK(primask);
#endif
    out->theta_deg -= (float)s_position_frame_turns*360.0f;
    return out->valid!=0;
}
bool DM_InspectTransport(DmTransportSnapshot_t *out)
{
    if(!out) { return false; }
    *out=(DmTransportSnapshot_t){.tx_fault_count=s_tx_fault_count,
        .can_error=HAL_CAN_GetError(&hcan1),.tx_pending=HAL_CAN_GetTxMailboxesFreeLevel(&hcan1)!=3};
    return true;
}
#endif
