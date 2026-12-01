/**
 * @file dm4310.h
 * @brief 达妙 DM-J4310P-2EC 回转电机 CAN 驱动（θ 轴，位置速度模式）
 *
 * CAN1 PD0(RX)/PD1(TX) AF9 1Mbps：底层由 CubeMX 生成（can.c/hcan1 + MX_CAN1_Init + MspInit），
 * 本模块复用 extern hcan1，DM_Init 仅补全通滤波与启动。
 * 达妙位置速度模式帧表（CAN ID 须带 0x100 模式前缀，即 0x100 + motor_id = 0x101；
 * 对应官方例程 dm_motor_drv.c 的 MIT=0x000 / POS=0x100 / SPD=0x200 模式偏移）：
 *   使能 ID=0x101 数据 FF×7+FC（失能 FD / 存零 FE / 清错 FB）
 *   位置速度指令 ID=0x101 数据 float位置rad 小端内存序 + float速度rad/s 小端内存序
 *   反馈标准ID=0x00/0x01，D0高4位状态/低4位电机号，D1:D2为位置uint16大端。
 * 角度/角速度均为电机侧；本车外部机械减速比2:1，塔台角度=电机角度/2。
 * 驱动收发不做减速换算，已用电机侧角度标定的参数不可再乘2。
 */
#ifndef DRIVERS_DM4310_DM4310_H
#define DRIVERS_DM4310_DM4310_H

#include <stdbool.h>
#include <stdint.h>

void DM_Init(void);                                /* 复用 CubeMX hcan1：全通滤波 + Start */
bool DM_ClearErr(void);                            /* FF*7+FB 清错（官方例程同款；无错时为无害 no-op） */
bool DM_BindPositionFrame(int32_t turns);
int32_t DM_PositionFrameTurns(void);
bool DM_PositionFrameConfirmed(void);
bool DM_RequestFeedback(void); /* 只查询，回包仍由既有CAN RX0解析。 */
bool DM_Enable(void);                              /* FF*7+FC 使能 */
bool DM_Disable(void);                             /* FF*7+FD 失能 */
bool DM_SaveZero(void);                            /* FF*7+FE 固化 DMTool 零点（上电发一次）*/
bool DM_PositionInRange(float deg); /* 当前会话帧下目标是否在电机位置域内；不发帧 */
bool DM_SetPosDeg(float deg, float speed_deg_s);   /* 位置速度指令 ID=0x101（deg→rad 内存序）*/
bool DM_PollPosDeg(float *deg_out);                /* SINGLE_ITEM查询新IRQ快照；其他组合沿旧FIFO轮询 */
#if (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
typedef struct {
    uint32_t generation,sampled_ms;
    float theta_deg;
    uint8_t motor_status,valid;
} DmFeedbackSnapshot_t;
typedef struct { uint32_t tx_fault_count,can_error; uint8_t tx_pending; } DmTransportSnapshot_t;
/* SINGLE_ITEM由CAN1 RX0 IRQ唯一解析/发布真实帧；任务只读同一快照。
 * sampled_ms为接收IRQ的原HAL时刻；复读不Pop FIFO、不加代次、不续龄。
 * JOG可用原300ms合同内真实快照，不能用上次目标或过期角度当位置。 */
bool DM_GetFeedbackSnapshot(DmFeedbackSnapshot_t *out);
bool DM_InspectTransport(DmTransportSnapshot_t *out);
#endif

#endif /* DRIVERS_DM4310_DM4310_H */
