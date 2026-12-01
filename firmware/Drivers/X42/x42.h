#ifndef DRIVERS_X42_X42_H
#define DRIVERS_X42_X42_H

#include <stdint.h>
#include "motorbus.h"

/* X42S 第二代 Emm 固件驱动：帧构造 + USART1 发送（DMA）
   帧格式：地址 | 功能码 | 参数... | 0x6B（固定帧尾）
   ACK 格式：地址 | 功能码 | 0x02 | 0x6B（4 字节）
   方向：0 = CW，非 0 = CCW（官方定义；四轮实际转向符号需实测确认）
   速度单位：RPM（0-5000）；加速度 0-255，0 = 直接启动 */

/* 功能码 */
#define X42_CMD_ENABLE      0xF3  /* 使能控制 */
#define X42_CMD_VELOCITY    0xF6  /* 速度模式 */
#define X42_CMD_POSITION    0xFD  /* 位置模式 */
#define X42_CMD_STOP        0xFE  /* 立即停止 */
#define X42_CMD_SYNC        0xFF  /* 多机同步启动（配合 snF=1 预装载） */
#define X42_CMD_ORIGIN_RETURN 0x9A /* 回零触发（o_mode: 2=碰撞回零，snF=0 独立启动） */
#define X42_CMD_READ_OFLAG    0x3B /* 读回零标志 S_OFLAG（Emm 短帧读） */
#define X42_ADDR_BROADCAST  0x00  /* 广播地址（官方例程：同步启动用） */

/* 命令长度 */
#define X42_FRAME_TAIL      0x6B
#define X42_LEN_ENABLE      6
#define X42_LEN_VELOCITY    8
#define X42_LEN_POSITION    13
#define X42_LEN_STOP        5
#define X42_LEN_SYNC        4

/* 发送（DMA，不等待；返回发送结果，调用方负责总线所有权与帧间 ≥10ms 防粘包）
   snF = 多机同步标志：1 = 预装载不立即动作，等 X42_SyncStart 广播同步启动
   （官方例程 Emm_V5.c：多机同步控制模式） */
MotorBusStatus_t X42_Enable(uint8_t addr, uint8_t state);
MotorBusStatus_t X42_SetVelocity(uint8_t addr, uint8_t dir, uint16_t vel_rpm, uint8_t acc, uint8_t snF);
MotorBusStatus_t X42_SetPosition(uint8_t addr, uint8_t dir, uint16_t vel_rpm, uint8_t acc,
                                 uint32_t pulses, uint8_t raF, uint8_t snF);
MotorBusStatus_t X42_StopNow(uint8_t addr);
MotorBusStatus_t X42_SyncStart(void);
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
/* Emm_V5 官方解除堵转保护帧（addr 0E 52 6B）：电机因急加速/过流进保护态时 0xF3 无法解除，须发本帧 */
MotorBusStatus_t X42_ResetClogPro(uint8_t addr);
#endif
/* 读电机状态标志位（func 0x3A，厂商 Emm_V5 例程 S_FLAG）：用来**核对使能是否真被受理**，
 * 而不是只凭 X42_Enable 的发送返回值推定。返回 OK = 已拿到有效应答，
 * flag_out 为厂商位域原值（使能位含义见 Emm_V5 手册 §5.5；本工程不做位解释，
 * 由现场/日志判读，避免把未核实的位定义当结论）。 */
MotorBusStatus_t X42_ReadStatusFlag(uint8_t addr, uint8_t *flag_out);

/* 读参数：Emm 短帧读命令（用户手册 V1.0.5 §5.5.11/§5.5.13）
   请求：Addr func 6B；应答：Addr func 符号 数据 6B（符号 00 正 / 01 负）
   注意：不是 Modbus——03/04H 寄存器读属于 Modbus 固件模式，Emm 固件实测不响应 */
MotorBusStatus_t X42_ReadSpeed(uint8_t addr, int16_t *rpm_out);            /* func 0x35：符号1B+转速2B，Emm 单位 RPM */
MotorBusStatus_t X42_ReadPositionRaw(uint8_t addr, uint16_t *counts_out);  /* func 0x36：单圈计数 0-65535（0-360°），负向已归一 */
#if (defined(GC1_DBG03_MODE) && GC1_DBG03_MODE != 0) || (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
/* Diagnostic only: raw validated 0x36 payload for axis 5/6. No unit/origin claim.
 * seq odd while writing; accept only matching even seq around the entire read.
 * attempted_ms advances on failure; valid=0 then revokes old payload immediately.
 * generation counts successful wire reads, NOT mechanical position evidence. */
typedef struct {
    uint32_t seq, generation, attempted_ms, magnitude;
    uint32_t read_status;
    uint8_t addr, sign, valid, payload[5];
#if (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
    uint32_t read_started_ms; /* 数据年龄取请求开始时刻，包含真实有界往返耗时。 */
#endif
} X42PositionDiag_t;
extern volatile X42PositionDiag_t g_x42_position_diag[2];
#endif
MotorBusStatus_t X42_ReadPosition(uint8_t addr, uint16_t *deg_centi_out);  /* func 0x36：0.01° 单圈表示 */

/* 回零扩展（塔吊 #5/#6 升降/伸缩；官方 Emm_V5 回零系列帧）
   触发：addr 9A o_mode snF 6B；读标志：请求 addr 3B 6B，应答 addr 3B 符号 数据 6B */
MotorBusStatus_t X42_OriginReturn(uint8_t addr, uint8_t o_mode);
MotorBusStatus_t X42_ReadHomeFlag(uint8_t addr, uint8_t *flag_out);

#endif
