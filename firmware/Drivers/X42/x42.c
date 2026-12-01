#include "x42.h"
#include "x42_decode.h"
#include "motorbus.h"
#include <stddef.h>   /* NULL */
#if (defined(GC1_DBG03_MODE) && GC1_DBG03_MODE != 0) || (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
#include "time_ms.h"
volatile X42PositionDiag_t g_x42_position_diag[2];
static void position_diag(uint8_t addr, MotorBusStatus_t st,
                          const uint8_t *data, uint16_t len,uint32_t started)
{
    if (addr != 5u && addr != 6u) { return; }
    volatile X42PositionDiag_t *d = &g_x42_position_diag[addr - 5u];
    d->seq++;
    d->valid = 0u; d->addr = addr; d->attempted_ms = BSP_Time_GetMs();
    d->read_status = (uint32_t)(st == MOTOR_BUS_OK && len != 5u ? MOTOR_BUS_MISMATCH : st);
#if (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
    d->read_started_ms=started;
#else
    (void)started;
#endif
    if (st == MOTOR_BUS_OK && len == 5u) {
        for (uint8_t i=0u; i<5u; ++i) { d->payload[i] = data[i]; }
        d->sign = data[0];
        d->magnitude = ((uint32_t)data[1] << 24) | ((uint32_t)data[2] << 16) |
                       ((uint32_t)data[3] << 8) | data[4];
        d->generation++; d->valid = 1u;
    }
    d->seq++;
}
#endif

MotorBusStatus_t X42_Enable(uint8_t addr, uint8_t state)
{
    uint8_t f[6];                     /* 局部即可：MotorBus_Send 会拷贝 */
    f[0] = addr;
    f[1] = X42_CMD_ENABLE;
    f[2] = 0xAB;
    f[3] = state;
    f[4] = 0;
    f[5] = X42_FRAME_TAIL;
    return MotorBus_Send(f, X42_LEN_ENABLE);
}

MotorBusStatus_t X42_SetVelocity(uint8_t addr, uint8_t dir, uint16_t vel_rpm, uint8_t acc, uint8_t snF)
{
    uint8_t f[8];
    f[0] = addr;
    f[1] = X42_CMD_VELOCITY;
    f[2] = dir;
    f[3] = (uint8_t)(vel_rpm >> 8);
    f[4] = (uint8_t)(vel_rpm & 0xFF);
    f[5] = acc;
    f[6] = snF;   /* 多机同步标志：1=预装载，等广播同步启动（官方例程） */
    f[7] = X42_FRAME_TAIL;
    return MotorBus_Send(f, X42_LEN_VELOCITY);
}

/* 位置模式：官方 Emm_V5_Pos_Control 等价帧（13B）
   pulses = 目标脉冲数（16 细分下 3200 = 一圈）；raF：0 相对/1 绝对 */
MotorBusStatus_t X42_SetPosition(uint8_t addr, uint8_t dir, uint16_t vel_rpm, uint8_t acc,
                                 uint32_t pulses, uint8_t raF, uint8_t snF)
{
    uint8_t f[13];
    f[0]  = addr;
    f[1]  = X42_CMD_POSITION;
    f[2]  = dir;
    f[3]  = (uint8_t)(vel_rpm >> 8);
    f[4]  = (uint8_t)(vel_rpm & 0xFF);
    f[5]  = acc;
    f[6]  = (uint8_t)(pulses >> 24);
    f[7]  = (uint8_t)(pulses >> 16);
    f[8]  = (uint8_t)(pulses >> 8);
    f[9]  = (uint8_t)(pulses & 0xFF);
    f[10] = raF;
    f[11] = snF;   /* 多机同步标志：1=预装载，等广播同步启动（官方例程） */
    f[12] = X42_FRAME_TAIL;
    return MotorBus_Send(f, X42_LEN_POSITION);
}

MotorBusStatus_t X42_StopNow(uint8_t addr)
{
    uint8_t f[5];
    f[0] = addr;
    f[1] = X42_CMD_STOP;
    f[2] = 0x98;
    f[3] = 0;
    f[4] = X42_FRAME_TAIL;
    return MotorBus_Send(f, X42_LEN_STOP);
}

/* 广播触发多机同步启动：00 FF 66 6B（官方例程 Emm_V5_Synchronous_motion(0)） */
MotorBusStatus_t X42_SyncStart(void)
{
    uint8_t f[4];
    f[0] = X42_ADDR_BROADCAST;
    f[1] = X42_CMD_SYNC;
    f[2] = 0x66;
    f[3] = X42_FRAME_TAIL;
    return MotorBus_Send(f, X42_LEN_SYNC);
}
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
MotorBusStatus_t X42_ResetClogPro(uint8_t addr)
{
    uint8_t f[4];
    f[0] = addr;
    f[1] = 0x0Eu;
    f[2] = 0x52u;
    f[3] = X42_FRAME_TAIL;
    return MotorBus_Send(f, 4u);
}
#endif

/* ===== 读参数：Emm 短帧读命令（用户手册 V1.0.5 §5.5） =====
   请求 "Addr func 6B"，应答 "Addr func 符号 数据... 6B"；符号 00 正 / 01 负。
   注意：这不是 Modbus——03/04H 寄存器读属于 Modbus 固件模式，Emm 固件不响应。 */

/* Emm 短帧读超时统一命名常量（正常约 6ms，四轮全静默最多 60ms）；
 * 场版从 field_params.h 统一调参，独立移植时默认 15ms。 */
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
#include "field_params.h"
#define X42_READ_TIMEOUT_MS FIELD_X42_READ_TIMEOUT_MS
#else
#define X42_READ_TIMEOUT_MS 15u
#endif

/* 读实时转速（func 0x35）：应答 符号1B + 转速2B 大端，Emm 固件单位 RPM */
MotorBusStatus_t X42_ReadSpeed(uint8_t addr, int16_t *rpm_out)
{
    uint8_t resp[4];
    uint16_t len = 0;
    MotorBusStatus_t st = MotorBus_ReadShort(addr, 0x35, resp, sizeof(resp), &len, X42_READ_TIMEOUT_MS);
    if (st != MOTOR_BUS_OK) { return st; }
    if (len != 3) { return MOTOR_BUS_MISMATCH; }

    uint16_t v = ((uint16_t)resp[1] << 8) | resp[2];
    if (rpm_out != NULL) { *rpm_out = (resp[0] == 0x01) ? -(int16_t)v : (int16_t)v; }
    return MOTOR_BUS_OK;
}

/* 读实时位置原始值（func 0x36）：输出单圈计数 0-65535（0-360°，Emm），
   负向位置已归一（65536-v）；跨圈累计由上层里程计处理 */
MotorBusStatus_t X42_ReadPositionRaw(uint8_t addr, uint16_t *counts_out)
{
    uint8_t resp[6];
    uint16_t len = 0;
#if (defined(GC1_DBG03_MODE) && GC1_DBG03_MODE != 0) || (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
    uint32_t started=BSP_Time_GetMs();
#endif
    MotorBusStatus_t st = MotorBus_ReadShort(addr, 0x36, resp, sizeof(resp), &len, X42_READ_TIMEOUT_MS);
#if (defined(GC1_DBG03_MODE) && GC1_DBG03_MODE != 0) || (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
    position_diag(addr, st, resp, len,started);
#endif
    if (st != MOTOR_BUS_OK) { return st; }
    if (len != 5) { return MOTOR_BUS_MISMATCH; }

    uint32_t v = ((uint32_t)resp[1] << 24) | ((uint32_t)resp[2] << 16) |
                 ((uint32_t)resp[3] << 8) | resp[4];
    /* 字段解码统一由 x42_decode.h 纯函数处理，输出单圈编码器相位（0..65535）。 */
    if (X42Decode_Pos(resp[0], v, counts_out) == 0u) { return MOTOR_BUS_MISMATCH; }
    return MOTOR_BUS_OK;
}

/* 读实时位置（func 0x36）：输出 0.01°，0-36000 */
MotorBusStatus_t X42_ReadPosition(uint8_t addr, uint16_t *deg_centi_out)
{
    uint16_t v = 0;
    MotorBusStatus_t st = X42_ReadPositionRaw(addr, &v);
    if (st != MOTOR_BUS_OK) { return st; }
    /* 角度(0.01°) = v * 360 * 100 / 65536，先乘后除避免精度丢失（v≤65535，无溢出） */
    if (deg_centi_out != NULL) { *deg_centi_out = (uint16_t)((uint32_t)v * 36000u / 65536u); }
    return MOTOR_BUS_OK;
}

/* 读电机状态标志位（func 0x3A，厂商例程 S_FLAG）：用于核对使能是否真被驱动受理。
 * 只回原始位域，不做位解释（避免把未核实的手册位定义当结论）。 */
MotorBusStatus_t X42_ReadStatusFlag(uint8_t addr, uint8_t *flag_out)
{
    uint8_t resp[4] = {0};
    uint16_t len = 0;
    MotorBusStatus_t st = MotorBus_ReadShort(addr, 0x3A, resp, sizeof(resp), &len, X42_READ_TIMEOUT_MS);
    if (st != MOTOR_BUS_OK) { return st; }
    if (len < 1u) { return MOTOR_BUS_MISMATCH; }   /* 无数据区=异常应答（与 0x3B 同口径） */
    if (flag_out != NULL) { *flag_out = resp[0]; }
    return MOTOR_BUS_OK;
}

/* ===== 回零扩展（塔吊 #5/#6） =====
   帧表对照官方 Emm_V5.c：Emm_V5_Origin_Trigger_Return(addr, o_mode, snF)
   -> "addr 9A o_mode snF 6B"；回零标志 S_OFLAG 功能码 0x3B（Emm 短帧读）。 */

/* 回零触发：o_mode=2 碰撞回零（无限位开关机构；snF=0 独立启动，不等广播同步） */
MotorBusStatus_t X42_OriginReturn(uint8_t addr, uint8_t o_mode)
{
    uint8_t f[5];
    f[0] = addr;
    f[1] = X42_CMD_ORIGIN_RETURN;
    f[2] = o_mode;
    f[3] = 0;                  /* snF=0：独立启动（官方例程多机同步回零才用 1） */
    f[4] = X42_FRAME_TAIL;
    return MotorBus_Send(f, 5);
}

/* 读回零标志（S_OFLAG）：带符号帧数据区 [符号, 数据] 取 resp[1]；
   无符号帧 [数据] 取 resp[0]；完成标志真值定义见 App/arm.c 的 ARM_HOME_FLAG_DONE。 */
MotorBusStatus_t X42_ReadHomeFlag(uint8_t addr, uint8_t *flag_out)
{
    uint8_t resp[4] = {0};   /* 零初始化：len 异常时不把栈垃圾当标志（防 0xFF 误配 ARM_HOME_FLAG_DONE 哨兵） */
    uint16_t len = 0;
    MotorBusStatus_t st = MotorBus_ReadShort(addr, X42_CMD_READ_OFLAG, resp, sizeof(resp), &len, 100);
    if (st != MOTOR_BUS_OK) { return st; }
    if (len < 1u) { return MOTOR_BUS_MISMATCH; }   /* 无数据区=异常应答，拒收（arm 侧据此继续轮询而非误判回零完成） */
    if (flag_out != NULL) { *flag_out = (len >= 2u) ? resp[1] : resp[0]; }
    return MOTOR_BUS_OK;
}
