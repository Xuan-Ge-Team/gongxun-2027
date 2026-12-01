/**
 * @file    x42_decode.h
 * @brief   X42 0x36（读取电机实时位置）应答的字段解码（纯函数，无 HAL 依赖）。
 */
#ifndef X42_DECODE_H
#define X42_DECODE_H

#include <stdint.h>

#define X42_POS_FULL_TURN 65536u   /* 一圈 = 65536 计数（360°/(2^16) 分辨率）*/

/**
 * @brief 把 0x36 应答的 (符号, 4 字节位置) 解码为单圈 0..65535（编码器相位）。
 * @param sign 应答第 3 字节：非 0 表示负（厂商例程按 `if(rxCmd[2])` 判负）
 * @param v    应答第 4-7 字节组成的 32 位大端无符号值
 * @param out  输出单圈计数（可为 NULL）
 * @return 恒为 1（按厂商语义，该字段是 32 位无界值，没有越界拒收）
 *
 * ## 协议依据（厂商 STM32 例程）
 * `ZDT资料/9. 例程_STM32F407/HAL库/Emm固件模式/串口通讯/STM32F407_串口通讯__读取实时位置/Src/main.c`：
 * @code
 *   if(rxCmd[0]==1 && rxCmd[1]==0x36 && rxCount==8) {
 *       pos = (uint32_t)(((uint32_t)rxCmd[3]<<24) | ((uint32_t)rxCmd[4]<<16) |
 *                        ((uint32_t)rxCmd[5]<<8)  |  (uint32_t)rxCmd[6]);
 *       Motor_Cur_Pos = (float)pos * 360.0f / 65536.0f;   // 位置→角度
 *       if(rxCmd[2]) { Motor_Cur_Pos = -Motor_Cur_Pos; }  // 符号非 0 取负
 *   }
 * @endcode
 * 厂商把该字段定义为 32 位无符号多圈位置（不卷绕）：`pos × 360/65536`，再按符号取负。
 * 例如 pos = 66318、符号 1 对应角度 -364.3°（反向 1.01 圈），属于合法多圈位置值。
 *
 * ## 单圈相位提取
 * 里程计只需相邻两次读数的增量（odometry.c 的半圈判据负责跨圈），故取有符号量的低 16 位：
 *   `phase = (uint16_t)(符号 ? (0u - v) : v)`，与 `(-v) mod 65536` 等价。
 *
 * 注意：0x36 位置字段为 32 位多圈无界量（pos 可大于 65536），协议合法性以厂商例程为准，
 * 不应对 v 添加 `v <= 65536` 之类的额外越界拒收守卫。
 */
static inline uint8_t X42Decode_Pos(uint8_t sign, uint32_t v, uint16_t *out)
{
    const uint32_t p = (sign != 0u) ? (0u - v) : v;   /* 有符号量（模 2^32） */
    if (out != 0) { *out = (uint16_t)p; }             /* 取低 16 位 = mod 65536 ⇒ 单圈相位 */
    return 1u;
}

#endif /* X42_DECODE_H */
