#ifndef DRIVERS_HWT101_HWT101_H
#define DRIVERS_HWT101_HWT101_H

#include <stdint.h>

/**
 * @file hwt101.h
 * @brief HWT101CT 六轴姿态传感器驱动（USART2 PA2/PA3，115200 8N1）
 *
 * 通信参数：串口 115200 8N1，模块回传 0x53（角度）与 0x52（角速度）两型 1:1 交替，
 *   各 11 字节，每型约 205 帧/s（约 4.9ms/帧；合计约 410 帧/s = 4510 B/s），
 *   不发 0x50/0x51/0x54 帧。ω 新鲜度门取 50ms（约 10 帧余量，见 HWT_OMEGA_MAX_AGE_MS）。
 *
 * 角度帧（0x53 与 0x61 的 Yaw 偏移相同）：
 *   | 0x55 | TYPE | RollL RollH | PitchL PitchH | YawL YawH | D3L D3H | Sum |
 *   Sum = 前 10 字节之和的低 8 位；Yaw = int16_t × 180 / 32768（度）
 *
 * 角速度帧 0x52（与厂商 SDK 三轴读法不同）：
 *   偏航速率在 f[6]f[7]（小端 int16）；f[4]f[5] 为同一量的拷贝（恒等于前者 - 3），
 *   静止时 f[6]f[7]=0。定标 °/s = 原始值 × (2000/32768)，符号再乘 HWT_YAW_SIGN。
 *
 * 使用：
 *   1. 上电调一次 HWT_Init()（启动 USART2 单字节 IT 接收，解析在 RX 中断上下文完成）
 *   2. 车静止时调 HWT_ZeroYaw() 设零位（发车前；搬动车之后必须重设）
 *   3. HWT_GetYawDeg() 读相对零位的航向（度，[-180,180)）
 *   4. HWT_GetOmega() 读控制系角速度（°/s，供阻尼项；缺帧 >50ms 精确返回 0）
 *
 * 注意：HWT101CT 无磁力计，yaw 由陀螺积分，存在缓慢漂移；长时间需外部参考修正。
 * 链路异常可通过 HWT_GetByteCount/HWT_GetFrameCount/HWT_GetOmegaFrameCount/
 * HWT_GetErrorCount 的组合判读（角度与速率分开计数，两计数不等说明单帧型解析异常）。
 */

void HWT_Init(void);              /* 复位解析器 + 启动 USART2 IT 接收 */

void    HWT_ZeroYaw(void);        /* 以当前 yaw 为零位（车静止时调用；改比例后必须重设） */
float   HWT_GetYawDeg(void);      /* 相对零位航向，度，[-180, 180) */

/**
 * @brief 车体偏航角速度，控制系 °/s（正方向与 HWT_GetYawDeg() 的 yaw 正方向一致）。
 * @return 新鲜读数；链路陈旧（>50ms 无有效 0x52）时精确返回 0.0f
 *
 * 用途：航向环 / 转弯环的阻尼项（kd 由 VOFA+ `wd=` 调，默认 0 = 该项恒为 0）。
 * 陈旧时返回 0 而不是上次值：掉线时上次值会冻结为恒定假角速度，乘进控制律会产生偏置或自激；
 * 返回 0 则退化为纯 P 控制。
 * 调用上下文：任务上下文（读 volatile + 一次 HAL_GetTick，非阻塞）；勿在中断里调。
 * 符号：由 HWT_YAW_SIGN × s_yaw_scale × 原始字段 推出，不在控制律里再取负
 *       （传感器翻面安装只需修改 HWT_YAW_SIGN 一处）。
 */
float   HWT_GetOmega(void);
/* 工作许可需要区分真实零角速与速率通道失读。 */
uint8_t HWT_ReadOmega(float *out);

void    HWT_SetYawScale(float scale);  /* 比例标定；有效域 (0.5,1.5) 仅正值，越界拒绝 */
float   HWT_GetYawScale(void);    /* 当前比例系数（VOFA+ 查询用） */

/** @brief 零位参考代次：HWT_ZeroYaw 每次调用 +1，只增不清。
 *  用途：NAV 位姿源在锚点处登记 (scale, zero_epoch) 作 IMU 参考代次；此后任一
 *  变化（重新设零位 / VOFA+ 改比例）均使旧参考失效，需新的已核锚点才恢复。 */
uint32_t HWT_GetZeroEpoch(void);

/** @brief 同拍 IMU 快照：一次调用取回同一拍证据的
 *  角度/比例/零位代次/帧龄/有效闩锁，避免调用方分开调用 getter 拼装跨帧数据。
 *  帧龄以快照当刻的同一 HAL tick 计算。字段更新只发生在 USART2 ISR；
 *  本拷贝为顺序读（无临界区依赖，提供单一取数点）。返回 0=入参错。 */
typedef struct {
    uint8_t  valid;        /* HWT_IsValid 口径（一次性上电闩锁） */
    float    yaw_deg;      /* 相对零位航向 [-180,180) */
    float    yaw_scale;    /* 当前比例系数 */
    uint32_t zero_epoch;   /* 零位参考代次 */
    uint32_t yaw_age_ms;   /* 距最近一帧校验通过角度帧的 ms（同源口径） */
} HwtSnapshot_t;

uint8_t HWT_GetSnapshot(HwtSnapshot_t *out);
uint8_t HWT_IsValid(void);        /* 是否**曾经**收到过校验通过的角度帧。
   注意：这是一次性上电闩锁，不是链路活性信号：
   s_valid 只在 frame_handle() 里置 1、只在 HWT_Init() 里清 0，首帧之后
   拔掉 IMU / 断线 / 模块停发，本函数仍恒返回 1，HWT_GetYawDeg() 冻结在最后一帧值。
   判断链路活性应使用 HWT_GetYawAgeMs() > HWT_YAW_STALE_MS；
   HWT_GetFrameCount() 仅反映累计有效帧数，同样不直接等同于实时活性。 */

/* ---- 角度通道活性检测 ---- */

/** @brief 角度通道帧龄上限（毫秒）：超过即判角度链路失联。
 *
 *  按 0x53 约 205 帧/s 计，300ms 约等于连续丢帧 61 帧，供 motion.c 统一引用。
 *  该阈值比 ω 通道的 50ms（HWT_OMEGA_MAX_AGE_MS）更宽松：ω 直接进入控制律阻尼项，
 *  陈旧需快速归零；角度帧龄用于故障停车检测，需留足抗抖动余量以避免误停。 */
#define HWT_YAW_STALE_MS  300u

/** @brief 距最近一帧**校验通过**的角度帧过去了多少毫秒（无符号差 ⇒ tick 回绕安全）。
 *
 *  上电到首帧之间返回"从 0 到 now 的全量"⇒ 天然 > 阈值 = "还没活过"，
 *  与 HWT_IsValid()==0 的语义一致。只增于校验通过的 0x53/0x61 帧角路径
 *  （坏帧不刷新时间戳 ⇒ 连续坏帧 300ms 后同样判死，这是有意的）。
 *  调用上下文：任务上下文（读 volatile + 一次 HAL_GetTick，非阻塞）；勿在中断里调。 */
uint32_t HWT_GetYawAgeMs(void);

/* ---- 链路诊断（只读计数，供台架自检与 VOFA+ 判读，不参与控制）---- */
uint8_t  HWT_GetFrameType(void);  /* 最近一有效帧帧型（0x53 / 0x61） */
uint32_t HWT_GetFrameCount(void); /* 有效角度帧数（=0 而字节数>0 ⇒ 帧型/波特率不配） */
uint32_t HWT_GetOmegaFrameCount(void);
/** @brief 有效角速度帧（0x52）计数，与 HWT_GetFrameCount() 分开。
 *
 *  模块在同一串口 1:1 交替发送 0x53 与 0x52（每型约 205 帧/s），但单帧损坏只影响对应帧型；
 *  两计数不等时可区分单帧型解析异常与串口无数据。 */
uint32_t HWT_GetByteCount(void);  /* RX 字节总数（=0 ⇒ 没接线/没供电/模块坏） */
uint32_t HWT_GetErrorCount(void); /* UART 错误次数（噪声/帧错/溢出，电气问题旁证） */

/* UART 中断分发接口（由 App/uart_callbacks.c 的 HAL 回调调用，勿在任务中直接调） */
void HWT_OnRxByte(void);
void HWT_OnUartError(void);

#endif /* DRIVERS_HWT101_HWT101_H */
