/**
 * @file hwt101.c
 * @brief HWT101CT 六轴姿态传感器驱动：USART2 单字节 IT 接收 + 角度帧解析，输出相对零位的 yaw；
 *        另常开 0x52 角速度通道，输出控制系 °/s（陈旧自动当静止）。
 */

#include "hwt101.h"

#include "usart.h"    /* huart2（CubeMX 生成：PA2/PA3，115200 8N1） */
#include "hwt101_probe.h"

#if GC1_IMU_PROBE
/* ===== 四张 IMU 诊断表：纯旁路，控制路径不读取它们，不影响角度解析与 yaw 输出。
   开关见 CMakeLists.txt 的 GC1_WITH_IMU_PROBE；比赛构建强制 =0。
   读回：通过有线 ST-Link 直读运行中 RAM（每次重编需用 `nm -S` 重取符号地址）：
     g_hwt_probe 112B(mdw) · g_hwt_alt 28B(mdh) · g_hwt_raw 44B(mdb) · g_hwt_ring 156B(mdb) */
HwtProbe_t g_hwt_probe;   /* 帧型/帧长直方图 */
HwtAlt_t   g_hwt_alt;     /* 0x52 三轴 int16 + 自启动极值 */
HwtRaw_t   g_hwt_raw;     /* 0x52 整帧原文 + 逐字节极值（字段偏移/端序的仲裁仪器）*/
HwtRing_t  g_hwt_ring;    /* (角度, 速率) 成对环，运动触发 + 攒满冻结 */
#endif

#define FRAME_LEN   11
#define YAW_TO_DEG  (180.0f / 32768.0f)

/* 角度帧帧头：0x53 = WitMotion 标准角度帧；0x61 = 兼容角度帧型。
   两者 Yaw 偏移相同（依据厂商 SDK `wit_c_sdk.c` 与 `REG.h`：0x53 依次写入 Roll/Pitch/Yaw）：

     | 0x55 | TYPE | RollL RollH | PitchL PitchH | YawL YawH | D3L D3H | Sum |
       f[0]   f[1]    f[2]  f[3]     f[4]  f[5]     f[6] f[7]   f[8] f[9]  f[10]

   Sum = 前 10 字节之和的低 8 位；Yaw 角度 = int16_t × 180 / 32768。

   本模块实测只发 0x53（角度）与 0x52（角速度）两种帧，严格 1:1 交替（s_bytes/s_frames = 22.00），
   不发 0x50 加速度 / 0x51 / 0x54 磁场帧。SYNC2 只有两条收路：0x53/0x61 -> yaw，0x52 -> ω；
   其余字节（噪声、半帧、粘包）一律丢回 SYNC1 重新同步，不会污染 yaw。 */
#define HDR_ANGLE_STD   0x53u
#define HDR_ANGLE_ALT   0x61u

/* 角速度帧帧型：0x52。与 0x53（角度）两型严格 1:1 交替，各 11 字节，每型约 205 帧/s。 */
#define HDR_RATE        0x52u

/* 0x52 帧内偏航速率字段的字节偏移 = 6（小端 int16，与厂商 SDK 三轴读法不同）：
   f[6]f[7] 与 f[4]f[5] 为同一速率量（f6f7 = f4f5 + 3），
   但静止时 f[4]f[5] = -1（存在 -0.06 °/s 偏置），只有 f[6]f[7] = 0，故取偏移 6。 */
#define HWT_RATE_YAW_OFF  6u

/* ω 新鲜度上限（毫秒）。0x52 每型 ≈205 帧/s ⇒ 4.9ms 一帧，50ms ≈ 连丢 10 帧才判陈旧：
   门槛放在这个量级是因为它**只用于判"链路有没有数"**，不是控制性能参数——
   真掉线时宁可让阻尼多留 50ms（旧值仍在 5 拍内、误 damp 方向正确）
   也不要因为一次总线拥塞就闪断成"无阻尼"。与 hwt101.h 记的"300ms 无增长=死链"同族，
   这里更紧是因为 ω 进控制律而帧计数只做诊断。 */
#define HWT_OMEGA_MAX_AGE_MS  50u

/* yaw 方向系数：+1 = 逆时针为正（与车体坐标 +w、Motion_Turn 符号约定一致）。
   当前取 -1 是因传感器在底盘上翻面安装。
   修改本宏后必须重新零位（发车自动执行，手动修改后发 `z`）。 */
#define HWT_YAW_SIGN  (-1.0f)

/* yaw 比例系数：实际转角 = 原始读角 × scale（4×90° 物理闭合标定为 0.995）。
   标定方法：scale = (90 - 物理闭合差/4) / 90；运行时 VOFA+ 命令 s= 可覆盖（RAM 易失）。
   注意：改 scale 后必须重新零位（HWT_ZeroYaw），否则 yaw 会跳变。
   有效域 (0.5, 1.5) 且只接受正值，与 vofa_console 的 s= 守卫保持同一口径。 */
static volatile float s_yaw_scale = 0.995f;

typedef enum {
    PARSE_SYNC1,   /* 等 0x55 */
    PARSE_SYNC2,   /* 等帧型（只认 0x53/0x61） */
    PARSE_BODY,    /* 收数据体 */
} parse_state_t;

static UART_HandleTypeDef *const s_huart = &huart2;
static uint8_t s_rx_byte;
static parse_state_t s_parse = PARSE_SYNC1;
static uint8_t s_frame[FRAME_LEN];
static uint8_t s_idx = 0;
static uint8_t s_shadow = 0u;   /* 1 = 本次 BODY 是角速度帧(0x52)：收完走 ω 通道而不是 yaw */

/* ---- 角速度通道：常开，不随 GC1_IMU_PROBE 裁剪 ----
   ω 属于控制输入而非诊断旁路，不随诊断开关裁剪。
   比赛构建（COMPETITION_BUILD）下由控制台禁用 `wd=` 命令保证默认阻尼为 0。 */
static volatile float    s_omega_dps    = 0.0f;  /* 控制系 °/s：最近一帧**校验通过**的 0x52 */
static volatile uint32_t s_omega_t0     = 0u;    /* 该帧到达时刻（HAL_GetTick；无符号差回绕安全） */
static volatile uint32_t s_omega_frames = 0u;    /* 有效角速度帧计数（速率通道"有没有数"） */
#if GC1_IMU_PROBE
static volatile int16_t s_last_yaw_raw = 0;  /* 最近一角度帧的**原始** yaw（未乘 sign/scale），供成对环用 */
#endif

static volatile float    s_yaw_raw  = 0.0f;   /* 原始航向（度，已乘方向系数与比例） */
static volatile float    s_yaw_zero = 0.0f;   /* 零位偏置 */
static uint32_t          s_yaw_zero_epoch = 0u; /* 零位参考代次：HWT_ZeroYaw 每次调用 +1
                                                 （NAV 位姿源据此检测零位变化，变化即失效旧位姿）。
                                                 HWT_Init 不清零，代次只增。 */
static volatile uint8_t  s_valid    = 0;      /* 收到过至少一帧校验通过的角度帧 */
static volatile uint32_t s_frames   = 0;      /* 有效角度帧计数（>0 = 模块在正常回传） */
static volatile uint32_t s_yaw_t0   = 0u;     /* 最近一帧校验通过角度帧的到达时刻（HAL_GetTick）。
                                                  角度通道的帧龄真源 ⇒ HWT_GetYawAgeMs()；
                                                  0 初值 = 上电即"陈旧"，直到首帧到达（有意） */
static volatile uint32_t s_bytes    = 0;      /* RX 字节总数（区分"链路不通"与"帧型不配"） */
static volatile uint32_t s_errs     = 0;      /* UART 错误（帧错误/噪声/溢出）次数 */
static volatile uint8_t  s_hdr      = 0u;     /* 最近一有效帧的帧型，链路判读用 */

void HWT_Init(void)
{
    s_parse = PARSE_SYNC1;
    s_idx   = 0;
    s_yaw_zero = 0.0f;
    s_valid = 0;
    s_frames = 0;
    s_yaw_t0 = 0u;   /* 帧龄回"上电未活过"态（与 s_valid=0 一致） */
    s_shadow = 0u;
    s_omega_dps    = 0.0f;   /* 复位成"静止"而不是保留上一次的读数 */
    s_omega_t0     = 0u;     /* 配 0 值 ⇒ 首帧前 HWT_GetOmega() 由新鲜度门放行 0，无害 */
    s_omega_frames = 0u;
#if GC1_IMU_PROBE
    HwtProbe_Init(&g_hwt_probe);
    HwtAlt_Init(&g_hwt_alt, HWT_ALT_TYPE);
    HwtRaw_Init(&g_hwt_raw, HWT_ALT_TYPE);
    HwtRing_Init(&g_hwt_ring);
#endif
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}

/* 定长求和校验：前 10 字节之和的低 8 位 == f[10]（与 frame_handle 内各自独立实现，保持角度路径独立）。 */
static uint8_t frame_sum_ok(const uint8_t *f)
{
    uint8_t sum = 0u;
    for (int i = 0; i < FRAME_LEN - 1; i++) { sum += f[i]; }
    return (sum == f[FRAME_LEN - 1]) ? 1u : 0u;
}

/* 一帧收完：校验和通过后提取 yaw。
   ISR 上下文，保持轻量——只做定长求和 + 两次乘加，无打印、无阻塞、无分配。 */
static void frame_handle(const uint8_t *f)
{
    uint8_t sum = 0;
    for (int i = 0; i < FRAME_LEN - 1; i++) { sum += f[i]; }
    if (sum != f[FRAME_LEN - 1]) { return; }   /* 校验失败：整帧丢弃，不更新状态 */

    const int16_t yaw_raw = (int16_t)(((uint16_t)f[7] << 8) | f[6]);   /* YawH<<8 | YawL */

    s_yaw_raw = HWT_YAW_SIGN * s_yaw_scale * (float)yaw_raw * YAW_TO_DEG;
#if GC1_IMU_PROBE
    s_last_yaw_raw = yaw_raw;   /* 成对环用原始值：定标留给分析侧，不在这里掺假设 */
#endif
    s_hdr     = f[1];
    s_valid   = 1;
    s_frames++;
    s_yaw_t0  = HAL_GetTick();   /* 角度通道帧龄：只在校验通过的帧上刷新 */
}

void HWT_OnRxByte(void)
{
    const uint8_t b = s_rx_byte;
    s_bytes++;

    switch (s_parse) {
    case PARSE_SYNC1:
        if (b == 0x55u) {
#if GC1_IMU_PROBE
            /* 诊断旁路：记录本帧头的字节序号，与上一帧头之差为上一帧字节长度。 */
            HwtProbe_OnHeader(&g_hwt_probe, s_bytes);
#endif
            s_frame[0] = b;
            s_idx   = 1;
            s_parse = PARSE_SYNC2;
        }
        break;
    case PARSE_SYNC2:
#if GC1_IMU_PROBE
        /* 诊断旁路：记录所有帧型字节（含非角度帧）；
           b==0x55 视为连续帧头（上一 0x55 为误同步或帧体内字节），按新帧头处理。 */
        if (b == 0x55u) { HwtProbe_OnHeader(&g_hwt_probe, s_bytes); }
        else            { HwtProbe_OnTypeByte(&g_hwt_probe, b); }
#endif
        if (b == HDR_ANGLE_STD || b == HDR_ANGLE_ALT) {
            s_frame[s_idx++] = b;
            s_shadow = 0u;
            s_parse = PARSE_BODY;
        } else if (b == HDR_RATE) {
            /* 接收 0x52 角速度帧体（11 字节定长，不会与角度帧错位）；
               校验和错误时整帧丢弃，ω 保持上一帧值并由新鲜度门在 50ms 后归零。 */
            s_frame[s_idx++] = b;
            s_shadow = 1u;
            s_parse = PARSE_BODY;
        } else if (b == 0x55u) {
            s_frame[0] = b;          /* 连续帧头：留在 SYNC2 等帧型 */
            s_idx   = 1;
        } else {
            s_parse = PARSE_SYNC1;   /* 其余帧型或噪声：丢字节重新同步（半帧/粘包可恢复） */
        }
        break;
    case PARSE_BODY:
        s_frame[s_idx++] = b;
        if (s_idx >= FRAME_LEN) {
            if (s_shadow != 0u) {
                /* 角速度路径：校验通过才更新 ω 与时间戳（宁可丢一帧，不可信一帧） */
                if (frame_sum_ok(s_frame) != 0u) {
                    s_omega_dps = HwtProbe_OmegaDps(HwtProbe_I16LE(s_frame, HWT_RATE_YAW_OFF),
                                                   HWT_YAW_SIGN, s_yaw_scale);
                    s_omega_t0 = HAL_GetTick();
                    s_omega_frames++;
                }
#if GC1_IMU_PROBE
                /* 旁路：三张表串起来 ⇒ 坏校验和一次判掉，不留半套数据。
                   （HwtAlt_OnFrame 自带同款校验，这里重复一次 10 次加法换两条路解耦） */
                if (HwtAlt_OnFrame(&g_hwt_alt, s_frame) != 0u) {
                    (void)HwtRaw_OnFrame(&g_hwt_raw, s_frame);
                    (void)HwtRing_OnPair(&g_hwt_ring, s_last_yaw_raw,
                                         HwtProbe_I16LE(s_frame, 4u),
                                         HwtProbe_I16LE(s_frame, 6u));
                }
#endif
                s_shadow = 0u;
            } else {
                frame_handle(s_frame);                        /* 角度帧解析路径 */
            }
            s_parse = PARSE_SYNC1;
        }
        break;
    default:
        s_parse = PARSE_SYNC1;
        break;
    }

    /* HAL 在回调返回后已结束本次接收，必须重新武装，否则只收一个字节 */
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}

void HWT_OnUartError(void)
{
    s_errs++;   /* 噪声/帧错误/溢出计数：bytes 在涨但 frames 不涨时用它分辨电气问题 */
    /* 必须先清 ORE 再重武装：HAL 错误分支只在 RXNE=1 时读 DR，ORE 单独置位时不会被清；
       重开 RXNEIE 后 ORE 常驻会导致 USART2 中断风暴（优先级 5）饿死 SysTick（15），
       造成 uwTick/心跳/控制台冻结。 */
    __HAL_UART_CLEAR_OREFLAG(s_huart);
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}

void HWT_ZeroYaw(void)
{
    s_yaw_zero = s_yaw_raw;
    s_yaw_zero_epoch++;   /* 零位参考代次递增（只增不清，见声明处注） */
}

uint32_t HWT_GetZeroEpoch(void)
{
    return s_yaw_zero_epoch;
}

uint8_t HWT_GetSnapshot(HwtSnapshot_t *out)
{
    if (out == (HwtSnapshot_t *)0) { return 0u; }
    /* 单一取数点：一次顺序拷贝当前各 volatile（更新仅在 USART2 ISR），
     * 供调用方获得同拍角度/比例/零位代次/帧龄，避免分开调用 getter 跨帧。 */
    out->valid      = s_valid;
    out->yaw_deg    = s_yaw_raw - s_yaw_zero;   /* 与 HWT_GetYawDeg 同式 */
    {
        float yaw = out->yaw_deg;
        while (yaw > 180.0f)  { yaw -= 360.0f; }
        while (yaw < -180.0f) { yaw += 360.0f; }
        out->yaw_deg = yaw;
    }
    out->yaw_scale  = s_yaw_scale;
    out->zero_epoch = s_yaw_zero_epoch;
    out->yaw_age_ms = HAL_GetTick() - s_yaw_t0; /* 同一 tick 一次取龄 */
    return 1u;
}

void HWT_SetYawScale(float scale)
{
    if (scale > 0.5f && scale < 1.5f) { s_yaw_scale = scale; }
}

float HWT_GetYawScale(void)
{
    return s_yaw_scale;
}

float HWT_GetYawDeg(void)
{
    float yaw = s_yaw_raw - s_yaw_zero;
    while (yaw > 180.0f)   { yaw -= 360.0f; }
    while (yaw <= -180.0f) { yaw += 360.0f; }
    return yaw;
}

float HWT_GetOmega(void)
{
    /* 陈旧时返回 0.0f（该拍无阻尼），不把冻结的旧读数乘进控制律：
       模块掉线时 s_omega_dps 会停在最后一帧，未门控时会变成恒定假角速度偏置。
       无符号差保证 tick 回绕安全；三个 volatile 为 32 位对齐读，Cortex-M 上天然原子。 */
    const uint32_t age_ms = (uint32_t)(HAL_GetTick() - s_omega_t0);
    return HwtProbe_OmegaGuard(s_omega_dps, age_ms, HWT_OMEGA_MAX_AGE_MS);
}

uint32_t HWT_GetOmegaFrameCount(void)
{
    /* 速率通道的活性计数：只在校验通过的 0x52 上递增。
       与 HWT_GetFrameCount()（角度通道）分开计数，两计数不等时可区分单帧型解析异常与链路无数据。 */
    return s_omega_frames;
}

uint8_t HWT_ReadOmega(float *out)
{
    if (!out || !s_omega_frames || HAL_GetTick() - s_omega_t0 > HWT_OMEGA_MAX_AGE_MS) { return 0u; }
    *out = s_omega_dps;
    return 1u;
}

uint8_t HWT_IsValid(void)
{
    return s_valid;
}

uint8_t HWT_GetFrameType(void)
{
    return s_hdr;
}

uint32_t HWT_GetFrameCount(void)
{
    return s_frames;
}

uint32_t HWT_GetYawAgeMs(void)
{
    /* 无符号差保证 tick 回绕安全（与 HWT_GetOmega 同口径）。
       首帧前 s_yaw_t0=0，返回自上电起的全量，天然超阈表示尚未收到有效帧。 */
    return (uint32_t)(HAL_GetTick() - s_yaw_t0);
}

uint32_t HWT_GetByteCount(void)
{
    return s_bytes;
}

uint32_t HWT_GetErrorCount(void)
{
    return s_errs;
}
