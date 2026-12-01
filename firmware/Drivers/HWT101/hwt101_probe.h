/**
 * @file    hwt101_probe.h
 * @brief   HWT101 帧型/帧长直方图、旁路帧诊断捕获与角速度定标（纯函数，无 HAL 依赖）。
 */
#ifndef HWT101_PROBE_H
#define HWT101_PROBE_H

#include <stdint.h>
#include <stddef.h>   /* offsetof（读回布局锁用）*/

/* 槽位数：本表只用于诊断，8 个足够覆盖 WitMotion 常用帧型族（0x50~0x61）。
   槽满后丢弃新帧型并计入 dropped，不覆盖已有槽位。 */
#define HWT_PROBE_SLOTS      8u
/* 受理下界：两个 0x55 帧头之间 < 2 字节必为连续帧头或假同步，不计作有效帧长。
   该下界仅用于过滤帧同步状态机的假同步产物，不对协议字段取值域做额外假设。 */
#define HWT_PROBE_MIN_GAP_B  2u
/* uint32→uint16 的饱和值：字节间隔来自上电累计计数器之差，可能远超 uint16。
   直接窄化会**回卷**成一个看起来很小的值 ⇒ 必须钳顶，让"异常长"在表里仍然是"异常长"。 */
#define HWT_PROBE_LEN_SAT    65535u

/** 单个帧型的观测槽。 */
typedef struct {
    uint8_t  type;      /* 帧型字节（0x55 之后那一帧的第 2 字节）*/
    uint32_t count;     /* 受理的帧数 */
    uint16_t min_len;   /* 相邻帧头字节间隔的最小值 = 该型观测到的最短帧长 */
    uint16_t max_len;   /* 最大值；min≠max 就说明该型长度不唯一 ⇒ 不能按定长收 Body */
} HwtProbeSlot_t;

/** 直方图本体（ISR 只做整数比较与自增，无浮点、无打印、无阻塞）。 */
typedef struct {
    HwtProbeSlot_t slot[HWT_PROBE_SLOTS];
    uint8_t  n;             /* 已用槽数 */
    uint32_t dropped;       /* 槽满后丢弃的提交数 */
    /* ---- 下面是 ISR 侧胶水的跟踪状态（帧边界由调用方的状态机锚定，本结构不自己找 0x55）---- */
    uint32_t last_hdr;      /* 上一个被接受的 0x55 帧头的字节序号（1 基）*/
    uint8_t  pending_type;  /* 该帧头的帧型字节 */
    uint8_t  has_pending;   /* 1 = 帧型已知、还没等到下一个帧头，故尚未提交 */
} HwtProbe_t;

/* ---- 读回布局编译期断言 ----
   通过 ST-Link 直读 RAM 时外部解码脚本依赖固定结构体偏移，
   若字段或对齐变化会导致静默读错，故用 C99 兼容的数组维度在编译期锁定布局。 */
typedef char HwtProbeLayoutLock_t[
    (sizeof(HwtProbe_t)        == 112u &&   /* nm -S 实测 g_hwt_probe size = 0x70 */
     offsetof(HwtProbe_t, slot)         == 0u &&
     offsetof(HwtProbe_t, n)            == 96u &&
     offsetof(HwtProbe_t, dropped)      == 100u &&
     offsetof(HwtProbe_t, last_hdr)     == 104u &&
     offsetof(HwtProbe_t, pending_type) == 108u &&
     offsetof(HwtProbe_t, has_pending)  == 109u &&
     sizeof(HwtProbeSlot_t)             == 12u &&
     offsetof(HwtProbeSlot_t, count)    == 4u  &&
     offsetof(HwtProbeSlot_t, min_len)  == 8u  &&
     offsetof(HwtProbeSlot_t, max_len)  == 10u) ? 1 : -1];

/** 清零直方图与胶水状态。调用上下文：任务侧（初始化时）。 */
void HwtProbe_Init(HwtProbe_t *p);

/**
 * @brief 收到一个 0x55 帧头时，若有挂起的帧型，用它与上一帧头的字节差提交一条观测。
 * @param byte_idx 本帧头在上电累计 RX 字节计数里的序号（1 基；调用方已自增后再传）。
 *
 * 使用字节间隔而非假定定长，用于测量各帧型的实际字节长度。
 */
void HwtProbe_OnHeader(HwtProbe_t *p, uint32_t byte_idx);

/** @brief 收到帧头后的那个帧型字节（**任何值都收**，含被状态机丢弃的非角度帧）。 */
void HwtProbe_OnTypeByte(HwtProbe_t *p, uint8_t type);

/**
 * @brief 提交一次观测（一个刚结束的帧）。
 * @param p          直方图
 * @param type       该帧的帧型字节
 * @param len_bytes  距上一个 0x55 帧头的字节间隔（即该帧帧长）；
 *                   采用 uint32 防止累计字节计数器之差截断到 uint16 时回卷，
 *                   避免把超长异常间隔误判为短帧。
 * @return 0 = 被忽略（低于假同步下界）；1 = 已计入某槽；2 = 槽满被丢弃（计入 dropped）
 *
 * 调用上下文：ISR（USART2 单字节中断内），仅用整数比较与自增，无浮点、无打印、无阻塞。
 */
uint8_t HwtProbe_Record(HwtProbe_t *p, uint8_t type, uint32_t len_bytes);

/* ================= 0x52 旁路帧捕获（诊断用）=================
   HWT101CT 仅发 0x53（角度）与 0x52（角速度）两种 11 字节定长帧（各约 205 帧/s，无 0x50 加速度帧）。
   本结构记录 0x52 的原始三轴 int16 及自启动极值（mn/mx），仅作诊断观测，不做单位换算。 */
#define HWT_ALT_TYPE 0x52u

typedef struct {
    uint8_t  type;      /* 被捕获的帧型（= HWT_ALT_TYPE）*/
    uint32_t count;     /* 校验和通过的帧数 */
    int16_t  last[3];   /* 最近一帧的原始三轴 */
    int16_t  mn[3];     /* 自启动以来的最小值（有符号）*/
    int16_t  mx[3];     /* 自启动以来的最大值（有符号）*/
} HwtAlt_t;

/** @brief 该帧型是否走旁路收 Body。角度型必须返回 0 —— 被抢走就是 yaw 断供。 */
uint8_t HwtAlt_Wants(uint8_t type);

/** @brief 清零捕获表（含极值）。调用上下文：任务侧初始化。 */
void HwtAlt_Init(HwtAlt_t *c, uint8_t type);

/**
 * @brief 收到一条完整旁路帧（11 字节）。
 * @return 1 = 已计入；0 = 校验和错，整帧丢弃（不推进 count/极值，也不留粘滞状态）
 *
 * 调用上下文：**ISR**。只做定长求和 + 整数比较，无浮点、无打印。
 */
uint8_t HwtAlt_OnFrame(HwtAlt_t *c, const uint8_t *f);

/* ================= 整帧原文 + 逐字节极值 =================
   记录 11 字节整帧原文及逐字节位置极值，不依赖字段偏移或字节序假设，用于诊断帧内字节变化。 */
#define HWT_RAW_LEN 11u

typedef struct {
    uint8_t  type;                 /* 被捕获的帧型 */
    uint32_t count;                /* 校验和通过的帧数 */
    uint8_t  raw[HWT_RAW_LEN];     /* 最近一帧原文 */
    uint8_t  bmin[HWT_RAW_LEN];    /* 每个字节位置自启动以来的最小值 */
    uint8_t  bmax[HWT_RAW_LEN];    /* 每个字节位置自启动以来的最大值 */
} HwtRaw_t;

void    HwtRaw_Init(HwtRaw_t *c, uint8_t type);
uint8_t HwtRaw_OnFrame(HwtRaw_t *c, const uint8_t *f);   /* 0 = 坏校验和整帧丢 */

/* 原文表读回布局锁（实测值：44 字节，byte 数组无对齐空洞 ⇒ bmin@19、bmax@30） */
typedef char HwtRawLayoutLock_t[
    (sizeof(HwtRaw_t)                == 44u &&
     offsetof(HwtRaw_t, count)       == 4u  &&
     offsetof(HwtRaw_t, raw)         == 8u  &&
     offsetof(HwtRaw_t, bmin)        == 19u &&
     offsetof(HwtRaw_t, bmax)        == 30u) ? 1 : -1];

/* ================= (角度, 速率) 成对环形缓冲 =================
   极值式仪器在第一次大幅度动作后就饱和了（f4..f7 全开到 [00,FF]），再问不出东西。
   这里存**同一时刻的成对原始值**：0x53 的 yaw 原始 int16 + 0x52 的两个候选 int16。
   抽样本周期固定 ⇒ 不需要时间戳：相邻两条的 Δyaw ÷ (DECIM / 205 s) 就是参考速率，
   一次慢转 + 一次读即可同时定「哪个字段是 z 轴速率 / 符号 / 每 LSB 多少 °/s」。
   存的全是**未定标的原始 int16**：定标留给分析侧，避免在这里把猜测写成事实。 */
#define HWT_RING_N      24u   /* 条数 */
#define HWT_RING_DECIM  32u   /* 每 32 对存 1 条 ⇒ ≈6.4 条/s ⇒ 窗口 ≈3.7s */

typedef struct {
    int16_t yaw_raw;   /* 0x53 帧 f6f7 的原始值（**未**乘 sign/scale）*/
    int16_t a;         /* 0x52 帧 f4f5（小端）*/
    int16_t b;         /* 0x52 帧 f6f7（小端）*/
} HwtSample_t;

typedef struct {
    HwtSample_t s[HWT_RING_N];
    uint8_t  head;     /* 下一条写入位置 */
    uint8_t  filled;   /* 已填条数，封顶 HWT_RING_N */
    uint8_t  armed;    /* 1 = 已被运动触发 */
    uint8_t  full;     /* 1 = 攒满 N 条 ⇒ 冻结，不再覆盖（保住那一次运动）*/
    uint32_t pairs;    /* 累计对数（帧率统计用，不受触发影响）*/
    uint32_t since;    /* 武装以来累计对数（抽样本靠它数）*/
} HwtRing_t;

/* 触发死区（原始 LSB）。静止实测 |a|≤1、b=0，而手转一次就到千把量级 ⇒ 60 档既不会误触发
   （即使叠加 200Hz 振动噪声），又能在车一开始动时就抓到窗口起点。约当 3.7 °/s。 */
#define HWT_RING_TRIG_DB 60

void    HwtRing_Init(HwtRing_t *r);
/** @brief 收到一对（角度帧 + 速率帧）样本；返回 1 = 本对被存入环。 */
uint8_t HwtRing_OnPair(HwtRing_t *r, int16_t yaw_raw, int16_t a, int16_t b);

/* 环读回布局锁（sizeof=156：armed@146、full@147、pairs@148、since@152；读回 `mdb <addr> 156`）。 */
typedef char HwtRingLayoutLock_t[
    (sizeof(HwtSample_t)             == 6u   &&
     sizeof(HwtRing_t)               == 156u &&
     offsetof(HwtRing_t, head)       == 144u &&
     offsetof(HwtRing_t, filled)     == 145u &&
     offsetof(HwtRing_t, armed)      == 146u &&
     offsetof(HwtRing_t, full)       == 147u &&
     offsetof(HwtRing_t, pairs)       == 148u &&
     offsetof(HwtRing_t, since)       == 152u) ? 1 : -1];

/**
 * @brief 从帧内偏移 off 起按小端组合 int16（低字节在前）。
 * 统一供 hwt101.c 与各诊断捕获表调用，避免多处手写字节序。
 */
int16_t HwtProbe_I16LE(const uint8_t *f, uint8_t off);

/* ============ 角速度通道（控制输入，不受 GC1_IMU_PROBE 裁剪）============
   GC1_IMU_PROBE 仅裁剪上方四张诊断表；本节的 0x52 -> °/s 换算与新鲜度门常开。
   比赛构建下由控制台禁用 `wd=` 命令保证默认阻尼增益为 0。 */

/** 角速度每 LSB 对应的 °/s：厂商 ±2000 °/s 量程 ÷ 2^15（比例标定统一由 s_yaw_scale 承担）。 */
#define HWT_OMEGA_LSB_DPS  (2000.0f / 32768.0f)

/**
 * @brief 0x52 帧的原始 int16 字段 -> 控制系角速度（°/s，正方向与 HWT_YAW_SIGN 定义一致）。
 * @param field     帧内角速度字段（未定标的原始 int16）
 * @param yaw_sign  既有方向系数（HWT_YAW_SIGN）
 * @param yaw_scale 既有角度比例（s_yaw_scale）
 * @return yaw_sign × yaw_scale × field × HWT_OMEGA_LSB_DPS
 *
 * 符号完全由 yaw_sign 与 yaw_scale 决定，不在本函数内额外取负（翻面安装只需改 HWT_YAW_SIGN）。
 * field 与 d(yaw_raw)/dt 同号，与角度通道共用同一组 sign/scale 保持符号自洽。
 */
float HwtProbe_OmegaDps(int16_t field, float yaw_sign, float yaw_scale);

/**
 * @brief 新鲜度门：数据过期就当**静止**（返回 0），绝不拿旧值去 damp。
 * @param omega_dps   最近一帧定标好的 °/s
 * @param age_ms      now_ms − 最近一帧时刻（无符号差，回绕安全）
 * @param max_age_ms  允许龄（本模块 200Hz ⇒ 5ms 一帧；留 10 倍余量见 hwt101.c 宏注）
 * @return 新鲜时 omega_dps，否则 0.0f
 */
float HwtProbe_OmegaGuard(float omega_dps, uint32_t age_ms, uint32_t max_age_ms);

/* 捕获表的编译期布局锁（sizeof=28、mn@14、mx@20，int16 按 2 字节对齐；
   读回须用 `mdh <addr> 14`，勿用 mdw，因 mn/mx 横跨 32 位字边界）。 */
#if 1
typedef char HwtAltLayoutLock_t[
    (sizeof(HwtAlt_t)                 == 28u &&
     offsetof(HwtAlt_t, count)        == 4u  &&
     offsetof(HwtAlt_t, last)         == 8u  &&
     offsetof(HwtAlt_t, mn)           == 14u &&
     offsetof(HwtAlt_t, mx)           == 20u) ? 1 : -1];
#endif

#endif /* HWT101_PROBE_H */
