#ifndef APP_ODOMETRY_H
#define APP_ODOMETRY_H

#include <stdint.h>
#include <stdbool.h>

/* 编码器里程计（纯里程计直行/航迹推算用）
   原理：周期读 4 轮实时位置（Emm 短帧 0x36，单圈 0-65535 = 0-360°），
   软件跨圈累计 -> 每轮行驶弧长 -> 按实际有回应的轮数平均 = 车体沿行驶方向位移。
   正方向 = 各轮沿 wheel_dir_fwd 补偿后的"前进"方向（与 Chassis +vx 一致）。

   位移按本批可信增量积分（odom_geom.h 判据），两层判据：
     - 存活：本段内至少成功读到过一次 0x36 应答；
     - 可信：实际绝对路径与同段期望路径的交付比一致（参照值 >= 20mm 才启用）。
   四轮同窗时用四轮正交逆解；三轮使用固定缺轮逆解，不能直接除以 3。
   距离/横向/转角的分子与分母都只用可信轮，避免无应答或残缺读数轮拉偏结果。
   诊断判断：STOP 行的 a= 为存活轮数，wok= 为可信轮数（两者不等说明有轮被剔除）。

   约束：调用周期内单轮转角变化 < 0.5 圈（32768 counts）。
   150RPM 上限下周期 <= 200ms 均安全；本工程使用 50ms。 */

void  Odom_Reset(void);                   /* 清零累计与在线轮位图（每段开始时调用） */
uint8_t Odom_GetAliveWheels(void);        /* 本段内读到过回应的轮数 0..4（"存活"，仅诊断用） */
uint8_t Odom_GetTrustedWheels(void);      /* 最近一批分类的可信轮数 0..4（批缓存，
                                             批内一致；不代表本批读回成功轮数） */
bool Odom_HasLateralObservation(void);   /* 最近一批有效增量轮 ≥3 且已完成逆解；建基准/全盲为false */
void  Odom_GetReadStats(uint8_t idx, uint16_t *ok, uint16_t *timeout, uint16_t *mismatch,
                        uint16_t *bad_crc);
void  Odom_GetFailRx(uint8_t idx, uint8_t *out, uint8_t *len);
                                          /* 本段首次非超时失败的原始帧（≤12B；idx=[FL,FR,RL,RR]） */
                                          /* 本段 0x36 读回分类计数（idx = [FL,FR,RL,RR]；Odom_Reset 清零）
                                             四桶：成功 / 超时(无应答) / MISMATCH(帧不符) / BAD_CRC(信号质量) */
void  Odom_Update(void);                  /* 读 4 轮并累计（阻塞总线往返 ×4，约 25ms） */
float Odom_GetDistance(void);             /* 段内可信增量逆解累计 mm（带符号；增量积分，
                                             掩码切换不改写历史，对翻转天然连续） */
float Odom_GetWheelDistance(uint8_t idx); /* 单轮位移 mm，idx = [FL,FR,RL,RR]；idx>=4 返回 0 */
float Odom_GetYawChange(void);            /* 累计自转角 rad（+逆时针，原地旋转模型：s_i=sign_i·(a+b)·Δθ；
                                             仅可信增量轮 ≥3 的批次入账） */
float Odom_GetLateral(void);              /* 横向位移 mm（车体坐标 +y 左，麦轮正解；滚轮纯打滑不可见；
                                             仅可信增量轮 ≥3 的批次入账——对角双轮时 vx±vy 不可分辨） */
/* 原始（存活轮、不经可信掩码）口径——仅供斜行 Motion_Move 使用：
   短斜行段全程处于 X42 速度斜坡瞬态，四轮实际位移比例偏离指令比例，
   按指令形态/幅值的掩码会误剔其中一对轮导致进度失真。
   MOVE 使用本口径配读成功率守卫；纯轴段走可信掩码路径。 */
float Odom_GetDistanceRaw(void);          /* 存活轮平均位移 mm（不做可信剔除） */
float Odom_GetLateralRaw(void);           /* 存活轮横向位移 mm（同上） */

/* ---- 轮反馈新鲜度 ----
   GetAliveWheels 是"本段曾应答"位图、GetReadStats 是累计分类计数，
   本组接口给出时间维度的每轮健康。
   记录点 = Odom_Update 内每轮 0x36 读回的成败当刻（DeviceHealth_NoteRx/NoteError）。
   age 用调用方传入的 now_ms 与内部 BSP_Time_GetMs() 戳做无符号差：
   单次回绕安全；调用方必须与 BSP 同源。 */
#define ODOM_AGE_NEVER  0xFFFFFFFFu       /* 自 Odom_Reset 起从未成功读回 */

uint8_t  Odom_GetBaselinedMask(void);     /* 已建首次位置基准的轮位图（bit0=FL…bit3=RR） */
uint32_t Odom_WheelLastOkAgeMs(uint8_t idx, uint32_t now_ms);
                                          /* 距该轮最近一次成功读回的 ms；从未成功 = ODOM_AGE_NEVER */
uint16_t Odom_GetConsecFail(uint8_t idx); /* 该轮连续失败拍数（诊断辅助；成功即清零） */

/* ---- 带"本次成功位图 + 真实采样时刻"的四轮采集（停稳门证据 API）----
   轮侧停稳判定必须用本拍真实读回成功的四轮样本，缓存旧轮位不能冒充参考样本；
   观察窗必须从读回完成之后的真实采样时刻起算（Odom_WheelLastOkAgeMs 与
   Odom_GetWheelDistance 在读失败时仍保留缓存值）。
   语义：
   · 与 Odom_Update 走同一条读回路径（同样的累计、失败分类、健康记录），额外
     记录本次采集的逐轮成功位图与采样时刻；
   · pos_mm[i] 只在本次读回成功时有值（失败轮写 0 且 ok 位清零）；
   · sample_ms[i] = 该轮本次成功读回的当刻（BSP 同源）；done_ms = 四轮全部读毕
     之后的当刻（真实采样完成时间，观察窗应从它起算）；
   · 读回是有界阻塞的（单轮最坏 ~25ms 超时 ×4），sample_ms/done_ms 之间可有
     ~100ms 差。
   返回值 = ok_mask（out 为空返回 0 且不读总线）。 */
typedef struct {
    float    pos_mm[4];     /* 该轮累计位移 mm（本次读回成功才有值；失败 = 0） */
    uint32_t sample_ms[4];  /* 该轮本次成功读回时刻 ms（失败 = 0，ok 位为 0） */
    uint8_t  ok_mask;       /* bit0=FL … bit3=RR：本次真正读回成功的轮 */
    uint32_t started_ms;    /* 本批首轮读回之前（停稳引用批晚于停车完成的判据源） */
    uint32_t done_ms;       /* 四轮读毕之后（≥ 任一 sample_ms） */
    uint32_t sample_generation; /* 本批代次（参考/评估不得复用一代的判据源） */
} OdomCapture_t;

uint8_t Odom_Capture(OdomCapture_t *out);

/* ---- 唯一采样 producer 的批快照与共享账 ----
   同一批同时保存 raw_counts[4]、ok_mask、sample_ms[4]、started_ms、done_ms、
   严格单调非零 sample_generation；硬件读回只在唯一采样 producer
   （Odom_Update/Odom_ProduceBatch/Odom_Capture 的内部采集路径）发生；
   健康计数与采样戳也只在这里记。所有消费者（Motion 段账、停稳、NavPose 旁路）
   只读同一份批快照与原戳。
   · 逻辑拍 = BSP 毫秒时刻：Odom_Update/Odom_ProduceBatch 在同一毫秒内至多采集
     一次（同批只积分一次；重复调用复用同批，不重复读总线、不重复积分段账）。
   · Odom_Capture（停稳参考/评估）强制新批：窗口两端必须不同真实 generation，
     不受同拍复用约束。
   · Odom_CaptureRaw 是纯快照拷贝：不访问总线；返回最近一批的原文（从未采集过
     时 ok_mask=0）；同拍 Motion 采样 + NavPose 消费只做 4 次真实读。
   · Odom_Reset 只清段账/段基准，不清批代次与批原文——NavPose 旁路的全局连续性
     不依赖段账。 */
typedef struct {
    uint16_t raw_counts[4];  /* 本批单圈原始计数 0..65535（失败轮=0，ok 位=0） */
    uint8_t  ok_mask;        /* bit0=FL … bit3=RR：本批真正读回成功的轮 */
    uint32_t sample_ms[4];   /* 该轮本批成功读回时刻 ms（失败=0） */
    uint32_t started_ms;     /* 本批首轮读回**之前**的时刻 */
    uint32_t done_ms;        /* 四轮读毕之后（≥ 任一 sample_ms） */
    uint32_t sample_generation; /* 批代次：严格单调非零；Odom_Reset 不清 */
} OdomRawCapture_t;

/* 纯快照：拷贝最近一批（含 generation）；不读总线。返回本批 ok_mask。 */
uint8_t Odom_CaptureRaw(OdomRawCapture_t *out);
/* 唯一 producer 入口：本毫秒尚无批 => 执行 4 轮真实采集（含段账积分、
 * 健康计数、批快照落账）并返回 true；本毫秒已有批 => 返回 false（复用同批）。
 * Odom_Update ≡ (void)Odom_ProduceBatch()。 */
bool Odom_ProduceBatch(void);
/* 最近一批的 generation（0=从未采集）。 */
uint32_t Odom_BatchGeneration(void);

/* odometry 跨圈归约+轮方向+每count弧长公式的复用出口：
   delta_counts = 旁路两次原始计数之差（未归约，可跨圈）。
   归约与 odom_produce 逐字同款（±32768 wrap）；delta 恰为 ±32768
   = ±半圈不可判定，调用方必须先自行拒判（本函数照旧返回归约后的量纲值）。
   idx = [FL,FR,RL,RR]；idx>=4 返回 0。 */
float Odom_RawDeltaMm(uint8_t idx, int32_t delta_counts);

/* 跨 Odom_Reset 的连续四轮累计弧长（mm，随每拍 0x36 读回单调积分，单轮失联恢复后无缝补齐）：
   若四轮均已建立连续基准则返回 true 并输出各轮累计弧长与当前批代次。 */
bool Odom_GetTotalWheelMm(float out[4], uint32_t *gen_out);

#endif
