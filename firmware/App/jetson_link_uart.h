/**
 * @file jetson_link_uart.h
 * @brief JetsonLink V1.5 的 USART3 HAL glue 层：武装 RX IT + ISR 喂解析 + 帧出口
 *
 * 分层：jetson_link.c/h = HAL-free 帧解析核心（可主机单测）；
 *       本文件 = 依赖 huart3/HAL 的 glue，仿 Drivers/HWT101/hwt101.c 单字节 IT 模式。
 * 挂载：uart_callbacks.c 的 HAL_UART_RxCpltCallback/ErrorCallback 按 USART3 路由到
 *       JetLink_OnRxByte/JetLink_OnUartError；freertos.c Init 调 JetLink_Init。
 * 边界：本层做「链路武装 + 帧收发出口 + 计数 + 业务挂接（OnFrame 分发：
 *       HB 字段解析刷新在线状态 / VISION_RESULT 抓取门槛判定）+ 发送侧
 *       （VISION_REQUEST 编码后经 USART3 阻塞发送 + 请求窗口登记/超时作废 +
 *       场景命令 V|mode| ASCII 行）」；解码/判定/编码逻辑在 HAL-free 核心
 *       （jetson_link.c），本层只持业务状态与 HAL 收发。
 */
#ifndef APP_JETSON_LINK_UART_H
#define APP_JETSON_LINK_UART_H

#include <stdbool.h>
#include "jetson_link.h"   /* JetLinkFrame_t / msg_type 常量 */

/* ---- USART3 中断侧（由 uart_callbacks.c 按 Instance 路由调用） ---- */
void JetLink_Init(void);          /* 复位解析器 + 武装 USART3 单字节 RX IT */
void JetLink_OnRxByte(void);      /* RxCplt：喂 FeedByte + 存最新可信帧 + 重武装 */
void JetLink_OnUartError(void);   /* Error：复位 + 重武装（防一次 ORE 后 RX 永久失能） */

#if defined(GC1_TT_LEG) && GC1_TT_LEG
/* TT 视觉腿独占 RESULT；切换时丢弃旧帧，避免跨腿复用。 */
void JetLink_ClaimTtVision(bool claimed);
#endif

/* ---- 任务侧出口（JetsonLinkTask 轮询） ---- */
/**
 * @brief 取走最新可信帧（若有），并按 msg_type 分类计数
 * @param out 非空则写入帧快照（NVIC 短暂屏蔽防 ISR 拷贝撕裂）；可传 NULL 仅消费
 * @return 1=本次取到帧；0=无新帧
 */
int JetLink_Poll(JetLinkFrame_t *out);

uint32_t JetLink_GetLastRxTick(void);    /* 最后收到可信帧的 HAL tick（ms，回绕用无符号差值比较） */
uint32_t JetLink_GetStat(uint8_t which); /* 读取计数，which 见下 */

/* JetLink_GetStat 的 which 取值 */
#define JETLINK_STAT_OK        0u  /* CRC+version 通过的可信帧总数 */
#define JETLINK_STAT_ERR_CRC   1u  /* CRC 错丢弃 */
#define JETLINK_STAT_ERR_VER   2u  /* version≠0x03 拒收 */
#define JETLINK_STAT_ERR_LEN   3u  /* payload_len 超限丢弃 */
#define JETLINK_STAT_HEARTBEAT 4u  /* 以下按 msg_type 分类（Poll 时计） */
#define JETLINK_STAT_RESULT    5u
#define JETLINK_STAT_REQUEST   6u
#define JETLINK_STAT_OTHER     7u
#define JETLINK_STAT_GATE_OK   8u  /* 抓取门槛判 OK 次数 */
#define JETLINK_STAT_GATE_REJ  9u  /* 抓取门槛判拒绝次数 */
#define JETLINK_STAT_REQ_TX    10u /* 发送侧：VISION_REQUEST 成功发送+登记次数 */
#define JETLINK_STAT_REQ_TO    11u /* 发送侧：请求窗口“零响应”到期次数（窗口内一个匹配 RESULT 都没收到） */
#define JETLINK_STAT_REQ_FAIL  12u /* 发送侧：请求发送失败次数（USART3 HAL 错误） */

/* ---- 帧业务挂接（HB 状态 + VISION_RESULT 抓取门槛；任务侧调用） ---- */
/**
 * @brief 帧业务分发：按 msg_type 解码并刷新业务状态（任务上下文调用）
 *        HEARTBEAT → 刷新最近 HB/接收时刻（在线判定数据源）
 *        VISION_RESULT → 解码 + 抓取门槛判定（结果经 JetLink_GetLastGate 可查）
 */
void JetLink_OnFrame(const JetLinkFrame_t *f);

/** @brief 最近一次 HEARTBEAT（返回 1=曾收到，out 写入字段；0=从未收到，out 不写） */
int JetLink_GetHb(JetLinkHeartbeat_t *out);

/** @brief 心跳在线判定（now_ms 传 HAL_GetTick；从未收到=离线） */
int JetLink_GetHbOnline(uint32_t now_ms);

#if (defined(GC1_DBG04_MODE) && (GC1_DBG04_MODE == 1)) || (defined(GC1_TT_LEG) && GC1_TT_LEG) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
/**
 * @brief 最近一次成功解码的 VISION_RESULT 只读快照（台架视觉闭环用，BENCH 组合专属）
 * @param out 非空则写结果字段；seq/tick 非空则写对应 sequence 与接收 tick
 * @return 1=曾有结果；0=从未收到
 * @note 只读快照，不参与抓取门槛判定，也不代表"允许抓"；闭环判定由调用方按
 *       像素误差死区自行计算。
 */
int JetLink_GetLastVision(JetLinkVisionResult_t *out, uint16_t *seq, uint32_t *tick);
#endif

/** @brief 最近一次 VISION_RESULT 抓取门槛判定结果（初值 REJ_NO_REQ） */
JetLinkGateResult_t JetLink_GetLastGate(void);

/**
 * @brief 设置抓取门槛上下文（整体覆盖；常规流程走 JetLink_SendRequest + JetLink_Poll）
 * @note 测试/特殊场景用；运行期请求登记由 SendRequest 完成，
 *       会话（jetson_session_id）由 HB 到达与 SendRequest 双路径跟踪。
 */
void JetLink_SetGateCtx(const JetLinkGateCtx_t *ctx);

/* ---- 发送侧（REQUEST 发送器 + 场景命令 + 窗口推进） ---- */

/* 场景命令 mode（V|mode|<name>，ASCII 行；视觉侧 regex 窗口匹配，无需 ACK） */
#define JETLINK_VMODE_IDLE      0u
#define JETLINK_VMODE_MAT       1u
#define JETLINK_VMODE_RING      2u
#define JETLINK_VMODE_MAT_ORDER 3u   /* 预留（三色左右顺序），未实现勿用 */
#define JETLINK_VMODE_TURNTABLE 4u   /* 转盘监测（视觉侧
                                        vision_main turntable 场景：点名色每帧回报、
                                        无等停/无锁存，时机决策在 MCU 侧；台架命令 y=5） */

/**
 * @brief 发送一帧 VISION_REQUEST 并登记请求窗口（任务上下文；同一时刻最多 1 个未完成请求）
 * @param p 请求参数（uptime_ms 由本函数覆写为 HAL_GetTick，调用方可传 0）
 * @return 1=发送成功且窗口开启；0=参数错/USART3 发送失败（未登记）
 * @note 登记内容：seq（自增，0 保留）、deadline、elapsed=0；session 由 HB 到达持续跟踪。
 *       窗口由 JetLink_Poll 周期推进：elapsed>deadline 即关闭（迟到结果转判 REJ_NO_REQ）；
 *       rto 只统计“零响应”窗口。
 */
int JetLink_SendRequest(const JetLinkRequestParams_t *p);

/**
 * @brief 发送场景命令 ASCII 行 "V|mode|<name>\n"（MCU 主导场景切换）
 * @param mode JETLINK_VMODE_*；越界返回 0
 * @return 1=发送成功；0=失败
 */
int JetLink_SendVisionMode(uint8_t mode);

/* ---- 显示推送：任务码行 / 计数行 ----
   格式：`V|tc|<15字符>\n` 、 `V|stat|<抓取>|<放置>\n`（与 V|mode| 同族 ASCII 行，
   视觉侧 regex 窗口匹配，无 ACK）。节流（读码即发/变更即发/1Hz 保活）由调用方实现。 */

/**
 * @brief 发送任务码行 "V|tc|<code15>\n"
 * @param code15 锁存任务码（TaskCode_t.raw，15 字符 + NUL）
 * @return 1=发送成功；0=参数错/发送失败
 */
int JetLink_SendDisplayTc(const char *code15);

/**
 * @brief 发送计数行 "V|stat|<grasp>|<place>\n"（值域 0..6 / 0..12）
 * @return 1=发送成功；0=发送失败
 */
int JetLink_SendDisplayStat(uint8_t grasp, uint8_t place);

/** @brief 未完成请求的 sequence（0=无未完成请求；供台架 [JL] 观测） */
uint16_t JetLink_GetPendingReqSeq(void);

/** @brief 累计接收字节数（端口活动探针） */
uint32_t JetLink_GetRxByteCount(void);

/**
 * @brief 设置抓取门槛允许的 coord_mode 掩码
 *        （bring-up=JETLINK_GATE_ALLOW_PIXEL_CENTER；标定后切 JETLINK_GATE_ALLOW_MM_0P1；
 *          JetLink_Init 默认 bring-up 集）
 */
void JetLink_SetAllowedCoordMask(uint8_t mask);

/* ============================================================================
 * 启动链路（控制槽取出 + ARM03_STATE 发送）
 * ========================================================================== */

#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)

/**
 * @brief 取走控制待取槽里的 UI_START_REQUEST（任务上下文）。
 *
 * 控制槽与 HB/RESULT 的 latest 槽**分开**：0x30 到达后不会被后续 HB 覆盖，
 * 反之启动帧也不会顶掉正常帧。槽满时 ISR 不覆盖旧请求（只记账）。
 *
 * @return 1 = 取到并通过严格解码（*out 有效）；0 = 无待取请求或解码失败（已取走）
 */
int JetLink_TakeUiStart(JetLinkUiStart_t *out);

/** @brief 槽占用期间又到达的 0x30 条数（任务侧据此报 BUSY；不覆盖旧请求） */
uint32_t JetLink_GetCtrlOverflow(void);

/** @brief 最近一条已解码启动请求（只读；1=有，0=从未收到） */
int JetLink_GetLastUiStart(JetLinkUiStart_t *out);

/**
 * @brief 发送一帧 ARM03_STATE(0x31, payload 48B)。
 * @note 必须由**唯一的 UART 发送者**（JetsonLinkTask）调用；内部 sequence 自增。
 * @return 1=已写出；0=参数错/发送失败
 */
int JetLink_SendArm03State(const JetLinkArm03State_t *p);

/** @brief 当前已绑定的控制会话令牌（1=已绑定；0=未绑定，调用方不得伪造） */
int JetLink_GetBoundControlEpoch(uint64_t *out);

/** @brief MCU 侧绑定控制会话令牌（只在初始化阶段调一次） */
int JetLink_BindControlEpochUart(uint64_t epoch);

#endif /* GC1_DBG03_MODE != 0 */

#if (defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
/* Only the existing JetsonLinkTask may call this transmitter. */
int JetLink_SendOwnedBytes(const uint8_t *bytes,uint16_t count);
#endif

#if defined(GC1_NAV) && GC1_NAV
/* NAV 上行 0x40 请求唯一发送接缝(组帧+CRC+owned-bytes 出口);
 * 仅 owner 装配(SetTransport)路径调用。 */
#include "nav_wire.h"
bool JetLink_SendNavRequestFrame(const JetNavRequest_t *q);
/* 0x44/0x46/0x47 上行唯一发送接缝（同款组帧；外层 flags=2/1/2）。
 * 仅 NAV owner（X42Task 装配路径）调用；短写/HAL 失败如实 false。 */
bool JetLink_SendNavPoseFrame(const JetNavPose_t *p);
bool JetLink_SendNavAckFrame(const JetNavAck_t *a);
bool JetLink_SendNavStateFrame(const JetNavState_t *s);
#endif

#endif /* APP_JETSON_LINK_UART_H */
