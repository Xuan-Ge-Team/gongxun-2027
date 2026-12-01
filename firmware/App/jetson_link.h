/**
 * @file jetson_link.h
 * @brief STM32–Jetson V1.5 协议帧解析核心（HAL-free，可主机单测）
 *
 * 帧结构（总帧长 = 11 + payload_len）：
 *   SOF(2B A5 5A) | version(1) | msg_type(1) | flags(1) | sequence(2,LE)
 *   | payload_len(2,LE) | payload(N) | crc16(2,LE)
 * CRC：CRC-16/CCITT-FALSE，覆盖 version→payload（不含 SOF、不含 CRC 自身），小端。
 *
 * 本模块做「字节流 → 帧」的解析与校验 + 业务判定（HB 字段解码 /
 * 在线判定 / VISION_RESULT 抓取门槛，均为纯函数，HAL-free 可主机单测）；
 * USART3 硬件对接（HAL_UART_Receive_IT / 回调挂载）在 jetson_link_uart 层完成。
 * 控制权原则：本模块只解析/判定、不发命令；version≠0x03 一律拒收。
 */
#ifndef APP_JETSON_LINK_H
#define APP_JETSON_LINK_H

#include <stdint.h>

/* ---- 协议常量 ---- */
#define JETLINK_VERSION        0x03u   /* V1.5 线上版本字节（V1.4=0x02，不混跑） */
#define JETLINK_SOF0           0xA5u
#define JETLINK_SOF1           0x5Au
#define JETLINK_HEADER_LEN     7u      /* version..payload_len（CRC 覆盖区头部） */
#define JETLINK_CRC_LEN        2u
#define JETLINK_MAX_PAYLOAD    64u     /* payload_len 上限（0..64），超限即拒重同步 */

/* msg_type（未列出的类型透传不解语义） */
#define JETLINK_MSG_HEARTBEAT        0x01u
#define JETLINK_MSG_VISION_REQUEST   0x10u
#define JETLINK_MSG_VISION_RESULT    0x11u
#define JETLINK_MSG_CHECK_REQUEST    0x12u
#define JETLINK_MSG_CHECK_OBSERVATION 0x13u
#define JETLINK_MSG_DEVICE_STATUS    0x20u

/* ---- 启动与状态增量消息（0x30/0x31） ----
 * 独立于 HB/REQUEST/RESULT/DEVICE_STATUS 与 V|mode|/V|tc|/V|stat| 布局。 */
#define JETLINK_MSG_UI_START_REQUEST 0x30u
#define JETLINK_MSG_ARM03_STATE      0x31u

#define JETLINK_UI_EXT_VERSION       1u    /* ext_version 固定 1 */
#define JETLINK_UI_OP_START          1u    /* operation 固定 1=START，不接受远程 JOG/取消 */
/* payload 21B，尾部 1B 为 side（1=北侧启停区/长按、2=南侧启停区/滑动）；
 * 起点随同一次 START 一次入链，双端同步。 */
#define JETLINK_UI_START_PAYLOAD_LEN 21u
#define JETLINK_UI_START_FRAME_LEN   (11u + JETLINK_UI_START_PAYLOAD_LEN)   /* 32 */
#define JETLINK_ARM03_STATE_PAYLOAD_LEN 48u
#define JETLINK_ARM03_STATE_FRAME_LEN   (11u + JETLINK_ARM03_STATE_PAYLOAD_LEN)  /* 59 */

/* UI_START_REQUEST(0x30) 反序列化结果（21B payload，逐字节小端还原） */
typedef struct {
    uint8_t  ext_version;      /* 必须 == JETLINK_UI_EXT_VERSION */
    uint8_t  operation;        /* 必须 == JETLINK_UI_OP_START */
    uint16_t jetson_session;   /* 必须与当前新鲜 HB 会话一致 */
    uint32_t request_id;       /* 非零，本桥进程内严格递增 */
    uint64_t controller_epoch; /* MCU 当前有效控制会话令牌，不得 0 */
    uint32_t offer_generation; /* 回显最近一份新鲜状态的授权代次 */
    uint8_t  side;             /* 1=北侧（长按）/2=南侧（滑动）；0 拒 */
} JetLinkUiStart_t;

/* ARM03_STATE(0x31) 编码参数（48B payload）。字段名对应 Arm03Snapshot_t 的线上投影；
 * 本模块只做字节搬运，不做状态机判定（判定在 arm.c 的 Arm03_* 内）。 */
typedef struct {
    uint8_t  state;            /* Arm03State_t */
    uint8_t  mode;             /* 1=DIAG 2=STARTUP */
    uint8_t  receipt;          /* Arm03Receipt_t */
    uint16_t error;            /* Arm03Error_t */
    uint16_t readiness_mask;   /* bit0..6，其他位 0 */
    uint16_t flags;            /* bit0 start_consumed / bit1 stop_pending / bit2 theta_hold_pending */
    uint8_t  active_mask;      /* theta/lift/tele/grip = bit0..3 */
    uint8_t  done_mask;        /* 同上 */
    uint64_t controller_epoch; /* 0 = 会话源不可用 */
    uint16_t request_session;
    uint8_t  request_source;   /* SCREEN=1/PA5=2/BENCH=3，无请求 0 */
    uint32_t request_id;
    uint32_t action_generation;
    uint32_t controller_uptime_ms;
    uint32_t offer_generation;
    uint32_t fault_mask;
    uint32_t sampled_ms;
} JetLinkArm03State_t;

/* 检查通道编解码；仅做帧编解码，不负责物理持料/放稳判定。 */
#define JETLINK_CHECK_SCHEMA 1u
#define JETLINK_CHECK_REQ_PAYLOAD_LEN 52u
#define JETLINK_CHECK_OBS_PAYLOAD_LEN 64u
#define JETLINK_CHECK_REQ_FRAME_LEN 63u
typedef enum { JETLINK_CHECK_HOLD = 1, JETLINK_CHECK_RELEASE = 2 } JetLinkCheckKind_t;
typedef enum { JETLINK_CHECK_BASELINE = 1, JETLINK_CHECK_EVALUATE = 2,
               JETLINK_CHECK_CANCEL = 3 } JetLinkCheckPhase_t;
typedef enum {
    JETLINK_CHECK_OBSERVED = 0, JETLINK_CHECK_BASELINE_READY = 1,
    JETLINK_CHECK_NO_TARGET = 2, JETLINK_CHECK_UNRELIABLE = 3,
    JETLINK_CHECK_CAMERA_OFFLINE = 4, JETLINK_CHECK_MODEL_UNAVAILABLE = 5,
    JETLINK_CHECK_CONFIG_INVALID = 6, JETLINK_CHECK_TIMEOUT = 7,
    JETLINK_CHECK_CANCELED = 8, JETLINK_CHECK_ID_MISMATCH = 9
} JetLinkCheckStatus_t;

typedef struct {
    uint8_t kind, phase;
    uint64_t controller_epoch;
    uint32_t work_epoch, work_operation_id, command_id, check_id;
    uint16_t jetson_session, scene, cal_version, machine_id, profile_id;
    uint8_t material_class, target_index, endpoint_index;
    uint16_t window_ms;
    uint64_t baseline_token;
} JetLinkCheckRequest_t;

typedef struct {
    uint8_t kind, phase, status;
    uint64_t controller_epoch;
    uint32_t work_epoch, work_operation_id, command_id, check_id;
    uint16_t jetson_session, profile_id, cal_version, machine_id;
    uint64_t baseline_token;
    uint32_t first_frame_id, last_frame_id;
    uint16_t frame_count;
    uint8_t detected_class, valid_flags;
    uint16_t latest_frame_age_ms, confidence_min_permille;
    uint16_t area_ratio_permille, center_shift_max_px;
} JetLinkCheckObservation_t;

/* VISION_REQUEST(0x10) payload 16B */
#define JETLINK_REQ_PAYLOAD_LEN      16u
#define JETLINK_REQ_FRAME_LEN        (11u + JETLINK_REQ_PAYLOAD_LEN)   /* 27 */
/* flags 位（REQUEST 帧固定 REQUEST|ACK_REQUIRED=0x05） */
#define JETLINK_FLAG_REQUEST         0x01u
#define JETLINK_FLAG_RESPONSE        0x02u  /* 响应/时间映射原文回显 */
#define JETLINK_FLAG_ACK_REQUIRED    0x04u
/* vision_task（REQUEST @0） */
#define JETLINK_TASK_MATERIAL        1u   /* 物料 */
#define JETLINK_TASK_RING            2u   /* 圆环 */
#define JETLINK_TASK_QR              3u   /* 二维码 */
#define JETLINK_TASK_OBSTACLE        4u   /* 障碍 */
/* output_frame（REQUEST @3） */
#define JETLINK_FRAME_CAMERA         0u
#define JETLINK_FRAME_TOWER_ROT      1u
#define JETLINK_FRAME_BODY           2u

/* coord_mode */
#define JETLINK_COORD_MM_0P1         0u  /* dx/dy = 0.1mm，calib_ver≥1，yaw_error 有效 */
#define JETLINK_COORD_PIXEL_CENTER   1u  /* dx/dy = 相对画面中心像素偏移，仅 bring-up */

/* align_stage（0–4 固定枚举值） */
#define JETLINK_STAGE_NA             0u
#define JETLINK_STAGE_COARSE         1u
#define JETLINK_STAGE_TOP_CONFIRM    2u
#define JETLINK_STAGE_GRASP_READY    3u
#define JETLINK_STAGE_TOP_UNRELIABLE 4u

/* ---- HEARTBEAT 常量 ---- */
#define JETLINK_HB_PAYLOAD_LEN       12u
#define JETLINK_ROLE_STM32           0u
#define JETLINK_ROLE_JETSON          1u

/* run_state（双向按 role 解释） */
#define JETLINK_RUN_BOOT             0u
#define JETLINK_RUN_READY            1u
#define JETLINK_RUN_RUNNING          2u
#define JETLINK_RUN_BUSY             3u
#define JETLINK_RUN_RECOVERY         4u
#define JETLINK_RUN_SAFE_STOP        5u
#define JETLINK_RUN_FINISHED         6u
#define JETLINK_RUN_FAULT            7u

/* health_flags 位（bit0..6 已定义；bit7-15 保留必须 0） */
#define JETLINK_HBFLAG_PROTOCOL_LINK (1u << 0)
#define JETLINK_HBFLAG_UART          (1u << 1)
#define JETLINK_HBFLAG_BUS           (1u << 2)
#define JETLINK_HBFLAG_SENSOR        (1u << 3)
#define JETLINK_HBFLAG_ACTUATOR      (1u << 4)
#define JETLINK_HBFLAG_POWER         (1u << 5)
#define JETLINK_HBFLAG_CONFIG_VALID  (1u << 6)
#define JETLINK_HBFLAG_RESERVED_MASK 0xFF80u

/* 心跳时序：周期 200ms；连续 1000ms 无心跳 → 视觉不可用 */
#define JETLINK_HB_PERIOD_MS         200u
#define JETLINK_HB_OFFLINE_MS        1000u

/* VISION_RESULT status（0..8 全集） */
#define JETLINK_ST_SUCCESS           0u
#define JETLINK_ST_NO_TARGET         1u
#define JETLINK_ST_LOW_CONFIDENCE    2u
#define JETLINK_ST_CAMERA_OFFLINE    3u
#define JETLINK_ST_MODEL_UNAVAILABLE 4u
#define JETLINK_ST_CALIBRATION_ERROR 5u
#define JETLINK_ST_TIMEOUT           6u
#define JETLINK_ST_INTERNAL_ERROR    7u
#define JETLINK_ST_CANCELED          8u

/* 逐字节喂入的解析状态 */
typedef enum {
    JETLINK_RX_MORE = 0,      /* 帧未收完，继续喂 */
    JETLINK_RX_OK,            /* 收到完整帧：CRC 通过且 version==0x03 */
    JETLINK_RX_ERR_CRC,       /* CRC 不符（丢弃，不回复） */
    JETLINK_RX_ERR_VERSION,   /* CRC 可信但 version≠0x03（拒收计离线） */
    JETLINK_RX_ERR_LEN,       /* payload_len 超上限（丢弃重同步） */
} JetLinkRxStatus_t;

/* 解析出的通用帧（仅 JETLINK_RX_OK 时有效） */
typedef struct {
    uint8_t  version;
    uint8_t  msg_type;
    uint8_t  flags;
    uint16_t sequence;                        /* 小端已还原 */
    uint16_t payload_len;
    uint8_t  payload[JETLINK_MAX_PAYLOAD];
} JetLinkFrame_t;

/* VISION_RESULT 反序列化结果（32 字节布局；多字节字段小端已还原） */
typedef struct {
    uint8_t  status;
    uint8_t  coordinate_frame;
    uint8_t  algorithm_source;
    uint8_t  detected_class;
    int32_t  dx;                  /* coord_mode=0→0.1mm / =1→像素 */
    int32_t  dy;
    int16_t  yaw_error;           /* 0.01deg；PIXEL 模式为 0 */
    uint16_t confidence;          /* permille 0..1000 */
    uint32_t frame_age_ms;
    uint16_t processing_ms;
    uint16_t calibration_version; /* 0=未标定 */
    int32_t  tower_yaw_mrad;      /* PIXEL 模式为 0 */
    uint16_t session_id;
    uint8_t  coord_mode;          /* JETLINK_COORD_* */
    uint8_t  align_stage;         /* JETLINK_STAGE_* */
} JetLinkVisionResult_t;

/* HEARTBEAT 反序列化结果（payload 12B；多字节小端已还原） */
typedef struct {
    uint8_t  role;            /* JETLINK_ROLE_* */
    uint8_t  run_state;       /* JETLINK_RUN_* */
    uint16_t health_flags;    /* JETLINK_HBFLAG_* 位或；bit7-15 应 0 */
    uint32_t uptime_ms;
    uint16_t config_version;
    uint16_t session_id;      /* 非零；RESULT 的 session_id 必须与之相等 */
} JetLinkHeartbeat_t;

/* VISION_REQUEST 参数（16B；编码用，HAL-free） */
typedef struct {
    uint8_t  vision_task;    /* JETLINK_TASK_* */
    uint8_t  target_class;   /* 0 任意 / 1 红 / 2 黄 / 3 蓝 / 4 绿 / 5 黑 / 6 浅蓝 */
    uint8_t  target_index;   /* 0 不指定，其他按任务上下文 */
    uint8_t  output_frame;   /* JETLINK_FRAME_* */
    uint8_t  profile_id;     /* 标定/场景 profile */
    uint16_t deadline_ms;    /* 1..5000：从首次发送计的总截止（=max_frame_age_ms；ACK 重发不重置） */
    uint32_t uptime_ms;      /* 请求发出时刻（glue 填 HAL_GetTick；仅日志，重发须冻结首帧值） */
    int32_t  tower_yaw_mrad; /* 相机旋转补偿参考（PIXEL 阶段填 0） */
} JetLinkRequestParams_t;

/* 抓取门槛上下文。REQUEST 侧未登记时
   req_pending=0 → 一切 RESULT 判 REJ_NO_REQ（“迟到结果直接丢弃”的正确行为）。 */
typedef struct {
    uint8_t  req_pending;        /* 1=有未完成 VISION_REQUEST，0=无 */
    uint16_t req_sequence;       /* 未完成请求的 sequence（响应匹配） */
    uint8_t  allowed_coord_mask; /* JETLINK_GATE_ALLOW_* 位或（当前阶段允许集） */
    uint16_t req_deadline_ms;    /* 原请求 deadline_ms（frame_age 与本地耗时上限） */
    uint32_t req_elapsed_ms;     /* 首次发出→本判定时刻的本地耗时（调用方算） */
    uint16_t jetson_session_id;  /* 当前 Jetson HB session_id（0=未登记） */
} JetLinkGateCtx_t;

/* 阶段允许集位掩码：bring-up={PIXEL_CENTER}，标定后={MM_0p1} */
#define JETLINK_GATE_ALLOW_MM_0P1       (1u << JETLINK_COORD_MM_0P1)
#define JETLINK_GATE_ALLOW_PIXEL_CENTER (1u << JETLINK_COORD_PIXEL_CENTER)

/* 抓取门槛判定结果（OK 才允许抓放；其余为拒绝原因） */
typedef enum {
    JETLINK_GATE_OK = 0,          /* 允许抓放（全条件满足） */
    JETLINK_GATE_REJ_NO_REQ,      /* 无未完成请求（迟到/未请求结果，丢弃） */
    JETLINK_GATE_REJ_SEQUENCE,    /* sequence 与未完成请求不匹配 */
    JETLINK_GATE_REJ_SESSION,     /* session_id 未登记或不匹配（会话代际作废） */
    JETLINK_GATE_REJ_STATUS,      /* status != SUCCESS */
    JETLINK_GATE_REJ_COORD_MODE,  /* coord_mode 未知或不在当前阶段允许集 */
    JETLINK_GATE_REJ_SELF_CHECK,  /* 自洽校验失败（PIXEL 约束 / MM calib=0） */
    JETLINK_GATE_REJ_STAGE,       /* align_stage != GRASP_READY */
    JETLINK_GATE_REJ_AGE,         /* frame_age 或本地耗时 > deadline_ms */
} JetLinkGateResult_t;

/**
 * @brief CRC-16/CCITT-FALSE（poly 0x1021, init 0xFFFF, refin/refout=false, xorout 0）
 * @param data 覆盖区首字节（= version 字节，不含 SOF）
 * @param len  覆盖区长度（= JETLINK_HEADER_LEN + payload_len）
 */
uint16_t JetLink_Crc16(const uint8_t *data, uint16_t len);

/**
 * @brief 逐字节喂入解析状态机（HAL-free，可在 USART3 RX ISR 上下文调用）
 * @param b    本字节
 * @param out  仅当返回 JETLINK_RX_OK 时写入完整帧；其余情况不改
 * @return 本字节后的解析状态；RX_OK 表示收完一个可信帧
 * @note 每帧收完/出错即自动重同步到 SOF，无跨帧状态泄漏。
 */
JetLinkRxStatus_t JetLink_FeedByte(uint8_t b, JetLinkFrame_t *out);

/**
 * @brief 复位解析状态机（重新武装到等 SOF；链路错误/重连后调用）
 */
void JetLink_Reset(void);

/**
 * @brief 从 VISION_RESULT 帧反序列化字段（32B 布局，逐字节小端还原）
 * @param f    已解析帧（要求 msg_type==0x11 且 payload_len==32）
 * @param out  反序列化结果
 * @return 1 成功；0 失败（入参空 / msg_type / payload_len 不符）
 */
int JetLink_DecodeVisionResult(const JetLinkFrame_t *f, JetLinkVisionResult_t *out);

/**
 * @brief 从 HEARTBEAT 帧反序列化字段（12B 布局，逐字节小端还原）
 * @param f    已解析帧（要求 msg_type==0x01 且 payload_len==12）
 * @param out  反序列化结果
 * @return 1 成功；0 失败（入参空 / msg_type / payload_len 不符）
 */
int JetLink_DecodeHeartbeat(const JetLinkFrame_t *f, JetLinkHeartbeat_t *out);

/**
 * @brief 心跳在线判定：now - last_hb <= JETLINK_HB_OFFLINE_MS(1000ms) 为在线
 * @param now_ms      当前单调毫秒（HAL_GetTick，与 last_hb_ms 同源）
 * @param last_hb_ms  最近一次 HEARTBEAT 接收时刻（从未收到传 0）
 * @note 无符号差值比较，回绕安全；从未收到（差值>1000）判离线。
 */
int JetLink_IsHbOnline(uint32_t now_ms, uint32_t last_hb_ms);

/**
 * @brief VISION_RESULT 抓取门槛判定（条件 + 自洽 + 时效）
 * @param f    已解析帧（提供 sequence 做响应匹配）
 * @param r    已反序列化结果（JetLink_DecodeVisionResult 输出）
 * @param ctx  请求上下文（无未完成请求时 req_pending=0 → REJ_NO_REQ）
 * @return JETLINK_GATE_OK 允许抓放；其余值为拒绝原因
 * @note 判定顺序：no_req → sequence → session → status → coord_mode 允许集 →
 *       自洽（PIXEL 约束 / MM calib≥1）→ align_stage → 时效；纯函数无副作用。
 */
JetLinkGateResult_t JetLink_CheckGraspGate(const JetLinkFrame_t *f,
                                           const JetLinkVisionResult_t *r,
                                           const JetLinkGateCtx_t *ctx);

/**
 * @brief 编码 VISION_REQUEST 帧（0x10，payload 16B，总帧长 27B，HAL-free 纯函数）
 * @param p        请求参数（uptime_ms 由调用方填 HAL_GetTick）
 * @param sequence 请求序号（glue 层自增；0 保留，勿用）
 * @param out      输出缓冲；out_max 须 ≥ JETLINK_REQ_FRAME_LEN(27)
 * @return 组帧字节数（=27）；参数非法/缓冲不足返回 0
 * @note flags 固定 REQUEST|ACK_REQUIRED(0x05)；reserved 恒 0；CRC 覆盖 version→payload。
 *       金向量：REQ-001（seq=0x1234/task=1/class=2/frame=2/deadline=500/uptime=100000）→ CRC 0xC0DD。
 */
uint16_t JetLink_EncodeVisionRequest(const JetLinkRequestParams_t *p, uint16_t sequence,
                                     uint8_t *out, uint16_t out_max);

/* 新消息全部显式逐字段小端编解码，禁止 memcpy 结构体。完整作业/会话/时效匹配由消费者负责。 */
uint16_t JetLink_EncodeCheckRequest(const JetLinkCheckRequest_t *p,
                                  uint8_t *out, uint16_t out_max);
int JetLink_DecodeCheckObservation(const JetLinkFrame_t *f, JetLinkCheckObservation_t *out);

/* ---- 启动与状态增量消息编解码接口 ---- */

/**
 * @brief 解码 UI_START_REQUEST(0x30, payload 20B)
 * @param f    已解析帧
 * @param out  解码结果
 * @return 1 成功；0 失败（入参空 / 版本 / msg_type / 长度 / flags / ext_version /
 *           operation / request_id=0 / controller_epoch=0）
 * @note 纯编解码：不判断会话是否新鲜、不判断 start_consumed、不判断本地授权代次；
 *       这些由 arm.c 的受理路径负责。
 */
int JetLink_DecodeUiStart(const JetLinkFrame_t *f, JetLinkUiStart_t *out);

/**
 * @brief 编码 ARM03_STATE(0x31, payload 48B)
 * @param p        状态参数
 * @param sequence 状态流自增 u16（乱序判断用 controller_epoch + offer_generation，不用它）
 * @param out      输出缓冲；out_max 须 ≥ JETLINK_ARM03_STATE_FRAME_LEN(59)
 * @return 组帧字节数（=59）；参数非法/缓冲不足返回 0
 * @note flags 恒 0、reserved(offset 23) 恒 0、ext_version 恒 1；CRC 覆盖 version→payload。
 */
uint16_t JetLink_EncodeArm03State(const JetLinkArm03State_t *p,
                                  uint16_t sequence,
                                  uint8_t *out, uint16_t out_max);

#endif /* APP_JETSON_LINK_H */
