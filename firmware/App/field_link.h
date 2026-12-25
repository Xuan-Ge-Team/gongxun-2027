/**
 * @file field_link.h
 * @brief A_FIELD_LIGHT 极简无锁 4 帧串口协议（参考 XAUT 直连哲学 + 硬件 DMA）
 *
 * 帧壳（全链路唯一格式，无 ASCII 混跑、无 session/epoch/offer/F6 锁）：
 *   SOF(0xAA 0x55) | type(1B) | len(1B, 0..64) | payload(len B, LE) | crc16(2B, LE)
 *   CRC16 = CRC-16/CCITT-FALSE，覆盖 type..payload（复用 JetLink_Crc16）。
 *
 * 全部 4 条消息（一页纸看完）：
 *   0x01 MCU_STATUS    (MCU -> Jetson, 44B, 10Hz + 变更即发)：位姿/目标/避障标志 + 视觉需求 + 状态/任务码/计数
 *   0x02 VISION_OBS    (Jetson -> MCU, 12B, 5~15Hz)：相机存活 + 目标像素偏移(dx,dy) + 类别（兼作心跳）
 *   0x03 NAV_WAYPOINTS (Jetson -> MCU, 4+4*N B)：避障折线拐点
 *   0x04 UI_START      (Jetson -> MCU, 1B)：触屏发车（side=1北 / 2南），收到即发车，零锁死
 */
#ifndef APP_FIELD_LINK_H
#define APP_FIELD_LINK_H

#include <stdint.h>
#include <stdbool.h>
#include "jetson_link.h"

#define FL_SOF0                         0xAAu
#define FL_SOF1                         0x55u
#define FL_MAX_PAYLOAD                  64u

#define FL_MSG_MCU_STATUS               0x01u
#define FL_MSG_VISION_OBS               0x02u
#define FL_MSG_NAV_WAYPOINTS            0x03u
#define FL_MSG_UI_START                 0x04u

#define FL_MCU_STATUS_PAYLOAD_LEN       46u
#define FL_VISION_OBS_PAYLOAD_LEN       12u
#define FL_VISION_OBS_V2_PAYLOAD_LEN    14u
#define FL_UI_START_PAYLOAD_LEN         1u

/* 兼容保留旧常量名，避免外层引用改动 */
#define FIELD_NAV_MAX_WAYPOINTS         8u

typedef enum {
    FIELD_WP_OK          = 0u,  /* 有效无碰撞折线 */
    FIELD_WP_STOP_REPLAN = 1u,  /* 前方突现障碍：先柔停等下一版 plan_seq */
    FIELD_WP_NO_PATH     = 2u,  /* 暂时无路可走：原地等待 */
} FieldNavWpStatus_t;

typedef struct {
    int16_t x_mm;
    int16_t y_mm;
} FieldPoint_t;

typedef struct {
    uint8_t      req_id;
    uint8_t      plan_seq;
    uint8_t      status;        /* FieldNavWpStatus_t */
    uint8_t      wp_count;      /* 0..FIELD_NAV_MAX_WAYPOINTS */
    FieldPoint_t wp[FIELD_NAV_MAX_WAYPOINTS];
    uint16_t     obs_count;     /* Jetson 障碍栅格数量 (可选尾缀) */
    uint8_t      lidar_ok;      /* 1=雷达在线 (可选尾缀) */
    uint32_t     rx_tick_ms;
    bool         valid;
} FieldNavWaypoints_t;

typedef struct {
    int32_t x_mm;
    int32_t y_mm;
    int16_t yaw_cdeg;           /* 0.01 deg */
    int32_t goal_x_mm;
    int32_t goal_y_mm;
    uint8_t req_id;
    uint8_t nav_active;         /* bit0=nav_active, bit1=map_locked */
} FieldNavPoseGoal_t;

/* Jetson -> MCU 极简视觉观测（0x02） */
typedef struct {
    uint8_t  cam_ok;            /* 1=相机正常, 0=掉线 */
    uint8_t  found;             /* 1=检出目标, 0=未检出 */
    uint8_t  detected_class;    /* 1..6 物料色 / 1..3 环号 */
    uint8_t  align_stage;       /* 0..4 (3=三环齐出实测环距) */
    int16_t  dx_px;             /* 相对画面中心像素偏移 (+右) */
    int16_t  dy_px;             /* 相对画面中心像素偏移 (+下) */
    uint16_t confidence;        /* 0..1000 */
    uint16_t frame_age_ms;      /* 曝光到发出耗时 ms */
    uint16_t ring_pitch_px;     /* B2: 当帧实测相邻环距 px (0=无效) */
    uint32_t rx_tick_ms;        /* MCU 收到时刻 (HAL_GetTick) */
    bool     valid;
} FieldVisionObs_t;

/* MCU -> Jetson 统一状态包（0x01） */
typedef struct {
    FieldNavPoseGoal_t nav;
    uint8_t  run_state;         /* 0=WAIT, 1=RUNNING, 2=DONE, 3=FAULT */
    uint8_t  step_idx;          /* 0..16 */
    uint8_t  vision_mode;       /* 0=idle, 1=mat, 2=ring, 3=turntable */
    uint8_t  target_class;      /* 0=不限, 1..6 色号 / 1..3 环号 */
    uint8_t  vision_profile;    /* 0=普通, 252=转盘 */
    uint8_t  grasp_cnt;
    uint8_t  place_cnt;
    uint8_t  ready_for_start;   /* 1=WAIT 可发车 */
    char     task_code[16];     /* 15字符任务码 + '\0' */
    uint8_t  place_fail_cnt;    /* 放置失败跳过件数 */
    uint8_t  place_fail_last;   /* 最近未放件号 1..12 */
} FieldMcuStatus_t;

typedef struct {
    uint32_t rx_ok;
    uint32_t rx_crc_err;
    uint32_t rx_vis;
    uint32_t rx_nav;
    uint32_t rx_start;
    uint32_t last_rx_ms;
    bool     cam_ok;
} FieldLinkStats_t;

/* 初始化通信状态 */
void FieldLink_Init(void);

/* 逐字节解析（由 JetsonLinkTask 消费 DMA 环形缓冲时调用，零中断竞态） */
void FieldLink_FeedByte(uint8_t b, uint32_t now_ms);

/* 编码并发送 0x01 统一状态帧（由 JetsonLinkTask 独占串口调用） */
uint16_t FieldLink_EncodeMcuStatus(const FieldMcuStatus_t *st, uint8_t *out, uint16_t out_max);
bool FieldLink_SendMcuStatus(const FieldMcuStatus_t *st);

/* 查询并消费触屏 0x04 START（返回 true 时写入 side: 1=北, 2=南） */
bool FieldLink_TakeStart(uint8_t *side_out);
void FieldLink_ClearStart(void);   /* 清除挂起的发车请求，防止运行中残留0x04在复位后二次启动 */

/* 读取最新 0x03 避障拐点 */
bool FieldLink_GetWaypoints(FieldNavWaypoints_t *out);
void FieldLink_ClearWaypoints(void);

/* 读取最新 0x02 视觉观测 */
bool FieldLink_GetVisionObs(FieldVisionObs_t *out);

/* 视觉需求邮箱（arm.c 在 X42Task 写入，JetsonLinkTask 立即随 0x01 发出，无跨任务串口阻塞） */
void FieldLink_SetVisionWant(uint8_t mode, uint8_t target_class, uint8_t profile_id);
void FieldLink_GetVisionWant(uint8_t *mode, uint8_t *target_class, uint8_t *profile_id);
bool FieldLink_TakeTxDirty(void);

/* 导航位姿邮箱（X42Task 写，JetsonLinkTask 独占串口发） */
void FieldLink_PublishPoseGoal(const FieldNavPoseGoal_t *pg);
bool FieldLink_ReadPublishedPoseGoal(FieldNavPoseGoal_t *out);

/* 在线判定与诊断统计 */
bool FieldLink_IsOnline(uint32_t now_ms);
void FieldLink_GetStats(FieldLinkStats_t *out);

#endif /* APP_FIELD_LINK_H */
