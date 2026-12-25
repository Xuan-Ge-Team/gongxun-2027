/**
 * @file field_mission.c
 * @brief A_FIELD_LIGHT 表驱动极简赛题剧本实现
 *
 * 模块调用清单：
 *   - 展臂归位：Arm_BenchSeqStartupHome()
 *   - 转盘抓料：Arm_BenchSeqStartTurntable() + Arm_BenchSeqTtPoll()
 *   - 粗加工/暂存放置与二层码垛：Arm_SeqStartPlaceItem(slot, ring, layer)
 *   - 粗加工取回（含底盘并行移车）：Arm_SeqStartRetrieveItem(ring, slot, color, overlap_mm)
 *   - 扫码：QR_GetCode() + TaskCode_Parse()
 *   - 底盘走线/避障：FieldNav_StartFixedLegs() / FieldNav_StartGoTo()
 */
#include "field_mission.h"
#include "field_params.h"
#include "field_link.h"
#include "field_nav.h"
#include "odometry.h"
#include "motion.h"
#include "arm.h"
#include "dm4310.h"
#include "servo.h"
#include "tim.h"
#include "qr_scanner.h"
#include "display_stat.h"
#include "jetson_link_uart.h"
#include "time_ms.h"
#include "stm32f4xx_hal.h"
#include "dbg_print.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ==================== 1. 无避障固定路线段 ==================== */
static const FieldLeg_t s_leg_boot_sweep_north[] = {
    /* 斜切出区（纯横移易向后打滑），补扫两次 90° 转向。 */
    { MOTION_ROUTE_MOVE,      150.0f, -120.0f,   0.0f, FIELD_MOTION_MOVE_SPEED_MM_S },
    { MOTION_ROUTE_TURN,        0.0f,    0.0f,  90.0f, 0.0f }, /* 北(yaw=-90朝南)补扫向东(扫码板在东走廊)：+90 转 -90 回 */
    { MOTION_ROUTE_TURN,        0.0f,    0.0f, -90.0f, 0.0f },
};
static const FieldLeg_t s_leg_boot_sweep_south[] = {
    /* 南北车头同向朝南，南侧出区斜切倒车向西北进场（-150 fwd + -120 lat）。 */
    { MOTION_ROUTE_MOVE,     -150.0f, -120.0f,   0.0f, FIELD_MOTION_MOVE_SPEED_MM_S },
    { MOTION_ROUTE_TURN,        0.0f,    0.0f,  90.0f, 0.0f }, /* 南侧车头朝向与北侧相同，补扫转向一致（+90 向东扫码板，-90 回） */
    { MOTION_ROUTE_TURN,        0.0f,    0.0f, -90.0f, 0.0f },
};
/* 北侧无避障固定路线（含麦轮滚滑补偿）：
 * 北出区 y=2088 -> 中间车道中线 y=1200（远离东北黄岛 y=1400）；
 * 东走廊 x=2118 -> 南北中线 x=1200；中线 y=1200 -> RAW y=2013。 */
static const FieldLeg_t s_leg_scan_to_raw[] = {
    { MOTION_ROUTE_STRAIGHT, 955.0f,    0.0f,   0.0f, FIELD_MOTION_FAST_SPEED_MM_S }, /* 北出区直行至十字车道中线 y=1200 */
    { MOTION_ROUTE_TURN,       0.0f,    0.0f, -90.0f, 0.0f },
    { MOTION_ROUTE_STRAIGHT, 950.0f,    0.0f,   0.0f, FIELD_MOTION_FAST_SPEED_MM_S },
    { MOTION_ROUTE_TURN,       0.0f,    0.0f, -90.0f, 0.0f },
    { MOTION_ROUTE_STRAIGHT, 885.0f,    0.0f,   0.0f, FIELD_MOTION_FAST_SPEED_MM_S }, /* 中线直行至原料区（预留约 50mm 补偿使物料落入 ROI） */
    { MOTION_ROUTE_TURN,       0.0f,    0.0f, -90.0f, 0.0f },
};
static const FieldLeg_t s_leg_raw_to_rough[] = {
    { MOTION_ROUTE_TURN,       0.0f,    0.0f, -90.0f, 0.0f },
    { MOTION_ROUTE_STRAIGHT, (float)(FIELD_RAW_Y_MM - FIELD_ROUGH_Y_MM), 0.0f, 0.0f, FIELD_MOTION_FAST_SPEED_MM_S },
    { MOTION_ROUTE_TURN,       0.0f,    0.0f, -90.0f, 0.0f },
};
static const FieldLeg_t s_leg_rough_to_temp[] = {
    { MOTION_ROUTE_TURN,       0.0f,    0.0f, -90.0f, 0.0f },
    { MOTION_ROUTE_STRAIGHT, 797.0f,    0.0f,   0.0f, FIELD_MOTION_FAST_SPEED_MM_S },
    { MOTION_ROUTE_TURN,       0.0f,    0.0f,  90.0f, 0.0f },
    { MOTION_ROUTE_STRAIGHT, 800.0f,    0.0f,   0.0f, FIELD_MOTION_FAST_SPEED_MM_S },
    { MOTION_ROUTE_TURN,       0.0f,    0.0f, -90.0f, 0.0f },
};
static const FieldLeg_t s_leg_temp_to_raw[] = {
    { MOTION_ROUTE_TURN,       0.0f,    0.0f, -90.0f, 0.0f },
    { MOTION_ROUTE_STRAIGHT, 800.0f,    0.0f,   0.0f, FIELD_MOTION_FAST_SPEED_MM_S },
    { MOTION_ROUTE_TURN,       0.0f,    0.0f,  90.0f, 0.0f },
    { MOTION_ROUTE_STRAIGHT, 774.0f,    0.0f,   0.0f, FIELD_MOTION_FAST_SPEED_MM_S },
    { MOTION_ROUTE_TURN,       0.0f,    0.0f, -90.0f, 0.0f },
};
/* 回库终点为走廊预归位点 + 一段固定进区位移，见 start_move_stage；
 * 规划失败时由 FieldNav 按当前位姿构造 L 形正交路线到预归位点。 */

#define ARR_LEN(a) ((uint8_t)(sizeof(a) / sizeof((a)[0])))

/* ==================== 2. 赛题步骤剧本表（改题只改这里！） ==================== */
typedef enum {
    FSTEP_BOOT_UNFOLD_SWEEP = 0, /* 0: 出区补扫 + 并行展臂 + 沿途扫码 */
    FSTEP_GOTO_RAW_INIT,         /* 1: 沿扫码通道去原料区 */
    FSTEP_WAIT_QR,               /* 2: 确认已拿到任务码（若 skip_qr=1 直接用默认码） */
    FSTEP_RAW_GRAB,              /* 3: 原料转盘抓本批 3 件 */
    FSTEP_GOTO_ROUGH,            /* 4: 原料区 -> 粗加工区 */
    FSTEP_ROUGH_PLACE,           /* 5: 粗加工放置本批 3 件 */
    FSTEP_ROUGH_RETRIEVE,        /* 6: 粗加工取回本批 3 件（含并行移车） */
    FSTEP_GOTO_TEMP,             /* 7: 粗加工区 -> 暂存区 */
    FSTEP_TEMP_PLACE,            /* 8: 暂存区放置（第1批层1 / 第2批同色层2） */
    FSTEP_GOTO_RAW_NEXT,         /* 9: 暂存区 -> 原料区（第2批） */
    FSTEP_RETURN_HOME,           /* 10: 暂存区 -> 回启停区 */
} FieldStepKind_t;

typedef struct {
    FieldStepKind_t kind;
    uint8_t         batch;       /* 0=第一批, 1=第二批 */
    const char     *name;
} FieldScriptStep_t;

/* 完整赛题顺序表（共 17 步，0..16；如现场改题只跑 1 批/换顺序/删步骤，直接改本表！） */
static const FieldScriptStep_t s_script[] = {
    { FSTEP_BOOT_UNFOLD_SWEEP, 0u, "UNFOLD+SWEEP"  }, /* 0 */
    { FSTEP_GOTO_RAW_INIT,     0u, "SCAN->RAW"     }, /* 1 */
    { FSTEP_WAIT_QR,           0u, "WAIT_QR"       }, /* 2 */
    { FSTEP_RAW_GRAB,          0u, "B1_RAW_GRAB"   }, /* 3 */
    { FSTEP_GOTO_ROUGH,        0u, "B1_RAW->RGH"   }, /* 4 */
    { FSTEP_ROUGH_PLACE,       0u, "B1_RGH_PLACE"  }, /* 5 */
    { FSTEP_ROUGH_RETRIEVE,    0u, "B1_RGH_PICK"   }, /* 6 */
    { FSTEP_GOTO_TEMP,         0u, "B1_RGH->TMP"   }, /* 7 */
    { FSTEP_TEMP_PLACE,        0u, "B1_TMP_PLACE"  }, /* 8 */
    { FSTEP_GOTO_RAW_NEXT,     1u, "B2_TMP->RAW"   }, /* 9 */
    { FSTEP_RAW_GRAB,          1u, "B2_RAW_GRAB"   }, /* 10 */
    { FSTEP_GOTO_ROUGH,        1u, "B2_RAW->RGH"   }, /* 11 */
    { FSTEP_ROUGH_PLACE,       1u, "B2_RGH_PLACE"  }, /* 12 */
    { FSTEP_ROUGH_RETRIEVE,    1u, "B2_RGH_PICK"   }, /* 13 */
    { FSTEP_GOTO_TEMP,         1u, "B2_RGH->TMP"   }, /* 14 */
    { FSTEP_TEMP_PLACE,        1u, "B2_TMP_PLACE"  }, /* 15 */
    { FSTEP_RETURN_HOME,       1u, "RETURN_HOME"   }, /* 16 */
};
#define FIELD_SCRIPT_LEN ARR_LEN(s_script)
#define FIELD_RING_SHIFT_MAX_RETRY 2u

/* 任务码来源（区分真扫/兜底/手工注入，手工注入最高优先、兜底码首件开抓前可被真扫覆盖） */
typedef enum {
    TASK_SRC_NONE = 0,
    TASK_SRC_QR,
    TASK_SRC_FALLBACK,
    TASK_SRC_MANUAL,
} FieldTaskSrc_t;

/* ==================== 3. 运行上下文 ==================== */
static struct {
    FieldMissionRunState_t state;
    uint8_t    side;               /* 1=北, 2=南 */
    uint8_t    step_idx;
    bool       step_entered;
    uint32_t   step_t0_ms;
    uint32_t   run_t0_ms;          /* 本轮发车时刻：用于180s运行时间预算 */
    bool       unfolded;
    bool       unfold_started;
    bool       nav_started;        /* step0 补扫是否已下发（等 IMU 就绪再发，绝不误判 FAULT） */
    uint32_t   imu_wait_log_ms;
    uint8_t    sweep_stage;        /* 0=斜切+90°旋转, 1=+90°静止停顿0.5s采雷达, 2=-90°回正 */
    uint32_t   sweep_pause_t0_ms;

    /* 现场可动态覆盖开关 */
    uint8_t    skip_qr;
    uint8_t    batch_count;        /* 1 or 2 */
    uint8_t    items_per_batch;    /* 1..3 */
    uint8_t    stack_batch2;       /* 1=层2同色码垛, 0=层1 */

    /* 任务码 & 同色码垛记忆表（color 1..6 -> 第1批落环号 1..3） */
    TaskCode_t     task;
    bool           task_valid;
    FieldTaskSrc_t task_src;
    uint8_t        color_temp_ring[7];
    uint8_t        temp_ring_color[4]; /* 第1批在暂存区 1..3 环实际放置的物料色号（层2对位环2料用） */

    /* 批内逐件推进状态（单件失败直接跳过不重试；持料中止先回槽释放再跳） */
    uint8_t    item_idx;           /* 0..items_per_batch-1 */
    bool       item_active;
    uint32_t   item_t0_ms;
    bool       item_recovering;
    uint8_t    item_recover_slot;
    bool       item_recover_started;
    uint32_t   item_recover_t0_ms;
    uint8_t    nav_retry;          /* 段失败重试计数（0=原段重发, 1=切固定路线, >=2=跳过继续） */
    bool       nav_cmd_sent;       /* 当前移动子段是否已成功下发 */
    uint8_t    move_sub_stage;     /* nav=1 去原料区分段经过东扫码走廊 */
    uint8_t    qr_attempt;         /* WAIT_QR 当前尝试的第几个扫码停车位 */
    bool       qr_nav_started;     /* WAIT_QR 当前停车位导航是否已下发 */
    bool       qr_waiting_still;   /* 已到扫码停车位，正在静止等扫码 */
    uint32_t   qr_wait_t0_ms;      /* 当前扫码车位静止等待起点 */
    bool       qr_go_raw;          /* 已拿到任务码，正在从扫码位开往原料区 */
    bool       qr_go_retried;      /* 去原料区导航失败后是否已重试过一次 */
    uint8_t    item_slot[3];       /* 本批第i件实际放入的车槽号1..3（跳件/占槽重分配后仍能对回原槽） */
    bool       raw_preswing_ok;    /* RAW 抓料前确认塔吊已转到工作侧 +18426 */
    uint32_t   preswing_tx_ms;
    uint8_t    work_cur_ring;      /* 工作区当前车体正对圆环号(1..3，到站名义居中=2) */
    bool       work_ring_moving;   /* 正在底盘平移切环（到位后再启动下件对环/取放） */
    bool       work_par_shifting;  /* 正在回转并行切环（完成后才提交 work_cur_ring = shift_ring） */
    bool       shift_after_place;  /* 到站首件精对后才持料切环（臂侧等它停稳再下放） */
    uint8_t    ring_shift_fail;    /* 当前件切环连续失败次数（达上限退回未切环视觉对环） */
    uint8_t    align_target_ring;  /* 本件交给 CHASSIS_ALIGN 对准的目标环号(1..3) */
    bool       slot_has_item[3];   /* 三槽实料台账，跳件不误抓空槽/压槽内已有料 */
    bool       rough_ring_has_item[4]; /* 粗加工环1..3放料台账 */
    uint8_t    ring_src_slot[4];     /* 粗加工环1..3上的料原本来自哪个车槽1..3，取回时放回原槽 */
    uint8_t    rough_ring_color[4];    /* 粗加工环1..3已放物料色号（供邻环有料时颜色校验） */
    bool       work_aligned;      /* 本工位已对准过（后续件免底盘对环） */
    bool       item_prev_ok;      /* 同工位上一件正常完成（决定本件能否走"同站衔接"并行切环） */
    uint8_t    yaw_fix;           /* 工位航向：0=未处理 1=正在原地微修 2=已锁到走廊标准角 */
    float      shift_pending_mm;  /* 并行切环待发位移（0=无）：回转一开始就发底盘直行 */
    uint8_t    shift_ring;        /* 并行切环目标环号 */
    bool       station_ok;         /* 上一段导航是否正常到站（三次失败跳过则跳过该站臂动作） */
    uint32_t   wheels_dead_t0_ms;  /* 四轮连续失联计时（断电 >8s 自动回 WAIT） */

    /* 运行旋钮 */
    uint8_t    align_once;        /* fm=once：1=一工位只对一次车 + 回转并行直行切环 */
    float      ring_pitch_mm;     /* fm=rpitch：工作区直线切环间距 */
    float      swing_speed_dps;   /* fm=sw：达妙回转速度（电机侧 °/s） */
    uint16_t   lift_speed_rpm;    /* fm=lspd：行程段升降速度 */
    uint8_t    boot_sweep;        /* fm=sweep：出区是否做原地 ±90° 补扫转向 */
    uint8_t    tt_quick;          /* fm=ttq：转盘第 2/3 件回转中外伸 + 直接预降 */
    uint8_t    ret_overlap;       /* fm=rovlp：取回件间回槽(RETURN)并行直行切下一环 */

    /* 现场可动态覆盖夹爪脉宽与三槽/工作区/回槽角偏置（覆盖后不被下一次 Start 还原） */
    uint16_t   grip_slot_open_us;
    uint16_t   grip_grab_us;
    bool       slot_trim_set;
    int32_t    slot_trim_cdeg;
    bool       work_trim_set;
    int32_t    work_trim_cdeg;     /* fm=wtrim 设定值 */
    int32_t    work_learn_cdeg;    /* 本次发车首件 254 学到的工作侧修正（每次 START 清零，不跨发车累加） */
    bool       return_offset_set;
    int32_t    return_offset_cdeg;

    /* DM 反馈保活节流（防止反馈过期） */
    uint32_t   last_dm_poke_ms;
} s_fm;

/* 工作侧 θ 偏置 = fm=wtrim 设定值 + 本次发车首件学到的修正（合计钳 ±4000，与 fm=wtrim 同范围） */
static int32_t clamp_work_trim_cdeg(int32_t v)
{
    if (v >  4000) { return  4000; }
    if (v < -4000) { return -4000; }
    return v;
}

static int32_t work_trim_total_cdeg(void)
{
    return clamp_work_trim_cdeg(
        (s_fm.work_trim_set ? s_fm.work_trim_cdeg : FIELD_ARM_WORK_TRIM_CDEG) +
        s_fm.work_learn_cdeg);
}

static int32_t current_work_theta_cdeg(void)
{
    /* 转盘工作角只吃 fm=wtrim，不带入工作区放环学出的 work_learn_cdeg */
    return FIELD_ARM_WORK_SIDE_THETA_CDEG +
           (s_fm.work_trim_set ? s_fm.work_trim_cdeg : FIELD_ARM_WORK_TRIM_CDEG);
}

static void rebuild_temp_ring_map(void)
{
    memset(s_fm.color_temp_ring, 0, sizeof(s_fm.color_temp_ring));
    if (!s_fm.task_valid) { return; }
    for (uint8_t i = 0u; i < 3u; i++) {
        uint8_t col  = s_fm.task.color[0][i];
        uint8_t ring = s_fm.task.pos[0][i];
        if (col >= 1u && col <= 6u && ring >= 1u && ring <= 3u) {
            s_fm.color_temp_ring[col] = ring;
        }
    }
}

static bool set_task_code_str(const char *raw15, FieldTaskSrc_t src)
{
    TaskCode_t parsed;
    if (raw15 == NULL) { return false; }
    TaskCodeStatus_t st = TaskCode_Parse(raw15, (uint16_t)strlen(raw15), &parsed);
    if (st != TASK_CODE_OK && st != TASK_CODE_WARN) { return false; }
    s_fm.task       = parsed;
    s_fm.task_valid = true;
    s_fm.task_src   = src;
    rebuild_temp_ring_map();
    Dbg_Printf("[FM] task=%s src=%u\r\n", s_fm.task.raw, (unsigned)src);
    return true;
}

static void publish_qr_task(const TaskCode_t *qr)
{
    uint32_t prim = __get_PRIMASK();
    __disable_irq();
    s_fm.task       = *qr;
    s_fm.task_valid = true;
    s_fm.task_src   = TASK_SRC_QR;
    __set_PRIMASK(prim);
}

static void poll_qr_background(void)
{
    /* 真扫或手工注入(fm=code)锁定不覆写；仅无码或兜底码且第一件尚未开抓时接受真扫码 */
    const bool allow_late = (s_fm.task_src == TASK_SRC_FALLBACK) &&
                            (s_fm.step_idx <= 3u) &&
                            (s_fm.item_idx == 0u) &&
                            (!s_fm.item_active) &&
                            (DisplayStat_GetGrasp() == 0u);
    if (s_fm.task_valid && !allow_late) { return; }
    TaskCode_t qr;
    if (QR_GetCode(&qr) != 0u) {
        const bool was_fb = (s_fm.task_src == TASK_SRC_FALLBACK);
        publish_qr_task(&qr);
        rebuild_temp_ring_map();
        Dbg_Printf(was_fb ? "[FM] QR late=%s\r\n" : "[FM] QR latched=%s\r\n", s_fm.task.raw);
    }
}

static void inject_tt_calibration(void)
{
    Arm_BenchSeqSetTtObserveLift(FIELD_TT_OBSERVE_LIFT_P);
    Arm_BenchSeqSetTtPredescLift(FIELD_TT_PREDESC_LIFT_P);
    Arm_BenchSeqSetTtGrabLift(FIELD_TT_GRAB_LIFT_P);
    Arm_BenchSeqSetSwingLift(FIELD_TT_SWING_LIFT_P);
    Arm_BenchSeqSetRingObserveLift(FIELD_TT_SWING_LIFT_P);
    Arm_BenchSeqSetSrcContact(FIELD_TT_SLOT_CONTACT_LIFT_P);
    Arm_BenchSeqSetSwingSpeed(s_fm.swing_speed_dps);   /* fm=sw */
    (void)Arm_FieldSetLiftSpeed(s_fm.lift_speed_rpm);  /* fm=lspd */
    Arm_FieldSetTtQuick(s_fm.tt_quick != 0u);          /* fm=ttq */
    /* 回转外伸位由 arm 模块静态初值取 FIELD_TT_ROT_TELE_P；这里不重注，
     * 否则现场 sq=x 确认的值会在下一件启动时被默认 3600p 覆盖。 */
    (void)Arm_BenchSeqSetHomeTele(FIELD_TT_HOME_TELE_P);
    Arm_BenchSeqTrimTheta(s_fm.slot_trim_set ? s_fm.slot_trim_cdeg : FIELD_ARM_SLOT_TRIM_CDEG);
    Arm_BenchSeqTrimWorkTheta(work_trim_total_cdeg());
    (void)Arm_BenchSeqSetReturnOffset(s_fm.return_offset_set ? s_fm.return_offset_cdeg
                                                             : FIELD_TT_RETURN_OFFSET_CDEG);
    (void)Arm_BenchSeqSetTtGripPx(FIELD_TT_GRIP_PX);
    Arm_BenchSeqSetSlotOpen(s_fm.grip_slot_open_us ? s_fm.grip_slot_open_us : FIELD_GRIP_SLOT_OPEN_US);
    (void)Arm_BenchSeqSetGripGrab((int32_t)(s_fm.grip_grab_us ? s_fm.grip_grab_us : FIELD_GRIP_GRAB_US));
    (void)Arm_BenchSeqSetTtAlign(FIELD_TT_GLAT_MM_PX, FIELD_TT_GFWD_MM_PX);
    (void)Arm_BenchSeqSetChassisGain(FIELD_RING_GLAT_MM_PX, FIELD_RING_GFWD_MM_PX);
    Arm_BenchSeqSetRingPitch(FIELD_RING_PITCH_PX);
}

static void poke_dm_feedback_if_stale(uint32_t now_ms)
{
    /* DM 反馈保活：序列活跃时反馈自然保持新鲜，stale 检查天然抑制 poke 不插帧；
     * DM 空闲且快照过期时按 200ms 节流补一发只读请求（CAN1 仲裁无冲突）。 */
    if ((uint32_t)(now_ms - s_fm.last_dm_poke_ms) < 200u) { return; }
    DmFeedbackSnapshot_t fb;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > 150u) {
        s_fm.last_dm_poke_ms = now_ms;
        /* 只读刷新反馈：绝不在首次绑帧前提前 DM_Enable()，避免把冷启 motor_status=0 变成 1 */
        (void)DM_RequestFeedback();
    }
}

static void fm_next_item(void)
{
    s_fm.item_idx++;
    s_fm.ring_shift_fail   = 0u;
    s_fm.align_target_ring = 0u;
}

/* 为第 i 件挑一个空闲车槽（优先名义槽 i+1，避开回收/前件遗留占用），找不到返回 0 */
static uint8_t pick_free_slot(uint8_t prefer_idx0)
{
    if (prefer_idx0 < 3u && !s_fm.slot_has_item[prefer_idx0]) {
        return (uint8_t)(prefer_idx0 + 1u);
    }
    for (uint8_t s = 1u; s <= 3u; s++) {
        if (!s_fm.slot_has_item[s - 1u]) { return s; }
    }
    return 0u;
}

/* 单件失败/超时/启动超时统一处理——若当前持料先按互锁送回车槽释放，再跳下一件，绝不重试或整场停死 */
static void begin_item_skip_or_recover(uint8_t slot, const char *why, uint32_t now_ms)
{
    s_fm.item_active = false;
    s_fm.item_t0_ms  = now_ms;
    /* 若放置松爪已发生过或物料已进入过 PLACE 接触段，不得再走持料回收去抬已触地/已放下的料 */
    if (Arm_SeqTakePlaceReleased() || Arm_FieldIsPlaceTouchdown()) {
        if (Arm_BenchSeqIsHolding()) {
            (void)Arm_FieldEmergencyReleaseGrip();
            Arm_BenchSeqAbort();
            Arm_SeqForceClearHolding();
        }
        s_fm.item_recovering = false;
        fm_next_item();
        return;
    }
    if (Arm_BenchSeqIsHolding()) {
        s_fm.item_recovering      = true;
        s_fm.item_recover_slot    = slot;
        s_fm.item_recover_started = false;
        s_fm.item_recover_t0_ms   = now_ms;
        Dbg_Printf("[FM] hold recover s=%u (%s)\r\n", (unsigned)slot, why);
        return;
    }
    Dbg_Printf("[FM] skip i=%u (%s)\r\n", (unsigned)s_fm.item_idx, why);
    fm_next_item();
}

static bool tick_item_recover(uint32_t now_ms)
{
    if (!s_fm.item_recovering) { return false; }
    if (!s_fm.item_recover_started) {
        poke_dm_feedback_if_stale(now_ms);
        if (Arm_FieldRecoverToSlot(s_fm.item_recover_slot)) {
            s_fm.item_recover_started = true;
            s_fm.item_t0_ms = now_ms;   /* 回收阶段超时从真正开始回收时起算，避免包含前面4s启动重试 */
            return true;
        }
        if ((uint32_t)(now_ms - s_fm.item_recover_t0_ms) >= 4000u) {
            Dbg_Printf("[FM] recover start tmo -> release grip\r\n");
            /* 无法回槽时绝不带着爪中物料继续抓下一件或跨区：先原地松爪释放物料 */
            (void)Arm_FieldEmergencyReleaseGrip();
            Arm_BenchSeqAbort();
            Arm_SeqForceClearHolding();
            s_fm.slot_has_item[s_fm.item_recover_slot - 1u] = true;
            s_fm.item_recovering = false;
            fm_next_item();
            s_fm.item_t0_ms = now_ms;
            return false;
        }
        return true;
    }
    if (!Arm_BenchSeqBusy()) {
        const uint8_t rslot = s_fm.item_recover_slot;
        if (Arm_BenchSeqIsHolding()) {
            /* 序列虽停但爪子未开：先补发开爪，不把仍夹着的料当作已释放 */
            (void)Arm_FieldEmergencyReleaseGrip();
            Arm_SeqForceClearHolding();
            s_fm.slot_has_item[rslot - 1u] = true;
        } else {
            /* 已确认入槽松爪（tt_placed 或回槽完成）：记入槽台账 */
            s_fm.slot_has_item[rslot - 1u] = true;
        }
        Arm_SeqTakePlaceReleased();
        Dbg_Printf("[FM] recover done -> skip i=%u\r\n", (unsigned)s_fm.item_idx);
        s_fm.item_recovering = false;
        fm_next_item();
        s_fm.item_t0_ms = now_ms;
        return false;
    }
    if ((uint32_t)(now_ms - s_fm.item_recover_t0_ms) >= FIELD_RECOVER_TIMEOUT_MS) {
        /* 回收超时兜底：先原地松爪释放物料，再中止序列并清软件持料锁，严禁夹着料跨区 */
        (void)Arm_FieldEmergencyReleaseGrip();
        (void)Arm_FieldEmergencyReleaseGrip();
        Arm_BenchSeqAbort();
        Arm_SeqForceClearHolding();
        s_fm.slot_has_item[s_fm.item_recover_slot - 1u] = true;
        Arm_SeqTakePlaceReleased();
        Dbg_Printf("[FM] recover tmo -> skip i=%u\r\n", (unsigned)s_fm.item_idx);
        s_fm.item_recovering = false;
        fm_next_item();
        s_fm.item_t0_ms = now_ms;
        return false;
    }
    return true;
}

static void fm_advance(uint32_t now_ms)
{
#if GC1_DBG_TIMESTAMP
    if (s_fm.step_idx < FIELD_SCRIPT_LEN) {
        Dbg_Printf("[FM] step %u %s done %lums\r\n", (unsigned)s_fm.step_idx,
                   s_script[s_fm.step_idx].name, (unsigned long)(now_ms - s_fm.step_t0_ms));
    }
#endif
    const FieldStepKind_t prev_kind = s_script[s_fm.step_idx].kind;
    s_fm.step_idx++;
    /* 1 批模式：第 1 批暂存放完后直接跳到回库 */
    if (s_fm.batch_count <= 1u && s_fm.step_idx < FIELD_SCRIPT_LEN &&
        s_script[s_fm.step_idx].batch == 1u &&
        s_script[s_fm.step_idx].kind != FSTEP_RETURN_HOME) {
        s_fm.step_idx = (uint8_t)(FIELD_SCRIPT_LEN - 1u);
    }
    if (s_fm.step_idx >= FIELD_SCRIPT_LEN) {
        s_fm.state = FM_DONE;
        Dbg_Printf("[FM] ALL DONE!\r\n");
        return;
    }
    s_fm.step_entered         = false;
    s_fm.step_t0_ms           = now_ms;
    s_fm.item_idx             = 0u;
    s_fm.item_active          = false;
    s_fm.item_t0_ms           = now_ms;
    s_fm.item_recovering      = false;
    s_fm.item_recover_started = false;
    s_fm.nav_retry            = 0u;
    s_fm.nav_cmd_sent         = false;
    s_fm.move_sub_stage       = 0u;
    s_fm.raw_preswing_ok      = false;
    /* 换步清工位对准标志与本工位学习角偏置；粗加工"放置→取回"同工位保留 */
    if (!(s_script[s_fm.step_idx].kind == FSTEP_ROUGH_RETRIEVE &&
          prev_kind == FSTEP_ROUGH_PLACE)) {
        s_fm.work_aligned    = false;
        s_fm.work_learn_cdeg = 0;
        Arm_BenchSeqTrimWorkTheta(work_trim_total_cdeg());
        Arm_FieldSetAlignLatched(false);
    }
    s_fm.yaw_fix          = 0u;
    s_fm.shift_pending_mm = 0.0f;
    s_fm.shift_after_place = false;
    s_fm.work_ring_moving  = false;
    s_fm.work_par_shifting = false;
    s_fm.ring_shift_fail   = 0u;
    s_fm.align_target_ring = 0u;
    s_fm.item_prev_ok      = false;
    Arm_FieldSetX42Quiet(false);    /* 与 StartAt 对齐，跳步不残留臂侧静音/免对环标志 */
    Arm_FieldSetAlignSkip(false);
    Arm_FieldSetShiftAfterPlace(false);   /* 同上，不残留"精对后持料切环/码垛两段式"请求 */
    Arm_FieldSetStackRingFirst(false);
}

void FieldMission_Init(void)
{
    memset(&s_fm, 0, sizeof(s_fm));
    s_fm.state            = FM_WAIT;
    s_fm.side             = FIELD_DEFAULT_START_SIDE;
    s_fm.skip_qr          = FIELD_DEFAULT_SKIP_QR;
    s_fm.batch_count      = FIELD_DEFAULT_BATCH_COUNT;
    s_fm.items_per_batch  = FIELD_DEFAULT_ITEMS_PER_BATCH;
    s_fm.stack_batch2     = FIELD_DEFAULT_STACK_BATCH2;
    s_fm.work_cur_ring    = 2u;
    s_fm.work_ring_moving = false;
    s_fm.station_ok       = true;
    s_fm.align_once      = FIELD_ALIGN_ONCE_DEFAULT;
    s_fm.ring_pitch_mm   = FIELD_RING_PITCH_MM;
    s_fm.swing_speed_dps = FIELD_TT_SWING_SPEED_DPS;
    s_fm.lift_speed_rpm  = FIELD_LIFT_TRAVEL_RPM;
    s_fm.boot_sweep      = FIELD_BOOT_SWEEP_DEFAULT;
    s_fm.tt_quick        = FIELD_TT_QUICK_DEFAULT;
    s_fm.ret_overlap     = FIELD_RET_OVERLAP_DEFAULT;
    FieldLink_Init();
    FieldNav_Init();
    Dbg_Printf("[FM] ready (A_FIELD_LIGHT, nav=%u, skip_qr=%u)\r\n",
               (unsigned)FieldNav_GetUseLidar(), (unsigned)s_fm.skip_qr);
}

void FieldMission_Reset(void)
{
    FieldNav_Abort();
    FieldNav_ClearOutOfBounds();
    Arm_BenchSeqAbort();
    Arm_SeqForceClearHolding();
    Arm_BenchSeqTtArcReset();
    FieldLink_ClearStart();
    s_fm.state                = FM_WAIT;
    s_fm.step_idx             = 0u;
    s_fm.step_entered         = false;
    s_fm.unfold_started       = false;
    s_fm.nav_started          = false;
    s_fm.imu_wait_log_ms      = 0u;
    (void)Motion_FieldEnsureImuRef();
    s_fm.item_idx             = 0u;
    s_fm.item_active          = false;
    s_fm.item_t0_ms           = s_fm.step_t0_ms;
    s_fm.item_recovering      = false;
    s_fm.item_recover_started = false;
    s_fm.nav_retry            = 0u;
    s_fm.nav_cmd_sent         = false;
    s_fm.move_sub_stage       = 0u;
    s_fm.raw_preswing_ok      = false;
    s_fm.work_cur_ring        = 2u;
    s_fm.work_ring_moving     = false;
    s_fm.work_par_shifting    = false;
    s_fm.ring_shift_fail      = 0u;
    s_fm.align_target_ring    = 0u;
    s_fm.station_ok           = true;
    s_fm.work_aligned         = false;
    s_fm.item_prev_ok         = false;   /* 与 StartAt 对齐，防中途复位残留并行切环状态 */
    s_fm.yaw_fix              = 0u;
    s_fm.shift_pending_mm     = 0.0f;
    Arm_FieldSetX42Quiet(false);
    Arm_FieldSetAlignSkip(false);
    Arm_FieldSetAlignLatched(false);
    Arm_FieldSetShiftAfterPlace(false);
    Arm_FieldSetStackRingFirst(false);
    s_fm.shift_after_place    = false;
    s_fm.work_learn_cdeg      = 0;
    Arm_BenchSeqTrimWorkTheta(work_trim_total_cdeg());
    s_fm.wheels_dead_t0_ms    = 0u;
    memset(s_fm.slot_has_item, 0, sizeof(s_fm.slot_has_item));
    memset(s_fm.rough_ring_has_item, 0, sizeof(s_fm.rough_ring_has_item));
    memset(s_fm.ring_src_slot, 0, sizeof(s_fm.ring_src_slot));
    memset(s_fm.rough_ring_color, 0, sizeof(s_fm.rough_ring_color));
    memset(s_fm.temp_ring_color, 0, sizeof(s_fm.temp_ring_color));
    /* 若上次是兜底码，复位回 WAIT 时清回无码；比赛构建下真扫也不跨轮保留（每轮重新抽签） */
#ifdef COMPETITION_BUILD
    if (s_fm.task_src != TASK_SRC_MANUAL) {
        s_fm.task_valid = false;
        s_fm.task_src   = TASK_SRC_NONE;
        QR_ClearCode();
    }
#else
    if (s_fm.task_src == TASK_SRC_FALLBACK) {
        s_fm.task_valid = false;
        s_fm.task_src   = TASK_SRC_NONE;
    }
#endif
    FieldNav_SetMapLocked(false); /* 重置回 WAIT：重新开放赛前建图 */
    Dbg_Printf("[FM] reset -> WAIT\r\n");
}

bool FieldMission_StartAt(uint8_t side, uint8_t start_step)
{
    if (start_step >= FIELD_SCRIPT_LEN) { return false; }
    /* 单轮只允许一次正式启动：正在运行时拒绝重复 Start/二次0x04，防比赛中途重跑 */
    if (start_step == 0u && s_fm.state == FM_RUNNING) {
        FieldLink_ClearStart();
        Dbg_Printf("[FM] ignore duplicate start while running\r\n");
        return false;
    }
    FieldNav_Abort();
    FieldNav_ClearOutOfBounds();
    Arm_BenchSeqAbort();
    Arm_SeqForceClearHolding();
    Arm_BenchSeqTtArcReset();
    DisplayStat_Init();
    FieldLink_ClearStart();

    s_fm.side                 = (side == 2u) ? 2u : 1u;
    s_fm.step_idx             = start_step;
    s_fm.step_entered         = false;
    s_fm.step_t0_ms           = BSP_Time_GetMs();
    s_fm.run_t0_ms            = s_fm.step_t0_ms;
    s_fm.unfold_started       = false;
    s_fm.nav_started          = false;
    s_fm.imu_wait_log_ms      = 0u;
    s_fm.sweep_stage          = 0u;
    s_fm.sweep_pause_t0_ms    = 0u;
    (void)Motion_FieldEnsureImuRef();
    s_fm.item_idx             = 0u;
    s_fm.item_active          = false;
    s_fm.item_t0_ms           = s_fm.step_t0_ms;
    s_fm.item_recovering      = false;
    s_fm.item_recover_started = false;
    s_fm.nav_retry            = 0u;
    s_fm.nav_cmd_sent         = false;
    s_fm.move_sub_stage       = 0u;
    s_fm.qr_attempt           = 0u;
    s_fm.qr_nav_started       = false;
    s_fm.qr_waiting_still     = false;
    s_fm.qr_wait_t0_ms        = 0u;
    s_fm.qr_go_raw            = false;
    s_fm.qr_go_retried        = false;
    s_fm.raw_preswing_ok      = false;
    s_fm.work_cur_ring        = 2u;
    s_fm.work_ring_moving     = false;
    s_fm.work_par_shifting    = false;
    s_fm.ring_shift_fail      = 0u;
    s_fm.align_target_ring    = 0u;
    s_fm.station_ok           = true;
    s_fm.work_aligned        = false;
    s_fm.item_prev_ok        = false;
    s_fm.yaw_fix             = 0;
    s_fm.shift_pending_mm    = 0.0f;
    s_fm.shift_after_place   = false;
    Arm_FieldSetX42Quiet(false);
    Arm_FieldSetAlignSkip(false);
    Arm_FieldSetAlignLatched(false);
    Arm_FieldSetPlaceCheck(false, 0u, false, 0u);
    /* 学习值不跨发车累加——只保留 fm=wtrim 设定值，臂侧偏置同步回设定值 */
    s_fm.work_learn_cdeg = 0;
    Arm_BenchSeqTrimWorkTheta(work_trim_total_cdeg());
    s_fm.wheels_dead_t0_ms    = 0u;
    memset(s_fm.slot_has_item, 0, sizeof(s_fm.slot_has_item));
    memset(s_fm.rough_ring_has_item, 0, sizeof(s_fm.rough_ring_has_item));
    memset(s_fm.ring_src_slot, 0, sizeof(s_fm.ring_src_slot));
    memset(s_fm.rough_ring_color, 0, sizeof(s_fm.rough_ring_color));
    memset(s_fm.temp_ring_color, 0, sizeof(s_fm.temp_ring_color));
    memset(s_fm.item_slot, 0, sizeof(s_fm.item_slot));
    /* 从step0正式起跑：恢复全部比赛默认开关，防止赛前调试fm=skipqr/batch/stack后忘还原 */
    if (start_step == 0u) {
        s_fm.skip_qr       = FIELD_DEFAULT_SKIP_QR;
        s_fm.batch_count   = FIELD_DEFAULT_BATCH_COUNT;
        s_fm.items_per_batch = FIELD_DEFAULT_ITEMS_PER_BATCH;
        s_fm.stack_batch2  = FIELD_DEFAULT_STACK_BATCH2;
        /* 每轮裁判重新抽签换二维码板：清掉赛前调试扫到的旧真码/旧兜底码，本轮重新读码 */
        if (s_fm.task_src != TASK_SRC_MANUAL) {
            s_fm.task_valid = false;
            s_fm.task_src   = TASK_SRC_NONE;
            QR_ClearCode();
        }
    }

    /* 设置对应起跑步骤的名义位姿（方便分段测试直跳任意工位） */
    if (start_step <= 1u) {
        if (s_fm.side == 2u) {
            FieldNav_SetPose((float)FIELD_SOUTH_START_X_MM, (float)FIELD_SOUTH_START_Y_MM,
                             (float)FIELD_SOUTH_START_YAW_DEG);
        } else {
            FieldNav_SetPose((float)FIELD_NORTH_START_X_MM, (float)FIELD_NORTH_START_Y_MM,
                             (float)FIELD_NORTH_START_YAW_DEG);
        }
        s_fm.unfolded = false;
        /* step 0 补扫期保持建图开放；直跳 step>=1 则锁定已保存障碍图 */
        FieldNav_SetMapLocked(start_step >= 1u);
    } else {
        /* 从后段起测：假定臂已展开，锁定既有障碍图，按目标步骤设站位位姿并预设对应台账 */
        s_fm.unfolded = true;
        FieldNav_SetMapLocked(true);
        FieldStepKind_t k = s_script[start_step].kind;
        if (k == FSTEP_RAW_GRAB || k == FSTEP_GOTO_ROUGH || k == FSTEP_WAIT_QR) {
            FieldNav_SetPose((float)FIELD_RAW_X_MM, (float)FIELD_RAW_Y_MM, (float)FIELD_RAW_YAW_DEG);
            if (k == FSTEP_GOTO_ROUGH) {
                s_fm.slot_has_item[0] = s_fm.slot_has_item[1] = s_fm.slot_has_item[2] = true;
                s_fm.item_slot[0] = 1u; s_fm.item_slot[1] = 2u; s_fm.item_slot[2] = 3u;
            }
        } else if (k == FSTEP_ROUGH_PLACE || k == FSTEP_ROUGH_RETRIEVE || k == FSTEP_GOTO_TEMP) {
            FieldNav_SetPose((float)FIELD_ROUGH_X_MM, (float)FIELD_ROUGH_Y_MM, (float)FIELD_ROUGH_YAW_DEG);
            if (k == FSTEP_ROUGH_PLACE || k == FSTEP_GOTO_TEMP) {
                s_fm.slot_has_item[0] = s_fm.slot_has_item[1] = s_fm.slot_has_item[2] = true;
                s_fm.item_slot[0] = 1u; s_fm.item_slot[1] = 2u; s_fm.item_slot[2] = 3u;
            }
            if (k == FSTEP_ROUGH_RETRIEVE) {
                s_fm.rough_ring_has_item[1] = s_fm.rough_ring_has_item[2] = s_fm.rough_ring_has_item[3] = true;
            }
        } else if (k == FSTEP_TEMP_PLACE || k == FSTEP_GOTO_RAW_NEXT || k == FSTEP_RETURN_HOME) {
            FieldNav_SetPose((float)FIELD_TEMP_X_MM, (float)FIELD_TEMP_Y_MM, (float)FIELD_TEMP_YAW_DEG);
            if (k == FSTEP_TEMP_PLACE) {
                s_fm.slot_has_item[0] = s_fm.slot_has_item[1] = s_fm.slot_has_item[2] = true;
            }
        }
#ifndef COMPETITION_BUILD
        /* 仅非比赛调试直跳（fm=step 跳到臂动作步）才预置占位任务码；WAIT_QR 绝不预置假码 */
        if (!s_fm.task_valid && k != FSTEP_WAIT_QR) {
            (void)set_task_code_str(FIELD_DEFAULT_TASK_CODE, TASK_SRC_FALLBACK);
        }
#endif
        if (k == FSTEP_TEMP_PLACE && s_script[start_step].batch == 1u && s_fm.task_valid) {
            for (uint8_t i = 0u; i < 3u; i++) {
                uint8_t r = s_fm.task.pos[0][i];
                uint8_t c = s_fm.task.color[0][i];
                if (r >= 1u && r <= 3u && c >= 1u && c <= 6u) {
                    s_fm.temp_ring_color[r] = c;
                }
            }
        }
    }

    s_fm.state = FM_RUNNING;
    Dbg_Printf("[FM] START side=%u step=%u(%s) nav=%u\r\n",
               (unsigned)s_fm.side, (unsigned)start_step,
               s_script[start_step].name, (unsigned)FieldNav_GetUseLidar());
    return true;
}

static void tick_step_boot_unfold_sweep(uint32_t now_ms)
{
    if (!s_fm.step_entered) {
        s_fm.step_entered      = true;
        s_fm.step_t0_ms        = now_ms;
        s_fm.nav_started       = false;
        s_fm.imu_wait_log_ms   = 0u;
        s_fm.sweep_stage       = 0u;
        s_fm.sweep_pause_t0_ms = 0u;
        s_fm.unfold_started    = Arm_BenchSeqStartupHome();
        if (!s_fm.unfold_started) {
            Dbg_Printf("[FM] warn: unfold defer (DM fb)\r\n");
        }
    }

    if (!s_fm.nav_started) {
        if (Motion_FieldEnsureImuRef()) {
            const FieldLeg_t *legs = (s_fm.side == 2u) ? s_leg_boot_sweep_south : s_leg_boot_sweep_north;
            uint8_t n = (s_fm.boot_sweep == 0u) ? 1u : 2u;
            float sx = (s_fm.side == 2u) ? (float)FIELD_SOUTH_START_X_MM : (float)FIELD_NORTH_START_X_MM;
            float sy = (s_fm.side == 2u) ? (float)FIELD_SOUTH_START_Y_MM : (float)FIELD_NORTH_START_Y_MM;
            float syaw = (s_fm.side == 2u) ? (float)FIELD_SOUTH_START_YAW_DEG : (float)FIELD_NORTH_START_YAW_DEG;
            FieldNav_SetPose(sx, sy, syaw);
            /* 出区斜切含约 20% 麦轮滚滑：实际落点 (2142, 2140)，直行至 y=1185 恰好走满 955mm */
            const float ex = sx - 96.0f;
            const float ey = sy + ((s_fm.side == 2u) ? 144.0f : -144.0f);
            const float mid_yaw = (n >= 2u) ? (syaw + 90.0f) : syaw;
            if (FieldNav_StartFixedLegs(legs, n, ex, ey, mid_yaw, now_ms)) {
                s_fm.nav_started = true;
                s_fm.sweep_stage = (s_fm.boot_sweep == 0u) ? 2u : 0u;
            }
        } else if (s_fm.imu_wait_log_ms == 0u || (uint32_t)(now_ms - s_fm.imu_wait_log_ms) >= 1500u) {
            s_fm.imu_wait_log_ms = now_ms;
            Dbg_Printf("[FM] wait IMU ref...\r\n");
        }
    }

    if (!s_fm.unfold_started) {
        poke_dm_feedback_if_stale(now_ms);
        s_fm.unfold_started = Arm_BenchSeqStartupHome();
    }
    if (s_fm.unfold_started && !Arm_BenchSeqBusy() && !s_fm.unfolded) {
        s_fm.unfolded = true;
        /* 展开停远完成后，用 150deg/s 高速把空爪提前转向工作区/转盘侧 */
        (void)Arm_FieldPreSwingTheta(current_work_theta_cdeg(), s_fm.swing_speed_dps);
        Dbg_Printf("[FM] unfold done -> pre-swing work side\r\n");
    }

    FieldNavState_t ns = FieldNav_State();
    if (ns == FNAV_FAILED) {
        /* 补扫失败不重置起点位姿重头再跑，直接锁图+预摆推进 */
        Dbg_Printf("[FM] warn boot sweep skip\r\n");
        if (!s_fm.unfolded) {
            s_fm.unfolded = true;
            Arm_BenchSeqAbort();
            (void)Arm_FieldPreSwingTheta(current_work_theta_cdeg(), s_fm.swing_speed_dps);
        }
        FieldNav_Abort();
        FieldNav_SetMapLocked(true);
        fm_advance(now_ms);
        return;
    }
    if ((uint32_t)(now_ms - s_fm.step_t0_ms) > FIELD_UNFOLD_TIMEOUT_MS) {
        /* 超时无论补扫是否收口，一律锁图预摆并推进，绝不整场停死 */
        s_fm.unfolded = true;
        Arm_BenchSeqAbort();
        (void)Arm_FieldPreSwingTheta(current_work_theta_cdeg(), s_fm.swing_speed_dps);
        FieldNav_Abort();
        FieldNav_SetMapLocked(true);
        Dbg_Printf("[FM] warn unfold tmo -> go\r\n");
        fm_advance(now_ms);
        return;
    }
    if (s_fm.nav_started) {
        if (s_fm.sweep_stage == 0u && ns == FNAV_DONE) {
            s_fm.sweep_stage       = 1u;
            s_fm.sweep_pause_t0_ms = now_ms;
            Dbg_Printf("[FM] boot sweep +90 pause %ums\r\n", (unsigned)FIELD_BOOT_SWEEP_PAUSE_MS);
        } else if (s_fm.sweep_stage == 1u &&
                   (uint32_t)(now_ms - s_fm.sweep_pause_t0_ms) >= FIELD_BOOT_SWEEP_PAUSE_MS) {
            const FieldLeg_t *legs = (s_fm.side == 2u) ? s_leg_boot_sweep_south : s_leg_boot_sweep_north;
            float sx = (s_fm.side == 2u) ? (float)FIELD_SOUTH_START_X_MM : (float)FIELD_NORTH_START_X_MM;
            float sy = (s_fm.side == 2u) ? (float)FIELD_SOUTH_START_Y_MM : (float)FIELD_NORTH_START_Y_MM;
            float syaw = (s_fm.side == 2u) ? (float)FIELD_SOUTH_START_YAW_DEG : (float)FIELD_NORTH_START_YAW_DEG;
            const float ex = sx - 96.0f;
            const float ey = sy + ((s_fm.side == 2u) ? 144.0f : -144.0f);
            if (FieldNav_StartFixedLegs(&legs[2], 1u, ex, ey, syaw, now_ms)) {
                s_fm.sweep_stage = 2u;
            }
        } else if (s_fm.sweep_stage == 2u && ns == FNAV_DONE && s_fm.unfolded) {
            /* 补扫完成：锁定障碍地图，永久保留赛前+补扫期扫到的障碍，行进期由两帧持久快照接管 */
            FieldNav_SetMapLocked(true);
            fm_advance(now_ms);
        }
    }
}

static float fm_wrap180(float deg)
{
    while (deg >= 180.0f) { deg -= 360.0f; }
    while (deg < -180.0f) { deg += 360.0f; }
    return deg;
}

static void select_station_fallback(float nom_x, float nom_y, float nom_yaw,
                                    const FieldLeg_t *legs, uint8_t n,
                                    const FieldLeg_t **out_legs, uint8_t *out_n)
{
    FieldPose_t p;
    FieldNav_GetPose(&p);
    if (legs != NULL && n > 0u &&
        hypotf(p.x_mm - nom_x, p.y_mm - nom_y) <= 90.0f &&
        (fabsf(nom_yaw) > 360.0f || fabsf(fm_wrap180(p.yaw_deg - nom_yaw)) <= 35.0f)) {
        *out_legs = legs;
        *out_n = n;
    } else {
        *out_legs = NULL;
        *out_n = 0u;
    }
}

static bool start_move_stage(const FieldScriptStep_t *st, uint32_t now_ms)
{
    const FieldLeg_t *fb = NULL;
    uint8_t fb_n = 0u;
    if (st->kind == FSTEP_GOTO_RAW_INIT) {
        /* 只开到扫码车位 (SCAN_VIA_X, 1200) 停下（车头-90朝南时左侧扫码头正对东墙二维码板），
         * 不再途中扫一下就直冲原料区；后续去原料区由 tick_step_wait_qr 拿到真码后再发起。 */
        if (FieldNav_GetUseLidar()) {
            const float exit_x = (s_fm.side == 2u) ? (float)(FIELD_SOUTH_START_X_MM - 96)
                                                  : (float)(FIELD_NORTH_START_X_MM - 96);
            const float exit_y = (s_fm.side == 2u) ? (float)(FIELD_SOUTH_START_Y_MM + 144)
                                                  : (float)(FIELD_NORTH_START_Y_MM - 144);
            select_station_fallback(exit_x, exit_y, (float)FIELD_NORTH_START_YAW_DEG,
                                    &s_leg_scan_to_raw[0], 1u, &fb, &fb_n);
            return FieldNav_StartGoTo((float)FIELD_SCAN_VIA_X_MM, (float)FIELD_SCAN_VIA_Y_MM,
                                      (float)FIELD_NORTH_START_YAW_DEG, fb, fb_n, now_ms);
        }
        /* 关闭雷达导航时交给 FieldNav 的 L 形正交备援（内部避开黄岛与白作业区），不手搓斜穿车道的直行腿 */
        return FieldNav_StartGoTo((float)FIELD_SCAN_VIA_X_MM, (float)FIELD_SCAN_VIA_Y_MM,
                                  (float)FIELD_NORTH_START_YAW_DEG, NULL, 0u, now_ms);
    }
    if (st->kind == FSTEP_GOTO_ROUGH) {
        (void)Arm_FieldTakeTtAlignOk();
        /* 转盘位置存在偏差，不在原料区用固定名义坐标重设里程计，仅做走廊范围钳位 */
        FieldNav_ClampPoseAtRaw();
        Arm_BenchSeqTtArcReset();
        select_station_fallback((float)FIELD_RAW_X_MM, (float)FIELD_RAW_Y_MM, (float)FIELD_RAW_YAW_DEG,
                                s_leg_raw_to_rough, ARR_LEN(s_leg_raw_to_rough), &fb, &fb_n);
        return FieldNav_StartGoTo((float)FIELD_ROUGH_X_MM, (float)FIELD_ROUGH_Y_MM,
                                  (float)FIELD_ROUGH_YAW_DEG, fb, fb_n, now_ms);
    }
    if (st->kind == FSTEP_GOTO_TEMP) {
        select_station_fallback((float)FIELD_ROUGH_X_MM, (float)FIELD_ROUGH_Y_MM, (float)FIELD_ROUGH_YAW_DEG,
                                s_leg_rough_to_temp, ARR_LEN(s_leg_rough_to_temp), &fb, &fb_n);
        return FieldNav_StartGoTo((float)FIELD_TEMP_X_MM, (float)FIELD_TEMP_Y_MM,
                                  (float)FIELD_TEMP_YAW_DEG, fb, fb_n, now_ms);
    }
    if (st->kind == FSTEP_GOTO_RAW_NEXT) {
        select_station_fallback((float)FIELD_TEMP_X_MM, (float)FIELD_TEMP_Y_MM, (float)FIELD_TEMP_YAW_DEG,
                                s_leg_temp_to_raw, ARR_LEN(s_leg_temp_to_raw), &fb, &fb_n);
        return FieldNav_StartGoTo((float)FIELD_RAW_X_MM, (float)FIELD_RAW_Y_MM,
                                  (float)FIELD_RAW_YAW_DEG, fb, fb_n, now_ms);
    }
    /* FSTEP_RETURN_HOME：规划终点设为走廊预归位点（避免规划器贴墙），到位后再走一段固定进区位移进启停区；
     * 规划失败时 FieldNav 按当前位姿构造 L 形正交路线到预归位点，到区后跳过多余转向。 */
    const bool south = (s_fm.side == 2u);
    const float hx = (float)(south ? FIELD_SOUTH_HOME_X_MM : FIELD_NORTH_HOME_X_MM);
    const float hy = (float)(south ? FIELD_SOUTH_HOME_Y_MM : FIELD_NORTH_HOME_Y_MM);
    if (s_fm.move_sub_stage == 1u) {
        /* 进区位移（场地系）Δ=(HOME−当前位姿)；预归位点到位时 Δx=2272−2063=+209（向东）、Δy=0。
         * 折到车体系（与 field_nav 同式）：前 fwd=Δx·cosψ+Δy·sinψ，左 lat=−Δx·sinψ+Δy·cosψ。
         * 规划路线都是"原地转+轴向直行"，到站车头近似轴向：朝北(ψ=90°) lat=−209（负=向右=向东）；
         * 朝南(ψ=−90°) lat=+209（向左=向东）；朝东/西为纯直行 ±209。南北两侧同一式，不假设到站车头相同。 */
        FieldPose_t p;
        FieldNav_GetPose(&p);
        const float rad = p.yaw_deg * (3.14159265f / 180.0f);
        const float dx  = hx - p.x_mm;
        const float dy  = hy - p.y_mm;
        const float fwd = dx * cosf(rad) + dy * sinf(rad);
        const float lat = -dx * sinf(rad) + dy * cosf(rad);
        FieldLeg_t leg = { MOTION_ROUTE_LATERAL, lat, 0.0f, 0.0f, FIELD_MOTION_MOVE_SPEED_MM_S };
        if (fabsf(fwd) >= 8.0f) {   /* 车头不完全轴向：按纵/横合成走（与 field_nav 选段口径一致） */
            leg.kind    = MOTION_ROUTE_MOVE;
            leg.dist_mm = fwd;
            leg.lat_mm  = lat;
        }
        Dbg_Printf("[FM] home in f=%ld l=%ld\r\n", (long)lroundf(fwd), (long)lroundf(lat));
        return FieldNav_StartFixedLegs(&leg, 1u, hx, hy, FIELD_NAV_SKIP_YAW_DEG, now_ms);
    }
    return FieldNav_StartGoTo((float)(south ? FIELD_SOUTH_HOME_PRE_X_MM : FIELD_NORTH_HOME_PRE_X_MM),
                              (float)(south ? FIELD_SOUTH_HOME_PRE_Y_MM : FIELD_NORTH_HOME_PRE_Y_MM),
                              FIELD_NAV_SKIP_YAW_DEG, NULL, 0u, now_ms);
}

static void tick_step_move(const FieldScriptStep_t *st, uint32_t now_ms)
{
    if (!s_fm.step_entered) {
        s_fm.step_entered   = true;
        s_fm.step_t0_ms     = now_ms;
        s_fm.move_sub_stage = 0u;
        s_fm.nav_retry      = 0u;
        s_fm.nav_cmd_sent   = false;
        /* 行车途中空爪并行预转到工作侧（仅车静止停顶且非空载回库），省掉到站 PRE_SWING 4.5s */
        if (((st->kind == FSTEP_GOTO_ROUGH || st->kind == FSTEP_GOTO_TEMP) &&
             (s_fm.slot_has_item[0] || s_fm.slot_has_item[1] || s_fm.slot_has_item[2])) ||
            st->kind == FSTEP_GOTO_RAW_NEXT) {
            if (!Arm_BenchSeqBusy()) {
                (void)Arm_FieldPreSwingTheta(current_work_theta_cdeg(), s_fm.swing_speed_dps);
            }
        }
    }

    if (!s_fm.nav_cmd_sent) {
        if (start_move_stage(st, now_ms)) {
            s_fm.nav_cmd_sent = true;
            return;
        }
        if ((uint32_t)(now_ms - s_fm.step_t0_ms) >= 2000u) {
            Dbg_Printf("[FM] warn nav start skip %s\r\n", st->name);
            s_fm.station_ok       = false;
            s_fm.work_cur_ring    = 2u;
            s_fm.work_ring_moving = false;
            fm_advance(now_ms);
        }
        return;
    }

    FieldNavState_t ns = FieldNav_State();
    if (ns == FNAV_DONE) {
        /* 回库两段——先到走廊预归位点，再按实际车头走一段固定进区位移进启停区 */
        if (st->kind == FSTEP_RETURN_HOME && s_fm.move_sub_stage == 0u) {
            s_fm.move_sub_stage = 1u;
            s_fm.nav_retry      = 0u;
            s_fm.nav_cmd_sent   = false;
            s_fm.step_t0_ms     = now_ms;
            return;
        }
        s_fm.station_ok       = true;
        s_fm.work_cur_ring    = 2u;
        s_fm.work_ring_moving = false;
        fm_advance(now_ms);
        return;
    }
    if (ns == FNAV_FAILED) {
        /* 第 1 次重发当前中断段；第 2 次非比赛构建可切固定腿备援（比赛构建禁止盲走无避障固定路线，直接跳过该站保规则）。 */
        if (s_fm.nav_retry == 0u) {
            s_fm.nav_retry  = 1u;
            s_fm.step_t0_ms = now_ms;
            Dbg_Printf("[FM] retry nav %s\r\n", st->name);
            if (!FieldNav_RetryCurrent(now_ms)) {
                s_fm.nav_retry = 2u;
#ifndef COMPETITION_BUILD
                if (!FieldNav_FallbackToFixed(now_ms)) {
#endif
                    s_fm.station_ok       = false;
                    s_fm.work_cur_ring    = 2u;
                    s_fm.work_ring_moving = false;
                    fm_advance(now_ms);
#ifndef COMPETITION_BUILD
                }
#endif
            }
            return;
        }
        if (s_fm.nav_retry == 1u) {
            s_fm.nav_retry = 2u;
#ifndef COMPETITION_BUILD
            Dbg_Printf("[FM] nav -> fixed %s\r\n", st->name);
            if (!FieldNav_FallbackToFixed(now_ms)) {
#endif
                s_fm.station_ok       = false;
                s_fm.work_cur_ring    = 2u;
                s_fm.work_ring_moving = false;
                fm_advance(now_ms);
#ifndef COMPETITION_BUILD
            }
#endif
            return;
        }
        Dbg_Printf("[FM] warn nav skip %s\r\n", st->name);
        FieldNav_Abort();
        s_fm.station_ok       = false;
        s_fm.work_cur_ring    = 2u;
        s_fm.work_ring_moving = false;
        fm_advance(now_ms);
    }
}

static void tick_step_wait_qr(uint32_t now_ms)
{
    static const float qr_stop_y[FIELD_QR_MAX_ATTEMPTS] = { 1200.0f, 1100.0f, 1300.0f };
    if (!s_fm.step_entered) {
        s_fm.step_entered      = true;
        s_fm.step_t0_ms        = now_ms;
        s_fm.qr_attempt        = 0u;
        s_fm.qr_nav_started    = false;
        s_fm.qr_waiting_still  = true;  /* step1 已停在第1个扫码位 (SCAN_VIA_X, 1200) */
        s_fm.qr_wait_t0_ms     = now_ms;
        s_fm.qr_go_raw         = false;
        s_fm.qr_go_retried     = false;
        s_fm.nav_retry         = 0u;
    }
    /* 真码或调试手工注入：一旦拿到任务码，导航去原料区，到位后才允许开抓 */
    if (s_fm.task_valid || s_fm.skip_qr) {
        if (s_fm.skip_qr && !s_fm.task_valid) {
            (void)set_task_code_str(FIELD_DEFAULT_TASK_CODE, TASK_SRC_FALLBACK);
        }
        if (!s_fm.qr_go_raw) {
            if (FieldNav_StartGoTo((float)FIELD_RAW_X_MM, (float)FIELD_RAW_Y_MM,
                                   (float)FIELD_RAW_YAW_DEG, NULL, 0u, now_ms)) {
                s_fm.qr_go_raw = true;
                s_fm.qr_go_retried = false;
            } else if ((uint32_t)(now_ms - s_fm.step_t0_ms) > 4000u) {
                s_fm.station_ok = false;
                fm_advance(now_ms);
            }
            return;
        }
        FieldNavState_t ns = FieldNav_State();
        if (ns == FNAV_DONE) {
            s_fm.station_ok = true;
            fm_advance(now_ms);
            return;
        }
        if (ns == FNAV_FAILED) {
            if (!s_fm.qr_go_retried) {
                s_fm.qr_go_retried = true;
                FieldNav_RetryCurrent(now_ms);
                return;
            }
            s_fm.station_ok = false;
            Dbg_Printf("[FM] QR->RAW nav failed\r\n");
            fm_advance(now_ms);
        }
        return;
    }

    /* 尚未拿到有效二维码：在东扫码走廊 3 个候选车位依次短停扫码（每车位静止≤3s，远低于15s红线）。
       绝不用固定默认码冒充真码继续搬——3个车位都没读到就进 FM_FAULT 显式停住报错。 */
    if (s_fm.qr_waiting_still) {
        if ((uint32_t)(now_ms - s_fm.qr_wait_t0_ms) < (uint32_t)FIELD_QR_RETRY_STOP_SEC * 1000u) {
            return;
        }
        s_fm.qr_attempt++;
        s_fm.qr_waiting_still = false;
        s_fm.qr_nav_started   = false;
    }
    if (s_fm.qr_attempt >= FIELD_QR_MAX_ATTEMPTS) {
        Dbg_Printf("[FM] QR FAIL after %u stops -> FAULT (no default code)\r\n",
                   (unsigned)FIELD_QR_MAX_ATTEMPTS);
        s_fm.state = FM_FAULT;
        return;
    }
    if (!s_fm.qr_nav_started) {
        const float ty = qr_stop_y[s_fm.qr_attempt];
        if (FieldNav_StartGoTo((float)FIELD_SCAN_VIA_X_MM, ty,
                               (float)FIELD_NORTH_START_YAW_DEG, NULL, 0u, now_ms)) {
            s_fm.qr_nav_started = true;
            s_fm.qr_wait_t0_ms  = now_ms;
        } else if ((uint32_t)(now_ms - s_fm.qr_wait_t0_ms) > 4000u) {
            s_fm.qr_attempt++;      /* 下不了发就换下一个候选点 */
            s_fm.qr_wait_t0_ms = now_ms;
        }
        return;
    }
    const FieldNavState_t ns = FieldNav_State();
    if (ns == FNAV_DONE || ns == FNAV_FAILED || ns == FNAV_IDLE) {
        if (ns != FNAV_DONE) { FieldNav_Abort(); }
        s_fm.qr_waiting_still = true;
        s_fm.qr_nav_started   = false;
        s_fm.qr_wait_t0_ms    = now_ms;
        Dbg_Printf("[FM] QR stop %u/%u at y=%ld\r\n", (unsigned)(s_fm.qr_attempt + 1u),
                   (unsigned)FIELD_QR_MAX_ATTEMPTS, (long)lroundf(qr_stop_y[s_fm.qr_attempt]));
    }
}

static void tick_step_raw_grab(uint8_t batch, uint32_t now_ms)
{
    if (!s_fm.station_ok) {
        Dbg_Printf("[FM] skip arm: nav skipped\r\n");
        fm_advance(now_ms);
        return;
    }
    if (!s_fm.step_entered) {
        s_fm.step_entered         = true;
        s_fm.step_t0_ms           = now_ms;
        s_fm.item_idx             = 0u;
        s_fm.item_active          = false;
        s_fm.item_t0_ms           = now_ms;
        s_fm.item_recovering      = false;
        s_fm.item_recover_started = false;
        s_fm.raw_preswing_ok      = false;
        s_fm.preswing_tx_ms       = 0u;
        inject_tt_calibration();
    }

    const int32_t work_th = current_work_theta_cdeg();
    /* 安全门：确保塔吊已转到转盘工作侧 (+18426+wtrim ±15°) 再降落观察；
       超时仍不满足则安全跳过本批取料继续后续流程，绝不盲降撞车也不停死整场 */
    if (!s_fm.raw_preswing_ok) {
        DmFeedbackSnapshot_t fb;
        bool fb_ok = DM_GetFeedbackSnapshot(&fb) && fb.valid && isfinite(fb.theta_deg) &&
                     (uint32_t)(HAL_GetTick() - fb.sampled_ms) <= 300u;
        int32_t th = fb_ok ? (int32_t)lroundf(fb.theta_deg * 100.0f) : 0;
        if (fb_ok && labs(th - work_th) <= 400) {
            s_fm.raw_preswing_ok = true;
            s_fm.item_t0_ms      = now_ms;
            Dbg_Printf("[FM] raw th=%ld t=%ld s=%u\r\n",
                       (long)th, (long)DM_PositionFrameTurns(), (unsigned)fb.motor_status);
        }
        if (!s_fm.raw_preswing_ok) {
            if (s_fm.preswing_tx_ms == 0u || (uint32_t)(now_ms - s_fm.preswing_tx_ms) >= 250u) {
                s_fm.preswing_tx_ms = now_ms;
                (void)Arm_FieldPreSwingTheta(work_th, s_fm.swing_speed_dps);
            }
            const uint32_t el = (uint32_t)(now_ms - s_fm.step_t0_ms);
            if (el > FIELD_PRESWING_WARN_MS) {
                if (fb_ok && labs(th - work_th) <= FIELD_PRESWING_SAFE_CDEG) {
                    /* 安全窗内（默认 ±15°，确认已在转盘侧、绝不撞槽/绕线）：告警放行 */
                    s_fm.raw_preswing_ok = true;
                    s_fm.item_t0_ms      = now_ms;
                    Dbg_Printf("[FM] warn raw preswing th=%ld\r\n", (long)th);
                } else if (fb_ok) {
                    Dbg_Printf("[FM] skip raw: preswing th=%ld\r\n", (long)th);
                    fm_advance(now_ms);
                    return;
                } else if (el > FIELD_PRESWING_HARD_MS) {
                    Dbg_Printf("[FM] skip raw: preswing no fb\r\n");
                    fm_advance(now_ms);
                    return;
                } else {
                    poke_dm_feedback_if_stale(now_ms);
                    return;
                }
            } else {
                return;
            }
        }
    }

    if (tick_item_recover(now_ms)) { return; }

    if (!s_fm.item_active) {
        if (s_fm.item_idx >= s_fm.items_per_batch) {
            fm_advance(now_ms);
            return;
        }
        uint8_t color = s_fm.task.color[batch][s_fm.item_idx];
        uint8_t slot  = pick_free_slot(s_fm.item_idx);
        if (slot == 0u) {
            Dbg_Printf("[FM] raw grab: no free slot, skip\r\n");
            fm_next_item();
            return;
        }
        if (s_fm.item_idx < 3u) { s_fm.item_slot[s_fm.item_idx] = slot; }
        Arm_BenchSeqSetTtColor(color);
        if (!Arm_BenchSeqSetTtSlot(slot) || !Arm_BenchSeqStartTurntable()) {
            poke_dm_feedback_if_stale(now_ms);
            if ((uint32_t)(now_ms - s_fm.item_t0_ms) > 5000u) {
                begin_item_skip_or_recover(slot, "TT_START", now_ms);
            }
            return;
        }
        s_fm.item_active = true;
        s_fm.item_t0_ms  = now_ms;
        Dbg_Printf("[FM] TT grab b=%u i=%u col=%u slot=%u\r\n",
                   (unsigned)batch, (unsigned)s_fm.item_idx, (unsigned)color, (unsigned)slot);
        return;
    }

    uint8_t ok = 0u, holding = 0u, placed = 0u;
    if (Arm_BenchSeqTtPoll(&ok, &holding, &placed)) {
        const uint8_t cur_slot = (s_fm.item_idx < 3u && s_fm.item_slot[s_fm.item_idx] >= 1u &&
                                  s_fm.item_slot[s_fm.item_idx] <= 3u)
                                 ? s_fm.item_slot[s_fm.item_idx] : (uint8_t)(s_fm.item_idx + 1u);
        if (ok != 0u || placed != 0u) {
            /* 物料已入槽松爪（placed=1）即满足“放到车上才能抓下一个”，即使随后升臂清尾超时也算入槽 */
            s_fm.item_active = false;
            s_fm.item_t0_ms  = now_ms;
            if (cur_slot >= 1u && cur_slot <= 3u) { s_fm.slot_has_item[cur_slot - 1u] = true; }
            if (ok != 0u || holding == 0u) { DisplayStat_OnGraspOk(); }
            fm_next_item();
            return;
        }
        /* 若 TT 结束时爪子仍持料，后续回收回槽成功后由 tick_item_recover 补记槽台账 */
        begin_item_skip_or_recover((uint8_t)(s_fm.item_idx + 1u), "TT_FAIL", now_ms);
        return;
    }

    /* 运行期已入槽松爪但随后 CLEAR 超时等非忙态若未先被 TtPoll 消费，这里也兜底按 placed 入账 */
    if (!Arm_BenchSeqIsPostRelease() &&
        (uint32_t)(now_ms - s_fm.item_t0_ms) > FIELD_ARM_ITEM_TIMEOUT_MS) {
        uint8_t poll_ok = 0u, poll_h = 0u, poll_placed = 0u;
        if (Arm_BenchSeqTtPoll(&poll_ok, &poll_h, &poll_placed) && poll_placed) {
            const uint8_t cs = (s_fm.item_idx < 3u && s_fm.item_slot[s_fm.item_idx] >= 1u)
                                   ? s_fm.item_slot[s_fm.item_idx] : (uint8_t)(s_fm.item_idx + 1u);
            s_fm.slot_has_item[cs - 1u] = true;
            DisplayStat_OnGraspOk();
            s_fm.item_active = false;
            fm_next_item();
            return;
        }
        Arm_BenchSeqAbort();
        begin_item_skip_or_recover((uint8_t)(s_fm.item_idx + 1u), "TT_TMO", now_ms);
    }
}

/* 工位走廊标准角（场地系，度）：暂存区朝北，粗加工区朝西。 */
static float work_std_yaw(const FieldScriptStep_t *st)
{
    return (st->kind == FSTEP_TEMP_PLACE) ? (float)FIELD_TEMP_YAW_DEG
                                          : (float)FIELD_ROUGH_YAW_DEG;
}

static void work_station_r2_xy(const FieldScriptStep_t *st, float *ox, float *oy)
{
    if (st->kind == FSTEP_TEMP_PLACE) {
        *ox = (float)FIELD_TEMP_ALIGN_X_MM;
        *oy = (float)FIELD_TEMP_ALIGN_Y_MM;
    } else {
        *ox = (float)FIELD_ROUGH_ALIGN_X_MM;
        *oy = (float)FIELD_ROUGH_ALIGN_Y_MM;
    }
}

/* 到站先把车头锁到工位走廊标准角——偏差超 1.5° 先原地微修，再把底盘直行
 * 的航向基准锁到该角，之后切环都是沿环排的纯纵向直线。返回 true=已就绪。 */
static bool work_yaw_ready(const FieldScriptStep_t *st, uint32_t now_ms)
{
    const float std_yaw = work_std_yaw(st);
    if (s_fm.yaw_fix == 0u) {
        FieldPose_t p;
        FieldNav_GetPose(&p);
        const float dyaw = fm_wrap180(std_yaw - p.yaw_deg);
        if (fabsf(dyaw) <= FIELD_CORRIDOR_YAW_TOL_DEG) {
            s_fm.yaw_fix = 2u;
        } else {
            Dbg_Printf("[FM] yaw fix d=%ldx0.1deg\r\n", (long)lroundf(dyaw * 10.0f));
            const FieldLeg_t turn = { MOTION_ROUTE_TURN, 0.0f, 0.0f, dyaw, 0.0f };
            s_fm.yaw_fix = FieldNav_StartFixedLegs(&turn, 1u, p.x_mm, p.y_mm, std_yaw, now_ms)
                               ? 1u : 2u;   /* 发不出去就按现状走 */
        }
        if (s_fm.yaw_fix == 2u) { FieldNav_LockCorridorYaw(std_yaw); }
        return s_fm.yaw_fix == 2u;
    }
    if (s_fm.yaw_fix == 1u) {
        const FieldNavState_t ns = FieldNav_State();
        if (ns == FNAV_RUNNING) { return false; }
        if (ns == FNAV_FAILED) { Dbg_Printf("[FM] yaw fix warn\r\n"); }
        s_fm.yaw_fix = 2u;
        FieldNav_LockCorridorYaw(std_yaw);
    }
    return true;
}

static uint8_t find_next_retrieve_ring(uint8_t batch, uint8_t after_idx)
{
    for (uint8_t k = (uint8_t)(after_idx + 1u); k < s_fm.items_per_batch; k++) {
        const uint8_t r = s_fm.task.pos[batch][k];
        if (r >= 1u && r <= 3u && s_fm.rough_ring_has_item[r]) {
            return r;
        }
    }
    return 0u;
}

static bool handle_par_shift_fail(const FieldScriptStep_t *st, uint32_t now_ms, const char *why)
{
    s_fm.work_par_shifting = false;
    s_fm.work_aligned      = false;
    s_fm.item_prev_ok      = false;
    Arm_FieldSetAlignLatched(false);
    if ((st->kind == FSTEP_ROUGH_PLACE || st->kind == FSTEP_TEMP_PLACE) &&
        s_fm.item_active && Arm_FieldIsPreGrab()) {
        s_fm.ring_shift_fail++;
        Arm_BenchSeqAbort();
        s_fm.item_active      = false;
        s_fm.shift_pending_mm = 0.0f;
        s_fm.item_t0_ms       = now_ms;
        Dbg_Printf("[FM] %s pre-grab -> redo i=%u\r\n", why, (unsigned)s_fm.item_idx);
        return true;
    }
    return false;
}

static void record_work_place_fail(const FieldScriptStep_t *st)
{
    if (st->kind == FSTEP_ROUGH_PLACE || st->kind == FSTEP_TEMP_PLACE) {
        const uint8_t num = (uint8_t)(st->batch * 6u +
            (st->kind == FSTEP_TEMP_PLACE ? 3u : 0u) + s_fm.item_idx + 1u);
        DisplayStat_OnPlaceFail(num);
    }
}

/* 精对后的持料切环失败——料还在爪里，不往错环里放，先送回车槽再跳过本件。 */
static void place_shift_fail(const FieldScriptStep_t *st, uint32_t now_ms)
{
    s_fm.shift_after_place = false;
    s_fm.work_par_shifting = false;
    s_fm.shift_pending_mm  = 0.0f;
    s_fm.work_aligned      = false;
    s_fm.item_prev_ok      = false;
    Arm_FieldSetAlignLatched(false);
    Arm_FieldSetShiftAfterPlace(false);
    Arm_BenchSeqAbort();
    record_work_place_fail(st);
    begin_item_skip_or_recover((uint8_t)(s_fm.item_idx + 1u), "SHIFT_FAIL", now_ms);
}

static void tick_step_work_arm(const FieldScriptStep_t *st, uint32_t now_ms)
{
    const uint8_t batch = st->batch;
    if (!s_fm.station_ok) {
        Dbg_Printf("[FM] skip arm: nav skipped\r\n");
        fm_advance(now_ms);
        return;
    }
    if (!s_fm.step_entered) {
        s_fm.step_entered         = true;
        s_fm.step_t0_ms           = now_ms;
        s_fm.item_idx             = 0u;
        s_fm.item_active          = false;
        s_fm.item_t0_ms           = now_ms;
        s_fm.item_recovering      = false;
        s_fm.item_recover_started = false;
        s_fm.work_ring_moving     = false;
        s_fm.work_par_shifting    = false;
        s_fm.ring_shift_fail      = 0u;
        s_fm.align_target_ring    = 0u;
        s_fm.item_prev_ok         = false;
        s_fm.yaw_fix              = 0u;
        s_fm.shift_pending_mm     = 0.0f;
        s_fm.shift_after_place    = false;
        if (st->kind == FSTEP_ROUGH_PLACE) {
            memset(s_fm.rough_ring_has_item, 0, sizeof(s_fm.rough_ring_has_item));
            memset(s_fm.rough_ring_color, 0, sizeof(s_fm.rough_ring_color));
            memset(s_fm.ring_src_slot, 0, sizeof(s_fm.ring_src_slot));
        }
        inject_tt_calibration(); /* 保证直跳 fm=step 5/6/8 时同样生效新槽零点与夹爪标定 */
        (void)Arm_BenchSeqSetChassisGain(FIELD_RING_GLAT_MM_PX, FIELD_RING_GFWD_MM_PX);
    }

    if (tick_item_recover(now_ms)) { return; }
    /* 持料精调收口（对准或 6s 放行）的累计 θ 修正记入工作侧偏置，之后回工作侧直接沿用 */
    int32_t fine_acc = 0;
    const bool fine_taken = Arm_FieldTakeFineTheta(&fine_acc);
    if (fine_taken && fine_acc != 0) {
        int32_t total = work_trim_total_cdeg() + fine_acc;
        if (total >  4000) { total =  4000; }
        if (total < -4000) { total = -4000; }
        s_fm.work_learn_cdeg = total - (s_fm.work_trim_set ? s_fm.work_trim_cdeg
                                                           : FIELD_ARM_WORK_TRIM_CDEG);
        Arm_BenchSeqTrimWorkTheta(total);
        Dbg_Printf("[FM] learn d=%ld sum=%ld\r\n", (long)fine_acc, (long)s_fm.work_learn_cdeg);
    }
    if (s_fm.work_par_shifting) {
        const FieldNavState_t ns = FieldNav_State();
        if (ns == FNAV_DONE) {
            s_fm.work_cur_ring     = s_fm.shift_ring;
            s_fm.work_par_shifting = false;
            s_fm.ring_shift_fail   = 0u;
            if (s_fm.shift_after_place) {   /* 持料切环停稳，同步实际目标环号后放行臂侧下放/复核 */
                s_fm.shift_after_place = false;
                (void)Arm_BenchSeqSetTargetRing(s_fm.shift_ring);
                Arm_FieldSetShiftAfterPlace(false);
            }
        } else if (ns != FNAV_RUNNING) {
            if (ns == FNAV_FAILED) {
                Dbg_Printf("[FM] par shift fail\r\n");
                FieldNav_Abort();
            }
            if (s_fm.shift_after_place) { place_shift_fail(st, now_ms); return; }
            (void)handle_par_shift_fail(st, now_ms, "par fail");
        }
    }
    if (!s_fm.item_active) {
        if (s_fm.work_par_shifting) { return; }
        if (s_fm.work_ring_moving) {
            FieldNavState_t ns = FieldNav_State();
            if (ns == FNAV_RUNNING) { return; }
            if (ns == FNAV_DONE) {
                s_fm.work_cur_ring   = s_fm.shift_ring;
                s_fm.ring_shift_fail = 0u;
            } else {
                if (ns == FNAV_FAILED) {
                    Dbg_Printf("[FM] ring shift warn\r\n");
                    FieldNav_Abort();
                }
                s_fm.ring_shift_fail++;
                s_fm.work_aligned = false;
                s_fm.item_prev_ok = false;
                Arm_FieldSetAlignLatched(false);
            }
            s_fm.work_ring_moving = false;
            s_fm.item_t0_ms       = now_ms;
        }
        if (s_fm.item_idx >= s_fm.items_per_batch) {
            fm_advance(now_ms);
            return;
        }
        /* 车槽号按实际存放位置（raw grab 记入 item_slot），位置号/顺序仍严格按 item_idx 取任务码 */
        uint8_t color = s_fm.task.color[batch][s_fm.item_idx];
        uint8_t ring  = s_fm.task.pos[batch][s_fm.item_idx];
        uint8_t slot  = (s_fm.item_idx < 3u && s_fm.item_slot[s_fm.item_idx] >= 1u &&
                         s_fm.item_slot[s_fm.item_idx] <= 3u)
                            ? s_fm.item_slot[s_fm.item_idx] : (uint8_t)(s_fm.item_idx + 1u);
        if (st->kind == FSTEP_ROUGH_RETRIEVE && ring >= 1u && ring <= 3u &&
            s_fm.ring_src_slot[ring] >= 1u && s_fm.ring_src_slot[ring] <= 3u) {
            slot = s_fm.ring_src_slot[ring]; /* 取回放回原车槽，避免与已占槽冲突 */
        }
        uint8_t layer = 1u;
        if (st->kind == FSTEP_TEMP_PLACE && batch == 1u && s_fm.stack_batch2 != 0u) {
            layer = 2u;
            if (color >= 1u && color <= 6u && s_fm.color_temp_ring[color] != 0u) {
                ring = s_fm.color_temp_ring[color];
            }
        }
        /* 按实料台账跳过空槽 / 空环，绝不闭爪空夹或压槽内已有料 */
        if ((st->kind == FSTEP_ROUGH_PLACE || st->kind == FSTEP_TEMP_PLACE) &&
            (slot < 1u || slot > 3u || !s_fm.slot_has_item[slot - 1u])) {
            Dbg_Printf("[FM] skip empty slot=%u\r\n", (unsigned)slot);
            s_fm.item_prev_ok = false;
            fm_next_item();
            return;
        }
        if (st->kind == FSTEP_ROUGH_RETRIEVE &&
            (ring < 1u || ring > 3u || !s_fm.rough_ring_has_item[ring])) {
            Dbg_Printf("[FM] skip empty ring=%u\r\n", (unsigned)ring);
            s_fm.item_prev_ok = false;
            fm_next_item();
            return;
        }
        /* 到站先把车头锁到工位走廊标准角（偏 >1.5° 先原地微修） */
        if (s_fm.yaw_fix != 2u && !work_yaw_ready(st, now_ms)) { return; }

        /* ══ 2号圆环首对 + 站内位姿重锚 + 切环 ══
         * 1) 刚到粗加工/暂存工位时（!work_aligned && cur==2)，先直接对正2号环（不在黄岛旁盲目横移），
         *    对准后把底盘位姿重锚定到该站2号环真坐标；
         * 2) fast=本件免底盘对环（同站已对准过）。同站衔接件先起臂，等空爪回转开始并行直行切环；
         *    到站首件在 2 号环位做完 254 精对（253/254 目标环恒为 2）并锁存修正量之后，
         *    再持料切往目标环下放（shift_after，臂侧等切环停稳才下放）。 */
        const bool stack_mode = (st->kind == FSTEP_TEMP_PLACE) && (batch == 1u) && (s_fm.stack_batch2 != 0u);
        bool fast = (s_fm.align_once != 0u) && s_fm.work_aligned && !stack_mode;
        const bool ring2_first = !s_fm.work_aligned && (s_fm.align_once != 0u) &&
                                 (s_fm.work_cur_ring == 2u) && (s_fm.ring_shift_fail == 0u) &&
                                 (st->kind == FSTEP_ROUGH_PLACE || st->kind == FSTEP_TEMP_PLACE);
        const float shift_mm =
            (float)((int)ring - (int)s_fm.work_cur_ring) * s_fm.ring_pitch_mm;
        const bool shift_after = ring2_first && (shift_mm != 0.0f);
        const bool parallel = !shift_after && fast && (s_fm.item_idx > 0u) && s_fm.item_prev_ok &&
                              (shift_mm != 0.0f);
        if (!ring2_first && !parallel && shift_mm != 0.0f) {
            if (s_fm.ring_shift_fail < FIELD_RING_SHIFT_MAX_RETRY) {
                /* 工作区切环统一由底盘直行 (目标环-当前环)×环距 完成（伸缩锁 3600 不动） */
                FieldPose_t p;
                FieldNav_GetPose(&p);
                const float rad = p.yaw_deg * (3.14159265f / 180.0f);
                const float ex  = p.x_mm + shift_mm * cosf(rad);
                const float ey  = p.y_mm + shift_mm * sinf(rad);
                const FieldLeg_t leg = {
                    MOTION_ROUTE_STRAIGHT, shift_mm, 0.0f, 0.0f, FIELD_MOTION_MOVE_SPEED_MM_S
                };
                Dbg_Printf("[FM] ring %u->%u fwd=%ldmm\r\n",
                           (unsigned)s_fm.work_cur_ring, (unsigned)ring, (long)lroundf(shift_mm));
                if (FieldNav_StartFixedLegs(&leg, 1u, ex, ey, p.yaw_deg, now_ms)) {
                    s_fm.shift_ring       = ring;
                    s_fm.work_ring_moving = true;
                    s_fm.item_t0_ms       = now_ms;
                    return;
                }
                Dbg_Printf("[FM] ring shift rej\r\n");
                s_fm.ring_shift_fail++;
            } else {
                Dbg_Printf("[FM] ring shift cap -> unshifted\r\n");
            }
            s_fm.work_aligned = false;
            s_fm.item_prev_ok = false;
            Arm_FieldSetAlignLatched(false);
            fast = false;
        }

        const uint8_t align_ring = ring2_first ? 2u : ring;
        bool started = false;
        Arm_FieldSetAlignSkip(fast);   /* fast 件：臂侧跳过底盘对环；放置衔接件直接预转回槽 */
        Arm_FieldSetStackRingFirst(ring2_first || stack_mode);   /* 码垛三件均先对环再对同色料顶（每件重设） */
        Arm_FieldSetShiftAfterPlace(shift_after);  /* 精对完持料切环，切完停稳臂侧才下放（每件重设） */
        if (st->kind == FSTEP_ROUGH_PLACE || st->kind == FSTEP_TEMP_PLACE) {
            /* 下放前视觉确认优先序——紧邻空环 → 紧邻不同色已放料 → 远处空环 → 同色料按期望位置兜底 */
            const bool is_rough = (st->kind == FSTEP_ROUGH_PLACE);
            const uint8_t c1 = (ring == 2u) ? 1u : 2u;
            const uint8_t c2 = (ring == 2u) ? 3u : ((ring == 1u) ? 3u : 1u);
            const uint8_t *cols = is_rough ? s_fm.rough_ring_color : s_fm.temp_ring_color;
            const bool occ1 = is_rough ? s_fm.rough_ring_has_item[c1] : (s_fm.temp_ring_color[c1] != 0u);
            const bool occ2 = is_rough ? s_fm.rough_ring_has_item[c2] : (s_fm.temp_ring_color[c2] != 0u);
            const bool c2_near = (ring == 2u);
            bool chk_en = false, chk_mat = false;
            uint8_t chk_ring = 0u, chk_col = 0u;
            if (!occ1) {
                chk_en = true; chk_ring = c1;
            } else if (c2_near && !occ2) {
                chk_en = true; chk_ring = c2;
            } else if (cols[c1] >= 1u && cols[c1] <= 6u && cols[c1] != color) {
                chk_en = true; chk_ring = c1; chk_mat = true; chk_col = cols[c1];
            } else if (c2_near && cols[c2] >= 1u && cols[c2] <= 6u && cols[c2] != color) {
                chk_en = true; chk_ring = c2; chk_mat = true; chk_col = cols[c2];
            } else if (occ1 && cols[c1] >= 1u && cols[c1] <= 6u) {
                chk_en = true; chk_ring = c1; chk_mat = true; chk_col = cols[c1];
            } else if (c2_near && occ2 && cols[c2] >= 1u && cols[c2] <= 6u) {
                chk_en = true; chk_ring = c2; chk_mat = true; chk_col = cols[c2];
            } else if (!occ2) {
                chk_en = true; chk_ring = c2;
            } else if (cols[c2] >= 1u && cols[c2] <= 6u) {
                chk_en = true; chk_ring = c2; chk_mat = true; chk_col = cols[c2];
            }
            Arm_FieldSetPlaceCheck(chk_en, chk_ring, chk_mat, chk_col);
        } else {
            Arm_FieldSetPlaceCheck(false, 0u, false, 0u);
        }
        if (st->kind == FSTEP_ROUGH_PLACE) {
            Arm_BenchSeqSetTtColor(color);
            Arm_SeqSetPlaceStackColor(0u);
            started = Arm_SeqStartPlaceItem(slot, align_ring, 1u);
        } else if (st->kind == FSTEP_ROUGH_RETRIEVE) {
            /* 切环统一由上面的闭环直行完成 */
            Arm_SeqSetPlaceStackColor(0u);
            started = Arm_SeqStartRetrieveItem(ring, slot, color, 0.0f);
        } else { /* FSTEP_TEMP_PLACE */
            uint8_t stack_col = 0u;
            if (layer == 2u) {
                if (ring2_first) {
                    stack_col = s_fm.temp_ring_color[2];
                    if (stack_col == 0u && s_fm.task_valid) {
                        for (uint8_t k = 0u; k < 3u; k++) {
                            if (s_fm.task.pos[0][k] == 2u) { stack_col = s_fm.task.color[0][k]; break; }
                        }
                    }
                } else {
                    stack_col = color;
                }
            }
            Arm_BenchSeqSetTtColor(color);
            Arm_SeqSetPlaceStackColor(stack_col);
            started = Arm_SeqStartPlaceItem(slot, align_ring, layer);
        }

        if (!started) {
            poke_dm_feedback_if_stale(now_ms);
            if ((uint32_t)(now_ms - s_fm.item_t0_ms) > 5000u) {
                record_work_place_fail(st);
                begin_item_skip_or_recover(slot, "ARM_START", now_ms);
            }
            return;
        }
        s_fm.item_active       = true;
        s_fm.item_t0_ms        = now_ms;
        s_fm.align_target_ring = align_ring;
        s_fm.shift_after_place = shift_after;
        if (parallel || shift_after) {
            s_fm.shift_pending_mm = shift_mm;
            s_fm.shift_ring       = ring;
        } else if (st->kind == FSTEP_ROUGH_RETRIEVE && s_fm.ret_overlap != 0u && fast) {
            const uint8_t next_ring = find_next_retrieve_ring(batch, s_fm.item_idx);
            if (next_ring != 0u && next_ring != s_fm.work_cur_ring) {
                s_fm.shift_pending_mm =
                    (float)((int)next_ring - (int)s_fm.work_cur_ring) * s_fm.ring_pitch_mm;
                s_fm.shift_ring = next_ring;
            }
        }
        Dbg_Printf("[FM] work %s i=%u s=%u r=%u c=%u\r\n",
                   st->name, (unsigned)s_fm.item_idx, (unsigned)slot,
                   (unsigned)ring, (unsigned)color);
        return;
    }

    /* 并行切环：放置链 PRE_RETURN 或取回链 RETURN（升降均已释放）一开始就发底盘闭环直行，
     * 期间臂侧让出半双工 USART1 总线给四轮反馈，直行结束立即恢复。
     * 到站首件的持料切环在 254 收口修正被取走的那一拍发（fine_taken），切完臂侧才下放。 */
    if (s_fm.shift_pending_mm != 0.0f &&
        (s_fm.shift_after_place ? fine_taken
                                : (Arm_FieldPreReturnStarted() ||
                                   (st->kind == FSTEP_ROUGH_RETRIEVE && Arm_FieldReturnStarted())))) {
        FieldPose_t p;
        FieldNav_GetPose(&p);
        const float rad = p.yaw_deg * (3.14159265f / 180.0f);
        const float fwd = s_fm.shift_pending_mm;
        const FieldLeg_t leg = {
            MOTION_ROUTE_STRAIGHT, fwd, 0.0f, 0.0f, FIELD_MOTION_MOVE_SPEED_MM_S
        };
        Dbg_Printf("[FM] par ring %u->%u fwd=%ldmm\r\n",
                   (unsigned)s_fm.work_cur_ring, (unsigned)s_fm.shift_ring, (long)lroundf(fwd));
        s_fm.shift_pending_mm = 0.0f;
        if (FieldNav_StartFixedLegs(&leg, 1u, p.x_mm + fwd * cosf(rad),
                                    p.y_mm + fwd * sinf(rad), p.yaw_deg, now_ms)) {
            s_fm.work_par_shifting = true;
            Arm_FieldSetX42Quiet(true);
        } else {
            Dbg_Printf("[FM] par shift rej\r\n");
            if (s_fm.shift_after_place) { place_shift_fail(st, now_ms); return; }
            if (handle_par_shift_fail(st, now_ms, "par rej")) { return; }
        }
    }

    /* 松爪事件优先于序列DONE：物料一旦在环上松开爪子（物理已放置），即使随后CLEAR升臂超时，
       也不能当没放、更不能回槽回收。注意必须在调 Arm_BenchSeqAbort 之前读取锁存。 */
    const uint8_t place_released = Arm_SeqTakePlaceReleased() ? 1u : 0u;
    if (place_released) {
        Arm_SeqForceClearHolding();
    }

    if (!Arm_SeqItemBusy() || place_released) {
        if (Arm_SeqItemSucceeded() || place_released) {
            const uint8_t cur_slot  = (uint8_t)(s_fm.item_idx + 1u);
            const uint8_t actual_src_slot = (s_fm.item_idx < 3u && s_fm.item_slot[s_fm.item_idx] >= 1u &&
                                             s_fm.item_slot[s_fm.item_idx] <= 3u)
                                                ? s_fm.item_slot[s_fm.item_idx] : cur_slot;
            const uint8_t cur_color = (s_fm.item_idx < 3u) ? s_fm.task.color[batch][s_fm.item_idx] : 0u;
            uint8_t cur_ring        = (s_fm.item_idx < 3u) ? s_fm.task.pos[batch][s_fm.item_idx] : 0u;
            if (st->kind == FSTEP_TEMP_PLACE && batch == 1u && s_fm.stack_batch2 != 0u &&
                cur_color >= 1u && cur_color <= 6u && s_fm.color_temp_ring[cur_color] != 0u) {
                cur_ring = s_fm.color_temp_ring[cur_color];
            }
            s_fm.item_active = false;
            s_fm.item_t0_ms  = now_ms;
            s_fm.item_prev_ok = true;
            if (st->kind == FSTEP_ROUGH_PLACE) {
                if (actual_src_slot >= 1u && actual_src_slot <= 3u) {
                    s_fm.slot_has_item[actual_src_slot - 1u] = false;
                }
                if (cur_ring >= 1u && cur_ring <= 3u) {
                    s_fm.rough_ring_has_item[cur_ring] = true;
                    s_fm.ring_src_slot[cur_ring] = actual_src_slot;
                    if (cur_color >= 1u && cur_color <= 6u) { s_fm.rough_ring_color[cur_ring] = cur_color; }
                }
                DisplayStat_OnPlaceOk();
            } else if (st->kind == FSTEP_TEMP_PLACE) {
                if (actual_src_slot >= 1u && actual_src_slot <= 3u) {
                    s_fm.slot_has_item[actual_src_slot - 1u] = false;
                }
                if (batch == 0u && cur_ring >= 1u && cur_ring <= 3u && cur_color >= 1u && cur_color <= 6u) {
                    s_fm.temp_ring_color[cur_ring] = cur_color;
                }
                DisplayStat_OnPlaceOk();
            } else if (st->kind == FSTEP_ROUGH_RETRIEVE) {
                /* 只有完整入槽（非“放置松爪”误触发）才更新取回台账；取回链不经过 PLACE 相位故 place_released 不会误触发 */
                if (Arm_SeqItemSucceeded()) {
                    if (cur_ring >= 1u && cur_ring <= 3u) { s_fm.rough_ring_has_item[cur_ring] = false; }
                    if (actual_src_slot >= 1u && actual_src_slot <= 3u) {
                        s_fm.slot_has_item[actual_src_slot - 1u] = true;
                    }
                }
            }
            if (place_released && !Arm_SeqItemSucceeded()) {
                /* 松爪后清尾超时导致相位机停在非DONE（如IDLE），强制清干净状态供下一件启动 */
                Arm_BenchSeqAbort();
            }
            fm_next_item();
            return;
        }
        s_fm.item_prev_ok     = false;
        s_fm.shift_pending_mm = 0.0f;
        record_work_place_fail(st);
        begin_item_skip_or_recover((uint8_t)(s_fm.item_idx + 1u), "ARM_FAIL", now_ms);
        return;
    }

    /* 2号环对准收敛后锁定走廊航向，并把位姿重锚到2号环真坐标；
     * 标志先无条件读走——同站已对准时再收敛（如码垛料心段）不会留到下一工位被误当"已对准"。 */
    const bool align_ok = Arm_FieldTakeAlignOk();
    if (!s_fm.work_aligned && align_ok) {
        s_fm.work_aligned = true;
        FieldNav_LockCorridorYaw(work_std_yaw(st));
        if (s_fm.align_target_ring >= 1u && s_fm.align_target_ring <= 3u) {
            s_fm.work_cur_ring = s_fm.align_target_ring;
        }
        if (s_fm.work_cur_ring == 2u) {
            float rx = 0.0f, ry = 0.0f;
            work_station_r2_xy(st, &rx, &ry);
            FieldNav_ReanchorStation(rx, ry);
        }
    }

    if (!Arm_BenchSeqIsPostRelease() &&
        (uint32_t)(now_ms - s_fm.item_t0_ms) > FIELD_ARM_ITEM_TIMEOUT_MS) {
        Arm_BenchSeqAbort();
        record_work_place_fail(st);
        begin_item_skip_or_recover((uint8_t)(s_fm.item_idx + 1u), "ARM_TMO", now_ms);
    }
}

void FieldMission_Tick(uint32_t now_ms)
{
    poll_qr_background();
    FieldNav_Tick(now_ms);
    /* 底盘并行直行一结束就恢复臂侧 X42 收发（放总入口：臂被中止进回收时也要清） */
    if (FieldNav_State() != FNAV_RUNNING) { Arm_FieldSetX42Quiet(false); }

    if (s_fm.state == FM_WAIT) {
        (void)Motion_FieldEnsureImuRef();
        poke_dm_feedback_if_stale(now_ms);
        uint8_t side = 1u;
        if (FieldLink_TakeStart(&side)) {
            (void)FieldMission_StartAt(side, 0u);
        }
        return;
    }

    if (s_fm.state != FM_RUNNING) { return; }
    poke_dm_feedback_if_stale(now_ms);

    /* 3分钟运行时间预算：超过预算仍未回库时，优先保“回库2分+正确计数核对”，直接跳转回库流程 */
    if (s_fm.step_idx < (FIELD_SCRIPT_LEN - 1u) &&
        (uint32_t)(now_ms - s_fm.run_t0_ms) >= FIELD_RETURN_HOME_BUDGET_MS) {
        Dbg_Printf("[FM] time budget -> RETURN_HOME (elapsed %lums)\r\n",
                   (unsigned long)(now_ms - s_fm.run_t0_ms));
        Arm_BenchSeqAbort();
        if (Arm_BenchSeqIsHolding()) { (void)Arm_FieldEmergencyReleaseGrip(); Arm_SeqForceClearHolding(); }
        s_fm.item_active     = false;
        s_fm.item_recovering = false;
        s_fm.station_ok      = true;
        s_fm.work_cur_ring   = 2u;
        s_fm.work_ring_moving = false;
        s_fm.work_par_shifting = false;
        s_fm.work_aligned    = false;
        s_fm.step_idx        = FIELD_SCRIPT_LEN - 1u;
        s_fm.step_entered    = false;
        s_fm.step_t0_ms      = now_ms;
        return;
    }

    /* 断电/线路异常自保护：发车后若四轮均无反馈持续 >=8s，自动复位回 WAIT */
    if (s_fm.nav_started || s_fm.step_idx >= 1u) {
        bool any_alive = false;
        for (uint8_t i = 0u; i < 4u; i++) {
            const uint32_t age = Odom_WheelLastOkAgeMs(i, now_ms);
            if (age != ODOM_AGE_NEVER && age <= 1500u) {
                any_alive = true;
                break;
            }
        }
        if (any_alive) {
            s_fm.wheels_dead_t0_ms = 0u;
        } else if (Motion_GetOpState() == MOTION_OP_IN_FLIGHT) {
            if (s_fm.wheels_dead_t0_ms == 0u) {
                s_fm.wheels_dead_t0_ms = (now_ms != 0u) ? now_ms : 1u;
            }
        }
        if (s_fm.wheels_dead_t0_ms != 0u &&
            (FieldNav_State() == FNAV_RUNNING || Motion_GetOpState() == MOTION_OP_IN_FLIGHT) &&
            (uint32_t)(now_ms - s_fm.wheels_dead_t0_ms) >= FIELD_WHEELS_DEAD_RESET_MS) {
            Dbg_Printf("[FM] wheels dead >8s -> reset\r\n");
            FieldMission_Reset();
            return;
        }
    }

    if (FieldNav_IsOutOfBounds()) {
        Dbg_Printf("[FM] OOB halt -> reset\r\n");
        FieldMission_Reset();
        return;
    }

    if (s_fm.step_idx >= FIELD_SCRIPT_LEN) { s_fm.state = FM_DONE; return; }

    const FieldScriptStep_t *st = &s_script[s_fm.step_idx];
    switch (st->kind) {
    case FSTEP_BOOT_UNFOLD_SWEEP: tick_step_boot_unfold_sweep(now_ms); break;
    case FSTEP_GOTO_RAW_INIT:
    case FSTEP_GOTO_ROUGH:
    case FSTEP_GOTO_TEMP:
    case FSTEP_GOTO_RAW_NEXT:
    case FSTEP_RETURN_HOME:       tick_step_move(st, now_ms); break;
    case FSTEP_WAIT_QR:           tick_step_wait_qr(now_ms); break;
    case FSTEP_RAW_GRAB:          tick_step_raw_grab(st->batch, now_ms); break;
    case FSTEP_ROUGH_PLACE:
    case FSTEP_ROUGH_RETRIEVE:
    case FSTEP_TEMP_PLACE:        tick_step_work_arm(st, now_ms); break;
    default:                      fm_advance(now_ms); break;
    }
}

bool FieldMission_GetTaskCode(TaskCode_t *out)
{
    if (!s_fm.task_valid) { return false; }
    if (out != NULL) { *out = s_fm.task; }
    return true;
}

void FieldMission_GetUiFlags(bool *ready, bool *running, bool *unfolded, bool *fault)
{
    if (ready    != NULL) { *ready    = (s_fm.state == FM_WAIT) && Motion_FieldImuReady(); }
    if (running  != NULL) { *running  = (s_fm.state == FM_RUNNING || s_fm.state == FM_DONE); }
    if (unfolded != NULL) { *unfolded = s_fm.unfolded; }
    if (fault    != NULL) { *fault    = (s_fm.state == FM_FAULT); }
}

void FieldMission_GetRunInfo(uint8_t *run_state, uint8_t *step_idx, bool *ready_for_start)
{
    if (run_state       != NULL) { *run_state       = (uint8_t)s_fm.state; }
    if (step_idx        != NULL) { *step_idx        = s_fm.step_idx; }
    if (ready_for_start != NULL) { *ready_for_start = (s_fm.state == FM_WAIT) && Motion_FieldImuReady(); }
}

bool FieldMission_HandleVofaCmd(const char *cmd)
{
    if (cmd == NULL || cmd[0] != 'f' || cmd[1] != 'm' || cmd[2] != '=') {
        return false;
    }
    const char *arg = cmd + 3;

    if (strncmp(arg, "reset", 5) == 0) {
        FieldMission_Reset();
        return true;
    }
    if (strncmp(arg, "stat", 4) == 0) {
        FieldPose_t p;
        FieldNav_GetPose(&p);
        Dbg_Printf("[FM] st=%u step=%u/%u nav=%u\r\n",
                   (unsigned)s_fm.state, (unsigned)s_fm.step_idx, (unsigned)FIELD_SCRIPT_LEN,
                   (unsigned)FieldNav_GetUseLidar());
        Dbg_Printf("[FM] p=(%ld,%ld) y=%ld wp=%u/%u\r\n",
                   (long)p.x_mm, (long)p.y_mm, (long)p.yaw_deg,
                   (unsigned)FieldNav_WpIndex(), (unsigned)FieldNav_WpCount());
        Dbg_Printf("[FM] t=%ld wt=%ld ln=%ld ro=%ld\r\n",
                   (long)(s_fm.slot_trim_set ? s_fm.slot_trim_cdeg : FIELD_ARM_SLOT_TRIM_CDEG),
                   (long)(s_fm.work_trim_set ? s_fm.work_trim_cdeg : FIELD_ARM_WORK_TRIM_CDEG),
                   (long)s_fm.work_learn_cdeg,
                   (long)(s_fm.return_offset_set ? s_fm.return_offset_cdeg : FIELD_TT_RETURN_OFFSET_CDEG));
        int32_t adx = 0, ady = 0;
        Arm_FieldGetAim(&adx, &ady);
        Dbg_Printf("[FM] aim=%ld,%ld spd=%ld\r\n",
                   (long)adx, (long)ady, (long)FieldNav_Speed());
        Dbg_Printf("[FM] sw=%ld lspd=%u wmax=%ld\r\n",
                   (long)lroundf(s_fm.swing_speed_dps), (unsigned)Arm_FieldGetLiftSpeed(),
                   (long)lroundf(FieldNav_TurnWMax() * 100.0f));
        Dbg_Printf("[FM] once=%u rovlp=%u rp=%ld\r\n",
                   (unsigned)s_fm.align_once, (unsigned)s_fm.ret_overlap,
                   (long)lroundf(s_fm.ring_pitch_mm));
        Dbg_Printf("[FM] swp=%u ttq=%u al=%u\r\n",
                   (unsigned)s_fm.boot_sweep, (unsigned)s_fm.tt_quick,
                   (unsigned)(s_fm.work_aligned ? 1u : 0u));
        Dbg_Printf("[FM] turn kp=%ld kd=%ld (x0.001)\r\n",
                   (long)lroundf(FieldNav_TurnKp() * 1000.0f),
                   (long)lroundf(FieldNav_OmegaKd() * 1000.0f));
        return true;
    }
    if (strncmp(arg, "go", 2) == 0) {
        uint8_t side = (arg[2] == '2' || (arg[2] == ' ' && arg[3] == '2')) ? 2u : 1u;
        (void)FieldMission_StartAt(side, 0u);
        return true;
    }
    if (strncmp(arg, "step", 4) == 0) {
        const char *p = arg + 4;
        while (*p == ' ' || *p == ',') { p++; }
        unsigned idx = (unsigned)strtoul(p, NULL, 10);
        if (!FieldMission_StartAt(s_fm.side, (uint8_t)idx)) {
            Dbg_Printf("NAK fm=step (0..%u)\r\n", (unsigned)(FIELD_SCRIPT_LEN - 1u));
        }
        return true;
    }
    if (strncmp(arg, "nav", 3) == 0) {
        const char *p = arg + 3;
        while (*p == ' ' || *p == ',') { p++; }
        bool en = (*p == '1');
        FieldNav_SetUseLidar(en);
        Dbg_Printf("ACK fm=nav %u\r\n", (unsigned)en);
        return true;
    }
    if (strncmp(arg, "code", 4) == 0) {
        const char *p = arg + 4;
        while (*p == ' ' || *p == ',') { p++; }
        if (strncmp(p, "clear", 5) == 0) {
            s_fm.task_valid = false;
            s_fm.task_src   = TASK_SRC_NONE;
            QR_ClearCode();
            Dbg_Printf("ACK fm=code clear\r\n");
        } else if (set_task_code_str(p, TASK_SRC_MANUAL)) {
            Dbg_Printf("ACK fm=code %s (manual)\r\n", s_fm.task.raw);
        } else {
            Dbg_Printf("NAK fm=code (15 chars ddd+ddd+ddd+ddd | clear)\r\n");
        }
        return true;
    }
    if (strncmp(arg, "skipqr", 6) == 0) {
        const char *p = arg + 6;
        while (*p == ' ' || *p == ',') { p++; }
        s_fm.skip_qr = (*p == '1') ? 1u : 0u;
        Dbg_Printf("ACK fm=skipqr %u\r\n", (unsigned)s_fm.skip_qr);
        return true;
    }
    if (strncmp(arg, "batch", 5) == 0) {
        const char *p = arg + 5;
        while (*p == ' ' || *p == ',') { p++; }
        unsigned b = (unsigned)strtoul(p, NULL, 10);
        if (b == 1u || b == 2u) {
            s_fm.batch_count = (uint8_t)b;
            Dbg_Printf("ACK fm=batch %u\r\n", b);
        } else {
            Dbg_Printf("NAK fm=batch (1|2)\r\n");
        }
        return true;
    }
    if (strncmp(arg, "stack", 5) == 0) {
        const char *p = arg + 5;
        while (*p == ' ' || *p == ',') { p++; }
        s_fm.stack_batch2 = (*p == '1') ? 1u : 0u;
        Dbg_Printf("ACK fm=stack %u\r\n", (unsigned)s_fm.stack_batch2);
        return true;
    }
    if (strncmp(arg, "grip", 4) == 0) {
        const char *p = arg + 4;
        while (*p == ' ' || *p == ',') { p++; }
        unsigned us = (unsigned)strtoul(p, NULL, 10);
        if (us >= 500u && us <= 2500u && Servo_EnableUs((uint16_t)us)) {
            Dbg_Printf("ACK fm=grip=%u ccr=%lu cr1=%u ccer=%u\r\n",
                       us, (unsigned long)TIM4->CCR2,
                       (unsigned)(TIM4->CR1 & 1u),
                       (unsigned)((TIM4->CCER >> 4) & 1u));
        } else {
            Dbg_Printf("NAK fm=grip (500..2500, step gently)\r\n");
        }
        return true;
    }

    if (strncmp(arg, "gcal", 4) == 0) {
        /* 现场免重烧改夹爪两档：fm=gcal <观察位us>,<夹料us>（如 fm=gcal 1230,1580） */
        const char *p = arg + 4;
        while (*p == ' ' || *p == ',') { p++; }
        char *sep = NULL;
        unsigned slot_u = (unsigned)strtoul(p, &sep, 10);
        while (sep && (*sep == ' ' || *sep == ',')) { sep++; }
        unsigned grab_u = sep ? (unsigned)strtoul(sep, NULL, 10) : 0u;
        if (slot_u >= 500u && slot_u <= 2500u && grab_u >= 500u && grab_u <= 2500u) {
            s_fm.grip_slot_open_us = (uint16_t)slot_u;
            s_fm.grip_grab_us      = (uint16_t)grab_u;
            Arm_BenchSeqSetSlotOpen((uint16_t)slot_u);
            (void)Arm_BenchSeqSetGripGrab((int32_t)grab_u);
            Dbg_Printf("ACK fm=gcal slot=%u grab=%u\r\n", slot_u, grab_u);
        } else {
            Dbg_Printf("NAK fm=gcal (slot_us,grab_us 500..2500)\r\n");
        }
        return true;
    }

    if (strncmp(arg, "aim", 3) == 0) {
        /* fm=aim <dx>,<dy>：地面深度对准点（像素，各±200），对到夹爪实际所在点；无参回显当前值 */
        const char *p = arg + 3;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            int32_t adx = 0, ady = 0;
            Arm_FieldGetAim(&adx, &ady);
            Dbg_Printf("ACK fm=aim dx=%ld dy=%ld\r\n", (long)adx, (long)ady);
            return true;
        }
        char *end = NULL;
        long dx = strtol(p, &end, 10);
        bool ok = (end != p);
        while (ok && (*end == ' ' || *end == ',')) { end++; }
        char *q = end;
        long dy = ok ? strtol(q, &end, 10) : 0L;
        ok = ok && (end != q);
        while (ok && (*end == ' ' || *end == '\r' || *end == '\n')) { end++; }
        ok = ok && (*end == '\0') &&
             dx >= -200L && dx <= 200L && dy >= -200L && dy <= 200L;
        if (ok) {
            Arm_FieldSetAim((int32_t)dx, (int32_t)dy);
            Dbg_Printf("ACK fm=aim dx=%ld dy=%ld\r\n", dx, dy);
        } else {
            /* 非数字/缺一个数时拒绝，避免被当成 0 生效 */
            Dbg_Printf("NAK fm=aim (dx,dy px, each -200..200)\r\n");
        }
        return true;
    }
    if (strncmp(arg, "spd", 3) == 0) {
        /* fm=spd <mm/s>：导航直行速度现场可调（100..1000）；无参回显当前值 */
        const char *p = arg + 3;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            Dbg_Printf("ACK fm=spd %ld\r\n", (long)FieldNav_Speed());
            return true;
        }
        char *end = NULL;
        long v = strtol(p, &end, 10);
        if (end != p && FieldNav_SetSpeed((float)v)) {
            Dbg_Printf("ACK fm=spd %ld\r\n", v);
        } else {
            Dbg_Printf("NAK fm=spd (100..1000 mm/s)\r\n");
        }
        return true;
    }

    if (strncmp(arg, "sweep", 5) == 0) {
        /* fm=sweep <0|1>：出区是否做原地 +90/-90 补扫转向（默认 1 做；关之前先确认东走廊障碍已在图里） */
        const char *p = arg + 5;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            Dbg_Printf("ACK fm=sweep %u\r\n", (unsigned)s_fm.boot_sweep);
        } else if (*p == '0' || *p == '1') {
            s_fm.boot_sweep = (uint8_t)(*p - '0');
            Dbg_Printf("ACK fm=sweep %u\r\n", (unsigned)s_fm.boot_sweep);
        } else {
            Dbg_Printf("NAK fm=sweep (0|1)\r\n");
        }
        return true;
    }

    if (strncmp(arg, "sw", 2) == 0) {
        /* fm=sw <dps>：达妙塔吊回转速度，电机侧 °/s（物理角速度为一半），30..600；无参回显 */
        const char *p = arg + 2;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            Dbg_Printf("ACK fm=sw %ld dps\r\n", (long)lroundf(s_fm.swing_speed_dps));
            return true;
        }
        char *end = NULL;
        long v = strtol(p, &end, 10);
        if (end != p && v >= (long)FIELD_SWING_SPEED_MIN_DPS && v <= (long)FIELD_SWING_SPEED_MAX_DPS) {
            s_fm.swing_speed_dps = (float)v;
            Arm_BenchSeqSetSwingSpeed((float)v);
            Dbg_Printf("ACK fm=sw %ld dps\r\n", v);
        } else {
            Dbg_Printf("NAK fm=sw (30..600 dps motor side)\r\n");
        }
        return true;
    }

    if (strncmp(arg, "lspd", 4) == 0) {
        /* fm=lspd <rpm>：行程段升降速度 600..2800（默认 1800）；无参回显 */
        const char *p = arg + 4;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            Dbg_Printf("ACK fm=lspd %u rpm\r\n", (unsigned)Arm_FieldGetLiftSpeed());
            return true;
        }
        char *end = NULL;
        long v = strtol(p, &end, 10);
        if (end != p && v >= (long)FIELD_LIFT_SPEED_MIN_RPM && v <= (long)FIELD_LIFT_SPEED_MAX_RPM) {
            s_fm.lift_speed_rpm = (uint16_t)v;
            (void)Arm_FieldSetLiftSpeed((uint16_t)v);
            Dbg_Printf("ACK fm=lspd %ld rpm\r\n", v);
        } else {
            Dbg_Printf("NAK fm=lspd (600..2800 rpm)\r\n");
        }
        return true;
    }

    if (strncmp(arg, "wmax", 4) == 0) {
        /* fm=wmax <rad/s>：原地转向角速度上限 0.6..2.2（可带小数）；无参回显（单位 0.01） */
        const char *p = arg + 4;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            Dbg_Printf("ACK fm=wmax %ld (x0.01rad/s)\r\n", (long)lroundf(FieldNav_TurnWMax() * 100.0f));
            return true;
        }
        char *end = NULL;
        float v = strtof(p, &end);
        if (end != p && FieldNav_SetTurnWMax(v)) {
            Dbg_Printf("ACK fm=wmax %ld (x0.01rad/s)\r\n", (long)lroundf(v * 100.0f));
        } else {
            Dbg_Printf("NAK fm=wmax (0.6..2.2 rad/s)\r\n");
        }
        return true;
    }

    if (strncmp(arg, "once", 4) == 0) {
        /* fm=once <0|1>：1=一工位只对一次车+回转并行直行切环（默认）；0=退回逐件对位 */
        const char *p = arg + 4;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            Dbg_Printf("ACK fm=once %u\r\n", (unsigned)s_fm.align_once);
        } else if (*p == '0' || *p == '1') {
            s_fm.align_once = (uint8_t)(*p - '0');
            Dbg_Printf("ACK fm=once %u\r\n", (unsigned)s_fm.align_once);
        } else {
            Dbg_Printf("NAK fm=once (0|1)\r\n");
        }
        return true;
    }

    if (strncmp(arg, "rpitch", 6) == 0) {
        /* fm=rpitch <mm>：工作区直线切环间距 135..165（默认 150） */
        const char *p = arg + 6;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            Dbg_Printf("ACK fm=rpitch %ld mm\r\n", (long)lroundf(s_fm.ring_pitch_mm));
            return true;
        }
        char *end = NULL;
        long v = strtol(p, &end, 10);
        if (end != p && v >= 135L && v <= 165L) {
            s_fm.ring_pitch_mm = (float)v;
            Dbg_Printf("ACK fm=rpitch %ld mm\r\n", v);
        } else {
            Dbg_Printf("NAK fm=rpitch (135..165 mm)\r\n");
        }
        return true;
    }

    if (strncmp(arg, "ttq", 3) == 0) {
        /* fm=ttq <0|1>：转盘第 2/3 件回转中外伸+跳过观察直接预降（默认 1） */
        const char *p = arg + 3;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            Dbg_Printf("ACK fm=ttq %u\r\n", (unsigned)s_fm.tt_quick);
        } else if (*p == '0' || *p == '1') {
            s_fm.tt_quick = (uint8_t)(*p - '0');
            Arm_FieldSetTtQuick(s_fm.tt_quick != 0u);
            Dbg_Printf("ACK fm=ttq %u\r\n", (unsigned)s_fm.tt_quick);
        } else {
            Dbg_Printf("NAK fm=ttq (0|1)\r\n");
        }
        return true;
    }

    if (strncmp(arg, "trim", 4) == 0) {
        /* 三槽全体 θ 零点微调（取/放同源）：fm=trim <cdeg>（物理1°=200cdeg，±4000内；无参查询） */
        const char *p = arg + 4;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            int32_t cur = s_fm.slot_trim_set ? s_fm.slot_trim_cdeg : FIELD_ARM_SLOT_TRIM_CDEG;
            Dbg_Printf("ACK fm=trim=%ld cdeg\r\n", (long)cur);
        } else {
            char *end = NULL;
            long v = strtol(p, &end, 10);
            if (end != p && v >= -4000L && v <= 4000L) {
                s_fm.slot_trim_set  = true;
                s_fm.slot_trim_cdeg = (int32_t)v;
                Arm_BenchSeqTrimTheta((int32_t)v);
                Dbg_Printf("ACK fm=trim=%ld cdeg\r\n", v);
            } else {
                Dbg_Printf("NAK fm=trim (-4000..4000 cdeg, 1deg=200)\r\n");
            }
        }
        return true;
    }

    if (strncmp(arg, "wtrim", 5) == 0) {
        /* 工作区/转盘侧 90° 独立 θ 微调：fm=wtrim <cdeg>（±4000内，不连累槽侧 trim；无参查询）
         * 这里设/查基础设定值；臂侧实际用 设定值+本次发车首件学习值（learn，START 清零）。 */
        const char *p = arg + 5;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            int32_t cur = s_fm.work_trim_set ? s_fm.work_trim_cdeg : FIELD_ARM_WORK_TRIM_CDEG;
            Dbg_Printf("ACK fm=wtrim=%ld learn=%ld\r\n", (long)cur, (long)s_fm.work_learn_cdeg);
        } else {
            char *end = NULL;
            long v = strtol(p, &end, 10);
            if (end != p && v >= -4000L && v <= 4000L) {
                s_fm.work_trim_set  = true;
                s_fm.work_trim_cdeg = (int32_t)v;
                Arm_BenchSeqTrimWorkTheta(work_trim_total_cdeg());
                Dbg_Printf("ACK fm=wtrim=%ld cdeg\r\n", v);
            } else {
                Dbg_Printf("NAK fm=wtrim (-4000..4000 cdeg, 1deg=200)\r\n");
            }
        }
        return true;
    }

    if (strncmp(arg, "roff", 4) == 0) {
        /* 现场免重烧调回槽 θ 偏置：fm=roff <cdeg>（物理1°=电机200cdeg，±4000内；无参查询） */
        const char *p = arg + 4;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            int32_t cur = s_fm.return_offset_set ? s_fm.return_offset_cdeg : FIELD_TT_RETURN_OFFSET_CDEG;
            Dbg_Printf("ACK fm=roff=%ld cdeg\r\n", (long)cur);
        } else {
            char *end = NULL;
            long v = strtol(p, &end, 10);
            if (end != p && v >= -4000L && v <= 4000L && Arm_BenchSeqSetReturnOffset((int32_t)v)) {
                s_fm.return_offset_set  = true;
                s_fm.return_offset_cdeg = (int32_t)v;
                Dbg_Printf("ACK fm=roff=%ld cdeg\r\n", v);
            } else {
                Dbg_Printf("NAK fm=roff (-4000..4000 cdeg, 1deg=200)\r\n");
            }
        }
        return true;
    }

    if (strncmp(arg, "turn", 4) == 0) {
        /* fm=turn <kp>,<kd>：原地转向 Kp(0.02..0.15) 与陀螺阻尼 Kd(0..0.20)；无参回显 */
        const char *p = arg + 4;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            Dbg_Printf("ACK fm=turn kp=%ld kd=%ld (x0.001)\r\n",
                       (long)lroundf(FieldNav_TurnKp() * 1000.0f),
                       (long)lroundf(FieldNav_OmegaKd() * 1000.0f));
            return true;
        }
        char *end = NULL;
        float kp = strtof(p, &end);
        bool ok = (end != p);
        while (ok && (*end == ' ' || *end == ',')) { end++; }
        char *q = end;
        float kd = (ok && *q != '\0') ? strtof(q, &end) : FieldNav_OmegaKd();
        if (ok && *q != '\0') { ok = (end != q); }
        if (ok && FieldNav_SetTurnPd(kp, kd)) {
            Dbg_Printf("ACK fm=turn kp=%ld kd=%ld (x0.001)\r\n",
                       (long)lroundf(kp * 1000.0f), (long)lroundf(kd * 1000.0f));
        } else {
            Dbg_Printf("NAK fm=turn (kp 0.02..0.15, kd 0..0.2)\r\n");
        }
        return true;
    }

    if (strncmp(arg, "rovlp", 5) == 0) {
        /* fm=rovlp <0|1>：1=粗加工取回件间回槽并行直行切环（默认）；0=串行切环 */
        const char *p = arg + 5;
        while (*p == ' ' || *p == ',') { p++; }
        if (*p == '\0') {
            Dbg_Printf("ACK fm=rovlp %u\r\n", (unsigned)s_fm.ret_overlap);
        } else if (*p == '0' || *p == '1') {
            s_fm.ret_overlap = (uint8_t)(*p - '0');
            Dbg_Printf("ACK fm=rovlp %u\r\n", (unsigned)s_fm.ret_overlap);
        } else {
            Dbg_Printf("NAK fm=rovlp (0|1)\r\n");
        }
        return true;
    }

    Dbg_Printf("NAK fm (go/step/reset/stat/nav/code/skipqr/batch/stack/grip)\r\n");
    Dbg_Printf("NAK fm (aim/spd/wmax/turn/sw/lspd/once/rpitch/sweep/ttq/rovlp)\r\n");
    Dbg_Printf("NAK fm (gcal/trim/wtrim/roff)\r\n");
    return true;
}
