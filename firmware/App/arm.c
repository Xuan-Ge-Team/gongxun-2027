/**
 * @file arm.c
 * @brief 塔吊控制：冷启动停在 WAIT，显式 START 后由启动展开引擎展开，再由取放相位机执行取放
 *
 * 本文件只保留 include 列表，其余代码按功能拆成同目录下的分块文件，按下面的顺序包含进来，
 * 合起来才是一个完整的编译单元（顺序不能调换）。想读哪一块，直接打开对应文件：
 *
 * 上电与启动展开   arm_core.inc → arm03_request.inc → arm03_evidence.inc → arm03_stop_jog.inc → arm03_runtime.inc
 * 一次取放怎么走   arm_seq_params.inc → arm_seq_common.inc → arm_seq_enter.inc → arm_seq_tick.inc
 * 视觉与对位       arm_seq_vision.inc → arm_place_check.inc → arm_tt_leg.inc → arm_ring_align.inc
 * 任务层入口       arm_field_switches.inc → arm_seq_field_entry.inc
 */

#include "arm.h"
#include "arm_feedback_source.h"
#include "mission.h"      /* Mission_GetState（相位门） */
#include "x42.h"          /* #5/#6 回零/定位/读速/读位置（MotorBus USART1） */
#include "dm4310.h"       /* θ 回转（CAN1） */
#include "servo.h"        /* 夹爪（TIM4_CH2） */
#include "dbg_print.h"
#include "stm32f4xx_hal.h"   /* HAL_GetTick */
#include "jetson_link_uart.h"   /* 视觉闭环：VISION_REQUEST 发送 + 最近结果快照 */
#include "motion.h"             /* 整车对环：底盘前后/左右修正（Motion_Move 原语） */
#include "odometry.h"           /* 取回并行：真实Odom位移判距（非命令速度时间账） */
#include "field_params.h"       /* 统一现场参数表（驻停窗/细窗/夹爪时间） */
#include "field_link.h"         /*  直接读取实测环距 ring_pitch_px */
#include "cmsis_os2.h"          /* osDelay(10)：与 chassis.c 同款官方防粘包帧间隔 */
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>      /* memset（DBG-03 请求/快照按值清零，不裸传结构体到线上） */

#include "arm_core.inc"  /*  1. 基础：常量、反馈读取、初始化与任务循环、到位判定、标定表、急停 */
#include "arm03_request.inc"  /*  2. 启动展开引擎（上）：请求、配置与对外接口 */
#include "arm03_evidence.inc"  /*  3. 启动展开引擎（中）：反馈取证、轴目标下发、回转零点保存 */
#include "arm_seq_params.inc"  /*  4. 取放参数表、相位枚举、状态结构 */
#include "arm_field_switches.inc"  /*  5. 现场开关：任务层与臂层之间传递的开关和参数 */
#include "arm_seq_common.inc"  /*  6. 取放公共函数：帧锚定、轴下发、互锁闸门、夹爪、日志 */
#include "arm_seq_enter.inc"  /*  7. 相位入口：进入每个相位时做什么 */
#include "arm_seq_vision.inc"  /*  8. 视觉伺服：请求回帧、停稳判定、对中 */
#include "arm_place_check.inc"  /*  9. 放前复核与底盘过冲阻尼 */
#include "arm_tt_leg.inc"  /* 10. 转盘取料：观察、对位、跟随 */
#include "arm_ring_align.inc"  /* 11. 整车对环与三环参考 */
#include "arm_retrieve_overlap.inc"  /* 12. 到位判定与取回并行移车 */
#include "arm_seq_tick.inc"  /* 13. 取放主循环：每个相位每一拍做什么 */
#include "arm_seq_start.inc"  /* 14. 启动入口：启动一次取放、码垛、回槽 */
#include "arm_seq_field_entry.inc"  /* 15. 现场任务入口、回槽收尾与调试参数 */
#include "arm03_stop_jog.inc"  /* 16. 启动展开引擎（下）：停机保持与单轴点动 */
#include "arm03_runtime.inc"  /* 17. 启动展开引擎（末）：就绪评估、展开流程、机械原语、主循环 */

#if defined(GC1_HOST_SIM) && GC1_HOST_SIM
/* 主机仿真专用：直达最低下发口，验证越界目标在编码/发送前被拒绝。 */
bool Arm_HostSimSendAxis(uint8_t idx, int32_t target_pulse)
{
    return arm03_send_lift_tele_va(idx, target_pulse, 0u, 0u);
}
#endif
