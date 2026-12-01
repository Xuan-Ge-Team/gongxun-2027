/**
 * @file motion.c
 * @brief 底盘运动控制：直行、横移、斜行、原地转、连续跟随的速度下发与逐拍状态机
 *
 * 本文件只保留 include 列表，其余代码按功能拆成同目录下的分块文件，按下面的顺序包含进来，
 * 合起来才是一个完整的编译单元（顺序不能调换）。想读哪一块，直接打开对应文件。
 */

#include "motion.h"
#include "motion_geom.h"
#include "motion_stop.h"
#include "motion_route.h"    /* 逐拍路线共享核（union 上下文/调度/owner 仲裁在 .c） */
#include "cmsis_os.h"
#include "chassis.h"
#include "chassis_still.h"   /* 完成证据门消费轮侧停稳合同的预发布判定 */
#include "odometry.h"
#include "hwt101.h"
#include "vofa_console.h"
#include "time_ms.h"
#include "dbg_print.h"
#include "x42.h"
#include "field_params.h"
#include <math.h>
#include <string.h>
#include "si_job_config.h"

#include "motion_core.inc"  /*  1. 基础：可调参数、航向修正、急停、轮反馈新鲜度门、操作代次、起步曲线 */
#include "motion_profile.inc"  /*  2. 限 jerk 的平移速度规划（候选）：状态、分段计划、终端收尾 */
#include "motion_still_bootprep.inc"  /*  3. 停稳判定、段首准备与 IMU 航向基准 */
#include "motion_send_stop.inc"  /*  4. 速度下发、停车时长预览、路线事务收尾 */
#include "motion_route_steps.inc"  /*  5. 路线段公共步：准备、里程计基准、停车事务、软停、排空 */
#include "motion_straight_lateral.inc"  /*  6. 直行与横移的逐拍路线步 */
#include "motion_move.inc"  /*  7. 斜行 MOVE 的逐拍内核与非阻塞本地入口 */
#include "motion_turn.inc"  /*  8. 直行旋转与原地转的逐拍路线步、路线类型调度 */
#include "motion_entry_follow.inc"  /*  9. 五个对外动作入口与跟随事务（Follow） */
#include "motion_local_follow.inc"  /* 10. 连续速度跟随（LocalFollow）与轨迹速度换算 */
#include "motion_init_knobs.inc"  /* 11. 轨迹接口、参数读写、初始化与序列复位 */
