/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "time_ms.h"
#include <string.h>   /* strlen */
#include "log.h"
#include "iwdg.h"      /* hiwdg、HAL_IWDG_Refresh */
#include "reset_diag.h" /* [RST] 开机复位原因自报 + [OVF] 栈溢出钩子 */
#include "status.h"    /* STATUS_ERR_TIMEOUT 等统一错误码 */
#include "x42.h"
#include "motorbus.h"
#include "chassis.h"
#include "odometry.h"
#include "hwt101.h"
#include "motion.h"
#include "mission.h"
#include "mission06.h"   /* 内容整体门控于 GC1_MISSION06，默认构建空包含 */
#if defined(GC1_MISSION06) && GC1_MISSION06
#include "mission_fixed_routes.h"
#endif
#if (defined(GC1_MISSION05) && GC1_MISSION05) || (defined(GC1_MISSION06) && GC1_MISSION06)
#include "mission_start_owner.h"
#endif
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
#include "field_mission.h"
#include "field_nav.h"
#include "field_link.h"
#include "field_params.h"
#include "time_ms.h"
#endif
#include "vofa_console.h"
#include "dbg_print.h"
#include "qr_scanner.h"
#include "jetson_link_uart.h"
#include "servo.h"     /* 塔吊 S20F 夹爪舵机 */
#include "dm4310.h"    /* 塔吊 DM4310 CAN θ回转 */
#include "arm.h"       /* 塔吊跟踪引擎 */
#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM
#include "arm03_start_gate.h"
#include "arm03_control_ready.h"
#if defined(GC1_CONTROL_EPOCH_FLASH) && GC1_CONTROL_EPOCH_FLASH
#include "control_epoch.h"
#endif
#if GC1_WITH_SINGLE_ITEM
#include "si_runtime_factory.h"   /* 单件运行时唯一装配点 */
#endif
#endif
#include "display_stat.h" /* 显示统计计数 */
#if defined(GC1_S1E_BENCH_CANDIDATE)
#include "s1e_bench_candidate.h" /* 台架 A/B 候选启用（默认构建不含本段/本文件） */
#endif

#if GC1_WITH_SINGLE_ITEM
#include "si_runtime.h"
#include "si_job_config.h"   /* DBG04 台架单件配置 Select 入口 */
#include "si_link.h"
#endif

#include "nav_route_owner.h"   /* NAV owner 装配（Tick 在 X42Task GC1_NAV 门内） */
#include "follow_time_owner.h" /* 时交 owner 服务控制会话与通信准备链，不设 NAV 门 */
#if defined(GC1_NAV) && GC1_NAV
#include "nav_pose_source.h"     /* 真实位姿源（唯一采样 owner 每拍 Tick） */
#include "mission_nav_routes.h"
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* 动作模式：0=返航序列骨架（直行→掉头→回程→回正）/ 1=单段转弯调试（标定用） */
#define G5_TEST_MODE         0
#if GC1_WITH_SINGLE_ITEM && G5_TEST_MODE
#error "Single-item owner and G5 motion loop are mutually exclusive"
#endif

/* 返航序列参数已迁入 App/mission.c（MISSION_DIST_MM / MISSION_VEL_MM_S） */

/* 闭环参数已随实现移入 App/motion.c（YAW_KP_DEG / TURN_LEAD_DEG 等封版值） */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* 心跳号：HeartbeatTask 写，SafetyTask 只读；volatile 防编译器缓存 */
volatile uint32_t g_heartbeat_count = 0;

/* Definitions for QrPollTask (QR 原始回显) */
osThreadId_t QrPollTaskHandle;
const osThreadAttr_t QrPollTask_attributes = {
  .name = "QrPollTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for JetsonLinkTask (USART3 Jetson V1.5 链路 RX 消费)
   DBG-03/SINGLE_ITEM/FIELD_LIGHT 构建下调用链含控制提交与诊断打印，栈需 384 词（1536B）；
   常规构建保持 256 词（1024B）。 */
#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
#define JETSONLINK_TASK_STACK_WORDS 384
#else
#define JETSONLINK_TASK_STACK_WORDS 256
#endif
osThreadId_t JetsonLinkTaskHandle;
const osThreadAttr_t JetsonLinkTask_attributes = {
  .name = "JetsonLinkTask",
  .stack_size = JETSONLINK_TASK_STACK_WORDS * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ArmTask (塔吊跟踪引擎；栈放大因含 %f 打印) */
osThreadId_t ArmTaskHandle;
const osThreadAttr_t ArmTask_attributes = {
  .name = "ArmTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE END Variables */
/* Definitions for HeartbeatTask */
osThreadId_t HeartbeatTaskHandle;
const osThreadAttr_t HeartbeatTask_attributes = {
  .name = "HeartbeatTask",
  /* 需承载 Dbg_Printf 96B 行缓冲与 vsnprintf 调用链，栈大小 256 词（1024B）。
     本行属 CubeMX 生成区：GC_1.ioc 的 FREERTOS.Tasks01 须保持同步为 256。 */
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for SafetyTask */
osThreadId_t SafetyTaskHandle;
const osThreadAttr_t SafetyTask_attributes = {
  .name = "SafetyTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for X42Task */
osThreadId_t X42TaskHandle;
const osThreadAttr_t X42Task_attributes = {
  .name = "X42Task",
  /* 本任务承载 VOFA 控制台（含浮点打印）以及单件/目录装配深链（Assemble/BindCatalog），
     栈大小设为 1024 词（4096B）以覆盖两者峰值并留裕度。修改时需同步 GC_1.ioc。 */
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
#if defined(GC1_NAV) && GC1_NAV
#include <mission_nav_config.inc>

static bool nav_anchor_provider(uint16_t profile_id, int32_t *x, int32_t *y, int32_t *yaw)
{
  for (size_t i = 0u; i < s_nav_anchor_count; ++i)
  {
    if (s_nav_anchors[i].id == profile_id)
    {
      *x = s_nav_anchors[i].x;
      *y = s_nav_anchors[i].y;
      *yaw = s_nav_anchors[i].yaw;
      return true;
    }
  }
  return false;
}

bool MissionNav_ReanchorAt(uint16_t anchor_id, uint32_t now_ms)
{
  Nav08Snapshot_t nav;
  Arm03Snapshot_t arm;
  int32_t x, y, yaw;
#if defined(GC1_MISSION06) && GC1_MISSION06
  Mission06Snapshot_t mission;
  if (!Mission06_GetSnapshot(&mission) || mission.phase != MISSION06_WAIT ||
      !MissionStartOwner_Ready())
  {
    return false;
  }
#endif
  /* 外部确认车位于物理锚点后，此处仅核查静止并登记，落位仍等下一合格采样批。 */
  if (!NavRoute_GetSnapshot(&nav) || nav.phase != NAV08_IDLE ||
      !Arm03_GetSnapshot(&arm) || (arm.state != ARM03_WAIT && arm.state != ARM03_READY) ||
      arm.stop_pending || arm.theta_hold_pending ||
      Motion_RouteOwnerActive() || Motion_GetOpState() == MOTION_OP_IN_FLIGHT ||
      !SiRuntimeFactory_NavPoseStopped(now_ms) || !nav_anchor_provider(anchor_id, &x, &y, &yaw))
  {
    return false;
  }
  return NavPoseSource_Reanchor(anchor_id, now_ms);
}
#endif


static void X42Test_Print(const char *tag, uint8_t addr, MotorBusStatus_t st);
void QrPollTaskEntry(void *argument);   /* CubeMX Generate 会冲掉生成区声明，固定补在 USER CODE 区 */
void JetsonLinkTaskEntry(void *argument);
void ArmTaskEntry(void *argument);

/* USER CODE END FunctionPrototypes */

void HeartbeatTaskEntry(void *argument);
void SafetyTaskEntry(void *argument);
#if defined(GC1_DBG04_MODE) && GC1_DBG04_MODE == 1 && \
    (!defined(GC1_MISSION05) || !GC1_MISSION05) && \
    (!defined(GC1_MISSION06) || !GC1_MISSION06) && \
    (!defined(GC1_NAV) || !GC1_NAV) && !GC1_ARM_POSE_SAMPLING && \
    (!defined(COMPETITION_BUILD) || !COMPETITION_BUILD) && GC1_WITH_SINGLE_ITEM
static void bench_try_submit_job(void);
#endif
void X42TestTaskEntry(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  Log_Init();
  Dbg_Init();          /* USART6 打印互斥：须早于任何可能打印的 Init */
  ResetDiag_OnBoot();  /* 开机第一行自报 RCC_CSR 并清 RMVF：复位原因不再需要人抢在复位窗口里读调试器 */
  MotorBus_Init();
  QR_Init();
#if GC1_WITH_TOWER_ARM
  Servo_Init();   /* 塔吊 S20F 夹爪舵机（TIM4 CH2 PD13，复用 CubeMX htim4；PD12 释放） */
  DM_Init();      /* 塔吊 DM4310 CAN1 θ回转：复用 CubeMX hcan1，补全通滤波+Start */
  Arm_Init();     /* 塔吊跟踪引擎：进 HOMING，#5/#6 碰撞回零由 ArmTask 推进 */
#else
  /* GC1_WITH_TOWER_ARM=0 时跳过塔吊驱动初始化，并在开机日志显式输出状态；
     调度器启动前 Dbg_Printf 跳过互斥直接阻塞发送，单次打印安全。 */
  Dbg_Printf("[BOOT] tower arm: DISABLED (base-only build)\r\n");
#endif
  JetLink_Init();   /* 武装 USART3 RX IT（Jetson V1.5 链路：PB10/PB11 115200 8N1） */
#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM
  {
    const Arm03EvidenceOps_t ops = { .read_control_ready = Arm03Control_ReadReady };
    (void)Arm03_BindEvidence(&ops);
    /* Position/stationary/swept callbacks remain unbound until measured datum
     * and geometry are available. Control readiness alone permits no action. */
  }
#endif
#if defined(GC1_CONTROL_EPOCH_FLASH) && GC1_CONTROL_EPOCH_FLASH
  /* Boot only, before task creation/control offers. No erase, no motor I/O.
   * Header absent/corrupt/full/write failure leaves control epoch unbound. */
  {
    uint64_t epoch = 0u;
    if (ControlEpochFlash_AllocateOnce(&epoch)) {
      (void)JetLink_BindControlEpochUart(epoch);
    }
  }
#endif
  DisplayStat_Init(); /* 显示统计计数清零 */
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of HeartbeatTask */
  HeartbeatTaskHandle = osThreadNew(HeartbeatTaskEntry, NULL, &HeartbeatTask_attributes);

  /* creation of SafetyTask */
  SafetyTaskHandle = osThreadNew(SafetyTaskEntry, NULL, &SafetyTask_attributes);

  /* creation of X42Task */
  X42TaskHandle = osThreadNew(X42TestTaskEntry, NULL, &X42Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  QrPollTaskHandle = osThreadNew(QrPollTaskEntry, NULL, &QrPollTask_attributes);
  JetsonLinkTaskHandle = osThreadNew(JetsonLinkTaskEntry, NULL, &JetsonLinkTask_attributes);
  /* 塔吊跟踪引擎任务 */
#if GC1_WITH_TOWER_ARM && (GC1_DBG03_MODE == 0) && !GC1_WITH_SINGLE_ITEM && !GC1_FIELD_LIGHT
  ArmTaskHandle = osThreadNew(ArmTaskEntry, NULL, &ArmTask_attributes);
#elif GC1_WITH_TOWER_ARM
  /* 不创建独立 ArmTask：由 X42Task 作为 RS485/DM 反馈/夹爪输出的唯一所有者，
     在其周期循环内调用 Arm_Task()；句柄显式置空并与下方创建校验保持一致。 */
  ArmTaskHandle = NULL;
#else
  /* 本构建不含独立 ArmTask，显式置 NULL 便于调试器观察；创建校验由下方 #if 门控。 */
  ArmTaskHandle = NULL;
#endif
  /* 启动入口为 SCREEN（Jetson UI 0x30）。
     任务创建校验：任一任务创建失败即进 Error_Handler 停机；置于 USER CODE 区防 CubeMX 覆盖。 */
  if (HeartbeatTaskHandle == NULL || SafetyTaskHandle == NULL ||
      X42TaskHandle == NULL || QrPollTaskHandle == NULL ||
      JetsonLinkTaskHandle == NULL
#if GC1_WITH_TOWER_ARM && (GC1_DBG03_MODE == 0) && !GC1_WITH_SINGLE_ITEM && !GC1_FIELD_LIGHT
      || ArmTaskHandle == NULL
#endif
      ) { Error_Handler(); }
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_HeartbeatTaskEntry */
/**
  * @brief  Function implementing the HeartbeatTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_HeartbeatTaskEntry */
void HeartbeatTaskEntry(void *argument)
{
  /* USER CODE BEGIN HeartbeatTaskEntry */
  /* Infinite loop */
  uint32_t last_blink_ms = 0;
  for(;;)
  {
    g_heartbeat_count++;   /* 循环首递增：首次心跳在任务启动即生效，
                              避免 SafetyTask 前两轮看不到增长而错过喂狗窗口 */
#ifndef COMPETITION_BUILD
    /* 活性行（每 5 轮约 3s 输出一次）：心跳计数 + 各任务栈高水位（单位=字，×4 为字节余量）
       + 最近控制台命令 + 开机复位原因快照。 */
    if ((g_heartbeat_count % 5u) == 0u) {
        /* rst= 本轮开机 CSR 快照：串口晚于开机横幅接入时仍可读取本轮复位原因。 */
        Dbg_Printf("[HB] n=%u stk HB=%u SF=%u X42=%u QP=%u JL=%u last=%s rst=0x%08lX\r\n",
                   (unsigned)g_heartbeat_count,
                   (unsigned)uxTaskGetStackHighWaterMark(HeartbeatTaskHandle),
                   (unsigned)uxTaskGetStackHighWaterMark(SafetyTaskHandle),
                   (unsigned)uxTaskGetStackHighWaterMark(X42TaskHandle),
                   (unsigned)uxTaskGetStackHighWaterMark(QrPollTaskHandle),
                   (unsigned)uxTaskGetStackHighWaterMark(JetsonLinkTaskHandle),
                   ResetDiag_LastCmd(),
                   (unsigned long)ResetDiag_BootCsr());
    }
#endif
    /* 心跳仅记日志 + 递增心跳号（诊断输出走串口文本，不占用 LED） */
    Log_Write(MOD_HEARTBEAT, LOG_LVL_INFO, EVT_HEARTBEAT, BSP_Time_GetMs());
    while (BSP_Time_ElapsedMs(last_blink_ms) < 300) { osDelay(1); }
    last_blink_ms = BSP_Time_GetMs();

    while (BSP_Time_ElapsedMs(last_blink_ms) < 300) { osDelay(1); }
    last_blink_ms = BSP_Time_GetMs();
  }
  /* USER CODE END HeartbeatTaskEntry */
}

/* USER CODE BEGIN Header_SafetyTaskEntry */
/**
* @brief Function implementing the SafetyTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_SafetyTaskEntry */
void SafetyTaskEntry(void *argument)
{
  /* USER CODE BEGIN SafetyTaskEntry */
    /* Infinite loop */
  uint32_t last_count = 0xFFFFFFFF;  /* 首轮即判为变化：避免 SafetyTask 先于首轮心跳运行时误报 FAULT */
  uint8_t fault_latched = 0;
  HAL_IWDG_Refresh(&hiwdg);   /* 启动先喂一次：覆盖 MX_IWDG_Init 到首次判定之间的窗口 */
  for(;;)
  {
    /* 关键任务健康判定：心跳号增长才喂狗；不增长则停喂 → IWDG 约 2s 后复位。
       心跳周期 ≈600ms + 轮询相位差 250ms → 最坏喂狗间隔 ≈850ms，对 Reload=1000（≈2s，LSI 32kHz）留 >2 倍余量。
       故障仅边沿触发记一次日志（避免刷屏） */
    if (g_heartbeat_count != last_count) {
      last_count = g_heartbeat_count;
      fault_latched = 0;
      HAL_IWDG_Refresh(&hiwdg);                 /* 喂狗 */
    }
    else if (!fault_latched) {
      fault_latched = 1;
      Log_Write(MOD_SAFETY, LOG_LVL_FAULT, EVT_ERROR, STATUS_ERR_TIMEOUT);
    }

    /* 栈余量观测：最小剩余栈字节数（越低越危险，0 = 溢出过） */
    uint32_t hb_stack = (uint32_t)uxTaskGetStackHighWaterMark(HeartbeatTaskHandle);
    uint32_t sf_stack = (uint32_t)uxTaskGetStackHighWaterMark(SafetyTaskHandle);
    uint32_t x42_stack = (uint32_t)uxTaskGetStackHighWaterMark(X42TaskHandle);
    (void)hb_stack; (void)sf_stack; (void)x42_stack;   /* 栈余量观测，非比赛构建写日志 */
        #ifdef COMPETITION_BUILD
        /* 比赛构建：不记录调试观测，减少运行开销 */
        #else
          Log_Write(MOD_SAFETY, LOG_LVL_INFO, EVT_HEARTBEAT, hb_stack);
          Log_Write(MOD_SAFETY, LOG_LVL_INFO, EVT_HEARTBEAT, x42_stack);
        #endif

    osDelay(250);                         /* SafetyTask 周期 250ms（配合 IWDG Reload=1000 → ≈2s 超时） */
  }
  /* USER CODE END SafetyTaskEntry */
}

/* USER CODE BEGIN Header_X42TestTaskEntry */
/**
* @brief Function implementing the X42Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_X42TestTaskEntry */
void X42TestTaskEntry(void *argument)
{
  /* USER CODE BEGIN X42TestTaskEntry */
  /* Mission 状态机任务：闭环细节内聚在 App/motion.c，流程编排内聚在 App/mission.c，
     本任务体只做初始化与任务体委托（输出走 USART6 PC6 调试打印） */

  /* 上电/复位后先显式停车两次：X42 为速度模式闭环步进，MCU 复位不会复位驱动板，
     驱动板会维持最后一条速度指令。第一次覆盖看门狗复位（驱动已就绪），osDelay(500) 后
     第二次覆盖冷上电（等待驱动完成闭环初始化）。必须在电机总线唯一所有者任务内且在
     任何发车流程之前执行；Chassis_Stop() 含 osDelay，不能移入调度器启动前的初始化函数。 */
  MotorBusStatus_t boot_stop_first_st = Chassis_Stop();   /* 第一次 best-effort（仅诊断） */

  osDelay(500);                        /* 上电等闭环初始化（官方例程 500ms） */
  MotorBusStatus_t boot_stop_st = Chassis_Stop();  /* 冷上电路径的第二次停车（理由见上） */
  const uint32_t boot_stop_done_ms = HAL_GetTick(); /* 第二次真实停车完成时刻 */
  Dbg_Printf("[BOOT] chassis stop x2: st=%d/%d\r\n",
             (int)boot_stop_first_st, (int)boot_stop_st);
  Motion_Init();                       /* 启动 HWT101 IT 接收 */
  /* 冷启动停止准备事务：Motion_Init 后为两次停车分配同一代次，由 owner 周期推进
   * 参考批→观察窗→评估批→PreComplete→首次 IMU 归零锁定→发布 OK 代次。
   * NavPoseSource 首锚仅消费已发布 OK 代次后的事实。 */
  Motion_BootPrepBegin(boot_stop_first_st, boot_stop_st, boot_stop_done_ms);
#if defined(GC1_S1E_BENCH_CANDIDATE)
  /* 台架 A/B 候选启用（仅 GC1_S1E_BENCH_CANDIDATE=1 构建编译）：
     参数唯一来源为 App/s1e_bench_candidate_config.h，不提供控制台开关以防误开或忘关；
     被拒时保持原配置并打印短诊断。 */
  if (S1E_BenchCandidateApply() == 0u)
  {
    Dbg_Printf("PF bench REJECT\r\n");
  }
#endif
  VofaConsole_Init();                  /* 启动 VOFA+ 调参控制台（USART6 RX） */

#if defined(GC1_NAV) && GC1_NAV
  /* NAV 生产装配接线：绑定唯一 UART 发送者、上行 0x44/0x46/0x47 组帧器、
     真实位姿源、时交 map_id 只读接口与停稳/证据回调；配置未填时 Assemble 返回失败、owner 保持惰性。 */
  (void)NavRouteOwner_SetTransport(JetLink_SendNavRequestFrame);
  (void)NavRouteOwner_SetUplink(JetLink_SendNavPoseFrame, JetLink_SendNavAckFrame,
                                JetLink_SendNavStateFrame);
  (void)NavRouteOwner_BindPoseFeed(NavPoseSource_Get, FollowTimeOwner_MapId);
  NavRouteOwner_BindPreparedKey(MissionStartOwner_PreparedKey);  /* IDLE 态首图 0x46 使用准备键 */
  (void)NavRouteOwner_BindEvidence(NavRouteOwner_ProductionEvidence());
  (void)NavRouteOwner_BindStill(SiRuntimeFactory_NavStill);
  (void)NavPoseSource_BindSeams(&(NavPoseSourceSeams_t){
      .stopped = SiRuntimeFactory_NavPoseStopped, .anchor_provider = nav_anchor_provider});
  const bool nav_pose_configured = NavPoseSource_Configure(&s_nav_pose_cfg);
  if (!nav_pose_configured)
  {
    Dbg_Printf("[NAV] pose source pending measured cfg\r\n");
  }
  FollowTimeOwner_Request();   /* NAV 准备态请求时基（limits 未配置时惰性） */
#if defined(GC1_MISSION06) && GC1_MISSION06
  /* NAV owner 装配要先读取 MotionRoute 限幅；任务工厂稍后绑定用途表。 */
  const MotionRouteConfig_t *nav_limits = MissionNav_RouteConfig();
  if (nav_limits == NULL || !MissionShared_RouteConfigBind(nav_limits) ||
      !NavRouteOwner_Assemble(&s_nav_prod_cfg))
#else
  if (!NavRouteOwner_Assemble(&s_nav_prod_cfg))
#endif
  {
    Dbg_Printf("[NAV] assemble pending measured cfg (owner idle)\r\n");
  }
#endif

#if !GC1_WITH_SINGLE_ITEM
  /* 进入运动分支前推进 BootPrep 事务至终态，确保首次运动具备有效 IMU 参考；
   * 未成功前不进入运动，失败则由运动原语按 MR_IMU_WAIT 拒绝（fail-closed）。 */
  {
    for (uint32_t guard = 0u; guard < 2000u; guard++) {
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
      Motion_BootPrepTick(BSP_Time_GetMs()); /* 与 s_bootprep.t0/Odom_Capture 同 SysTick 时基，防 1ms 倒挂误报 fail */
#else
      Motion_BootPrepTick(HAL_GetTick());
#endif
      if (Motion_BootPrepState() != MOTION_BOOTPREP_IN_FLIGHT) { break; }
      osDelay(10);
    }
  }
#endif

#if G5_TEST_MODE
  /* 标定调试：原地转循环（IMU 闭环 + 滞后预扣），目标角由 VOFA+ 命令 t= 运行时改 */
  for (;;)
  {
    (void)Motion_Turn(Motion_GetTurnDeg());
    VofaConsole_Process();
    osDelay(3000);
  }
#elif GC1_ARM_POSE_SAMPLING
  /* 工作位采样复用03点动和生产坐标源；不等待待采样的job/NAV表，也不运行Mission。
   * 预热与Arm_Task互斥：单拍只有一位X42事务发起者。 */
  {
    bool prepared = false;
    uint32_t retry_ms = HAL_GetTick() - 1000u;
    for (;;) {
      VofaConsole_Process();
      if (!prepared) {
        SiRuntimeFactory_PollWarmup();
        if ((uint32_t)(HAL_GetTick() - retry_ms) >= 1000u) {
          retry_ms = HAL_GetTick();
          prepared = SiRuntimeFactory_PrepareArmFeedback(NULL);
        }
      } else {
        (void)DM_Enable();  /* 使能预热以持续取得角度反馈，不发新位置目标。 */
        Arm_Task();         /* 唯一动作owner；CAN接收IRQ发布同一真实快照，不再抢帧。 */
        /* 台架采样期间保留只读预热的 #6/#5/DM 三拍分摊，保持位置缓存新鲜，由 MotorBus 串行化。 */
        SiRuntimeFactory_PollWarmup();
      }
      osDelay(30);
    }
  }
#elif GC1_WITH_SINGLE_ITEM
  /* 单件运行时生产装配（唯一初始化点，si_runtime_factory.c）：三态分层，缺证据如实拒绝。
   * 30ms 周期环：控制台 → 工厂装配/保活 → SiRuntime_Tick。
   * Arm_Task 唯一调度点在 SiRuntime_Tick 内部，本环不得重复调用 Arm_Task。 */
  {
    const char *fac_why = NULL;
    (void)SiRuntimeFactory_Assemble(&fac_why);
    uint32_t fac_retry_ms = HAL_GetTick();
#if defined(GC1_MISSION05) && GC1_MISSION05
    /* Mission05 owner 调用点：空配置（valid=false）时 Submit 拒绝、Tick 惰性（fail-closed）。 */
    static const Mission05Config_t m05_cfg;
    Mission05_Init(&m05_cfg);
    MissionStartOwner_Init(m05_cfg.valid, m05_cfg.config_version);
#endif
#if defined(GC1_MISSION06) && GC1_MISSION06
    /* 实测预算由同一配置生成，动作和路线引用沿原任务。 */
    static const Mission06Config_t m06_config = {
        .config_version = 1u, .machine_id = ARM_MACHINE_ID,
        .startup_profile = SI_CATALOG_TOOL_BASE,
        .raw_profile = SI_CATALOG_RAW, .rough_place_profile = SI_CATALOG_ROUGH_PLACE,
        .rough_pick_profile = SI_CATALOG_ROUGH_PICK, .temp_place_profile = SI_CATALOG_TEMP_PLACE,
        .transfer_profile = {SI_CATALOG_TOOL_BASE, SI_CATALOG_TOOL_BASE+1u,
            SI_CATALOG_TOOL_BASE+2u, SI_CATALOG_TOOL_BASE+3u},
        .stack_profile = {
            {SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK},
            {SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK},
            {SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK,SI_CATALOG_STACK}},
#include <mission06_measured.inc>
        /* 固定/NAV共用路线用途号；NAV只解析实测goal/envelope，不执行固定路程。 */
        .scan_profile = MISSION_FIXED_PROFILE,
        .scan_route_id = MISSION_FIXED_SCAN_TO_RAW,
        .raw_to_rough_route = MISSION_FIXED_RAW_TO_ROUGH,
        .rough_to_temp_route = MISSION_FIXED_ROUGH_TO_TEMP,
        .temp_to_raw_route = MISSION_FIXED_TEMP_TO_RAW,
        .final_return_route = MISSION_FIXED_FINAL_RETURN,
        .rescan_route_id = MISSION_FIXED_RESCAN,
        .rescan_rejoin_route_id = MISSION_FIXED_REJOIN,
        /* 南侧起/返路线变体（id 8..11 由 MissionNav_BuildPlans 生成；未配置时 precheck 拒绝）。 */
        .scan_south_route_id = MISSION_FIXED_S_SCAN_TO_RAW,
        .rescan_south_route_id = MISSION_FIXED_S_RESCAN,
        .rescan_south_rejoin_route_id = MISSION_FIXED_S_REJOIN,
        .final_south_return_route = MISSION_FIXED_S_FINAL_RETURN,
        .boot_sweep_route_id = MISSION_FIXED_BOOT_SWEEP,
    };
    Mission06Config_t m06_cfg = m06_config;
#if defined(GC1_NAV) && GC1_NAV
    m06_cfg.valid = m06_cfg.valid && nav_pose_configured && NavRouteOwner_Assembled();
#endif
    Mission06_Init(&m06_cfg);
    MissionStartOwner_Init(m06_cfg.valid, m06_cfg.config_version);
#endif
    for (;;) {
      Motion_BootPrepTick(HAL_GetTick());   /* 在同一 owner 周期内推进启动停止准备事务 */
      VofaConsole_Process();
      if (!SiRuntimeFactory_Assembled()) {
        /* 台架序列运行期间暂停 X42 阻塞暖机读，避免占满单总线导致异步伸缩/升降返回 MOTOR_BUS_BUSY；
         * DM_PollPosDeg 走 CAN 总线，不受影响，每拍继续推进。 */
        if (!Arm_BenchSeqBusy()) {
          SiRuntimeFactory_PollWarmup();   /* 绑定前每拍读 DM FIFO，#6/#5/使能三拍分摊以持续刷新反馈 */
        } else {
          (void)DM_PollPosDeg(NULL);
        }
        if ((uint32_t)(HAL_GetTick()-fac_retry_ms) >= 1000u) {
          fac_retry_ms = HAL_GetTick();
          (void)SiRuntimeFactory_Assemble(NULL);   /* 原因最多每秒一条，不淹没按钮/寻底日志。 */
        }
      }
      /* 四轮里程计空闲保活：非停车事务期且任一轮龄 >200ms 时做一次 4 轮采集，
       * 避免非 NAV 构建下 PRECHECK 的静止证据因长期无读轮而过期；
       * 臂处于运动/点动阶段时暂停保活，防止挤占 #5/#6 反馈轮询。 */
      {
        static uint32_t s_wheel_keepalive_ms;
        const uint32_t wheel_now = HAL_GetTick();
        Arm03Snapshot_t wheel_arm;
        /* 台架序列运行在 Arm_Task 时 Arm03 状态可能仍为 WAIT，需同时判断 Arm_BenchSeqBusy()
         * 并在序列忙时暂停四轮保活采集，让出 X42 单总线。 */
        const bool wheel_arm_quiet =
            !Arm_BenchSeqBusy() &&
            (!Arm03_GetSnapshot(&wheel_arm) ||
             (wheel_arm.state != ARM03_PRECHECK && wheel_arm.state != ARM03_UNFOLD &&
              wheel_arm.state != ARM03_DIAG_MOVE && wheel_arm.state != ARM03_TRANSFER));
        if (wheel_arm_quiet && Motion_GetOpState() != MOTION_OP_IN_FLIGHT &&
            (uint32_t)(wheel_now - s_wheel_keepalive_ms) >= 200u) {
          bool wheel_stale = false;
          for (uint8_t wi = 0u; wi < 4u; wi++) {
            if (Odom_WheelLastOkAgeMs(wi, wheel_now) > 200u) { wheel_stale = true; break; }
          }
          if (wheel_stale) {
            OdomCapture_t wheel_batch;
            (void)Odom_Capture(&wheel_batch);
          }
          s_wheel_keepalive_ms = wheel_now;   /* 新鲜则零总线占用，只推进节拍 */
        }
      }
      /* 时交 owner 周期服务：SiRuntime 未初始化前由本环直接推进，
       * 初始化后由 follow_owner_tick 接管（幂等，无重复发送）。 */
      if (!SiRuntime_Initialized())
      {
        FollowTimeOwner_SetDemand(false);
        FollowTimeOwner_Tick(HAL_GetTick());
        (void)SiRuntimeFactory_WireTimeOwner();  /* limits 回填后秒级重试早接 */
      }
#if defined(GC1_NAV) && GC1_NAV
      /* 首图准备身份登记：SiRuntime_GetIdentity 仅在完整初始化后成功，
       * 因此放在 !SiRuntime_Initialized() 分支之外；PrepareRun 幂等，每拍调用安全。 */
      {
        uint64_t nav_ctl = 0u; uint32_t nav_trusted = 0u;
        if (SiRuntime_GetIdentity(&nav_ctl, &nav_trusted))
        {
          (void)MissionStartOwner_PrepareRun(nav_ctl, nav_trusted);
        }
      }
#endif
#if defined(GC1_DBG04_MODE) && GC1_DBG04_MODE == 1 && \
    (!defined(GC1_MISSION05) || !GC1_MISSION05) && \
    (!defined(GC1_MISSION06) || !GC1_MISSION06) && \
    (!defined(GC1_NAV) || !GC1_NAV) && !GC1_ARM_POSE_SAMPLING && \
    (!defined(COMPETITION_BUILD) || !COMPETITION_BUILD) && GC1_WITH_SINGLE_ITEM
      bench_try_submit_job();
#endif
      SiRuntime_Tick(HAL_GetTick());
#if (defined(GC1_MISSION05) && GC1_MISSION05) || (defined(GC1_MISSION06) && GC1_MISSION06)
      MissionStartOwner_Tick(HAL_GetTick()); /* 原START入槽→唯一Mission→一次展开；不重跑逐拍核心。 */
#endif
#if defined(GC1_MISSION05) && GC1_MISSION05
      Mission05_Tick(HAL_GetTick());   /* 业务层在 runtime 之上：先吸收证据再消费 */
#endif
#if defined(GC1_MISSION06) && GC1_MISSION06
      Mission06_Tick(HAL_GetTick());   /* 同一 30ms owner 环（无独立任务） */
#endif
#if defined(GC1_NAV) && GC1_NAV
      /* 位姿源批采样在 NAV owner Tick 之前执行，同拍发布位姿与状态（0x46/0x47 经唯一 TX 出口）。 */
      NavPoseSource_Tick(HAL_GetTick());
      NavRouteOwner_Tick(HAL_GetTick()); /* NAV owner 同一 30ms 周期环；未装配时惰性 */
#endif
      osDelay(30);
    }
  }
#elif GC1_DBG03_MODE
  /* DBG-03 模式：本任务为 RS485 / DM 反馈 / 夹爪输出的唯一所有者。
     · 不进入 Mission_Task（底盘静止），不创建独立 ArmTask；
     · 30ms 周期内先处理控制台请求，再推进 Arm_Task（同拍可见本拍提交）；
     · 每次调度最多发起一笔 X42 事务，驱动超时保持有界。 */
  {
    Dbg_Printf("[BOOT] DBG-03 mode=%d (arm owner = X42Task)\r\n", (int)GC1_DBG03_MODE);
    for (;;)
    {
      VofaConsole_Process();
      Arm_Task();
      osDelay(30);
    }
  }
#elif defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
  /* 轻量化现场主链（GC1_FIELD_LIGHT）：X42Task 为 RS485/底盘/机械臂唯一 owner，
     周期推进控制台、任务流程、非阻塞运动/避障与 Arm_Task 相位机。 */
  {
    FieldMission_Init();
    for (;;)
    {
      VofaConsole_Process();
      FieldMission_Tick(BSP_Time_GetMs());
      Arm_Task();
      /* 底盘在途或连续速度对环时按 2~5ms 让出，保持紧闭环；静止时 20ms 低占空轮询。 */
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
      osDelay((FieldNav_State() == FNAV_RUNNING) ? 2u : (Arm_FieldFastLoop() ? 5u : 20u));
#else
      osDelay((FieldNav_State() == FNAV_RUNNING) ? 2u : 20u);
#endif
    }
  }
#else
  /* Mission 状态机骨架：IDLE 等启动（VOFA+ m=1）→ 发车直行 → 左区占位（扫码/取件）
     → 掉头 180° → 返航直行 → 回正 → 统计 → 回 IDLE（状态流转打印 MS 行，m=0 中止） */
  Mission_Task();
#endif /* G5_TEST_MODE */
  /* USER CODE END X42TestTaskEntry */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* 测试状态文本打印（≤16B/帧）："tag:addr 结果"，如 EN:2 OK / EN:3 TMO */
__attribute__((unused))
static void X42Test_Print(const char *tag, uint8_t addr, MotorBusStatus_t st)
{
  char buf[16];
  uint16_t n = 0;
  const char *p = tag;
  while (*p != '\0' && n < 8) { buf[n++] = *p++; }
  buf[n++] = ':';
  buf[n++] = (char)('0' + addr);   /* 地址 1~6，单位数字 */
  buf[n++] = ' ';
  const char *r = (st == MOTOR_BUS_OK)       ? "OK"  :
                  (st == MOTOR_BUS_TIMEOUT)  ? "TMO" :
                  (st == MOTOR_BUS_MISMATCH) ? "MIS" : "ERR";
  while (*r != '\0' && n < 13) { buf[n++] = *r++; }
  buf[n++] = '\r'; buf[n++] = '\n';
  MotorBus_Send((const uint8_t *)buf, n);
  (void)MotorBus_WaitIdle();
}

/* QR 原始回显任务：仅任务上下文调 QR_Poll（Dbg_Printf 阻塞 TX 禁止在 ISR 调用） */
void QrPollTaskEntry(void *argument)
{
  (void)argument;
  for (;;) { QR_Poll(); osDelay(20); }
}

/* 塔吊跟踪引擎任务：30ms 周期推进 HOMING → TRACKING/FAULT；
   回零轮询/总线读全在任务上下文（不占 ISR） */
void ArmTaskEntry(void *argument)
{
  (void)argument;
  for (;;) { Arm_Task(); osDelay(30); }
}

/* Jetson V1.5 链路消费任务：取帧并按类型分发（HEARTBEAT 刷新在线状态，
   VISION_RESULT 执行抓取门槛判定，结果经 JetLink_GetLastGate 查询）。 */
#if !defined(COMPETITION_BUILD) && (!defined(GC1_FIELD_LIGHT) || !GC1_FIELD_LIGHT)
/* 抓取门槛结果短名（索引 = JetLinkGateResult_t 枚举值） */
static const char *const s_jl_gate_name[] = {
  "OK", "NO_REQ", "SEQ", "SESS", "STAT", "CMODE", "SELF", "STAGE", "AGE"
};
#endif
#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM
/* DBG04 FIXED_BASE 台架单件一次派发：屏幕 0x30 仍只启动 Arm03，
 * JetsonLinkTask 置待派发标记，由 X42Task（同一 runtime owner）在 READY/DONE 后
 * 用真实 identity/HB/Motion 代次构造单件 spec 并执行一次 Submit；失败记录原因，不重投。 */
#if defined(GC1_DBG04_MODE) && GC1_DBG04_MODE == 1 && \
    (!defined(GC1_MISSION05) || !GC1_MISSION05) && \
    (!defined(GC1_MISSION06) || !GC1_MISSION06) && \
    (!defined(GC1_NAV) || !GC1_NAV) && !GC1_ARM_POSE_SAMPLING && \
    (!defined(COMPETITION_BUILD) || !COMPETITION_BUILD) && GC1_WITH_SINGLE_ITEM
static struct {
    volatile bool pending, attempted;
    volatile uint16_t session;
    volatile uint32_t request_id;
} s_bench_start;
static void bench_try_submit_job(void)
{
    if (!s_bench_start.pending || s_bench_start.attempted) { return; }
    Arm03Snapshot_t snap;
    if (!Arm03_GetSnapshot(&snap)) { return; }
    if (snap.request.source != ARM03_SCREEN || snap.request.op != ARM03_START ||
        snap.request.session != s_bench_start.session ||
        snap.request.id != s_bench_start.request_id ||
        snap.request.axis != ARM03_THETA || snap.request.delta != 0 ||
        snap.request.target != 0u) { return; }
    if (!(snap.state == ARM03_READY && snap.receipt == ARM03_DONE &&
          snap.error == ARM03_E_NONE && snap.start_consumed &&
          !snap.stop_pending && !snap.theta_hold_pending &&
          snap.readiness_mask == 0x007fu)) { return; }
    if (!SiRuntimeFactory_Assembled()) { return; }   /* [FAC] 已打印装配失败原因，继续等 */
    uint64_t controller = 0u;
    uint32_t work_epoch = 0u;
    if (!SiRuntime_GetIdentity(&controller, &work_epoch) || work_epoch == 0u) {
        Dbg_Printf("[START] bench job reject identity\r\n");
        s_bench_start.attempted = true;
        return;
    }
    JetLinkHeartbeat_t hb;
    if (JetLink_GetHb(&hb) == 0 || !JetLink_GetHbOnline(HAL_GetTick()) ||
        hb.session_id != s_bench_start.session) {
        Dbg_Printf("[START] bench job reject session\r\n");
        s_bench_start.attempted = true;
        return;
    }
    uint32_t gen = Motion_GetOpGeneration();
    if (gen == 0u) {
        Dbg_Printf("[START] bench job reject motion generation 0 (static start)\r\n");
        s_bench_start.attempted = true;
        return;
    }
    SiWorkKey_t work = { .epoch = work_epoch, .operation_id = 1u };
    static SiJobSpec_t spec;   /* 单 X42 owner 一次性派发；避免把大 spec 放到任务栈 */
    if (!SiJobConfig_Select(10057u, &work, s_bench_start.session, gen, &spec)) {
        Dbg_Printf("[START] bench job reject select (pair/data/cal)\r\n");
        s_bench_start.attempted = true;
        return;
    }
    /* 该 START 同样要求按台架要求摆料并确认初始空爪。 */
    SiStatus_t st = SiRuntime_DeclareMission06Empty(controller,&work);
    if (st == SI_OK) { st = SiRuntime_Submit(&spec); }
    Dbg_Printf("[START] bench job submit st=%u\r\n", (unsigned)st);
    s_bench_start.attempted = true;
}
#endif
#endif

void JetsonLinkTaskEntry(void *argument)
{
  (void)argument;
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
  /* 轻量化现场通信环（GC1_FIELD_LIGHT，唯一串口所有者）：
   * - RX：硬件 Circular DMA1_Stream1 512B 环 -> FieldLink_FeedByte（0x02 视觉 / 0x03 拐点 / 0x04 发车）
   * - TX：10Hz + 变更即发（≥40ms 节流）合并为唯一 0x01 MCU_STATUS 帧（50B） */
  uint32_t last_tx_ms = 0u;
#ifndef COMPETITION_BUILD
  uint32_t last_dump  = HAL_GetTick();
#endif
  uint8_t  prev_rs    = 0xFFu;
  uint8_t  prev_step  = 0xFFu;
  uint8_t  prev_rdy   = 0xFFu;
  for (;;) {
    (void)JetLink_Poll(NULL);

    const uint32_t now = HAL_GetTick();
    uint8_t cur_rs = 0u, cur_step = 0u;
    bool cur_rdy_b = false;
    FieldMission_GetRunInfo(&cur_rs, &cur_step, &cur_rdy_b);
    const uint8_t cur_rdy = cur_rdy_b ? 1u : 0u;
    const bool state_changed = (cur_rs != prev_rs) || (cur_step != prev_step) || (cur_rdy != prev_rdy);
    const bool dirty = FieldLink_TakeTxDirty() || state_changed;
    if ((dirty && (uint32_t)(now - last_tx_ms) >= 40u) ||
        (uint32_t)(now - last_tx_ms) >= 100u) {
      FieldMcuStatus_t st;
      memset(&st, 0, sizeof(st));
      (void)FieldLink_ReadPublishedPoseGoal(&st.nav);
      st.run_state       = cur_rs;
      st.step_idx        = cur_step;
      st.ready_for_start = cur_rdy;
      FieldLink_GetVisionWant(&st.vision_mode, &st.target_class, &st.vision_profile);
      st.grasp_cnt = DisplayStat_GetGrasp();
      st.place_cnt = DisplayStat_GetPlace();
      st.place_fail_cnt  = DisplayStat_GetPlaceFail();
      st.place_fail_last = DisplayStat_GetPlaceFailLast();
      TaskCode_t tc;
      bool have_tc = false;
      taskENTER_CRITICAL();
      have_tc = FieldMission_GetTaskCode(&tc);
      taskEXIT_CRITICAL();
      if (have_tc) {
        (void)strncpy(st.task_code, tc.raw, sizeof(st.task_code) - 1u);
      }
      (void)FieldLink_SendMcuStatus(&st);
      last_tx_ms = now;
      prev_rs    = cur_rs;
      prev_step  = cur_step;
      prev_rdy   = cur_rdy;
    }

#ifndef COMPETITION_BUILD
    if ((uint32_t)(now - last_dump) >= 1000u) {
      last_dump = now;
      FieldLinkStats_t fls;
      FieldLink_GetStats(&fls);
      const uint32_t age = (fls.rx_ok > 0u) ? (now - fls.last_rx_ms) : now;
      Dbg_Printf("[FL] ok=%u crc=%u v=%u n=%u cm=%u ag=%u\r\n",
                 (unsigned)fls.rx_ok, (unsigned)fls.rx_crc_err,
                 (unsigned)fls.rx_vis, (unsigned)fls.rx_nav,
                 fls.cam_ok ? 1u : 0u, (unsigned)age);
    }
#endif
    osDelay(10);
  }
#else
#if GC1_WITH_SINGLE_ITEM
  static JetLinkFrame_t f; /* 唯一消费任务工作区；避免局部帧抬高 JetsonLinkTask 栈峰 */
#else
  JetLinkFrame_t f;
#endif
  /* 显示推送状态：任务内跨循环存续 */
  char     disp_tc_last[16] = {0};
  uint8_t  disp_tc_sent = 0u;
  uint32_t disp_last_tick = 0u;
#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM
  /* DBG-03 状态流：动作阶段/故障/受理变化即发，平时 200ms 一帧。
     本任务已持有 USART3 发送侧（V|tc|/V|stat| 也在此发送），保持单所有者。 */
  uint32_t s03_offer  = 0u;      /* 上次发送时的 offer_generation */
  uint32_t s03_send_t = 0u;      /* 上次发送时刻 */
  uint32_t s03_gen    = 0xFFFFFFFFu;
  Arm03StartGate_t start_gate = {0};
#endif
#ifndef COMPETITION_BUILD
  uint32_t last_dump = HAL_GetTick();   /* 台架观测：每 1s 打印一次链路计数+业务状态 */
#endif
  for (;;) {
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    for (uint8_t k = 0u; k < 8u && JetLink_Poll(&f); k++) {
      JetLink_OnFrame(&f);   /* DMA 环形消费：单拍最多连续处理 8 帧，不丢包不饿死 */
    }
#else
    if (JetLink_Poll(&f)) {
      JetLink_OnFrame(&f);   /* 取帧→业务分发（HB 刷新/门槛判定） */
    }
#endif
#if (GC1_DBG04_MODE == 1) && GC1_WITH_SINGLE_ITEM
    {
      /* 台架视觉闭环：VISION_RESULT 在 ISR 里被 SiLink 截走、到不了 Poll，
       * 所以这里直接查中断侧快照，每来一帧新结果打一行原值。 */
      JetLinkVisionResult_t vr; uint16_t vseq = 0u; uint32_t vtk = 0u;
      static uint32_t s_vs_seen;
      if (JetLink_GetLastVision(&vr, &vseq, &vtk) && vtk != s_vs_seen) {
        s_vs_seen = vtk;
        Dbg_Printf("[VS] st=%u cls=%u dx=%ld dy=%ld\r\n",
                   (unsigned)vr.status, (unsigned)vr.detected_class,
                   (long)vr.dx, (long)vr.dy);
      }
    }
#endif

#if GC1_DBG03_MODE != 0 || GC1_WITH_SINGLE_ITEM
    /* ---- DBG-03：取控制槽里的启动请求 → 只提交 Arm03 请求（**不直接操作电机**） ----
       身份检查在这里做（会话、epoch、operation 已在解码器严格校验）：
       · jetson_session 必须等于当前新鲜 HB 会话（否则是旧桥进程的请求）
       · controller_epoch 必须等于 MCU 当前绑定令牌（未绑定 ⇒ 一律拒）
       拒绝也走 Arm03_Submit 路径的语义：这里有专用 E_SESSION 报告，不入槽。 */
    {
      JetLinkUiStart_t ui;
      if (JetLink_TakeUiStart(&ui)) {
        JetLinkHeartbeat_t hb;
        uint64_t bound = 0u;
        bool sess_ok = (JetLink_GetHb(&hb) != 0)
                    && JetLink_GetHbOnline(HAL_GetTick())
                    && (hb.session_id == ui.jetson_session);
        bool epoch_ok = JetLink_GetBoundControlEpoch(&bound) != 0
                     && bound == ui.controller_epoch;
        bool offer_ok = sess_ok && epoch_ok && Arm03StartGate_Accept(
            &start_gate, bound, ui.controller_epoch, ui.offer_generation,
            true, hb.session_id, ui.jetson_session, HAL_GetTick());
        if (offer_ok) {
#if (defined(GC1_MISSION05) && GC1_MISSION05) || (defined(GC1_MISSION06) && GC1_MISSION06)
          Dbg05Receipt_t rc = MissionStartOwner_Post(&ui);
          Dbg_Printf("[START] queue id=%lu rc=%u\r\n", (unsigned long)ui.request_id, (unsigned)rc);
#else
          Arm03Request_t req;
          memset(&req, 0, sizeof(req));
          req.session = ui.jetson_session;
          req.id      = ui.request_id;
          req.source  = ARM03_SCREEN;
          req.op      = ARM03_START;
          req.axis    = ARM03_THETA;      /* 非 JOG 必须 0 */
          req.delta   = 0;
          req.target  = 0u;
          Arm03Receipt_t rc = Arm03_Submit(&req);
#if defined(GC1_DBG04_MODE) && GC1_DBG04_MODE == 1 && \
    (!defined(GC1_MISSION05) || !GC1_MISSION05) && \
    (!defined(GC1_MISSION06) || !GC1_MISSION06) && \
    (!defined(GC1_NAV) || !GC1_NAV) && !GC1_ARM_POSE_SAMPLING && \
    (!defined(COMPETITION_BUILD) || !COMPETITION_BUILD) && GC1_WITH_SINGLE_ITEM
          if (rc == ARM03_QUEUED || rc == ARM03_ACCEPTED) {
              taskENTER_CRITICAL();
              s_bench_start.session = ui.jetson_session;
              s_bench_start.request_id = ui.request_id;
              s_bench_start.attempted = false;
              s_bench_start.pending = true;
              taskEXIT_CRITICAL();
          }
#else
          (void)rc;
#endif
#endif
        } else {
          Dbg_Printf("[ARM03] ui REJ sess=%d epoch=%d offer=%d\r\n",
                     (int)sess_ok, (int)epoch_ok, (int)offer_ok);
        }
      }
    }

    /* ---- DBG-03：ARM03_STATE 发送（唯一发送者；变化即发 + 200ms 保活） ---- */
    {
      Arm03Snapshot_t snap;
      uint32_t now = HAL_GetTick();
      if (Arm03_GetSnapshot(&snap)) {
        bool changed = (snap.generation != s03_gen);
        if (changed || (now - s03_send_t) >= 200u) {
          JetLinkArm03State_t o;
          memset(&o, 0, sizeof(o));
          o.state        = (uint8_t)snap.state;
          o.mode         = (uint8_t)(GC1_WITH_SINGLE_ITEM ? 2u : GC1_DBG03_MODE);
          o.receipt      = (uint8_t)snap.receipt;
          o.error        = (uint16_t)snap.error;
          o.readiness_mask = snap.readiness_mask;
#if (defined(GC1_MISSION05) && GC1_MISSION05) || (defined(GC1_MISSION06) && GC1_MISSION06)
          /* Mission表缺失或已消费时不给UI新START许可；不伪造Arm03收据/位姿。 */
          if (!MissionStartOwner_Ready()) { o.readiness_mask = 0u; }
#endif
          o.flags        = (uint16_t)((snap.start_consumed ? 0x0001u : 0u)
                                    | (snap.stop_pending   ? 0x0002u : 0u)
                                    | (snap.theta_hold_pending ? 0x0004u : 0u));
          o.active_mask  = snap.active_mask;
          o.done_mask    = snap.done_mask;
          (void)JetLink_GetBoundControlEpoch(&o.controller_epoch);   /* 未绑定 ⇒ 0 */
          o.request_session = snap.request.session;
          o.request_source  = (uint8_t)snap.request.source;
          o.request_id      = snap.request.id;
          o.action_generation = snap.generation;
          o.controller_uptime_ms = now;
          o.offer_generation = s03_offer;
          o.fault_mask   = 0u;          /* 底层发送/保持失败事实未接到这层 ⇒ 不伪造 */
          o.sampled_ms   = snap.sampled_ms;
#if GC1_DBG04_MODE == 1 && (!defined(GC1_MISSION05) || !GC1_MISSION05) && \
    (!defined(GC1_MISSION06) || !GC1_MISSION06)
          /* 台架视觉闭环：这条链不消费 Arm03 证据门（PRECHECK/UNFOLD/静止/锚点全不走）。
           * 这里的 readiness 语义 = "台架链是否空闲可启动"，由序列状态决定；
           * 不冒充生产证据齐全，也不改 Arm03 快照本身。 */
          o.readiness_mask = Arm_BenchSeqBusy() ? 0u : 0x007fu;
#endif
          if (JetLink_SendArm03State(&o)) {
            Arm03StartGate_NoteSent(&start_gate, o.controller_epoch,
                                    o.offer_generation, HAL_GetTick());
            s03_gen    = snap.generation;
            s03_send_t = now;
            s03_offer++;
          }
        }
      }
    }
#endif

#if GC1_WITH_SINGLE_ITEM
    SiLink_JetsonTick();
#endif
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    {
      static uint32_t s_fl_pose_tx_ms;
      uint32_t now = HAL_GetTick();
      bool rdy = false, run = false, unf = false, flt = false;
      FieldMission_GetUiFlags(&rdy, &run, &unf, &flt);
      (void)FieldLink_SendUiState(rdy, run, unf, flt, now);
      if ((uint32_t)(now - s_fl_pose_tx_ms) >= FIELD_POSE_TX_PERIOD_MS) {
        FieldNavPoseGoal_t pg;
        if (FieldLink_ReadPublishedPoseGoal(&pg)) {
          (void)FieldLink_SendPoseGoal(&pg);
          s_fl_pose_tx_ms = now;
        }
      }
    }
#endif


    /* ---- 显示推送：读码锁存即发 / 计数变更即发 / 1Hz 保活；与构建无关 ----
       码源取当前启用业务的已锁定任务码（Mission06 优先，其次 Mission05）；
       未启用业务任务时沿用 QR_GetCode()。短临界区只复制锁定码，串口发送与打印均在临界区外。 */
    {
      TaskCode_t tc;
      uint32_t now = HAL_GetTick();
      uint8_t  have;
#if defined(GC1_MISSION06) && GC1_MISSION06
      taskENTER_CRITICAL();
      have = (uint8_t)Mission06_GetTaskCode(&tc);
      taskEXIT_CRITICAL();
#elif defined(GC1_MISSION05) && GC1_MISSION05
      taskENTER_CRITICAL();
      have = (uint8_t)Mission05_GetTaskCode(&tc);
      taskEXIT_CRITICAL();
#elif defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
      taskENTER_CRITICAL();
      have = (uint8_t)FieldMission_GetTaskCode(&tc);
      taskEXIT_CRITICAL();
#else
      have = (QR_GetCode(&tc) != 0u);
#endif
      uint8_t  new_code = 0u;
      if (have && (disp_tc_sent == 0u || strcmp(tc.raw, disp_tc_last) != 0)) {
        new_code = 1u;
        (void)strncpy(disp_tc_last, tc.raw, sizeof(disp_tc_last) - 1u);
        disp_tc_last[sizeof(disp_tc_last) - 1u] = '\0';
        disp_tc_sent = 1u;
      }
      uint8_t changed = DisplayStat_TakeChanged();
      if (new_code || changed || ((now - disp_last_tick) >= 1000u)) {
        if (have) { (void)JetLink_SendDisplayTc(tc.raw); }
        (void)JetLink_SendDisplayStat(DisplayStat_GetGrasp(), DisplayStat_GetPlace());
        disp_last_tick = now;
      }
    }
#ifndef COMPETITION_BUILD
    /* 台架观测（走 USART6 PC6 Dbg_Printf，任务上下文）：
       OK/CRC/VER/LEN = 链路校验计数；HB/RES/REQ/OTH = 帧类型分类；
       age = 距上次可信帧 ms（首帧前 = 上电时长）；
       hb/sess/rs = 心跳在线 + session + run_state；gate/gok/rej = 最近 RESULT 门槛；
       req = 未完成请求 seq（0=无）；rtx/rto = 请求发送/窗口超时计数。
       注意：必须分 [JL]/[JLr] 两行打印以控制单行长度不超过 DBG_LINE_MAX(96)，防止截断或粘连；
       两行之间可能插入其他任务日志，按标签各自配对读取。 */
    if ((HAL_GetTick() - last_dump) >= 1000u) {
      uint32_t now = HAL_GetTick();
      JetLinkHeartbeat_t hb;
      unsigned sess = 0u, rs = 0u;
      uint8_t gate = (uint8_t)JetLink_GetLastGate();
      if (JetLink_GetHb(&hb)) { sess = hb.session_id; rs = hb.run_state; }
      last_dump = now;
      Dbg_Printf("[JL] OK=%u CRC=%u VER=%u LEN=%u | HB=%u RES=%u REQ=%u OTH=%u age=%ums\r\n",
                 (unsigned)JetLink_GetStat(JETLINK_STAT_OK),
                 (unsigned)JetLink_GetStat(JETLINK_STAT_ERR_CRC),
                 (unsigned)JetLink_GetStat(JETLINK_STAT_ERR_VER),
                 (unsigned)JetLink_GetStat(JETLINK_STAT_ERR_LEN),
                 (unsigned)JetLink_GetStat(JETLINK_STAT_HEARTBEAT),
                 (unsigned)JetLink_GetStat(JETLINK_STAT_RESULT),
                 (unsigned)JetLink_GetStat(JETLINK_STAT_REQUEST),
                 (unsigned)JetLink_GetStat(JETLINK_STAT_OTHER),
                 (unsigned)(now - JetLink_GetLastRxTick()));
      Dbg_Printf("[JLr] hb=%s sess=%u rs=%u gate=%s gok=%u rej=%u | req=%u rtx=%u rto=%u\r\n",
                 JetLink_GetHbOnline(now) ? "ON" : "OFF",
                 sess, rs,
                 (gate < 9u) ? s_jl_gate_name[gate] : "?",
                 (unsigned)JetLink_GetStat(JETLINK_STAT_GATE_OK),
                 (unsigned)JetLink_GetStat(JETLINK_STAT_GATE_REJ),
                 (unsigned)JetLink_GetPendingReqSeq(),
                 (unsigned)JetLink_GetStat(JETLINK_STAT_REQ_TX),
                 (unsigned)JetLink_GetStat(JETLINK_STAT_REQ_TO));
    }
#endif
    osDelay(10);
  }
#endif /* GC1_FIELD_LIGHT */
}
/* USER CODE END Application */

