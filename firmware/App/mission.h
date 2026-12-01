/**
 * @file mission.h
 * @brief Mission 分段表驱动状态机（编排 motion 动作原语）
 *
 * 路径 = RAM 分段表 s_path，逐段执行；多区段值可在空闲期用 VOFA+ p=<idx>,<val> /
 * v=<idx>,<val> 标定（pl 打印全表）。
 * p=/v= 修改该段的 p1/p2：v= 在 SEG_ARC 上改半径（mm）、在 SEG_MOVE 上改侧移分量（mm）、
 * 在直行/横移段上改速度（mm/s）。
 * 执行期间逐段打印 "SEG <idx> t=<type> p1=<mm/deg/ms> p2=<mm/s>"
 * （SEG_ARC 的 p2 为半径、SEG_MOVE 的 p2 为侧移 mm，二者速度取全局参数）。
 *
 * 段语义：
 *   SEG_STRAIGHT  p1=距离mm（带符号） p2=速度mm/s   -> Motion_Straight
 *   SEG_TURN      p1=角度deg（+逆时针）             -> Motion_Turn
 *   SEG_LATERAL   p1=距离mm（+ = 扫码侧） p2=速度    -> Motion_Lateral
 *   SEG_DELAY     p1=延时ms                         -> 分片 osDelay + 控制台轮询
 *   SEG_SCAN_READ 读 QR 锁存任务码并打印（无码打印 NONE，不阻塞）
 *   SEG_ARC       枚举值 5 保留（未启用），若出现走 default 分支忽略
 *   SEG_MOVE      p1=前进mm、p2=侧移mm（+ = 车体左舷；两者均可带符号）
 *                 -> Motion_Move（vx 与 vy 同时给，沿程速度 = 全局 sv=，不进段表）
 *                 空操作判据 = 两轴均为 0（单轴为 0 是合法纯轴运动）。
 *   SEG_MTURN     p1=前进mm（负 = 倒退；沿出发车头方向的场系直线）、
 *                 p2=车体转角deg（+逆时针）
 *                 -> Motion_MoveTurn（边平移边自转；速度 = 全局 sv=）
 *                 旋转日程为全段线性（s = prog/stop_at），到判停点刚好转完。
 *                 空操作判据 = 两参数均为 0；p1=0 时纯旋转（委托 Motion_Turn）。
 * 0 值段 = 空操作（SEG_MOVE/SEG_MTURN 须两参数均为 0）：未标定的 TODO_MEASURE 段填 0 可跳过。
 *
 * 启动接口：Mission_RequestStart(mode)（VOFA+ m= 触发）：
 *   mode=1 跑 RAM 表 s_path（IDLE 期 p=/v= 调参保留，发车不重载默认表）
 *   mode=2 跑 const 返程表（掉头→直行回右区→回正，左区援场）
 *   mode=3 载入两批表 s_def_full_b2 到 RAM 并启动（会覆盖上一轮 p=/v= 标定；重跑请发 m=1）
 *   mode=4 保留枚举值，按白名单落回 mode 1
 * 中止接口：Mission_Abort()（VOFA m=0）：立即打断当前动作并在段边界复位回 IDLE。
 *   内部同时调用 Motion_ResetSequence()（置 s_need_zero 使运动原语立刻 break 停车）与置
 *   s_abort_req（任务在段边界回 IDLE）。SEG_DELAY 分片轮询，收到中止最坏 20ms 内生效。
 *   注意：SafetyTask 仅在心跳停涨时靠 IWDG 复位，不调用本函数；复位后由 X42TestTaskEntry
 *   开头调用 Chassis_Stop() 停车。
 */

#ifndef MISSION_H
#define MISSION_H

#include <stdint.h>

typedef enum {
    SEG_STRAIGHT = 0,
    SEG_TURN,
    SEG_LATERAL,
    SEG_DELAY,
    SEG_SCAN_READ,
    SEG_ARC = 5,      /* 显式赋值 5，不重排枚举值（保留位，未启用） */
    SEG_MTURN = 7,    /* 直行旋转段（Motion_MoveTurn）：
                         p1=前进mm（沿出发车头方向的场系直线，负=倒退）、
                         p2=车体转角deg（+逆时针）；旋转日程为全段线性
                         （s = prog/stop_at，段两端朝向不变），速度取全局 sv=。
                         空：p1=0 且 p2=0；p1=0 纯旋转（委托 Motion_Turn）。 */
    SEG_MOVE = 6,     /* 斜行（vx+vy 同时给，走 Motion_Move）：
                         p1=前进mm、p2=侧移mm（+=车体左舷，同 SEG_LATERAL）；
                         速度不进段表，取全局 sv=；两轴均为 0 时为空操作。 */
} MissionSegType_t;

typedef struct {
    MissionSegType_t type;
    float p1;   /* 距离mm / 角度deg / 延时ms（按 type） */
    float p2;   /* 速度mm/s（运动段用） */
} MissionSeg_t;

#define MISSION_SEG_MAX 44   /* RAM 表上限（容纳 41 段两批表与 25 段单批表）；
                                RAM 占用 = 44 × sizeof(MissionSeg_t) = 528B（bss）。
                                扩表须同步更新本上限与 p=/v= 下标守卫。 */

typedef enum {
    MISSION_IDLE = 0,     /* 等启动（期间控制台可调段参 p=/v=） */
    MISSION_RUN_PATH,     /* 逐段执行分段表 */
    MISSION_ROUND_DONE,   /* 一轮完成（表尾） */
    MISSION_ABORTED,      /* 中止/动作超时，复位回 IDLE */
} MissionState_t;

/* 启动模式（Mission_RequestStart 的 mode 实参，mission.c 与 vofa_console.c 共用） */
#define MISSION_MODE_FULL    1u   /* 跑 RAM 分段表 */
#define MISSION_MODE_RETURN  2u   /* 仅返程：const 表（左区援场） */
#define MISSION_MODE_FULL_B2 3u   /* 两批版：载入 s_def_full_b2 到 RAM 并跑 */
/* 枚举值 4 保留不复用；传入 mode=4 按白名单落回 mode 1（跑 RAM 表）。 */

void Mission_Init(void);                 /* 状态清零 + 载入默认分段表（任务启动时一次） */
void Mission_Task(void);                 /* 阻塞任务体：IDLE 等启动 → 跑表 → 循环 */
void Mission_RequestStart(uint8_t mode); /* 请求启动（ISR 安全）：1=跑RAM表 2=仅返程 3=载入两批表并启动（其余落回 1） */
void Mission_Abort(void);                /* 请求中止（ISR 安全，段边界生效） */
MissionState_t Mission_GetState(void);

/* ---- 分段表现场标定（VOFA+ 控制台，仅 IDLE 期生效由调用方保证） ---- */
uint8_t Mission_GetSegCount(void);             /* RAM 表当前段数 */
uint8_t Mission_SetSegP1(uint8_t idx, float v);/* 1=成功 0=idx 越界 */
uint8_t Mission_SetSegP2(uint8_t idx, float v);
void Mission_PrintPath(void);                  /* 打印全表（标定核对用） */

/* ════════ 高速候选配置（默认关闭）════════

   设计目的：mission_run_path 在每个段起始调用 Chassis_SetAccelRamp 派发段型默认 acc 档，
   会覆盖控制台先设的 acc=。本配置把 acc 所有权集中到 Mission：启用时按本配置派发，
   关闭时按默认表派发。

   单位口径（不得混用）：
     · cruise_mm_s = 车体请求速度 mm/s（Motion 速度域；600 mm/s ≈ 144.87 RPM@R39.55）；
     · acc_ramp[]  = X42 Emm 速度帧的 acc 档位字节（1..255；0=直接启动，本接口拒收），
                     非 mm/s²；名义斜坡 = 20000/(256-acc) RPM/s（acc=150 ≈ 188.679 RPM/s
                     ≈ 781.446 轮端 mm/s²）。

   巡航速度只作用于位图 cruise_seg_mask 显式点名的 SEG_STRAIGHT 段，避免将接近段、
   二维码扫描窗或停车区收尾段一并提速；短段由梯形规划自动降峰。

   轮侧停稳门（enabled != 0 时强制生效，不可配置关闭）：
   策略出口 = Mission_SegAxisClass / Mission_StillGateNeeded。
   · 触发面 = 每个运动段开始前，若本路径尚未执行过运动段（入口），或本段轴类 ≠ 本路径
     最近一次运动段的轴类（轴类切换）。最近一次运动段轴类跨非运动段（DELAY/SCAN_READ）
     保持，不以非运动段作为停稳证据。
   · 证据面 = 当场采集四轮两拍真实读回（参考拍→≥200ms 真实观察窗→评估拍），两拍均要求
     四轮全部读回成功，逐轮 age 按本次采样时刻计算，判定交 App/chassis_still.h。
   · 三种受理类：
     - 绑定类：有完成事务可绑（gen≠0 且最近结果非 NONE）⇒ 走 ChassisStill 全判据，
       仅 CHASSIS_STILL_WHEEL_STOPPED 放行；
     - 入口类：本路径尚未执行运动段且无事务可绑（开机/复位后 NONE）⇒ 仅用轮侧窗口证据
       （四轮两拍全成功 + IMU 有效 + 窗内每轮 |Δ| ≤ DELTA_MM），日志输出 `STILLGATE entry ...`。
       入口类额外自行核对：
       (a) 代次绑定——参考采样前绑定 Motion_GetOpGeneration()，评估读后重验取消/代次/状态；
       (b) 有限性——逐轮先核 isfinite 再进 max 归约，配合否定式比较；
       (c) 评估端时序/新鲜度——评估读后重验 IMU，并逐轮核观察窗 ≥ WINDOW_MS、
           样本龄 ≤ FRESH_MS 及评估样本不早于参考拍读毕时刻；
     - 路径内已有运动段但事务被顶替（NONE）或最近结果为 FAIL ⇒ 直接拒绝，不降级放行。
   · 拒绝处理：打印 STILLGATE 分型行 + 显式故障停车（Chassis_Stop 带重试）⇒ 中止整条路径。

   默认全关不自动启用，且不影响比赛构建的控制台命令禁用语义。 */
#define MISSION_ACC_CANDIDATE_KINDS  3u   /* 与 mission.c 的 mission_acc_kind 对齐：[纯轴/横移/混轴] */
#define MISSION_CRUISE_SEG_WORDS  ((MISSION_SEG_MAX + 15u) / 16u)   /* 44 段 ⇒ 3 个字 */

typedef struct {
    uint8_t  enabled;        /* 0 = 关闭（默认）：段起始 acc 仍派发 {150,10,10}，速度取表值；
                                1 = 启用：acc 按本配置派发、巡航按位图生效、
                                **且运动段的轮侧停稳门强制生效**（不可关闭） */
    uint8_t  acc_ramp[MISSION_ACC_CANDIDATE_KINDS];  /* Mission 显式持有的 acc 档位（1..255） */
    float    cruise_mm_s;    /* 长直行段候选巡航 mm/s（>0 且 ≤ MISSION_CRUISE_MAX_MM_S 才生效） */
    uint16_t cruise_seg_mask[MISSION_CRUISE_SEG_WORDS]; /* 位图：允许应用巡航的段号（bit i = 段 i） */
} MissionSpeedCandidate_t;

/* 候选巡航合法上限 mm/s：与 motion.h 的 sv=（Motion_SetMoveV）合法域 (0,600] 同值 ——
   不新造上限、也不放开任何限幅；它只是**配置校验界**，不是已批准的车体速度。 */
#define MISSION_CRUISE_MAX_MM_S  600.0f

/* 运动轴类（停稳门策略的输入；只在**平移轴**上区分，不区分快慢/方向）：
   0 = 纵轴类：无纯横向分量的运动（直行 / 原地转 / 弧线 / 直行旋转段；
       其中旋转与混轴段的横向纠偏量由各原语自己的环管理，不构成本门的"换向"形态）；
   1 = 含横轴类：横移（纯横轴）、斜行（混轴，保守归入本类 ⇒ 宁可多一道门）；
   0xFF = 非运动段（DELAY / SCAN_READ 等：车身静止，无运动可放行，也不产生证据）。 */
#define MISSION_AXIS_LONG   0u
#define MISSION_AXIS_LAT    1u
#define MISSION_AXIS_NONE   0xFFu

uint8_t Mission_SegAxisClass(uint8_t seg_type);

/* 停稳门受理策略的**唯一出口**（纯函数，mission_run_path 与主机测试共用）：
   prev_class = 本路径**最近一次已执行运动段**的轴类（MISSION_AXIS_NONE = 还没跑过，
   即"入口"）；跨非运动段保持（调用方不得用上一段的类型覆盖它）。
   返回 1 = 本段开始前必须拿到轮侧静止证据；0 = 不需要。
   ⚠ 本函数只回答"要不要门"，不回答"证据够不够"——证据一律当场采集（见上方策略块）。 */
uint8_t Mission_StillGateNeeded(uint8_t seg_type, uint8_t prev_class);

/* 填一份"全关"默认配置（写调用方提供的结构；NULL 空操作）。 */
void    Mission_SpeedCandidateInit(MissionSpeedCandidate_t *cfg);

/* 设置候选配置：非法输入整体拒收并保持原配置（不部分应用），返回 0；
   合法输入应用并返回 1。拒收条件：NULL / enabled>1（布尔 1 位真值）/
   任一 acc_ramp==0（0=直接启动）/ cruise 非有限、<0 或 >600。
   注意：enabled=1 时轮侧停稳门强制生效，不可关闭；本函数不修改段表与既有默认值。 */
uint8_t Mission_SetSpeedCandidate(const MissionSpeedCandidate_t *cfg);

/* 读回当前配置（out 非空时填充）；返回 1 = 已填充。 */
uint8_t Mission_GetSpeedCandidate(MissionSpeedCandidate_t *out);

/* 1 = 候选在用（enabled），即 acc 由本配置派发（此时控制台 `acc=` 会被段起始覆盖）。 */
uint8_t Mission_CandidateOwnsAcc(void);

/* 段起始 acc 决策的**唯一出口**（mission_run_path 与主机测试共用一份口径）：
   返回 1 = 候选接管，*acc_out 被写成候选值；0 = 未接管，*acc_out 保持调用方给的默认值。
   acc_out 为空返回 0（不动）。 */
uint8_t Mission_SegAcc(uint8_t seg_type, uint8_t *acc_out);

/* 段速度决策的**唯一出口**：table_mm_s = 表值（不启用/非直行段/未列入位图时原样返回）。
   返回生效速度 mm/s。 */
float   Mission_SegSpeed(uint8_t idx, uint8_t seg_type, float table_mm_s);

/* ════════ Mission05 单件流程状态机（门控追加段）════════
   固定转移表：WAIT→PRECHECK→STARTUP→TO_RAW/WAIT_TASK→(RESCAN)→RAW_WORK→RAISE_OUT→
   TRANSFER→FIELD_WORK→RAISE_IN→RETURN→FINALIZE→DONE，任意故障→STOPPING→FAULT_HOLD。
   Start/Scan/Route/Transfer/Cancel 共用实现位于 App/mission_shared.c（与 Mission06 共用）。

   门控（GC1_MISSION05，默认未定义 = 0）：未启用时预处理后不含本段。
   启用需同时定义 GC1_MISSION05=1、GC1_WITH_RUN_QR=1、GC1_WITH_SINGLE_ITEM=1。

   接口约束：
   · Submit/Cancel 拷贝到固定槽，Tick 只由电机 owner 调用；不向 UI 暴露自由关节位或
     自由路线命令（offer/epoch 检查位于 START 适配器）。
   · 相位枚举 0..15（RESCAN=14、STOPPING=15 紧接 0..13 之后，不重排）。
   · Init 不能清除未决状态：STOPPING/FAULT_HOLD/运行中调用 Init 被忽略；
     FAULT_HOLD 下重复 Submit 同一 run 幂等返回 QUEUED（不重启），异 run 返回 BUSY。
   · 任意故障先真实停车：撤所有子用途（路线/工具/扫码窗/作业）并持续停止。 */

#if defined(GC1_MISSION05) && GC1_MISSION05
#include "mission_shared.h"   /* 共享任务类型与公共执行器 */

typedef enum {
    MISSION05_WAIT = 0, MISSION05_PRECHECK = 1,
    MISSION05_STARTUP = 2, MISSION05_TO_RAW = 3,
    MISSION05_WAIT_TASK = 4, MISSION05_RAW_WORK = 5,
    MISSION05_RAISE_OUT = 6, MISSION05_TRANSFER = 7,
    MISSION05_FIELD_WORK = 8, MISSION05_RAISE_IN = 9,
    MISSION05_RETURN = 10, MISSION05_FINALIZE = 11,
    MISSION05_DONE = 12, MISSION05_FAULT_HOLD = 13,
    MISSION05_RESCAN = 14, MISSION05_STOPPING = 15
} Mission05Phase_t;

typedef struct {
    bool valid;
    uint16_t config_version;
    uint16_t machine_id;
    uint16_t to_raw_route_id;
    uint16_t to_field_route_id;
    uint16_t return_route_id;
    uint16_t rescan_route_id;
    uint16_t rescan_rejoin_route_id;
    uint16_t raw_follow_profile_id;
    uint16_t raw_job_profile_id;
    uint16_t field_job_profile_id;
    uint16_t transfer_out_profile_id;
    uint16_t return_in_profile_id;
    Dbg05StationPlan_t raw_plan;
    Dbg05StationPlan_t field_plan;
    uint32_t total_budget_ms;
    uint32_t task_code_budget_ms;
} Mission05Config_t;

typedef struct {
    uint64_t controller_epoch;
    Dbg05Key_t run;
    uint16_t source_session;
    uint8_t source;            /* SCREEN=1, PA5=2, host-only BENCH=3. */
    uint32_t start_request_id;
    uint16_t config_version;
} Mission05Request_t;

typedef struct {
    uint64_t controller_epoch;
    Dbg05Key_t run;
    Mission05Phase_t phase;
    Dbg05Receipt_t receipt;
    Dbg05Error_t error;
    Dbg05Target_t target;
    Dbg05TransferSnapshot_t transfer;
    Dbg05Key_t station_work;
    uint32_t generation;
    uint32_t remaining_budget_ms;
    uint16_t route_id;
    uint16_t route_segment;
    bool task_bound;
    uint8_t rescan_count;      /* 0..1, never refreshed by events/re-entry. */
    bool task_code_conflict;   /* Notice only; immutable bound code wins. */
    bool start_consumed;
    bool stop_pending;
    bool tool_hold_pending;
    bool remaining_budget_valid;
} Mission05Snapshot_t;

/* Submit/Cancel copy to fixed slots. Tick is called only by the motor owner.
 * No public entry exposes free joint positions or free route commands to UI.
 * New offer/epoch checks stay in the existing validated START adapter.
 */
void Mission05_Init(const Mission05Config_t *cfg);
Dbg05Receipt_t Mission05_Submit(const Mission05Request_t *req);
void Mission05_Tick(uint32_t now_ms);
Dbg05Receipt_t Mission05_Cancel(const Dbg05Key_t *run);
bool Mission05_GetSnapshot(Mission05Snapshot_t *out);
/* 只读访问器：返回当前 run 已锁定的任务码（RUN_QR 经 MissionTaskLock 受理后写入）。
 * 未绑定（task_bound==0）返回 false 且不改 *out；不接受任意外部码、不调 HAL、不改 run 状态。
 * ⚠ 跨任务复制（如显示任务读取）：调用者用短临界区包住"本访问器+结构体拷贝"，
 *   只许复制，不得把串口发送/打印/状态机 Tick 包进同一临界区。 */
bool Mission05_GetTaskCode(TaskCode_t *out);

#endif /* GC1_MISSION05 */

#endif /* MISSION_H */
