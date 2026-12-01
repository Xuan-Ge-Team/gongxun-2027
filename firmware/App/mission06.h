/**
 * @file mission06.h
 * @brief Mission06 完整 24 项任务运行编排接口。
 *
 * 计划真源 = App/mission06_plan.{c,h}（Mission06Plan_Build/Get/ResolveStack，纯函数，
 * 本模块只消费不重算任务码）；公共启动/扫码/路线/转运/取消 = App/mission_shared.*
 * （与 Mission05 共用同一份实现）。
 *
 * 门控（GC1_MISSION06，默认未定义 = 0）：未启用时预处理后不含本模块内容。
 * 启用需同时定义 GC1_MISSION06=1、GC1_WITH_RUN_QR=1、GC1_WITH_SINGLE_ITEM=1。
 *
 * 扫码与补扫约束：scan_route_id 引用 SCAN_TO_QR_RAW，scan_profile 为该路线
 * MotionRoute profile。一次补扫使用独立的 rescan_route_id / rescan_rejoin_route_id，
 * 实际到补扫点、停车得码、回真实接回点后才能进入 PLAN，不把原地重开窗视为低速补扫。
 * task_code_budget_ms 是首扫前一次冻结、含补扫及 rejoin 的父 QR 总预算；
 * scan_window_budget_ms 是每窗上限；job_budget_ms 仅服务 SiJob。
 *
 * 运行纪律：
 *   · 索引固定 batch*12+leg*3+item（0..23）；本模块只保存当前 plan_index、子用途
 *     身份与原预算，不复制 SiJob phase、不另建抓/放计数（唯一账本在 SiAccounts）。
 *   · 相位 0..13 顺序推进；账户提交消费与 index++ 在同一 owner 唯一提交点
 *     （m06_tick_job 的完成分支）；重复 DONE/旧 work/重放事件不递增。
 *   · 相邻同工位三件只切目标/子 work 不重复导航；leg 变化先真实 TOP+用途释放再转场。
 *   · 仅 21~23（batch1 TEMP_PLACE 第二层）调用 Mission06Plan_ResolveStack 并走
 *     stack_profile。
 */
#ifndef APP_MISSION06_H
#define APP_MISSION06_H

#if defined(GC1_MISSION06) && GC1_MISSION06

#include <stdbool.h>
#include <stdint.h>

#include "mission06_plan.h"   /* Dbg06 计划类型（含 TaskCode_t） */
#include "motion_route.h"     /* Key/Command/Receipt/Error 共享类型 */
#include "jetson_static_target_codec.h" /* 0x33 线协议，不能把 06 原相位塞到 0x34 */

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MISSION06_WAIT=0, MISSION06_PRECHECK=1, MISSION06_STARTUP=2,
    MISSION06_SCAN_ROUTE=3, MISSION06_PLAN=4, MISSION06_TRANSIT=5,
    MISSION06_STATION_PREP=6, MISSION06_JOB=7, MISSION06_RAISE_TOP=8,
    MISSION06_FINAL_RETURN=9, MISSION06_FINALIZE=10, MISSION06_DONE=11,
    MISSION06_STOPPING=12, MISSION06_FAULT_HOLD=13
} Mission06Phase_t;

typedef enum {
    MISSION06_E_NONE=0, MISSION06_E_PRECONDITION=1, MISSION06_E_PLAN=2,
    MISSION06_E_VISION=3, MISSION06_E_TARGET=4, MISSION06_E_POSE=5,
    MISSION06_E_EXECUTION=6, MISSION06_E_TIMEOUT=7, MISSION06_E_CANCEL=8,
    MISSION06_E_LINK=9, MISSION06_E_STACK=10, MISSION06_E_ACCOUNT=11,
    MISSION06_E_PROTOCOL=12, MISSION06_E_CONFIG=13
} Mission06Error_t;

typedef struct {
    bool valid;
    uint16_t config_version, machine_id;
    uint16_t startup_profile, scan_profile, raw_profile;
    /* 四类 job 与 stack_profile 引用 SiJobProfile.family_profile_id 选择组；
     * 每项按计划的 class/车槽/zone/layer 精确选唯一已登记 spec，不能改 spec 凑目标。
     * family=0 的登记行以其 job_profile_id 形成单项组。 */
    uint16_t rough_place_profile, rough_pick_profile, temp_place_profile;
    uint16_t stack_profile[3][6]; /* Physical slot-1, class-1; 0 unavailable. */
    uint16_t raw_to_rough_route, rough_to_temp_route;
    uint16_t temp_to_raw_route, final_return_route;
    uint16_t transfer_profile[4];
    /* 三预算与总预算/停止服务界，单位均 ms，来源于时长上界：
     * total=整个 run；job=单件 SiJob 看门狗（站内准备相按本 run 停稳代次绑 spec，
     * JOB 相逐拍核 now-job_t0）；stop_service=STOPPING 上界。缺值=配置拒绝。 */
    uint32_t total_budget_ms, job_budget_ms, stop_service_bound_ms;
    /* scan_route_id：启停区→扫码/原料接近的已登记路线 id（SCAN_TO_QR_RAW）；
     * scan_profile：该 MotionRoute 的 profile 引用（=RoutePlan 表该条 profile_id，
     * 不是扫码时间/工具姿态）。rescan=一次低速补扫路线；rejoin=得码后回接路线；
     * 均须本机已登记（MissionShared_RoutePlan），缺值=配置拒绝。 */
    uint16_t scan_route_id;
    uint16_t rescan_route_id, rescan_rejoin_route_id;
    /* 南侧启停区（start_side=2）起/返路线变体 id：南侧未配置（id 0 时
     * RoutePlanFind 失败）由 precheck 在 START 前明确拒绝该侧，不回退北表；
     * 北侧恒用上方 scan/rescan/rejoin 与 final_return_route，不被南侧缺配阻断。 */
    uint16_t scan_south_route_id, rescan_south_route_id;
    uint16_t rescan_south_rejoin_route_id, final_south_return_route;
    /* 出区补扫本地路线 id（斜切+转90°+回正），STARTUP 与全轮 NavPrepare 并行先行；
     * 0=未配置，按串行准备执行。 */
    uint16_t boot_sweep_route_id;
    /* 均须本机有来源配置且 0 < ms < 2^31；缺失则配置拒绝。 */
    uint32_t task_code_budget_ms, scan_window_budget_ms;
    /* tt_leg 生产门开关 + tt 单件预算（首件含对弧时长上界，缺值配置拒绝，
     * 不放宽共用 job_budget_ms）。tt_leg_enabled=0 时 RAW_LOAD 走原 follow 链。 */
    uint8_t tt_leg_enabled;
    uint32_t tt_job_budget_ms;
} Mission06Config_t;

typedef struct {
    uint64_t controller_epoch;
    Dbg05Key_t run;
    uint16_t source_session;
    uint8_t source; /* Existing SCREEN/PA5 identity; no new remote authority. */
    uint32_t start_request_id;
    uint16_t config_version;
    uint8_t start_side; /* 1=北侧启停区（长按）/2=南侧（滑动）；
                         * 随同一次 START 入链（0x30 payload 第21字节），决定初始
                         * 位姿/出区朝向（北朝东/南朝西）与最终返区；0 拒。 */
} Mission06Request_t;

typedef struct {
    Mission06Request_t request;
    Mission06Phase_t phase;
    Mission06Error_t error;
    Dbg05Receipt_t receipt;
    uint32_t active_work_id, snapshot_generation, remaining_ms;
    uint8_t plan_index; /* 0..23, or 0xff when no active item. */
    uint8_t start_side; /* 本次 run 的启停侧（1/2；WAIT=0），显示/记录可见。 */
    uint8_t reobserve_used, rescan_count;
    bool task_bound, start_consumed, stop_pending, tool_hold_pending;
    bool remaining_budget_valid;
    TaskCode_t task;
} Mission06Snapshot_t;

/* Init is lifecycle-only, never a recovery or clear-inventory operation. */
bool Mission06Config_Validate(const Mission06Config_t *cfg);
void Mission06_Init(const Mission06Config_t *cfg);
Dbg05Receipt_t Mission06_Submit(const Mission06Request_t *request);
void Mission06_Tick(uint32_t now_ms);
Dbg05Receipt_t Mission06_Cancel(const Dbg05Key_t *run);
bool Mission06_GetSnapshot(Mission06Snapshot_t *out);
/* 只读访问器：返回当前 run 已锁定的任务码（RUN_QR 经 MissionTaskLock 受理后写入）。
 * 未绑定（task_bound==0）返回 false 且不改 *out；不接受任意外部码、不调 HAL、不改 run 状态。
 * ⚠ 跨任务复制（如显示任务读取）：调用者用短临界区包住"本访问器+结构体拷贝"，
 *   只许复制，不得把串口发送/打印/状态机 Tick 包进同一临界区。 */
bool Mission06_GetTaskCode(TaskCode_t *out);
/* 纯只读投影：0x33用06原始phase/error，完整父run与子work各占原字段。
 * wire_generation由唯一发布owner单调分配（耗尽拒绝），不能复用follow generation。
 * 无当前计划项时22..29全0xff且work=0；不从状态推算计数或物理完成。
 * WAIT 全零相（身份全零，首拍/终结帧）同样投影——记录链父账
 * 依赖终结帧；发布触发=相位迁移（含首拍）/200ms 周期，见 mission06.c 钩子。 */
bool Mission06_BuildWireState(uint32_t wire_generation, Dbg06WireMission06State_t *out);

#ifdef __cplusplus
}
#endif

#endif /* GC1_MISSION06 */

#endif /* APP_MISSION06_H */
