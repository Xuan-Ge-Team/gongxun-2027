#ifndef APP_CHASSIS_STILL_H
#define APP_CHASSIS_STILL_H

#include <stdint.h>
#include <math.h>       /* isfinite（非有限轮位受理门） */

/* ---- 轮侧停稳合同（纯逻辑）----
   目的：给塔吊/视觉任务一个"底盘动作轮侧已停"的最小证据集判定。
   分层声明（不可越层宣称）：
   · CHASSIS_STILL_WHEEL_STOPPED 只证明轮侧静止（无在途命令 + 停车事务成功 +
     四轮反馈新鲜 + 观察窗内轮位差分有界）；
   · 它不证明地面防滑静止、车体无滑行、臂无摆动——需要外部证据，本合同对它们
     输出未验证（见 hold_ms 回填）。
   单项不充分：零转速读回、TX 成功、Mission IDLE、延时到点——任一单独都不构成
   物理停止；本合同要求上述证据同时成立。
   接线边界：本文件是纯函数合同（无静态状态、无总线访问）；证据由调用方采集
  （motion 层证据源 = Motion_GetOpGeneration/GetOpState/GetOpDoneMs，
   轮证据源 = Odom_GetWheelDistance/Odom_WheelLastOkAgeMs）。 */

/* 判定输出（四态，评估顺序见 ChassisStill_Evaluate）：
   UNKNOWN      未绑定/证据采集不完整（未绑代次、绑定代次无完成结果、参考拍未采、
                观察窗不足、时序倒挂）——宁可不给许可；调用方补齐证据后重评。
   STALE        证据过期或读回无效（任一轮反馈超窗/从未读回、IMU 无效、轮位非有限值）
                ——数据链不可信；
   NOT_STOPPED  有反证（在途/停车事务失败/代次已被新命令或复位顶替/窗内轮位仍在变化）；
   WHEEL_STOPPED 轮侧静止证据齐（≠地面/机构物理稳定，见分层声明）。 */
typedef enum {
    CHASSIS_STILL_UNKNOWN = 0,
    CHASSIS_STILL_STALE,
    CHASSIS_STILL_NOT_STOPPED,
    CHASSIS_STILL_WHEEL_STOPPED,
} ChassisStillState_t;

/* 绑定代次的完成结果（接线层从 MotionOpState_t 映射） */
typedef enum {
    CHASSIS_STILL_OP_NONE = 0,   /* 绑定代次未完成过（未跑原语/刚复位） */
    CHASSIS_STILL_OP_OK,         /* 停车事务成功（原语 MOTION_OK） */
    CHASSIS_STILL_OP_FAIL,       /* 停车事务失败/中止（含补读失证、STOPFAIL） */
} ChassisStillOpResult_t;

/* 阈值：
   · FRESH_MS=400：与 motion.c MOTION_WHEEL_FRESH_FAST_MS 同源
    （快拍类窗口：名义单拍 28~40ms 的 10 倍；单拍丢失不触发、连续 2 拍丢失触发）。
   · DELTA_MM=2.0：观察窗内每轮累计位移上限 = 一个起步量子
    （与 motion.c NP_START_PROGRESS_MM 同源；编码器 1 count ≈ 0.0038mm，量子内
     约 520 count 余量容纳静置抖动；TODO_MEASURE 静置噪声，若超量子则收窗长或改阈值）。
   · WINDOW_MS=200：观察窗下限：评估拍必须比参考拍晚 >=200ms
    （确保窗内至少含一次新读回）。零窗/短窗视为证据采集不完整，返回 UNKNOWN
    （不裁决、不填 hold），调用方推进真实时间后重评；dt 无符号差，tick 回绕安全。 */
#define CHASSIS_STILL_FRESH_MS   400u
#define CHASSIS_STILL_DELTA_MM   2.0f
#define CHASSIS_STILL_WINDOW_MS  200u

/* 证据快照：调用方在停车事务完成后采集（ref 与 now 两次采样，中间推进真实时间）。
   age 传 ODOM_AGE_NEVER(0xFFFFFFFF) 原值即可（> FRESH_MS 自动落 STALE）。
   采集纪律：每次评估都必须重新采集（generation/in_flight/op_result 从 motion
   getter 现读，轮位/age 现读）——缓存旧结构体重复评估读不到复位或新命令。 */
typedef struct {
    uint32_t bound_generation;      /* 绑定的操作代次（停车事务所属） */
    uint32_t generation;            /* 评估时刻 Motion_GetOpGeneration() */
    uint8_t  in_flight;             /* 评估时刻 Motion 在途（0/1） */
    uint8_t  op_result;             /* 绑定代次结果（ChassisStillOpResult_t）；
                                       必须评估时从 Motion_GetOpState() 现读映射，
                                       不得缓存历史 OK */
    uint8_t  imu_valid;             /* HWT_IsValid() */
    uint8_t  ref_valid;             /* 参考拍确已采样：参考拍 tick 与
                                       四轮 ref 轮位均来自真实读回置 1，否则 0
                                       ⇒ UNKNOWN。缺参考拍 = 无差分窗口 */
    uint32_t now_ms;                /* 评估拍 tick */
    uint32_t ref_ms;                /* 参考拍 tick（位置差分窗口起点） */
    uint32_t op_done_ms;            /* 绑定代次完成时刻（Motion_GetOpDoneMs） */
    uint32_t wheel_age_ms[4];       /* 评估拍各轮距最近成功读回 */
    float    wheel_pos_ref_mm[4];   /* 参考拍各轮累计位移 */
    float    wheel_pos_now_mm[4];   /* 评估拍各轮累计位移 */
    uint32_t hold_ms;               /* 【回填】now − op_done_ms：调用方按其构型实测
                                       稳定窗比对后才允许动作（WHEEL_STOPPED 恒回填；
                                       构型窗阈值属上层，本合同不裁决）；
                                       非法输入路径不回填（保持调用方原值） */
} ChassisStillEvidence_t;

/* 评估（纯函数）。判定顺序（前者优先）：
   1) 未绑定（bound_generation==0）或绑定结果 NONE ⇒ UNKNOWN；
   2) 参考拍未采（ref_valid==0）⇒ UNKNOWN（无差分窗口 = 证据采集不完整）；
   3) 时序倒挂（op_done 晚于参考拍，或参考拍晚于评估拍；回绕安全的有向比较）⇒
     UNKNOWN——时钟不自洽的证据不可裁决，也保证 hold_ms 不回退；
   4) 观察窗不足（now − ref < WINDOW_MS，含零窗）⇒ UNKNOWN（调用方等够窗长重评）；
   5) 代次不匹配（generation != bound_generation）/ 在途 / 绑定结果非 OK ⇒ NOT_STOPPED
     （新命令意图、取消、复位、参数拒绝都会顶替代次 ⇒ 旧许可自动失效）；
   6) IMU 无效或任一轮 age > FRESH_MS（含 NEVER）⇒ STALE；
   7) 任一轮参考拍/评估拍轮位非有限（NaN/±Inf，两次读都核）⇒ STALE（数据链不可信）；
   8) 任一轮 |now − ref| 累计位移 > DELTA_MM ⇒ NOT_STOPPED（残余运动/滑行；
     差分用否定式比较，NaN/Inf 差值也落此门而非静默通过）；
   9) ⇒ WHEEL_STOPPED，回填 hold_ms（时序门保证为非负真时长 ≥ 窗长）。
   返回值即上述四态之一；ev 内容除 hold_ms 外不被修改，且仅在 9) 回填——
   任何拒绝路径不写 hold_ms（"不填正常 hold"）。 */
static inline ChassisStillState_t ChassisStill_Evaluate(ChassisStillEvidence_t *ev)
{
    if (ev == (ChassisStillEvidence_t *)0) { return CHASSIS_STILL_UNKNOWN; }
    if (ev->bound_generation == 0u ||
        ev->op_result == (uint8_t)CHASSIS_STILL_OP_NONE) {
        return CHASSIS_STILL_UNKNOWN;
    }
    if (ev->ref_valid == 0u) { return CHASSIS_STILL_UNKNOWN; }
    /* 有向比较 (int32_t)(b - a) >= 0 ⇔ a 在 b 之前或同时刻（单次回绕安全）：
       先核时序再算窗长——ref 晚于 now 时无符号差会回绕成巨值骗过窗长门 */
    if ((int32_t)(ev->ref_ms - ev->op_done_ms) < 0 ||
        (int32_t)(ev->now_ms - ev->ref_ms) < 0) {
        return CHASSIS_STILL_UNKNOWN;
    }
    if ((uint32_t)(ev->now_ms - ev->ref_ms) < CHASSIS_STILL_WINDOW_MS) {
        return CHASSIS_STILL_UNKNOWN;
    }
    if (ev->generation != ev->bound_generation ||
        ev->in_flight != 0u ||
        ev->op_result != (uint8_t)CHASSIS_STILL_OP_OK) {
        return CHASSIS_STILL_NOT_STOPPED;
    }
    if (ev->imu_valid == 0u) { return CHASSIS_STILL_STALE; }
    for (uint8_t i = 0u; i < 4u; i++) {
        if (ev->wheel_age_ms[i] > CHASSIS_STILL_FRESH_MS) { return CHASSIS_STILL_STALE; }
    }
    for (uint8_t i = 0u; i < 4u; i++) {
        if (!isfinite(ev->wheel_pos_ref_mm[i]) || !isfinite(ev->wheel_pos_now_mm[i])) {
            return CHASSIS_STILL_STALE;
        }
    }
    for (uint8_t i = 0u; i < 4u; i++) {
        const float d = ev->wheel_pos_now_mm[i] - ev->wheel_pos_ref_mm[i];
        if (!(d <= CHASSIS_STILL_DELTA_MM && d >= -CHASSIS_STILL_DELTA_MM)) {
            return CHASSIS_STILL_NOT_STOPPED;
        }
    }
    ev->hold_ms = ev->now_ms - ev->op_done_ms;   /* 无符号差：单次 tick 回绕安全 */
    return CHASSIS_STILL_WHEEL_STOPPED;
}

/* ---- 预发布完成门（纯函数，无静态状态）----
   用于在“停车事务已完成、尚未发布 MOTION_OK”的窗口内自检轮侧停稳。
   此时 op_result==OP_OK 与 in_flight==0 尚未成立，不能直接调用
   ChassisStill_Evaluate，也不应先标 OK 再自检。
   本函数核查其余全部条件，并与 ChassisStill_Evaluate 保持单一真源：
     1) 未绑定代次（bound_generation==0）=> UNKNOWN；
     2) 参考拍未采（ref_valid==0）=> UNKNOWN（无差分窗口）；
     3) 时序倒挂（now 早于 ref，有向比较回绕安全）=> UNKNOWN；
     4) 观察窗不足（now - ref < WINDOW_MS，含零窗）=> UNKNOWN；
     5) 代次被顶替（generation != bound_generation，窗内发生复位/新命令）
        => NOT_STOPPED；
     6) IMU 无效 => STALE；
     7) 任一轮新鲜度超窗（含 NEVER）=> STALE；
     8) 任一轮两次轮位非有限 => STALE；
     9) 任一轮 |now - ref| 超 DELTA_MM（否定式比较，NaN/Inf 也落此门）
        => NOT_STOPPED；
     10) => WHEEL_STOPPED（预发布的轮侧静止证据）。
   唯二不核：op_result==OP_OK 与 in_flight==0——本门通过正是发布 OK 的前置条件
   （事务顺序：停车事务 -> 本门 -> 发布 OK；发布由外层原语返回路径完成，本门不代替
   停车动作，也不写任何状态）。
   op_done_ms 不参与判定，hold_ms 不回填（调用方若需 hold 语义，应在发布后按
   ChassisStill_Evaluate 重评）。
   调用方义务：保证评估时操作确实在途，且参考拍晚于停车事务。 */
static inline ChassisStillState_t
ChassisStill_EvaluatePreComplete(const ChassisStillEvidence_t *ev)
{
    if (ev == (const ChassisStillEvidence_t *)0) { return CHASSIS_STILL_UNKNOWN; }
    if (ev->bound_generation == 0u) { return CHASSIS_STILL_UNKNOWN; }
    if (ev->ref_valid == 0u) { return CHASSIS_STILL_UNKNOWN; }
    if ((int32_t)(ev->now_ms - ev->ref_ms) < 0) { return CHASSIS_STILL_UNKNOWN; }
    if ((uint32_t)(ev->now_ms - ev->ref_ms) < CHASSIS_STILL_WINDOW_MS) {
        return CHASSIS_STILL_UNKNOWN;
    }
    if (ev->generation != ev->bound_generation) { return CHASSIS_STILL_NOT_STOPPED; }
    if (ev->imu_valid == 0u) { return CHASSIS_STILL_STALE; }
    for (uint8_t i = 0u; i < 4u; i++) {
        if (ev->wheel_age_ms[i] > CHASSIS_STILL_FRESH_MS) { return CHASSIS_STILL_STALE; }
    }
    for (uint8_t i = 0u; i < 4u; i++) {
        if (!isfinite(ev->wheel_pos_ref_mm[i]) || !isfinite(ev->wheel_pos_now_mm[i])) {
            return CHASSIS_STILL_STALE;
        }
    }
    for (uint8_t i = 0u; i < 4u; i++) {
        const float d = ev->wheel_pos_now_mm[i] - ev->wheel_pos_ref_mm[i];
        if (!(d <= CHASSIS_STILL_DELTA_MM && d >= -CHASSIS_STILL_DELTA_MM)) {
            return CHASSIS_STILL_NOT_STOPPED;
        }
    }
    return CHASSIS_STILL_WHEEL_STOPPED;
}

/* 使用纪律：
   参考轨迹末点 != MOTION_OK——轨迹规划层结束时必须显式走停车事务，再由本合同评估；
   轨迹终点跟踪误差合格不豁免停稳证据。缓制动（sj/wj 柔停）只是停车事务的实现形式，
   柔停到零同样要过差分窗口，不得以定时结束当停止。
   完成侧由 ChassisStill_EvaluatePreComplete 在停车事务之后、发布 MOTION_OK 之前
   自评，未过门则失败停车返回；换向/塔吊侧消费 ChassisStill_Evaluate（发布后绑定代次）。 */

#endif /* APP_CHASSIS_STILL_H */
