/** @file arm_feedback_source.h
 * @brief 同一Arm03/ArmWork实际位置源；原始包只读、已审锚点换算、失证锁存。
 */
#ifndef ARM_FEEDBACK_SOURCE_H
#define ARM_FEEDBACK_SOURCE_H
#include "arm.h"
#include "arm03_position_math.h"
typedef struct {
    bool valid,theta_origin_verified;
    uint64_t controller_epoch;
    uint16_t cal_version,machine_id,theta_accepted_status_mask;
    float theta_offset_deg,theta_sign,theta_lo_deg,theta_hi_deg;
    Arm03PositionCal linear[2]; /* 0升降，1伸缩；不混入0x36单圈归一值。 */
} ArmFeedbackSourceConfig_t;
typedef enum { ARM_FEEDBACK_OK=0,ARM_FEEDBACK_CONFIG,
    ARM_FEEDBACK_WIRE,ARM_FEEDBACK_STALE,ARM_FEEDBACK_RANGE } ArmFeedbackSourceError_t;
bool ArmFeedbackSource_BindOnce(const ArmFeedbackSourceConfig_t *config);
/* 启动owner在任何工具动作前调用一次：以新鲜tele原始读数建立当前停放位=0。
 * theta/lift沿已有标定；tele比例/方向/窗口保留，只采集本次停放零点。
 * 这只是本次增量坐标起点，不证明机械硬底或与旧教点同一物理零点。
 * 同步Arm03命令坐标账，不寻底/不发电机帧。失证后本次启动不可再次绑定。 */
bool ArmFeedbackSource_BindBootOnce(const ArmFeedbackSourceConfig_t *config);
bool ArmFeedbackSource_ConfirmThetaFrame(int32_t turns); /* 仅Arm03 WAIT显式会话确认。 */
bool ArmFeedbackSource_ReadAxes(Arm03Feedback_t *out);
ArmFeedbackSourceError_t ArmFeedbackSource_GetError(void);
/* 运行中不根据异常计数重写反馈锚或命令原点。坏样本仅可复用原300ms内的
 * 最后有效快照，保留原时间/代次；两次独立坏帧撤锚，同一坏帧复读不计两次。 */
#endif
