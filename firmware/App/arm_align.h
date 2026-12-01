/**
 * @file arm_align.h
 * @brief 工具端相机像素误差到塔吊微调命令的纯算法接口
 *
 * 相机与夹爪刚性同动，视场中心与夹爪中心重合。算法只处理局部像素误差；
 * 标量 API 保留兼容；平面精调仅映射到回转/伸缩，不从 dy 生成升降命令。
 * 矩阵由离线实测导出 M=-inverse(J)，本模块不猜参数、不下发动作。
 */
#ifndef APP_ARM_ALIGN_H
#define APP_ARM_ALIGN_H

#include <stdint.h>

typedef struct {
    int32_t dx_px;
    int32_t dy_px;
    uint16_t frame_age_ms;
    uint16_t confidence;
    uint8_t valid;
} ArmAlignVision_t;

typedef struct {
    float dtheta_per_px;
    float dlift_per_px;
    float dtele_per_px;
    float deadzone_px;
    float max_theta_step_deg;
    float max_lift_step_pulse;
    float max_tele_step_pulse;
    uint16_t max_age_ms;
    uint16_t min_confidence;
    uint8_t calibrated;
} ArmAlignCfg_t;

typedef struct {
    float dtheta_deg;
    float dlift_pulse;
    float dtele_pulse;
} ArmAlignDelta_t;

typedef enum {
    ARM_ALIGN_OK = 0,
    ARM_ALIGN_NO_ACTION,
    ARM_ALIGN_INVALID,
    ARM_ALIGN_STALE,
    ARM_ALIGN_UNCALIBRATED,
    ARM_ALIGN_LIMITED,
    ARM_ALIGN_OUT_OF_DOMAIN = 6,
    ARM_ALIGN_NEEDS_RECOARSE = 7,
} ArmAlignStatus_t;

/* 已标定局部域与两轴组合路径的交集；零初始化必然无效。 */
typedef struct {
    float matrix[2][2];             /* 行依次为 theta_deg / tele_pulse，列为 dx / dy */
    float deadzone_px;
    float max_dx_px, max_dy_px;
    float max_theta_step_deg, max_tele_step_pulse;
    float step_scale;               /* (0,1]；与两轴步长比共同取最小 alpha */
    float theta_min_deg, theta_max_deg;
    float tele_min_pulse, tele_max_pulse;
    uint16_t max_age_ms, min_confidence;
    uint16_t cal_version, machine_id;
    uint8_t calibrated;
} ArmAlignFineCfg_t;

typedef struct {
    float theta_deg, tele_pulse;    /* 本次新鲜、有效的实际位置；调用者验证反馈来源 */
    float theta_budget_deg, tele_budget_pulse; /* 原作业尚余累计精调余量 */
    uint16_t cal_version, machine_id;
} ArmAlignFineContext_t;

typedef struct {
    float dtheta_deg, dtele_pulse;  /* 不含升降轴 */
    float alpha;
} ArmAlignFineDelta_t;

/* 标量版精调接口；常规调用请使用下方三参数接口。 */
ArmAlignStatus_t ArmAlign_ComputeFineLegacy(const ArmAlignFineCfg_t *cfg,
                                     const ArmAlignVision_t *vision,
                                     const ArmAlignFineContext_t *context,
                                     ArmAlignFineDelta_t *out);

typedef struct {
    uint8_t valid;
    uint16_t profile_id, cal_version, machine_id;
    float matrix[2][2];
    float theta_min_deg, theta_max_deg, tele_min_pulse, tele_max_pulse;
    float lift_min_pulse, lift_max_pulse;
    float max_dx_px, max_dy_px, step_limit[2], cumulative_limit[2];
    float finish_dx_px, finish_dy_px;
    uint16_t max_age_ms, min_confidence;
} ArmPlanarCfg_t;
typedef ArmPlanarCfg_t ArmCoarseCfg_t;
typedef ArmPlanarCfg_t ArmFineCfg_t;

typedef struct {
    int32_t dx_px, dy_px;
    uint32_t command_id, pose_generation;
    uint16_t request_sequence, session, frame_age_ms, confidence;
    uint16_t profile_id, cal_version, machine_id;
    uint8_t valid, pose_valid_mask;
    float theta_deg, tele_pulse, lift_pulse;
    /* 本端点本作业内累计绝对修正；回粗调不清零。 */
    float used[2];
} ArmAlignInput_t;
typedef struct { float fwd_mm, lat_mm; } ArmCoarseDelta_t;
typedef struct { float theta_deg; int32_t tele_pulse; } ArmFineDelta_t;

ArmAlignStatus_t ArmAlign_ComputeCoarse(const ArmAlignInput_t *in,
    const ArmCoarseCfg_t *cfg, ArmCoarseDelta_t *out);
ArmAlignStatus_t ArmAlign_ComputeFine(const ArmAlignInput_t *in,
    const ArmFineCfg_t *cfg, ArmFineDelta_t *out);

ArmAlignStatus_t ArmAlign_Compute(const ArmAlignCfg_t *cfg,
                                  const ArmAlignVision_t *vision,
                                  ArmAlignDelta_t *out);

#endif
