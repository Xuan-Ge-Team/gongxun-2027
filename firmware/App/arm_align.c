/**
 * @file arm_align.c
 * @brief 工具端视觉微调纯算法实现
 */
#include "arm_align.h"

#include <math.h>
#include <stddef.h>
#include <limits.h>
#include <stdbool.h>

static ArmAlignStatus_t planar(const ArmAlignInput_t *in,const ArmPlanarCfg_t *cfg,
                                bool fine,double delta[2])
{
    delta[0]=delta[1]=0.0;
    if(in==NULL || cfg==NULL) { return ARM_ALIGN_INVALID; }
    if(cfg->valid!=1u || cfg->profile_id==0u || cfg->cal_version==0u ||
       cfg->profile_id!=in->profile_id || cfg->cal_version!=in->cal_version ||
       cfg->machine_id!=in->machine_id) { return ARM_ALIGN_UNCALIBRATED; }
    const float values[]={cfg->matrix[0][0],cfg->matrix[0][1],cfg->matrix[1][0],cfg->matrix[1][1],
        cfg->theta_min_deg,cfg->theta_max_deg,cfg->tele_min_pulse,cfg->tele_max_pulse,
        cfg->lift_min_pulse,cfg->lift_max_pulse,cfg->max_dx_px,cfg->max_dy_px,
        cfg->step_limit[0],cfg->step_limit[1],cfg->cumulative_limit[0],cfg->cumulative_limit[1],
        cfg->finish_dx_px,cfg->finish_dy_px,in->theta_deg,in->tele_pulse,in->lift_pulse,
        in->used[0],in->used[1]};
    for(unsigned i=0;i<sizeof(values)/sizeof(values[0]);i++) {
        if(!isfinite(values[i])) { return ARM_ALIGN_INVALID; }
    }
    if(cfg->theta_min_deg>=cfg->theta_max_deg || cfg->tele_min_pulse>=cfg->tele_max_pulse ||
       cfg->lift_min_pulse>=cfg->lift_max_pulse ||
       cfg->finish_dx_px<0 || cfg->finish_dy_px<0 ||
       cfg->max_dx_px<=cfg->finish_dx_px || cfg->max_dy_px<=cfg->finish_dy_px ||
       cfg->max_age_ms==0 || cfg->min_confidence>1000 ||
       in->valid!=1 || in->pose_valid_mask!=7 || in->command_id==0 || in->pose_generation==0 ||
       in->session==0 || in->request_sequence==0 || in->confidence>1000 ||
       in->confidence<cfg->min_confidence) { return ARM_ALIGN_INVALID; }
    for(unsigned i=0;i<2;i++) {
        if(cfg->step_limit[i]<=0 || cfg->cumulative_limit[i]<=0 || in->used[i]<0) {
            return ARM_ALIGN_INVALID;
        }
    }
    double det=(double)cfg->matrix[0][0]*cfg->matrix[1][1]-
               (double)cfg->matrix[0][1]*cfg->matrix[1][0];
    if(!isfinite(det) || det==0) { return ARM_ALIGN_INVALID; }
    if(in->frame_age_ms>cfg->max_age_ms) { return ARM_ALIGN_STALE; }
    if(fabs((double)in->dx_px)>cfg->max_dx_px || fabs((double)in->dy_px)>cfg->max_dy_px ||
       in->theta_deg<cfg->theta_min_deg || in->theta_deg>cfg->theta_max_deg ||
       in->tele_pulse<cfg->tele_min_pulse || in->tele_pulse>cfg->tele_max_pulse ||
       in->lift_pulse<cfg->lift_min_pulse || in->lift_pulse>cfg->lift_max_pulse) {
        return ARM_ALIGN_OUT_OF_DOMAIN;
    }
    if(fabs((double)in->dx_px)<=cfg->finish_dx_px &&
       fabs((double)in->dy_px)<=cfg->finish_dy_px) { return ARM_ALIGN_NO_ACTION; }
    double raw[2],alpha=1.0;
    for(unsigned i=0;i<2;i++) {
        raw[i]=(double)cfg->matrix[i][0]*in->dx_px+(double)cfg->matrix[i][1]*in->dy_px;
        if(!isfinite(raw[i])) { return ARM_ALIGN_INVALID; }
        if(fabs(raw[i])>cfg->step_limit[i]) {
            double ratio=(double)cfg->step_limit[i]/fabs(raw[i]);
            if(ratio<alpha) { alpha=ratio; }
        }
    }
    for(unsigned i=0;i<2;i++) { delta[i]=raw[i]*alpha; }
    if(fine) {
        double cdeg=round(delta[0]*100.0), pulse=round(delta[1]);
        if(!isfinite(cdeg) || cdeg<INT32_MIN || cdeg>INT32_MAX ||
           !isfinite(pulse) || pulse<INT32_MIN || pulse>INT32_MAX) { return ARM_ALIGN_INVALID; }
        delta[0]=cdeg/100.0; delta[1]=pulse;
    }
    if(delta[0]==0.0 && delta[1]==0.0) { return ARM_ALIGN_INVALID; } /* resolution insufficient */
    for(unsigned i=0;i<2;i++) {
        if(fabs(delta[i])>cfg->step_limit[i]) { return ARM_ALIGN_INVALID; } /* rounded step overflow */
        if((double)in->used[i]+fabs(delta[i])>cfg->cumulative_limit[i]) {
            return ARM_ALIGN_OUT_OF_DOMAIN; /* budget exhausted is not recoarse permission */
        }
    }
    if(fine && ((double)in->theta_deg+delta[0]<cfg->theta_min_deg ||
       (double)in->theta_deg+delta[0]>cfg->theta_max_deg ||
       (double)in->tele_pulse+delta[1]<cfg->tele_min_pulse ||
       (double)in->tele_pulse+delta[1]>cfg->tele_max_pulse)) {
        return ARM_ALIGN_NEEDS_RECOARSE;
    }
    return ARM_ALIGN_OK;
}

ArmAlignStatus_t ArmAlign_ComputeCoarse(const ArmAlignInput_t *in,
    const ArmCoarseCfg_t *cfg,ArmCoarseDelta_t *out)
{
    if(out==NULL) { return ARM_ALIGN_INVALID; }
    *out=(ArmCoarseDelta_t){0};
    double d[2];
    ArmAlignStatus_t status=planar(in,cfg,false,d);
    if(status==ARM_ALIGN_OK) {
        float fwd=(float)d[0],lat=(float)d[1];
        if(!isfinite(fwd) || !isfinite(lat) || (fwd==0 && lat==0)) { return ARM_ALIGN_INVALID; }
        out->fwd_mm=fwd; out->lat_mm=lat;
    }
    return status;
}

ArmAlignStatus_t ArmAlign_ComputeFine(const ArmAlignInput_t *in,
    const ArmFineCfg_t *cfg,ArmFineDelta_t *out)
{
    if(out==NULL) { return ARM_ALIGN_INVALID; }
    *out=(ArmFineDelta_t){0};
    double d[2];
    ArmAlignStatus_t status=planar(in,cfg,true,d);
    if(status==ARM_ALIGN_OK) { out->theta_deg=(float)d[0]; out->tele_pulse=(int32_t)d[1]; }
    return status;
}

static float absf_local(float v)
{
    return v < 0.0f ? -v : v;
}

static float clamp_abs(float v, float limit)
{
    if (v > limit) { return limit; }
    if (v < -limit) { return -limit; }
    return v;
}

ArmAlignStatus_t ArmAlign_ComputeFineLegacy(const ArmAlignFineCfg_t *cfg,
                                     const ArmAlignVision_t *vision,
                                     const ArmAlignFineContext_t *context,
                                     ArmAlignFineDelta_t *out)
{
    if (out == NULL) { return ARM_ALIGN_INVALID; }
    *out = (ArmAlignFineDelta_t){0};
    if (cfg == NULL || vision == NULL || context == NULL) { return ARM_ALIGN_INVALID; }
    if (cfg->calibrated != 1u || cfg->cal_version == 0u ||
        cfg->cal_version != context->cal_version || cfg->machine_id != context->machine_id) {
        return ARM_ALIGN_UNCALIBRATED;
    }
    const float values[] = {
        cfg->matrix[0][0], cfg->matrix[0][1], cfg->matrix[1][0], cfg->matrix[1][1],
        cfg->deadzone_px, cfg->max_dx_px, cfg->max_dy_px, cfg->max_theta_step_deg,
        cfg->max_tele_step_pulse, cfg->step_scale, cfg->theta_min_deg, cfg->theta_max_deg,
        cfg->tele_min_pulse, cfg->tele_max_pulse, context->theta_deg, context->tele_pulse,
        context->theta_budget_deg, context->tele_budget_pulse
    };
    for (unsigned i = 0u; i < sizeof(values) / sizeof(values[0]); ++i) {
        if (!isfinite(values[i])) { return ARM_ALIGN_INVALID; }
    }
    if (cfg->deadzone_px < 0.0f || cfg->max_dx_px <= cfg->deadzone_px ||
        cfg->max_dy_px <= cfg->deadzone_px || cfg->max_theta_step_deg <= 0.0f ||
        cfg->max_tele_step_pulse <= 0.0f || cfg->step_scale <= 0.0f || cfg->step_scale > 1.0f ||
        cfg->theta_min_deg >= cfg->theta_max_deg || cfg->tele_min_pulse >= cfg->tele_max_pulse ||
        context->theta_budget_deg < 0.0f || context->tele_budget_pulse < 0.0f ||
        cfg->max_age_ms == 0u || cfg->min_confidence > 1000u) {
        return ARM_ALIGN_INVALID;
    }
    /* 质量/病态判定由标定工具完成；此处至少拒绝退化或数值溢出的矩阵。 */
    const double det = (double)cfg->matrix[0][0] * cfg->matrix[1][1] -
                       (double)cfg->matrix[0][1] * cfg->matrix[1][0];
    if (!isfinite(det) || det == 0.0) { return ARM_ALIGN_INVALID; }
    if (vision->valid != 1u || vision->confidence > 1000u ||
        vision->confidence < cfg->min_confidence) { return ARM_ALIGN_INVALID; }
    if (vision->frame_age_ms > cfg->max_age_ms) { return ARM_ALIGN_STALE; }
    const float dx = (float)vision->dx_px, dy = (float)vision->dy_px;
    if (absf_local(dx) > cfg->max_dx_px || absf_local(dy) > cfg->max_dy_px ||
        context->theta_deg < cfg->theta_min_deg || context->theta_deg > cfg->theta_max_deg ||
        context->tele_pulse < cfg->tele_min_pulse || context->tele_pulse > cfg->tele_max_pulse) {
        return ARM_ALIGN_OUT_OF_DOMAIN;
    }
    if (absf_local(dx) <= cfg->deadzone_px && absf_local(dy) <= cfg->deadzone_px) {
        return ARM_ALIGN_NO_ACTION;
    }
    const float theta = cfg->matrix[0][0] * dx + cfg->matrix[0][1] * dy;
    const float tele = cfg->matrix[1][0] * dx + cfg->matrix[1][1] * dy;
    if (!isfinite(theta) || !isfinite(tele)) { return ARM_ALIGN_INVALID; }
    float alpha = cfg->step_scale;
    if (absf_local(theta) > cfg->max_theta_step_deg) {
        const float ratio = cfg->max_theta_step_deg / absf_local(theta);
        if (ratio < alpha) { alpha = ratio; }
    }
    if (absf_local(tele) > cfg->max_tele_step_pulse) {
        const float ratio = cfg->max_tele_step_pulse / absf_local(tele);
        if (ratio < alpha) { alpha = ratio; }
    }
    const float dtheta = alpha * theta, dtele = alpha * tele;
    /* 余量/范围不足明确退回上层，不把机械边界当作独立单轴裁剪器。 */
    if (absf_local(dtheta) > context->theta_budget_deg ||
        absf_local(dtele) > context->tele_budget_pulse ||
        context->theta_deg + dtheta < cfg->theta_min_deg ||
        context->theta_deg + dtheta > cfg->theta_max_deg ||
        context->tele_pulse + dtele < cfg->tele_min_pulse ||
        context->tele_pulse + dtele > cfg->tele_max_pulse) {
        return ARM_ALIGN_NEEDS_RECOARSE;
    }
    out->dtheta_deg = dtheta;
    out->dtele_pulse = dtele;
    out->alpha = alpha;
    return alpha < 1.0f ? ARM_ALIGN_LIMITED : ARM_ALIGN_OK;
}

ArmAlignStatus_t ArmAlign_Compute(const ArmAlignCfg_t *cfg,
                                  const ArmAlignVision_t *vision,
                                  ArmAlignDelta_t *out)
{
    if (out == NULL) { return ARM_ALIGN_INVALID; }
    out->dtheta_deg = 0.0f;
    out->dlift_pulse = 0.0f;
    out->dtele_pulse = 0.0f;
    if (cfg == NULL || vision == NULL) { return ARM_ALIGN_INVALID; }

    if (vision->valid == 0u || vision->confidence < cfg->min_confidence) {
        return ARM_ALIGN_INVALID;
    }
    if (vision->frame_age_ms > cfg->max_age_ms) {
        return ARM_ALIGN_STALE;
    }
    if (cfg->calibrated == 0u) {
        return ARM_ALIGN_UNCALIBRATED;
    }
    if (!isfinite(cfg->dtheta_per_px) ||
        !isfinite(cfg->dlift_per_px) ||
        !isfinite(cfg->dtele_per_px) ||
        !isfinite(cfg->deadzone_px) ||
        !isfinite(cfg->max_theta_step_deg) ||
        !isfinite(cfg->max_lift_step_pulse) ||
        !isfinite(cfg->max_tele_step_pulse) ||
        cfg->deadzone_px < 0.0f || cfg->max_theta_step_deg <= 0.0f ||
        cfg->max_lift_step_pulse <= 0.0f || cfg->max_tele_step_pulse <= 0.0f) {
        return ARM_ALIGN_INVALID;
    }

    const float dx = (float)vision->dx_px;
    const float dy = (float)vision->dy_px;
    if (absf_local(dx) <= cfg->deadzone_px &&
        absf_local(dy) <= cfg->deadzone_px) {
        return ARM_ALIGN_NO_ACTION;
    }

    float raw_theta = cfg->dtheta_per_px * dx;
    float raw_lift = cfg->dlift_per_px * dy;
    float raw_tele = cfg->dtele_per_px * dx;
    if (!isfinite(raw_theta) || !isfinite(raw_lift) || !isfinite(raw_tele)) {
        return ARM_ALIGN_INVALID;
    }
    const float limited_theta = clamp_abs(raw_theta, cfg->max_theta_step_deg);
    const float limited_lift = clamp_abs(raw_lift, cfg->max_lift_step_pulse);
    const float limited_tele = clamp_abs(raw_tele, cfg->max_tele_step_pulse);

    out->dtheta_deg = limited_theta;
    out->dlift_pulse = limited_lift;
    out->dtele_pulse = limited_tele;

    if (limited_theta != raw_theta ||
        limited_lift != raw_lift ||
        limited_tele != raw_tele) {
        return ARM_ALIGN_LIMITED;
    }
    return ARM_ALIGN_OK;
}
