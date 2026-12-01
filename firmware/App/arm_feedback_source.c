#include "arm_feedback_source.h"
#include "x42.h"
#include "dm4310.h"
#include "stm32f4xx_hal.h"
#include <math.h>
#include <limits.h>
#include <string.h>

/* 反馈锚在本次绑定后固定。异常读数不是新机械基准，不能拿显示连续冒充实际连续。 */
static struct {
    ArmFeedbackSourceConfig_t cfg;
    ArmFeedbackSourceError_t last_error,first_anchor_error;
    uint8_t anchor_mask,fail_streak[2];
    uint32_t bad_seq[2];
    bool bound,have_last,cache_linear;
    Arm03Feedback_t last; /* 只保存真实有效帧的原值/原时间/原代次，不推算位置。 */
} source;
static bool fault(ArmFeedbackSourceError_t error,uint8_t revoke)
{
    source.anchor_mask=(uint8_t)(source.anchor_mask & ~revoke);
    source.last_error=error;
    if(revoke && source.first_anchor_error==ARM_FEEDBACK_OK) { source.first_anchor_error=error; }
    return false;
}
static bool config_valid(const ArmFeedbackSourceConfig_t *c)
{
    if(!c || !c->valid || !c->theta_origin_verified || !c->controller_epoch ||
       !c->cal_version || !c->theta_accepted_status_mask ||
       !isfinite(c->theta_offset_deg) || (c->theta_sign!=1 && c->theta_sign!=-1) ||
       !isfinite(c->theta_lo_deg) || !isfinite(c->theta_hi_deg) || c->theta_lo_deg>=c->theta_hi_deg) { return false; }
    uint64_t epoch=0u;
    if(!Arm03_GetControlEpoch(&epoch) || epoch!=c->controller_epoch) { return false; }
    for(unsigned i=0;i<2;i++) {
        const Arm03PositionCal *p=&c->linear[i];
        int32_t pulse;
        if(p->anchor_count<-(int64_t)UINT32_MAX || p->anchor_count>(int64_t)UINT32_MAX) { return false; }
        uint64_t mag=(uint64_t)(p->anchor_count<0?-p->anchor_count:p->anchor_count);
        if(mag>UINT32_MAX || p->cal_version!=c->cal_version ||
           !Arm03Position_Convert(p,c->controller_epoch,p->motor_epoch,p->anchor_count<0,(uint32_t)mag,&pulse) ||
           pulse!=p->anchor_pulse) { return false; }
    }
    return true;
}
bool ArmFeedbackSource_BindOnce(const ArmFeedbackSourceConfig_t *c)
{
    if(source.bound || !config_valid(c)) { return false; }
    source.cfg=*c; source.bound=true; source.anchor_mask=7; source.have_last=false;
    return true;
}
static bool raw_copy(unsigned index,X42PositionDiag_t *out)
{
    const volatile X42PositionDiag_t *p=&g_x42_position_diag[index];
    uint32_t before=p->seq;
    if(before&1) { return false; }
    *out=*p;
    return p->seq==before;
}
static bool bad_linear(unsigned i,const X42PositionDiag_t *raw,ArmFeedbackSourceError_t error)
{
    if(!source.bound) { return fault(error,0u); }
    /* 同一发布帧被就绪/点动/检查复读，只算一次坏帧，不按Getter调用次数撤锚。 */
    if(source.fail_streak[i]==0u || source.bad_seq[i]!=raw->seq) {
        source.bad_seq[i]=raw->seq;
        if(source.fail_streak[i]<2u) { source.fail_streak[i]++; }
    }
#if GC1_ARM_POSE_SAMPLING
    /* 采样只依赖当前真实读数：单帧坏读当拍拒收即可，下一拍新鲜位置
     * 读数会恢复；不把一次通信抖动升级成撤锚停机。 */
    source.cache_linear=true;
    return fault(error,0u);
#else
    source.cache_linear=source.fail_streak[i]<2u;
    return fault(error,source.fail_streak[i]>=2u?(uint8_t)(2u<<i):0u);
#endif
}
static bool linear_step_possible(unsigned i,const X42PositionDiag_t *raw,int32_t pulse)
{
    if(!source.bound || !source.have_last) { return true; }
    /* 实际采样落在请求开始～应答结束之间；用最大可能间隔，避免通信延迟
     * 被误当成机构不可能位移。快照帧龄仍保留原请求开始时刻，不续命。 */
    const uint32_t dt=raw->attempted_ms-source.last.sampled_ms[i+1u];
    if(dt>=UINT32_C(0x80000000)) { return false; }
    const uint32_t rpm=i==0u?ARM_LIFT_SPEED_RPM:ARM_TELE_SPEED_RPM;
    const uint32_t tol=i==0u?ARM_LIFT_TOL_PULSE:ARM_TELE_TOL_PULSE;
    /* 沿已用 RPM、3200p/rev 和位置容差计算允许位移上限。 */
    const uint64_t limit=((uint64_t)rpm*ARM_POSITION_PULSES_PER_REV*dt+59999u)/60000u+tol;
    const int64_t delta=(int64_t)pulse-(i==0u?source.last.lift_pulse:source.last.tele_pulse);
    return (uint64_t)(delta<0?-delta:delta)<=limit;
}
static bool read_axes(const ArmFeedbackSourceConfig_t *c,Arm03Feedback_t *out,
                      X42PositionDiag_t *tele)
{
    const uint32_t now=HAL_GetTick();
    source.cache_linear=false;
#if !GC1_ARM_POSE_SAMPLING
    /* 普通业务只发布已确认的标准native框架；SAMPLER可在确认前读raw做登记。 */
    if (!DM_PositionFrameConfirmed()) { return fault(ARM_FEEDBACK_CONFIG,0u); }
#endif
    DmFeedbackSnapshot_t theta;
    if(!DM_GetFeedbackSnapshot(&theta) || !theta.valid || !theta.generation ||
       !isfinite(theta.theta_deg) || theta.motor_status>15 ||
       !(c->theta_accepted_status_mask & (1u<<theta.motor_status))) { return fault(ARM_FEEDBACK_WIRE,0); }
    if(now-theta.sampled_ms>ARM_FEEDBACK_MAX_AGE_MS) { return fault(ARM_FEEDBACK_STALE,0); }
    const float q=theta.theta_deg*c->theta_sign+c->theta_offset_deg;
    if(!isfinite(q) || q<c->theta_lo_deg || q>c->theta_hi_deg) { return fault(ARM_FEEDBACK_RANGE,0); }
    Arm03Feedback_t f={.theta_deg=q,.valid_mask=7,.origin_mask=7};
    f.sampled_ms[0]=theta.sampled_ms; f.generation[0]=theta.generation;
    int32_t *positions[2]={&f.lift_pulse,&f.tele_pulse};
    for(unsigned i=0;i<2;i++) {
        X42PositionDiag_t raw;
        if(!raw_copy(i,&raw) || raw.seq==0u) { source.cache_linear=true; return false; }
        if(!raw.valid || raw.addr!=i+5u || raw.read_status!=MOTOR_BUS_OK || !raw.generation) {
            return bad_linear(i,&raw,ARM_FEEDBACK_WIRE);
        }
        if(now-raw.read_started_ms>ARM_FEEDBACK_MAX_AGE_MS ||
           raw.attempted_ms-raw.read_started_ms>=UINT32_C(0x80000000)) { return fault(ARM_FEEDBACK_STALE,0); }
        int32_t pulse=0;
        if(!Arm03Position_Convert(&c->linear[i],c->controller_epoch,
                c->linear[i].motor_epoch,raw.sign,raw.magnitude,&pulse) ||
           !linear_step_possible(i,&raw,pulse)) { return bad_linear(i,&raw,ARM_FEEDBACK_RANGE); }
        source.fail_streak[i]=0u;
        *positions[i]=pulse;
        f.sampled_ms[i+1u]=raw.read_started_ms; f.generation[i+1u]=raw.generation;
        if(i==1u && tele) { *tele=raw; }
    }
    *out=f;
    if(source.bound) { source.last=f; source.have_last=true; }
    source.last_error=ARM_FEEDBACK_OK;
    return true;
}
bool ArmFeedbackSource_ReadAxes(Arm03Feedback_t *out)
{
    if(!out) { return false; }
    memset(out,0,sizeof(*out));
    if(!source.bound || source.anchor_mask!=7u) { return false; }
    if(read_axes(&source.cfg,out,NULL)) { return true; }
    if(source.anchor_mask!=7u || !source.have_last || !source.cache_linear) { return false; }
    for(unsigned i=0;i<3u;i++) {
        if(HAL_GetTick()-source.last.sampled_ms[i]>ARM_FEEDBACK_MAX_AGE_MS) { return false; }
    }
    /* 单次坏包复用原300ms内的实际快照；时间/代次不续命，不能据它伪造新到位。 */
    *out=source.last;
    return true;
}
bool ArmFeedbackSource_ConfirmThetaFrame(int32_t turns)
{
    DmFeedbackSnapshot_t theta;
#if GC1_DBG04_MODE == 1
    /* DM 只在收到命令时才回帧，空闲绑定可能因帧龄>300ms 被拒。
     * 这里只要求"曾有过有效快照"——绑帧只是声明坐标，不改采样时刻/代次。 */
    if (!DM_GetFeedbackSnapshot(&theta) || !theta.valid) { return false; }
#else
    if (!DM_GetFeedbackSnapshot(&theta) || !theta.valid ||
        (uint32_t)(HAL_GetTick()-theta.sampled_ms)>ARM_FEEDBACK_MAX_AGE_MS) { return false; }
#endif
    const int32_t old=DM_PositionFrameTurns();
    if (!DM_BindPositionFrame(turns)) { return false; }
    /* 同一旧样本仅改坐标表达，原采样时刻/代次不变；不碰线性轴的原点。 */
    if (source.have_last) {
        source.last.theta_deg -= (float)(turns-old)*360.0f*source.cfg.theta_sign;
    }
    return true;
}

bool ArmFeedbackSource_BindBootOnce(const ArmFeedbackSourceConfig_t *c)
{
    if(source.bound || !c) { return false; }
    X42PositionDiag_t raw,checked;
    if(!raw_copy(1,&raw)) { return false; }
    int64_t count=raw.sign?-(int64_t)raw.magnitude:(int64_t)raw.magnitude;
    /* Arm03绝对命令原点接口为int32；不可截断超域原始计数。 */
    if(count<INT32_MIN || count>INT32_MAX) { return false; }
    ArmFeedbackSourceConfig_t boot=*c;
    boot.linear[1].anchor_count=count;
    boot.linear[1].anchor_pulse=0;
    boot.linear[1].anchor_verified=true;
    if(!config_valid(&boot)) { return false; }
    Arm03Feedback_t axes;
    if(!read_axes(&boot,&axes,&checked) || checked.seq!=raw.seq ||
       checked.generation!=raw.generation || checked.sign!=raw.sign ||
       checked.magnitude!=raw.magnitude) { return false; }
    /* 当前Arm03绝对坐标换算固定25/512且正向；不同换算不能只改反馈而错发命令。 */
    if((uint64_t)boot.linear[1].pulse_numerator*512u !=
       (uint64_t)boot.linear[1].count_denominator*25u || boot.linear[1].direction!=1 ||
       !Arm03_RebaseTeleCache(0,(int32_t)count)) { return false; }
    source.cfg=boot; source.bound=true; source.anchor_mask=7;
    source.last=axes; source.have_last=true;
    source.first_anchor_error=ARM_FEEDBACK_OK; source.last_error=ARM_FEEDBACK_OK;
    return true;
}
ArmFeedbackSourceError_t ArmFeedbackSource_GetError(void)
{
    /* 绑定前read_axes也会给出POWER/WIRE/STALE/RANGE；保留真实卡点供现场定位。 */
    if(!source.bound && source.last_error==ARM_FEEDBACK_OK) { return ARM_FEEDBACK_CONFIG; }
    return source.first_anchor_error!=ARM_FEEDBACK_OK?source.first_anchor_error:source.last_error;
}
