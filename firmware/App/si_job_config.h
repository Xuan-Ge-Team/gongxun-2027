#ifndef SI_JOB_CONFIG_H
#define SI_JOB_CONFIG_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
    bool valid;
    uint16_t version;
    float max_fwd_mm,max_lat_mm,max_path_mm,max_velocity_mm_s;
    uint32_t max_budget_ms;
} SiLocalLimits_t;
bool SiJobConfig_FreezeLocalLimits(uint16_t version,SiLocalLimits_t *out);
#if defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM
#include "si_job.h"
typedef struct {
    bool valid;
    uint16_t job_profile_id;
    SiJobSpec_t spec;
    ArmWorkProfile_t source_arm,dest_arm;
    SiCheckProfile_t source_check,dest_check;
    float local_velocity_mm_s;
    uint16_t local_limits_version;
    uint16_t family_profile_id; /* 选择组；0=沿用唯一job_profile_id。 */
} SiJobProfile_t;
/* 纯逻辑选择键；不含可被请求改写的标定/机械/视觉数值。
 * 仅SOURCE的index=0表示计划没有物理槽号；仍要求唯一登记项，绝不取首项猜。 */
typedef struct {
    SiStationClass_t cls;
    uint8_t index,field_zone,layer;
} SiJobSlotKey_t;
typedef struct {
    SiJobKind_t kind;
    uint8_t target_class,require_static_stack_commit;
    SiAccountRole_t account_role;
    SiJobSlotKey_t source,dest;
} SiJobSelection_t;
/* 启动阶段绑定只读表；缺省空表。成功后不能换表或在运行期重标定。
 * 本入口是 job/tool 标定表唯一登记点；Mission 工具路径
 * 按 profile_id 经 SiJobConfig_ArmProfileById 直查本表。 */
bool SiJobConfig_Bind(const SiJobProfile_t *profiles,uint16_t count);
/* 竞赛全键空间：机械数据只按端点存一次，在选择时由固定算法构造一个spec。
 * 明细表模式仍可使用Bind；同一启动只绑定一种存储，不热换表。 */
enum {
    SI_CATALOG_RAW = 100, SI_CATALOG_ROUGH_PLACE = 101,
    SI_CATALOG_ROUGH_PICK = 102, SI_CATALOG_TEMP_PLACE = 103,
    SI_CATALOG_STACK = 104,
    SI_EP_RAW_SOURCE = 0,
    SI_EP_DECK_SOURCE_1 = 1, SI_EP_DECK_SOURCE_2, SI_EP_DECK_SOURCE_3,
    SI_EP_DECK_DEST_1, SI_EP_DECK_DEST_2, SI_EP_DECK_DEST_3,
    SI_EP_ROUGH_SOURCE_1, SI_EP_ROUGH_SOURCE_2, SI_EP_ROUGH_SOURCE_3,
    SI_EP_ROUGH_DEST_1, SI_EP_ROUGH_DEST_2, SI_EP_ROUGH_DEST_3,
    SI_EP_TEMP_L1_1, SI_EP_TEMP_L1_2, SI_EP_TEMP_L1_3,
    SI_EP_TEMP_L2_1, SI_EP_TEMP_L2_2, SI_EP_TEMP_L2_3,
    SI_CATALOG_ENDPOINT_COUNT,
    SI_CATALOG_ARM_BASE = 1000, SI_CATALOG_TOOL_BASE = 2000,
    SI_CATALOG_CHECK_BASE = 3000, SI_CATALOG_JOB_BASE = 10000
};
typedef struct {
    bool valid;
    ArmWorkPose_t observe_pose;
    int32_t approach_lift_pulse, local_clear_lift_pulse;
    uint32_t check_lift_delta_pulse;
    float fine_matrix[2][2]; /* 两轴标定：native度/px、tele脉冲/px。 */
    uint16_t scene;
    uint32_t tool_config_id;
    uint32_t follow_predict_demand_ms; /* 只RAW使用，真实下降/闭爪/离盘时间。 */
} SiEndpointCalibration_t;
/* 原料腿（tt_leg）标定行：独立结构不并入19端点行——K增益是mm/px
 * 底盘步进，与端点fine_matrix（native度/px、tele脉冲/px）单位语义不同。 */
typedef struct {
    bool valid;
    int32_t tt_observe_lift_p;   /* b：观察高度。 */
    int32_t tt_predesc_lift_p;   /* P：预降高度（0=不预降）。 */
    int32_t tt_grab_lift_p;      /* Q：抓取接触高度（<=0查询期整行判invalid）。 */
    int32_t tt_rot_tele_p;       /* x：回转外伸工作位（<=0拒）。 */
    int32_t tt_grip_px;          /* W：夹持窗10..80。 */
    float   tt_glat_mm_px;       /* K lat：dy(px)→横移mm（0/NaN/|>10|拒）。 */
    float   tt_gfwd_mm_px;       /* K fwd：dx(px)→前后mm（0/NaN/|>10|拒）。 */
    int32_t tt_swing_lift_p;     /* T：已确认的回转高度。 */
    int32_t tt_home_tele_p;      /* H：车槽放料半径，与原内侧坐标同帧。 */
    int32_t tt_slot_contact_lift_p; /* c：车槽接触高度。 */
    int32_t tt_return_offset_cdeg;  /* p：回槽角微调，不改回转方向。 */
    float   tt_swing_speed_dps;  /* S：电机侧回转速度，30..150度/秒。 */
} SiTtLegCalibration_t;
typedef struct {
    const SiEndpointCalibration_t *endpoints; /* 固定19项，const生命周期覆盖本次运行。 */
    uint8_t endpoint_count;
    const SiTtLegCalibration_t *tt; /* 原料腿标定行；NULL=未登记（不猜值）。 */
} SiJobCatalog_t;
bool SiJobConfig_BindCatalog(const SiJobCatalog_t *catalog);
bool SiJobConfig_BindCompetition(void); /* 唯一生产回填文件si_competition_calibration.inc。 */
/* 原料腿标定行只读查询：Bind后直查，不提供运行期写入口；
 * 未绑定/目录未登记tt行/字段域越界一律false（fail-closed不猜值）。 */
bool SiJobConfig_TtLeg(const SiTtLegCalibration_t **out);
/* 仅 DBG04 FIXED_BASE 组合使用：用同一端点构造器冻结一对静态工位并登记该精确作业。
 * family只允许ROUGH_PLACE/ROUGH_PICK；不接动态RAW或二层用途，不发运动帧。 */
bool SiJobConfig_BindBenchPair(const SiJobCatalog_t *catalog,uint16_t family,
                              const SiJobSelection_t *selection);
/* 工厂用同一已生成端点表，不在别的TU复制或访问私有静态数组。 */
bool SiJobConfig_BindCompetitionBenchPair(uint16_t family,const SiJobSelection_t *selection);
bool SiJobConfig_DestinationSupport(const SiStationId_t *station,
    uint16_t arm_profile_id,int32_t actual_lift_pulse,uint16_t *region_id);
bool SiJobConfig_Select(uint16_t profile,const SiWorkKey_t *work,uint16_t session,
                        uint32_t chassis_generation,SiJobSpec_t *out);
bool SiJobConfig_HasFamily(uint16_t family);
bool SiJobConfig_SelectForPlan(uint16_t family,const SiJobSelection_t *selection,
    const SiWorkKey_t *work,uint16_t session,uint32_t chassis_generation,SiJobSpec_t *out);
bool SiJobConfig_Registered(const SiJobSpec_t *spec);
bool SiJobConfig_ArmProfile(const ArmWorkRequest_t *request,ArmWorkProfile_t *out);
/* 工具路径按 profile_id 直查根表（无需活跃 SiRuntime 快照）。同一 id 多臂
 * 且 cal_version/machine_id/endpoint 不一致 ⇒ 整键拒绝（含糊在登记期消除，
 * 查询期只兜底）。 */
bool SiJobConfig_ArmProfileById(uint16_t profile_id,ArmWorkProfile_t *out);
bool SiJobConfig_CheckProfile(uint16_t profile,SiCheckProfile_t *out);
bool SiJobConfig_MotionLimits(const SiIntent_t *intent,float *velocity,uint16_t *version);
bool SiJobSpec_Same(const SiJobSpec_t *a,const SiJobSpec_t *b,bool include_runtime_identity);
bool SiJobConfig_WellFormed(const SiJobSpec_t *spec);
#endif
#endif
