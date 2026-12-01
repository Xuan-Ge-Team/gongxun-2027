/**
 * @file field_nav.h
 * @brief A_FIELD_LIGHT 轻量化位姿估计 + 折线拐点/固定路线非阻塞执行器
 *
 * 特点：
 *   1. 位姿融合采用 Odom_GetTotalWheelMm + HWT_GetYawDeg；
 *      缺轮拍保留基准于下拍合并积分，单帧异常跳过，绝不永久 revoke 或丢失位移；
 *   2. 底层调用非阻塞 Motion_Route* 核（支持柔停、并行展臂、遇阻随时 Cancel 切折线）；
 *   3. use_lidar_nav=0 走固定路线/直走，=1 走 0x50/0x51 雷达折线 3 步直连。
 */
#ifndef APP_FIELD_NAV_H
#define APP_FIELD_NAV_H

#include <stdint.h>
#include <stdbool.h>
#include "motion_route.h"

typedef enum {
    FNAV_IDLE = 0,
    FNAV_RUNNING,
    FNAV_DONE,
    FNAV_FAILED,
} FieldNavState_t;

typedef struct {
    MotionRouteKind_t kind;
    float dist_mm;      /* STRAIGHT/LATERAL/MOVE/MTURN */
    float lat_mm;       /* MOVE */
    float angle_deg;    /* TURN/MTURN */
    float speed_mm_s;   /* >0 for translation */
} FieldLeg_t;

typedef struct {
    float x_mm;
    float y_mm;
    float yaw_deg;      /* 场地系航向，[-180, 180) */
} FieldPose_t;

/* 初始化并绑定 Motion_Route 配置与运动参数 */
void FieldNav_Init(void);

/* 设置当前场地系位姿（发车或 fm=step 跳转时调用） */
void FieldNav_SetPose(float x_mm, float y_mm, float yaw_deg);
void FieldNav_GetPose(FieldPose_t *out);
void FieldNav_ClampPoseAtRaw(void);
/* 工位视觉对准（2号圆环/转盘圆弧）收敛后，将里程计位姿重锚定到该工位真实物理坐标，清零跨程累积打滑 */
void FieldNav_ReanchorStation(float true_x_mm, float true_y_mm);

/* 实时切换是否启用雷达 0x50/0x51 避障 */
void FieldNav_SetUseLidar(bool enable);
bool FieldNav_GetUseLidar(void);

/* 赛前+补扫期开放建图保存障碍(false)；补扫结束后锁定地图(true)，保留既有障碍并忽略行进期新漂移噪点 */
void FieldNav_SetMapLocked(bool locked);
bool FieldNav_GetMapLocked(void);

/* fm=spd：导航直行速度现场可调（100..1000 mm/s），改的是构造腿时的速度值 */
float FieldNav_Speed(void);
bool FieldNav_SetSpeed(float mm_s);
/* fm=wmax：原地转向角速度上限（rad/s），0.6..2.2 */
bool FieldNav_SetTurnWMax(float rad_s);
float FieldNav_TurnWMax(void);
/* fm=turn <kp>,<kd>：原地转比例增益与角速度阻尼（现场免重烧可调，随时退回 0.04,0） */
bool  FieldNav_SetTurnPd(float kp, float kd);
float FieldNav_TurnKp(void);
float FieldNav_OmegaKd(void);
/* 把底盘直行的航向基准锁到工位走廊标准角（场地系，度）：工作区切环前调用，
 * 之后 MOTION_ROUTE_STRAIGHT 沿该角做纯纵向直线。 */
void FieldNav_LockCorridorYaw(float std_yaw_deg);

/* 方式 A：执行固定腿数组（如出区斜切补扫、或无避障时的固定路线） */
bool FieldNav_StartFixedLegs(const FieldLeg_t *legs, uint8_t count,
                             float end_x_mm, float end_y_mm, float end_yaw_deg,
                             uint32_t now_ms);

/* 若 goal_yaw_deg 绝对值 > 360°（如下方哨兵），到达目标点后跳过末端原地转向 */
#define FIELD_NAV_SKIP_YAW_DEG  999.0f

/* 方式 B：导航到目标位姿（use_lidar=1 走 0x50/0x51 折线；=0 或超时/失败时自动退回固定腿或直走） */
bool FieldNav_StartGoTo(float goal_x_mm, float goal_y_mm, float goal_yaw_deg,
                        const FieldLeg_t *fallback_legs, uint8_t fallback_count,
                        uint32_t now_ms);

/* 从当前位姿重试当前导航（雷达模式保留备援并重请求 0x51；固定腿模式从失败的当腿继续，不从头重放） */
bool FieldNav_RetryCurrent(uint32_t now_ms);

/* 立刻退回当前目标对应的固定路线（车已离开段起点时构造当前位姿直走+转向，绝不从半途重放全程固定腿） */
bool FieldNav_FallbackToFixed(uint32_t now_ms);

/* 安全中止当前底盘运动并回 IDLE */
void FieldNav_Abort(void);

/* 每拍（30ms）由 X42Task 调用（now_ms 必须用 BSP_Time_GetMs） */
void FieldNav_Tick(uint32_t now_ms);

FieldNavState_t FieldNav_State(void);
bool            FieldNav_IsOutOfBounds(void);
void            FieldNav_ClearOutOfBounds(void);
uint8_t FieldNav_ReqId(void);
uint8_t FieldNav_WpIndex(void);
uint8_t FieldNav_WpCount(void);

#endif /* APP_FIELD_NAV_H */
