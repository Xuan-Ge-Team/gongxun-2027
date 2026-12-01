#ifndef APP_NAV_POSE_H
#define APP_NAV_POSE_H
#include "nav_route_types.h"

/* 唯一owner适配现有里程计/IMU，read不能自行发阻塞采样。anchor必须由独立
 * 标定+真实停稳证明；成功返回严格递增pose_epoch，不能用当前坐标当新锚点。 */
typedef struct {
    bool (*read)(uint32_t now_ms, Nav08Pose_t *out);
    bool (*anchor)(uint16_t profile_id, uint32_t now_ms, Nav08Pose_t *out);
} NavPoseSource_t;
void NavPose_Init(void);
bool NavPose_BindSource(const NavPoseSource_t *source);
void NavPose_Tick(uint32_t now_ms);
bool NavPose_BindAnchor(uint16_t anchor_profile_id, uint32_t now_ms);
bool NavPose_Get(Nav08Pose_t *out);
bool NavPose_Find(uint32_t pose_epoch, uint32_t pose_generation, Nav08Pose_t *out);
/* owner专用。相同样本原文重送幂等，不续龄；身份冲突使当前位姿无效。 */
bool NavPose_Offer(const Nav08Pose_t *sample);
void NavPose_Invalidate(void);
#endif
