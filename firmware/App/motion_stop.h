#ifndef APP_MOTION_STOP_H
#define APP_MOTION_STOP_H

#include "motion_geom.h"

/* Command-space terminal stop. Not a measured chassis braking model.
 * q(u)=1-10u^3+15u^4-6u^5, integral(q,0..1)=1/2.
 * Peak |dq/du|=1.875; peak |d2q/du2|=10/sqrt(3).
 * This bounds acceleration/jerk INSIDE the tail, not across its entry.
 */
#define MOTION_SOFT_STOP_MAX_S 3.0f

static inline float MotionStop_Duration(float speed, float accel, float jerk)
{
    if (!(speed >= 0.0f && speed < 1.0e20f) ||
        !(accel > 0.0f && accel < 1.0e20f) ||
        !(jerk > 0.0f && jerk < 1.0e20f)) { return -1.0f; }
    const float ta = 1.875f * speed / accel;
    const float tj = MotionGeom_Sqrt(5.773503f * speed / jerk);
    return ta > tj ? ta : tj;
}

static inline float MotionStop_Scale(float elapsed_s, float duration_s)
{
    if (!(duration_s > 0.0f)) { return 0.0f; }
    if (!(elapsed_s > 0.0f)) { return 1.0f; }
    if (elapsed_s >= duration_s) { return 0.0f; }
    const float u = elapsed_s / duration_s;
    const float r = 1.0f - u;
    const float q = r*r*r * (1.0f + 3.0f*u + 6.0f*u*u);
    return q < 0.0f ? 0.0f : (q > 1.0f ? 1.0f : q);
}

static inline float MotionStop_Preview(float speed, float duration_s)
{
    return (speed > 0.0f && duration_s > 0.0f) ? 0.5f * speed * duration_s : 0.0f;
}

#endif
