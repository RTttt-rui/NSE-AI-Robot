#include "chassis_kinematics.h"
#include <math.h>

#define OMNI_COS45 0.70710678118f
#define OMNI_DEG_TO_RAD 0.01745329252f

uint8_t ChassisNavigationToBody(float vx_mps, float vy_mps, ChassisBodyVelocity_s *body)
{
    if (!body) return 0;
    *body = (ChassisBodyVelocity_s){0};
    if (!isfinite(vx_mps) || !isfinite(vy_mps)) return 0;
    body->vx_mm_s = -vx_mps * 1000.0f;
    body->vy_mm_s = -vy_mps * 1000.0f;
    return 1;
}

uint8_t ChassisOmniInverse(const ChassisBodyVelocity_s *body, float lever_mm, float wheel_mm_s[4])
{
    if (!wheel_mm_s) return 0;
    for (unsigned i = 0; i < 4; ++i) wheel_mm_s[i] = 0;
    if (!body || !isfinite(lever_mm) || lever_mm <= 0 ||
        !isfinite(body->vx_mm_s) || !isfinite(body->vy_mm_s) || !isfinite(body->wz_deg_s)) return 0;
    float x = body->vx_mm_s * OMNI_COS45, y = body->vy_mm_s * OMNI_COS45;
    float rotation = body->wz_deg_s * OMNI_DEG_TO_RAD * lever_mm;
    wheel_mm_s[0] = x - y + rotation;
    wheel_mm_s[1] = x + y + rotation;
    wheel_mm_s[2] = -x - y + rotation;
    wheel_mm_s[3] = -x + y + rotation;
    return 1;
}

uint8_t ChassisOmniForward(const float wheel_mm_s[4], float lever_mm, ChassisBodyVelocity_s *body)
{
    if (!body) return 0;
    *body = (ChassisBodyVelocity_s){0};
    if (!wheel_mm_s || !isfinite(lever_mm) || lever_mm <= 0) return 0;
    for (unsigned i = 0; i < 4; ++i) if (!isfinite(wheel_mm_s[i])) return 0;
    body->vx_mm_s = (wheel_mm_s[0] + wheel_mm_s[1] - wheel_mm_s[2] - wheel_mm_s[3]) / (4 * OMNI_COS45);
    body->vy_mm_s = (-wheel_mm_s[0] + wheel_mm_s[1] - wheel_mm_s[2] + wheel_mm_s[3]) / (4 * OMNI_COS45);
    body->wz_deg_s = (wheel_mm_s[0] + wheel_mm_s[1] + wheel_mm_s[2] + wheel_mm_s[3]) /
                     (4 * lever_mm * OMNI_DEG_TO_RAD);
    return 1;
}
