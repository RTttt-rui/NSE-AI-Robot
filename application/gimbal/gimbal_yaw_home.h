#ifndef GIMBAL_YAW_HOME_H
#define GIMBAL_YAW_HOME_H

#include <math.h>
#include <stdint.h>

/* Pure state/geometry helpers; no HAL, RTOS or motor I/O. */
typedef enum
{
    YAW_HOME_WAIT = 0,
    YAW_HOME_SEEK,
    YAW_HOME_READY,
    YAW_HOME_FAULT,
} GimbalYawHomeState;

typedef struct
{
    uint16_t center_ecd;
    float encoder_to_imu_dir;
    float tolerance_ecd;
    float settle_speed_rad_s;
    float start_delay_ms;
    float settle_ms;
    float timeout_ms;
} GimbalYawHomeConfig;

typedef struct
{
    GimbalYawHomeState state;
    float imu_zero_deg;
    float feedback_deg;
    float wait_since_ms;
    float seek_since_ms;
    float settled_since_ms;
    uint8_t waiting;
    uint8_t settling;
} GimbalYawHome;

static inline float GimbalYawWrapDegrees(float angle)
{
    angle = fmodf(angle, 360.0f);
    if (angle > 180.0f) angle -= 360.0f;
    if (angle < -180.0f) angle += 360.0f;
    return angle;
}

/* Signed shortest displacement FROM center; 8191 -> 0 is one encoder count. */
static inline int32_t GimbalYawEncoderDelta(uint16_t ecd, uint16_t center)
{
    int32_t delta = (int32_t)ecd - (int32_t)center;
    if (delta > 4096) delta -= 8192;
    if (delta < -4096) delta += 8192;
    return delta;
}

static inline void GimbalYawHomeUpdate(GimbalYawHome *home,
                                       const GimbalYawHomeConfig *config,
                                       float now_ms, uint8_t active,
                                       uint8_t feedback_valid, uint16_t ecd,
                                       float imu_yaw_deg, float gyro_rad_s)
{
    if (home->state == YAW_HOME_READY)
    {
        /* After homing the encoder never changes the inertial zero. */
        home->feedback_deg = imu_yaw_deg - home->imu_zero_deg;
        return;
    }
    if (home->state == YAW_HOME_FAULT)
        return; // Latched until reboot; no uncommanded retry.

    if (!active || !feedback_valid || ecd >= 8192u ||
        !isfinite(imu_yaw_deg) || !isfinite(gyro_rad_s))
    {
        home->state = YAW_HOME_WAIT;
        home->waiting = home->settling = 0u;
        return;
    }

    float delta = (float)GimbalYawEncoderDelta(ecd, config->center_ecd);
    home->feedback_deg = delta * (360.0f / 8192.0f) * config->encoder_to_imu_dir;
    home->imu_zero_deg = imu_yaw_deg - home->feedback_deg;

    if (home->state == YAW_HOME_WAIT)
    {
        if (!home->waiting)
        {
            home->waiting = 1u;
            home->wait_since_ms = now_ms;
        }
        if (now_ms - home->wait_since_ms < config->start_delay_ms)
            return;
        home->state = YAW_HOME_SEEK;
        home->seek_since_ms = now_ms;
    }

    if (fabsf(delta) <= config->tolerance_ecd &&
        fabsf(gyro_rad_s) <= config->settle_speed_rad_s)
    {
        if (!home->settling)
        {
            home->settling = 1u;
            home->settled_since_ms = now_ms;
        }
        if (now_ms - home->settled_since_ms >= config->settle_ms)
        {
            /* Preserve the remaining encoder error: zero denotes exactly 2600,
             * rather than whichever count happened to satisfy the tolerance. */
            home->state = YAW_HOME_READY;
            return;
        }
    }
    else
        home->settling = 0u;

    if (now_ms - home->seek_since_ms >= config->timeout_ms)
        home->state = YAW_HOME_FAULT;
}

/* Rotate only the world yaw origin: q_centered = Rz(-zero) * q_raw.
 * Works in place; preserves pitch/roll, quaternion norm and body gyro. */
static inline void GimbalYawCenterQuaternion(float q[4], float zero_deg)
{
    float half = GimbalYawWrapDegrees(zero_deg) * (0.017453292519943295f * 0.5f);
    float c = cosf(half), s = sinf(half);
    float w = q[0], x = q[1], y = q[2], z = q[3];
    q[0] = c * w + s * z;
    q[1] = c * x + s * y;
    q[2] = c * y - s * x;
    q[3] = c * z - s * w;
}

#endif
