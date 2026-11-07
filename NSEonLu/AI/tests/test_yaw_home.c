/* Host test: gcc -std=c11 -O2 -Wall -Wextra -Werror
 * AI/tests/test_yaw_home.c -lm -o build/test_yaw_home.exe */
#include "../../application/gimbal/gimbal.h"
#include "../../modules/imu/gimbal_frame.h"
#include <assert.h>
#include <stdio.h>

static const GimbalYawHomeConfig config = {
    .center_ecd = 2600u, .encoder_to_imu_dir = 1.0f,
    .tolerance_ecd = 23u,
    .start_delay_ms = 500.0f, .settle_ms = 100.0f,
};

static void near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.0002f);
}

static void update(GimbalYawHome *home, float time, uint8_t active, uint8_t valid,
                   uint16_t ecd, float yaw, float speed)
{
    GimbalYawHomeUpdate(home, &config, time, active, valid, ecd, yaw, speed);
}

static void test_start_and_finish(void)
{
    GimbalYawHome home = {0};
    update(&home, 0, 1, 0, 0, 0, 0); // Never use zero-initialized CAN memory.
    update(&home, 100, 0, 1, 3000, 15, 0); // ZERO_FORCE overrides homing.
    assert(home.state == YAW_HOME_WAIT && !home.waiting);
    update(&home, 200, 1, 1, 3000, 15, 0);
    update(&home, 699, 1, 1, 3000, 15, 0);
    assert(home.state == YAW_HOME_WAIT);
    update(&home, 700, 1, 1, 3000, 15, 0);
    assert(home.state == YAW_HOME_SEEK);
    near(home.feedback_deg, 400 * 360.0f / 8192.0f);

    update(&home, 900, 1, 1, 2600, -2, 0.2f); // Encoder dwell begins; no gyro threshold.
    update(&home, 999, 1, 1, 2605, -3, 0.2f);
    assert(home.state == YAW_HOME_SEEK && home.settling);
    update(&home, 1350, 1, 1, 2650, -3, 0); // Leaving the band resets dwell time.
    assert(!home.settling);
    update(&home, 1400, 1, 1, 2603, -3.5f, 0.01f);
    update(&home, 1499, 1, 1, 2601, -3.6f, 0.01f);
    assert(home.state == YAW_HOME_SEEK);
    update(&home, 1500, 1, 1, 2600, -3.6f, 0.01f);
    assert(home.state == YAW_HOME_READY);
    near(home.imu_zero_deg, -3.6f);
    near(home.feedback_deg, 0);

    // Completed home ignores later encoder changes, mode enables and pauses.
    update(&home, 2000, 1, 1, 5000, 6.4f, 0.3f);
    near(home.feedback_deg, 10);
    update(&home, 2100, 0, 1, 8000, 16.4f, 0);
    update(&home, 2300, 1, 1, 100, 26.4f, 0);
    assert(home.state == YAW_HOME_READY);
    near(home.imu_zero_deg, -3.6f);
    near(home.feedback_deg, 30);
    update(&home, 2400, 1, 0, 0, 26.4f, 0); // Loss cannot silently recalibrate zero.
    assert(home.state == YAW_HOME_READY);
    near(home.imu_zero_deg, -3.6f);
}

static void test_abort_and_no_timeout(void)
{
    GimbalYawHome home = {0};
    update(&home, 0, 1, 1, 3000, 0, 0);
    update(&home, 500, 1, 1, 3000, 0, 0);
    update(&home, 600, 0, 1, 2900, -1, 0);
    assert(home.state == YAW_HOME_WAIT && !home.waiting);
    update(&home, 20000, 1, 1, 2900, -1, 0);
    update(&home, 20500, 1, 1, 2900, -1, 0);
    assert(home.state == YAW_HOME_SEEK); // Paused time did not trigger timeout.
    update(&home, 21000, 1, 0, 2900, -1, 0);
    assert(home.state == YAW_HOME_WAIT);
    update(&home, 22000, 1, 1, 2900, -1, 0);
    update(&home, 22500, 1, 1, 2900, -1, 0);
    update(&home, 37500, 1, 1, 2900, -1, 0);
    assert(home.state == YAW_HOME_SEEK); // No 15-second timeout shutdown.
    update(&home, 1000000, 1, 1, 2900, -1, 0);
    assert(home.state == YAW_HOME_SEEK);
    update(&home, 1000010, 0, 1, 2600, 0, 0);
    assert(home.state == YAW_HOME_WAIT); // Emergency stop still works.
    update(&home, 1000100, 1, 1, 2600, 0, 0);
    update(&home, 1000600, 1, 1, 2600, 0, 0);
    update(&home, 1000700, 1, 1, 2600, 0, 0);
    assert(home.state == YAW_HOME_READY);

    home = (GimbalYawHome){0};
    update(&home, 0, 1, 0, 0, 0, 0);
    update(&home, 30000, 1, 0, 0, 0, 0);
    assert(home.state == YAW_HOME_WAIT);
    update(&home, 31000, 1, 1, 2600, 0, 0);
    update(&home, 31500, 1, 1, 2600, 0, 0);
    update(&home, 31600, 1, 1, 2600, 0, 0);
    assert(home.state == YAW_HOME_READY); // Motor can power up after the board.

    home = (GimbalYawHome){0};
    update(&home, 0, 1, 1, 8192, 0, 0);
    update(&home, 1000, 1, 1, 2600, NAN, 0);
    update(&home, 2000, 1, 1, 2600, 0, INFINITY);
    assert(home.state == YAW_HOME_WAIT && !home.waiting);
}

static void test_encoder_wrap_and_direction(void)
{
    assert(GimbalYawEncoderDelta(0, 8191) == 1);
    assert(GimbalYawEncoderDelta(8191, 0) == -1);
    assert(GimbalYawEncoderDelta(8000, 2600) == -2792);
    assert(GimbalYawEncoderDelta(2600, 2600) == 0);
    GimbalYawHome home = {0};
    GimbalYawHomeConfig reversed = config;
    reversed.encoder_to_imu_dir = -1;
    GimbalYawHomeUpdate(&home, &reversed, 0, 1, 1, 3000, 20, 0);
    near(home.feedback_deg, -400 * 360.0f / 8192.0f);
    near(20 - home.imu_zero_deg, home.feedback_deg);
    near(GimbalYawWrapDegrees(181), -179);
    near(GimbalYawWrapDegrees(-181), 179);

    // Completion inside tolerance still defines exactly 2600 as zero.
    home = (GimbalYawHome){0};
    update(&home, 0, 1, 1, 2623, 10, 0.2f);
    update(&home, 500, 1, 1, 2623, 10, 0.2f);
    update(&home, 600, 1, 1, 2623, 10, 0.2f);
    assert(home.state == YAW_HOME_READY);
    float residual = 23 * 360.0f / 8192.0f;
    near(home.feedback_deg, residual);
    near(home.imu_zero_deg, 10 - residual);
    update(&home, 800, 1, 1, 2600, 10 - residual, 0);
    near(home.feedback_deg, 0);
}

static void test_encoder_tolerance_boundaries(void)
{
    const uint16_t positions[] = {2576u, 2577u, 2623u, 2624u};
    for (unsigned int i = 0; i < sizeof(positions)/sizeof(positions[0]); ++i)
    {
        GimbalYawHome home = {0};
        update(&home, 0, 1, 1, positions[i], 10, 0.2f);
        update(&home, 500, 1, 1, positions[i], 10, 0.2f);
        update(&home, 599, 1, 1, positions[i], 10, 0.2f);
        assert(home.state == YAW_HOME_SEEK);
        update(&home, 600, 1, 1, positions[i], 10, 0.2f);
        assert(home.state == ((i == 1u || i == 2u) ? YAW_HOME_READY : YAW_HOME_SEEK));
    }
}

static void test_vision_frame(void)
{
    // Nonzero pitch/roll: centering must rotate the world frame, not rebuild Euler q.
    const float gyro[3] = {0.2f, -0.1f, 0.3f};
    const float q0[4] = {0.8f, 0.2f, -0.4f, 0.4f}; // Unit norm.
    float reference[4], angles0[3], rates0[2];
    assert(GimbalFrameFromIMU(q0, gyro, reference, angles0, rates0));
    const float zeros[] = {0, 45, -170, 550};
    for (unsigned int i = 0; i < sizeof(zeros)/sizeof(zeros[0]); ++i)
    {
        float q[4] = {q0[0], q0[1], q0[2], q0[3]};
        float transformed[4], angles[3], rates[2];
        GimbalYawCenterQuaternion(q, zeros[i]);
        assert(GimbalFrameFromIMU(q, gyro, transformed, angles, rates));
        float yaw_error = GimbalYawWrapDegrees((angles[0] - angles0[0]) * 57.295779513f + zeros[i]);
        near(yaw_error, 0);
        near(angles[1], angles0[1]);
        near(angles[2], angles0[2]);
        near(rates[0], rates0[0]);
        near(rates[1], rates0[1]);
        near(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3], 1);
    }
}

int main(void)
{
    test_start_and_finish();
    test_abort_and_no_timeout();
    test_encoder_wrap_and_direction();
    test_encoder_tolerance_boundaries();
    test_vision_frame();
    puts("yaw home: delayed startup, settling, pause/recovery, no timeout, wrap, IMU hold and vision frame passed");
    return 0;
}
