#ifndef PITCH_OPEN_LOOP_TEST_H
#define PITCH_OPEN_LOOP_TEST_H

#include "gimbal.h"

enum {
    PITCH_OPEN_LOOP_SETTLE_MS = 2000u,
    PITCH_OPEN_LOOP_BASELINE_MS = 250u,
    PITCH_OPEN_LOOP_TIMEOUT_MS = 10000u,
    PITCH_OPEN_LOOP_UPDATE_LIMIT_MS = 50u,
    PITCH_OPEN_LOOP_CYCLES = 7u,
};

#define PITCH_OPEN_LOOP_ANGLE_TOLERANCE_DEG 1.0f
#define PITCH_OPEN_LOOP_DEVIATION_GUARD_ENABLE 0
#define PITCH_OPEN_LOOP_DEVIATION_LIMIT_DEG 10.0f

static const float pitch_open_loop_positions[] = GIMBAL_PITCH_IDENTIFY_POSITIONS_DEG;
static const uint16_t pitch_open_loop_periods_ms[] = {1000u, 500u, 250u, 125u};

typedef enum {
    PITCH_OPEN_LOOP_IDLE,
    PITCH_OPEN_LOOP_SETTLING,
    PITCH_OPEN_LOOP_ARMED,
    PITCH_OPEN_LOOP_RUNNING,
    PITCH_OPEN_LOOP_RECOVERING,
    PITCH_OPEN_LOOP_DONE,
    PITCH_OPEN_LOOP_ABORTED,
} PitchOpenLoopPhase;

typedef enum {
    PITCH_OPEN_LOOP_NO_FAULT,
    PITCH_OPEN_LOOP_FEEDBACK_LOST,
    PITCH_OPEN_LOOP_UPDATE_TIMEOUT,
    PITCH_OPEN_LOOP_MOTION_LIMIT,
    PITCH_OPEN_LOOP_SETTLE_TIMEOUT,
    PITCH_OPEN_LOOP_COMMAND_LIMIT,
} PitchOpenLoopFault;

typedef struct {
    PitchOpenLoopPhase phase;
    PitchOpenLoopFault fault;
    uint8_t position_index;
    uint8_t frequency_index;
    uint8_t stable;
    uint32_t last_update_ms;
    uint32_t last_motor_ms;
    uint32_t settle_start_ms;
    uint32_t stable_start_ms;
    uint32_t excitation_start_ms;
    uint16_t baseline_count;
    float baseline_sum;
    float baseline_code;
} PitchOpenLoopTest;

static inline float PitchOpenLoopTarget(const PitchOpenLoopTest *test)
{
    return pitch_open_loop_positions[test->position_index];
}

static inline void PitchOpenLoopAbort(PitchOpenLoopTest *test, PitchOpenLoopFault fault)
{
    test->phase = PITCH_OPEN_LOOP_ABORTED;
    test->fault = fault;
}

static inline void PitchOpenLoopStartSettling(PitchOpenLoopTest *test, uint32_t now)
{
    test->phase = PITCH_OPEN_LOOP_SETTLING;
    test->settle_start_ms = now;
    test->stable = 0u;
    test->baseline_count = 0u;
    test->baseline_sum = 0.0f;
    test->baseline_code = 0.0f;
}

static inline uint8_t PitchOpenLoopMotorStale(const PitchOpenLoopTest *test, uint32_t now)
{
    return (test->phase == PITCH_OPEN_LOOP_ARMED || test->phase == PITCH_OPEN_LOOP_RUNNING ||
        test->phase == PITCH_OPEN_LOOP_RECOVERING) &&
        now - test->last_motor_ms > PITCH_OPEN_LOOP_UPDATE_LIMIT_MS;
}

/* 200 Hz 应用任务更新测试准入、到位判定和基线。返回 1 请求从实测角接回轨迹。 */
static inline uint8_t PitchOpenLoopUpdate(PitchOpenLoopTest *test, uint32_t now,
                                          uint8_t ready, uint8_t left_test_mode,
                                          float angle_deg, float speed_deg_s,
                                          float last_code, float amplitude, float limit)
{
    if (left_test_mode)
    {
        uint8_t reset_trajectory = test->phase != PITCH_OPEN_LOOP_IDLE;
        *test = (PitchOpenLoopTest){0};
        return reset_trajectory;
    }
    if (test->phase == PITCH_OPEN_LOOP_ABORTED)
        return 0u;
    if (!ready || !isfinite(angle_deg) || !isfinite(speed_deg_s))
    {
        if (test->phase != PITCH_OPEN_LOOP_IDLE)
            PitchOpenLoopAbort(test, PITCH_OPEN_LOOP_FEEDBACK_LOST);
        return 0u;
    }
    if ((test->phase != PITCH_OPEN_LOOP_IDLE && now - test->last_update_ms > PITCH_OPEN_LOOP_UPDATE_LIMIT_MS) ||
        PitchOpenLoopMotorStale(test, now))
    {
        PitchOpenLoopAbort(test, PITCH_OPEN_LOOP_UPDATE_TIMEOUT);
        return 0u;
    }
    test->last_update_ms = now;
    if (fabsf(angle_deg) >= GIMBAL_PITCH_PID_TEST_GUARD_DEG)
    {
        PitchOpenLoopAbort(test, PITCH_OPEN_LOOP_MOTION_LIMIT);
        return 0u;
    }

    if (test->phase == PITCH_OPEN_LOOP_IDLE)
        PitchOpenLoopStartSettling(test, now);
    if (test->phase == PITCH_OPEN_LOOP_RECOVERING)
    {
        if (test->frequency_index + 1u < sizeof(pitch_open_loop_periods_ms) / sizeof(pitch_open_loop_periods_ms[0]))
            ++test->frequency_index;
        else if (test->position_index + 1u < sizeof(pitch_open_loop_positions) / sizeof(pitch_open_loop_positions[0]))
        {
            test->frequency_index = 0u;
            ++test->position_index;
        }
        else
        {
            test->phase = PITCH_OPEN_LOOP_DONE;
            return 1u;
        }
        PitchOpenLoopStartSettling(test, now);
        return 1u;
    }
    if (test->phase != PITCH_OPEN_LOOP_SETTLING)
        return 0u;

    uint32_t settle_ms = now - test->settle_start_ms;
    if (settle_ms > PITCH_OPEN_LOOP_TIMEOUT_MS)
    {
        PitchOpenLoopAbort(test, PITCH_OPEN_LOOP_SETTLE_TIMEOUT);
        return 0u;
    }
    if (fabsf(angle_deg - PitchOpenLoopTarget(test)) > PITCH_OPEN_LOOP_ANGLE_TOLERANCE_DEG ||
        fabsf(speed_deg_s) > 3.0f || !isfinite(last_code))
    {
        test->stable = 0u;
        test->baseline_count = 0u;
        test->baseline_sum = 0.0f;
    }
    else
    {
        if (!test->stable)
        {
            test->stable = 1u;
            test->stable_start_ms = now;
        }
        uint32_t stable_ms = now - test->stable_start_ms;
        if (stable_ms >= PITCH_OPEN_LOOP_SETTLE_MS && test->baseline_count)
        {
            test->baseline_code = test->baseline_sum / test->baseline_count;
            if (!isfinite(amplitude) || amplitude <= 0.0f || !isfinite(limit) ||
                fabsf(test->baseline_code) + amplitude > limit)
                PitchOpenLoopAbort(test, PITCH_OPEN_LOOP_COMMAND_LIMIT);
            else
            {
                test->phase = PITCH_OPEN_LOOP_ARMED;
                test->last_motor_ms = now;
            }
            return 0u;
        }
        if (stable_ms >= PITCH_OPEN_LOOP_SETTLE_MS - PITCH_OPEN_LOOP_BASELINE_MS &&
            stable_ms < PITCH_OPEN_LOOP_SETTLE_MS)
        {
            test->baseline_sum += last_code;
            ++test->baseline_count;
        }
    }
    if (settle_ms == PITCH_OPEN_LOOP_TIMEOUT_MS)
        PitchOpenLoopAbort(test, PITCH_OPEN_LOOP_SETTLE_TIMEOUT);
    return 0u;
}

/* 1 kHz 电机任务生成命令。0 表示交给原双环，1 表示使用本周期直接命令。 */
static inline uint8_t PitchOpenLoopMotorStep(PitchOpenLoopTest *test, uint32_t now,
                                             uint8_t online, float angle_deg, float speed_deg_s,
                                             float amplitude, float *command,
                                             float *frequency, float *excitation)
{
    *frequency = 0.0f;
    *excitation = 0.0f;
    if (test->phase == PITCH_OPEN_LOOP_IDLE)
        return 0u;
    if (test->phase != PITCH_OPEN_LOOP_ABORTED)
    {
        if (!online || !isfinite(angle_deg) || !isfinite(speed_deg_s))
            PitchOpenLoopAbort(test, PITCH_OPEN_LOOP_FEEDBACK_LOST);
        else if (now - test->last_update_ms > PITCH_OPEN_LOOP_UPDATE_LIMIT_MS || PitchOpenLoopMotorStale(test, now))
            PitchOpenLoopAbort(test, PITCH_OPEN_LOOP_UPDATE_TIMEOUT);
        else if (fabsf(angle_deg) >= GIMBAL_PITCH_PID_TEST_GUARD_DEG)
            PitchOpenLoopAbort(test, PITCH_OPEN_LOOP_MOTION_LIMIT);
    }
    if (test->phase == PITCH_OPEN_LOOP_ABORTED)
    {
        *command = 0.0f;
        return 1u;
    }
    if (test->phase == PITCH_OPEN_LOOP_SETTLING || test->phase == PITCH_OPEN_LOOP_DONE)
        return 0u;

    test->last_motor_ms = now;
#if PITCH_OPEN_LOOP_DEVIATION_GUARD_ENABLE
    if (fabsf(angle_deg - PitchOpenLoopTarget(test)) >= PITCH_OPEN_LOOP_DEVIATION_LIMIT_DEG)
    {
        PitchOpenLoopAbort(test, PITCH_OPEN_LOOP_MOTION_LIMIT);
        *command = 0.0f;
        return 1u;
    }
#endif
    if (fabsf(speed_deg_s) >= 60.0f)
    {
        PitchOpenLoopAbort(test, PITCH_OPEN_LOOP_MOTION_LIMIT);
        *command = 0.0f;
        return 1u;
    }
    if (test->phase == PITCH_OPEN_LOOP_ARMED)
    {
        test->excitation_start_ms = now;
        test->phase = PITCH_OPEN_LOOP_RUNNING;
    }
    *command = test->baseline_code;
    uint32_t period = pitch_open_loop_periods_ms[test->frequency_index];
    uint32_t elapsed = now - test->excitation_start_ms;
    if (elapsed >= PITCH_OPEN_LOOP_CYCLES * period)
        test->phase = PITCH_OPEN_LOOP_RECOVERING;
    if (test->phase == PITCH_OPEN_LOOP_RUNNING)
    {
        *frequency = 1000.0f / period;
        *excitation = amplitude * sinf(6.28318530718f * (float)(elapsed % period) / period);
        *command += *excitation;
    }
    return 1u;
}

#endif
