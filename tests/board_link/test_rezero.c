#include "rezero_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static NSERezeroAxes valid_axes(void)
{
    NSERezeroAxes axes = {.valid = 1, .home = 0, .still = 1, .fault = 0};
    return axes;
}

static void start_lower(NSERezeroLower *state, uint32_t now)
{
    NSERezeroAxes axes = valid_axes();
    NSERezeroLowerStep(state, now, 1, 0, 1, 1, 11, 0, RZ_IDLE, axes, 0);
    NSERezeroLowerStep(state, now + 1, 1, 1, 1, 1, 11, 0, RZ_IDLE, axes, 0);
    assert(state->phase == RZ_ARM && state->id != 0);
}

static void advance_lower_to_sample(NSERezeroLower *state, uint32_t now)
{
    NSERezeroAxes axes = valid_axes();
    const uint32_t id = state->id;
    NSERezeroLowerStep(state, now, 1, 1, 1, 1, 11, id, RZ_ARM, axes, 0);
    NSERezeroLowerStep(state, now + RZ_ENTRY_MS, 1, 1, 1, 1, 11, id, RZ_ARM, axes, 0);
    assert(state->phase == RZ_LARGE && state->locked);
    axes.home = 1;
    NSERezeroLowerStep(state, now + RZ_ENTRY_MS + 1, 1, 1, 1, 1, 11,
                       id, RZ_LARGE, axes, 0);
    assert(state->phase == RZ_SMALL);
    NSERezeroLowerStep(state, now + RZ_ENTRY_MS + 2, 1, 1, 1, 1, 11,
                       id, RZ_STILL, axes, 0);
    assert(state->phase == RZ_STILL);
    NSERezeroLowerStep(state, now + RZ_ENTRY_MS + 3, 1, 1, 1, 1, 11,
                       id, RZ_STILL, axes, 0);
    NSERezeroLowerStep(state, now + RZ_ENTRY_MS + 3 + RZ_SETTLE_MS, 1, 1, 1, 1, 11,
                       id, RZ_STILL, axes, 0);
    assert(state->phase == RZ_SAMPLE);
}

static void assert_lower_retry_after_failure(void)
{
    NSERezeroLower state = {0};
    NSERezeroAxes axes = valid_axes();
    start_lower(&state, 0);
    advance_lower_to_sample(&state, 10);
    const uint32_t first_id = state.id;

    NSERezeroLowerStep(&state, 2000, 1, 1, 1, 1, 11, first_id,
                       RZ_SAMPLE, axes, RZ_INS_FAILED);
    assert(state.phase == RZ_IDLE && !state.id && !state.locked);

    NSERezeroLowerStep(&state, 2001, 1, 0, 1, 1, 11, 0, RZ_IDLE, axes, 0);
    NSERezeroLowerStep(&state, 2002, 1, 1, 1, 1, 11, 0, RZ_IDLE, axes, 0);
    assert(state.phase == RZ_ARM && state.id != 0 && state.id != first_id);
}

static void assert_lower_retry_after_peer_loss(void)
{
    NSERezeroLower state = {0};
    NSERezeroAxes axes = valid_axes();
    start_lower(&state, 0);
    const uint32_t first_id = state.id;

    NSERezeroLowerStep(&state, 3, 1, 1, 1, 0, 11, first_id,
                       RZ_ARM, axes, 0);
    assert(state.phase == RZ_IDLE && !state.id && !state.locked);

    NSERezeroLowerStep(&state, 4, 1, 0, 1, 1, 11, 0, RZ_IDLE, axes, 0);
    NSERezeroLowerStep(&state, 5, 1, 1, 1, 1, 11, 0, RZ_IDLE, axes, 0);
    assert(state.phase == RZ_ARM && state.id != 0 && state.id != first_id);
}

static void assert_upper_retry_after_failure_and_link_loss(void)
{
    NSERezeroUpper state = {0};
    NSERezeroAxes axes = valid_axes();

    NSERezeroUpperStep(&state, 0, 1, 11, 1, RZ_ARM, axes, 0);
    assert(state.phase == RZ_ARM && !state.locked);
    NSERezeroUpperStep(&state, 1, 1, 11, 1, RZ_LARGE, axes, 0);
    assert(state.phase == RZ_LARGE && state.locked);
    NSERezeroUpperStep(&state, 2, 1, 11, 1, RZ_SMALL, axes, 0);
    axes.home = 1;
    NSERezeroUpperStep(&state, 3, 1, 11, 1, RZ_SMALL, axes, 0);
    assert(state.phase == RZ_STILL);
    NSERezeroUpperStep(&state, 4, 1, 11, 1, RZ_SAMPLE, axes, 0);
    assert(state.phase == RZ_SAMPLE);
    NSERezeroUpperStep(&state, 5, 1, 11, 1, RZ_SAMPLE, axes, RZ_INS_FAILED);
    assert(state.phase == RZ_IDLE && !state.id && !state.locked);

    NSERezeroUpperStep(&state, 6, 1, 11, 2, RZ_ARM, axes, 0);
    assert(state.phase == RZ_ARM && state.id == 2 && !state.locked);
    NSERezeroUpperStep(&state, 7, 0, 11, 2, RZ_ARM, axes, 0);
    assert(state.phase == RZ_IDLE && !state.id && !state.locked);

    NSERezeroUpperStep(&state, 8, 1, 11, 3, RZ_ARM, axes, 0);
    assert(state.phase == RZ_ARM && state.id == 3 && !state.locked);
}

static void assert_gyro_window_validation(void)
{
    NSEGyroWindow window = {0};
    const float residual[3] = {0.001f, -0.002f, 0.003f};
    const float offset[3] = {0.010f, 0.020f, -0.010f};
    const float accel[3] = {0.0f, 0.0f, 9.81f};
    int result = 0;
    for (uint32_t t = 0; t <= RZ_SAMPLE_MS; ++t)
        result = NSEGyroWindowPush(&window, t, residual, offset, accel, 40.0f, 40.0f);
    assert(result == 1 && window.count >= RZ_MIN_SAMPLES);
    assert(fabsf(window.mean[0] - 0.011f) < 1e-5f);
    assert(fabsf(window.mean[1] - 0.018f) < 1e-5f);
    assert(fabsf(window.mean[2] + 0.007f) < 1e-5f);

    const float moving[3] = {0.06f, 0.0f, 0.0f};
    assert(NSEGyroWindowPush(&window, RZ_SAMPLE_MS + 1, moving, offset,
                             accel, 40.0f, 40.0f) < 0);
}

int main(void)
{
    assert_lower_retry_after_failure();
    assert_lower_retry_after_peer_loss();
    assert_upper_retry_after_failure_and_link_loss();
    assert_gyro_window_validation();
    puts("PASS: reset cancellation, retry, and gyro sample validation");
    return 0;
}
