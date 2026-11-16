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

static void assert_wait_for_entry_conditions(void)
{
    NSERezeroLower state = {0};
    NSERezeroAxes axes = valid_axes();
    NSERezeroLowerStep(&state, 0, 1, 0, 0, 0, 0, 0, RZ_IDLE, axes, 0);
    NSERezeroLowerStep(&state, 1, 1, 1, 0, 0, 0, 0, RZ_IDLE, axes, 0);
    assert(state.phase == RZ_IDLE && state.edge_ready);
    NSERezeroLowerStep(&state, 500, 1, 1, 1, 1, 11, 0, RZ_IDLE, axes, 0);
    assert(state.phase == RZ_ARM && !state.edge_ready);
    NSERezeroLowerStep(&state, 501, 1, 1, 1, 0, 11, 0, RZ_IDLE, axes, 0);
    NSERezeroLowerStep(&state, 502, 1, 1, 1, 1, 11, 0, RZ_IDLE, axes, 0);
    assert(state.phase == RZ_IDLE && !state.id); // 失败不在同一个上档内反复触发。
}

static void assert_no_commit_while_axis_leaves_home(void)
{
    NSERezeroAxes a = valid_axes();
    NSERezeroLower lower = {.id=1, .phase=RZ_SAMPLE, .peer_boot=11};
    NSERezeroLowerStep(&lower, 100, 1, 1, 1, 1, 11, 1, RZ_PREPARED, a, RZ_INS_PREPARED);
    assert(lower.phase == RZ_SAMPLE); // 曾归中过但当前已离开，不能提交。
    a.home=1;a.still=0;
    NSERezeroLowerStep(&lower, 101, 1, 1, 1, 1, 11, 1, RZ_PREPARED, a, RZ_INS_PREPARED);
    assert(lower.phase == RZ_SAMPLE);
    a.still=1;
    NSERezeroLowerStep(&lower, 102, 1, 1, 1, 1, 11, 1, RZ_PREPARED, a, RZ_INS_PREPARED);
    assert(lower.phase == RZ_COMMIT);
    a.still=0;
    NSERezeroLowerStep(&lower, 103, 1, 1, 1, 1, 11, 1, RZ_COMMIT, a, RZ_INS_PREPARED);
    assert(lower.phase == RZ_COMMIT);
    NSERezeroUpper upper = {.boot=22, .id=1, .phase=RZ_COMMIT};
    NSERezeroUpperStep(&upper, 104, 1, 22, 1, RZ_RELEASE, a, RZ_INS_PREPARED);
    assert(upper.phase == RZ_COMMIT);
    a.still=1;
    NSERezeroUpperStep(&upper, 105, 1, 22, 1, RZ_RELEASE, a, RZ_INS_PREPARED);
    assert(upper.phase == RZ_RELEASE);
}

/* 模拟两板5ms任务、10ms上报及不同时相；阶段上报后旧命令仍会持续到对端确认。
 * 3719544只分别推进单板，没有覆盖真实双板握手的等待周期。 */
static void assert_complete_with_wire_delay(uint32_t delay, uint32_t start)
{
    NSERezeroLower lower = {0};
    NSERezeroUpper upper = {0};
    NSERezeroAxes a = valid_axes();
    uint32_t wire_lower_id = 0, wire_upper_id = 0;
    uint8_t wire_lower_phase = RZ_IDLE, wire_upper_phase = RZ_IDLE;
    uint8_t lower_ins = 0, upper_ins = 0;
    NSERezeroLowerStep(&lower, start, 1, 0, 1, 1, 11, 0, RZ_IDLE, a, 0);
    for (uint32_t elapsed = 1; elapsed < 12000; ++elapsed)
    {
        uint32_t now = start + elapsed;
        if (elapsed % delay == 0)
        {
            wire_lower_id = lower.id; wire_lower_phase = lower.phase;
            wire_upper_id = upper.id; wire_upper_phase = upper.phase;
        }
        if (elapsed % 5 == 1)
        {
            a.home = lower.phase >= RZ_LARGE;
            if (lower.phase == RZ_SAMPLE) lower_ins = RZ_INS_PREPARED;
            if (lower.phase == RZ_RELEASE) lower_ins = RZ_INS_DONE;
            NSERezeroLowerStep(&lower, now, 1, 1, 1, 1, 11,
                wire_upper_id, wire_upper_phase, a, lower_ins);
        }
        if (elapsed % 5 == 3)
        {
            a.home = upper.phase >= RZ_SMALL;
            if (upper.phase == RZ_SAMPLE) upper_ins = RZ_INS_PREPARED;
            if (upper.phase == RZ_RELEASE) upper_ins = RZ_INS_DONE;
            NSERezeroUpperStep(&upper, now, 1, 22, wire_lower_id,
                wire_lower_phase, a, upper_ins);
        }
        if (elapsed > 6000)
            assert(lower.phase == RZ_DONE && upper.phase == RZ_DONE);
    }
    /* 离开上档时双方释放，新的标定仍可重新启动。 */
    NSERezeroLowerStep(&lower, start + 12000, 1, 0, 1, 1, 11,
        upper.id, upper.phase, a, lower_ins);
    NSERezeroUpperStep(&upper, start + 12001, 0, 22, lower.id, lower.phase, a, upper_ins);
    assert(!lower.id && !upper.id);
}

int main(void)
{
    assert_lower_retry_after_failure();
    assert_lower_retry_after_peer_loss();
    assert_upper_retry_after_failure_and_link_loss();
    assert_gyro_window_validation();
    assert_wait_for_entry_conditions();
    assert_no_commit_while_axis_leaves_home();
    assert_complete_with_wire_delay(10, 0);
    assert_complete_with_wire_delay(37, UINT32_MAX - 1000u);
    puts("PASS: reset cancellation, retry, and gyro sample validation");
    return 0;
}
