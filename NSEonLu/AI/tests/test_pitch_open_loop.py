"""Exercise the production Pitch sweep, DJI CAN slot, handoff and RTT sample offline."""
from pathlib import Path
import re
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]


def read(path):
    return (ROOT / path).read_text(encoding="utf-8")


def without_includes(path):
    return re.sub(r"^#include[^\n]*", "", read(path), flags=re.M)


def function(source, name):
    return re.search(r"^(?:static )?(?:void|float|uint8_t) " + name +
                     r"\([^\n]*\)\s*\{.*?^\}", source, re.M | re.S).group(0)


gimbal = read("application/gimbal/gimbal.c")
driver = read("modules/motor/DJImotor/dji_motor.c")
declarations = gimbal.split("static PitchOpenLoopTest pitch_open_loop_test;", 1)[1].split(
    "static float GimbalPitchOutputDirection", 1)[0]

platform = r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static uint32_t now, sample_us;
static uint64_t DWT_GetTimeline_us(void) { return ++sample_us; }
static uint32_t HAL_GetTick(void) { return now; }
static float DWT_GetDeltaT(uint32_t *counter) { ++*counter; return .001f; }
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
static uint32_t test_primask;
static inline uint32_t __get_PRIMASK(void) { return test_primask; }
static inline void __disable_irq(void) { test_primask = 1; }
static inline void __set_PRIMASK(uint32_t mask) { test_primask = mask; }
typedef struct { void *can_handle; uint32_t tx_id; } CAN_Init_Config_s;
typedef struct { uint8_t tx_buff[8]; } CANInstance;
typedef struct { int unused; } DaemonInstance;
'''

platform_motor = r'''
enum { GIMBAL_ZERO_FORCE, GIMBAL_MECHANICAL_MODE, GIMBAL_VISION_MODE };
static struct { int gimbal_mode; } gimbal_cmd_recv;
static struct { float Roll, Gyro[3]; } imu, *gimba_IMU_data = &imu;
static float pitch_angle_feed, pitch_speed_feed, pitch_gravity_comp, trajectory_speed_ff;
static NSEPositionTrajectory pitch_trajectory;
static uint8_t feedback_online = 1u;
uint8_t GimbalFeedbackOnline(void) { return feedback_online; }
static DJIMotorInstance motor, *pitch_motor = &motor, *dji_motor_instance[] = {&motor};
static const size_t idx = 1;
static CANInstance sender_assignment[6];
static uint8_t sender_enable_flag[6];
#define CANTransmit(sender, timeout) ((void)(sender), (void)(timeout))
static float sent[11];
static void JScopeSendSample(uint32_t stamp, const float *sample)
{
    assert(stamp == motor.trace.timestamp_us);
    memcpy(sent, sample, sizeof(sent));
}
'''

cases = r'''
static int can_command(void)
{
    return (int16_t)((uint16_t)sender_assignment[0].tx_buff[0] << 8 |
                     sender_assignment[0].tx_buff[1]);
}

static void motor_tick(void)
{
    DJIMotorControl();
    GimbalJScopeSendPitch();
    assert(sent[9] == (float)can_command());
    assert(sent[0] == -sent[9]);
}

static void set_pose(float angle)
{
    pitch_angle_feed = angle;
    imu.Roll = angle / GYRO2GIMBAL_DIR_PITCH;
    motor.motor_controller.pid_ref = angle;
}

static void full_sweep(void)
{
    const float positions[] = {-20, -15, -10, -5, 0, 5, 10};
    const unsigned periods[] = {1000, 500, 250, 125};
    PIDInstance *speed = &motor.motor_controller.speed_PID;
    now = UINT32_MAX - 1800u;  // 第一档准备段跨 tick 回绕。

    for (unsigned pose = 0; pose < 7; ++pose)
    {
        for (unsigned band = 0; band < 4; ++band)
        {
            assert(pitch_open_loop_test.position_index == pose);
            assert(pitch_open_loop_test.frequency_index == band);
            set_pose(positions[pose]);
            float baseline = 500.0f + 20.0f * pose + 2.0f * band;
            speed->Iout = 0.0f;
            for (unsigned elapsed = 0; elapsed <= 2000u; elapsed += 5u)
            {
                now += elapsed == 0u ? 0u : 5u;
                pitch_gravity_comp = elapsed >= 1750u ? baseline : 1500.0f;
                motor_tick();
                assert(sent[3] == 0.0f);
                GimbalUpdatePitchOpenLoop(0u);
            }
            assert(pitch_open_loop_test.phase == PITCH_OPEN_LOOP_ARMED);
            assert(pitch_open_loop_test.baseline_count == 50u);
            assert(pitch_open_loop_test.baseline_code == baseline);

            const unsigned period = periods[band];
            pitch_gravity_comp = 5000.0f;
            trajectory_speed_ff = 12.0f;
            for (unsigned elapsed = 0; elapsed < 7u * period; ++elapsed)
            {
                if (elapsed && elapsed % 5u == 0u)
                    GimbalUpdatePitchOpenLoop(0u);
                motor_tick();
                float expected = baseline + GIMBAL_PITCH_OPEN_LOOP_AMPLITUDE_CODE *
                    sinf(6.28318530718f * (float)(elapsed % period) / period);
                assert(fabsf(sent[8] + expected) < .001f);
                assert(fabsf(sent[0] - expected) < 1.001f);
                assert(sent[3] == 1000.0f / period && sent[4] == positions[pose] && sent[10] == (float)pose);
                assert(sent[6] == baseline && fabsf(sent[7] - (expected - baseline)) < .001f);
                assert(isnan(motor.trace.signal[0]) && isnan(motor.trace.signal[7]) && speed->Iout == 0.0f);
                ++now;
            }
            motor_tick();
            assert(pitch_open_loop_test.phase == PITCH_OPEN_LOOP_RECOVERING && sent[3] == 0.0f);
            assert(sent[0] == baseline && sent[7] == 0.0f);
            pitch_gravity_comp = baseline - 10.0f;
            trajectory_speed_ff = 0.0f;
            pitch_angle_feed += .25f;
            GimbalUpdatePitchOpenLoop(0u);
            assert(pitch_trajectory.active && pitch_trajectory.position == pitch_angle_feed);
            assert(speed->Iout == 10.0f);
            motor.motor_controller.pid_ref = pitch_angle_feed;
            motor_tick();
            assert(sent[3] == 0.0f && isfinite(motor.trace.signal[0]));
        }
    }
    assert(pitch_open_loop_test.phase == PITCH_OPEN_LOOP_DONE && sent[4] == 10.0f);
    GimbalUpdatePitchOpenLoop(0u);
    assert(pitch_open_loop_test.phase == PITCH_OPEN_LOOP_DONE);
}

static void arm(void)
{
    pitch_open_loop_test = (PitchOpenLoopTest){.phase = PITCH_OPEN_LOOP_ARMED,
        .last_update_ms = now, .last_motor_ms = now, .baseline_code = 800.0f};
    feedback_online = 1u;
    imu.Gyro[1] = 0.0f;
    set_pose(-20.0f);
    gimbal_cmd_recv.gimbal_mode = GIMBAL_MECHANICAL_MODE;
    motor_tick();
    assert(can_command() == -800 && sent[3] == 1.0f);
}

static void assert_abort(PitchOpenLoopFault fault)
{
    motor_tick();
    assert(pitch_open_loop_test.fault == fault && pitch_open_loop_test.phase == PITCH_OPEN_LOOP_ABORTED);
    assert(can_command() == 0 && sent[3] == 0.0f);
}

static void stops_and_limits(void)
{
    arm(); imu.Roll = -23.015f / GYRO2GIMBAL_DIR_PITCH;
    motor_tick();
    assert(pitch_open_loop_test.phase == PITCH_OPEN_LOOP_RUNNING);
    assert(pitch_open_loop_test.fault == PITCH_OPEN_LOOP_NO_FAULT);
    arm(); imu.Roll = -25.0f / GYRO2GIMBAL_DIR_PITCH;
    motor_tick();
    assert(pitch_open_loop_test.phase == PITCH_OPEN_LOOP_RUNNING);
    assert(pitch_open_loop_test.fault == PITCH_OPEN_LOOP_NO_FAULT);
    arm(); imu.Roll = -10.0f / GYRO2GIMBAL_DIR_PITCH;
    motor_tick();
    assert(pitch_open_loop_test.phase == PITCH_OPEN_LOOP_RUNNING);
    assert(pitch_open_loop_test.fault == PITCH_OPEN_LOOP_NO_FAULT);
    arm(); imu.Roll = -28.0f / GYRO2GIMBAL_DIR_PITCH;
    assert_abort(PITCH_OPEN_LOOP_MOTION_LIMIT);
    arm(); imu.Gyro[1] = 1.1f / GYRO2GIMBAL_DIR_PITCH;
    assert_abort(PITCH_OPEN_LOOP_MOTION_LIMIT);
    arm(); imu.Gyro[1] = NAN;
    assert_abort(PITCH_OPEN_LOOP_FEEDBACK_LOST);
    arm(); now += 51u;
    assert_abort(PITCH_OPEN_LOOP_UPDATE_TIMEOUT);
    arm(); now += 51u; pitch_open_loop_test.last_update_ms = now - 5u;
    GimbalUpdatePitchOpenLoop(0u);
    assert_abort(PITCH_OPEN_LOOP_UPDATE_TIMEOUT);
    arm(); feedback_online = 0u;
    assert_abort(PITCH_OPEN_LOOP_FEEDBACK_LOST);
    gimbal_cmd_recv.gimbal_mode = GIMBAL_ZERO_FORCE;
    GimbalUpdatePitchOpenLoop(0u);
    feedback_online = 1u;
    gimbal_cmd_recv.gimbal_mode = GIMBAL_MECHANICAL_MODE;
    GimbalUpdatePitchOpenLoop(0u);
    assert_abort(PITCH_OPEN_LOOP_FEEDBACK_LOST);
    gimbal_cmd_recv.gimbal_mode = GIMBAL_VISION_MODE;
    GimbalUpdatePitchOpenLoop(0u);
    assert(pitch_open_loop_test.phase == PITCH_OPEN_LOOP_IDLE);
    motor_tick();
    assert(sent[3] == 0.0f && isfinite(motor.trace.signal[0]));

    arm(); gimbal_cmd_recv.gimbal_mode = GIMBAL_ZERO_FORCE;
    GimbalUpdatePitchOpenLoop(1u);
    assert_abort(PITCH_OPEN_LOOP_FEEDBACK_LOST);
    arm(); DJIMotorStop(&motor); motor_tick();
    assert(sent[3] == 0.0f && sent[10] == -1.0f && can_command() == 0);

    PitchOpenLoopTest test = {0};
    for (unsigned elapsed = 0; elapsed <= 10000u; elapsed += 5u)
        PitchOpenLoopUpdate(&test, elapsed, 1, 0, -18.0f, 0.0f, 100.0f, 100.0f, 20000.0f);
    assert(test.fault == PITCH_OPEN_LOOP_SETTLE_TIMEOUT);
    test = (PitchOpenLoopTest){.phase = PITCH_OPEN_LOOP_SETTLING, .stable = 1u,
        .last_update_ms = 9999u, .stable_start_ms = 8000u, .baseline_count = 1u};
    PitchOpenLoopUpdate(&test, 10001u, 1, 0, -20.0f, 0.0f, 0.0f, 100.0f, 20000.0f);
    assert(test.fault == PITCH_OPEN_LOOP_SETTLE_TIMEOUT);
    test = (PitchOpenLoopTest){0};
    for (unsigned elapsed = 0; elapsed <= 2000u; elapsed += 5u)
        PitchOpenLoopUpdate(&test, elapsed, 1, 0, -20.0f, 0.0f, -19950.0f, 100.0f, 20000.0f);
    assert(test.fault == PITCH_OPEN_LOOP_COMMAND_LIMIT);
}

int main(void)
{
    motor.motor_type = GM6020;
    motor.motor_settings = (Motor_Control_Setting_s){.outer_loop_type = ANGLE_LOOP,
        .close_loop_type = ANGLE_LOOP | SPEED_LOOP, .angle_feedback_source = OTHER_FEED,
        .speed_feedback_source = OTHER_FEED, .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        .feedforward_flag = SPEED_FEEDFORWARD | CURRENT_FEEDFORWARD};
    motor.stop_flag = MOTOR_ENALBED;
    motor.motor_controller.other_angle_feedback_ptr = &pitch_angle_feed;
    motor.motor_controller.other_speed_feedback_ptr = &pitch_speed_feed;
    motor.motor_controller.current_feedforward_ptr = &pitch_gravity_comp;
    motor.motor_controller.speed_feedforward_ptr = &trajectory_speed_ff;
    PID_Init_Config_s angle = {.Kp = 20.0f, .MaxOut = 500.0f};
    PID_Init_Config_s speed = {.Kp = 70.0f, .Ki = 200.0f, .IntegralLimit = 2500.0f, .MaxOut = 20000.0f};
    PIDInit(&motor.motor_controller.angle_PID, &angle);
    PIDInit(&motor.motor_controller.speed_PID, &speed);
    gimbal_cmd_recv.gimbal_mode = GIMBAL_MECHANICAL_MODE;

    full_sweep();
    stops_and_limits();
    puts("PASS: Pitch 28 open-loop bursts, frozen baseline, CAN polarity, RTT, PID handoff and latched stops");
    return 0;
}
'''

pitch_direction = re.search(r"^#define GYRO2GIMBAL_DIR_PITCH\s+.*$", read("application/robot_def.h"), re.M).group(0)
parts = [platform, without_includes("modules/algorithm/controller.h"),
         without_includes("modules/motor/motor_def.h"), without_includes("modules/motor/DJImotor/dji_motor.h"),
         '#include "application/gimbal/pitch_open_loop_test.h"', pitch_direction,
         without_includes("modules/algorithm/controller.c"), platform_motor,
         "static PitchOpenLoopTest pitch_open_loop_test;" + declarations]
parts += [function(gimbal, name) for name in ("GimbalPitchOutputDirection", "GimbalPitchOpenLoopCommand",
          "GimbalJScopeSendPitch", "GimbalResetPIDHistory", "GimbalUpdatePitchOpenLoop")]
parts += [function(driver, name) for name in ("DJIMotorStop", "DJIMotorTraceStopped", "DJIMotorControl")]
parts.append(cases)

with tempfile.TemporaryDirectory(prefix="nse_pitch_open_loop_") as directory:
    source = Path(directory) / "test.c"
    executable = Path(directory) / "test.exe"
    source.write_text("\n".join(parts), encoding="utf-8")
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-I" + str(ROOT),
                    "-DGIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE=1", str(source), "-lm", "-o", str(executable)],
                   check=True, timeout=60)
    subprocess.run([str(executable)], check=True, timeout=20)
