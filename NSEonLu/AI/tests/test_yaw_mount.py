"""Compare real PID/CAN code against the working-home bb44372 baseline.

Run: python AI/tests/test_yaw_mount.py
Only CAN I/O and the 1 ms clock are mocked. The plant sign follows the outward-force diagnosis (+CAN => +IMU);
these tests cannot measure the real motor or prove stability on hardware.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BASELINE = "bb44372699516c3ac7059c3b8ddaebd217ee6ae5"


def read(name):
    return (ROOT / name).read_text(encoding="utf-8")


def without_includes(source):
    return re.sub(r"^#include[^\n]*", "", source, flags=re.M)


def function(source, name):
    return re.search(r"^(?:static )?void " + name +
                     r"\([^\n]*\)\s*\{.*?^\}", source, re.M | re.S).group(0)


def yaw_config(source):
    return re.search(r"Motor_Init_Config_s yaw_config = (\{.*?GM6020\s*\})\s*;",
                     source, re.S).group(1)


gimbal = read("application/gimbal/gimbal.c")
driver = read("modules/motor/DJImotor/dji_motor.c")
definitions = read("application/robot_def.h")
baseline_gimbal = subprocess.run(
    ["git", "show", BASELINE + ":application/gimbal/gimbal.c"],
    cwd=ROOT, check=True, capture_output=True, encoding="utf-8",
).stdout
constants = "\n".join(
    line for line in definitions.splitlines()
    if re.match(r"#define (?:GIMBAL_YAW_|YAW_CHASSIS_ALIGN_ECD)", line)
)
home_config = re.search(r"static const GimbalYawHomeConfig yaw_home_config = \{.*?\};",
                        gimbal, re.S).group(0)
standard = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
static float DWT_GetDeltaT(uint32_t *counter) { *counter += 1000; return 0.001f; }
typedef struct { void *can_handle; uint32_t tx_id; } CAN_Init_Config_s;
typedef struct { uint8_t tx_buff[8]; } CANInstance;
typedef struct { int unused; } DaemonInstance;
static int hcan1;
'''
io = r'''
static struct { float YawTotalAngle, Gyro[3]; } imu, *gimba_IMU_data = &imu;
static float yaw_speed_feedforward;
static DJIMotorInstance motor, *dji_motor_instance[] = {&motor};
static const size_t idx = 1;
static CANInstance sender_assignment[6];
static uint8_t sender_enable_flag[6];
#define CANTransmit(sender, timeout) ((void)(sender), (void)(timeout))
static void near(float a, float b) { assert(fabsf(a-b) < 0.003f); }

static void configure(const Motor_Init_Config_s *config, float max_speed) {
    memset(&motor, 0, sizeof(motor));
    motor.motor_settings = config->controller_setting_init_config;
    Motor_Controller_s *c = &motor.motor_controller;
    PID_Init_Config_s angle = config->controller_param_init_config.angle_PID;
    PID_Init_Config_s speed = config->controller_param_init_config.speed_PID;
    angle.MaxOut = max_speed;
    PIDInit(&c->angle_PID, &angle);
    PIDInit(&c->speed_PID, &speed);
    c->angle_PID.Measure = c->angle_PID.Last_Measure = imu.YawTotalAngle;
    c->speed_PID.Measure = c->speed_PID.Last_Measure = imu.Gyro[2];
    c->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    c->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    c->speed_feedforward_ptr = &yaw_speed_feedforward;
    yaw_speed_feedforward = 0;
    motor.stop_flag = MOTOR_ENALBED;
}

static int command(void) {
    return (int16_t)((uint16_t)sender_assignment[0].tx_buff[0] << 8 |
                     sender_assignment[0].tx_buff[1]);
}

static float home_error(uint16_t ecd, GimbalYawHomeConfig config) {
    GimbalYawHome home = {.state = YAW_HOME_SEEK};
    GimbalYawHomeUpdate(&home, &config, 500, 1, 1, ecd,
                        imu.YawTotalAngle, imu.Gyro[2]);
    return home.imu_zero_deg - imu.YawTotalAngle;
}

static int home_command(const Motor_Init_Config_s *motor_config,
                        GimbalYawHomeConfig home_config, uint16_t ecd) {
    configure(motor_config, GIMBAL_YAW_HOME_MAX_SPEED_REF);
    motor.motor_controller.pid_ref = imu.YawTotalAngle + home_error(ecd, home_config);
    DJIMotorControl();
    return command();
}
'''
tests = r'''
    GimbalYawHomeConfig baseline_home = yaw_home_config;
    baseline_home.encoder_to_imu_dir = 1;
    imu.YawTotalAngle = 37;
    imu.Gyro[2] = 0;
    assert(baseline.controller_setting_init_config.feedback_reverse_flag == FEEDBACK_DIRECTION_NORMAL);
    assert(current.controller_setting_init_config.feedback_reverse_flag == FEEDBACK_DIRECTION_NORMAL);
    near(yaw_home_config.encoder_to_imu_dir, 1);
    assert(current.controller_setting_init_config.motor_reverse_flag == MOTOR_DIRECTION_NORMAL);

    // Restored output/mapping preserves stationary home CAN bytes from bb44372.
    const uint16_t positions[] = {2200, 2576, 2600, 2624, 3000, 3904, 0, 8191};
    for (size_t i = 0; i < sizeof(positions)/sizeof(positions[0]); ++i) {
        int previous = home_command(&baseline, baseline_home, positions[i]);
        int revised = home_command(&current, yaw_home_config, positions[i]);
        assert(previous == revised);
        int error = GimbalYawEncoderDelta(positions[i], GIMBAL_YAW_CENTER_ECD);
        assert(error == 0 ? revised == 0 : error * revised < 0);
        // The rejected paired reverse config starts identically while stationary.
        Motor_Init_Config_s rejected = current;
        GimbalYawHomeConfig rejected_home = yaw_home_config;
        rejected.controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE;
        rejected_home.encoder_to_imu_dir = -1;
        assert(home_command(&rejected, rejected_home, positions[i]) == previous);
    }

    // Inferred from outward force under REVERSE: +CAN produces +IMU acceleration.
    // Check restored damping, and show why paired reversal can home then run away.
    const float speeds[] = {-1, 1};
    for (size_t i = 0; i < 2; ++i) {
        imu.Gyro[2] = speeds[i];
        int previous = home_command(&baseline, baseline_home, GIMBAL_YAW_CENTER_ECD);
        int revised = home_command(&current, yaw_home_config, GIMBAL_YAW_CENTER_ECD);
        assert(previous * speeds[i] < 0);
        assert(revised * speeds[i] < 0); // Restored output opposes IMU velocity.
        Motor_Init_Config_s rejected = current;
        GimbalYawHomeConfig rejected_home = yaw_home_config;
        rejected.controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE;
        rejected_home.encoder_to_imu_dir = -1;
        assert(home_command(&rejected, rejected_home, GIMBAL_YAW_CENTER_ECD) * speeds[i] > 0);
    }
    imu.Gyro[2] = 0;

    // Positive/negative manual or vision targets remain in unchanged IMU units.
    const float targets[] = {-10, 0, 10};
    for (size_t i = 0; i < 3; ++i) {
        configure(&current, current.controller_param_init_config.angle_PID.MaxOut);
        motor.motor_controller.pid_ref = imu.YawTotalAngle + targets[i];
        DJIMotorControl();
        near(motor.motor_controller.angle_PID.Ref, imu.YawTotalAngle + targets[i]);
        near(motor.motor_controller.angle_PID.Measure, imu.YawTotalAngle);
        assert(targets[i] == 0 ? command() == 0 : command() * targets[i] > 0);
    }
    for (size_t i = 0; i < 2; ++i) {
        configure(&current, 1000);
        motor.motor_controller.pid_ref = imu.YawTotalAngle;
        yaw_speed_feedforward = speeds[i];
        DJIMotorControl();
        near(motor.motor_controller.speed_PID.Ref, speeds[i]);
        assert(command() * speeds[i] > 0);
    }
    motor.stop_flag = MOTOR_STOP;
    DJIMotorControl();
    assert(command() == 0);

    printf("PASS: real PID/CAN preserves bb44372 home output from both sides/wrap; restores damping, IMU targets/FF and stop; rejected reversal amplifies velocity\n");
    return 0;
}
'''
parts = [standard, without_includes(read("modules/algorithm/controller.h")),
         without_includes(read("modules/motor/motor_def.h")),
         without_includes(read("modules/motor/DJImotor/dji_motor.h")),
         f'#include "{(ROOT / "application/gimbal/gimbal.h").as_posix()}"',
         constants, home_config, without_includes(read("modules/algorithm/controller.c")),
         io,
         function(driver, "DJIMotorControl"),
         "int main(void) {",
         "Motor_Init_Config_s baseline = " + yaw_config(baseline_gimbal) + ";",
         "Motor_Init_Config_s current = " + yaw_config(gimbal) + ";", tests]
with tempfile.TemporaryDirectory(prefix="yaw_real_pid_") as directory:
    cfile = Path(directory) / "test.c"
    exe = Path(directory) / "test.exe"
    cfile.write_text("\n".join(parts), encoding="utf-8")
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    str(cfile), "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
