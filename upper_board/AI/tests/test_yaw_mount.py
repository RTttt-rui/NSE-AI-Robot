"""Compare real PID/CAN polarity against bb44372 with explicitly matched gains.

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
definitions = read("application/robot_def.h").split("/* 稳定性改造前完整实现")[0]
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
static float test_dt=.001f;
static float DWT_GetDeltaT(uint32_t *counter) { *counter += 1000; return test_dt; }
static uint32_t test_us=10000, test_ms=10;
static uint64_t DWT_GetTimeline_us(void) { return test_us; }
static uint32_t HAL_GetTick(void) { return test_ms; }
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
static uint32_t test_primask;
static inline uint32_t __get_PRIMASK(void) { return test_primask; }
static inline void __disable_irq(void) { test_primask = 1; }
static inline void __set_PRIMASK(uint32_t mask) { test_primask = mask; }
typedef struct { void *can_handle; uint32_t tx_id; } CAN_Init_Config_s;
typedef struct { uint8_t tx_buff[8]; } CANInstance;
typedef struct { int unused; } DaemonInstance;
static int hcan1;
'''
io = r'''
static struct { float YawTotalAngle, Gyro[3]; } imu, *gimba_IMU_data = &imu;
static float yaw_speed_feedforward;
static float yaw_acceleration_feedforward, yaw_model_feedforward;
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
    c->current_feedforward_ptr = &yaw_acceleration_feedforward;
    yaw_speed_feedforward = 0;
    yaw_acceleration_feedforward = 0;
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

    /* 来源0cd590d：原测试比较两版原增益下的CAN字节完全相同。
     * 用户明确移植eabc876的速度Kp=60后，幅值允许变化；当前先独立核对
     * 新增益，再只对基线匹配该Kp，继续严格验证坐标/方向及其余控制路径。 */
    /* 来源3c0948f旧断言：near(current.controller_param_init_config.speed_PID.Kp,3000.0f);
     * 第二次实测后提高内环P至4500，Ki保持6000。 */
    /* 来源f48c3da旧断言：near(current.controller_param_init_config.speed_PID.Kp,4500.0f);
     * 555后正常速度P候选6500，仍检查实际GimbalInit初始化值。 */
    near(current.controller_param_init_config.speed_PID.Kp,6500.0f);
    assert(current.controller_setting_init_config.voltage_feedforward_merge==1);
    near(current.controller_param_init_config.speed_PID.Ki,6000.0f);
    near(current.controller_param_init_config.speed_PID.Kd,0.0f);
    near(current.controller_param_init_config.angle_PID.Kd,0.0f);
    Motor_Init_Config_s matched_baseline = baseline;
    matched_baseline.controller_param_init_config.speed_PID.Kp =
        current.controller_param_init_config.speed_PID.Kp;
    matched_baseline.controller_param_init_config.speed_PID.Ki =
        current.controller_param_init_config.speed_PID.Ki;
    matched_baseline.controller_param_init_config.angle_PID.Kp =
        current.controller_param_init_config.angle_PID.Kp;

    // With equal gains, output/mapping preserve stationary home CAN bytes from bb44372.
    const uint16_t positions[] = {2200, 2576, 2600, 2624, 3000, 3904, 0, 8191};
    for (size_t i = 0; i < sizeof(positions)/sizeof(positions[0]); ++i) {
        // 旧调用：home_command(&baseline, baseline_home, positions[i]);
        int previous = home_command(&matched_baseline, baseline_home, positions[i]);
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

    // 左下真正读取电机编码器；验证8191/0回绕两侧驱动力方向与5000限制。
    Motor_Init_Config_s mechanical_config=current;
    mechanical_config.controller_param_init_config.angle_PID.Kp=5;
    mechanical_config.controller_param_init_config.speed_PID.Kp=60;
    mechanical_config.controller_param_init_config.speed_PID.Ki=0;
    mechanical_config.controller_param_init_config.speed_PID.MaxOut=5000;
    for (size_t i=0;i<sizeof(positions)/sizeof(positions[0]);i++) {
        configure(&mechanical_config,100);motor.motor_type=GM6020;
        motor.motor_settings.angle_feedback_source=MOTOR_FEED;
        motor.measure.total_angle=360+positions[i]*360.0f/8192.0f;
        int error=GimbalYawEncoderDelta(positions[i],GIMBAL_YAW_CENTER_ECD);
        motor.motor_controller.pid_ref=motor.measure.total_angle-error*360.0f/8192.0f;
        imu.YawTotalAngle=-150;DJIMotorControl();int first=command();
        near(motor.motor_controller.angle_PID.Measure,motor.measure.total_angle);
        imu.YawTotalAngle=99;DJIMotorControl();assert(command()==first);
        assert(error==0 ? command()==0 : error*command()<0);
        assert(abs(command())<=5000);
    }
    imu.YawTotalAngle=37;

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
    assert(isnan(motor.trace.signal[0]) && isnan(motor.trace.signal[3]));
    assert(motor.trace.signal[9]==0 && motor.trace.signal[10]==-1);

    // Actual acceleration contribution is added after speed PID, then limited to configured 10000.
    configure(&current,1000); motor.motor_type=GM6020;
    motor.motor_controller.speed_PID.Kp=60;motor.motor_controller.speed_PID.Ki=0; // Isolate trace arithmetic.
    motor.motor_controller.pid_ref=imu.YawTotalAngle;
    motor.trace_context=(DJIMotorTraceContext){.angle_zero_deg=30,.target_acceleration=12,
        .vision_rx_tick_ms=5,.vision_valid=1};
    yaw_speed_feedforward=4; yaw_acceleration_feedforward=1000.75f;
    DJIMotorControl();
    near(motor.trace.signal[0],7); near(motor.trace.signal[1],7);
    near(motor.trace.signal[2],4); near(motor.trace.signal[3],0);
    near(motor.trace.signal[4],4); near(motor.trace.signal[5],12);
    near(motor.trace.signal[6],1000.75f); near(motor.trace.signal[7],240);
    near(motor.trace.signal[8],1240.75f); near(motor.trace.signal[9],1240);
    near(motor.trace.signal[10],5); assert(motor.trace.timestamp_us==test_us);
    yaw_acceleration_feedforward=100000;DJIMotorControl();assert(command()==GIMBAL_YAW_TORQUE_LIMIT);
    yaw_acceleration_feedforward=-100000;DJIMotorControl();assert(command()==-GIMBAL_YAW_TORQUE_LIMIT);
    motor.motor_settings.feedback_reverse_flag=FEEDBACK_DIRECTION_REVERSE;
    DJIMotorControl();assert(command()==GIMBAL_YAW_TORQUE_LIMIT && motor.trace.signal[9]==command());
    motor.trace_context.vision_rx_tick_ms=UINT32_MAX-4;test_ms=3;
    DJIMotorControl();near(motor.trace.signal[10],8);

    configure(&current,1000);motor.motor_type=GM6020;
    float feed=1e9f;motor.motor_settings.feedforward_flag|=CURRENT_FEEDFORWARD;
    motor.motor_controller.current_feedforward_ptr=&feed;
    DJIMotorControl();assert(abs(command())<=GIMBAL_YAW_TORQUE_LIMIT);
    feed=NAN;DJIMotorControl();assert(command()==0);
    // Integrator cannot wind further into total FF+PID clipping; opposite increments can unwind.
    configure(&current,1000);motor.motor_type=GM6020;
    motor.motor_controller.angle_PID.Kp=0;
    motor.motor_controller.speed_PID.Kp=1;motor.motor_controller.speed_PID.Ki=100;
    imu.Gyro[2]=0;yaw_speed_feedforward=1;yaw_acceleration_feedforward=20000;
    DJIMotorControl();near(motor.motor_controller.speed_PID.Iout,0);assert(command()==10000);
    motor.motor_controller.speed_PID.Iout=10;
    yaw_speed_feedforward=-1;DJIMotorControl();DJIMotorControl(); // First trapezoidal reversal increment is zero.
    assert(motor.motor_controller.speed_PID.Iout<10); // Unwind while FF still saturates positively.
    motor.motor_settings.feedback_reverse_flag=FEEDBACK_DIRECTION_REVERSE;
    motor.motor_controller.speed_PID.Iout=0;yaw_speed_feedforward=1;
    DJIMotorControl();near(motor.motor_controller.speed_PID.Iout,0);assert(command()==-10000);
    motor.motor_controller.speed_PID.Iout=50;test_dt=1;DJIMotorControl();
    near(motor.motor_controller.speed_PID.Iout,0);test_dt=.001f; // Stop-gap dt guard must not resurrect old I.
    motor.motor_controller.speed_PID.Iout=123;DJIMotorStop(&motor);DJIMotorControl();
    assert(command()==0&&motor.motor_controller.speed_PID.Iout==0);

    /* 第二次实测中+12412前馈压过-10000反馈。真实新路径必须允许反馈越过自身MaxOut，
     * 但合成后的CAN仍受10000限制；覆盖两个运动方向及最终输出反向。 */
    for(int sign=-1;sign<=1;sign+=2) {
        configure(&current,1000);motor.motor_type=GM6020;
        motor.motor_controller.angle_PID.Kp=0;motor.motor_controller.speed_PID.Ki=0;
        imu.Gyro[2]=3.0f*sign;yaw_speed_feedforward=0;yaw_acceleration_feedforward=12412.0f*sign;
        DJIMotorControl();
        /* 来源f48c3da旧4500期望，保留代码对照：
         * near(motor.trace.signal[7],-13500.0f*sign);
         * near(motor.trace.signal[8],-1088.0f*sign);
         * assert(command()==-1088*sign);
         * 6500下同一反向制动工况的反馈应完整保留-19500，再合成-7088。 */
        near(motor.trace.signal[7],-19500.0f*sign);
        near(motor.trace.signal[8],-7088.0f*sign);
        assert(command()==-7088*sign);
        near(motor.motor_controller.speed_PID.MaxOut,10000); // 永不临时篡改PID配置。
        motor.motor_settings.feedback_reverse_flag=FEEDBACK_DIRECTION_REVERSE;
        /* 来源f48c3da旧期望command()==1088*sign；当前输出反向后为7088。 */
        DJIMotorControl();assert(command()==7088*sign);
        imu.Gyro[2]=8.0f*sign;DJIMotorControl();
        assert(command()==10000*sign && fabsf(motor.trace.signal[7])>10000);
    }

    /* opt-in关闭时保留旧预限幅行为，Pitch初始化默认必须关闭。 */
    configure(&current,1000);motor.motor_type=GM6020;
    motor.motor_settings.voltage_feedforward_merge=0;
    motor.motor_controller.angle_PID.Kp=0;motor.motor_controller.speed_PID.Ki=0;
    imu.Gyro[2]=3;yaw_acceleration_feedforward=12412;
    DJIMotorControl();near(motor.trace.signal[7],-10000);assert(command()==2412);
    motor.motor_settings.voltage_feedforward_merge=1;motor.motor_type=M3508;
    DJIMotorControl();near(motor.trace.signal[7],-10000);assert(command()==2412);
    motor.motor_type=GM6020;motor.motor_controller.speed_PID.Improve|=PID_OutputFilter;
    motor.motor_controller.speed_PID.Output_LPF_RC=0;
    DJIMotorControl();near(motor.trace.signal[7],-10000);assert(command()==2412);
    motor.motor_controller.speed_PID.Improve&=~PID_OutputFilter;
    motor.motor_settings.close_loop_type|=CURRENT_LOOP;
    PID_Init_Config_s current_cfg={.Kp=1,.MaxOut=10000};
    PIDInit(&motor.motor_controller.current_PID,&current_cfg);
    DJIMotorControl();near(motor.trace.signal[7],-10000);assert(command()==2412);

    // 配合归中配置时，零前馈保持原5000驱动能力，停止仍清空输出及积分。
    configure(&current,100);motor.motor_type=GM6020;
    PID_Init_Config_s home_speed={.Kp=60,.MaxOut=5000};
    PIDInit(&motor.motor_controller.speed_PID,&home_speed);
    imu.Gyro[2]=100;DJIMotorControl();assert(command()==-5000);
    motor.motor_controller.speed_PID.Iout=123;DJIMotorStop(&motor);DJIMotorControl();
    assert(command()==0 && motor.motor_controller.speed_PID.Iout==0);
    PIDInstance pid;PID_Init_Config_s cfg={.Kp=1,.Ki=1,.Kd=1,.MaxOut=100};PIDInit(&pid,&cfg);
    assert(PIDCalculate(&pid,NAN,1)==0);test_dt=0;assert(PIDCalculate(&pid,0,1)==0);
    test_dt=1;assert(PIDCalculate(&pid,0,1)==0);test_dt=.001f;
    assert(isfinite(PIDCalculate(&pid,0,1)));

    // 来源0cd590d旧输出：preserves bb44372 home output from both sides/wrap。
    /* 来源3c0948f旧提示：real PID/CAN validates round-2 PI ... */
    printf("PASS: real PID/CAN validates round-3 PI, merged FF braking, opt-in isolation, polarity, trace, anti-windup and 10000 limit\n");
    return 0;
}
'''
parts = [standard, without_includes(read("modules/algorithm/controller.h")),
         without_includes(read("modules/motor/motor_def.h")),
         without_includes(read("modules/motor/DJImotor/dji_motor.h")),
         f'#include "{(ROOT / "application/gimbal/gimbal.h").as_posix()}"',
         constants, home_config, without_includes(read("modules/algorithm/controller.c")),
         io,
         function(driver, "DJIMotorStop"), function(driver, "DJIMotorTraceStopped"), function(driver, "DJIMotorControl"),
         "int main(void) {",
         "Motor_Init_Config_s baseline = " + yaw_config(baseline_gimbal) + ";",
         "Motor_Init_Config_s current = " + yaw_config(gimbal) + ";", tests]
with tempfile.TemporaryDirectory(prefix="yaw_real_pid_") as directory:
    cfile = Path(directory) / "test.c"
    exe = Path(directory) / "test.exe"
    cfile.write_text("\n".join(parts), encoding="utf-8")
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-DGIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE=0",
                    str(cfile), "-lm", "-o", str(exe)], check=True)
    # 来源3c0948f无timeout；限制断言异常/Windows错误报告挂起的最长等待时间。
    subprocess.run([str(exe)], check=True, timeout=20)

# 历史实现：e563b96；稳定性优化前版本，仅作对照，当前实现见上方。
# 旧版 | """Compare real PID/CAN code against the working-home bb44372 baseline.
# 旧版 |
# 旧版 | Run: python AI/tests/test_yaw_mount.py
# 旧版 | Only CAN I/O and the 1 ms clock are mocked. The plant sign follows the outward-force diagnosis (+CAN => +IMU);
# 旧版 | these tests cannot measure the real motor or prove stability on hardware.
# 旧版 | """
# 旧版 | from pathlib import Path
# 旧版 | import re
# 旧版 | import subprocess
# 旧版 | import tempfile
# 旧版 |
# 旧版 | ROOT = Path(__file__).resolve().parents[2]
# 旧版 | BASELINE = "bb44372699516c3ac7059c3b8ddaebd217ee6ae5"
# 旧版 |
# 旧版 |
# 旧版 | def read(name):
# 旧版 |     return (ROOT / name).read_text(encoding="utf-8")
# 旧版 |
# 旧版 |
# 旧版 | def without_includes(source):
# 旧版 |     return re.sub(r"^#include[^\n]*", "", source, flags=re.M)
# 旧版 |
# 旧版 |
# 旧版 | def function(source, name):
# 旧版 |     return re.search(r"^(?:static )?void " + name +
# 旧版 |                      r"\([^\n]*\)\s*\{.*?^\}", source, re.M | re.S).group(0)
# 旧版 |
# 旧版 |
# 旧版 | def yaw_config(source):
# 旧版 |     return re.search(r"Motor_Init_Config_s yaw_config = (\{.*?GM6020\s*\})\s*;",
# 旧版 |                      source, re.S).group(1)
# 旧版 |
# 旧版 |
# 旧版 | gimbal = read("application/gimbal/gimbal.c")
# 旧版 | driver = read("modules/motor/DJImotor/dji_motor.c")
# 旧版 | definitions = read("application/robot_def.h")
# 旧版 | baseline_gimbal = subprocess.run(
# 旧版 |     ["git", "show", BASELINE + ":application/gimbal/gimbal.c"],
# 旧版 |     cwd=ROOT, check=True, capture_output=True, encoding="utf-8",
# 旧版 | ).stdout
# 旧版 | constants = "\n".join(
# 旧版 |     line for line in definitions.splitlines()
# 旧版 |     if re.match(r"#define (?:GIMBAL_YAW_|YAW_CHASSIS_ALIGN_ECD)", line)
# 旧版 | )
# 旧版 | home_config = re.search(r"static const GimbalYawHomeConfig yaw_home_config = \{.*?\};",
# 旧版 |                         gimbal, re.S).group(0)
# 旧版 | standard = r'''
# 旧版 | #include <assert.h>
# 旧版 | #include <stdint.h>
# 旧版 | #include <stdio.h>
# 旧版 | #include <stdlib.h>
# 旧版 | #include <string.h>
# 旧版 | #include <math.h>
# 旧版 | static float DWT_GetDeltaT(uint32_t *counter) { *counter += 1000; return 0.001f; }
# 旧版 | typedef struct { void *can_handle; uint32_t tx_id; } CAN_Init_Config_s;
# 旧版 | typedef struct { uint8_t tx_buff[8]; } CANInstance;
# 旧版 | typedef struct { int unused; } DaemonInstance;
# 旧版 | static int hcan1;
# 旧版 | '''
# 旧版 | io = r'''
# 旧版 | static struct { float YawTotalAngle, Gyro[3]; } imu, *gimba_IMU_data = &imu;
# 旧版 | static float yaw_speed_feedforward;
# 旧版 | static DJIMotorInstance motor, *dji_motor_instance[] = {&motor};
# 旧版 | static const size_t idx = 1;
# 旧版 | static CANInstance sender_assignment[6];
# 旧版 | static uint8_t sender_enable_flag[6];
# 旧版 | #define CANTransmit(sender, timeout) ((void)(sender), (void)(timeout))
# 旧版 | static void near(float a, float b) { assert(fabsf(a-b) < 0.003f); }
# 旧版 |
# 旧版 | static void configure(const Motor_Init_Config_s *config, float max_speed) {
# 旧版 |     memset(&motor, 0, sizeof(motor));
# 旧版 |     motor.motor_settings = config->controller_setting_init_config;
# 旧版 |     Motor_Controller_s *c = &motor.motor_controller;
# 旧版 |     PID_Init_Config_s angle = config->controller_param_init_config.angle_PID;
# 旧版 |     PID_Init_Config_s speed = config->controller_param_init_config.speed_PID;
# 旧版 |     angle.MaxOut = max_speed;
# 旧版 |     PIDInit(&c->angle_PID, &angle);
# 旧版 |     PIDInit(&c->speed_PID, &speed);
# 旧版 |     c->angle_PID.Measure = c->angle_PID.Last_Measure = imu.YawTotalAngle;
# 旧版 |     c->speed_PID.Measure = c->speed_PID.Last_Measure = imu.Gyro[2];
# 旧版 |     c->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
# 旧版 |     c->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
# 旧版 |     c->speed_feedforward_ptr = &yaw_speed_feedforward;
# 旧版 |     yaw_speed_feedforward = 0;
# 旧版 |     motor.stop_flag = MOTOR_ENALBED;
# 旧版 | }
# 旧版 |
# 旧版 | static int command(void) {
# 旧版 |     return (int16_t)((uint16_t)sender_assignment[0].tx_buff[0] << 8 |
# 旧版 |                      sender_assignment[0].tx_buff[1]);
# 旧版 | }
# 旧版 |
# 旧版 | static float home_error(uint16_t ecd, GimbalYawHomeConfig config) {
# 旧版 |     GimbalYawHome home = {.state = YAW_HOME_SEEK};
# 旧版 |     GimbalYawHomeUpdate(&home, &config, 500, 1, 1, ecd,
# 旧版 |                         imu.YawTotalAngle, imu.Gyro[2]);
# 旧版 |     return home.imu_zero_deg - imu.YawTotalAngle;
# 旧版 | }
# 旧版 |
# 旧版 | static int home_command(const Motor_Init_Config_s *motor_config,
# 旧版 |                         GimbalYawHomeConfig home_config, uint16_t ecd) {
# 旧版 |     configure(motor_config, GIMBAL_YAW_HOME_MAX_SPEED_REF);
# 旧版 |     motor.motor_controller.pid_ref = imu.YawTotalAngle + home_error(ecd, home_config);
# 旧版 |     DJIMotorControl();
# 旧版 |     return command();
# 旧版 | }
# 旧版 | '''
# 旧版 | tests = r'''
# 旧版 |     GimbalYawHomeConfig baseline_home = yaw_home_config;
# 旧版 |     baseline_home.encoder_to_imu_dir = 1;
# 旧版 |     imu.YawTotalAngle = 37;
# 旧版 |     imu.Gyro[2] = 0;
# 旧版 |     assert(baseline.controller_setting_init_config.feedback_reverse_flag == FEEDBACK_DIRECTION_NORMAL);
# 旧版 |     assert(current.controller_setting_init_config.feedback_reverse_flag == FEEDBACK_DIRECTION_NORMAL);
# 旧版 |     near(yaw_home_config.encoder_to_imu_dir, 1);
# 旧版 |     assert(current.controller_setting_init_config.motor_reverse_flag == MOTOR_DIRECTION_NORMAL);
# 旧版 |
# 旧版 |     // Restored output/mapping preserves stationary home CAN bytes from bb44372.
# 旧版 |     const uint16_t positions[] = {2200, 2576, 2600, 2624, 3000, 3904, 0, 8191};
# 旧版 |     for (size_t i = 0; i < sizeof(positions)/sizeof(positions[0]); ++i) {
# 旧版 |         int previous = home_command(&baseline, baseline_home, positions[i]);
# 旧版 |         int revised = home_command(&current, yaw_home_config, positions[i]);
# 旧版 |         assert(previous == revised);
# 旧版 |         int error = GimbalYawEncoderDelta(positions[i], GIMBAL_YAW_CENTER_ECD);
# 旧版 |         assert(error == 0 ? revised == 0 : error * revised < 0);
# 旧版 |         // The rejected paired reverse config starts identically while stationary.
# 旧版 |         Motor_Init_Config_s rejected = current;
# 旧版 |         GimbalYawHomeConfig rejected_home = yaw_home_config;
# 旧版 |         rejected.controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE;
# 旧版 |         rejected_home.encoder_to_imu_dir = -1;
# 旧版 |         assert(home_command(&rejected, rejected_home, positions[i]) == previous);
# 旧版 |     }
# 旧版 |
# 旧版 |     // Inferred from outward force under REVERSE: +CAN produces +IMU acceleration.
# 旧版 |     // Check restored damping, and show why paired reversal can home then run away.
# 旧版 |     const float speeds[] = {-1, 1};
# 旧版 |     for (size_t i = 0; i < 2; ++i) {
# 旧版 |         imu.Gyro[2] = speeds[i];
# 旧版 |         int previous = home_command(&baseline, baseline_home, GIMBAL_YAW_CENTER_ECD);
# 旧版 |         int revised = home_command(&current, yaw_home_config, GIMBAL_YAW_CENTER_ECD);
# 旧版 |         assert(previous * speeds[i] < 0);
# 旧版 |         assert(revised * speeds[i] < 0); // Restored output opposes IMU velocity.
# 旧版 |         Motor_Init_Config_s rejected = current;
# 旧版 |         GimbalYawHomeConfig rejected_home = yaw_home_config;
# 旧版 |         rejected.controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE;
# 旧版 |         rejected_home.encoder_to_imu_dir = -1;
# 旧版 |         assert(home_command(&rejected, rejected_home, GIMBAL_YAW_CENTER_ECD) * speeds[i] > 0);
# 旧版 |     }
# 旧版 |     imu.Gyro[2] = 0;
# 旧版 |
# 旧版 |     // Positive/negative manual or vision targets remain in unchanged IMU units.
# 旧版 |     const float targets[] = {-10, 0, 10};
# 旧版 |     for (size_t i = 0; i < 3; ++i) {
# 旧版 |         configure(&current, current.controller_param_init_config.angle_PID.MaxOut);
# 旧版 |         motor.motor_controller.pid_ref = imu.YawTotalAngle + targets[i];
# 旧版 |         DJIMotorControl();
# 旧版 |         near(motor.motor_controller.angle_PID.Ref, imu.YawTotalAngle + targets[i]);
# 旧版 |         near(motor.motor_controller.angle_PID.Measure, imu.YawTotalAngle);
# 旧版 |         assert(targets[i] == 0 ? command() == 0 : command() * targets[i] > 0);
# 旧版 |     }
# 旧版 |     for (size_t i = 0; i < 2; ++i) {
# 旧版 |         configure(&current, 1000);
# 旧版 |         motor.motor_controller.pid_ref = imu.YawTotalAngle;
# 旧版 |         yaw_speed_feedforward = speeds[i];
# 旧版 |         DJIMotorControl();
# 旧版 |         near(motor.motor_controller.speed_PID.Ref, speeds[i]);
# 旧版 |         assert(command() * speeds[i] > 0);
# 旧版 |     }
# 旧版 |     motor.stop_flag = MOTOR_STOP;
# 旧版 |     DJIMotorControl();
# 旧版 |     assert(command() == 0);
# 旧版 |
# 旧版 |     printf("PASS: real PID/CAN preserves bb44372 home output from both sides/wrap; restores damping, IMU targets/FF and stop; rejected reversal amplifies velocity\n");
# 旧版 |     return 0;
# 旧版 | }
# 旧版 | '''
# 旧版 | parts = [standard, without_includes(read("modules/algorithm/controller.h")),
# 旧版 |          without_includes(read("modules/motor/motor_def.h")),
# 旧版 |          without_includes(read("modules/motor/DJImotor/dji_motor.h")),
# 旧版 |          f'#include "{(ROOT / "application/gimbal/gimbal.h").as_posix()}"',
# 旧版 |          constants, home_config, without_includes(read("modules/algorithm/controller.c")),
# 旧版 |          io,
# 旧版 |          function(driver, "DJIMotorControl"),
# 旧版 |          "int main(void) {",
# 旧版 |          "Motor_Init_Config_s baseline = " + yaw_config(baseline_gimbal) + ";",
# 旧版 |          "Motor_Init_Config_s current = " + yaw_config(gimbal) + ";", tests]
# 旧版 | with tempfile.TemporaryDirectory(prefix="yaw_real_pid_") as directory:
# 旧版 |     cfile = Path(directory) / "test.c"
# 旧版 |     exe = Path(directory) / "test.exe"
# 旧版 |     cfile.write_text("\n".join(parts), encoding="utf-8")
# 旧版 |     subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
# 旧版 |                     str(cfile), "-lm", "-o", str(exe)], check=True)
# 旧版 |     subprocess.run([str(exe)], check=True)
