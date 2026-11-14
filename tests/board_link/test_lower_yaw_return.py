"""真实下板GimbalTask/PID/LK发送回归；只替代硬件边界，不模拟电机性能。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOWER = ROOT / "NSE-AI-Roboat"


def read(path):
    return (LOWER / path).read_text(encoding="utf-8").split("/* 稳定性改造前完整实现")[0].split("/* =============================================================================")[0]


def no_includes(text):
    return re.sub(r"^#include[^\n]*", "", text, flags=re.M)


def function(text, name):
    return re.search(r"^(?:static )?(?:void|float|uint8_t) " + name +
                     r"\([^\n]*\).*?^\}", text, re.M | re.S).group(0)


gimbal = read("application/gimbal/gimbal.c")
driver = read("modules/motor/LKmotor/LK9025.c")
definitions = read("application/robot_def.h")
macros = "\n".join(line for line in definitions.splitlines()
                   if re.match(r"#define (?:YAW_|GYRO2GIMBAL_)", line))
enums = re.search(r"typedef enum\s*\{[^}]*\}\s*gimbal_mode_e;", definitions).group(0)
config = re.search(r"Motor_Init_Config_s lk_yaw_config = (\{.*?\.motor_type = LK9025,\s*\});",
                   gimbal, re.S).group(1)
stubs = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "stability_control.h"
#include "rezero_control.h"
typedef struct { void *can_handle; uint32_t tx_id; } CAN_Init_Config_s;
typedef struct { uint8_t tx_buff[8]; } CANInstance;
typedef struct { int online; } DaemonInstance;
typedef struct { float YawTotalAngle,Gyro[3]; } attitude_t;
typedef struct { int unused; } Publisher_t;
typedef struct { int unused; } Subscriber_t;
static uint32_t tick;
static int hcan1;
static float DWT_GetDeltaT(uint32_t *p) { *p+=1000;return .001f; }
static uint32_t HAL_GetTick(void) { return tick; }
static int INS_IsValid(void) { return 1; }
static int DaemonIsOnline(DaemonInstance *d) { return d && d->online; }
#define CANTransmit(a,b) ((void)(a),(void)(b))
#define SubGetMessage(a,b) ((void)(a),(void)(b))
#define PubPushMessage(a,b) ((void)(a),(void)(b))
#define JScopeSend4(a,b,c,d) ((void)(a),(void)(b),(void)(c),(void)(d))
'''
messages = r'''
typedef struct {
    attitude_t gimbal_imu_data;
    float yaw_motor_single_round_angle,yaw_encoder_relative_angle,yaw_imu_control_angle;
    int32_t yaw_encoder_error_count;
    uint16_t yaw_encoder_ecd;
    uint8_t yaw_follow_ready;
    float yaw_speed_rad_s;
    uint8_t yaw_feedback_online;
    uint32_t rezero_home_id;
    uint8_t rezero_fault;
} Gimbal_Upload_Data_s;
typedef struct {
    gimbal_mode_e gimbal_mode;
    float yaw_speed_cmd;
    uint8_t chassis_follow_active;
    uint32_t reset_id;
    uint8_t reset_phase;
} Gimbal_Ctrl_Cmd_s;
'''
state = r'''
static CANInstance motor_can;
static DaemonInstance daemon={1};
static attitude_t imu;
static void near(float a,float b) { assert(fabsf(a-b)<.005f); }
static void step(float relative_deg) {
    int32_t count=(int32_t)(relative_deg/YAW_ENCODER_DEG_PER_COUNT);
    motor.measure.ecd=(uint16_t)(YAW_CHASSIS_ALIGN_ECD+count);
    motor.measure.total_angle=(float)motor.measure.ecd*YAW_ENCODER_DEG_PER_COUNT;
    motor.feedback_sequence++;tick+=5;GimbalTask();LKMotorControl();
    assert(isfinite(motor.output_current) && fabsf(motor.output_current)<=400);
}
'''
tests = r'''
int main(void) {
    gimba_IMU_data=&imu;yaw_motor=&motor;
    Motor_Init_Config_s cfg=CONFIG;
    PIDInit(&motor.angle_PID,&cfg.controller_param_init_config.angle_PID);
    PIDInit(&motor.speed_PID,&cfg.controller_param_init_config.speed_PID);
    motor.motor_settings=cfg.controller_setting_init_config;
    motor.other_angle_feedback_ptr=&yaw_imu_control_angle;
    motor.other_speed_feedback_ptr=&imu.Gyro[2];
    motor.motor_can_ins=&motor_can;motor.daemon=&daemon;
    motor.feedback_received=1;motor.output_limit=400;
    yaw_home_state=YAW_HOME_DONE;yaw_feedback_stable=1;
    yaw_feedback_sample_seen=1;yaw_was_online=1;
    motor.measure.ecd=(uint16_t)(YAW_CHASSIS_ALIGN_ECD+90/YAW_ENCODER_DEG_PER_COUNT);
    yaw_last_feedback_ecd=motor.measure.ecd;
    gimbal_cmd_recv.gimbal_mode=GIMBAL_GYRO_MODE;step(90);
    assert(!yaw_mode_return_active && motor.motor_settings.angle_feedback_source==OTHER_FEED);
    // 退出小陀螺：实际任务切入编码器环，并只对本次回中提高速度上限。
    gimbal_cmd_recv.gimbal_mode=GIMBAL_FREE_MODE;gimbal_cmd_recv.chassis_follow_active=1;
    step(90);assert(yaw_mode_return_active);
    near(motor.angle_PID.MaxOut,1.5f);near(motor.angle_PID.Output,-1.5f);
    near(motor.angle_PID.Kp,3);near(motor.speed_PID.Kp,90);near(motor.speed_PID.MaxOut,400);
    step(75);step(60);step(45);step(30);step(15);step(6);
    assert(motor.angle_PID.MaxOut>1 && motor.angle_PID.MaxOut<1.5f);
    step(2);near(motor.angle_PID.MaxOut,1);
    step(0);assert(!yaw_mode_return_active);near(motor.angle_PID.MaxOut,1);
    // 随动打杆/松杆保持旧行为，不重新触发切档提速。
    gimbal_cmd_recv.yaw_speed_cmd=330;step(0);
    assert(!yaw_mode_return_active && motor.motor_settings.outer_loop_type==SPEED_LOOP);
    near(motor.pid_ref,1);
    gimbal_cmd_recv.yaw_speed_cmd=0;step(0);near(motor.angle_PID.MaxOut,1);
    // 再次切换时打杆优先；清杆后仍不补执行上次切档回中。
    gimbal_cmd_recv.gimbal_mode=GIMBAL_GYRO_MODE;step(-15);
    gimbal_cmd_recv.gimbal_mode=GIMBAL_FREE_MODE;gimbal_cmd_recv.yaw_speed_cmd=330;step(-15);
    assert(!yaw_mode_return_active);
    gimbal_cmd_recv.yaw_speed_cmd=0;step(-15);near(motor.angle_PID.MaxOut,1);
    // 新一轮切档允许重新启用；停止、反馈掉线立即撤销，发送A1零命令。
    gimbal_cmd_recv.gimbal_mode=GIMBAL_GYRO_MODE;step(-15);
    gimbal_cmd_recv.gimbal_mode=GIMBAL_FREE_MODE;step(-15);
    assert(yaw_mode_return_active && motor.angle_PID.Output>0);
    gimbal_cmd_recv.gimbal_mode=GIMBAL_ZERO_FORCE;step(-15);
    assert(!yaw_mode_return_active && motor.stop_flag==MOTOR_STOP && motor.output_current==0);
    assert(motor_can.tx_buff[0]==0xA1 && motor_can.tx_buff[4]==0 && motor_can.tx_buff[5]==0);
    gimbal_cmd_recv.gimbal_mode=GIMBAL_GYRO_MODE;step(-15);
    gimbal_cmd_recv.gimbal_mode=GIMBAL_FREE_MODE;step(-15);assert(yaw_mode_return_active);
    daemon.online=0;step(-15);assert(!yaw_mode_return_active && motor.output_current==0);
    // 反馈恢复后的上电/重新归中仍走原2rad/s路径，新的切档上限不接管它。
    daemon.online=1;
    for(unsigned i=0;i<110;i++)step(-15);
    assert(yaw_home_state==YAW_HOME_ACTIVE && !yaw_mode_return_active);
    near(motor.angle_PID.MaxOut,2);
    // 最近机械零位仍按16bit最短路径计算，跨0无整圈追赶。
    for(unsigned i=0;i<2;i++) {
        uint16_t ecd=i?65535:0;
        float target=GimbalEncoderTargetAngle(ecd,720);
        assert(fabsf(target-720)<=180);
    }
    // Cancelled manual reset restores the original startup-home state instead of retry-locking.
    yaw_home_state=YAW_HOME_DONE;yaw_home_target_angle=123.0f;
    rezero_prior_home_state=YAW_HOME_DONE;rezero_prior_home_target_angle=123.0f;
    rezero_seen_id=17;rezero_home_id=0;rezero_home_started=1;rezero_fault=1;
    gimbal_cmd_recv.gimbal_mode=GIMBAL_GYRO_MODE;
    gimbal_cmd_recv.reset_id=0;gimbal_cmd_recv.reset_phase=RZ_IDLE;
    step(0);
    assert(yaw_home_state==YAW_HOME_DONE && yaw_home_target_angle==123.0f);
    assert(!rezero_seen_id && !rezero_fault);
    puts("PASS: production lower Yaw spin-to-follow return, taper, unchanged manual follow and stop/loss gates");
}
'''.replace("CONFIG", config)
prefix = gimbal.split("// static BMI088Instance")[0]
parts = [stubs, no_includes(read("modules/algorithm/controller.h")),
         no_includes(read("modules/motor/motor_def.h")), no_includes(read("modules/motor/LKmotor/LK9025.h")),
         macros, enums, messages, no_includes(read("modules/algorithm/controller.c")), no_includes(prefix)]
# 驱动函数需要注册数组声明在前；任务和测试共用同一实例。
parts.append("static LKMotorInstance motor,*lkmotor_instance[]={&motor};\nstatic const uint8_t idx=1;")
parts += [function(driver, name) for name in ("LKMotorClampOutput", "LKMotorResetPID", "LKMotorControl",
          "LKMotorStop", "LKMotorEnable", "LKMotorSetRef", "LKMotorChangeFeed", "LKMotorOuterLoop", "LKMotorIsOnline")]
parts += [function(gimbal,"GimbalTask"), state, tests]
with tempfile.TemporaryDirectory(prefix="nse_yaw_return_") as directory:
    cfile=Path(directory)/"test.c";exe=Path(directory)/"test.exe"
    cfile.write_text("\n".join(parts),encoding="utf-8")
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",
                    "-I"+str(ROOT/"common/board_link"),str(cfile),"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
