"""Exercise real home/normal PID profile transitions, without hardware."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
gimbal = (ROOT/"application/gimbal/gimbal.c").read_text(encoding="utf-8")
defs = (ROOT/"application/robot_def.h").read_text(encoding="utf-8").split("/* 稳定性改造前完整实现")[0]
constants = "\n".join(line for line in defs.splitlines() if re.match(r"#define GIMBAL_YAW_", line))
mode_enum = re.search(r"typedef enum\s*\{[^}]*\}\s*gimbal_mode_e;", defs).group(0)


def read(path):
    return re.sub(r"^#include[^\n]*", "", (ROOT/path).read_text(encoding="utf-8"), flags=re.M)


stubs = r'''
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
typedef struct { void *can_handle; uint32_t tx_id; } CAN_Init_Config_s;
typedef struct { uint8_t tx_buff[8]; } CANInstance;
typedef struct { int unused; } DaemonInstance;
static float DWT_GetDeltaT(uint32_t *counter) { *counter+=1000;return .001f; }
'''
state = r'''
static struct { float YawTotalAngle,Gyro[3]; } imu,*gimba_IMU_data=&imu;
static DJIMotorInstance yaw_storage,pitch_storage,*yaw_motor=&yaw_storage,*pitch_motor=&pitch_storage;
static GimbalYawHome yaw_home;
static struct { gimbal_mode_e gimbal_mode; uint8_t reset_phase, vision_control_valid; } gimbal_cmd_recv;
static PID_Init_Config_s yaw_normal_angle_config,yaw_normal_speed_config;
static float pitch_angle_feed,pitch_speed_feed;
'''
functions = "\n".join(re.search(r"^static void "+name+r"\([^\n]*\)\s*\{.*?^\}",
                                  gimbal, re.M|re.S).group(0)
                       for name in ("GimbalResetPIDHistory", "GimbalResetYawPID"))
cases = r'''
int main(void) {
    yaw_normal_angle_config=(PID_Init_Config_s){.Kp=GIMBAL_YAW_POSITION_KP,.MaxOut=1000};
    yaw_normal_speed_config=(PID_Init_Config_s){.Kp=GIMBAL_YAW_SPEED_KP,.Ki=GIMBAL_YAW_SPEED_KI,
        .IntegralLimit=GIMBAL_YAW_SPEED_INTEGRAL_LIMIT,.MaxOut=GIMBAL_YAW_TORQUE_LIMIT};
    yaw_home.state=YAW_HOME_SEEK;GimbalResetYawPID(100,0);
    assert(yaw_motor->motor_controller.angle_PID.Kp==5 && yaw_motor->motor_controller.speed_PID.Kp==60);
    assert(yaw_motor->motor_controller.speed_PID.Ki==0 && yaw_motor->motor_controller.speed_PID.MaxOut==5000);
    assert(yaw_motor->motor_controller.angle_PID.MaxOut==100);
    assert(fabsf(GIMBAL_YAW_SCAN_MAX_SPEED_REF-3.5f)<1e-6f);
    yaw_motor->motor_controller.speed_PID.Iout=999;
    yaw_home.state=YAW_HOME_READY;GimbalResetYawPID(1000,1);
    assert(yaw_motor->motor_controller.angle_PID.Kp==GIMBAL_YAW_POSITION_KP);
    /* 来源3c0948f旧断言P==3000；本轮已提升4500，归中仍60/5000。 */
    /* 来源f48c3da旧断言：assert(yaw_motor->motor_controller.speed_PID.Kp==4500 && yaw_motor->motor_controller.speed_PID.Ki==6000);
     * 555后当前正常参数从生产宏读取；归中/机械模式仍断言独立60/5000。 */
    assert(yaw_motor->motor_controller.speed_PID.Kp==GIMBAL_YAW_SPEED_KP && yaw_motor->motor_controller.speed_PID.Ki==GIMBAL_YAW_SPEED_KI);
    assert(yaw_motor->motor_controller.speed_PID.MaxOut==10000 && yaw_motor->motor_controller.speed_PID.Iout==0);
    gimbal_cmd_recv.gimbal_mode=GIMBAL_MECHANICAL_MODE;GimbalResetYawPID(1000,0);
    assert(yaw_motor->motor_controller.angle_PID.Kp==5 && yaw_motor->motor_controller.angle_PID.MaxOut==100);
    assert(yaw_motor->motor_controller.speed_PID.Kp==60 && yaw_motor->motor_controller.speed_PID.MaxOut==5000);
    gimbal_cmd_recv.gimbal_mode=GIMBAL_REZERO_MODE;gimbal_cmd_recv.reset_phase=RZ_SAMPLE;
    GimbalResetYawPID(1000,0);assert(yaw_motor->motor_controller.speed_PID.MaxOut==5000);
    assert(yaw_motor->motor_controller.angle_PID.MaxOut==GIMBAL_YAW_HOME_MAX_SPEED_REF);
    /* 9e40a48旧行为：GIMBAL_VISION_MODE始终恢复normal；现无目标扫描用保守5/60/5000，有目标才normal。 */
    gimbal_cmd_recv.gimbal_mode=GIMBAL_VISION_MODE;gimbal_cmd_recv.vision_control_valid=0;
    GimbalResetYawPID(1000,0);
    assert(yaw_motor->motor_controller.angle_PID.Kp==5 && yaw_motor->motor_controller.speed_PID.Kp==60);
    assert(yaw_motor->motor_controller.speed_PID.Ki==0 && yaw_motor->motor_controller.speed_PID.MaxOut==5000);
    assert(yaw_motor->motor_controller.angle_PID.MaxOut==GIMBAL_YAW_SCAN_MAX_SPEED_REF);
    gimbal_cmd_recv.vision_control_valid=1;GimbalResetYawPID(1000,0);
    assert(yaw_motor->motor_controller.angle_PID.Kp==GIMBAL_YAW_POSITION_KP);
    assert(yaw_motor->motor_controller.angle_PID.MaxOut==1000.0f);
    /* 来源f48c3da旧断言同上；检查视觉有效目标确实恢复本轮生产参数。 */
    assert(yaw_motor->motor_controller.speed_PID.Kp==GIMBAL_YAW_SPEED_KP && yaw_motor->motor_controller.speed_PID.Ki==GIMBAL_YAW_SPEED_KI);
    assert(yaw_motor->motor_controller.speed_PID.MaxOut==GIMBAL_YAW_TORQUE_LIMIT);
    /* 来源3c0948f旧提示normal restores 0.4/3000/6000/10000；对应旧参数只供对照。 */
    /* 来源f48c3da旧提示normal restores 0.4/4500/6000/10000；避免后续参数更新留下失真提示。 */
    puts("PASS: production home/mechanical profiles preserve 5/60/5000, normal restores configured PID gains and clears history");
}
'''
parts = [stubs, read("modules/algorithm/controller.h"), read("modules/motor/motor_def.h"),
         read("modules/motor/DJImotor/dji_motor.h"), constants, mode_enum,
         f'#include "{(ROOT.parent/"common/board_link/rezero_control.h").as_posix()}"',
         f'#include "{(ROOT/"application/gimbal/gimbal.h").as_posix()}"',
         read("modules/algorithm/controller.c"), state, functions, cases]
with tempfile.TemporaryDirectory(prefix="nse_yaw_profiles_") as directory:
    tmp=Path(directory);(tmp/"test.c").write_text("\n".join(parts),encoding="utf-8")
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",str(tmp/"test.c"),
                    "-lm","-o",str(tmp/"test.exe")],check=True)
    subprocess.run([str(tmp/"test.exe")],check=True,timeout=20)
