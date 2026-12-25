"""真实下板GimbalTask/PID/LK发送回归；只替代硬件边界，不模拟电机性能。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOWER = ROOT / "lower_board"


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
def active_lines(text):
    """过滤 #if 0 保留区，避免历史快照中的同名宏与当前生效定义重复。"""
    active = []
    stack = []  # (parent_disabled, current_branch_disabled)
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith("#if"):
            parent = (stack[-1][0] or stack[-1][1]) if stack else False
            cond = stripped.split(None, 1)[1].strip() if len(stripped.split(None, 1)) > 1 else ""
            stack.append((parent, parent or bool(re.match(r"0(?:\W|$)", cond))))
        elif stripped.startswith("#else") and stack:
            parent = stack[-1][0]
            stack[-1] = (parent, parent)
        elif stripped.startswith("#endif") and stack:
            stack.pop()
        elif not (stack and (stack[-1][0] or stack[-1][1])):
            active.append(line)
    return active


macros = "\n".join(line for line in active_lines(definitions)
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
#include "nse_board_config.h"
#include "stability_control.h"
#include "rezero_control.h"
#include "rtt_monitor_config.h"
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
static uint32_t test_primask;
static inline uint32_t __get_PRIMASK(void) { return test_primask; }
static inline void __disable_irq(void) { test_primask = 1; }
static inline void __set_PRIMASK(uint32_t mask) { test_primask = mask; }
#define CANTransmit(a,b) ((void)(a),(void)(b))
#define SubGetMessage(a,b) ((void)(a),(void)(b))
#define PubPushMessage(a,b) ((void)(a),(void)(b))
#define JScopeSend4(a,b,c,d) ((void)(a),(void)(b),(void)(c),(void)(d))
#if RTT_MONITOR_MODE == RTT_MONITOR_YAW
static unsigned jscope_sent;
static float jscope_values[11];
static uint64_t DWT_GetTimeline_us(void) { return (uint64_t)tick*1000; }
static unsigned JScopeSendSample(uint32_t timestamp,const float signals[11]) {
    assert(timestamp==tick*1000);memcpy(jscope_values,signals,sizeof(jscope_values));jscope_sent++;return 48;
}
#endif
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
    float vision_yaw_speed_rad_s;
    uint8_t vision_yaw_assist_active;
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
    // 来源4274436旧断言<=400；当前同时检查新限幅和实际A1命令。
    // 本轮上一候选：assert(isfinite(motor.output_current) && fabsf(motor.output_current)<=2000);
    // 9567be1前旧限幅1500；当前生产LK_YAW_STARTUP_OUTPUT_LIMIT=400。
    assert(isfinite(motor.output_current) && fabsf(motor.output_current)<=400);
    int16_t sent=(int16_t)((uint16_t)motor_can.tx_buff[4] | (uint16_t)motor_can.tx_buff[5]<<8);
    assert(sent==(int16_t)motor.output_current);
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
    // 来源4274436：motor.feedback_received=1;motor.output_limit=400;
    motor.feedback_received=1;LKMotorSetOutputLimit(&motor,LK_YAW_STARTUP_OUTPUT_LIMIT);
    // 9567be1前旧值：1rad/s产生400码P项、输出限制1500码；当前生产LK_YAW_SPEED_KP=90、LK_YAW_STARTUP_OUTPUT_LIMIT=400。
    motor.motor_settings.outer_loop_type=SPEED_LOOP;
    for(unsigned i=0;i<2;i++) {
        LKMotorStop(&motor);LKMotorEnable(&motor);
        LKMotorSetRef(&motor,i?-1.0f:1.0f);LKMotorControl();
        near(motor.speed_PID.Pout,i?-90.0f:90.0f);
        LKMotorSetRef(&motor,i?-100.0f:100.0f);LKMotorControl();
        // 本轮上一候选：near(motor.output_current,i?-2000.0f:2000.0f);
        near(motor.output_current,i?-400.0f:400.0f);
        int16_t sent=(int16_t)((uint16_t)motor_can.tx_buff[4] | (uint16_t)motor_can.tx_buff[5]<<8);
        // 本轮上一候选：assert(sent==(i?-2000:2000));
        assert(sent==(i?-400:400));
    }
    // PID上限临时高于应用限制，单独验证最终驱动钳位；随后恢复真实配置。
    motor.speed_PID.MaxOut=5000;LKMotorControl();
    // 本轮上一候选：assert(motor.output_current_unlimited < -2000);near(motor.output_current,-2000);
    assert(motor.output_current_unlimited < -400);near(motor.output_current,-400);
    motor.speed_PID.MaxOut=cfg.controller_param_init_config.speed_PID.MaxOut;
    LKMotorStop(&motor);
    motor.motor_settings=cfg.controller_setting_init_config;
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
    // 来源4274436：near(motor.angle_PID.Kp,3);near(motor.speed_PID.Kp,90);near(motor.speed_PID.MaxOut,400);
    // 9567be1前旧断言6/400/1500保留对照；9567be1改回后当前生产值恢复为3/90/400。
    // 本轮上一候选：near(motor.angle_PID.Kp,6);near(motor.speed_PID.Kp,400);near(motor.speed_PID.MaxOut,1500);
    near(motor.angle_PID.Kp,3);near(motor.speed_PID.Kp,90);near(motor.speed_PID.MaxOut,400);
    step(75);step(60);step(45);step(30);step(15);step(6);
    assert(motor.angle_PID.MaxOut>1 && motor.angle_PID.MaxOut<1.5f);
    step(2);near(motor.angle_PID.MaxOut,1);
    step(0);assert(!yaw_mode_return_active);near(motor.angle_PID.MaxOut,1);
    // 导航复用同一FREE+follow零杆分支：底盘带动IMU转动时仍锁定相对编码器。
    float encoder_ref=motor.pid_ref;
    imu.YawTotalAngle=90;imu.Gyro[2]=1;step(0);
    assert(motor.motor_settings.angle_feedback_source==MOTOR_FEED);
    assert(motor.motor_settings.speed_feedback_source==MOTOR_FEED);
    assert(motor.motor_settings.outer_loop_type==ANGLE_LOOP);
    near(motor.pid_ref,encoder_ref);
    imu.YawTotalAngle=0;imu.Gyro[2]=0;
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
          "LKMotorStop", "LKMotorEnable", "LKMotorSetRef", "LKMotorChangeFeed", "LKMotorOuterLoop", "LKMotorIsOnline",
          "LKMotorSetOutputLimit")]
parts += [function(gimbal,"GimbalTask"), state, tests]
with tempfile.TemporaryDirectory(prefix="nse_yaw_return_") as directory:
    cfile=Path(directory)/"test.c";exe=Path(directory)/"test.exe"
    cfile.write_text("\n".join(parts),encoding="utf-8")
# 来源main原编译入口保留；当前入口同时覆盖导航/大Yaw模式。
#     subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",
#                     "-I"+str(ROOT/"common/board_link"),str(cfile),"-lm","-o",str(exe)],check=True)
#     subprocess.run([str(exe)],check=True)
    # 来源7938118仅测旧四路mock；现用真实统一配置分别验证导航/大Yaw输出时控制不变。
    for mode in (1,4):
        subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",
                        "-DRTT_MONITOR_MODE="+str(mode),
                        "-I"+str(ROOT/"common/board_link"),"-I"+str(LOWER/"bsp/jscope"),
                        str(cfile),"-lm","-o",str(exe)],check=True)
        subprocess.run([str(exe)],check=True)

# 来源c510b6c：零力完成后沿用DONE的旧回归停用；新测试见上方。
# 旧版 | """真实下板GimbalTask/PID/LK发送回归；只替代硬件边界，不模拟电机性能。"""
# 旧版 | from pathlib import Path
# 旧版 | import re
# 旧版 | import subprocess
# 旧版 | import tempfile
# 旧版 |
# 旧版 | ROOT = Path(__file__).resolve().parents[2]
# 旧版 | LOWER = ROOT / "NSE-AI-Roboat"
# 旧版 |
# 旧版 |
# 旧版 | def read(path):
# 旧版 |     return (LOWER / path).read_text(encoding="utf-8").split("/* 稳定性改造前完整实现")[0].split("/* =============================================================================")[0]
# 旧版 |
# 旧版 |
# 旧版 | def no_includes(text):
# 旧版 |     return re.sub(r"^#include[^\n]*", "", text, flags=re.M)
# 旧版 |
# 旧版 |
# 旧版 | def function(text, name):
# 旧版 |     return re.search(r"^(?:static )?(?:void|float|uint8_t) " + name +
# 旧版 |                      r"\([^\n]*\).*?^\}", text, re.M | re.S).group(0)
# 旧版 |
# 旧版 |
# 旧版 | gimbal = read("application/gimbal/gimbal.c")
# 旧版 | driver = read("modules/motor/LKmotor/LK9025.c")
# 旧版 | definitions = read("application/robot_def.h")
# 旧版 | macros = "\n".join(line for line in definitions.splitlines()
# 旧版 |                    if re.match(r"#define (?:YAW_|GYRO2GIMBAL_)", line))
# 旧版 | enums = re.search(r"typedef enum\s*\{[^}]*\}\s*gimbal_mode_e;", definitions).group(0)
# 旧版 | config = re.search(r"Motor_Init_Config_s lk_yaw_config = (\{.*?\.motor_type = LK9025,\s*\});",
# 旧版 |                    gimbal, re.S).group(1)
# 旧版 | stubs = r'''
# 旧版 | #include <assert.h>
# 旧版 | #include <stdint.h>
# 旧版 | #include <stdio.h>
# 旧版 | #include <stdlib.h>
# 旧版 | #include <string.h>
# 旧版 | #include <math.h>
# 旧版 | #include "stability_control.h"
# 旧版 | typedef struct { void *can_handle; uint32_t tx_id; } CAN_Init_Config_s;
# 旧版 | typedef struct { uint8_t tx_buff[8]; } CANInstance;
# 旧版 | typedef struct { int online; } DaemonInstance;
# 旧版 | typedef struct { float YawTotalAngle,Gyro[3]; } attitude_t;
# 旧版 | typedef struct { int unused; } Publisher_t;
# 旧版 | typedef struct { int unused; } Subscriber_t;
# 旧版 | static uint32_t tick;
# 旧版 | static int hcan1;
# 旧版 | static float DWT_GetDeltaT(uint32_t *p) { *p+=1000;return .001f; }
# 旧版 | static uint32_t HAL_GetTick(void) { return tick; }
# 旧版 | static int INS_IsValid(void) { return 1; }
# 旧版 | static int DaemonIsOnline(DaemonInstance *d) { return d && d->online; }
# 旧版 | #define CANTransmit(a,b) ((void)(a),(void)(b))
# 旧版 | #define SubGetMessage(a,b) ((void)(a),(void)(b))
# 旧版 | #define PubPushMessage(a,b) ((void)(a),(void)(b))
# 旧版 | #define JScopeSend4(a,b,c,d) ((void)(a),(void)(b),(void)(c),(void)(d))
# 旧版 | '''
# 旧版 | messages = r'''
# 旧版 | typedef struct {
# 旧版 |     attitude_t gimbal_imu_data;
# 旧版 |     float yaw_motor_single_round_angle,yaw_encoder_relative_angle,yaw_imu_control_angle;
# 旧版 |     int32_t yaw_encoder_error_count;
# 旧版 |     uint16_t yaw_encoder_ecd;
# 旧版 |     uint8_t yaw_follow_ready;
# 旧版 | } Gimbal_Upload_Data_s;
# 旧版 | typedef struct {
# 旧版 |     gimbal_mode_e gimbal_mode;
# 旧版 |     float yaw_speed_cmd;
# 旧版 |     uint8_t chassis_follow_active;
# 旧版 | } Gimbal_Ctrl_Cmd_s;
# 旧版 | '''
# 旧版 | state = r'''
# 旧版 | static CANInstance motor_can;
# 旧版 | static DaemonInstance daemon={1};
# 旧版 | static attitude_t imu;
# 旧版 | static void near(float a,float b) { assert(fabsf(a-b)<.005f); }
# 旧版 | static void step(float relative_deg) {
# 旧版 |     int32_t count=(int32_t)(relative_deg/YAW_ENCODER_DEG_PER_COUNT);
# 旧版 |     motor.measure.ecd=(uint16_t)(YAW_CHASSIS_ALIGN_ECD+count);
# 旧版 |     motor.measure.total_angle=(float)motor.measure.ecd*YAW_ENCODER_DEG_PER_COUNT;
# 旧版 |     motor.feedback_sequence++;tick+=5;GimbalTask();LKMotorControl();
# 旧版 |     assert(isfinite(motor.output_current) && fabsf(motor.output_current)<=400);
# 旧版 | }
# 旧版 | '''
# 旧版 | tests = r'''
# 旧版 | int main(void) {
# 旧版 |     gimba_IMU_data=&imu;yaw_motor=&motor;
# 旧版 |     Motor_Init_Config_s cfg=CONFIG;
# 旧版 |     PIDInit(&motor.angle_PID,&cfg.controller_param_init_config.angle_PID);
# 旧版 |     PIDInit(&motor.speed_PID,&cfg.controller_param_init_config.speed_PID);
# 旧版 |     motor.motor_settings=cfg.controller_setting_init_config;
# 旧版 |     motor.other_angle_feedback_ptr=&yaw_imu_control_angle;
# 旧版 |     motor.other_speed_feedback_ptr=&imu.Gyro[2];
# 旧版 |     motor.motor_can_ins=&motor_can;motor.daemon=&daemon;
# 旧版 |     motor.feedback_received=1;motor.output_limit=400;
# 旧版 |     yaw_home_state=YAW_HOME_DONE;yaw_feedback_stable=1;
# 旧版 |     yaw_feedback_sample_seen=1;yaw_was_online=1;
# 旧版 |     motor.measure.ecd=(uint16_t)(YAW_CHASSIS_ALIGN_ECD+90/YAW_ENCODER_DEG_PER_COUNT);
# 旧版 |     yaw_last_feedback_ecd=motor.measure.ecd;
# 旧版 |     gimbal_cmd_recv.gimbal_mode=GIMBAL_GYRO_MODE;step(90);
# 旧版 |     assert(!yaw_mode_return_active && motor.motor_settings.angle_feedback_source==OTHER_FEED);
# 旧版 |     // 退出小陀螺：实际任务切入编码器环，并只对本次回中提高速度上限。
# 旧版 |     gimbal_cmd_recv.gimbal_mode=GIMBAL_FREE_MODE;gimbal_cmd_recv.chassis_follow_active=1;
# 旧版 |     step(90);assert(yaw_mode_return_active);
# 旧版 |     near(motor.angle_PID.MaxOut,1.5f);near(motor.angle_PID.Output,-1.5f);
# 旧版 |     near(motor.angle_PID.Kp,3);near(motor.speed_PID.Kp,90);near(motor.speed_PID.MaxOut,400);
# 旧版 |     step(75);step(60);step(45);step(30);step(15);step(6);
# 旧版 |     assert(motor.angle_PID.MaxOut>1 && motor.angle_PID.MaxOut<1.5f);
# 旧版 |     step(2);near(motor.angle_PID.MaxOut,1);
# 旧版 |     step(0);assert(!yaw_mode_return_active);near(motor.angle_PID.MaxOut,1);
# 旧版 |     // 随动打杆/松杆保持旧行为，不重新触发切档提速。
# 旧版 |     gimbal_cmd_recv.yaw_speed_cmd=330;step(0);
# 旧版 |     assert(!yaw_mode_return_active && motor.motor_settings.outer_loop_type==SPEED_LOOP);
# 旧版 |     near(motor.pid_ref,1);
# 旧版 |     gimbal_cmd_recv.yaw_speed_cmd=0;step(0);near(motor.angle_PID.MaxOut,1);
# 旧版 |     // 再次切换时打杆优先；清杆后仍不补执行上次切档回中。
# 旧版 |     gimbal_cmd_recv.gimbal_mode=GIMBAL_GYRO_MODE;step(-15);
# 旧版 |     gimbal_cmd_recv.gimbal_mode=GIMBAL_FREE_MODE;gimbal_cmd_recv.yaw_speed_cmd=330;step(-15);
# 旧版 |     assert(!yaw_mode_return_active);
# 旧版 |     gimbal_cmd_recv.yaw_speed_cmd=0;step(-15);near(motor.angle_PID.MaxOut,1);
# 旧版 |     // 新一轮切档允许重新启用；停止、反馈掉线立即撤销，发送A1零命令。
# 旧版 |     gimbal_cmd_recv.gimbal_mode=GIMBAL_GYRO_MODE;step(-15);
# 旧版 |     gimbal_cmd_recv.gimbal_mode=GIMBAL_FREE_MODE;step(-15);
# 旧版 |     assert(yaw_mode_return_active && motor.angle_PID.Output>0);
# 旧版 |     gimbal_cmd_recv.gimbal_mode=GIMBAL_ZERO_FORCE;step(-15);
# 旧版 |     assert(!yaw_mode_return_active && motor.stop_flag==MOTOR_STOP && motor.output_current==0);
# 旧版 |     assert(motor_can.tx_buff[0]==0xA1 && motor_can.tx_buff[4]==0 && motor_can.tx_buff[5]==0);
# 旧版 |     gimbal_cmd_recv.gimbal_mode=GIMBAL_GYRO_MODE;step(-15);
# 旧版 |     gimbal_cmd_recv.gimbal_mode=GIMBAL_FREE_MODE;step(-15);assert(yaw_mode_return_active);
# 旧版 |     daemon.online=0;step(-15);assert(!yaw_mode_return_active && motor.output_current==0);
# 旧版 |     // 反馈恢复后的上电/重新归中仍走原2rad/s路径，新的切档上限不接管它。
# 旧版 |     daemon.online=1;
# 旧版 |     for(unsigned i=0;i<110;i++)step(-15);
# 旧版 |     assert(yaw_home_state==YAW_HOME_ACTIVE && !yaw_mode_return_active);
# 旧版 |     near(motor.angle_PID.MaxOut,2);
# 旧版 |     // 最近机械零位仍按16bit最短路径计算，跨0无整圈追赶。
# 旧版 |     for(unsigned i=0;i<2;i++) {
# 旧版 |         uint16_t ecd=i?65535:0;
# 旧版 |         float target=GimbalEncoderTargetAngle(ecd,720);
# 旧版 |         assert(fabsf(target-720)<=180);
# 旧版 |     }
# 旧版 |     puts("PASS: production lower Yaw spin-to-follow return, taper, unchanged manual follow and stop/loss gates");
# 旧版 | }
# 旧版 | '''.replace("CONFIG", config)
# 旧版 | prefix = gimbal.split("// static BMI088Instance")[0]
# 旧版 | parts = [stubs, no_includes(read("modules/algorithm/controller.h")),
# 旧版 |          no_includes(read("modules/motor/motor_def.h")), no_includes(read("modules/motor/LKmotor/LK9025.h")),
# 旧版 |          macros, enums, messages, no_includes(read("modules/algorithm/controller.c")), no_includes(prefix)]
# 旧版 | # 驱动函数需要注册数组声明在前；任务和测试共用同一实例。
# 旧版 | parts.append("static LKMotorInstance motor,*lkmotor_instance[]={&motor};\nstatic const uint8_t idx=1;")
# 旧版 | parts += [function(driver, name) for name in ("LKMotorClampOutput", "LKMotorResetPID", "LKMotorControl",
# 旧版 |           "LKMotorStop", "LKMotorEnable", "LKMotorSetRef", "LKMotorChangeFeed", "LKMotorOuterLoop", "LKMotorIsOnline")]
# 旧版 | parts += [function(gimbal,"GimbalTask"), state, tests]
# 旧版 | with tempfile.TemporaryDirectory(prefix="nse_yaw_return_") as directory:
# 旧版 |     cfile=Path(directory)/"test.c";exe=Path(directory)/"test.exe"
# 旧版 |     cfile.write_text("\n".join(parts),encoding="utf-8")
# 旧版 |     subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",
# 旧版 |                     "-I"+str(ROOT/"common/board_link"),str(cfile),"-lm","-o",str(exe)],check=True)
# 旧版 |     subprocess.run([str(exe)],check=True)
