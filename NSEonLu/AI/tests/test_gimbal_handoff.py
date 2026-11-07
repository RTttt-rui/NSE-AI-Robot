"""Run actual gimbal/remote control functions with fake motor I/O, without flashing.

python AI/tests/test_gimbal_handoff.py
Requires a host gcc. The state machine, RobotCMDTask, GimbalTask and remote mode selection are production code.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
gimbal = (ROOT / "application/gimbal/gimbal.c").read_text(encoding="utf-8")
cmd = (ROOT / "application/cmd/robot_cmd.c").read_text(encoding="utf-8")
definitions = (ROOT / "application/robot_def.h").read_text(encoding="utf-8")


def function(source, name):
    return re.search(
        r"^(?:static )?(?:void|uint8_t|float) " + name + r"\([^\n]*\)\s*\{.*?^\}",
        source, re.M | re.S,
    ).group(0)


constants = "\n".join(
    line for line in definitions.splitlines()
    if re.match(r"#define (?:GIMBAL_YAW_|GIMBAL_PITCH_ABS_|GYRO2GIMBAL_DIR_PITCH|GIMBAL_CONTROL_DEBUG_LOG)", line)
)
enums = "\n".join(
    re.search(r"typedef enum\s*\{[^}]*\}\s*" + name + r";", definitions).group(0)
    for name in ("gimbal_mode_e", "chassis_mode_e", "loader_mode_e", "friction_mode_e", "shoot_mode_e", "Robot_Status_e")
)
home_config = re.search(
    r"static const GimbalYawHomeConfig yaw_home_config = \{.*?\};", gimbal, re.S
).group(0)
stubs = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define MOTOR_STOP 0
#define MOTOR_ENALBED 1
#define OTHER_FEED 1
#define ANGLE_LOOP 4
#define SPEED_LOOP 2
#define LOGINFO(...) ((void)0)
#define LOGERROR(...) ((void)0)
#define VISION_MODE_AIM 1
#define TEMP 0
#define VISION_RX_MODE_IDLE 0
#define RC_SW_UP 1
#define RC_SW_DOWN 2
#define RC_SW_MID 3
#define switch_is_down(s) ((s) == RC_SW_DOWN)
#define switch_is_mid(s) ((s) == RC_SW_MID)
#define switch_is_up(s) ((s) == RC_SW_UP)
#define RC_ROCKER_VALUE_MAX 660.0f
#define GIMBAL_YAW_ABS_RANGE 60.0f
typedef struct { float Gyro[3], Roll, Pitch, Yaw, YawTotalAngle; } Attitude;
typedef struct { float MaxOut, Output; } PID;
typedef struct {
    struct { unsigned int ecd; float speed_aps, angle_single_round; } measure;
    struct { PID angle_PID, speed_PID; float pid_ref; } motor_controller;
    unsigned int feed_cnt;
    int daemon, stop_flag, angle_source, speed_source;
} DJIMotorInstance;
typedef struct { float yaw, pitch, yaw_speed_feedforward; gimbal_mode_e gimbal_mode; } Cmd;
typedef struct {
    Attitude gimbal_imu_data;
    float yaw_motor_single_round_angle, yaw_vel, pitch_vel, yaw_imu_zero;
    unsigned int yaw_homed, yaw_home_state;
} Feedback;
static Feedback gimbal_feedback_data, gimbal_fetch_data;
static struct { struct { int switch_left, switch_right, rocker_l_, rocker_l1, rocker_r_, rocker_r1, dial; } rc; struct { int x,y; } mouse; } remote_copy[2], *rc_data=remote_copy;
static struct { float vx, vy; chassis_mode_e chassis_mode; } chassis_cmd_send;
static struct { friction_mode_e friction_mode; loader_mode_e load_mode; shoot_mode_e shoot_mode; float shoot_rate, bullet_speed; uint8_t fire_authorized,fire_count; uint16_t fire_id; uint32_t source_boot; } shoot_cmd_send;
static Attitude imu, *gimba_IMU_data=&imu;
static DJIMotorInstance yaw_storage, pitch_storage, *yaw_motor=&yaw_storage, *pitch_motor=&pitch_storage;
static GimbalYawHome yaw_home;
static Cmd gimbal_cmd_recv, gimbal_cmd_send;
static float yaw_normal_max_out=1000.0f;
static float yaw_angle_feed, yaw_speed_feedforward, pitch_angle_feed, pitch_speed_feed;
static float now;
static int online=1;
static void *gimbal_sub=(void *)1, *gimbal_pub=(void *)2;
static void *gimbal_feed_sub=(void *)3;
static void *gimbal_cmd_pub=(void *)5, *shoot_cmd_pub=(void *)6;
static float DWT_GetTimeline_ms(void) { return now; }
static void INS_GetSnapshot(float q[4], void *gyro) { (void)gyro; q[0]=1; q[1]=q[2]=q[3]=0; }
static int DaemonIsOnline(int daemon) { (void)daemon; return online; }
static void DJIMotorStop(DJIMotorInstance *motor) { motor->stop_flag=MOTOR_STOP; }
static void DJIMotorEnable(DJIMotorInstance *motor) { motor->stop_flag=MOTOR_ENALBED; }
static void DJIMotorSetRef(DJIMotorInstance *motor, float ref) { motor->motor_controller.pid_ref=ref; }
static void DJIMotorChangeFeed(DJIMotorInstance *motor, int loop, int source) {
    if (loop==ANGLE_LOOP) motor->angle_source=source; else motor->speed_source=source;
}
static void GimbalResetYawPID(float max_out, uint8_t complete) {
    (void)complete; yaw_motor->motor_controller.angle_PID.MaxOut=max_out;
}
static void GimbalPitchGravityComp(void) {}
static void GimbalDebugLogControl(void) {}
static void SubGetMessage(void *sub, void *message) {
    if (sub==gimbal_sub) *(Cmd *)message=gimbal_cmd_send;
    else if (sub==gimbal_feed_sub) *(Feedback *)message=gimbal_feedback_data;
}
static void PubPushMessage(void *pub, void *message) { (void)pub; (void)message; }
// Isolate the manual branch; vision/key processing and non-gimbal I/O are not under test here.
static void VisionAutoAimSet(void) { assert(0); }
static void VisionSetIMUAltitude(float *q, float *gyro) { (void)q; (void)gyro; }
static void VisionSetFlag(int color, int mode, float speed) { (void)color; (void)mode; (void)speed; }
static void VisionSend(void) {}
static void near(float a, float b) { assert(fabsf(a-b)<0.0002f); }
'''
stubs += r"""
static BPUpperArm arm={.lower_boot=1,.safe_seen=1};
static BPThermal heat_budget;
static uint16_t remote_seq,seen_event,action_id;
static uint32_t remote_boot,last_burst_ms;
static uint8_t remote_seen,event_result,was_enabled,vision_seen;
static uint32_t telemetry_vision_seq,telemetry_vision_at;
static uint8_t test_focus=1,test_link=1;
static uint16_t test_age,test_epoch=1;
static uint8_t test_permission=BP_ENABLE,test_ref_valid,test_shoot_ready;
static uint32_t HAL_GetTick(void) { return (uint32_t)now; }
static void BoardLinkPoll(void) {}
static int BoardLinkLower(BPLower *in,uint32_t *age) {
    static uint16_t seq; if(!test_link)return 0;
    *age=0;memset(in,0,sizeof(*in));in->seq=++seq;in->remote_seq=seq;in->remote_age=test_age;
    in->boot=1;in->arm_epoch=test_epoch;in->flags=BP_RC_VALID|test_permission|(test_focus?BP_FOCUS_UPPER:0);
    in->ref_valid=test_ref_valid;in->heat_limit=300;in->heat_seq=1;in->output_flags=0;in->speed_limit_mps=0;
    in->mode=BP_MODE_MANUAL;in->switch_left=rc_data[TEMP].rc.switch_left;in->switch_right=rc_data[TEMP].rc.switch_right;
    in->channel[0]=rc_data[TEMP].rc.rocker_l_;in->channel[1]=rc_data[TEMP].rc.rocker_l1;in->channel[4]=rc_data[TEMP].rc.dial;
    return 1;
}
static void BoardLinkSendUpper(BPUpper *s) { (void)s; }
uint8_t GimbalFeedbackOnline(void) { return (uint8_t)online; }
static int ShootFeedbackOnline(void) { return 1; }
static uint16_t ShootFault(void) { return 0; }
static uint32_t ShootCompletedCycles(void) { return 0; }
static int ShootCanAccept(void) { return test_shoot_ready; }
static int VisionIsOnline(void) { return 0; }
typedef struct {uint8_t mode;} Vision_Recv_Data_s;
static int VisionGetSnapshot(Vision_Recv_Data_s *f,uint32_t *id) {(void)f;(void)id;return 0;}
#define VISION_CONTROL_TIMEOUT_MS 50u
typedef int Enemy_Color_e;
#define COLOR_RED 2
#define COLOR_BLUE 1
"""

tests = r'''
int main(void) {
    // Receiver polarity is corrected only in the manual target mapping.
    const int channels[]={-660, -330, 0, 330, 660};
    const float yaw_targets[]={60, 30, 0, -30, -60}, pitch_targets[]={-30, -15, 0, 15, 30};
    rc_data[TEMP].rc.switch_right=RC_SW_MID;
    for (unsigned int i=0; i<5; ++i) {
        rc_data[TEMP].rc.rocker_l_=channels[i];
        rc_data[TEMP].rc.rocker_l1=channels[i];
        RemoteControlSet();
        near(gimbal_cmd_send.yaw, yaw_targets[i]);
        near(gimbal_cmd_send.pitch, pitch_targets[i]);
    }
    rc_data[TEMP].rc.rocker_l1=0;

    // Right-up recovery and every valid right-switch position choose a live mode.
    const int switches[]={RC_SW_UP, RC_SW_MID, RC_SW_DOWN};
    rc_data[TEMP].rc.switch_left=RC_SW_DOWN;
    for (unsigned int i=0; i<3; ++i) {
        gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;
        rc_data[TEMP].rc.switch_right=switches[i];
        rc_data[TEMP].rc.rocker_l_=110;
        RemoteControlSet();
        assert(gimbal_cmd_send.gimbal_mode!=GIMBAL_ZERO_FORCE);
        near(gimbal_cmd_send.yaw, -10);
    }

    gimbal_cmd_send.gimbal_mode=GIMBAL_FREE_MODE;
    yaw_motor->feed_cnt=1;
    yaw_motor->measure.ecd=3000;
    imu.YawTotalAngle=20;
    now=0; RobotCMDTask();
    near(gimbal_cmd_send.yaw, -10); // Regression: the complete CMD task must not erase the joystick request.
    // 上板已不拥有底盘命令，归中联锁通过CAN反馈交给下板执行。
    GimbalTask();
    assert(yaw_home.state==YAW_HOME_WAIT && yaw_motor->stop_flag==MOTOR_STOP);
    now=500; RobotCMDTask(); GimbalTask();
    assert(fabsf(yaw_motor->motor_controller.pid_ref- (yaw_home.imu_zero_deg-10))>1);
    assert(yaw_home.state==YAW_HOME_SEEK && yaw_motor->stop_flag==MOTOR_ENALBED);
    assert(pitch_motor->stop_flag==MOTOR_STOP);
    now=50000; GimbalTask();
    assert(yaw_home.state==YAW_HOME_SEEK && yaw_motor->stop_flag==MOTOR_ENALBED);

    // Slight residual and gyro noise previously blocked READY at +/-8 counts / .05rad/s.
    yaw_motor->measure.ecd=2620;
    imu.YawTotalAngle=1;
    imu.Gyro[2]=0.07f;
    now=50100; RobotCMDTask(); GimbalTask();
    now=50200; RobotCMDTask(); GimbalTask();
    assert(yaw_home.state==YAW_HOME_READY && gimbal_feedback_data.yaw_homed);
    assert(yaw_motor->stop_flag==MOTOR_ENALBED && pitch_motor->stop_flag==MOTOR_ENALBED);
    near(yaw_motor->motor_controller.angle_PID.MaxOut, yaw_normal_max_out);
    near(gimbal_cmd_send.yaw, -10);
    near(yaw_motor->motor_controller.pid_ref, yaw_home.imu_zero_deg-10);
    float zero=yaw_home.imu_zero_deg;

    // Production mode branches must pass through the joystick target, not home target 0.
    const gimbal_mode_e modes[]={GIMBAL_FREE_MODE,GIMBAL_GYRO_MODE,GIMBAL_VISION_MODE};
    for (unsigned int i=0; i<3; ++i) {
        gimbal_cmd_send.gimbal_mode=modes[i];
        gimbal_cmd_send.yaw=10;
        gimbal_cmd_send.pitch=2;
        now+=5; GimbalTask();
        near(yaw_motor->motor_controller.pid_ref, zero+10);
        near(pitch_motor->motor_controller.pid_ref, 2);
        assert(yaw_motor->angle_source==OTHER_FEED && yaw_motor->speed_source==OTHER_FEED);
        near(yaw_home.imu_zero_deg, zero);
    }

    // Base/IMU disturbance with encoder unchanged: raw target stays fixed and error opposes motion.
    gimbal_cmd_send.yaw=0;
    imu.YawTotalAngle=zero+5;
    now+=5; GimbalTask();
    near(yaw_motor->motor_controller.pid_ref, zero);
    near(yaw_motor->motor_controller.pid_ref-imu.YawTotalAngle, -5);
    near(gimbal_feedback_data.gimbal_imu_data.YawTotalAngle, 5);

    gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;
    now+=5; GimbalTask();
    assert(yaw_motor->stop_flag==MOTOR_STOP && pitch_motor->stop_flag==MOTOR_STOP);
    gimbal_cmd_send.gimbal_mode=GIMBAL_FREE_MODE;
    now+=5; GimbalTask();
    assert(yaw_motor->stop_flag==MOTOR_ENALBED && pitch_motor->stop_flag==MOTOR_ENALBED);
    near(yaw_home.imu_zero_deg, zero);
    online=0;
    now+=5; GimbalTask();
    assert(!gimbal_feedback_data.yaw_homed);
    assert(yaw_motor->stop_flag==MOTOR_STOP && pitch_motor->stop_flag==MOTOR_STOP);
    online=1;
    now+=5; GimbalTask();
    assert(gimbal_feedback_data.yaw_homed && yaw_motor->stop_flag==MOTOR_ENALBED);
    near(yaw_home.imu_zero_deg, zero);
    test_focus=0;rc_data[TEMP].rc.rocker_l_=110;
    now+=5;RobotCMDTask();near(gimbal_cmd_send.yaw,0); // 默认大Yaw焦点，上板不能再同杆转小Yaw。
    test_age=100;now+=5;RobotCMDTask();assert(gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
    assert(shoot_cmd_send.shoot_mode==SHOOT_OFF); // CAN仍在线但遥控源过期，必须停机。
    test_link=0;now+=5;RobotCMDTask();assert(gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
    // 用户约定：供电位只转发、速度限制未知不拦截，但热量仍必须有效。
    test_link=1;test_age=0;test_permission=0;now+=5;RobotCMDTask();
    test_epoch=2;test_permission=BP_ENABLE|BP_FIRE_PERMIT;
    test_ref_valid=BP_REF_STATE|BP_REF_HEAT;test_shoot_ready=1;
    rc_data[TEMP].rc.switch_left=RC_SW_DOWN;rc_data[TEMP].rc.dial=-600;
    now+=5;RobotCMDTask();assert(shoot_cmd_send.fire_authorized&&shoot_cmd_send.fire_count==1);
    now+=5;RobotCMDTask();assert(shoot_cmd_send.fire_count==0&&heat_budget.estimated==10);
    test_ref_valid=BP_REF_STATE;now+=5;RobotCMDTask();assert(!shoot_cmd_send.fire_authorized&&shoot_cmd_send.shoot_mode==SHOOT_OFF);
    puts("PASS: full RobotCMDTask preserves manual yaw through homing, remote mode recovery, no timeout, immediate home handoff, three modes, frozen IMU reference, stop/recovery, CAN source-age gate and referee/fallback policy");
    return 0;
}
'''
common = ROOT.parent / "common/board_link"
parts = ['#include "board_protocol.h"', '#include "nse_board_config.h"', f'#include "{(ROOT / "application/gimbal/gimbal.h").as_posix()}"',
         constants, enums, stubs, home_config,
         function(cmd, "LimitFloat"), function(cmd, "RCChannelToAngle"),
         function(cmd, "RemoteControlSet"), function(cmd, "GimbalLimitCommand"),
         function(cmd, "AdaptRemote"), function(cmd, "RobotCMDTask"),
         function(gimbal, "GimbalSetYawRelativeRef"),
         function(gimbal, "GimbalUpdateYawHome"), function(gimbal, "GimbalTask"), tests]
with tempfile.TemporaryDirectory(prefix="gimbal_handoff_") as directory:
    cfile = Path(directory) / "test.c"
    exe = Path(directory) / "test.exe"
    cfile.write_text("\n".join(parts), encoding="utf-8")
    # RemoteControlSet has existing empty TODO branches for the magazine servo.
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-empty-body",
                    "-I"+str(common), str(cfile), str(common/"board_protocol.c"), "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
