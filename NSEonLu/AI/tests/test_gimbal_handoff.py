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
definitions = (ROOT / "application/robot_def.h").read_text(encoding="utf-8").split("/* 稳定性改造前完整实现")[0]


def function(source, name):
    return re.search(
        r"^(?:static )?(?:void|uint8_t|float) " + name + r"\([^\n]*\)\s*\{.*?^\}",
        source, re.M | re.S,
    ).group(0)


constants = "\n".join(
    line for line in definitions.splitlines()
    if re.match(r"#define (?:GIMBAL_YAW_|GIMBAL_PITCH_(?:ABS_|TRAJECTORY_)|GYRO2GIMBAL_DIR_PITCH|GIMBAL_CONTROL_DEBUG_LOG)", line)
)
enums = "\n".join(
    re.search(r"typedef enum\s*\{[^}]*\}\s*" + name + r";", definitions).group(0)
    for name in ("gimbal_mode_e", "chassis_mode_e", "loader_mode_e", "friction_mode_e", "shoot_mode_e", "Robot_Status_e")
)
# 名义模型系数由真实配置提取；不是在stub里写另一份控制参数。
constants += "\n" + "\n".join(
    re.search(r"^#define " + name + r"\s+.*$", definitions, re.M).group(0)
    for name in ("VISION_YAW_SPEED_FF_CODE_PER_RAD_S", "VISION_YAW_ACC_FF_CODE_PER_RAD_S2",
                 "VISION_YAW_VOLTAGE_FF_K", "VISION_YAW_ACC_FF_K",
                 "VISION_YAW_FRICTION_POS_CODE", "VISION_YAW_FRICTION_NEG_CODE",
                 "VISION_YAW_FRICTION_TRANSITION_RAD_S")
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
#define MOTOR_FEED 0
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
typedef struct { float angle_zero_deg,target_acceleration; uint32_t vision_rx_tick_ms; uint8_t vision_valid; } DJIMotorTraceContext;
typedef struct {
    struct { unsigned int ecd; float speed_aps, angle_single_round, total_angle; } measure;
    struct { PID angle_PID, speed_PID; float pid_ref; } motor_controller;
    unsigned int feed_cnt;
    int daemon, stop_flag, angle_source, speed_source;
    DJIMotorTraceContext trace_context;
} DJIMotorInstance;
/* 来源ef61d93旧Cmd只有角度/速度/模式；新增本板同帧诊断字段。 */
typedef struct { float yaw, pitch, yaw_speed_feedforward; gimbal_mode_e gimbal_mode;
    float yaw_target_acceleration,pitch_target_acceleration;
    uint32_t vision_rx_tick_ms, reset_id; uint8_t vision_control_valid, reset_phase; } Cmd;
// 来源3719544旧替身为空操作；现在检查坐标源切换时必须持有临界区。
static unsigned critical_depth;
#define taskENTER_CRITICAL() (++critical_depth)
#define taskEXIT_CRITICAL() do { assert(critical_depth); --critical_depth; } while(0)
volatile float gimbal_yaw_acc_ff_k=1;
volatile float gimbal_yaw_voltage_ff_k=1;
volatile float gimbal_yaw_friction_ff_k=1;
static float yaw_friction_feedforward;
static float yaw_velocity_voltage_feedforward,yaw_model_feedforward;
static float yaw_acceleration_feedforward;
typedef struct {
    Attitude gimbal_imu_data;
    float yaw_motor_single_round_angle, yaw_vel, pitch_vel, yaw_imu_zero;
    unsigned int yaw_homed, yaw_home_state;
    uint32_t rezero_home_id;
    uint8_t rezero_fault;
} Feedback;
static Feedback gimbal_feedback_data, gimbal_fetch_data;
static struct { struct { int switch_left, switch_right, rocker_l_, rocker_l1, rocker_r_, rocker_r1, dial; } rc; struct { int x,y; } mouse; } remote_copy[2], *rc_data=remote_copy;
static struct { float vx, vy; chassis_mode_e chassis_mode; } chassis_cmd_send;
static struct { friction_mode_e friction_mode; loader_mode_e load_mode; shoot_mode_e shoot_mode; float shoot_rate, bullet_speed; uint8_t fire_authorized,fire_count; uint16_t fire_id; uint32_t source_boot; } shoot_cmd_send;
static Attitude imu, *gimba_IMU_data=&imu;
static DJIMotorInstance yaw_storage, pitch_storage, *yaw_motor=&yaw_storage, *pitch_motor=&pitch_storage;
static GimbalYawHome yaw_home;
static GimbalYawHome rezero_prior_yaw_home;
static uint32_t rezero_seen_id,rezero_home_id;
static float rezero_yaw_hold_ref,rezero_yaw_hold_raw,rezero_pitch_hold_ref;
static uint8_t rezero_small_home_started,rezero_yaw_hold_raw_mode,rezero_ins_rebased;
static Cmd gimbal_cmd_recv, gimbal_cmd_send;
static NSEPositionTrajectory pitch_trajectory;
static NSEHomeTiming yaw_home_timing;
static float yaw_normal_max_out=1000.0f;
static float yaw_angle_feed, yaw_speed_feedforward, pitch_angle_feed, pitch_speed_feed;
static float now;
static int online=1;
static void *gimbal_sub=(void *)1, *gimbal_pub=(void *)2;
static void *gimbal_feed_sub=(void *)3;
static void *gimbal_cmd_pub=(void *)5, *shoot_cmd_pub=(void *)6;
// 旧浮点时钟替身停用，归中使用HAL整数tick：
// static float DWT_GetTimeline_ms(void) { return now; }
static void INS_GetSnapshot(float q[4], void *gyro) { (void)gyro; q[0]=1; q[1]=q[2]=q[3]=0; }
static int DaemonIsOnline(int daemon) { (void)daemon; return online; }
static void DJIMotorStop(DJIMotorInstance *motor) { motor->stop_flag=MOTOR_STOP; }
static void DJIMotorEnable(DJIMotorInstance *motor) { motor->stop_flag=MOTOR_ENALBED; }
static void DJIMotorSetRef(DJIMotorInstance *motor, float ref) { motor->motor_controller.pid_ref=ref; }
static void DJIMotorChangeFeed(DJIMotorInstance *motor, int loop, int source) {
    if (motor==yaw_motor && loop==ANGLE_LOOP && motor->angle_source!=source)
        assert(critical_depth); // 禁止切到IMU反馈却暂留编码器参考，反之亦然。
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
static NSERezeroUpper rezero;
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
typedef enum { INS_REZERO_IDLE=0, INS_REZERO_SAMPLING, INS_REZERO_PREPARED, INS_REZERO_DONE, INS_REZERO_FAILED } INSRezeroState;
static int INS_IsValid(void) { return online; }
static int INSRezeroTakeFailure(uint32_t id) { (void)id; return 0; }
static INSRezeroState test_ins_state;
static INSRezeroState INSRezeroGetState(uint32_t id) { (void)id; return test_ins_state; }
static uint32_t test_ins_generation;
static uint32_t INSRezeroGetGeneration(void) { return test_ins_generation; }
static void INSRezeroRequest(uint32_t id) { (void)id; }
static void INSRezeroCommit(uint32_t id) { (void)id; }
static void INSRezeroCancel(uint32_t id) { (void)id; }
static int test_shooter_online=1;
static int ShootFeedbackOnline(void) { return test_shooter_online; }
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
    // 真实归中函数跨HAL tick回绕，等待/稳定确认不受浮点绝对时间精度影响。
    GimbalYawHome wrap_home={0};
    GimbalYawHomeConfig wrap_cfg=yaw_home_config;
    wrap_cfg.start_delay_ms=20;wrap_cfg.settle_ms=10;
    GimbalYawHomeUpdate(&wrap_home,&wrap_cfg,UINT32_MAX-9u,1,1,wrap_cfg.center_ecd,0,0);
    assert(wrap_home.state==YAW_HOME_WAIT);
    GimbalYawHomeUpdate(&wrap_home,&wrap_cfg,10,1,1,wrap_cfg.center_ecd,0,0);
    assert(wrap_home.state==YAW_HOME_SEEK);
    GimbalYawHomeUpdate(&wrap_home,&wrap_cfg,20,1,1,wrap_cfg.center_ecd,0,0);
    assert(wrap_home.state==YAW_HOME_READY);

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
    // 3719544旧断言：pid_ref == yaw_home.imu_zero_deg-10；左下现在执行机械中心。
    near(yaw_motor->motor_controller.pid_ref, yaw_motor->measure.total_angle-20*360.0f/8192.0f);
    assert(yaw_motor->angle_source==MOTOR_FEED);
    float zero=yaw_home.imu_zero_deg;

    // Production mode branches must pass through the joystick target, not home target 0.
    const gimbal_mode_e modes[]={GIMBAL_FREE_MODE,GIMBAL_GYRO_MODE,GIMBAL_VISION_MODE};
    for (unsigned int i=0; i<3; ++i) {
        gimbal_cmd_send.gimbal_mode=modes[i];
        gimbal_cmd_send.yaw=10;
        gimbal_cmd_send.pitch=2;
        now+=5; GimbalTask();
        near(yaw_motor->motor_controller.pid_ref, zero+10);
        assert(fabsf(pitch_motor->motor_controller.pid_ref)<=30.0f); // 应用轨迹不再瞬间跳到2度。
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
    // 小Yaw保持中心不能吞掉Pitch：用真实CMD/Gimbal任务测试归中后的左纵通道链路。
    rc_data[TEMP].rc.switch_left=RC_SW_DOWN;
    for(unsigned int i=0;i<5;i++) {
        rc_data[TEMP].rc.rocker_l1=channels[i];
        now+=5;RobotCMDTask();GimbalTask();
        near(gimbal_cmd_send.pitch,pitch_targets[i]);
        float previous=pitch_motor->motor_controller.pid_ref;
        for(unsigned step=0;step<600;step++) {
            now+=5;RobotCMDTask();GimbalTask();
            assert(fabsf(pitch_motor->motor_controller.pid_ref-previous)<=.301f);
            previous=pitch_motor->motor_controller.pid_ref;
        }
        assert(fabsf(pitch_motor->motor_controller.pid_ref-pitch_targets[i])<.02f);
        assert(pitch_motor->stop_flag==MOTOR_ENALBED);
        near(gimbal_cmd_send.yaw,0);
    }
    rc_data[TEMP].rc.rocker_l1=0;
    test_shooter_online=0;now+=5;RobotCMDTask();GimbalTask();
    assert(arm.enabled && pitch_motor->stop_flag==MOTOR_ENALBED);
    assert(!shoot_cmd_send.fire_authorized && (nse_health.inhibit&NSE_INHIBIT_SHOOTER));
    test_shooter_online=1;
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
    // Actual application helper commits both feedforwards with the consumed frame.
    yaw_home.state=YAW_HOME_READY;gimbal_cmd_recv.gimbal_mode=GIMBAL_VISION_MODE;
    imu.YawTotalAngle=yaw_home.imu_zero_deg; // 本段测试轨迹合成，边界保护由独立回归验证。
    gimbal_cmd_recv.vision_control_valid=1;gimbal_cmd_recv.vision_rx_tick_ms=123;
    gimbal_cmd_recv.yaw_speed_feedforward=12;gimbal_cmd_recv.yaw_target_acceleration=100;
    GimbalSetYawRelativeRef(4);
    near(yaw_speed_feedforward,12);near(yaw_acceleration_feedforward,100*VISION_YAW_ACC_FF_CODE_PER_RAD_S2);
    near(yaw_velocity_voltage_feedforward,12*VISION_YAW_SPEED_FF_CODE_PER_RAD_S);
    near(yaw_model_feedforward,12*VISION_YAW_SPEED_FF_CODE_PER_RAD_S+100*VISION_YAW_ACC_FF_CODE_PER_RAD_S2+VISION_YAW_FRICTION_POS_CODE);
    gimbal_yaw_voltage_ff_k=VISION_YAW_VOLTAGE_FF_K;gimbal_yaw_acc_ff_k=VISION_YAW_ACC_FF_K;
    gimbal_cmd_recv.yaw_speed_feedforward=1;gimbal_cmd_recv.yaw_target_acceleration=20;
    GimbalSetYawRelativeRef(4);
    /* 来源3c0948f旧预期4580=850+20*170+330；当前950/185/330。 */
    assert(fabsf(yaw_model_feedforward-4980.0f)<0.01f);
    gimbal_cmd_recv.yaw_speed_feedforward=0;gimbal_cmd_recv.yaw_target_acceleration=0;
    GimbalSetYawRelativeRef(4);near(yaw_friction_feedforward,0);near(yaw_model_feedforward,0);
    gimbal_cmd_recv.yaw_speed_feedforward=-1;
    /* 本轮没有稳定识别出新的方向摩擦分量，仍使用来源3c0948f的-270。 */
    GimbalSetYawRelativeRef(4);near(yaw_friction_feedforward,-270);
    assert(yaw_motor->trace_context.vision_valid && yaw_motor->trace_context.vision_rx_tick_ms==123);
    gimbal_yaw_acc_ff_k=NAN;GimbalSetYawRelativeRef(4);near(yaw_acceleration_feedforward,0);
    gimbal_yaw_acc_ff_k=1;gimbal_cmd_recv.vision_control_valid=0;
    GimbalSetYawRelativeRef(4);near(yaw_speed_feedforward,0);near(yaw_acceleration_feedforward,0);
    gimbal_cmd_recv.vision_control_valid=1;gimbal_cmd_recv.gimbal_mode=GIMBAL_FREE_MODE;
    GimbalSetYawRelativeRef(4);near(yaw_speed_feedforward,0);near(yaw_acceleration_feedforward,0);
    near(yaw_model_feedforward,0);
    // A cancelled mechanical reset restores the pre-reset home state and IMU reference.
    yaw_home=(GimbalYawHome){.state=YAW_HOME_READY,.imu_zero_deg=17.0f,.feedback_deg=3.0f};
    rezero_prior_yaw_home=yaw_home;
    rezero_seen_id=9;rezero_home_id=0;
    yaw_home.state=YAW_HOME_WAIT;yaw_home.imu_zero_deg=99.0f;
    gimbal_cmd_send.gimbal_mode=GIMBAL_FREE_MODE;
    now+=5;GimbalTask();
    assert(yaw_home.state==YAW_HOME_READY);
    near(yaw_home.imu_zero_deg,17.0f);
    assert(rezero_seen_id==0 && rezero_home_id==0);
    // 左下机械保持不受IMU漂移影响，也不改变左中视觉零位。编码器变化仍纠回2600。
    yaw_motor->measure.total_angle=360.0f+2600*360.0f/8192.0f;
    yaw_motor->measure.ecd=2600;
    gimbal_cmd_send.gimbal_mode=GIMBAL_MECHANICAL_MODE;
    imu.YawTotalAngle=123;now+=5;GimbalTask();
    float center=yaw_motor->motor_controller.pid_ref;
    imu.YawTotalAngle=-66;now+=5;GimbalTask();
    near(yaw_motor->motor_controller.pid_ref,center);
    near(yaw_home.imu_zero_deg,17);
    assert(yaw_motor->angle_source==MOTOR_FEED && yaw_motor->speed_source==OTHER_FEED);
    yaw_motor->measure.ecd=2620;yaw_motor->measure.total_angle+=20*360.0f/8192.0f;
    now+=5;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center);
    // 成功重置后保留编码器残差，切回中档绝不能恢复上电的17度零位。
    rezero_seen_id=23;rezero_small_home_started=1;rezero_ins_rebased=0;
    gimbal_cmd_send.gimbal_mode=GIMBAL_REZERO_MODE;
    gimbal_cmd_send.reset_id=23;gimbal_cmd_send.reset_phase=RZ_RELEASE;
    test_ins_state=INS_REZERO_DONE;++test_ins_generation;imu.YawTotalAngle=0;
    now+=5;GimbalTask();
    float new_zero=-20*360.0f/8192.0f;
    near(yaw_home.imu_zero_deg,new_zero);
    near(gimbal_feedback_data.gimbal_imu_data.YawTotalAngle,-new_zero);
    assert(rezero_ins_rebased && rezero_home_id==23);
    gimbal_cmd_send.gimbal_mode=GIMBAL_VISION_MODE;gimbal_cmd_send.yaw=0;
    gimbal_cmd_send.vision_control_valid=0;now+=5;GimbalTask();
    near(yaw_motor->motor_controller.pid_ref,new_zero);
    assert(critical_depth==0);
    assert(yaw_motor->angle_source==OTHER_FEED && yaw_motor->speed_source==OTHER_FEED);
    // CMD先取消事务/切中档，GimbalTask随后才看到新的INS代次，也不能沿用上电零位。
    yaw_home.imu_zero_deg=77;rezero_seen_id=0;rezero_home_id=0;
    ++test_ins_generation;imu.YawTotalAngle=0;
    now+=5;GimbalTask();near(yaw_home.imu_zero_deg,new_zero);
    near(yaw_motor->motor_controller.pid_ref,new_zero);
    puts("PASS: full RobotCMDTask preserves manual yaw through homing, remote mode recovery, no timeout, immediate home handoff, three modes, frozen IMU reference, stop/recovery, CAN source-age gate, referee/fallback policy and same-frame feedforwards");
    return 0;
}
'''
common = ROOT.parent / "common/board_link"
parts = ['#include "board_protocol.h"', '#include "stability_control.h"', 'NSEHealthSnapshot nse_health;', '#include "nse_board_config.h"', f'#include "{(ROOT / "application/gimbal/gimbal.h").as_posix()}"',
         constants, enums, stubs, home_config,
         function(cmd, "LimitFloat"), function(cmd, "RCChannelToAngle"),
         function(cmd, "RemoteControlSet"), function(cmd, "GimbalLimitCommand"),
         function(cmd, "AdaptRemote"), function(cmd, "RobotCMDTask"),
         function(gimbal, "GimbalSetPitchReference"), function(gimbal, "GimbalSetYawRelativeRef"),
         function(gimbal, "GimbalSetYawMechanicalRef"),
         function(gimbal, "GimbalUpdateYawHome"), function(gimbal, "GimbalTask"), tests]
with tempfile.TemporaryDirectory(prefix="gimbal_handoff_") as directory:
    cfile = Path(directory) / "test.c"
    exe = Path(directory) / "test.exe"
    cfile.write_text("\n".join(parts), encoding="utf-8")
    # RemoteControlSet has existing empty TODO branches for the magazine servo.
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-empty-body",
                    "-I"+str(common), str(cfile), str(common/"board_protocol.c"), "-lm", "-o", str(exe)], check=True)
    # 来源3c0948f原调用无timeout；限制断言异常时的等待时间。
    subprocess.run([str(exe)], check=True, timeout=20)


# NSE_LEGACY_SNAPSHOT_6D6860F_BEGIN
# 历史完整测试源码：改造前提交6d6860f；只作对照，当前执行上方测试。
# 旧版 | """Run actual gimbal/remote control functions with fake motor I/O, without flashing.
# 旧版 |
# 旧版 | python AI/tests/test_gimbal_handoff.py
# 旧版 | Requires a host gcc. The state machine, RobotCMDTask, GimbalTask and remote mode selection are production code.
# 旧版 | """
# 旧版 | from pathlib import Path
# 旧版 | import re
# 旧版 | import subprocess
# 旧版 | import tempfile
# 旧版 |
# 旧版 | ROOT = Path(__file__).resolve().parents[2]
# 旧版 | gimbal = (ROOT / "application/gimbal/gimbal.c").read_text(encoding="utf-8")
# 旧版 | cmd = (ROOT / "application/cmd/robot_cmd.c").read_text(encoding="utf-8")
# 旧版 | definitions = (ROOT / "application/robot_def.h").read_text(encoding="utf-8")
# 旧版 |
# 旧版 |
# 旧版 | def function(source, name):
# 旧版 |     return re.search(
# 旧版 |         r"^(?:static )?(?:void|uint8_t|float) " + name + r"\([^\n]*\)\s*\{.*?^\}",
# 旧版 |         source, re.M | re.S,
# 旧版 |     ).group(0)
# 旧版 |
# 旧版 |
# 旧版 | constants = "\n".join(
# 旧版 |     line for line in definitions.splitlines()
# 旧版 |     if re.match(r"#define (?:GIMBAL_YAW_|GIMBAL_PITCH_ABS_|GYRO2GIMBAL_DIR_PITCH|GIMBAL_CONTROL_DEBUG_LOG)", line)
# 旧版 | )
# 旧版 | enums = "\n".join(
# 旧版 |     re.search(r"typedef enum\s*\{[^}]*\}\s*" + name + r";", definitions).group(0)
# 旧版 |     for name in ("gimbal_mode_e", "chassis_mode_e", "loader_mode_e", "friction_mode_e", "shoot_mode_e", "Robot_Status_e")
# 旧版 | )
# 旧版 | home_config = re.search(
# 旧版 |     r"static const GimbalYawHomeConfig yaw_home_config = \{.*?\};", gimbal, re.S
# 旧版 | ).group(0)
# 旧版 | stubs = r'''
# 旧版 | #include <assert.h>
# 旧版 | #include <stdio.h>
# 旧版 | #include <string.h>
# 旧版 | #define MOTOR_STOP 0
# 旧版 | #define MOTOR_ENALBED 1
# 旧版 | #define OTHER_FEED 1
# 旧版 | #define ANGLE_LOOP 4
# 旧版 | #define SPEED_LOOP 2
# 旧版 | #define LOGINFO(...) ((void)0)
# 旧版 | #define LOGERROR(...) ((void)0)
# 旧版 | #define VISION_MODE_AIM 1
# 旧版 | #define TEMP 0
# 旧版 | #define VISION_RX_MODE_IDLE 0
# 旧版 | #define RC_SW_UP 1
# 旧版 | #define RC_SW_DOWN 2
# 旧版 | #define RC_SW_MID 3
# 旧版 | #define switch_is_down(s) ((s) == RC_SW_DOWN)
# 旧版 | #define switch_is_mid(s) ((s) == RC_SW_MID)
# 旧版 | #define switch_is_up(s) ((s) == RC_SW_UP)
# 旧版 | #define RC_ROCKER_VALUE_MAX 660.0f
# 旧版 | #define GIMBAL_YAW_ABS_RANGE 60.0f
# 旧版 | typedef struct { float Gyro[3], Roll, Pitch, Yaw, YawTotalAngle; } Attitude;
# 旧版 | typedef struct { float MaxOut, Output; } PID;
# 旧版 | typedef struct {
# 旧版 |     struct { unsigned int ecd; float speed_aps, angle_single_round; } measure;
# 旧版 |     struct { PID angle_PID, speed_PID; float pid_ref; } motor_controller;
# 旧版 |     unsigned int feed_cnt;
# 旧版 |     int daemon, stop_flag, angle_source, speed_source;
# 旧版 | } DJIMotorInstance;
# 旧版 | typedef struct { float yaw, pitch, yaw_speed_feedforward; gimbal_mode_e gimbal_mode; } Cmd;
# 旧版 | typedef struct {
# 旧版 |     Attitude gimbal_imu_data;
# 旧版 |     float yaw_motor_single_round_angle, yaw_vel, pitch_vel, yaw_imu_zero;
# 旧版 |     unsigned int yaw_homed, yaw_home_state;
# 旧版 | } Feedback;
# 旧版 | static Feedback gimbal_feedback_data, gimbal_fetch_data;
# 旧版 | static struct { struct { int switch_left, switch_right, rocker_l_, rocker_l1, rocker_r_, rocker_r1, dial; } rc; } rc_storage[1], *rc_data=rc_storage;
# 旧版 | static struct { float vx, vy; chassis_mode_e chassis_mode; } chassis_cmd_send;
# 旧版 | static struct { friction_mode_e friction_mode; loader_mode_e load_mode; shoot_mode_e shoot_mode; float shoot_rate, bullet_speed; } shoot_cmd_send;
# 旧版 | static struct { float bullet_speed; int enemy_color; } chassis_fetch_data;
# 旧版 | static int shoot_fetch_data;
# 旧版 | static Robot_Status_e robot_state=ROBOT_READY;
# 旧版 | static Attitude imu, *gimba_IMU_data=&imu;
# 旧版 | static DJIMotorInstance yaw_storage, pitch_storage, *yaw_motor=&yaw_storage, *pitch_motor=&pitch_storage;
# 旧版 | static GimbalYawHome yaw_home;
# 旧版 | static Cmd gimbal_cmd_recv, gimbal_cmd_send;
# 旧版 | static float yaw_normal_max_out=1000.0f;
# 旧版 | static float yaw_angle_feed, yaw_speed_feedforward, pitch_angle_feed, pitch_speed_feed;
# 旧版 | static float now;
# 旧版 | static int online=1;
# 旧版 | static void *gimbal_sub=(void *)1, *gimbal_pub=(void *)2;
# 旧版 | static void *gimbal_feed_sub=(void *)3, *shoot_feed_sub=(void *)4;
# 旧版 | static void *gimbal_cmd_pub=(void *)5, *shoot_cmd_pub=(void *)6;
# 旧版 | static float DWT_GetTimeline_ms(void) { return now; }
# 旧版 | static void INS_GetSnapshot(float q[4], void *gyro) { (void)gyro; q[0]=1; q[1]=q[2]=q[3]=0; }
# 旧版 | static int DaemonIsOnline(int daemon) { (void)daemon; return online; }
# 旧版 | static void DJIMotorStop(DJIMotorInstance *motor) { motor->stop_flag=MOTOR_STOP; }
# 旧版 | static void DJIMotorEnable(DJIMotorInstance *motor) { motor->stop_flag=MOTOR_ENALBED; }
# 旧版 | static void DJIMotorSetRef(DJIMotorInstance *motor, float ref) { motor->motor_controller.pid_ref=ref; }
# 旧版 | static void DJIMotorChangeFeed(DJIMotorInstance *motor, int loop, int source) {
# 旧版 |     if (loop==ANGLE_LOOP) motor->angle_source=source; else motor->speed_source=source;
# 旧版 | }
# 旧版 | static void GimbalResetYawPID(float max_out, uint8_t complete) {
# 旧版 |     (void)complete; yaw_motor->motor_controller.angle_PID.MaxOut=max_out;
# 旧版 | }
# 旧版 | static void GimbalPitchGravityComp(void) {}
# 旧版 | static void GimbalDebugLogControl(void) {}
# 旧版 | static void SubGetMessage(void *sub, void *message) {
# 旧版 |     if (sub==gimbal_sub) *(Cmd *)message=gimbal_cmd_send;
# 旧版 |     else if (sub==gimbal_feed_sub) *(Feedback *)message=gimbal_feedback_data;
# 旧版 | }
# 旧版 | static void PubPushMessage(void *pub, void *message) { (void)pub; (void)message; }
# 旧版 | // Isolate the manual branch; vision/key processing and non-gimbal I/O are not under test here.
# 旧版 | static void CalcOffsetAngle(void) {}
# 旧版 | static void MouseKeySet(void) { assert(0); }
# 旧版 | static void VisionAutoAimSet(void) { assert(0); }
# 旧版 | static void VisionSetIMUAltitude(float *q, float *gyro) { (void)q; (void)gyro; }
# 旧版 | static void VisionSetFlag(int color, int mode, float speed) { (void)color; (void)mode; (void)speed; }
# 旧版 | static void VisionSend(void) {}
# 旧版 | static void near(float a, float b) { assert(fabsf(a-b)<0.0002f); }
# 旧版 | '''
# 旧版 | tests = r'''
# 旧版 | int main(void) {
# 旧版 |     // Receiver polarity is corrected only in the manual target mapping.
# 旧版 |     const int channels[]={-660, -330, 0, 330, 660};
# 旧版 |     const float yaw_targets[]={60, 30, 0, -30, -60}, pitch_targets[]={-30, -15, 0, 15, 30};
# 旧版 |     rc_data[TEMP].rc.switch_right=RC_SW_MID;
# 旧版 |     for (unsigned int i=0; i<5; ++i) {
# 旧版 |         rc_data[TEMP].rc.rocker_l_=channels[i];
# 旧版 |         rc_data[TEMP].rc.rocker_l1=channels[i];
# 旧版 |         RemoteControlSet();
# 旧版 |         near(gimbal_cmd_send.yaw, yaw_targets[i]);
# 旧版 |         near(gimbal_cmd_send.pitch, pitch_targets[i]);
# 旧版 |     }
# 旧版 |     rc_data[TEMP].rc.rocker_l1=0;
# 旧版 |
# 旧版 |     // Right-up recovery and every valid right-switch position choose a live mode.
# 旧版 |     const int switches[]={RC_SW_UP, RC_SW_MID, RC_SW_DOWN};
# 旧版 |     rc_data[TEMP].rc.switch_left=RC_SW_DOWN;
# 旧版 |     for (unsigned int i=0; i<3; ++i) {
# 旧版 |         gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;
# 旧版 |         rc_data[TEMP].rc.switch_right=switches[i];
# 旧版 |         rc_data[TEMP].rc.rocker_l_=110;
# 旧版 |         RemoteControlSet();
# 旧版 |         assert(gimbal_cmd_send.gimbal_mode!=GIMBAL_ZERO_FORCE);
# 旧版 |         near(gimbal_cmd_send.yaw, -10);
# 旧版 |     }
# 旧版 |
# 旧版 |     gimbal_cmd_send.gimbal_mode=GIMBAL_FREE_MODE;
# 旧版 |     yaw_motor->feed_cnt=1;
# 旧版 |     yaw_motor->measure.ecd=3000;
# 旧版 |     imu.YawTotalAngle=20;
# 旧版 |     now=0; RobotCMDTask();
# 旧版 |     near(gimbal_cmd_send.yaw, -10); // Regression: the complete CMD task must not erase the joystick request.
# 旧版 |     assert(chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
# 旧版 |     GimbalTask();
# 旧版 |     assert(yaw_home.state==YAW_HOME_WAIT && yaw_motor->stop_flag==MOTOR_STOP);
# 旧版 |     now=500; RobotCMDTask(); GimbalTask();
# 旧版 |     assert(fabsf(yaw_motor->motor_controller.pid_ref- (yaw_home.imu_zero_deg-10))>1);
# 旧版 |     assert(yaw_home.state==YAW_HOME_SEEK && yaw_motor->stop_flag==MOTOR_ENALBED);
# 旧版 |     assert(pitch_motor->stop_flag==MOTOR_STOP);
# 旧版 |     now=50000; GimbalTask();
# 旧版 |     assert(yaw_home.state==YAW_HOME_SEEK && yaw_motor->stop_flag==MOTOR_ENALBED);
# 旧版 |
# 旧版 |     // Slight residual and gyro noise previously blocked READY at +/-8 counts / .05rad/s.
# 旧版 |     yaw_motor->measure.ecd=2620;
# 旧版 |     imu.YawTotalAngle=1;
# 旧版 |     imu.Gyro[2]=0.07f;
# 旧版 |     now=50100; RobotCMDTask(); GimbalTask();
# 旧版 |     now=50200; RobotCMDTask(); GimbalTask();
# 旧版 |     assert(yaw_home.state==YAW_HOME_READY && gimbal_feedback_data.yaw_homed);
# 旧版 |     assert(yaw_motor->stop_flag==MOTOR_ENALBED && pitch_motor->stop_flag==MOTOR_ENALBED);
# 旧版 |     near(yaw_motor->motor_controller.angle_PID.MaxOut, yaw_normal_max_out);
# 旧版 |     near(gimbal_cmd_send.yaw, -10);
# 旧版 |     near(yaw_motor->motor_controller.pid_ref, yaw_home.imu_zero_deg-10);
# 旧版 |     float zero=yaw_home.imu_zero_deg;
# 旧版 |
# 旧版 |     // Production mode branches must pass through the joystick target, not home target 0.
# 旧版 |     const gimbal_mode_e modes[]={GIMBAL_FREE_MODE,GIMBAL_GYRO_MODE,GIMBAL_VISION_MODE};
# 旧版 |     for (unsigned int i=0; i<3; ++i) {
# 旧版 |         gimbal_cmd_send.gimbal_mode=modes[i];
# 旧版 |         gimbal_cmd_send.yaw=10;
# 旧版 |         gimbal_cmd_send.pitch=2;
# 旧版 |         now+=5; GimbalTask();
# 旧版 |         near(yaw_motor->motor_controller.pid_ref, zero+10);
# 旧版 |         near(pitch_motor->motor_controller.pid_ref, 2);
# 旧版 |         assert(yaw_motor->angle_source==OTHER_FEED && yaw_motor->speed_source==OTHER_FEED);
# 旧版 |         near(yaw_home.imu_zero_deg, zero);
# 旧版 |     }
# 旧版 |
# 旧版 |     // Base/IMU disturbance with encoder unchanged: raw target stays fixed and error opposes motion.
# 旧版 |     gimbal_cmd_send.yaw=0;
# 旧版 |     imu.YawTotalAngle=zero+5;
# 旧版 |     now+=5; GimbalTask();
# 旧版 |     near(yaw_motor->motor_controller.pid_ref, zero);
# 旧版 |     near(yaw_motor->motor_controller.pid_ref-imu.YawTotalAngle, -5);
# 旧版 |     near(gimbal_feedback_data.gimbal_imu_data.YawTotalAngle, 5);
# 旧版 |
# 旧版 |     gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;
# 旧版 |     now+=5; GimbalTask();
# 旧版 |     assert(yaw_motor->stop_flag==MOTOR_STOP && pitch_motor->stop_flag==MOTOR_STOP);
# 旧版 |     gimbal_cmd_send.gimbal_mode=GIMBAL_FREE_MODE;
# 旧版 |     now+=5; GimbalTask();
# 旧版 |     assert(yaw_motor->stop_flag==MOTOR_ENALBED && pitch_motor->stop_flag==MOTOR_ENALBED);
# 旧版 |     near(yaw_home.imu_zero_deg, zero);
# 旧版 |     online=0;
# 旧版 |     now+=5; GimbalTask();
# 旧版 |     assert(!gimbal_feedback_data.yaw_homed);
# 旧版 |     assert(yaw_motor->stop_flag==MOTOR_STOP && pitch_motor->stop_flag==MOTOR_STOP);
# 旧版 |     online=1;
# 旧版 |     now+=5; GimbalTask();
# 旧版 |     assert(gimbal_feedback_data.yaw_homed && yaw_motor->stop_flag==MOTOR_ENALBED);
# 旧版 |     near(yaw_home.imu_zero_deg, zero);
# 旧版 |     puts("PASS: full RobotCMDTask preserves manual yaw through homing, remote mode recovery, no timeout, immediate home handoff, three modes, frozen IMU reference, stop/recovery");
# 旧版 |     return 0;
# 旧版 | }
# 旧版 | '''
# 旧版 | parts = [f'#include "{(ROOT / "application/gimbal/gimbal.h").as_posix()}"',
# 旧版 |          constants, enums, stubs, home_config,
# 旧版 |          function(cmd, "LimitFloat"), function(cmd, "RCChannelToAngle"),
# 旧版 |          function(cmd, "RemoteControlSet"), function(cmd, "GimbalLimitCommand"),
# 旧版 |          function(cmd, "EmergencyHandler"), function(cmd, "RobotCMDTask"),
# 旧版 |          function(gimbal, "GimbalSetYawRelativeRef"),
# 旧版 |          function(gimbal, "GimbalUpdateYawHome"), function(gimbal, "GimbalTask"), tests]
# 旧版 | with tempfile.TemporaryDirectory(prefix="gimbal_handoff_") as directory:
# 旧版 |     cfile = Path(directory) / "test.c"
# 旧版 |     exe = Path(directory) / "test.exe"
# 旧版 |     cfile.write_text("\n".join(parts), encoding="utf-8")
# 旧版 |     # RemoteControlSet has existing empty TODO branches for the magazine servo.
# 旧版 |     subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-empty-body",
# 旧版 |                     str(cfile), "-lm", "-o", str(exe)], check=True)
# 旧版 |     subprocess.run([str(exe)], check=True)
# NSE_LEGACY_SNAPSHOT_6D6860F_END

# 历史实现：e563b96；稳定性优化前版本，仅作对照，当前实现见上方。
# 旧版 | """Run actual gimbal/remote control functions with fake motor I/O, without flashing.
# 旧版 |
# 旧版 | python AI/tests/test_gimbal_handoff.py
# 旧版 | Requires a host gcc. The state machine, RobotCMDTask, GimbalTask and remote mode selection are production code.
# 旧版 | """
# 旧版 | from pathlib import Path
# 旧版 | import re
# 旧版 | import subprocess
# 旧版 | import tempfile
# 旧版 |
# 旧版 | ROOT = Path(__file__).resolve().parents[2]
# 旧版 | gimbal = (ROOT / "application/gimbal/gimbal.c").read_text(encoding="utf-8")
# 旧版 | cmd = (ROOT / "application/cmd/robot_cmd.c").read_text(encoding="utf-8")
# 旧版 | definitions = (ROOT / "application/robot_def.h").read_text(encoding="utf-8")
# 旧版 |
# 旧版 |
# 旧版 | def function(source, name):
# 旧版 |     return re.search(
# 旧版 |         r"^(?:static )?(?:void|uint8_t|float) " + name + r"\([^\n]*\)\s*\{.*?^\}",
# 旧版 |         source, re.M | re.S,
# 旧版 |     ).group(0)
# 旧版 |
# 旧版 |
# 旧版 | constants = "\n".join(
# 旧版 |     line for line in definitions.splitlines()
# 旧版 |     if re.match(r"#define (?:GIMBAL_YAW_|GIMBAL_PITCH_ABS_|GYRO2GIMBAL_DIR_PITCH|GIMBAL_CONTROL_DEBUG_LOG)", line)
# 旧版 | )
# 旧版 | enums = "\n".join(
# 旧版 |     re.search(r"typedef enum\s*\{[^}]*\}\s*" + name + r";", definitions).group(0)
# 旧版 |     for name in ("gimbal_mode_e", "chassis_mode_e", "loader_mode_e", "friction_mode_e", "shoot_mode_e", "Robot_Status_e")
# 旧版 | )
# 旧版 | home_config = re.search(
# 旧版 |     r"static const GimbalYawHomeConfig yaw_home_config = \{.*?\};", gimbal, re.S
# 旧版 | ).group(0)
# 旧版 | stubs = r'''
# 旧版 | #include <assert.h>
# 旧版 | #include <stdio.h>
# 旧版 | #include <string.h>
# 旧版 | #define MOTOR_STOP 0
# 旧版 | #define MOTOR_ENALBED 1
# 旧版 | #define OTHER_FEED 1
# 旧版 | #define ANGLE_LOOP 4
# 旧版 | #define SPEED_LOOP 2
# 旧版 | #define LOGINFO(...) ((void)0)
# 旧版 | #define LOGERROR(...) ((void)0)
# 旧版 | #define VISION_MODE_AIM 1
# 旧版 | #define TEMP 0
# 旧版 | #define VISION_RX_MODE_IDLE 0
# 旧版 | #define RC_SW_UP 1
# 旧版 | #define RC_SW_DOWN 2
# 旧版 | #define RC_SW_MID 3
# 旧版 | #define switch_is_down(s) ((s) == RC_SW_DOWN)
# 旧版 | #define switch_is_mid(s) ((s) == RC_SW_MID)
# 旧版 | #define switch_is_up(s) ((s) == RC_SW_UP)
# 旧版 | #define RC_ROCKER_VALUE_MAX 660.0f
# 旧版 | #define GIMBAL_YAW_ABS_RANGE 60.0f
# 旧版 | typedef struct { float Gyro[3], Roll, Pitch, Yaw, YawTotalAngle; } Attitude;
# 旧版 | typedef struct { float MaxOut, Output; } PID;
# 旧版 | typedef struct {
# 旧版 |     struct { unsigned int ecd; float speed_aps, angle_single_round; } measure;
# 旧版 |     struct { PID angle_PID, speed_PID; float pid_ref; } motor_controller;
# 旧版 |     unsigned int feed_cnt;
# 旧版 |     int daemon, stop_flag, angle_source, speed_source;
# 旧版 | } DJIMotorInstance;
# 旧版 | typedef struct { float yaw, pitch, yaw_speed_feedforward; gimbal_mode_e gimbal_mode; } Cmd;
# 旧版 | typedef struct {
# 旧版 |     Attitude gimbal_imu_data;
# 旧版 |     float yaw_motor_single_round_angle, yaw_vel, pitch_vel, yaw_imu_zero;
# 旧版 |     unsigned int yaw_homed, yaw_home_state;
# 旧版 | } Feedback;
# 旧版 | static Feedback gimbal_feedback_data, gimbal_fetch_data;
# 旧版 | static struct { struct { int switch_left, switch_right, rocker_l_, rocker_l1, rocker_r_, rocker_r1, dial; } rc; struct { int x,y; } mouse; } remote_copy[2], *rc_data=remote_copy;
# 旧版 | static struct { float vx, vy; chassis_mode_e chassis_mode; } chassis_cmd_send;
# 旧版 | static struct { friction_mode_e friction_mode; loader_mode_e load_mode; shoot_mode_e shoot_mode; float shoot_rate, bullet_speed; uint8_t fire_authorized,fire_count; uint16_t fire_id; uint32_t source_boot; } shoot_cmd_send;
# 旧版 | static Attitude imu, *gimba_IMU_data=&imu;
# 旧版 | static DJIMotorInstance yaw_storage, pitch_storage, *yaw_motor=&yaw_storage, *pitch_motor=&pitch_storage;
# 旧版 | static GimbalYawHome yaw_home;
# 旧版 | static Cmd gimbal_cmd_recv, gimbal_cmd_send;
# 旧版 | static float yaw_normal_max_out=1000.0f;
# 旧版 | static float yaw_angle_feed, yaw_speed_feedforward, pitch_angle_feed, pitch_speed_feed;
# 旧版 | static float now;
# 旧版 | static int online=1;
# 旧版 | static void *gimbal_sub=(void *)1, *gimbal_pub=(void *)2;
# 旧版 | static void *gimbal_feed_sub=(void *)3;
# 旧版 | static void *gimbal_cmd_pub=(void *)5, *shoot_cmd_pub=(void *)6;
# 旧版 | static float DWT_GetTimeline_ms(void) { return now; }
# 旧版 | static void INS_GetSnapshot(float q[4], void *gyro) { (void)gyro; q[0]=1; q[1]=q[2]=q[3]=0; }
# 旧版 | static int DaemonIsOnline(int daemon) { (void)daemon; return online; }
# 旧版 | static void DJIMotorStop(DJIMotorInstance *motor) { motor->stop_flag=MOTOR_STOP; }
# 旧版 | static void DJIMotorEnable(DJIMotorInstance *motor) { motor->stop_flag=MOTOR_ENALBED; }
# 旧版 | static void DJIMotorSetRef(DJIMotorInstance *motor, float ref) { motor->motor_controller.pid_ref=ref; }
# 旧版 | static void DJIMotorChangeFeed(DJIMotorInstance *motor, int loop, int source) {
# 旧版 |     if (loop==ANGLE_LOOP) motor->angle_source=source; else motor->speed_source=source;
# 旧版 | }
# 旧版 | static void GimbalResetYawPID(float max_out, uint8_t complete) {
# 旧版 |     (void)complete; yaw_motor->motor_controller.angle_PID.MaxOut=max_out;
# 旧版 | }
# 旧版 | static void GimbalPitchGravityComp(void) {}
# 旧版 | static void GimbalDebugLogControl(void) {}
# 旧版 | static void SubGetMessage(void *sub, void *message) {
# 旧版 |     if (sub==gimbal_sub) *(Cmd *)message=gimbal_cmd_send;
# 旧版 |     else if (sub==gimbal_feed_sub) *(Feedback *)message=gimbal_feedback_data;
# 旧版 | }
# 旧版 | static void PubPushMessage(void *pub, void *message) { (void)pub; (void)message; }
# 旧版 | // Isolate the manual branch; vision/key processing and non-gimbal I/O are not under test here.
# 旧版 | static void VisionAutoAimSet(void) { assert(0); }
# 旧版 | static void VisionSetIMUAltitude(float *q, float *gyro) { (void)q; (void)gyro; }
# 旧版 | static void VisionSetFlag(int color, int mode, float speed) { (void)color; (void)mode; (void)speed; }
# 旧版 | static void VisionSend(void) {}
# 旧版 | static void near(float a, float b) { assert(fabsf(a-b)<0.0002f); }
# 旧版 | '''
# 旧版 | stubs += r"""
# 旧版 | static BPUpperArm arm={.lower_boot=1,.safe_seen=1};
# 旧版 | static BPThermal heat_budget;
# 旧版 | static uint16_t remote_seq,seen_event,action_id;
# 旧版 | static uint32_t remote_boot,last_burst_ms;
# 旧版 | static uint8_t remote_seen,event_result,was_enabled,vision_seen;
# 旧版 | static uint32_t telemetry_vision_seq,telemetry_vision_at;
# 旧版 | static uint8_t test_focus=1,test_link=1;
# 旧版 | static uint16_t test_age,test_epoch=1;
# 旧版 | static uint8_t test_permission=BP_ENABLE,test_ref_valid,test_shoot_ready;
# 旧版 | static uint32_t HAL_GetTick(void) { return (uint32_t)now; }
# 旧版 | static void BoardLinkPoll(void) {}
# 旧版 | static int BoardLinkLower(BPLower *in,uint32_t *age) {
# 旧版 |     static uint16_t seq; if(!test_link)return 0;
# 旧版 |     *age=0;memset(in,0,sizeof(*in));in->seq=++seq;in->remote_seq=seq;in->remote_age=test_age;
# 旧版 |     in->boot=1;in->arm_epoch=test_epoch;in->flags=BP_RC_VALID|test_permission|(test_focus?BP_FOCUS_UPPER:0);
# 旧版 |     in->ref_valid=test_ref_valid;in->heat_limit=300;in->heat_seq=1;in->output_flags=0;in->speed_limit_mps=0;
# 旧版 |     in->mode=BP_MODE_MANUAL;in->switch_left=rc_data[TEMP].rc.switch_left;in->switch_right=rc_data[TEMP].rc.switch_right;
# 旧版 |     in->channel[0]=rc_data[TEMP].rc.rocker_l_;in->channel[1]=rc_data[TEMP].rc.rocker_l1;in->channel[4]=rc_data[TEMP].rc.dial;
# 旧版 |     return 1;
# 旧版 | }
# 旧版 | static void BoardLinkSendUpper(BPUpper *s) { (void)s; }
# 旧版 | uint8_t GimbalFeedbackOnline(void) { return (uint8_t)online; }
# 旧版 | static int ShootFeedbackOnline(void) { return 1; }
# 旧版 | static uint16_t ShootFault(void) { return 0; }
# 旧版 | static uint32_t ShootCompletedCycles(void) { return 0; }
# 旧版 | static int ShootCanAccept(void) { return test_shoot_ready; }
# 旧版 | static int VisionIsOnline(void) { return 0; }
# 旧版 | typedef struct {uint8_t mode;} Vision_Recv_Data_s;
# 旧版 | static int VisionGetSnapshot(Vision_Recv_Data_s *f,uint32_t *id) {(void)f;(void)id;return 0;}
# 旧版 | #define VISION_CONTROL_TIMEOUT_MS 50u
# 旧版 | typedef int Enemy_Color_e;
# 旧版 | #define COLOR_RED 2
# 旧版 | #define COLOR_BLUE 1
# 旧版 | """
# 旧版 |
# 旧版 | tests = r'''
# 旧版 | int main(void) {
# 旧版 |     // Receiver polarity is corrected only in the manual target mapping.
# 旧版 |     const int channels[]={-660, -330, 0, 330, 660};
# 旧版 |     const float yaw_targets[]={60, 30, 0, -30, -60}, pitch_targets[]={-30, -15, 0, 15, 30};
# 旧版 |     rc_data[TEMP].rc.switch_right=RC_SW_MID;
# 旧版 |     for (unsigned int i=0; i<5; ++i) {
# 旧版 |         rc_data[TEMP].rc.rocker_l_=channels[i];
# 旧版 |         rc_data[TEMP].rc.rocker_l1=channels[i];
# 旧版 |         RemoteControlSet();
# 旧版 |         near(gimbal_cmd_send.yaw, yaw_targets[i]);
# 旧版 |         near(gimbal_cmd_send.pitch, pitch_targets[i]);
# 旧版 |     }
# 旧版 |     rc_data[TEMP].rc.rocker_l1=0;
# 旧版 |
# 旧版 |     // Right-up recovery and every valid right-switch position choose a live mode.
# 旧版 |     const int switches[]={RC_SW_UP, RC_SW_MID, RC_SW_DOWN};
# 旧版 |     rc_data[TEMP].rc.switch_left=RC_SW_DOWN;
# 旧版 |     for (unsigned int i=0; i<3; ++i) {
# 旧版 |         gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;
# 旧版 |         rc_data[TEMP].rc.switch_right=switches[i];
# 旧版 |         rc_data[TEMP].rc.rocker_l_=110;
# 旧版 |         RemoteControlSet();
# 旧版 |         assert(gimbal_cmd_send.gimbal_mode!=GIMBAL_ZERO_FORCE);
# 旧版 |         near(gimbal_cmd_send.yaw, -10);
# 旧版 |     }
# 旧版 |
# 旧版 |     gimbal_cmd_send.gimbal_mode=GIMBAL_FREE_MODE;
# 旧版 |     yaw_motor->feed_cnt=1;
# 旧版 |     yaw_motor->measure.ecd=3000;
# 旧版 |     imu.YawTotalAngle=20;
# 旧版 |     now=0; RobotCMDTask();
# 旧版 |     near(gimbal_cmd_send.yaw, -10); // Regression: the complete CMD task must not erase the joystick request.
# 旧版 |     // 上板已不拥有底盘命令，归中联锁通过CAN反馈交给下板执行。
# 旧版 |     GimbalTask();
# 旧版 |     assert(yaw_home.state==YAW_HOME_WAIT && yaw_motor->stop_flag==MOTOR_STOP);
# 旧版 |     now=500; RobotCMDTask(); GimbalTask();
# 旧版 |     assert(fabsf(yaw_motor->motor_controller.pid_ref- (yaw_home.imu_zero_deg-10))>1);
# 旧版 |     assert(yaw_home.state==YAW_HOME_SEEK && yaw_motor->stop_flag==MOTOR_ENALBED);
# 旧版 |     assert(pitch_motor->stop_flag==MOTOR_STOP);
# 旧版 |     now=50000; GimbalTask();
# 旧版 |     assert(yaw_home.state==YAW_HOME_SEEK && yaw_motor->stop_flag==MOTOR_ENALBED);
# 旧版 |
# 旧版 |     // Slight residual and gyro noise previously blocked READY at +/-8 counts / .05rad/s.
# 旧版 |     yaw_motor->measure.ecd=2620;
# 旧版 |     imu.YawTotalAngle=1;
# 旧版 |     imu.Gyro[2]=0.07f;
# 旧版 |     now=50100; RobotCMDTask(); GimbalTask();
# 旧版 |     now=50200; RobotCMDTask(); GimbalTask();
# 旧版 |     assert(yaw_home.state==YAW_HOME_READY && gimbal_feedback_data.yaw_homed);
# 旧版 |     assert(yaw_motor->stop_flag==MOTOR_ENALBED && pitch_motor->stop_flag==MOTOR_ENALBED);
# 旧版 |     near(yaw_motor->motor_controller.angle_PID.MaxOut, yaw_normal_max_out);
# 旧版 |     near(gimbal_cmd_send.yaw, -10);
# 旧版 |     near(yaw_motor->motor_controller.pid_ref, yaw_home.imu_zero_deg-10);
# 旧版 |     float zero=yaw_home.imu_zero_deg;
# 旧版 |
# 旧版 |     // Production mode branches must pass through the joystick target, not home target 0.
# 旧版 |     const gimbal_mode_e modes[]={GIMBAL_FREE_MODE,GIMBAL_GYRO_MODE,GIMBAL_VISION_MODE};
# 旧版 |     for (unsigned int i=0; i<3; ++i) {
# 旧版 |         gimbal_cmd_send.gimbal_mode=modes[i];
# 旧版 |         gimbal_cmd_send.yaw=10;
# 旧版 |         gimbal_cmd_send.pitch=2;
# 旧版 |         now+=5; GimbalTask();
# 旧版 |         near(yaw_motor->motor_controller.pid_ref, zero+10);
# 旧版 |         near(pitch_motor->motor_controller.pid_ref, 2);
# 旧版 |         assert(yaw_motor->angle_source==OTHER_FEED && yaw_motor->speed_source==OTHER_FEED);
# 旧版 |         near(yaw_home.imu_zero_deg, zero);
# 旧版 |     }
# 旧版 |
# 旧版 |     // Base/IMU disturbance with encoder unchanged: raw target stays fixed and error opposes motion.
# 旧版 |     gimbal_cmd_send.yaw=0;
# 旧版 |     imu.YawTotalAngle=zero+5;
# 旧版 |     now+=5; GimbalTask();
# 旧版 |     near(yaw_motor->motor_controller.pid_ref, zero);
# 旧版 |     near(yaw_motor->motor_controller.pid_ref-imu.YawTotalAngle, -5);
# 旧版 |     near(gimbal_feedback_data.gimbal_imu_data.YawTotalAngle, 5);
# 旧版 |
# 旧版 |     gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;
# 旧版 |     now+=5; GimbalTask();
# 旧版 |     assert(yaw_motor->stop_flag==MOTOR_STOP && pitch_motor->stop_flag==MOTOR_STOP);
# 旧版 |     gimbal_cmd_send.gimbal_mode=GIMBAL_FREE_MODE;
# 旧版 |     now+=5; GimbalTask();
# 旧版 |     assert(yaw_motor->stop_flag==MOTOR_ENALBED && pitch_motor->stop_flag==MOTOR_ENALBED);
# 旧版 |     near(yaw_home.imu_zero_deg, zero);
# 旧版 |     online=0;
# 旧版 |     now+=5; GimbalTask();
# 旧版 |     assert(!gimbal_feedback_data.yaw_homed);
# 旧版 |     assert(yaw_motor->stop_flag==MOTOR_STOP && pitch_motor->stop_flag==MOTOR_STOP);
# 旧版 |     online=1;
# 旧版 |     now+=5; GimbalTask();
# 旧版 |     assert(gimbal_feedback_data.yaw_homed && yaw_motor->stop_flag==MOTOR_ENALBED);
# 旧版 |     near(yaw_home.imu_zero_deg, zero);
# 旧版 |     test_focus=0;rc_data[TEMP].rc.rocker_l_=110;
# 旧版 |     now+=5;RobotCMDTask();near(gimbal_cmd_send.yaw,0); // 默认大Yaw焦点，上板不能再同杆转小Yaw。
# 旧版 |     // 小Yaw保持中心不能吞掉Pitch：用真实CMD/Gimbal任务测试归中后的左纵通道链路。
# 旧版 |     rc_data[TEMP].rc.switch_left=RC_SW_DOWN;
# 旧版 |     for(unsigned int i=0;i<5;i++) {
# 旧版 |         rc_data[TEMP].rc.rocker_l1=channels[i];
# 旧版 |         now+=5;RobotCMDTask();GimbalTask();
# 旧版 |         near(gimbal_cmd_send.pitch,pitch_targets[i]);
# 旧版 |         near(pitch_motor->motor_controller.pid_ref,pitch_targets[i]);
# 旧版 |         assert(pitch_motor->stop_flag==MOTOR_ENALBED);
# 旧版 |         near(gimbal_cmd_send.yaw,0);
# 旧版 |     }
# 旧版 |     rc_data[TEMP].rc.rocker_l1=0;
# 旧版 |     test_age=100;now+=5;RobotCMDTask();assert(gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
# 旧版 |     assert(shoot_cmd_send.shoot_mode==SHOOT_OFF); // CAN仍在线但遥控源过期，必须停机。
# 旧版 |     test_link=0;now+=5;RobotCMDTask();assert(gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
# 旧版 |     // 用户约定：供电位只转发、速度限制未知不拦截，但热量仍必须有效。
# 旧版 |     test_link=1;test_age=0;test_permission=0;now+=5;RobotCMDTask();
# 旧版 |     test_epoch=2;test_permission=BP_ENABLE|BP_FIRE_PERMIT;
# 旧版 |     test_ref_valid=BP_REF_STATE|BP_REF_HEAT;test_shoot_ready=1;
# 旧版 |     rc_data[TEMP].rc.switch_left=RC_SW_DOWN;rc_data[TEMP].rc.dial=-600;
# 旧版 |     now+=5;RobotCMDTask();assert(shoot_cmd_send.fire_authorized&&shoot_cmd_send.fire_count==1);
# 旧版 |     now+=5;RobotCMDTask();assert(shoot_cmd_send.fire_count==0&&heat_budget.estimated==10);
# 旧版 |     test_ref_valid=BP_REF_STATE;now+=5;RobotCMDTask();assert(!shoot_cmd_send.fire_authorized&&shoot_cmd_send.shoot_mode==SHOOT_OFF);
# 旧版 |     puts("PASS: full RobotCMDTask preserves manual yaw through homing, remote mode recovery, no timeout, immediate home handoff, three modes, frozen IMU reference, stop/recovery, CAN source-age gate and referee/fallback policy");
# 旧版 |     return 0;
# 旧版 | }
# 旧版 | '''
# 旧版 | common = ROOT.parent / "common/board_link"
# 旧版 | parts = ['#include "board_protocol.h"', '#include "nse_board_config.h"', f'#include "{(ROOT / "application/gimbal/gimbal.h").as_posix()}"',
# 旧版 |          constants, enums, stubs, home_config,
# 旧版 |          function(cmd, "LimitFloat"), function(cmd, "RCChannelToAngle"),
# 旧版 |          function(cmd, "RemoteControlSet"), function(cmd, "GimbalLimitCommand"),
# 旧版 |          function(cmd, "AdaptRemote"), function(cmd, "RobotCMDTask"),
# 旧版 |          function(gimbal, "GimbalSetYawRelativeRef"),
# 旧版 |          function(gimbal, "GimbalUpdateYawHome"), function(gimbal, "GimbalTask"), tests]
# 旧版 | with tempfile.TemporaryDirectory(prefix="gimbal_handoff_") as directory:
# 旧版 |     cfile = Path(directory) / "test.c"
# 旧版 |     exe = Path(directory) / "test.exe"
# 旧版 |     cfile.write_text("\n".join(parts), encoding="utf-8")
# 旧版 |     # RemoteControlSet has existing empty TODO branches for the magazine servo.
# 旧版 |     subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-empty-body",
# 旧版 |                     "-I"+str(common), str(cfile), str(common/"board_protocol.c"), "-lm", "-o", str(exe)], check=True)
# 旧版 |     subprocess.run([str(exe)], check=True)
# 旧版 |
# 旧版 |
# 旧版 | # NSE_LEGACY_SNAPSHOT_6D6860F_BEGIN
# 旧版 | # 历史完整测试源码：改造前提交6d6860f；只作对照，当前执行上方测试。
# 旧版 | # 旧版 | """Run actual gimbal/remote control functions with fake motor I/O, without flashing.
# 旧版 | # 旧版 |
# 旧版 | # 旧版 | python AI/tests/test_gimbal_handoff.py
# 旧版 | # 旧版 | Requires a host gcc. The state machine, RobotCMDTask, GimbalTask and remote mode selection are production code.
# 旧版 | # 旧版 | """
# 旧版 | # 旧版 | from pathlib import Path
# 旧版 | # 旧版 | import re
# 旧版 | # 旧版 | import subprocess
# 旧版 | # 旧版 | import tempfile
# 旧版 | # 旧版 |
# 旧版 | # 旧版 | ROOT = Path(__file__).resolve().parents[2]
# 旧版 | # 旧版 | gimbal = (ROOT / "application/gimbal/gimbal.c").read_text(encoding="utf-8")
# 旧版 | # 旧版 | cmd = (ROOT / "application/cmd/robot_cmd.c").read_text(encoding="utf-8")
# 旧版 | # 旧版 | definitions = (ROOT / "application/robot_def.h").read_text(encoding="utf-8")
# 旧版 | # 旧版 |
# 旧版 | # 旧版 |
# 旧版 | # 旧版 | def function(source, name):
# 旧版 | # 旧版 |     return re.search(
# 旧版 | # 旧版 |         r"^(?:static )?(?:void|uint8_t|float) " + name + r"\([^\n]*\)\s*\{.*?^\}",
# 旧版 | # 旧版 |         source, re.M | re.S,
# 旧版 | # 旧版 |     ).group(0)
# 旧版 | # 旧版 |
# 旧版 | # 旧版 |
# 旧版 | # 旧版 | constants = "\n".join(
# 旧版 | # 旧版 |     line for line in definitions.splitlines()
# 旧版 | # 旧版 |     if re.match(r"#define (?:GIMBAL_YAW_|GIMBAL_PITCH_ABS_|GYRO2GIMBAL_DIR_PITCH|GIMBAL_CONTROL_DEBUG_LOG)", line)
# 旧版 | # 旧版 | )
# 旧版 | # 旧版 | enums = "\n".join(
# 旧版 | # 旧版 |     re.search(r"typedef enum\s*\{[^}]*\}\s*" + name + r";", definitions).group(0)
# 旧版 | # 旧版 |     for name in ("gimbal_mode_e", "chassis_mode_e", "loader_mode_e", "friction_mode_e", "shoot_mode_e", "Robot_Status_e")
# 旧版 | # 旧版 | )
# 旧版 | # 旧版 | home_config = re.search(
# 旧版 | # 旧版 |     r"static const GimbalYawHomeConfig yaw_home_config = \{.*?\};", gimbal, re.S
# 旧版 | # 旧版 | ).group(0)
# 旧版 | # 旧版 | stubs = r'''
# 旧版 | # 旧版 | #include <assert.h>
# 旧版 | # 旧版 | #include <stdio.h>
# 旧版 | # 旧版 | #include <string.h>
# 旧版 | # 旧版 | #define MOTOR_STOP 0
# 旧版 | # 旧版 | #define MOTOR_ENALBED 1
# 旧版 | # 旧版 | #define OTHER_FEED 1
# 旧版 | # 旧版 | #define ANGLE_LOOP 4
# 旧版 | # 旧版 | #define SPEED_LOOP 2
# 旧版 | # 旧版 | #define LOGINFO(...) ((void)0)
# 旧版 | # 旧版 | #define LOGERROR(...) ((void)0)
# 旧版 | # 旧版 | #define VISION_MODE_AIM 1
# 旧版 | # 旧版 | #define TEMP 0
# 旧版 | # 旧版 | #define VISION_RX_MODE_IDLE 0
# 旧版 | # 旧版 | #define RC_SW_UP 1
# 旧版 | # 旧版 | #define RC_SW_DOWN 2
# 旧版 | # 旧版 | #define RC_SW_MID 3
# 旧版 | # 旧版 | #define switch_is_down(s) ((s) == RC_SW_DOWN)
# 旧版 | # 旧版 | #define switch_is_mid(s) ((s) == RC_SW_MID)
# 旧版 | # 旧版 | #define switch_is_up(s) ((s) == RC_SW_UP)
# 旧版 | # 旧版 | #define RC_ROCKER_VALUE_MAX 660.0f
# 旧版 | # 旧版 | #define GIMBAL_YAW_ABS_RANGE 60.0f
# 旧版 | # 旧版 | typedef struct { float Gyro[3], Roll, Pitch, Yaw, YawTotalAngle; } Attitude;
# 旧版 | # 旧版 | typedef struct { float MaxOut, Output; } PID;
# 旧版 | # 旧版 | typedef struct {
# 旧版 | # 旧版 |     struct { unsigned int ecd; float speed_aps, angle_single_round; } measure;
# 旧版 | # 旧版 |     struct { PID angle_PID, speed_PID; float pid_ref; } motor_controller;
# 旧版 | # 旧版 |     unsigned int feed_cnt;
# 旧版 | # 旧版 |     int daemon, stop_flag, angle_source, speed_source;
# 旧版 | # 旧版 | } DJIMotorInstance;
# 旧版 | # 旧版 | typedef struct { float yaw, pitch, yaw_speed_feedforward; gimbal_mode_e gimbal_mode; } Cmd;
# 旧版 | # 旧版 | typedef struct {
# 旧版 | # 旧版 |     Attitude gimbal_imu_data;
# 旧版 | # 旧版 |     float yaw_motor_single_round_angle, yaw_vel, pitch_vel, yaw_imu_zero;
# 旧版 | # 旧版 |     unsigned int yaw_homed, yaw_home_state;
# 旧版 | # 旧版 | } Feedback;
# 旧版 | # 旧版 | static Feedback gimbal_feedback_data, gimbal_fetch_data;
# 旧版 | # 旧版 | static struct { struct { int switch_left, switch_right, rocker_l_, rocker_l1, rocker_r_, rocker_r1, dial; } rc; } rc_storage[1], *rc_data=rc_storage;
# 旧版 | # 旧版 | static struct { float vx, vy; chassis_mode_e chassis_mode; } chassis_cmd_send;
# 旧版 | # 旧版 | static struct { friction_mode_e friction_mode; loader_mode_e load_mode; shoot_mode_e shoot_mode; float shoot_rate, bullet_speed; } shoot_cmd_send;
# 旧版 | # 旧版 | static struct { float bullet_speed; int enemy_color; } chassis_fetch_data;
# 旧版 | # 旧版 | static int shoot_fetch_data;
# 旧版 | # 旧版 | static Robot_Status_e robot_state=ROBOT_READY;
# 旧版 | # 旧版 | static Attitude imu, *gimba_IMU_data=&imu;
# 旧版 | # 旧版 | static DJIMotorInstance yaw_storage, pitch_storage, *yaw_motor=&yaw_storage, *pitch_motor=&pitch_storage;
# 旧版 | # 旧版 | static GimbalYawHome yaw_home;
# 旧版 | # 旧版 | static Cmd gimbal_cmd_recv, gimbal_cmd_send;
# 旧版 | # 旧版 | static float yaw_normal_max_out=1000.0f;
# 旧版 | # 旧版 | static float yaw_angle_feed, yaw_speed_feedforward, pitch_angle_feed, pitch_speed_feed;
# 旧版 | # 旧版 | static float now;
# 旧版 | # 旧版 | static int online=1;
# 旧版 | # 旧版 | static void *gimbal_sub=(void *)1, *gimbal_pub=(void *)2;
# 旧版 | # 旧版 | static void *gimbal_feed_sub=(void *)3, *shoot_feed_sub=(void *)4;
# 旧版 | # 旧版 | static void *gimbal_cmd_pub=(void *)5, *shoot_cmd_pub=(void *)6;
# 旧版 | # 旧版 | static float DWT_GetTimeline_ms(void) { return now; }
# 旧版 | # 旧版 | static void INS_GetSnapshot(float q[4], void *gyro) { (void)gyro; q[0]=1; q[1]=q[2]=q[3]=0; }
# 旧版 | # 旧版 | static int DaemonIsOnline(int daemon) { (void)daemon; return online; }
# 旧版 | # 旧版 | static void DJIMotorStop(DJIMotorInstance *motor) { motor->stop_flag=MOTOR_STOP; }
# 旧版 | # 旧版 | static void DJIMotorEnable(DJIMotorInstance *motor) { motor->stop_flag=MOTOR_ENALBED; }
# 旧版 | # 旧版 | static void DJIMotorSetRef(DJIMotorInstance *motor, float ref) { motor->motor_controller.pid_ref=ref; }
# 旧版 | # 旧版 | static void DJIMotorChangeFeed(DJIMotorInstance *motor, int loop, int source) {
# 旧版 | # 旧版 |     if (loop==ANGLE_LOOP) motor->angle_source=source; else motor->speed_source=source;
# 旧版 | # 旧版 | }
# 旧版 | # 旧版 | static void GimbalResetYawPID(float max_out, uint8_t complete) {
# 旧版 | # 旧版 |     (void)complete; yaw_motor->motor_controller.angle_PID.MaxOut=max_out;
# 旧版 | # 旧版 | }
# 旧版 | # 旧版 | static void GimbalPitchGravityComp(void) {}
# 旧版 | # 旧版 | static void GimbalDebugLogControl(void) {}
# 旧版 | # 旧版 | static void SubGetMessage(void *sub, void *message) {
# 旧版 | # 旧版 |     if (sub==gimbal_sub) *(Cmd *)message=gimbal_cmd_send;
# 旧版 | # 旧版 |     else if (sub==gimbal_feed_sub) *(Feedback *)message=gimbal_feedback_data;
# 旧版 | # 旧版 | }
# 旧版 | # 旧版 | static void PubPushMessage(void *pub, void *message) { (void)pub; (void)message; }
# 旧版 | # 旧版 | // Isolate the manual branch; vision/key processing and non-gimbal I/O are not under test here.
# 旧版 | # 旧版 | static void CalcOffsetAngle(void) {}
# 旧版 | # 旧版 | static void MouseKeySet(void) { assert(0); }
# 旧版 | # 旧版 | static void VisionAutoAimSet(void) { assert(0); }
# 旧版 | # 旧版 | static void VisionSetIMUAltitude(float *q, float *gyro) { (void)q; (void)gyro; }
# 旧版 | # 旧版 | static void VisionSetFlag(int color, int mode, float speed) { (void)color; (void)mode; (void)speed; }
# 旧版 | # 旧版 | static void VisionSend(void) {}
# 旧版 | # 旧版 | static void near(float a, float b) { assert(fabsf(a-b)<0.0002f); }
# 旧版 | # 旧版 | '''
# 旧版 | # 旧版 | tests = r'''
# 旧版 | # 旧版 | int main(void) {
# 旧版 | # 旧版 |     // Receiver polarity is corrected only in the manual target mapping.
# 旧版 | # 旧版 |     const int channels[]={-660, -330, 0, 330, 660};
# 旧版 | # 旧版 |     const float yaw_targets[]={60, 30, 0, -30, -60}, pitch_targets[]={-30, -15, 0, 15, 30};
# 旧版 | # 旧版 |     rc_data[TEMP].rc.switch_right=RC_SW_MID;
# 旧版 | # 旧版 |     for (unsigned int i=0; i<5; ++i) {
# 旧版 | # 旧版 |         rc_data[TEMP].rc.rocker_l_=channels[i];
# 旧版 | # 旧版 |         rc_data[TEMP].rc.rocker_l1=channels[i];
# 旧版 | # 旧版 |         RemoteControlSet();
# 旧版 | # 旧版 |         near(gimbal_cmd_send.yaw, yaw_targets[i]);
# 旧版 | # 旧版 |         near(gimbal_cmd_send.pitch, pitch_targets[i]);
# 旧版 | # 旧版 |     }
# 旧版 | # 旧版 |     rc_data[TEMP].rc.rocker_l1=0;
# 旧版 | # 旧版 |
# 旧版 | # 旧版 |     // Right-up recovery and every valid right-switch position choose a live mode.
# 旧版 | # 旧版 |     const int switches[]={RC_SW_UP, RC_SW_MID, RC_SW_DOWN};
# 旧版 | # 旧版 |     rc_data[TEMP].rc.switch_left=RC_SW_DOWN;
# 旧版 | # 旧版 |     for (unsigned int i=0; i<3; ++i) {
# 旧版 | # 旧版 |         gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;
# 旧版 | # 旧版 |         rc_data[TEMP].rc.switch_right=switches[i];
# 旧版 | # 旧版 |         rc_data[TEMP].rc.rocker_l_=110;
# 旧版 | # 旧版 |         RemoteControlSet();
# 旧版 | # 旧版 |         assert(gimbal_cmd_send.gimbal_mode!=GIMBAL_ZERO_FORCE);
# 旧版 | # 旧版 |         near(gimbal_cmd_send.yaw, -10);
# 旧版 | # 旧版 |     }
# 旧版 | # 旧版 |
# 旧版 | # 旧版 |     gimbal_cmd_send.gimbal_mode=GIMBAL_FREE_MODE;
# 旧版 | # 旧版 |     yaw_motor->feed_cnt=1;
# 旧版 | # 旧版 |     yaw_motor->measure.ecd=3000;
# 旧版 | # 旧版 |     imu.YawTotalAngle=20;
# 旧版 | # 旧版 |     now=0; RobotCMDTask();
# 旧版 | # 旧版 |     near(gimbal_cmd_send.yaw, -10); // Regression: the complete CMD task must not erase the joystick request.
# 旧版 | # 旧版 |     assert(chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
# 旧版 | # 旧版 |     GimbalTask();
# 旧版 | # 旧版 |     assert(yaw_home.state==YAW_HOME_WAIT && yaw_motor->stop_flag==MOTOR_STOP);
# 旧版 | # 旧版 |     now=500; RobotCMDTask(); GimbalTask();
# 旧版 | # 旧版 |     assert(fabsf(yaw_motor->motor_controller.pid_ref- (yaw_home.imu_zero_deg-10))>1);
# 旧版 | # 旧版 |     assert(yaw_home.state==YAW_HOME_SEEK && yaw_motor->stop_flag==MOTOR_ENALBED);
# 旧版 | # 旧版 |     assert(pitch_motor->stop_flag==MOTOR_STOP);
# 旧版 | # 旧版 |     now=50000; GimbalTask();
# 旧版 | # 旧版 |     assert(yaw_home.state==YAW_HOME_SEEK && yaw_motor->stop_flag==MOTOR_ENALBED);
# 旧版 | # 旧版 |
# 旧版 | # 旧版 |     // Slight residual and gyro noise previously blocked READY at +/-8 counts / .05rad/s.
# 旧版 | # 旧版 |     yaw_motor->measure.ecd=2620;
# 旧版 | # 旧版 |     imu.YawTotalAngle=1;
# 旧版 | # 旧版 |     imu.Gyro[2]=0.07f;
# 旧版 | # 旧版 |     now=50100; RobotCMDTask(); GimbalTask();
# 旧版 | # 旧版 |     now=50200; RobotCMDTask(); GimbalTask();
# 旧版 | # 旧版 |     assert(yaw_home.state==YAW_HOME_READY && gimbal_feedback_data.yaw_homed);
# 旧版 | # 旧版 |     assert(yaw_motor->stop_flag==MOTOR_ENALBED && pitch_motor->stop_flag==MOTOR_ENALBED);
# 旧版 | # 旧版 |     near(yaw_motor->motor_controller.angle_PID.MaxOut, yaw_normal_max_out);
# 旧版 | # 旧版 |     near(gimbal_cmd_send.yaw, -10);
# 旧版 | # 旧版 |     near(yaw_motor->motor_controller.pid_ref, yaw_home.imu_zero_deg-10);
# 旧版 | # 旧版 |     float zero=yaw_home.imu_zero_deg;
# 旧版 | # 旧版 |
# 旧版 | # 旧版 |     // Production mode branches must pass through the joystick target, not home target 0.
# 旧版 | # 旧版 |     const gimbal_mode_e modes[]={GIMBAL_FREE_MODE,GIMBAL_GYRO_MODE,GIMBAL_VISION_MODE};
# 旧版 | # 旧版 |     for (unsigned int i=0; i<3; ++i) {
# 旧版 | # 旧版 |         gimbal_cmd_send.gimbal_mode=modes[i];
# 旧版 | # 旧版 |         gimbal_cmd_send.yaw=10;
# 旧版 | # 旧版 |         gimbal_cmd_send.pitch=2;
# 旧版 | # 旧版 |         now+=5; GimbalTask();
# 旧版 | # 旧版 |         near(yaw_motor->motor_controller.pid_ref, zero+10);
# 旧版 | # 旧版 |         near(pitch_motor->motor_controller.pid_ref, 2);
# 旧版 | # 旧版 |         assert(yaw_motor->angle_source==OTHER_FEED && yaw_motor->speed_source==OTHER_FEED);
# 旧版 | # 旧版 |         near(yaw_home.imu_zero_deg, zero);
# 旧版 | # 旧版 |     }
# 旧版 | # 旧版 |
# 旧版 | # 旧版 |     // Base/IMU disturbance with encoder unchanged: raw target stays fixed and error opposes motion.
# 旧版 | # 旧版 |     gimbal_cmd_send.yaw=0;
# 旧版 | # 旧版 |     imu.YawTotalAngle=zero+5;
# 旧版 | # 旧版 |     now+=5; GimbalTask();
# 旧版 | # 旧版 |     near(yaw_motor->motor_controller.pid_ref, zero);
# 旧版 | # 旧版 |     near(yaw_motor->motor_controller.pid_ref-imu.YawTotalAngle, -5);
# 旧版 | # 旧版 |     near(gimbal_feedback_data.gimbal_imu_data.YawTotalAngle, 5);
# 旧版 | # 旧版 |
# 旧版 | # 旧版 |     gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;
# 旧版 | # 旧版 |     now+=5; GimbalTask();
# 旧版 | # 旧版 |     assert(yaw_motor->stop_flag==MOTOR_STOP && pitch_motor->stop_flag==MOTOR_STOP);
# 旧版 | # 旧版 |     gimbal_cmd_send.gimbal_mode=GIMBAL_FREE_MODE;
# 旧版 | # 旧版 |     now+=5; GimbalTask();
# 旧版 | # 旧版 |     assert(yaw_motor->stop_flag==MOTOR_ENALBED && pitch_motor->stop_flag==MOTOR_ENALBED);
# 旧版 | # 旧版 |     near(yaw_home.imu_zero_deg, zero);
# 旧版 | # 旧版 |     online=0;
# 旧版 | # 旧版 |     now+=5; GimbalTask();
# 旧版 | # 旧版 |     assert(!gimbal_feedback_data.yaw_homed);
# 旧版 | # 旧版 |     assert(yaw_motor->stop_flag==MOTOR_STOP && pitch_motor->stop_flag==MOTOR_STOP);
# 旧版 | # 旧版 |     online=1;
# 旧版 | # 旧版 |     now+=5; GimbalTask();
# 旧版 | # 旧版 |     assert(gimbal_feedback_data.yaw_homed && yaw_motor->stop_flag==MOTOR_ENALBED);
# 旧版 | # 旧版 |     near(yaw_home.imu_zero_deg, zero);
# 旧版 | # 旧版 |     puts("PASS: full RobotCMDTask preserves manual yaw through homing, remote mode recovery, no timeout, immediate home handoff, three modes, frozen IMU reference, stop/recovery");
# 旧版 | # 旧版 |     return 0;
# 旧版 | # 旧版 | }
# 旧版 | # 旧版 | '''
# 旧版 | # 旧版 | parts = [f'#include "{(ROOT / "application/gimbal/gimbal.h").as_posix()}"',
# 旧版 | # 旧版 |          constants, enums, stubs, home_config,
# 旧版 | # 旧版 |          function(cmd, "LimitFloat"), function(cmd, "RCChannelToAngle"),
# 旧版 | # 旧版 |          function(cmd, "RemoteControlSet"), function(cmd, "GimbalLimitCommand"),
# 旧版 | # 旧版 |          function(cmd, "EmergencyHandler"), function(cmd, "RobotCMDTask"),
# 旧版 | # 旧版 |          function(gimbal, "GimbalSetYawRelativeRef"),
# 旧版 | # 旧版 |          function(gimbal, "GimbalUpdateYawHome"), function(gimbal, "GimbalTask"), tests]
# 旧版 | # 旧版 | with tempfile.TemporaryDirectory(prefix="gimbal_handoff_") as directory:
# 旧版 | # 旧版 |     cfile = Path(directory) / "test.c"
# 旧版 | # 旧版 |     exe = Path(directory) / "test.exe"
# 旧版 | # 旧版 |     cfile.write_text("\n".join(parts), encoding="utf-8")
# 旧版 | # 旧版 |     # RemoteControlSet has existing empty TODO branches for the magazine servo.
# 旧版 | # 旧版 |     subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-empty-body",
# 旧版 | # 旧版 |                     str(cfile), "-lm", "-o", str(exe)], check=True)
# 旧版 | # 旧版 |     subprocess.run([str(exe)], check=True)
# 旧版 | # NSE_LEGACY_SNAPSHOT_6D6860F_END
