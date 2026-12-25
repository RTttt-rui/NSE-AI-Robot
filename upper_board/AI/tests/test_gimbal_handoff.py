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
    if re.match(r"#define (?:GIMBAL_YAW_|GIMBAL_BASE_WZ_FF_|GIMBAL_PITCH_(?:ABS_|TRAJECTORY_|SCAN_)|GYRO2GIMBAL_DIR_PITCH|GIMBAL_CONTROL_DEBUG_LOG)", line)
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
// 来源a4d5d4a旧替身：typedef struct { float MaxOut, Output; } PID;
// 当前使用实际PID结构/初始化函数，验证切换时积分和历史值真正被清理。
typedef PIDInstance PID;
typedef struct { float angle_zero_deg,target_acceleration; uint32_t vision_rx_tick_ms; uint8_t vision_valid, local_trajectory_valid; } DJIMotorTraceContext;
typedef struct {
    struct { unsigned int ecd; float speed_aps, angle_single_round, total_angle; } measure;
    struct { uint8_t voltage_feedforward_merge; } motor_settings;
    struct { PID angle_PID, speed_PID; float pid_ref; } motor_controller;
    unsigned int feed_cnt;
    int daemon, stop_flag, angle_source, speed_source;
    DJIMotorTraceContext trace_context;
} DJIMotorInstance;
/* 来源ef61d93旧Cmd只有角度/速度/模式；新增本板同帧诊断字段。 */
typedef struct { float yaw, pitch, yaw_speed_feedforward, pitch_speed_feedforward, chassis_rotate_wz; gimbal_mode_e gimbal_mode;
    float yaw_target_acceleration,pitch_target_acceleration;
    uint32_t vision_rx_tick_ms, reset_id; uint8_t vision_control_valid, reset_phase; } Cmd;
// 来源3719544旧替身为空操作；现在检查坐标源切换时必须持有临界区。
static unsigned critical_depth;
#define taskENTER_CRITICAL() (++critical_depth)
#define taskEXIT_CRITICAL() do { assert(critical_depth); --critical_depth; } while(0)
volatile float gimbal_yaw_acc_ff_k=1;
volatile float gimbal_yaw_voltage_ff_k=1;
volatile float gimbal_yaw_friction_ff_k=1;
volatile float gimbal_pitch_kv_code_per_rad_s=5300.0f;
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
#define SHOOT_DEFAULT_RATE 7.0f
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
static PID_Init_Config_s yaw_normal_angle_config={.Kp=GIMBAL_YAW_POSITION_KP,.MaxOut=1000};
static PID_Init_Config_s yaw_normal_speed_config={.Kp=GIMBAL_YAW_SPEED_KP,.Ki=GIMBAL_YAW_SPEED_KI,
    .MaxOut=GIMBAL_YAW_TORQUE_LIMIT,.IntegralLimit=GIMBAL_YAW_SPEED_INTEGRAL_LIMIT};
static float yaw_angle_feed, yaw_speed_feedforward, pitch_angle_feed, pitch_speed_feed;
static float pitch_speed_feedforward, pitch_model_feedforward, pitch_gravity_comp;
// 来源a4d5d4a：static float now; 浮点替身不能精确覆盖UINT32_MAX附近的HAL时钟。
static uint32_t now;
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
#if 0 /* 来源a4d5d4a旧空重置替身；当前直接编译生产GimbalResetYawPID/GimbalResetPIDHistory。 */
static void GimbalResetYawPID(float max_out, uint8_t complete) {
    (void)complete; yaw_motor->motor_controller.angle_PID.MaxOut=max_out;
}
#endif
static void GimbalPitchGravityComp(void) {}
static void GimbalDebugLogControl(void) {}
static void SubGetMessage(void *sub, void *message) {
    if (sub==gimbal_sub) *(Cmd *)message=gimbal_cmd_send;
    else if (sub==gimbal_feed_sub) *(Feedback *)message=gimbal_feedback_data;
}
static void PubPushMessage(void *pub, void *message) { (void)pub; (void)message; }
// Isolate the manual branch; vision/key processing and non-gimbal I/O are not under test here.
static void VisionAutoAimSet(void) { assert(0); }
static uint8_t VisionFireRequest(uint8_t permitted, uint32_t tick) { (void)permitted; (void)tick; return 0; }
static void VisionSetIMUAltitude(float *q, float *gyro) { (void)q; (void)gyro; }
static void VisionSetFlag(int color, int mode, float speed) { (void)color; (void)mode; (void)speed; }
static void VisionSend(void) {}
// 来源a4d5d4a：static void near(float a, float b) { assert(fabsf(a-b)<0.0002f); }
static void near_at(float a, float b, unsigned line) {
    if(!(fabsf(a-b)<0.0002f))fprintf(stderr,"line %u: actual %.9g, expected %.9g\n",line,a,b);
    assert(fabsf(a-b)<0.0002f);
}
#define near(a,b) near_at((a),(b),__LINE__)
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

    // 实际配置改为2700后，只在2677~2723内放行，旧中心2600不得误报归中。
    assert(yaw_home_config.center_ecd==2700);
    const uint16_t home_positions[]={2676,2677,2723,2724,2600,2700};
    for(unsigned i=0;i<sizeof(home_positions)/sizeof(home_positions[0]);++i) {
        GimbalYawHome check={0};
        GimbalYawHomeUpdate(&check,&yaw_home_config,0,1,1,home_positions[i],10,0);
        GimbalYawHomeUpdate(&check,&yaw_home_config,500,1,1,home_positions[i],10,0);
        GimbalYawHomeUpdate(&check,&yaw_home_config,600,1,1,home_positions[i],10,0);
        assert((check.state==YAW_HOME_READY)==(i==1 || i==2 || i==5));
    }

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
    assert(shoot_cmd_send.friction_mode==FRICTION_ON&&!shoot_cmd_send.fire_authorized); // 未归中预转独立放行。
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
    // 来源d97d093旧值2620；仍验证配置中心+20格的容差内残差。
    yaw_motor->measure.ecd=GIMBAL_YAW_CENTER_ECD+20;
    imu.YawTotalAngle=1;
    imu.Gyro[2]=0.07f;
    now=50100; RobotCMDTask(); GimbalTask();
    now=50200; RobotCMDTask(); GimbalTask();
    assert(yaw_home.state==YAW_HOME_READY && gimbal_feedback_data.yaw_homed);
    assert(yaw_motor->stop_flag==MOTOR_ENALBED && pitch_motor->stop_flag==MOTOR_ENALBED);
    // 来源a4d5d4a旧替身断言MaxOut==yaw_normal_max_out；实际左下机械保持应使用归中配置。
    near(yaw_motor->motor_controller.angle_PID.MaxOut, GIMBAL_YAW_HOME_MAX_SPEED_REF);
    near(gimbal_cmd_send.yaw, -10);
    // 3719544旧断言：pid_ref == yaw_home.imu_zero_deg-10；左下现在执行机械中心。
    near(yaw_motor->motor_controller.pid_ref, yaw_motor->measure.total_angle-20*360.0f/8192.0f);
    assert(yaw_motor->angle_source==MOTOR_FEED);
    float zero=yaw_home.imu_zero_deg;

    // Production mode branches must pass through the joystick target, not home target 0.
    const gimbal_mode_e modes[]={GIMBAL_FREE_MODE,GIMBAL_GYRO_MODE,GIMBAL_VISION_MODE};
    gimbal_cmd_send.vision_control_valid=1; // 有效视觉保留原目标；无效视觉的新轮扫行为在下方单独验证。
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
    assert(shoot_cmd_send.friction_mode==FRICTION_ON); // 发射反馈异常不撤销在线轮的预转请求。
    test_shooter_online=1;
    test_age=100;now+=5;RobotCMDTask();assert(gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
    assert(shoot_cmd_send.shoot_mode==SHOOT_OFF && shoot_cmd_send.friction_mode==FRICTION_OFF); // 源过期仍硬停。
    test_link=0;now+=5;RobotCMDTask();assert(gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
    assert(shoot_cmd_send.friction_mode==FRICTION_OFF);
    // 用户约定：供电位只转发、速度限制未知不拦截，但热量仍必须有效。
    test_link=1;test_age=0;test_permission=0;now+=5;RobotCMDTask();
    assert(shoot_cmd_send.friction_mode==FRICTION_ON&&!shoot_cmd_send.fire_authorized);
    test_epoch=2;test_permission=BP_ENABLE|BP_FIRE_PERMIT;
    test_ref_valid=BP_REF_STATE|BP_REF_HEAT;test_shoot_ready=1;
    rc_data[TEMP].rc.switch_left=RC_SW_DOWN;rc_data[TEMP].rc.dial=-600;
    now+=5;RobotCMDTask();assert(shoot_cmd_send.fire_authorized&&shoot_cmd_send.fire_count==1);
    assert(shoot_cmd_send.load_mode==LOAD_BURSTFIRE && shoot_cmd_send.shoot_rate==7.0f);
    now+=5;RobotCMDTask();assert(shoot_cmd_send.fire_count==0&&heat_budget.estimated==10);
    test_ref_valid=BP_REF_STATE;now+=5;RobotCMDTask();assert(!shoot_cmd_send.fire_authorized&&shoot_cmd_send.shoot_mode==SHOOT_OFF);
    assert(shoot_cmd_send.friction_mode==FRICTION_ON); // 裁判热量失效只禁供弹。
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
    // 来源d97d093旧中心2600；左下机械保持不受IMU漂移影响，也不改变左中视觉零位。
    assert(GIMBAL_YAW_CENTER_ECD==2700);
    yaw_motor->measure.total_angle=360.0f+GIMBAL_YAW_CENTER_ECD*360.0f/8192.0f;
    yaw_motor->measure.ecd=GIMBAL_YAW_CENTER_ECD;
    gimbal_cmd_send.gimbal_mode=GIMBAL_MECHANICAL_MODE;
    imu.YawTotalAngle=123;now+=5;GimbalTask();
    float center=yaw_motor->motor_controller.pid_ref;
    imu.YawTotalAngle=-66;now+=5;GimbalTask();
    near(yaw_motor->motor_controller.pid_ref,center);
    near(yaw_home.imu_zero_deg,17);
    assert(yaw_motor->angle_source==MOTOR_FEED && yaw_motor->speed_source==OTHER_FEED);
    // 来源d97d093旧值2620：保持配置中心+20格的测试含义。
    yaw_motor->measure.ecd=GIMBAL_YAW_CENTER_ECD+20;yaw_motor->measure.total_angle+=20*360.0f/8192.0f;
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
    // 来源a4d5d4a旧断言：pid_ref==new_zero；无视觉现在从当前编码器位置接入轮扫。
    near(yaw_motor->motor_controller.pid_ref,yaw_motor->measure.total_angle);
    assert(critical_depth==0);
    // 来源a4d5d4a旧断言angle_source==OTHER_FEED；无视觉改为MOTOR_FEED。
    assert(yaw_motor->angle_source==MOTOR_FEED && yaw_motor->speed_source==OTHER_FEED);
    // CMD先取消事务/切中档，GimbalTask随后才看到新的INS代次，也不能沿用上电零位。
    yaw_home.imu_zero_deg=77;rezero_seen_id=0;rezero_home_id=0;
    ++test_ins_generation;imu.YawTotalAngle=0;
    now+=5;GimbalTask();near(yaw_home.imu_zero_deg,new_zero);
    // 来源a4d5d4a旧断言：pid_ref==new_zero；轮扫参考只由机械中心和经过时间确定。
    // 来源d97d093旧式：center+60*sinf(asinf((20*360/8192)/60)+2pi*.0005)。
    /* 9e40a48旧扫描幅度为实测全行程1194/-1180格；
     * T6：宏NSE_BIG_YAW_VISION_SCAN_ENABLE=1 时收敛至±GIMBAL_YAW_SCAN_CO_RANGE_DEG，
     * 宏0（默认）时使用完整实测行程1520~3894（约-51.86°~+52.47°）。 */
#if NSE_BIG_YAW_VISION_SCAN_ENABLE
    const float scan_left_deg=GIMBAL_YAW_SCAN_CO_RANGE_DEG,scan_right_deg=-GIMBAL_YAW_SCAN_CO_RANGE_DEG;
#else
    const float scan_left_deg=(float)GimbalYawEncoderDelta(GIMBAL_YAW_SCAN_LEFT_ECD,2700)*360.0f/8192.0f;
    const float scan_right_deg=(float)GimbalYawEncoderDelta(GIMBAL_YAW_SCAN_RIGHT_ECD,2700)*360.0f/8192.0f;
    assert(scan_left_deg>52.4f && scan_left_deg<52.6f);
    assert(scan_right_deg<-51.7f && scan_right_deg>-52.0f);
#endif
    // 来源63ec93d旧相位增量2pi*.001；周期减半后5ms为周期的.002。
    near(yaw_motor->motor_controller.pid_ref,center+scan_left_deg*sinf(asinf((20*360.0f/8192.0f)/scan_left_deg)+6.28318530718f*.002f));

#if 0 /* 来源d97d093完整轮扫回归：旧2600/±60°/10秒；当前2700/实测端点/5秒验证见下方。 */
    // 完整GimbalTask：从机械保持转中档，忽略冻结IMU零位及CMD残留的限位目标/前馈。
    yaw_motor->measure.ecd=2600;
    yaw_motor->measure.total_angle=360.0f+2600*360.0f/8192.0f;
    gimbal_cmd_send.gimbal_mode=GIMBAL_MECHANICAL_MODE;
    now+=5;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center);
    assert(yaw_motor->motor_controller.speed_PID.Kp==60);
    gimbal_cmd_send.gimbal_mode=GIMBAL_VISION_MODE;
    gimbal_cmd_send.yaw=-60;gimbal_cmd_send.yaw_speed_feedforward=12;
    gimbal_cmd_send.yaw_target_acceleration=100;gimbal_cmd_send.vision_control_valid=0;
    yaw_motor->motor_controller.angle_PID.Iout=123;
    yaw_motor->motor_controller.speed_PID.Iout=999;
    now+=5;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center);
    near(yaw_motor->motor_controller.angle_PID.Last_Measure,yaw_motor->measure.total_angle);
    near(yaw_motor->motor_controller.angle_PID.Iout,0);near(yaw_motor->motor_controller.speed_PID.Iout,0);
    near(yaw_motor->motor_controller.angle_PID.Kp,GIMBAL_YAW_POSITION_KP);
    near(yaw_motor->motor_controller.speed_PID.Kp,GIMBAL_YAW_SPEED_KP);
    near(yaw_motor->motor_controller.speed_PID.MaxOut,GIMBAL_YAW_TORQUE_LIMIT);
    near(yaw_speed_feedforward,0);near(yaw_model_feedforward,0);
    uint32_t scan_start=now;
    const uint32_t offsets[]={0,1250,2500,5000,7500,10000,30000,31234};
    const float positions[]={0,42.4264069f,60,0,-60,0,0,41.997752f};
    for(unsigned i=0;i<sizeof(offsets)/sizeof(offsets[0]);++i) {
        now=scan_start+offsets[i];imu.YawTotalAngle=720+(float)i*45;
        GimbalTask();
        // 末点用独立的double精度时间公式，其他点核对明确的四分之一周期。
        float expected=i==7 ? (float)(60*sin(6.283185307179586*(double)1234/10000)) : positions[i];
        near(yaw_motor->motor_controller.pid_ref,center+expected);
        assert(yaw_motor->angle_source==MOTOR_FEED && yaw_motor->speed_source==OTHER_FEED);
        assert(!yaw_motor->trace_context.vision_valid);
        near(yaw_home.imu_zero_deg,new_zero);
        near(yaw_speed_feedforward,0);near(yaw_model_feedforward,0);
    }
    // 相同经过时间，无论1ms、5ms还是不规则调度，轮扫参考一致且限制在机械±60内。
    yaw_motor->measure.ecd=2600;
    const uint32_t steps[]={1,5,37};
    for(unsigned i=0;i<3;++i) {
        near(GimbalYawScanStep(now,1),0);
        uint32_t elapsed=0;
        while(elapsed<1234) {
            uint32_t step=steps[i];if(step>1234-elapsed)step=1234-elapsed;
            elapsed+=step;now+=step;
            float value=GimbalYawScanStep(now,0);
            assert(fabsf(value)<=GIMBAL_YAW_SCAN_RANGE_DEG);
        }
        near(GimbalYawScanStep(now,0),(float)(60*sin(6.283185307179586*.1234)));
    }
    // 实际HAL整数时钟跨回绕；任务切出后重新进入从当前角度接入。
    gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;GimbalTask();
    assert(yaw_motor->stop_flag==MOTOR_STOP && pitch_motor->stop_flag==MOTOR_STOP);
    now=UINT32_MAX-999u;gimbal_cmd_send.gimbal_mode=GIMBAL_VISION_MODE;GimbalTask();
    now+=2500;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center+60);
    now+=5000;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center-60);
    now+=2500;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center);

    // 非零角度/越界/编码器回绕均走实际机械参考；首周期不回中心，之后默认朝正方向。
    const unsigned encoders[]={3000,2200,2600,8191,0,4000,1200};
    for(unsigned i=0;i<sizeof(encoders)/sizeof(encoders[0]);++i) {
        gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;now+=5;GimbalTask();
        yaw_motor->measure.ecd=encoders[i];
        yaw_motor->measure.total_angle=720.0f+(float)encoders[i]*360.0f/8192.0f;
        float delta=(float)GimbalYawEncoderDelta(encoders[i],2600)*360.0f/8192.0f;
        float mechanical_center=yaw_motor->measure.total_angle-delta;
        float clamped=fmaxf(-60,fminf(60,delta));
        gimbal_cmd_send.gimbal_mode=GIMBAL_VISION_MODE;now+=5;GimbalTask();
        near(yaw_motor->motor_controller.pid_ref,mechanical_center+clamped);
        float first=yaw_motor->motor_controller.pid_ref;
        now+=100;GimbalTask();
        if(delta<60)assert(yaw_motor->motor_controller.pid_ref>first);
        else assert(yaw_motor->motor_controller.pid_ref<first);
        near(yaw_motor->trace_context.angle_zero_deg,mechanical_center);
    }
    // 同一次8191->0多圈编码器跨界不能使机械中心跳360度。
    taskENTER_CRITICAL();
    yaw_motor->measure.ecd=8191;yaw_motor->measure.total_angle=8191*360.0f/8192.0f;
    GimbalSetYawMechanicalRef(10);float before_wrap=yaw_motor->motor_controller.pid_ref;
    yaw_motor->measure.ecd=0;yaw_motor->measure.total_angle=360;
    GimbalSetYawMechanicalRef(10);near(yaw_motor->motor_controller.pid_ref,before_wrap);
    taskEXIT_CRITICAL();
#endif

    // 来源63ec93d旧频率0.2Hz/周期5000ms；当前机械零位和端点不变，频率再翻倍为0.4Hz。
    assert(GIMBAL_YAW_SCAN_LEFT_ECD==3894 && GIMBAL_YAW_SCAN_RIGHT_ECD==1520);
    // 旧断言：assert(GIMBAL_YAW_SCAN_PERIOD_MS==5000);
    assert(GIMBAL_YAW_SCAN_PERIOD_MS==2500);
    near(GIMBAL_YAW_SCAN_RETURN_RATE_DEG_S, 60.0f);
    near(GIMBAL_YAW_SCAN_MAX_SPEED_REF, 3.5f);
    yaw_motor->measure.ecd=2700;
    yaw_motor->measure.total_angle=360.0f+2700*360.0f/8192.0f;
    gimbal_cmd_send.gimbal_mode=GIMBAL_MECHANICAL_MODE;
    now+=5;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center);
    assert(yaw_motor->motor_controller.speed_PID.Kp==60);
    gimbal_cmd_send.gimbal_mode=GIMBAL_VISION_MODE;
    gimbal_cmd_send.yaw=-60;gimbal_cmd_send.yaw_speed_feedforward=12;
    gimbal_cmd_send.yaw_target_acceleration=100;gimbal_cmd_send.vision_control_valid=0;
    yaw_motor->motor_controller.angle_PID.Iout=123;
    yaw_motor->motor_controller.speed_PID.Iout=999;
    now+=5;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center);
    near(yaw_motor->motor_controller.angle_PID.Last_Measure,yaw_motor->measure.total_angle);
    near(yaw_motor->motor_controller.angle_PID.Iout,0);near(yaw_motor->motor_controller.speed_PID.Iout,0);
    /* 9e40a48旧断言：assert(angle_PID.Kp==GIMBAL_YAW_POSITION_KP && speed_PID.Kp==GIMBAL_YAW_SPEED_KP && speed_PID.MaxOut==GIMBAL_YAW_TORQUE_LIMIT);
     * 现无目标扫描切保守机械参数5/60/5000；有效视觉目标另行验证恢复正常参数。 */
    near(yaw_motor->motor_controller.angle_PID.Kp,5.0f);
    near(yaw_motor->motor_controller.speed_PID.Kp,60.0f);
    near(yaw_motor->motor_controller.speed_PID.MaxOut,GIMBAL_YAW_HOME_DRIVE_LIMIT);
    near(yaw_motor->motor_controller.angle_PID.MaxOut,GIMBAL_YAW_SCAN_MAX_SPEED_REF);
    uint32_t scan_start=now;
    // 来源63ec93d旧offsets={0,625,1250,2500,3750,5000,15000,16234}，相位以5000ms计算。
    const uint32_t offsets[]={0,312,625,1250,1875,2500,15000,16234};
    for(unsigned i=0;i<sizeof(offsets)/sizeof(offsets[0]);++i) {
        now=scan_start+offsets[i];imu.YawTotalAngle=720+(float)i*45;
        GimbalTask();
        // 用double精度和实测端点独立核对轨迹，不复刻生产的整数相位累计。
        double sine=sin(6.283185307179586*(double)offsets[i]/2500);
        float expected=(float)((sine>=0 ? scan_left_deg : -scan_right_deg)*sine);
        near(yaw_motor->motor_controller.pid_ref,center+expected);
        assert(yaw_motor->angle_source==MOTOR_FEED && yaw_motor->speed_source==OTHER_FEED);
        assert(!yaw_motor->trace_context.vision_valid);
        near(yaw_home.imu_zero_deg,new_zero);
        near(yaw_speed_feedforward,0);near(yaw_model_feedforward,0);
    }
    // 不同任务间隔得到同一时刻目标，完整周期内不得超出实测左右端点。
    const uint32_t steps[]={1,5,37};
    for(unsigned i=0;i<3;++i) {
        near(GimbalYawScanStep(now,1),0);
        uint32_t elapsed=0;
        while(elapsed<1234) {
            uint32_t step=steps[i];if(step>1234-elapsed)step=1234-elapsed;
            elapsed+=step;now+=step;
            float value=GimbalYawScanStep(now,0);
            assert(value>=scan_right_deg && value<=scan_left_deg);
        }
        near(GimbalYawScanStep(now,0),(float)(scan_left_deg*sin(6.283185307179586*1234/2500)));
    }
    // 来源63ec93d旧四分之一周期1250ms；当前625ms，仍覆盖HAL整数时钟回绕。
    gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;GimbalTask();
    assert(yaw_motor->stop_flag==MOTOR_STOP && pitch_motor->stop_flag==MOTOR_STOP);
    now=UINT32_MAX-999u;gimbal_cmd_send.gimbal_mode=GIMBAL_VISION_MODE;GimbalTask();
    now+=625;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center+scan_left_deg);
    now+=625;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center);
    now+=625;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center+scan_right_deg);
    now+=625;GimbalTask();near(yaw_motor->motor_controller.pid_ref,center);

    // 边界两侧、非零角度、旧中心2600和编码器回绕：从当前角度接入，越界先按60deg/s平滑收回。
    const unsigned encoders[]={3000,2200,2600,2700,3893,3894,3895,1519,1520,1521,8191,0,4000,1200};
    for(unsigned i=0;i<sizeof(encoders)/sizeof(encoders[0]);++i) {
        gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;now+=5;GimbalTask();
        yaw_motor->measure.ecd=encoders[i];
        yaw_motor->measure.total_angle=720.0f+(float)encoders[i]*360.0f/8192.0f;
        float delta=(float)GimbalYawEncoderDelta(encoders[i],2700)*360.0f/8192.0f;
        float mechanical_center=yaw_motor->measure.total_angle-delta;
        gimbal_cmd_send.gimbal_mode=GIMBAL_VISION_MODE;now+=5;GimbalTask();
        near(yaw_motor->motor_controller.pid_ref,mechanical_center+delta);
        near(yaw_motor->trace_context.angle_zero_deg,mechanical_center);
        if(delta>scan_left_deg || delta<scan_right_deg) {
            float endpoint=delta>scan_left_deg?scan_left_deg:scan_right_deg;
            float direction=delta>scan_left_deg?-1.0f:1.0f;
            float previous=delta;
            unsigned guard=0;
            while(fabsf(previous-endpoint)>1e-4f && guard++<1000u) {
                now+=10;GimbalTask();
                float relative=yaw_motor->motor_controller.pid_ref-mechanical_center;
                assert((relative-previous)*direction>0.0f);
                float step=GIMBAL_YAW_SCAN_RETURN_RATE_DEG_S*0.010f;
                if(fabsf(previous-endpoint)>step+1e-3f)
                    near(relative,previous+direction*step);
                else
                    near(relative,endpoint);
                previous=relative;
            }
            near(previous,endpoint);
            now+=10;GimbalTask();
            float inward=yaw_motor->motor_controller.pid_ref-mechanical_center;
            assert(endpoint>0.0f?inward<endpoint:inward>endpoint);
            assert(inward>=scan_right_deg && inward<=scan_left_deg);
        } else {
            float first=yaw_motor->motor_controller.pid_ref;
            now+=5;GimbalTask(); // 端点1ms位移小于多圈float分辨率，5ms可明确分辨换向。
            if(delta<scan_left_deg)assert(yaw_motor->motor_controller.pid_ref>first);
            else assert(yaw_motor->motor_controller.pid_ref<first);
        }
    }
    // 同一次8191->0多圈编码器跨界不能使机械中心跳360度。
    taskENTER_CRITICAL();
    yaw_motor->measure.ecd=8191;yaw_motor->measure.total_angle=8191*360.0f/8192.0f;
    GimbalSetYawMechanicalRef(10);float before_wrap=yaw_motor->motor_controller.pid_ref;
    yaw_motor->measure.ecd=0;yaw_motor->measure.total_angle=360;
    GimbalSetYawMechanicalRef(10);near(yaw_motor->motor_controller.pid_ref,before_wrap);
    taskEXIT_CRITICAL();

    // Pitch独立4秒正弦：Roll抬枪为正，目标为-30~+10，从当前姿态接入。
    assert(GIMBAL_PITCH_SCAN_MIN_DEG==-30 && GIMBAL_PITCH_SCAN_MAX_DEG==10);
    assert(GIMBAL_PITCH_SCAN_PERIOD_MS==4000);
    pitch_angle_feed=-10;
    uint32_t pitch_start=UINT32_MAX-499u;
    near(GimbalPitchScanStep(pitch_start,1),-10);
    const uint32_t pitch_offsets[]={0,500,1000,2000,3000,4000,12000,13234};
    for(unsigned i=0;i<sizeof(pitch_offsets)/sizeof(pitch_offsets[0]);++i) {
        float target=GimbalPitchScanStep(pitch_start+pitch_offsets[i],0);
        float expected=(float)(-10+20*sin(6.283185307179586*(double)pitch_offsets[i]/4000));
        near(target,expected);
        assert(target>=-30 && target<=10);
    }
    const float pitch_entries[]={-40,-30,-10,0,10,20};
    for(unsigned i=0;i<sizeof(pitch_entries)/sizeof(pitch_entries[0]);++i) {
        pitch_angle_feed=pitch_entries[i];
        near(GimbalPitchScanStep(now,1),fmaxf(-30,fminf(10,pitch_entries[i])));
    }
    const uint32_t pitch_steps[]={1,7,37};
    for(unsigned i=0;i<3;++i) {
        pitch_angle_feed=-10;near(GimbalPitchScanStep(now,1),-10);
        for(unsigned ms=1;ms<=8000;ms+=pitch_steps[i]) {
            float target=GimbalPitchScanStep(now+ms,0);
            near(target,(float)(-10+20*sin(6.283185307179586*(double)ms/4000)));
            assert(target>=-30 && target<=10);
        }
    }
    // 实际任务必须消费Pitch扫描目标，而不是CMD中残留的29°保持目标。
    gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;imu.Roll=-10;now+=5;GimbalTask();
    gimbal_cmd_send.gimbal_mode=GIMBAL_VISION_MODE;gimbal_cmd_send.vision_control_valid=0;
    gimbal_cmd_send.pitch=29;now+=5;GimbalTask();
    near(pitch_motor->motor_controller.pid_ref,-10);
    uint32_t both_start=now;
    float pitch_peak=-10,pitch_valley=-10,previous_pitch=-10;
    for(unsigned ms=1;ms<=8000;++ms) {
        now=both_start+ms;imu.Roll=previous_pitch;GimbalTask();
        float applied=pitch_motor->motor_controller.pid_ref;
        assert(fabsf(applied-previous_pitch)<=.0601f); // 原60deg/s轨迹约束未修改。
        assert(applied>=GIMBAL_PITCH_ABS_MIN_ANGLE && applied<=GIMBAL_PITCH_ABS_MAX_ANGLE);
        if(applied>pitch_peak)pitch_peak=applied;
        if(applied<pitch_valley)pitch_valley=applied;
        assert(!pitch_motor->trace_context.vision_valid);
        assert(pitch_motor->angle_source==OTHER_FEED && pitch_motor->speed_source==OTHER_FEED);
        previous_pitch=applied;
    }
    assert(pitch_peak>9 && pitch_valley<-29);

    // 轮扫->有效视觉首周期锁当时IMU、清前馈与实际PID积分；下一周期完全恢复旧视觉计算。
    // 来源d97d093旧值2600；当前使用配置机械中心。
    yaw_motor->measure.ecd=GIMBAL_YAW_CENTER_ECD;yaw_motor->measure.total_angle=GIMBAL_YAW_CENTER_ECD*360.0f/8192.0f;
    imu.YawTotalAngle=23;imu.Gyro[2]=.2f;yaw_home.imu_zero_deg=17;
    gimbal_yaw_voltage_ff_k=VISION_YAW_VOLTAGE_FF_K;gimbal_yaw_acc_ff_k=VISION_YAW_ACC_FF_K;
    gimbal_cmd_send.vision_control_valid=1;gimbal_cmd_send.yaw=9;
    gimbal_cmd_send.yaw_speed_feedforward=1;gimbal_cmd_send.yaw_target_acceleration=2;
    gimbal_cmd_send.vision_rx_tick_ms=now;
    gimbal_cmd_send.pitch=7;gimbal_cmd_send.pitch_target_acceleration=3;
    NSEPositionTrajectory expected_pitch=pitch_trajectory;
    float expected_pitch_ref=NSEPositionStep(&expected_pitch,7,imu.Roll,now+1,1,
        GIMBAL_PITCH_TRAJECTORY_SPEED_DEG_S,GIMBAL_PITCH_TRAJECTORY_ACCEL_DEG_S2);
    float expected_pitch_acceleration=(expected_pitch.velocity-pitch_trajectory.velocity)*17.45329252f;
    yaw_motor->motor_controller.angle_PID.Iout=123;yaw_motor->motor_controller.speed_PID.Iout=999;
    now+=1;GimbalTask();
    near(pitch_motor->motor_controller.pid_ref,expected_pitch_ref);
    assert(pitch_motor->trace_context.vision_valid);
#if GIMBAL_PITCH_FF_ENABLE
    near(pitch_motor->trace_context.target_acceleration,expected_pitch_acceleration);
    assert(pitch_motor->trace_context.local_trajectory_valid);
#else
    near(pitch_motor->trace_context.target_acceleration,3);
    assert(!pitch_motor->trace_context.local_trajectory_valid);
#endif
    near(yaw_motor->motor_controller.pid_ref,23);
    near(yaw_speed_feedforward,0);near(yaw_velocity_voltage_feedforward,0);
    near(yaw_acceleration_feedforward,0);near(yaw_friction_feedforward,0);near(yaw_model_feedforward,0);
    near(yaw_motor->motor_controller.angle_PID.Iout,0);near(yaw_motor->motor_controller.speed_PID.Iout,0);
    near(yaw_motor->motor_controller.angle_PID.Last_Measure,23);
    assert(yaw_motor->angle_source==OTHER_FEED && yaw_motor->speed_source==OTHER_FEED);
    assert(yaw_motor->trace_context.vision_valid);
    near(yaw_motor->trace_context.target_acceleration,0);near(yaw_home.imu_zero_deg,17);
    // 持续有效期间不重复清积分，IMU扰动不拖动目标，保持原自稳与前馈。
    yaw_motor->motor_controller.speed_PID.Iout=321;imu.YawTotalAngle=24;
    now+=1;GimbalTask();near(yaw_motor->motor_controller.pid_ref,26);
    near(yaw_speed_feedforward,1);near(yaw_acceleration_feedforward,2*185);
    near(yaw_velocity_voltage_feedforward,950);near(yaw_model_feedforward,950+370+330);
    near(yaw_motor->motor_controller.speed_PID.Iout,321);
    near(yaw_motor->trace_context.target_acceleration,2);
    assert(yaw_motor->trace_context.vision_rx_tick_ms==gimbal_cmd_send.vision_rx_tick_ms);
    // 丢失时重新从当前编码器接入；离线恢复和切上档/停机后不得沿用旧相位。
    yaw_motor->measure.ecd=3000;yaw_motor->measure.total_angle=3000*360.0f/8192.0f;
    gimbal_cmd_send.vision_control_valid=0;now+=5;GimbalTask();
    near(yaw_motor->motor_controller.pid_ref,yaw_motor->measure.total_angle);
    near(yaw_speed_feedforward,0);near(yaw_model_feedforward,0);
    online=0;now+=5;GimbalTask();assert(yaw_motor->stop_flag==MOTOR_STOP);
    online=1;now+=5;GimbalTask();near(yaw_motor->motor_controller.pid_ref,yaw_motor->measure.total_angle);
    gimbal_cmd_send.gimbal_mode=GIMBAL_REZERO_MODE;
    gimbal_cmd_send.reset_id=99;gimbal_cmd_send.reset_phase=RZ_SMALL;
    now+=5;GimbalTask(); // 实际上档会重新归中，未完成时不启动轮扫。
    gimbal_cmd_send.gimbal_mode=GIMBAL_VISION_MODE;
    now+=5;GimbalTask(); // 取消上档恢复原归中状态，从当前机械位置重新接入。
    near(yaw_motor->motor_controller.pid_ref,yaw_motor->measure.total_angle);
    // 底座角速度前馈：扫描和机械保持注入±π、超限与NAN；仅抵消牵连速度，不加模型前馈。
    const float base_wz_inputs[]={3.14159f,-3.14159f,100.0f,NAN};
    const float base_wz_expected[]={3.14159f,-3.14159f,GIMBAL_BASE_WZ_FF_MAX_RAD_S,0.0f};
    for(unsigned i=0;i<4;++i) {
        gimbal_cmd_send.gimbal_mode=GIMBAL_VISION_MODE;
        gimbal_cmd_send.vision_control_valid=0;
        gimbal_cmd_send.chassis_rotate_wz=base_wz_inputs[i];
        now+=5;GimbalTask();
        near(yaw_speed_feedforward,base_wz_expected[i]);
        near(yaw_model_feedforward,0);
        gimbal_cmd_send.gimbal_mode=GIMBAL_MECHANICAL_MODE;
        now+=5;GimbalTask();
        near(yaw_speed_feedforward,base_wz_expected[i]);
        near(yaw_model_feedforward,0);
    }
    // Rezero模式即使有注入也不前馈。
    gimbal_cmd_recv.gimbal_mode=GIMBAL_REZERO_MODE;
    gimbal_cmd_recv.chassis_rotate_wz=3.14159f;
    GimbalSetYawMechanicalRef(0);
    near(yaw_speed_feedforward,0);near(yaw_model_feedforward,0);
    // 扫描→有效视觉接管首周期前馈归零，并恢复正常视觉PID参数。
    gimbal_cmd_send.gimbal_mode=GIMBAL_VISION_MODE;
    gimbal_cmd_send.vision_control_valid=0;
    gimbal_cmd_send.chassis_rotate_wz=3.14159f;
    now+=5;GimbalTask();
    near(yaw_speed_feedforward,3.14159f);
    gimbal_cmd_send.vision_control_valid=1;
    gimbal_cmd_send.yaw_speed_feedforward=0;
    gimbal_cmd_send.yaw_target_acceleration=0;
    now+=5;GimbalTask();
    near(yaw_speed_feedforward,0);near(yaw_model_feedforward,0);
    near(yaw_motor->motor_controller.angle_PID.Kp,GIMBAL_YAW_POSITION_KP);
    near(yaw_motor->motor_controller.speed_PID.Kp,GIMBAL_YAW_SPEED_KP);
    near(yaw_motor->motor_controller.speed_PID.MaxOut,GIMBAL_YAW_TORQUE_LIMIT);
    gimbal_cmd_send.gimbal_mode=GIMBAL_ZERO_FORCE;now+=5;GimbalTask();
    assert(yaw_motor->stop_flag==MOTOR_STOP && critical_depth==0);
    near(yaw_model_feedforward,0);
    puts("PASS: full RobotCMDTask preserves manual yaw through homing, remote mode recovery, no timeout, immediate home handoff, three modes, frozen IMU reference, stop/recovery, CAN source-age gate, referee/fallback policy and same-frame feedforwards");
    return 0;
}
'''
common = ROOT.parent / "common/board_link"
# 来源a4d5d4a仅用简化PID替身；现在编译生产PID及重置函数，覆盖接管积分清理。
controller_header = re.sub(r"^#include[^\n]*", "", (ROOT / "modules/algorithm/controller.h").read_text(encoding="utf-8"), flags=re.M)
controller_source = re.sub(r"^#include[^\n]*", "", (ROOT / "modules/algorithm/controller.c").read_text(encoding="utf-8"), flags=re.M)
parts = ['#define GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE 0\n#define GIMBAL_PITCH_PID_TEST_ENABLE 0\n#define GIMBAL_PITCH_IDENTIFY_ENABLE 0',
         '#include "board_protocol.h"', '#include "stability_control.h"', 'NSEHealthSnapshot nse_health;', '#include "nse_board_config.h"', f'#include "{(ROOT / "application/gimbal/gimbal.h").as_posix()}"',
         constants, enums, '#include <string.h>\n#include <stdlib.h>', controller_header,
         'static float DWT_GetDeltaT(uint32_t *counter) { *counter+=1000;return .001f; }',
         controller_source, stubs, home_config,
         function(gimbal, "GimbalResetPIDHistory"), function(gimbal, "GimbalResetYawPID"),
         function(cmd, "LimitFloat"), function(cmd, "RCChannelToAngle"),
         function(cmd, "RemoteControlSet"), function(cmd, "GimbalLimitCommand"),
         function(cmd, "AdaptRemote"), function(cmd, "FrictionRunAllowed"), function(cmd, "RobotCMDTask"),
         function(gimbal, "GimbalSetPitchReference"), function(gimbal, "GimbalSetYawRelativeRef"),
         function(gimbal, "GimbalSetYawMechanicalRef"),
         function(gimbal, "GimbalYawScanStep"), function(gimbal, "GimbalPitchScanStep"),
         function(gimbal, "GimbalSetYawIMUTakeoverRef"),
         function(gimbal, "GimbalUpdateYawHome"), function(gimbal, "GimbalTask"), tests]
for scan_enable in (0, 1):
    marker = "/* 宏态 NSE_BIG_YAW_VISION_SCAN_ENABLE=%d 回归完成 */" % scan_enable
    with tempfile.TemporaryDirectory(prefix="gimbal_handoff_") as directory:
        cfile = Path(directory) / "test.c"
        exe = Path(directory) / "test.exe"
        cfile.write_text("\n".join(parts) + "\n" + marker, encoding="utf-8")
        # RemoteControlSet has existing empty TODO branches for the magazine servo.
        subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-empty-body",
                        "-DNSE_BIG_YAW_VISION_SCAN_ENABLE=%d" % scan_enable,
                        "-I" + str(common), str(cfile), str(common / "board_protocol.c"),
                        "-lm", "-o", str(exe)], check=True)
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
