"""真实下板 RobotCMDTask -> GimbalTask -> LKMotorControl 大Yaw自瞄协同与360°扫描回归测试。

覆盖：
1. 自瞄有目标且 |small_yaw| <= 25°（含边界 ±25.00°）：不跟随，维持 IMU ANGLE_LOOP 保持；
2. 超过 +25° / -25°：启动柔和跟随，切 SPEED_LOOP (OTHER_FEED)，速度方向正确且位于 [0.40, 0.90] rad/s；
3. 迟滞居中回拉：超过 ±25° 触发后，降回 +15°/+8.1° 仍持续跟随，直至 <= ±8° 退出并切回 ANGLE_LOOP；
4. 跟随中目标跨零跳变（+30° -> -30°）：速度反号且清积分；
5. 无目标 300ms 防抖与 HAL_GetTick 32 位回绕后启动 360° 扫描（1 圈/2s = π rad/s）；
6. 扫描中突然锁定目标：<=25° 立即停扫保持，>25° 立即转入跟随；
7. 左中 + 右上/右中/右下三档均支持协同；切手动/急停/断链/未归中/Rezero 立即撤销协同。
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOWER = ROOT / "NSE-AI-Roboat"
COMMON = ROOT / "common/board_link"


def read_active(path):
    text = (LOWER / path).read_text(encoding="utf-8")
    return text.split("/* 稳定性改造前完整实现")[0].split("/* =============================================================================")[0]


def no_includes(text):
    return re.sub(r"^#include[^\n]*", "", text, flags=re.M)


def function(text, name):
    return re.search(r"^(?:static )?(?:void|float|uint8_t) " + name +
                     r"\([^\n]*\).*?^\}", text, re.M | re.S).group(0)


cmd_src = read_active("application/cmd/robot_cmd.c")
gimbal_src = read_active("application/gimbal/gimbal.c")
driver_src = read_active("modules/motor/LKmotor/LK9025.c")
definitions = read_active("application/robot_def.h")
# 保留 bb4dc53 的 #if 0 对照时，只提取当前 #else 生效定义，避免重定义。
definitions = re.sub(r"#if 0 /\* bb4dc53 \*/.*?#else(.*?)#endif", r"\1",
                     definitions, flags=re.S)
remote_hdr = (LOWER / "modules/remote/remote_control.h").read_text(encoding="utf-8")

macros = "\n".join(line for line in definitions.splitlines()
                   if re.match(r"#define (?:YAW_|GYRO2GIMBAL_)", line))
switches = "\n".join(line for line in remote_hdr.splitlines()
                     if re.match(r"#define (?:RC_SW_|switch_is_)", line))
enums = "\n".join(re.search(r"typedef enum\s*\{[^}]*\}\s*" + name + r";", definitions).group(0)
                  for name in ("gimbal_mode_e", "chassis_mode_e"))
lk_config = re.search(r"Motor_Init_Config_s lk_yaw_config = (\{.*?\.motor_type = LK9025,\s*\});",
                      gimbal_src, re.S).group(1)

header_stubs = r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board_protocol.h"
#include "nse_board_config.h"
#include "stability_control.h"
#include "rezero_control.h"
#include "chassis_kinematics.h"
#include "chassis_jscope.h"
#include "rtt_monitor_config.h"

NSEHealthSnapshot nse_health;

#define TEMP 0
#define NAVIGATION_TEMP 0
#define NAVIGATION_STATUS_OK 1

typedef struct { void *can_handle; uint32_t tx_id; } CAN_Init_Config_s;
typedef struct { uint8_t tx_buff[8]; } CANInstance;
typedef struct { int online; } DaemonInstance;
typedef struct { float YawTotalAngle, Gyro[3]; } attitude_t;
typedef struct { int unused; } Publisher_t;
typedef struct { int unused; } Subscriber_t;

typedef struct {
    struct {
        int16_t rocker_l_, rocker_l1, rocker_r_, rocker_r1, dial;
        uint8_t switch_left, switch_right;
    } rc;
} RC_ctrl_t;

typedef struct { float vx, vy, vz; } Navigation_Ctrl_s;
typedef struct {
    uint8_t valid, robot_id, output_flags;
    uint16_t heat, heat_limit, cooling, bullet_speed_cms, heat_seq;
} RefereeBoardStatus;
typedef enum {
    INS_REZERO_IDLE = 0, INS_REZERO_SAMPLING, INS_REZERO_PREPARED, INS_REZERO_DONE, INS_REZERO_FAILED
} INSRezeroState;

static uint32_t tick;
static int hcan1;
static uint32_t test_primask;
static inline uint32_t __get_PRIMASK(void) { return test_primask; }
static inline void __disable_irq(void) { test_primask = 1; }
static inline void __set_PRIMASK(uint32_t mask) { test_primask = mask; }
static float DWT_GetDeltaT(uint32_t *p) { *p += 1000; return 0.001f; }
static uint32_t HAL_GetTick(void) { return tick; }
static int INS_IsValid(void) { return 1; }
static int DaemonIsOnline(DaemonInstance *d) { return d && d->online; }
static int CANBusReady(void *handle) { (void)handle; return 1; }
static int INSRezeroTakeFailure(uint32_t id) { (void)id; return 0; }
static INSRezeroState INSRezeroGetState(uint32_t id) { (void)id; return INS_REZERO_IDLE; }
static void INSRezeroRequest(uint32_t id) { (void)id; }
static void INSRezeroCommit(uint32_t id) { (void)id; }
static void INSRezeroCancel(uint32_t id) { (void)id; }
static void NavigationSetRefereeSimulationActive(uint8_t active, uint32_t now_ms) { (void)active; (void)now_ms; }
void ChassisJScopeUpdateCommand(const ChassisJScopeCommand_s *command) { (void)command; }
#define CANTransmit(a, b) ((void)(a), (void)(b))
#define JScopeSend4(a, b, c, d) ((void)(a), (void)(b), (void)(c), (void)(d))
#if RTT_MONITOR_MODE == RTT_MONITOR_YAW
static uint64_t DWT_GetTimeline_us(void) { return (uint64_t)tick * 1000ULL; }
static unsigned JScopeSendSample(uint32_t ts, const float signals[11]) { (void)ts; (void)signals; return 48; }
#endif
'''

messages = r'''
typedef struct {
    chassis_mode_e chassis_mode;
    float vx, vy, wz, follow_wz_feedforward, offset_angle;
    int chassis_speed_buff;
    uint8_t gimbal_yaw_follow_ready;
    float gimbal_wz_deg_s;
} Chassis_Ctrl_Cmd_s;

typedef struct {
    gimbal_mode_e gimbal_mode;
    float yaw_speed_cmd, pitch;
    uint8_t chassis_follow_active;
    uint32_t reset_id;
    uint8_t reset_phase;
    float vision_yaw_speed_rad_s;
    uint8_t vision_yaw_assist_active;
} Gimbal_Ctrl_Cmd_s;

typedef struct {
    attitude_t gimbal_imu_data;
    float yaw_motor_single_round_angle, yaw_encoder_relative_angle, yaw_imu_control_angle;
    int32_t yaw_encoder_error_count;
    uint16_t yaw_encoder_ecd;
    uint8_t yaw_follow_ready;
    float yaw_speed_rad_s;
    uint8_t yaw_feedback_online;
    uint32_t rezero_home_id;
    uint8_t rezero_fault;
} Gimbal_Upload_Data_s;
'''

glue_stubs = r'''
static RC_ctrl_t rc_snapshot[2], *rc_data = rc_snapshot, receiver;
static Navigation_Ctrl_s navigation[1], *navigation_data = navigation;
static Chassis_Ctrl_Cmd_s chassis_cmd_send;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
static Gimbal_Upload_Data_s gimbal_fetch_data;
static int chassis_fetch_data;
static Publisher_t pub_chassis_cmd, pub_gimbal_cmd;
static Subscriber_t sub_chassis_feed, sub_gimbal_feed;
static Publisher_t *chassis_cmd_pub = &pub_chassis_cmd, *gimbal_cmd_pub = &pub_gimbal_cmd;
static Subscriber_t *chassis_feed_sub = &sub_chassis_feed, *gimbal_feed_sub = &sub_gimbal_feed;
static BPLowerArm arm;
static BPLocalArm local_arm;
static BPUpperArm upper_arm;
static NSERezeroLower rezero;
static BPUpper peer = { .boot = 22 };
static BPLower sent;
static uint8_t rc_online = 1, link_online = 1, nav_online = 1;
static uint8_t upper_homed = 1, upper_motors_online = 1;
static uint8_t upper_vision_target = 0;
static int16_t upper_small_yaw_cdeg = 0;
static uint16_t remote_seq;
static RefereeBoardStatus referee = { .valid = BP_REF_STATE | BP_REF_HEAT, .heat_limit = 100 };

static Gimbal_Ctrl_Cmd_s bus_gimbal_cmd;
static Gimbal_Upload_Data_s bus_gimbal_feed;
static unsigned lk_stop_calls;

static void BoardLinkPoll(void) {}
static int BoardLinkUpper(BPUpper *out, uint32_t *age) {
    *age = link_online ? 0u : BP_LINK_TIMEOUT_MS;
    if (link_online) {
        peer.status = (upper_motors_online ? BP_U_HEALTHY : 0u) | (upper_homed ? BP_U_HOMED : 0u);
        if (upper_arm.safe_seen) peer.status |= BP_U_SAFE_SEEN;
        if (upper_arm.enabled) peer.status |= BP_U_ENABLED;
        if (upper_arm.enabled && peer.mode == BP_MODE_VISION && upper_homed && upper_vision_target)
            peer.status |= BP_U_VISION_TARGET;
        peer.small_yaw_cdeg = upper_small_yaw_cdeg;
        *out = peer;
    }
    return link_online;
}
static int RemoteControlSnapshot(RC_ctrl_t *out, uint16_t *seq, uint16_t *age) {
    *out = receiver; *seq = ++remote_seq; *age = rc_online ? 0u : 100u; return rc_online;
}
static void RefereeGetBoardStatus(RefereeBoardStatus *out) { *out = referee; }
static int NavigationUSARTGetCommand(Navigation_Ctrl_s *out) {
    *out = navigation_data[0]; return nav_online;
}
static void BoardLinkSendLower(BPLower *out) {
    sent = *out; sent.boot = 11u;
    int enabled = BPUpperArmStep(&upper_arm, &sent, link_online, 0u, upper_motors_online);
    peer.status = (upper_motors_online ? BP_U_HEALTHY : 0u) | (upper_homed ? BP_U_HOMED : 0u);
    if (upper_arm.safe_seen) peer.status |= BP_U_SAFE_SEEN;
    if (enabled) peer.status |= BP_U_ENABLED;
    if (enabled && sent.mode == BP_MODE_VISION && upper_homed && upper_vision_target)
        peer.status |= BP_U_VISION_TARGET;
    peer.mode = enabled ? sent.mode : BP_MODE_STOP;
    peer.small_yaw_cdeg = upper_small_yaw_cdeg;
    peer.ack_arm_epoch = upper_arm.epoch;
}
static void SubGetMessage(Subscriber_t *sub, void *out) {
    if (sub == gimbal_feed_sub) memcpy(out, &bus_gimbal_feed, sizeof(bus_gimbal_feed));
    else if (sub == gimbal_sub) memcpy(out, &bus_gimbal_cmd, sizeof(bus_gimbal_cmd));
}
static void PubPushMessage(Publisher_t *pub, void *msg) {
    if (pub == gimbal_cmd_pub) memcpy(&bus_gimbal_cmd, msg, sizeof(bus_gimbal_cmd));
    else if (pub == gimbal_pub) memcpy(&bus_gimbal_feed, msg, sizeof(bus_gimbal_feed));
}
'''

test_main = r'''
static CANInstance motor_can;
static DaemonInstance daemon = { 1 };
static attitude_t imu;

static void near(float a, float b) { assert(fabsf(a - b) < 0.005f); }

static void step(uint32_t dt_ms) {
    tick += dt_ms;
    motor.feedback_sequence++;
    RobotCMDTask();
    GimbalTask();
    LKMotorControl();
}

static void init_system(void) {
    gimba_IMU_data = &imu;
    yaw_motor = &motor;
    gimbal_pub = (Publisher_t *)10;
    gimbal_sub = (Subscriber_t *)11;
    Motor_Init_Config_s cfg = CONFIG;
    PIDInit(&motor.angle_PID, &cfg.controller_param_init_config.angle_PID);
    PIDInit(&motor.speed_PID, &cfg.controller_param_init_config.speed_PID);
    motor.motor_settings = cfg.controller_setting_init_config;
    motor.other_angle_feedback_ptr = &yaw_imu_control_angle;
    motor.other_speed_feedback_ptr = &imu.Gyro[2];
    motor.motor_can_ins = &motor_can;
    motor.daemon = &daemon;
    motor.feedback_received = 1U;
    LKMotorSetOutputLimit(&motor, LK_YAW_STARTUP_OUTPUT_LIMIT);
    motor.measure.ecd = YAW_CHASSIS_ALIGN_ECD;
    motor.measure.total_angle = (float)YAW_CHASSIS_ALIGN_ECD * YAW_ENCODER_DEG_PER_COUNT;
    yaw_last_feedback_ecd = YAW_CHASSIS_ALIGN_ECD;
    yaw_home_state = YAW_HOME_DONE;
    yaw_feedback_stable = 1U;
    yaw_feedback_sample_seen = 1U;
    yaw_follow_ready = 1U;
    yaw_was_online = 1U;
    bus_gimbal_feed.yaw_follow_ready = 1U;
    bus_gimbal_feed.yaw_feedback_online = 1U;

    /* 中立上电使能两板（左中 + 右上）。 */
    receiver.rc.switch_left = RC_SW_MID;
    receiver.rc.switch_right = RC_SW_UP;
    for (unsigned i = 0; i < 65; ++i)
        step(5);
    assert(local_arm.enabled && arm.phase == 2 && upper_arm.enabled);
}

int main(void) {
    init_system();

    /* 1. 有目标且 |small_yaw| <= 25°（含边界 ±25.00°）：不跟随，大Yaw维持 ANGLE_LOOP 锁住 IMU。 */
    upper_vision_target = 1;
    imu.YawTotalAngle = 42.0f;
    imu.Gyro[2] = 0.0f;
    const int16_t deadband_angles[] = { 0, 1000, -1000, 2500, -2500 };
    for (unsigned i = 0; i < 5; ++i) {
        upper_small_yaw_cdeg = deadband_angles[i];
        step(5);
        assert(gimbal_cmd_send.gimbal_mode == GIMBAL_GYRO_MODE);
        assert(gimbal_cmd_send.chassis_follow_active == 0U);
        assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
        near(gimbal_cmd_send.vision_yaw_speed_rad_s, 0.0f);
        assert(motor.motor_settings.outer_loop_type == ANGLE_LOOP);
        assert(yaw_vision_assist_mode_debug == YAW_VISION_ASSIST_OFF);
    }

    /* 2. 超过 +25°（+26°、+40°）：启动柔和跟随，切 SPEED_LOOP (OTHER_FEED)，速度在 [0.40, 0.90] rad/s。 */
    upper_small_yaw_cdeg = 2600;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, 26.0f * YAW_VISION_FOLLOW_KP * YAW_VISION_FOLLOW_DIR);
    assert(motor.motor_settings.outer_loop_type == SPEED_LOOP);
    assert(motor.motor_settings.speed_feedback_source == OTHER_FEED);
    near(motor.pid_ref, 26.0f * YAW_VISION_FOLLOW_KP * YAW_VISION_FOLLOW_DIR);
    assert(motor.output_current > 0.0f);
    assert(yaw_vision_assist_mode_debug == YAW_VISION_ASSIST_FOLLOW);

    upper_small_yaw_cdeg = 4000;
    step(5);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, YAW_VISION_FOLLOW_MAX_SPEED_RAD_S * YAW_VISION_FOLLOW_DIR);
    near(motor.pid_ref, YAW_VISION_FOLLOW_MAX_SPEED_RAD_S * YAW_VISION_FOLLOW_DIR);

    /* 3. 迟滞居中回拉：+15° / +8.1° 持续跟随并逐步减速至最小速度，<= +8° 才退出并切回 ANGLE_LOOP。 */
    upper_small_yaw_cdeg = 1500;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, 15.0f * YAW_VISION_FOLLOW_KP * YAW_VISION_FOLLOW_DIR);

    upper_small_yaw_cdeg = 810; /* 8.1° > 8.0°：按最小速度继续回拉 */
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, YAW_VISION_FOLLOW_MIN_SPEED_RAD_S * YAW_VISION_FOLLOW_DIR);

    imu.YawTotalAngle = 77.5f;
    unsigned stops_before = lk_stop_calls;
    upper_small_yaw_cdeg = 800; /* 8.0° <= 8.0°：退出跟随、清积分并锁住 77.5° */
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
    assert(lk_stop_calls > stops_before);
    assert(motor.motor_settings.outer_loop_type == ANGLE_LOOP);
    near(motor.pid_ref, 77.5f);

    /* 退出后在 +24° 内不得重新触发跟随。 */
    upper_small_yaw_cdeg = 2400;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
    assert(motor.motor_settings.outer_loop_type == ANGLE_LOOP);

    /* 4. 负向触发（-30°）与跨零跳变（-30° -> +30°）清积分。 */
    upper_small_yaw_cdeg = -3000;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, -30.0f * YAW_VISION_FOLLOW_KP * YAW_VISION_FOLLOW_DIR);
    assert(motor.output_current < 0.0f);

    stops_before = lk_stop_calls;
    upper_small_yaw_cdeg = 3000;
    step(5);
    assert(lk_stop_calls > stops_before);
    assert(gimbal_cmd_send.vision_yaw_speed_rad_s > 0.0f);
    assert(motor.output_current > 0.0f);

    /* 5. 无目标防抖（300ms）与 360° 扫描（π rad/s），含 HAL_GetTick 32位回绕。 */
    upper_vision_target = 0;
    tick = UINT32_MAX - 100u; /* 下一步将跨过 UINT32_MAX */
    step(5); /* 起点 tick = UINT32_MAX - 95 */
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
    assert(motor.motor_settings.outer_loop_type == ANGLE_LOOP);

    /* 经过 295ms（跨回绕），仍在防抖期，不启动扫描。 */
    step(295);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
    assert(motor.motor_settings.outer_loop_type == ANGLE_LOOP);

    /* 再过 5ms（累计 300ms），启动 1 圈/2s = π rad/s 扫描。 */
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_SCAN);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, YAW_VISION_SCAN_SPEED_RAD_S * YAW_VISION_SCAN_DIR);
    assert(motor.motor_settings.outer_loop_type == SPEED_LOOP);
    assert(motor.motor_settings.speed_feedback_source == OTHER_FEED);
    near(motor.pid_ref, YAW_VISION_SCAN_SPEED_RAD_S * YAW_VISION_SCAN_DIR);
    assert(yaw_vision_assist_mode_debug == YAW_VISION_ASSIST_SCAN);

    /* 6. 扫描中突然发现目标：|small_yaw| <= 25° 立即停扫清积分并锁住当前 IMU 角度。 */
    imu.YawTotalAngle = 215.0f;
    stops_before = lk_stop_calls;
    upper_vision_target = 1;
    upper_small_yaw_cdeg = 800; /* +8° */
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
    assert(lk_stop_calls > stops_before);
    assert(motor.motor_settings.outer_loop_type == ANGLE_LOOP);
    near(motor.pid_ref, 215.0f);

    /* 再次进入扫描后突然发现目标且 |small_yaw| > 25°：直接转入跟随。 */
    upper_vision_target = 0;
    step(5);
    step(300);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_SCAN);
    upper_vision_target = 1;
    upper_small_yaw_cdeg = -3200;
    stops_before = lk_stop_calls;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW);
    assert(lk_stop_calls > stops_before);
    assert(motor.motor_settings.outer_loop_type == SPEED_LOOP);
    near(motor.pid_ref, -YAW_VISION_FOLLOW_MAX_SPEED_RAD_S * YAW_VISION_FOLLOW_DIR);

    /* 7. 左中 + 右上/右中/右下三档均支持协同；切左下手动、未归中、断链、急停立即撤销。 */
    const uint8_t rights[3] = { RC_SW_UP, RC_SW_MID, RC_SW_DOWN };
    for (unsigned r = 0; r < 3; ++r) {
        receiver.rc.switch_left = RC_SW_MID;
        receiver.rc.switch_right = rights[r];
        upper_vision_target = 1;
        upper_small_yaw_cdeg = 3000;
        step(5);
        assert(gimbal_cmd_send.gimbal_mode == GIMBAL_GYRO_MODE);
        assert(gimbal_cmd_send.chassis_follow_active == 0U);
        assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW);
        assert(yaw_vision_assist_mode_debug == YAW_VISION_ASSIST_FOLLOW);
    }

    /* 切回左下手动 + 右上随动：立即撤销协同，恢复原机械随动。 */
    receiver.rc.switch_left = RC_SW_DOWN;
    receiver.rc.switch_right = RC_SW_UP;
    step(5);
    assert(gimbal_cmd_send.gimbal_mode == GIMBAL_FREE_MODE && gimbal_cmd_send.chassis_follow_active == 1U);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
    assert(yaw_vision_assist_mode_debug == YAW_VISION_ASSIST_OFF);

    /* 切回左中但上板未归中：立即撤销协同。 */
    receiver.rc.switch_left = RC_SW_MID;
    upper_homed = 0;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
    assert(yaw_vision_assist_mode_debug == YAW_VISION_ASSIST_OFF);
    upper_homed = 1;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW);

    /* 断 CAN2 链路：立即撤销协同。 */
    link_online = 0;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
    assert(yaw_vision_assist_mode_debug == YAW_VISION_ASSIST_OFF);

    /* 左上 + 回中 + 链路在线：触发双板 Rezero 事务，优先接管并清协同。 */
    link_online = 1;
    receiver.rc.switch_left = RC_SW_UP;
    step(5);
    assert(gimbal_cmd_send.gimbal_mode == GIMBAL_REZERO_MODE);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
    assert(yaw_vision_assist_mode_debug == YAW_VISION_ASSIST_OFF);

    /* 左上 + 断链/非中立急停：整车零力且清协同。 */
    link_online = 0;
    step(5);
    assert(gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
    assert(motor.stop_flag == MOTOR_STOP && motor.output_current == 0.0f);

    /* 8. 下板上报大Yaw平台IMU Gyro[2]：rad/s -> mdeg/s，±1000deg/s钳位，NAN清零。 */
    imu.Gyro[2] = 3.14159265f;
    step(5);
    step(5);
    assert(sent.base_wz_mdeg_s >= 179999 && sent.base_wz_mdeg_s <= 180001);
    imu.Gyro[2] = -3.14159265f;
    step(5);
    step(5);
    assert(sent.base_wz_mdeg_s >= -180001 && sent.base_wz_mdeg_s <= -179999);
    imu.Gyro[2] = 50.0f;
    step(5);
    step(5);
    assert(sent.base_wz_mdeg_s == 1000000);
    imu.Gyro[2] = NAN;
    step(5);
    step(5);
    assert(sent.base_wz_mdeg_s == 0);

    puts("PASS: production big-yaw vision follow (25->8 deg hysteresis), 2s/rev 360-deg scan, tick wrap and safety gates");
    return 0;
}
'''.replace("CONFIG", lk_config)

# T6：宏 NSE_BIG_YAW_VISION_SCAN_ENABLE=0（默认关闭）回归：有目标跟随完全保留，
# 无目标持续 1000 ms（含小云台扫到 ±5000 cdeg）时大云台绝不扫描旋转，锁住当前 IMU 角度。
test_main_off = r'''
static CANInstance motor_can;
static DaemonInstance daemon = { 1 };
static attitude_t imu;

static void near(float a, float b) { assert(fabsf(a - b) < 0.005f); }

static void step(uint32_t dt_ms) {
    tick += dt_ms;
    motor.feedback_sequence++;
    RobotCMDTask();
    GimbalTask();
    LKMotorControl();
}

static void expect_hold(float angle_deg) {
    assert(gimbal_cmd_send.gimbal_mode == GIMBAL_GYRO_MODE);
    assert(gimbal_cmd_send.chassis_follow_active == 0U);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, 0.0f);
    assert(motor.motor_settings.outer_loop_type == ANGLE_LOOP);
    assert(yaw_vision_assist_mode_debug == YAW_VISION_ASSIST_OFF);
    near(yaw_vision_speed_ref_debug, 0.0f);
    near(motor.pid_ref, angle_deg);
}

static void init_system(void) {
    gimba_IMU_data = &imu;
    yaw_motor = &motor;
    gimbal_pub = (Publisher_t *)10;
    gimbal_sub = (Subscriber_t *)11;
    Motor_Init_Config_s cfg = CONFIG;
    PIDInit(&motor.angle_PID, &cfg.controller_param_init_config.angle_PID);
    PIDInit(&motor.speed_PID, &cfg.controller_param_init_config.speed_PID);
    motor.motor_settings = cfg.controller_setting_init_config;
    motor.other_angle_feedback_ptr = &yaw_imu_control_angle;
    motor.other_speed_feedback_ptr = &imu.Gyro[2];
    motor.motor_can_ins = &motor_can;
    motor.daemon = &daemon;
    motor.feedback_received = 1U;
    LKMotorSetOutputLimit(&motor, LK_YAW_STARTUP_OUTPUT_LIMIT);
    motor.measure.ecd = YAW_CHASSIS_ALIGN_ECD;
    motor.measure.total_angle = (float)YAW_CHASSIS_ALIGN_ECD * YAW_ENCODER_DEG_PER_COUNT;
    yaw_last_feedback_ecd = YAW_CHASSIS_ALIGN_ECD;
    yaw_home_state = YAW_HOME_DONE;
    yaw_feedback_stable = 1U;
    yaw_feedback_sample_seen = 1U;
    yaw_follow_ready = 1U;
    yaw_was_online = 1U;
    bus_gimbal_feed.yaw_follow_ready = 1U;
    bus_gimbal_feed.yaw_feedback_online = 1U;

    receiver.rc.switch_left = RC_SW_MID;
    receiver.rc.switch_right = RC_SW_UP;
    for (unsigned i = 0; i < 65; ++i)
        step(5);
    assert(local_arm.enabled && arm.phase == 2 && upper_arm.enabled);
}

int main(void) {
    assert(NSE_BIG_YAW_VISION_SCAN_ENABLE == 0);
    init_system();

    /* 1. 有目标且 |small_yaw| <= 25°：不跟随，大Yaw维持 ANGLE_LOOP 锁住 IMU。 */
    upper_vision_target = 1;
    imu.YawTotalAngle = 42.0f;
    imu.Gyro[2] = 0.0f;
    const int16_t deadband_angles[] = { 0, 1000, -1000, 2500, -2500 };
    float idle_hold = 0.0f;
    for (unsigned i = 0; i < 5; ++i) {
        upper_small_yaw_cdeg = deadband_angles[i];
        step(5);
        assert(gimbal_cmd_send.gimbal_mode == GIMBAL_GYRO_MODE);
        assert(gimbal_cmd_send.chassis_follow_active == 0U);
        assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_OFF);
        near(gimbal_cmd_send.vision_yaw_speed_rad_s, 0.0f);
        assert(motor.motor_settings.outer_loop_type == ANGLE_LOOP);
        assert(yaw_vision_assist_mode_debug == YAW_VISION_ASSIST_OFF);
        near(yaw_vision_speed_ref_debug, 0.0f);
        if (i == 0) idle_hold = motor.pid_ref;
        near(motor.pid_ref, idle_hold);
    }

    /* 2. 超过 +25°：有目标仍执行柔和跟随，切 SPEED_LOOP (OTHER_FEED)。 */
    upper_small_yaw_cdeg = 2600;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, 26.0f * YAW_VISION_FOLLOW_KP * YAW_VISION_FOLLOW_DIR);
    assert(motor.motor_settings.outer_loop_type == SPEED_LOOP);
    assert(motor.motor_settings.speed_feedback_source == OTHER_FEED);
    near(motor.pid_ref, 26.0f * YAW_VISION_FOLLOW_KP * YAW_VISION_FOLLOW_DIR);
    assert(motor.output_current > 0.0f);
    assert(yaw_vision_assist_mode_debug == YAW_VISION_ASSIST_FOLLOW);

    upper_small_yaw_cdeg = 4000;
    step(5);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, YAW_VISION_FOLLOW_MAX_SPEED_RAD_S * YAW_VISION_FOLLOW_DIR);
    near(motor.pid_ref, YAW_VISION_FOLLOW_MAX_SPEED_RAD_S * YAW_VISION_FOLLOW_DIR);

    /* 3. 迟滞居中回拉 25° -> 8° 完全保留。 */
    upper_small_yaw_cdeg = 1500;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, 15.0f * YAW_VISION_FOLLOW_KP * YAW_VISION_FOLLOW_DIR);

    upper_small_yaw_cdeg = 810;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, YAW_VISION_FOLLOW_MIN_SPEED_RAD_S * YAW_VISION_FOLLOW_DIR);

    imu.YawTotalAngle = 77.5f;
    unsigned stops_before = lk_stop_calls;
    upper_small_yaw_cdeg = 800;
    step(5);
    expect_hold(77.5f);
    assert(lk_stop_calls > stops_before);

    upper_small_yaw_cdeg = 2400;
    step(5);
    expect_hold(77.5f);

    /* 4. 负向触发（-30°）与跨零跳变（-30° -> +30°）清积分。 */
    upper_small_yaw_cdeg = -3000;
    step(5);
    assert(gimbal_cmd_send.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s, -30.0f * YAW_VISION_FOLLOW_KP * YAW_VISION_FOLLOW_DIR);
    assert(motor.output_current < 0.0f);

    stops_before = lk_stop_calls;
    upper_small_yaw_cdeg = 3000;
    step(5);
    assert(lk_stop_calls > stops_before);
    assert(gimbal_cmd_send.vision_yaw_speed_rad_s > 0.0f);
    assert(motor.output_current > 0.0f);

    /* 5. 无目标持续 1000 ms（远超 300 ms 防抖），小云台扫到 ±5000 cdeg：
     * 宏0下大云台必须始终保持 YAW_VISION_ASSIST_OFF + ANGLE_LOOP，pid_ref 锁住当前 IMU 角度 123.25°。 */
    imu.YawTotalAngle = 123.25f;
    upper_vision_target = 0;
    upper_small_yaw_cdeg = 5000;
    step(5);
    expect_hold(123.25f);
    for (unsigned i = 0; i < 200; ++i) {
        upper_small_yaw_cdeg = (i & 1u) ? -5000 : 5000;
        step(5); /* 200 * 5 ms = 1000 ms */
        expect_hold(123.25f);
    }

    /* 6. 即使上游误发 YAW_VISION_ASSIST_SCAN，宏0的 gimbal.c 也必须拒绝扫描速度进入速度环。 */
    bus_gimbal_cmd.gimbal_mode = GIMBAL_GYRO_MODE;
    bus_gimbal_cmd.vision_yaw_assist_active = YAW_VISION_ASSIST_SCAN;
    bus_gimbal_cmd.vision_yaw_speed_rad_s = YAW_VISION_SCAN_SPEED_RAD_S * YAW_VISION_SCAN_DIR;
    GimbalTask();
    expect_hold(123.25f);

    puts("PASS: macro=0 keeps follow (25->8 deg), holds world IMU angle for 1000 ms no-target sweep and rejects SCAN");
    return 0;
}
'''.replace("CONFIG", lk_config)

gimbal_prefix = gimbal_src.split("// static BMI088Instance")[0]
lk_stop_wrapped = function(driver_src, "LKMotorStop").replace(
    "void LKMotorStop(LKMotorInstance *motor)\n{",
    "void LKMotorStop(LKMotorInstance *motor)\n{\n    lk_stop_calls++;",
)

parts = [
    header_stubs,
    no_includes(read_active("modules/algorithm/controller.h")),
    no_includes(read_active("modules/motor/motor_def.h")),
    no_includes(read_active("modules/motor/LKmotor/LK9025.h")),
    macros,
    switches,
    enums,
    messages,
    no_includes(read_active("modules/algorithm/controller.c")),
    no_includes(gimbal_prefix),
    "static LKMotorInstance motor, *lkmotor_instance[] = { &motor };\nstatic const uint8_t idx = 1;",
    glue_stubs,
    function(driver_src, "LKMotorClampOutput"),
    function(driver_src, "LKMotorResetPID"),
    lk_stop_wrapped,
]
for name in ("LKMotorControl",
             "LKMotorEnable", "LKMotorSetRef", "LKMotorChangeFeed",
             "LKMotorOuterLoop", "LKMotorIsOnline", "LKMotorSetOutputLimit"):
    parts.append(function(driver_src, name))
for name in ("CalcOffsetAngle", "RemoteControlSet", "NavigationControlSet",
             "ControlSourceIdleSet", "BigYawVisionAssistUpdate", "RobotCMDTask"):
    parts.append(function(cmd_src, name))
parts.append(function(gimbal_src, "GimbalTask"))

# T6：分别以宏 0（默认关闭）与宏 1（开启）编译运行，确保两种宏态均零告警且行为符合规格。
for scan_enable, main_src in ((0, test_main_off), (1, test_main)):
    code = "\n".join(parts + [main_src, "/* 宏态 NSE_BIG_YAW_VISION_SCAN_ENABLE=%d 回归完成 */" % scan_enable])
    with tempfile.TemporaryDirectory(prefix="nse_big_yaw_vision_%d_" % scan_enable) as directory:
        cfile = Path(directory) / "test.c"
        exe = Path(directory) / "test.exe"
        cfile.write_text(code, encoding="utf-8")
        subprocess.run([
            "gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
            "-DRTT_MONITOR_MODE=1",
            "-DNSE_BIG_YAW_VISION_SCAN_ENABLE=%d" % scan_enable,
            "-I" + str(COMMON),
            "-I" + str(LOWER / "application/chassis"),
            "-I" + str(LOWER / "bsp/jscope"),
            str(cfile),
            str(COMMON / "board_protocol.c"),
            str(LOWER / "application/chassis/chassis_kinematics.c"),
            "-lm", "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True, timeout=20)
