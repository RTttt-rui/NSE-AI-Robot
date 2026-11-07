/* 下板CMD是整车输入/授权拥有者；本地消息中心只连接底盘和LK。
 * 板间通信单独交给BoardLink，禁止继续发送旧Chassis_Ctrl_Cmd_s内存。 */
#include "robot_def.h"
#include "robot_cmd.h"
#include "remote_control.h"
#include "navigation_usart.h"
#include "rm_referee.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "board_link.h"
#include "nse_board_config.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>
static Publisher_t *chassis_cmd_pub, *gimbal_cmd_pub;
static Subscriber_t *chassis_feed_sub, *gimbal_feed_sub;
static Chassis_Ctrl_Cmd_s chassis_cmd_send;
static Chassis_Upload_Data_s chassis_fetch_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
static Gimbal_Upload_Data_s gimbal_fetch_data;
/* 旧输入映射仍会设置发射意图，但下板不注册/运行Shoot，实际执行仅在上板。 */
static RC_ctrl_t rc_snapshot[2];
RC_ctrl_t *rc_data = rc_snapshot;
static Navigation_Ctrl_s *navigation_data;
static BPLowerArm arm;
void RobotCMDInit(void)
{
    (void)RemoteControlInit(&huart3);
    navigation_data = NavigationUSARTInit(&huart1);
    (void)RefereeInit(&huart6); /* 裁判唯一接收端；Chassis只读取状态，不重复注册UART6。 */
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    BoardLinkInit(BOARD_LOWER);
}

static void CalcOffsetAngle()
{
    /* 原DJI GM6020偏角换算完整保留，但当前LK YAW不执行该分支。 */
#if 0
    static float angle;
    angle = gimbal_fetch_data.yaw_motor_single_round_angle;
#if YAW_ECD_GREATER_THAN_4096
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
#else
    if (angle > YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
#endif
#endif

    /* 固定机械零位为YAW_CHASSIS_ALIGN_ECD；反馈未通过稳定性和启动窗口检查时禁止底盘随动。 */
    chassis_cmd_send.gimbal_yaw_follow_ready = gimbal_fetch_data.yaw_follow_ready;
    chassis_cmd_send.offset_angle =
        gimbal_fetch_data.yaw_follow_ready ? gimbal_fetch_data.yaw_encoder_relative_angle : 0.0f;
}

static void RemoteControlSet()
{
    /* LK YAW实时遥控命令每帧重写，防止切换模式后沿用上一帧摇杆量。 */
    gimbal_cmd_send.yaw_speed_cmd = 0.0f;
    /* 底盘跟随模式会把左摇杆速度前馈与offset_angle的PD校正合成为wz。
     * 先清零上层残留值，保证从导航/其他模式切回时不会叠加旧旋转命令。 */
    chassis_cmd_send.wz = 0.0f;
    chassis_cmd_send.follow_wz_feedforward = 0.0f;

    /*
     * 右拨杆上：随动模式。
     * 左摇杆水平轴直接控制云台YAW速度；chassis.c 同时用该速度前馈和
     * offset_angle校正驱动底盘。摇杆回中后云台再用编码器角度环回YAW_CHASSIS_ALIGN_ECD；
     * 右摇杆继续负责底盘平动。
     */
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右拨杆↑：底盘随云台转
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        /* 不使用IMU Yaw角度自稳；打杆走角速度环，回中后编码器对中YAW_CHASSIS_ALIGN_ECD。 */
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
        gimbal_cmd_send.chassis_follow_active = 1U;
    }
    else if (switch_is_down(rc_data[TEMP].rc.switch_right)) // 右拨杆↓：小陀螺
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else
    {
        /* 正常调用路径只会进入上/下两档；未知值按独立底盘处理，保证安全。 */
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    // 云台参数,确定云台控制数据
    if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 左侧开关状态为[中],视觉模式
    {
        // 待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
        // ...
    }
    // 左侧开关状态为[下],或视觉未识别到目标,纯遥控器拨杆控制
    if (switch_is_down(rc_data[TEMP].rc.switch_left))
    { // 按照摇杆的输出大小进行角度增量,增益系数需调整
        /*
         * 原DJI角度累计控制保留作对照：
         * gimbal_cmd_send.yaw += 0.005f * (float)rc_data[TEMP].rc.rocker_l_;
         *
         * LK MF9025V2改为实时速度输入：打杆即速度，回中即0，由gimbal.c完成死区、
         * 限速和“回中保持当前IMU角度”，不会追赶累计目标角。
         */
        gimbal_cmd_send.yaw_speed_cmd = (float)rc_data[TEMP].rc.rocker_l_;
        gimbal_cmd_send.pitch += 0.001f * (float)rc_data[TEMP].rc.rocker_l1;
    }

    if (chassis_cmd_send.chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW &&
        (gimbal_cmd_send.yaw_speed_cmd <= -YAW_FOLLOW_REMOTE_DEADBAND ||
         gimbal_cmd_send.yaw_speed_cmd >= YAW_FOLLOW_REMOTE_DEADBAND))
    {
        float yaw_input = gimbal_cmd_send.yaw_speed_cmd;
        if (yaw_input > YAW_FOLLOW_REMOTE_INPUT_MAX)
            yaw_input = YAW_FOLLOW_REMOTE_INPUT_MAX;
        else if (yaw_input < -YAW_FOLLOW_REMOTE_INPUT_MAX)
            yaw_input = -YAW_FOLLOW_REMOTE_INPUT_MAX;
        chassis_cmd_send.follow_wz_feedforward =
            yaw_input * (YAW_FOLLOW_MAX_SPEED_DEG_S / YAW_FOLLOW_REMOTE_INPUT_MAX);
    }
    // 云台软件限位

    // 底盘参数,死区过滤：摇杆回中±30 内算作 0，防止回中也转
#define RC_DEADBAND(x, threshold) (abs(x) < (threshold) ? 0 : (x))
    int16_t rocker_r = RC_DEADBAND(rc_data[TEMP].rc.rocker_r_, 30);
    int16_t rocker_r1 = RC_DEADBAND(rc_data[TEMP].rc.rocker_r1, 30);
    chassis_cmd_send.vy = 1.5f * (float)rocker_r;  // 右摇杆竖直 -> 前进/后退
    chassis_cmd_send.vx = 1.5f * (float)rocker_r1; // 右摇杆水平 -> 左移/右移
    // chassis_cmd_send.vx = 1.8f * (float)rocker_r;      // 右摇杆竖直 -> 前进/后退
    // chassis_cmd_send.vy = 1.8f * (float)rocker_r1;      // 右摇杆水平 -> 左移/右移
    // chassis_cmd_send.wz = 0.5f * (float)rocker_l;      // 左摇杆水平 -> 左转/右转

    /* 发射不在下板执行，原拨轮值仅经CAN2交给上板处理。 */
}

static void NavigationControlSet()
{
    chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    gimbal_cmd_send.yaw_speed_cmd = 0.0f;
    chassis_cmd_send.wz = 0.0f;
    chassis_cmd_send.chassis_speed_buff = 100;

    // 协议vy正方向为左,底盘应用vy正方向为右,因此这里取反.
    if (navigation_data != NULL && NavigationUSARTIsOnline() &&
        NavigationUSARTGetStatus() == NAVIGATION_STATUS_OK)
    {
        chassis_cmd_send.vx = -navigation_data[NAVIGATION_TEMP].vx * 1000.0f; // 将m/s -> mm/s
        chassis_cmd_send.vy = -navigation_data[NAVIGATION_TEMP].vy * 1000.0f;
    }
    else
    {
        chassis_cmd_send.vx = 0.0f;
        chassis_cmd_send.vy = 0.0f;
    }
}

static void ControlSourceIdleSet()
{
    chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    gimbal_cmd_send.yaw_speed_cmd = 0.0f;
    chassis_cmd_send.vx = 0.0f;
    chassis_cmd_send.vy = 0.0f;
    chassis_cmd_send.wz = 0.0f;
}

/* 首先生成本地运动请求，最终统一由下面授权门覆盖，避免某个输入分支绕过停机。 */
void RobotCMDTask(void)
{
    BPLower out = {0};
    BPUpper peer = {0};
    RefereeBoardStatus ref;
    uint32_t age = 0, now = HAL_GetTick();
    BoardLinkPoll();
    int link = BoardLinkUpper(&peer, &age);
    int rc_ok = RemoteControlSnapshot(&rc_snapshot[TEMP], &out.remote_seq, &out.remote_age);
    out.channel[0] = rc_data[TEMP].rc.rocker_l_;
    out.channel[1] = rc_data[TEMP].rc.rocker_l1;
    out.channel[2] = rc_data[TEMP].rc.rocker_r_;
    out.channel[3] = rc_data[TEMP].rc.rocker_r1;
    out.channel[4] = rc_data[TEMP].rc.dial;
    out.switch_left = rc_data[TEMP].rc.switch_left;
    out.switch_right = rc_data[TEMP].rc.switch_right;
    /* 协议24..30保留为0：本项目不使用键鼠输入模式。 */
    out.flags = rc_ok ? BP_RC_VALID : 0;
    out.barrel = 1;
    out.mode = out.switch_left == RC_SW_DOWN  ? BP_MODE_MANUAL
               : out.switch_left == RC_SW_MID ? BP_MODE_VISION
                                              : BP_MODE_STOP;
    if (NSE_MANUAL_FOCUS_UPPER)
        out.flags |= BP_FOCUS_UPPER;
    RefereeGetBoardStatus(&ref);
    out.ref_valid = ref.valid;
    out.robot_id = ref.robot_id;
    out.heat = ref.heat;
    out.heat_limit = ref.heat_limit;
    out.cooling = ref.cooling;
    out.bullet_speed_cms = ref.bullet_speed_cms;
    out.heat_seq = ref.heat_seq;
    out.output_flags = ref.output_flags;
    out.speed_limit_mps = NSE_BULLET_SPEED_LIMIT_MPS;
    if (NSE_BULLET_SPEED_LIMIT_MPS)
        out.ref_valid |= BP_REF_SPEED_LIMIT;
    int stop = rc_ok && (out.channel[4] > 300 || out.switch_left == RC_SW_UP);
    /* 裁判供电许可按用户要求仅保存在out.output_flags，不参与启停。 */
    BPLowerArmStep(&arm, &peer, link, rc_ok, stop, BPRemoteNeutral(&out), now);
    if (stop)
        out.flags |= BP_ESTOP;
    if (link)
        out.flags |= BP_SYNCED;
    if (arm.phase)
        out.flags |= BP_ENABLE;
    out.arm_epoch = arm.epoch;

    SubGetMessage(chassis_feed_sub, &chassis_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    CalcOffsetAngle();
    gimbal_cmd_send.chassis_follow_active = 0;
    chassis_cmd_send.follow_wz_feedforward = 0;
    if (rc_ok)
    {
        if (out.switch_right == RC_SW_MID)
            NavigationControlSet();
        else if (out.mode == BP_MODE_MANUAL)
            RemoteControlSet();
        else
            ControlSourceIdleSet();
    }
    else
        ControlSourceIdleSet();
    if (NSE_MANUAL_FOCUS_UPPER)
        gimbal_cmd_send.yaw_speed_cmd = 0;
    /* 上板握手确认前，下板不能开始运动；上板归中期间也停止四轮，LK可进行本地归中。 */
    if (arm.phase != 2)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        gimbal_cmd_send.yaw_speed_cmd = 0;
    }
    else if (!(peer.status & BP_U_HOMED))
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;

    PubPushMessage(chassis_cmd_pub, &chassis_cmd_send);
    PubPushMessage(gimbal_cmd_pub, &gimbal_cmd_send);
    out.large_yaw_cdeg = (int16_t)(gimbal_fetch_data.yaw_encoder_relative_angle * 100.0f);
    out.lower_ready = gimbal_fetch_data.yaw_follow_ready ? 3u : 0u;
    /* chassis_wz_for_gimbal来自偏角差分，未完成惯性实测标定，因此本版不声称该速度有效。 */
    out.base_wz_mdeg_s = 0;
    if (arm.phase == 2 && (peer.status & BP_U_HOMED) && gimbal_fetch_data.yaw_follow_ready &&
        (ref.valid & (BP_REF_STATE | BP_REF_HEAT)) == (BP_REF_STATE | BP_REF_HEAT))
        out.flags |= BP_FIRE_PERMIT;

    /* 本版仅手动拨轮/视觉连发；不接入键鼠单发事件，事件字段固定0。 */
    BoardLinkSendLower(&out);
}
