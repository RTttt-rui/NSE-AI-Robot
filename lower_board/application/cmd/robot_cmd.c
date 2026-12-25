#include "runtime_support.h"
#include "bsp_can.h"
/* 下板CMD是整车输入/授权拥有者；本地消息中心只连接底盘和LK。
 * 板间通信单独交给BoardLink，禁止继续发送旧Chassis_Ctrl_Cmd_s内存。 */
#include "robot_def.h"
#include "robot_cmd.h"
#include "remote_control.h"
#include "navigation_usart.h"
#include "rm_referee.h"
#include "message_center.h"
#include "general_def.h"
#include "chassis_kinematics.h"
#include "chassis_jscope.h"
#include "dji_motor.h"
#include "board_link.h"
#include "nse_board_config.h"
#include "stability_control.h"
#include "ins_task.h"
NSEHealthSnapshot nse_health;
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
static BPLowerArm arm; /* 仅上板握手，phase不再决定下板运动。 */
static BPLocalArm local_arm; /* 本地遥控/CAN1/停止恢复授权。 */
static NSERezeroLower rezero;
void RobotCMDInit(void)
{
    NSECheckTask(RemoteControlInit(&huart3));
    navigation_data = NavigationUSARTInit(&huart1);
    NSECheckTask(navigation_data);
    NSECheckTask(RefereeInit(&huart6)); /* 裁判唯一接收端；Chassis只读取状态，不重复注册UART6。 */
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    NSECheckTask(chassis_cmd_pub);
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
    NSECheckTask(chassis_feed_sub);
    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    NSECheckTask(gimbal_cmd_pub);
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    NSECheckTask(gimbal_feed_sub);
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
    /* 来源f48c3da：导航时大Yaw原用IMU世界朝向保持。
     * 当前改用下方FREE+follow分支锁定机械零位，与底盘共同转动。
     * 底盘仍直接执行导航wz，保留原底盘平移坐标，不叠加随动PD。 */
#if 0
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
#else
    gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    gimbal_cmd_send.chassis_follow_active = 1U;
#endif
    gimbal_cmd_send.yaw_speed_cmd = 0.0f;
    chassis_cmd_send.wz = 0.0f;
    chassis_cmd_send.chassis_speed_buff = 100;

    /* 来源d8132b8：分开读在线、状态与裸缓存可能跨帧；且一帧错误立即清零。
     * 当前一次取得尚未过期的最后合法命令，方向映射仍由原换算函数保持。 */
#if 0
    if (navigation_data != NULL && NavigationUSARTIsOnline() &&
        NavigationUSARTGetStatus() == NAVIGATION_STATUS_OK)
#else
    Navigation_Ctrl_s navigation_command;
    if (NavigationUSARTGetCommand(&navigation_command))
#endif
    {
        /* 来源7938118：原换算和方向完整保留；当前通过可回归函数执行同一映射。 */
#if 0
        chassis_cmd_send.vx = -navigation_data[NAVIGATION_TEMP].vx * 1000.0f; // 将m/s -> mm/s
        chassis_cmd_send.vy = -navigation_data[NAVIGATION_TEMP].vy * 1000.0f;
#else
        ChassisBodyVelocity_s body;
        /* d8132b8旧输入：navigation_data[NAVIGATION_TEMP].vx/vy；现使用同帧快照。 */
        (void)ChassisNavigationToBody(navigation_command.vx, navigation_command.vy, &body);
        chassis_cmd_send.vx = body.vx_mm_s;
        chassis_cmd_send.vy = body.vy_mm_s;
        /* 第三个float沿用vz字段名，现为ROS yaw角速度rad/s；底盘wz为deg/s。 */
        chassis_cmd_send.wz = navigation_command.vz * 57.2957795f;
#endif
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

/* 大Yaw视觉协同：小Yaw偏差>25°柔和跟随，回拉至±8°内停止；无目标300ms后按1圈/2s扫描（仅宏NSE_BIG_YAW_VISION_SCAN_ENABLE=1）。 */
static void BigYawVisionAssistUpdate(int eligible, const BPUpper *peer, uint32_t now)
{
    static uint8_t follow_active;
#if NSE_BIG_YAW_VISION_SCAN_ENABLE
    static uint8_t no_target_timing;
    static uint32_t no_target_since_ms;
#endif

    if (!eligible || !peer)
    {
        follow_active = 0U;
#if NSE_BIG_YAW_VISION_SCAN_ENABLE
        no_target_timing = 0U;
#endif
        gimbal_cmd_send.vision_yaw_assist_active = YAW_VISION_ASSIST_OFF;
        gimbal_cmd_send.vision_yaw_speed_rad_s = 0.0f;
        return;
    }

    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    gimbal_cmd_send.chassis_follow_active = 0U;
    gimbal_cmd_send.yaw_speed_cmd = 0.0f;

    if ((peer->status & BP_U_VISION_TARGET) != 0u)
    {
#if NSE_BIG_YAW_VISION_SCAN_ENABLE
        no_target_timing = 0U;
#endif
        float small_yaw_deg = (float)peer->small_yaw_cdeg * 0.01f;
        if (!isfinite(small_yaw_deg) || fabsf(small_yaw_deg) > YAW_VISION_SMALL_YAW_MAX_VALID_DEG)
        {
            follow_active = 0U;
            gimbal_cmd_send.vision_yaw_speed_rad_s = 0.0f;
            gimbal_cmd_send.vision_yaw_assist_active = YAW_VISION_ASSIST_OFF;
            return;
        }
        float abs_angle = fabsf(small_yaw_deg);
        if (!follow_active)
        {
            if (abs_angle > YAW_VISION_FOLLOW_ENTER_DEG)
                follow_active = 1U;
        }
        else if (abs_angle <= YAW_VISION_FOLLOW_EXIT_DEG)
        {
            follow_active = 0U;
        }
        if (follow_active)
        {
            float mag = abs_angle * YAW_VISION_FOLLOW_KP;
            if (mag < YAW_VISION_FOLLOW_MIN_SPEED_RAD_S)
                mag = YAW_VISION_FOLLOW_MIN_SPEED_RAD_S;
            if (mag > YAW_VISION_FOLLOW_MAX_SPEED_RAD_S)
                mag = YAW_VISION_FOLLOW_MAX_SPEED_RAD_S;
            float sign = small_yaw_deg >= 0.0f ? 1.0f : -1.0f;
            gimbal_cmd_send.vision_yaw_speed_rad_s = sign * mag * YAW_VISION_FOLLOW_DIR;
            gimbal_cmd_send.vision_yaw_assist_active = YAW_VISION_ASSIST_FOLLOW;
        }
        else
        {
            gimbal_cmd_send.vision_yaw_speed_rad_s = 0.0f;
            gimbal_cmd_send.vision_yaw_assist_active = YAW_VISION_ASSIST_OFF;
        }
    }
    else
    {
        follow_active = 0U;
#if NSE_BIG_YAW_VISION_SCAN_ENABLE
        /* 宏1：无目标满 YAW_VISION_SCAN_DELAY_MS(300 ms) 后以 π rad/s(1圈/2s) 360°扫描。 */
        if (!no_target_timing)
        {
            no_target_timing = 1U;
            no_target_since_ms = now;
        }
        if ((uint32_t)(now - no_target_since_ms) >= YAW_VISION_SCAN_DELAY_MS)
        {
            gimbal_cmd_send.vision_yaw_speed_rad_s = YAW_VISION_SCAN_SPEED_RAD_S * YAW_VISION_SCAN_DIR;
            gimbal_cmd_send.vision_yaw_assist_active = YAW_VISION_ASSIST_SCAN;
        }
        else
        {
            gimbal_cmd_send.vision_yaw_speed_rad_s = 0.0f;
            gimbal_cmd_send.vision_yaw_assist_active = YAW_VISION_ASSIST_OFF;
        }
#else
        /* 宏0（默认）：无目标时停用下板大Yaw 360°扫描，不输出扫描速度，大云台保持当前世界IMU角度；
         * 原7e38d39的300 ms防抖+π rad/s扫描代码保留在上方 #if 分支（宏1时生效）。 */
        (void)now;
        gimbal_cmd_send.vision_yaw_speed_rad_s = 0.0f;
        gimbal_cmd_send.vision_yaw_assist_active = YAW_VISION_ASSIST_OFF;
#endif
    }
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
    /* 雷达假裁判仅由有效遥控导航档触发，与导航速度串口是否在线无关。
     * 右中且左下/左中为有效；右档退出、左上停止、非法左档或遥控失联立即结束。
     * 每周期更新以捕获重新拨档，持续导航不重置计时；宏为0时接口为空操作。
     * 此状态只选择USART1回传数据，不改变下方既有运动授权/停止恢复流程。 */
    NavigationSetRefereeSimulationActive(rc_ok && out.switch_right == RC_SW_MID &&
                                         (out.switch_left == RC_SW_DOWN || out.switch_left == RC_SW_MID), now);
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
    /* 来源5fc842d：原拨轮正向急停保留作对照。用户现指定左上档为唯一人工整车停止入口。
     * 当前生效判断在#else；遥控失效仍停本地，上板失联/故障仅撤销上板授权。 */
#if 0
    int stop = rc_ok && (out.channel[4] > 300 || out.switch_left == RC_SW_UP);
#else
    int stop = rc_ok && out.switch_left == RC_SW_UP;
#endif
    int lower_bus_ok=CANBusReady(&hcan1);
    if(!lower_bus_ok)out.flags|=BP_LOWER_FAULT;
    /* 裁判供电许可按用户要求仅保存在out.output_flags，不参与启停。 */
    BPLocalArmStep(&local_arm, rc_ok && lower_bus_ok, stop, BPRemoteNeutral(&out), now);
    BPLowerArmStep(&arm, &peer, link, rc_ok && lower_bus_ok, stop, BPRemoteNeutral(&out), now);
    if (stop)
        out.flags |= BP_ESTOP;
    if (link)
        out.flags |= BP_SYNCED;
    if (arm.phase)
        out.flags |= BP_ENABLE;
    out.arm_epoch = arm.epoch;

    SubGetMessage(chassis_feed_sub, &chassis_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    NSERezeroAxes rezero_axes = {
        .valid = (uint8_t)(lower_bus_ok && INS_IsValid() && gimbal_fetch_data.yaw_feedback_online),
        .home = (uint8_t)(rezero.id && gimbal_fetch_data.rezero_home_id == rezero.id),
        .still = (uint8_t)(isfinite(gimbal_fetch_data.yaw_speed_rad_s) &&
                           fabsf(gimbal_fetch_data.yaw_speed_rad_s) < RZ_AXIS_SPEED_RAD_S &&
                           isfinite(gimbal_fetch_data.gimbal_imu_data.Gyro[2]) &&
                           fabsf(gimbal_fetch_data.gimbal_imu_data.Gyro[2]) < RZ_AXIS_SPEED_RAD_S),
        .fault = (uint8_t)(gimbal_fetch_data.rezero_fault || !lower_bus_ok || !INS_IsValid() ||
                           !gimbal_fetch_data.yaw_feedback_online),
    };
    uint32_t previous_rezero_id = rezero.id;
    uint8_t ins_rezero_failed = previous_rezero_id && INSRezeroTakeFailure(previous_rezero_id);
    INSRezeroState ins_rezero = previous_rezero_id ? INSRezeroGetState(previous_rezero_id) : INS_REZERO_IDLE;
    NSERezeroLowerStep(&rezero, now, rc_ok,
                       rc_ok && out.switch_left == RC_SW_UP,
                       BPRemoteNeutral(&out), link, peer.boot,
                       peer.reset_id, peer.reset_phase, rezero_axes,
                       ins_rezero_failed ? RZ_INS_FAILED : (uint8_t)ins_rezero);
    if (rezero.id && rezero.phase >= RZ_SAMPLE && rezero.phase <= RZ_RELEASE)
        INSRezeroRequest(rezero.id);
    if (rezero.id && rezero.phase == RZ_RELEASE)
        INSRezeroCommit(rezero.id);
    if (previous_rezero_id && rezero.id != previous_rezero_id)
        INSRezeroCancel(previous_rezero_id);
    CalcOffsetAngle();
    chassis_cmd_send.gimbal_wz_deg_s =
        (INS_IsValid() && isfinite(gimbal_fetch_data.gimbal_imu_data.Gyro[2])) ?
            gimbal_fetch_data.gimbal_imu_data.Gyro[2] * 57.2957795f : 0.0f;
    gimbal_cmd_send.chassis_follow_active = 0;
    gimbal_cmd_send.vision_yaw_assist_active = YAW_VISION_ASSIST_OFF;
    gimbal_cmd_send.vision_yaw_speed_rad_s = 0.0f;
    chassis_cmd_send.follow_wz_feedforward = 0;
    if (rc_ok)
    {
        /* 来源5fc842d：旧映射只有左下档允许手动底盘，左中视觉且右非中时强制底盘零速。
         * 按用户最新要求停用；当前生效映射在#else，由右开关独立选择底盘输入。
         * 左上停止仍由授权门统一覆盖；左中只选择上板视觉，不抢占右上手动底盘。 */
#if 0
        if (out.switch_right == RC_SW_MID)
            NavigationControlSet();
        else if (out.mode == BP_MODE_MANUAL)
            RemoteControlSet();
        else
            ControlSourceIdleSet();
#else
        if (out.switch_right == RC_SW_MID)
            NavigationControlSet(); // 只有右中档接管USART1导航速度。
        else if (out.switch_right == RC_SW_UP || out.switch_right == RC_SW_DOWN)
            RemoteControlSet(); // 右上手动随动、右下原小陀螺；左中时大Yaw不接受人工横杆。
        else
            ControlSourceIdleSet(); // 非法开关值不产生运动请求。
#endif
    }
    else
        ControlSourceIdleSet();
    if (NSE_MANUAL_FOCUS_UPPER)
        gimbal_cmd_send.yaw_speed_cmd = 0;
    /* 来源eafd2b0：旧版下板执行依赖上板握手/归中，断CAN2即整车停机。
     * 按用户要求停用；当前门控见下方，只看下板本地授权与大Yaw归中。
     * 线上BP_ENABLE仍由上方arm负责，上板失联停机及重连握手保持有效。 */
#if 0 /* NSE_LOWER_COUPLED_AUTH_EAFD2B0 */
    if (arm.phase != 2)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        gimbal_cmd_send.yaw_speed_cmd = 0;
    }
    else if (!(peer.status & BP_U_HOMED) || !gimbal_fetch_data.yaw_follow_ready)
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
#endif
    if (!local_arm.enabled)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        gimbal_cmd_send.yaw_speed_cmd = 0;
    }
    else if (!gimbal_fetch_data.yaw_follow_ready)
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;

    if (NSERezeroActive(rezero.phase))
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_REZERO_MODE;
        gimbal_cmd_send.reset_id = rezero.id;
        gimbal_cmd_send.reset_phase = rezero.phase;
        gimbal_cmd_send.yaw_speed_cmd = 0.0f;
    }
    else
    {
        gimbal_cmd_send.reset_id = 0;
        gimbal_cmd_send.reset_phase = RZ_IDLE;
    }

    int vision_assist_eligible =
        rc_ok && local_arm.enabled && out.mode == BP_MODE_VISION &&
        link && arm.phase == 2 &&
        (peer.status & (BP_U_HEALTHY | BP_U_HOMED | BP_U_ENABLED)) ==
            (BP_U_HEALTHY | BP_U_HOMED | BP_U_ENABLED) &&
        peer.mode == BP_MODE_VISION && !NSERezeroActive(rezero.phase);
    BigYawVisionAssistUpdate(vision_assist_eligible, link ? &peer : NULL, now);

    PubPushMessage(chassis_cmd_pub, &chassis_cmd_send);
    PubPushMessage(gimbal_cmd_pub, &gimbal_cmd_send);
#if CHASSIS_JSCOPE_ENABLE
    const ChassisJScopeCommand_s observed = {
        .vx_mm_s = chassis_cmd_send.vx, .vy_mm_s = chassis_cmd_send.vy,
        .zero_force = chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE,
        .navigation_selected = rc_ok && out.switch_right == RC_SW_MID,
        .remote_online = rc_ok, .local_enabled = local_arm.enabled,
        .yaw_ready = gimbal_fetch_data.yaw_follow_ready,
    };
    ChassisJScopeUpdateCommand(&observed);
#endif
    out.large_yaw_cdeg = (int16_t)(gimbal_fetch_data.yaw_encoder_relative_angle * 100.0f);
    out.lower_ready = gimbal_fetch_data.yaw_follow_ready ? 3u : 0u;
    /* 来源a61df64：原生效路径漏写out.reset_id/out.reset_phase导致双板Rezero无法发往上板；
     * 当前补齐发送字段（与历史对照区一致，IDLE时两者均为0）。 */
    out.reset_id = rezero.id;
    out.reset_phase = rezero.phase;
    /* 来源9e40a48：底盘角速度字段固定为0，未完成惯性实测标定。
     * 当前改为实时上报大Yaw平台IMU Gyro[2]（rad/s -> mdeg/s），供上板注入底座牵连角速度前馈。 */
#if 0 /* 9e40a48 */
    out.base_wz_mdeg_s = 0;
#else
    if (INS_IsValid() && isfinite(gimbal_fetch_data.gimbal_imu_data.Gyro[2]))
    {
        float base_wz_mdeg_s = gimbal_fetch_data.gimbal_imu_data.Gyro[2] * 57295.7795f;
        if (base_wz_mdeg_s > 1000000.0f)
            base_wz_mdeg_s = 1000000.0f;
        else if (base_wz_mdeg_s < -1000000.0f)
            base_wz_mdeg_s = -1000000.0f;
        out.base_wz_mdeg_s =
            (int32_t)(base_wz_mdeg_s >= 0.0f ? base_wz_mdeg_s + 0.5f : base_wz_mdeg_s - 0.5f);
    }
    else
        out.base_wz_mdeg_s = 0;
#endif
    /* 来源eafd2b0旧条件：arm.phase == 2 && (peer.status & BP_U_HOMED) &&
     * gimbal_fetch_data.yaw_follow_ready && 热量有效。现显式补充本地授权和link，避免降级时发许可。 */
    if (local_arm.enabled && link && arm.phase == 2 && (peer.status & BP_U_HOMED) && gimbal_fetch_data.yaw_follow_ready &&
        (ref.valid & (BP_REF_STATE | BP_REF_HEAT)) == (BP_REF_STATE | BP_REF_HEAT))
        out.flags |= BP_FIRE_PERMIT;

    /* 本版仅手动拨轮/视觉连发；不接入键鼠单发事件，事件字段固定0。 */
    nse_health.tick=now;nse_health.link_age_ms=age;nse_health.faults=peer.fault;
    /* 来源eafd2b0旧值：enabled=arm.phase==2；旧inhibit还包含LINK、上板HOME和上板AUTH。
     * 现enabled/inhibit只描述下板执行门；上板另看arm、link_age_ms和faults。 */
#if 0 /* NSE_LOWER_COUPLED_HEALTH_EAFD2B0 */
    nse_health.enabled=arm.phase==2;
    nse_health.inhibit=(!link?NSE_INHIBIT_LINK:0u)|(!rc_ok?NSE_INHIBIT_REMOTE:0u)|
        (!gimbal_fetch_data.yaw_follow_ready?NSE_INHIBIT_GIMBAL:0u)|
        (!(peer.status&BP_U_HOMED)?NSE_INHIBIT_HOME:0u)|(arm.phase!=2?NSE_INHIBIT_AUTH:0u);
#endif
    nse_health.enabled=local_arm.enabled;nse_health.gimbal_ready=gimbal_fetch_data.yaw_follow_ready;
    nse_health.shooter_ready=link && !(peer.fault&BP_FAULT_SHOOTER);
    nse_health.inhibit=(!rc_ok?NSE_INHIBIT_REMOTE:0u)|
        ((!lower_bus_ok || !gimbal_fetch_data.yaw_follow_ready)?NSE_INHIBIT_GIMBAL:0u)|
        (!local_arm.enabled?NSE_INHIBIT_AUTH:0u);
    if(nse_health.mode!=out.mode){nse_health.previous_mode=nse_health.mode;nse_health.transitions++;}
    nse_health.mode=out.mode;
    BoardLinkSendLower(&out);
}


/* =============================================================================
 * 历史完整源码留存（只供对照，不参与当前编译）
 * 来源：CAN2改造前提交6d6860f，原路径：NSE-AI-Roboat/application/cmd/robot_cmd.c
 * 当前生效实现位于本文件上方。按用户要求保留过去代码，不用删除代替停用。
 * 该区是历史快照；若要恢复旧方案，需要同时核对协议、角色、接口和构建，不能单独启用。
 * ============================================================================= */
#if 0 /* NSE_LEGACY_SNAPSHOT_6D6860F_BEGIN */
// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "navigation_usart.h"
#include "rm_referee.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "LK9025.h"
#include "bmi088.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_jscope.h"

// 私有宏,自动将编码器转换成角度值
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
// static Vision_Send_s vision_send_data;  // 视觉发送数据
static Navigation_Ctrl_s *navigation_data; // 导航接收数据指针,初始化时返回

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
void RobotCMDInit()
{
    // BMI088_Init_Config_s bmi088_config = {
    //     .cali_mode = BMI088_CALIBRATE_ONLINE_MODE,
    //     .work_mode = BMI088_BLOCK_TRIGGER_MODE,
    //     .spi_acc_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOA,
    //         .cs_pin = GPIO_PIN_4,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .acc_int_config = {
    //         .GPIOx = GPIOC,
    //         .GPIO_Pin = GPIO_PIN_4,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .spi_gyro_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOB,
    //         .cs_pin = GPIO_PIN_0,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .gyro_int_config = {
    //         .GPIO_Pin = GPIO_PIN_5,
    //         .GPIOx = GPIOC,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .heat_pwm_config = {
    //         .htim = &htim10,
    //         .channel = TIM_CHANNEL_1,
    //         .period = 1,
    //     },
    //     .heat_pid_config = {
    //         .Kp = 0.5,
    //         .Ki = 0,
    //         .Kd = 0,
    //         .DeadBand = 0.1,
    //         .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    //         .IntegralLimit = 100,
    //         .MaxOut = 100,
    //     },
    // };
    //bmi088_test = BMI088Register(&bmi088_config);
    rc_data = RemoteControlInit(&huart3);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    navigation_data = NavigationUSARTInit(&huart1); // USART1接收ROS雷达/导航速度指令并回传裁判状态
#if defined(NAVIGATION_USE_USART6) // 沿用原导航模式开关；USART6现用于裁判系统
    (void)RefereeInit(&huart6); // USART6接收裁判系统数据，供导航链路回传
#endif
    vision_recv_data = VisionInit(&huart1); // 当前 VISION_USE_VCP 配置下仅初始化 USB 视觉，参数被忽略

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = 0;
    gimbal_cmd_send.yaw_speed_cmd = 0.0f;

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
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

    /* 固定机械零位为40280；反馈未通过稳定性和启动窗口检查时禁止底盘随动。 */
    chassis_cmd_send.gimbal_yaw_follow_ready = gimbal_fetch_data.yaw_follow_ready;
    chassis_cmd_send.offset_angle = gimbal_fetch_data.yaw_follow_ready ?
                                        gimbal_fetch_data.yaw_encoder_relative_angle : 0.0f;
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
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
     * offset_angle校正驱动底盘。摇杆回中后云台再用编码器角度环回40280；
     * 右摇杆继续负责底盘平动。
     */
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右拨杆↑：底盘随云台转
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        /* 不使用IMU Yaw角度自稳；打杆走角速度环，回中后编码器对中40280。 */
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
    if (switch_is_down(rc_data[TEMP].rc.switch_left) || vision_recv_data->target_state == NO_TARGET)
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
    int16_t rocker_r  = RC_DEADBAND(rc_data[TEMP].rc.rocker_r_,  30);
    int16_t rocker_r1 = RC_DEADBAND(rc_data[TEMP].rc.rocker_r1, 30);
    chassis_cmd_send.vy = 1.5f * (float)rocker_r;      // 右摇杆竖直 -> 前进/后退
    chassis_cmd_send.vx = 1.5f * (float)rocker_r1;      // 右摇杆水平 -> 左移/右移
    // chassis_cmd_send.vx = 1.8f * (float)rocker_r;      // 右摇杆竖直 -> 前进/后退
    // chassis_cmd_send.vy = 1.8f * (float)rocker_r1;      // 右摇杆水平 -> 左移/右移
    //chassis_cmd_send.wz = 0.5f * (float)rocker_l;      // 左摇杆水平 -> 左转/右转

    // 发射参数：右拨杆上位已经用于随动模式，弹舱舵机控制待接入独立按键/开关。

    // 摩擦轮控制,拨轮向上打为负,向下为正
    if (rc_data[TEMP].rc.dial < -100) // 向上超过100,打开摩擦轮
        shoot_cmd_send.friction_mode = FRICTION_ON;
    else
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
    if (rc_data[TEMP].rc.dial < -500)
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,
    shoot_cmd_send.shoot_rate = 1;
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    gimbal_cmd_send.yaw_speed_cmd = 0.0f;

    chassis_cmd_send.vx = rc_data[TEMP].key[KEY_PRESS].w * 300 - rc_data[TEMP].key[KEY_PRESS].s * 300; // 系数待测
    chassis_cmd_send.vy = rc_data[TEMP].key[KEY_PRESS].d * 300 - rc_data[TEMP].key[KEY_PRESS].a * 300;

    /*
     * 原DJI鼠标角度累计控制保留作对照：
     * gimbal_cmd_send.yaw += (float)rc_data[TEMP].mouse.x / 660 * 10;
     */
    gimbal_cmd_send.yaw_speed_cmd = (float)rc_data[TEMP].mouse.x;
    gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 10;

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = 15;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = 18;
        break;
    default:
        shoot_cmd_send.bullet_speed = 30;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置发射模式
    {
    case 0:
        shoot_cmd_send.load_mode = LOAD_STOP;
        break;
    case 1:
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        break;
    case 2:
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键开关弹舱
    {
    case 0:
        shoot_cmd_send.lid_mode = LID_OPEN;
        break;
    default:
        shoot_cmd_send.lid_mode = LID_CLOSE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    {
    case 0:
        chassis_cmd_send.chassis_speed_buff = 40;
        break;
    case 1:
        chassis_cmd_send.chassis_speed_buff = 60;
        break;
    case 2:
        chassis_cmd_send.chassis_speed_buff = 80;
        break;
    default:
        chassis_cmd_send.chassis_speed_buff = 100;
        break;
    }
    switch (rc_data[TEMP].key[KEY_PRESS].shift) // 待添加 按shift允许超功率 消耗缓冲能量
    {
    case 1:

        break;

    default:

        break;
    }
}

/**
 * @brief 输入为上位机导航时模式和控制量设置
 *
 */
static void NavigationControlSet()
{
    chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    gimbal_cmd_send.yaw_speed_cmd = 0.0f;
    chassis_cmd_send.wz = 0.0f;
    chassis_cmd_send.chassis_speed_buff = 100;

    // 协议vy正方向为左,底盘应用vy正方向为右,因此这里取反.
    if (navigation_data != NULL &&
        NavigationUSARTIsOnline() &&
        NavigationUSARTGetStatus() == NAVIGATION_STATUS_OK)
    {
        chassis_cmd_send.vx = -navigation_data[NAVIGATION_TEMP].vx * 1000.0f;    // 将m/s -> mm/s
        chassis_cmd_send.vy = -navigation_data[NAVIGATION_TEMP].vy * 1000.0f;
    }
    else
    {
        chassis_cmd_send.vx = 0.0f;
        chassis_cmd_send.vy = 0.0f;
    }

    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
}

/**
 * @brief 未匹配到有效输入源时清空运动控制量,防止沿用上一帧速度
 *
 */
static void ControlSourceIdleSet()
{
    chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    gimbal_cmd_send.yaw_speed_cmd = 0.0f;
    chassis_cmd_send.vx = 0.0f;
    chassis_cmd_send.vy = 0.0f;
    chassis_cmd_send.wz = 0.0f;
    shoot_cmd_send.load_mode = LOAD_STOP;
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
    // 拨轮的向下拨超过一半进入急停模式.注意向打时下拨轮是正
    if (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP) // 还需添加重要应用和模块离线的判断
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        gimbal_cmd_send.yaw_speed_cmd = 0.0f;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    // 拨轮回中(< 100)自动退出急停
    if (rc_data[TEMP].rc.dial < 100 && robot_state == ROBOT_STOP)
    {
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
    }
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    /* 各控制源每周期显式申请随动；防止模式切换后沿用上一帧的云台限速状态。 */
    gimbal_cmd_send.chassis_follow_active = 0U;
    chassis_cmd_send.follow_wz_feedforward = 0.0f;
    // 右侧开关中位为导航模式;其他位置保持原遥控器/键鼠控制逻辑
    if (switch_is_mid(rc_data[TEMP].rc.switch_right))
        NavigationControlSet();
    else if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下],遥控器控制
        RemoteControlSet();
    else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
        MouseKeySet();
    else
        ControlSourceIdleSet();
    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);

    /*
     * J-Scope RTT channel order:
     *   signal0: yaw target (deg, multi-turn)
     *   signal1: yaw feedback (deg, multi-turn)
     *   signal2: pitch target (deg)
     *   signal3: pitch feedback (deg; MCU Roll is the gimbal pitch axis)
     */
    // JScopeSend4(gimbal_cmd_send.yaw,
    //             gimbal_fetch_data.gimbal_imu_data.YawTotalAngle,
    //             gimbal_cmd_send.pitch,
    //             gimbal_fetch_data.gimbal_imu_data.Roll);
}

#endif /* NSE_LEGACY_SNAPSHOT_6D6860F_END */

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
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
    /* 来源5fc842d：原拨轮正向急停保留作对照。用户现指定左上档为唯一人工整车停止入口。
     * 当前生效判断在#else；取消拨轮入口不取消后续失联、遥控失效和上板故障联锁。 */
#if 0
    int stop = rc_ok && (out.channel[4] > 300 || out.switch_left == RC_SW_UP);
#else
    int stop = rc_ok && out.switch_left == RC_SW_UP;
#endif
    /* 裁判供电许可按用户要求仅保存在out.output_flags，不参与启停。 */
    BPLowerArmStep(&arm, &peer, link, rc_ok, stop, BPRemoteNeutral(&out), now);
    if (stop)
        out.flags |= BP_ESTOP;
    if (link)
        out.flags |= BP_SYNCED;
    if (arm.phase)
        out.flags |= BP_ENABLE;
    out.arm_epoch = arm.epoch;
    out.reset_id = rezero.id;
    out.reset_phase = rezero.phase;

    SubGetMessage(chassis_feed_sub, &chassis_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    CalcOffsetAngle();
    gimbal_cmd_send.chassis_follow_active = 0;
    chassis_cmd_send.follow_wz_feedforward = 0;
    if (rc_ok)
    {
        /* 来源5fc842d：旧映射只有左下档允许手动底盘，左中视觉且右非中时强制底盘零速。
         * 按用户最新要求停用；当前生效映射在#else，由右开关独立选择底盘输入。
         * 左上停止仍由授权门统一覆盖；左中只选择上板视觉，不抢占右上手动底盘。 */
#if 0
        if (out.switch_right == RC_SW_MID)
            NavigationControlSet();
        else if (out.mode == BP_MODE_MANUAL)
            RemoteControlSet();
        else
            ControlSourceIdleSet();
#else
        if (out.switch_right == RC_SW_MID)
            NavigationControlSet(); // 只有右中档接管USART1导航速度。
        else if (out.switch_right == RC_SW_UP || out.switch_right == RC_SW_DOWN)
            RemoteControlSet(); // 右上手动随动、右下原小陀螺；左中时大Yaw不接受人工横杆。
        else
            ControlSourceIdleSet(); // 非法开关值不产生运动请求。
#endif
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
#endif
