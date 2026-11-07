/* 上板CMD消费CAN2下板快照，不初始化USART3遥控，也不再下发底盘运动命令。
 * 视觉/小云台闭环仍本地运行。所有输入源最后统一通过授权、归中、裁判与热量门控。 */
#include "robot_def.h"
#include "robot_cmd.h"
#include "gimbal.h"
#include "shoot.h"
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_jscope.h"
#include "board_link.h"
#include "nse_board_config.h"
#include <string.h>
#include <math.h>
#define RC_ROCKER_VALUE_MAX 660.0f
#define GIMBAL_YAW_ABS_RANGE 60.0f
static Publisher_t *gimbal_cmd_pub, *shoot_cmd_pub;
static Subscriber_t *gimbal_feed_sub;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
static Gimbal_Upload_Data_s gimbal_fetch_data;
static Shoot_Ctrl_Cmd_s shoot_cmd_send;
/* 以下旧映射临时写入的底盘变量仅兼容既有函数，不发布、不发送到下板。 */
static Chassis_Ctrl_Cmd_s chassis_cmd_send;
static RC_ctrl_t remote_copy[2];
static RC_ctrl_t *rc_data = remote_copy;
static BPUpperArm arm;
static BPThermal heat_budget;
static uint16_t remote_seq, seen_event, action_id;
static uint32_t remote_boot, last_burst_ms;
static uint8_t remote_seen, event_result, was_enabled, vision_seen;
static uint32_t telemetry_vision_seq, telemetry_vision_at;

static float LimitFloat(float value, float min, float max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

/**
 * @brief 对所有输入来源执行目标角软件限位，防止任一输入分支绕过边界。
 * yaw必须在与PID反馈一致的多圈坐标中钳位，不能先转换成[-180,180]单圈角。
 * 到达yaw目标边界时，禁止继续向边界外叠加速度前馈，保留向内返回的前馈。
 * 本函数不修改反馈、PID参数或急停模式；软件目标限位不能代替机械限位。
 */
static void GimbalLimitCommand(void)
{
    gimbal_cmd_send.yaw = LimitFloat(gimbal_cmd_send.yaw, GIMBAL_YAW_ABS_MIN_ANGLE, GIMBAL_YAW_ABS_MAX_ANGLE);
    gimbal_cmd_send.pitch =
        LimitFloat(gimbal_cmd_send.pitch, GIMBAL_PITCH_ABS_MIN_ANGLE, GIMBAL_PITCH_ABS_MAX_ANGLE);

    if ((gimbal_cmd_send.yaw >= GIMBAL_YAW_ABS_MAX_ANGLE && gimbal_cmd_send.yaw_speed_feedforward > 0.0f) ||
        (gimbal_cmd_send.yaw <= GIMBAL_YAW_ABS_MIN_ANGLE && gimbal_cmd_send.yaw_speed_feedforward < 0.0f))
        gimbal_cmd_send.yaw_speed_feedforward = 0.0f;
}

/**
 * @brief 低频打印视觉下发到电控的控制数据。
 *
 * 视觉协议中的角度在 VisionCommitFrame() 中已经从弧度转换为角度，
 * 这里打印的单位因此是 deg/deg/s/deg/s^2。RTT 日志接口不支持 %f，
 * 所有浮点数先用 Float2Str() 转成字符串；静态缓冲区也避免增加任务栈
 * 使用量。视觉约500Hz、CMD约200Hz，日志限为10Hz，避免挤占控制周期。
 */
static void VisionDebugLogInput(const Vision_Recv_Data_s *frame, uint8_t snapshot_ok)
{
    static float last_log_ms;
    static char yaw_str[16], yaw_vel_str[16], yaw_acc_str[16];
    static char pitch_str[16], pitch_vel_str[16], pitch_acc_str[16];
    float now_ms = DWT_GetTimeline_ms();

    if (now_ms - last_log_ms < 100.0f)
        return;
    last_log_ms = now_ms;

    Float2Str(yaw_str, frame->yaw);
    Float2Str(yaw_vel_str, frame->yaw_vel);
    Float2Str(yaw_acc_str, frame->yaw_acc);
    Float2Str(pitch_str, frame->pitch);
    Float2Str(pitch_vel_str, frame->pitch_vel);
    Float2Str(pitch_acc_str, frame->pitch_acc);
    LOGINFO("[VISION_RX] ok=%u online=%u mode=%u yaw=%s yaw_vel=%s yaw_acc=%s "
            "pitch=%s pitch_vel=%s pitch_acc=%s",
            (unsigned int)snapshot_ok, (unsigned int)VisionIsOnline(), (unsigned int)frame->mode, yaw_str,
            yaw_vel_str, yaw_acc_str, pitch_str, pitch_vel_str, pitch_acc_str);
}

static float RCChannelToAngle(int16_t channel, float min_angle, float max_angle)
{
    float ratio = LimitFloat((float)channel / RC_ROCKER_VALUE_MAX, -1.0f, 1.0f);
    return min_angle + (ratio + 1.0f) * 0.5f * (max_angle - min_angle);
}

/**
 * @brief 视觉侧 yaw/pitch 是世界系绝对目标角度，转换到当前云台多圈角附近。
 *        无目标时从丢失时的姿态保持/扫描，不沿用最后一帧视觉目标。
 * @note  VisionCommitFrame 已将视觉协议中的弧度转换为角度。
 */
static void VisionAutoAimSet()
{
    static float scan_pitch = 0.0f;
    static float hold_yaw = 0.0f;
    static int8_t scan_dir = 1;
    static uint8_t had_control = 0u;
    static uint8_t frame_seen = 0u;
    static uint32_t last_frame_id;
    static float last_frame_ms;
    Vision_Recv_Data_s vision_frame = {0};
    uint32_t frame_id = 0u;
    uint8_t snapshot_ok = VisionGetSnapshot(&vision_frame, &frame_id);
    float current_yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    float current_pitch = gimbal_fetch_data.gimbal_imu_data.Roll * GYRO2GIMBAL_DIR_PITCH;
    float now_ms = DWT_GetTimeline_ms();
    uint8_t entering = gimbal_cmd_send.gimbal_mode != GIMBAL_VISION_MODE;

    // 快照成功仅表示复制完整，不能证明帧刚收到。帧号不变时不刷新超时。
    // 从手动切回时保守等待一帧新数据，避免把退出前的旧目标当新指令。
    if (entering)
    {
        frame_seen = 0u;
        last_frame_id = frame_id;
    }
    else if (snapshot_ok && frame_id != last_frame_id)
    {
        last_frame_id = frame_id;
        last_frame_ms = now_ms;
        frame_seen = 1u;
    }
    uint8_t control_active =
        snapshot_ok && frame_seen && VisionIsOnline() &&
        now_ms - last_frame_ms <= VISION_CONTROL_TIMEOUT_MS &&
        (vision_frame.mode == VISION_RX_MODE_CONTROL || vision_frame.mode == VISION_RX_MODE_CONTROL_AND_FIRE);

    if (entering || (had_control && !control_active))
    {
        // 模式切换/目标丢失只捕获一次实际位置；STEP=0 时平稳保持，避免跳回0。
        scan_pitch = current_pitch;
        hold_yaw = current_yaw;
        scan_dir = 1;
    }
    had_control = control_active;

    // 记录视觉实际发送到电控的帧，便于和下面的电机参考值逐项对照。
    VisionDebugLogInput(&vision_frame, snapshot_ok);

    gimbal_cmd_send.gimbal_mode = GIMBAL_VISION_MODE;
    gimbal_cmd_send.yaw_speed_feedforward = 0.0f;

    if (control_active)
    {
        /* SP 协议给的是世界系绝对角：yaw 取当前单圈角附近的最短路径，
         * pitch 直接映射到云台机械符号，不能再叠加当前角度。这样可避免
         * 把绝对角误当增量后形成正反馈和持续自转。 */
        float current_yaw_abs = gimbal_fetch_data.gimbal_imu_data.Yaw;
        float target_yaw_abs = vision_frame.yaw * VISION_YAW_DIR;
        float yaw_error = target_yaw_abs - current_yaw_abs;
        while (yaw_error > 180.0f)
            yaw_error -= 360.0f;
        while (yaw_error < -180.0f)
            yaw_error += 360.0f;
        yaw_error = LimitFloat(yaw_error, -VISION_YAW_ERR_MAX, VISION_YAW_ERR_MAX);
        // 转换后的视觉世界系保留 INS yaw 零位，按最短角差映射到多圈反馈。
        gimbal_cmd_send.yaw = current_yaw + yaw_error;
        gimbal_cmd_send.pitch = vision_frame.pitch * VISION_PITCH_DIR;
        scan_pitch = current_pitch;

        shoot_cmd_send.shoot_mode = SHOOT_ON;
        if (vision_frame.mode == VISION_RX_MODE_CONTROL_AND_FIRE)
        {
            shoot_cmd_send.friction_mode = FRICTION_ON;
            shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
            shoot_cmd_send.shoot_rate = 8.0f;
        }
        else
        {
            shoot_cmd_send.friction_mode = FRICTION_OFF;
            shoot_cmd_send.load_mode = LOAD_STOP;
            shoot_cmd_send.shoot_rate = 0.0f;
        }
    }
    else
    {
        // 无目标/超时时执行电控自身保持/扫描，禁止继续执行旧视觉目标。
        scan_pitch += scan_dir * VISION_SCAN_PITCH_STEP;
        if (scan_pitch >= VISION_SCAN_PITCH_MAX)
        {
            scan_pitch = VISION_SCAN_PITCH_MAX;
            scan_dir = -1;
        }
        else if (scan_pitch <= VISION_SCAN_PITCH_MIN)
        {
            scan_pitch = VISION_SCAN_PITCH_MIN;
            scan_dir = 1;
        }
        gimbal_cmd_send.yaw = hold_yaw;
        gimbal_cmd_send.pitch = scan_pitch;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        shoot_cmd_send.shoot_rate = 0.0f;
    }

    gimbal_cmd_send.pitch =
        LimitFloat(gimbal_cmd_send.pitch, GIMBAL_PITCH_ABS_MIN_ANGLE, GIMBAL_PITCH_ABS_MAX_ANGLE);
    // 通道0/1为视觉目标(deg)，2/3为电控反馈(deg)。pitch 符号相反，
    // 比较通道1和3时需将通道1乘 VISION_PITCH_DIR(-1)。yaw 单/多圈边界需 wrap。
#if GIMBAL_JSCOPE_AXIS == GIMBAL_JSCOPE_OFF
    JScopeSend4(vision_frame.yaw, vision_frame.pitch, current_yaw, current_pitch);
#endif
}

static void RemoteControlSet()
{
    /* 整车模式来自下板，不能再用右开关把导航中位解释成另一个底盘模式。 */
    gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    gimbal_cmd_send.yaw_speed_feedforward = 0.0f;
    // 云台参数,确定云台控制数据
    // 注意:本函数仅在左开关[下]时被调用,视觉自瞄(左开关[中])已在 RobotCMDTask 顶层分发,不在此处理
    { // 2600归中位置统一为0°，不再另取首次手动控制时的IMU角度作为零位。
        /* 现场确认归中/IMU纠偏正常，但遥控左右与期望相反。
         * 仅将左摇杆水平通道反号后生成yaw目标；满杆仍为对称±60°、回中仍为0°。
         * 此处是操作方向映射，不改电机输出极性、IMU反馈或归中零位。
         * 视觉由独立入口生成目标，不经过本映射。 */
        float yaw_target = -GIMBAL_YAW_ABS_RANGE *
                           LimitFloat((float)rc_data[TEMP].rc.rocker_l_ / RC_ROCKER_VALUE_MAX, -1.0f, 1.0f);

        gimbal_cmd_send.yaw = yaw_target;
        gimbal_cmd_send.pitch = RCChannelToAngle(rc_data[TEMP].rc.rocker_l1, GIMBAL_PITCH_ABS_MIN_ANGLE,
                                                 GIMBAL_PITCH_ABS_MAX_ANGLE);
    }
    // 所有输入来源统一在RobotCMDTask发布消息前执行云台软件限位。

    // 底盘参数,目前没有加入小陀螺(调试似乎暂时没有必要),系数需要调整
    chassis_cmd_send.vx = 10.0f * (float)rc_data[TEMP].rc.rocker_r_; // _水平方向
    chassis_cmd_send.vy = 10.0f * (float)rc_data[TEMP].rc.rocker_r1; // 1数值方向

    // 发射参数
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[上],弹舱打开
        ;                                            // 弹舱舵机控制,待添加servo_motor模块,开启
    else
        ; // 弹舱舵机控制,待添加servo_motor模块,关闭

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
    shoot_cmd_send.shoot_rate = 8;
}

void RobotCMDInit(void)
{
    /* USB视觉保留本地，CAN转发遥控不经过虚构的UART/DMA回调。 */
    (void)VisionInit(NULL);
    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    BoardLinkInit(BOARD_UPPER);
}

/* 从线上定宽字段重建遥控输入；只在真实DBUS采样序号前进时更新通道，键鼠字段不消费。 */
static void AdaptRemote(const BPLower *in)
{
    rc_data[TEMP].mouse.x = rc_data[TEMP].mouse.y = 0;
    if (remote_boot != in->boot)
    {
        memset(remote_copy, 0, sizeof(remote_copy));
        remote_boot = in->boot;
        remote_seen = 0;
        seen_event = 0;
    }
    if (remote_seen && !BPSequenceNew(in->remote_seq, remote_seq))
        return;
    remote_seen = 1;
    remote_seq = in->remote_seq;
    rc_data[TEMP].rc.rocker_l_ = in->channel[0];
    rc_data[TEMP].rc.rocker_l1 = in->channel[1];
    rc_data[TEMP].rc.rocker_r_ = in->channel[2];
    rc_data[TEMP].rc.rocker_r1 = in->channel[3];
    rc_data[TEMP].rc.dial = in->channel[4];
    rc_data[TEMP].rc.switch_left = in->switch_left;
    rc_data[TEMP].rc.switch_right = in->switch_right;
}
void RobotCMDTask(void)
{
    BPLower input = {0};
    BPUpper out = {0};
    uint32_t age = 0, now = HAL_GetTick();
    BoardLinkPoll();
    int link = BoardLinkLower(&input, &age);
    if (link)
        AdaptRemote(&input);
    else
        rc_data[TEMP].mouse.x = rc_data[TEMP].mouse.y = 0;
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    int motors_ok = GimbalFeedbackOnline() && ShootFeedbackOnline();
    int local_ok = motors_ok && !ShootFault(); // output_flags只转发/观察，本轮不接入启停。
    int enabled = BPUpperArmStep(&arm, &input, link, age, local_ok);
    BPThermalUpdate(&heat_budget, &input, now);

    /* 每周期先撤销发射意图，防止切模式后遗留上一帧的LOAD_BURSTFIRE/摩擦轮请求。 */
    memset(&shoot_cmd_send, 0, sizeof(shoot_cmd_send));
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    if (enabled)
    {
        if (!was_enabled)
        {
            gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
            gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Roll * GYRO2GIMBAL_DIR_PITCH;
        }
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.shoot_rate = NSE_MAX_SHOOT_RATE;
        if (input.mode == BP_MODE_MANUAL)
            RemoteControlSet();
        else if (input.mode == BP_MODE_VISION)
        {
            if (gimbal_fetch_data.yaw_homed)
                VisionAutoAimSet();
            else
                gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        }
        else
            gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        /* 已批准的人工默认：大Yaw用左横，小Yaw回中心，Pitch仍由左纵/鼠标控制。
         * 视觉目标不经过此人工焦点映射；PID/编码器零位/输出方向保持原参数。 */
        if (input.mode != BP_MODE_VISION && !(input.flags & BP_FOCUS_UPPER))
            gimbal_cmd_send.yaw = 0.0f;
    }
    else
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        gimbal_cmd_send.yaw_speed_feedforward = 0;
        memset(remote_copy, 0, sizeof(remote_copy));
        remote_seen = 0;
    }
    was_enabled = (uint8_t)enabled;
    int fire_ok = enabled && gimbal_fetch_data.yaw_homed && (input.flags & BP_FIRE_PERMIT) &&
                  BPRemoteUsable(&input, age) &&
                  ((input.ref_valid & (BP_REF_STATE | BP_REF_HEAT)) == (BP_REF_STATE | BP_REF_HEAT));
    /* 用户要求先保留原8000兜底转速，下面弹速限制待标定/数据源确认后再开启。
    fire_ok = fire_ok && (input.ref_valid & BP_REF_SPEED_LIMIT) && input.speed_limit_mps > 0
              && NSE_SHOOT_CALIBRATED && calibrated_speed_within_limit;
    */
    shoot_cmd_send.fire_authorized = (uint8_t)fire_ok;
    shoot_cmd_send.fire_count = 0;
    shoot_cmd_send.fire_id = action_id;
    shoot_cmd_send.source_boot = input.boot;
    if (!fire_ok)
    {
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    /* 每发先预留热量，再发一次性执行token。连续发射也按机械完成情况逐发发放，
     * 不依赖“速度转一秒等于几颗”的未校准假设。三连发暂不执行，明确拒绝。 */
    uint8_t count = 0;
    if (link && input.event_kind && input.fire_event != seen_event)
    {
        seen_event = input.fire_event;
        event_result = 2;
        if (fire_ok && shoot_cmd_send.load_mode == LOAD_1_BULLET && ShootCanAccept() &&
            BPThermalReserve(&heat_budget, &input, NSE_HEAT_PER_SHOT, 1))
        {
            count = 1;
            event_result = 1;
        }
    }
    float rate = shoot_cmd_send.shoot_rate;
    if (rate > NSE_MAX_SHOOT_RATE)
        rate = NSE_MAX_SHOOT_RATE;
    if (fire_ok && shoot_cmd_send.load_mode == LOAD_BURSTFIRE && rate > 0 &&
        now - last_burst_ms >= (uint32_t)(1000.0f / rate) && ShootCanAccept() &&
        BPThermalReserve(&heat_budget, &input, NSE_HEAT_PER_SHOT, 1))
    {
        count = 1;
        last_burst_ms = now;
    }
    if (count)
    {
        if (++action_id == 0)
            ++action_id;
        shoot_cmd_send.fire_id = action_id;
        shoot_cmd_send.fire_count = count;
    }
    if (!gimbal_fetch_data.yaw_homed)
    {
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.fire_authorized = 0;
    }
    GimbalLimitCommand();
    PubPushMessage(gimbal_cmd_pub, &gimbal_cmd_send);
    PubPushMessage(shoot_cmd_pub, &shoot_cmd_send);

    /* 红蓝ID只在裁判状态有效时使用；0明确表示未知。实测弹速用于视觉估计，不作为限制。 */
    Enemy_Color_e enemy = 0;
    if ((input.ref_valid & BP_REF_STATE) && input.robot_id)
        enemy = input.robot_id > 100 ? COLOR_RED : COLOR_BLUE;
    float q[4], gyro[3];
    INS_GetSnapshot(q, gyro);
    GimbalYawCenterQuaternion(q, gimbal_fetch_data.yaw_imu_zero);
    VisionSetIMUAltitude(q, gyro);
    VisionSetFlag(enemy, VISION_MODE_AIM,
                  (input.ref_valid & BP_REF_SPEED) ? input.bullet_speed_cms / 100.0f : 0.0f);
    VisionSend();
    out.echo_lower_seq = input.seq;
    out.echo_lower_boot = input.boot;
    out.ack_arm_epoch = arm.epoch;
    if (motors_ok)
        out.status |= BP_U_HEALTHY;
    if (gimbal_fetch_data.yaw_homed)
        out.status |= BP_U_HOMED;
    if (enabled)
        out.status |= BP_U_ENABLED;
    if (arm.safe_seen)
        out.status |= BP_U_SAFE_SEEN;
    if (ShootFault())
    {
        out.status |= BP_U_STOP;
        out.fault = 2;
    }
    Vision_Recv_Data_s telemetry_frame;
    uint32_t telemetry_id;
    if (VisionGetSnapshot(&telemetry_frame, &telemetry_id) &&
        (!vision_seen || telemetry_id != telemetry_vision_seq))
    {
        vision_seen = 1;
        telemetry_vision_seq = telemetry_id;
        telemetry_vision_at = now;
    }
    uint32_t vision_age = vision_seen ? now - telemetry_vision_at : 65535u;
    out.vision_age = (uint16_t)(vision_age > 65535u ? 65535u : vision_age);
    out.vision_seq = (uint16_t)telemetry_vision_seq;
    if (VisionIsOnline() && vision_seen && vision_age <= VISION_CONTROL_TIMEOUT_MS)
        out.status |= BP_U_VISION;
    out.small_yaw_cdeg = (int16_t)(GimbalYawWrapDegrees(gimbal_fetch_data.yaw_motor_single_round_angle -
                                                        GIMBAL_YAW_CENTER_ECD * (360.0f / 8192.0f)) *
                                   100.0f);
    out.pitch_cdeg = (int16_t)(LimitFloat(gimbal_fetch_data.gimbal_imu_data.Roll, -180, 180) * 100.0f);
    out.mode = enabled ? input.mode : BP_MODE_STOP;
    out.ack_fire_event = seen_event;
    out.event_result = event_result;
    out.loader_cycles = ShootCompletedCycles();
    /* 大Yaw自动协作尚未启用；request_valid/速度请求始终为0，对端也拒收非0。 */
    BoardLinkSendUpper(&out);
}
