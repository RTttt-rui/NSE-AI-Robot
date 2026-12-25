#include "runtime_support.h"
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
#include "stability_control.h"
NSEHealthSnapshot nse_health;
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
static NSERezeroUpper rezero;
static BPThermal heat_budget;
static uint16_t remote_seq, seen_event, action_id;
static uint32_t remote_boot, last_burst_ms;
static uint8_t remote_seen, event_result, was_enabled, vision_seen;
static uint32_t telemetry_vision_seq, telemetry_vision_at;
static Vision_Fire_Event_s vision_fire_snapshot;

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
    float yaw_limit_center = 0.0f;
    /* 新实现：自瞄模式且已归中时，大Yaw可任意多圈旋转，小Yaw机械中心随IMU总角移动；
     * 由当前反馈计算小Yaw机械中心在相对IMU坐标系下的位置并围绕其±60°钳位。 */
    if (gimbal_cmd_send.gimbal_mode == GIMBAL_VISION_MODE && gimbal_fetch_data.yaw_homed)
    {
        float small_yaw_mech_deg = GimbalYawWrapDegrees(
            gimbal_fetch_data.yaw_motor_single_round_angle -
            GIMBAL_YAW_CENTER_ECD * (360.0f / 8192.0f)) * GIMBAL_YAW_ENCODER_TO_IMU_DIR;
        float center = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle - small_yaw_mech_deg;
        if (isfinite(center))
            yaw_limit_center = center;
    }
    const float yaw_min = yaw_limit_center + GIMBAL_YAW_ABS_MIN_ANGLE;
    const float yaw_max = yaw_limit_center + GIMBAL_YAW_ABS_MAX_ANGLE;
    gimbal_cmd_send.yaw = LimitFloat(gimbal_cmd_send.yaw, yaw_min, yaw_max);
    gimbal_cmd_send.pitch =
        LimitFloat(gimbal_cmd_send.pitch, GIMBAL_PITCH_ABS_MIN_ANGLE, GIMBAL_PITCH_ABS_MAX_ANGLE);

    if ((gimbal_cmd_send.yaw >= yaw_max && gimbal_cmd_send.yaw_speed_feedforward > 0.0f) ||
        (gimbal_cmd_send.yaw <= yaw_min && gimbal_cmd_send.yaw_speed_feedforward < 0.0f))
        gimbal_cmd_send.yaw_speed_feedforward = 0.0f;
    if ((gimbal_cmd_send.pitch >= GIMBAL_PITCH_ABS_MAX_ANGLE &&
         gimbal_cmd_send.pitch_speed_feedforward > 0.0f) ||
        (gimbal_cmd_send.pitch <= GIMBAL_PITCH_ABS_MIN_ANGLE &&
         gimbal_cmd_send.pitch_speed_feedforward < 0.0f))
        gimbal_cmd_send.pitch_speed_feedforward = 0.0f;
    /* 新增角加速度前馈同样不能在软件目标边界继续向外推动。 */
    if ((gimbal_cmd_send.yaw >= yaw_max && gimbal_cmd_send.yaw_target_acceleration > 0.0f) ||
        (gimbal_cmd_send.yaw <= yaw_min && gimbal_cmd_send.yaw_target_acceleration < 0.0f))
        gimbal_cmd_send.yaw_target_acceleration = 0.0f;
}

/* 来源bda395c：原GimbalLimitCommand完整保留作对照。
 * 停用原因：仅围绕上电零位±60°钳位，大Yaw旋转超过60°后会把小Yaw错误拉回；
 * 当前生效实现见上方GimbalLimitCommand。 */
#if 0 /* bda395c */
static void GimbalLimitCommand(void)
{
    gimbal_cmd_send.yaw = LimitFloat(gimbal_cmd_send.yaw, GIMBAL_YAW_ABS_MIN_ANGLE, GIMBAL_YAW_ABS_MAX_ANGLE);
    gimbal_cmd_send.pitch =
        LimitFloat(gimbal_cmd_send.pitch, GIMBAL_PITCH_ABS_MIN_ANGLE, GIMBAL_PITCH_ABS_MAX_ANGLE);

    if ((gimbal_cmd_send.yaw >= GIMBAL_YAW_ABS_MAX_ANGLE && gimbal_cmd_send.yaw_speed_feedforward > 0.0f) ||
        (gimbal_cmd_send.yaw <= GIMBAL_YAW_ABS_MIN_ANGLE && gimbal_cmd_send.yaw_speed_feedforward < 0.0f))
        gimbal_cmd_send.yaw_speed_feedforward = 0.0f;
    if ((gimbal_cmd_send.pitch >= GIMBAL_PITCH_ABS_MAX_ANGLE &&
         gimbal_cmd_send.pitch_speed_feedforward > 0.0f) ||
        (gimbal_cmd_send.pitch <= GIMBAL_PITCH_ABS_MIN_ANGLE &&
         gimbal_cmd_send.pitch_speed_feedforward < 0.0f))
        gimbal_cmd_send.pitch_speed_feedforward = 0.0f;
    /* 新增角加速度前馈同样不能在软件目标边界继续向外推动。 */
    if ((gimbal_cmd_send.yaw >= GIMBAL_YAW_ABS_MAX_ANGLE && gimbal_cmd_send.yaw_target_acceleration > 0.0f) ||
        (gimbal_cmd_send.yaw <= GIMBAL_YAW_ABS_MIN_ANGLE && gimbal_cmd_send.yaw_target_acceleration < 0.0f))
        gimbal_cmd_send.yaw_target_acceleration = 0.0f;
}
#endif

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
    /* 来源0cd590d旧值：static float last_frame_ms;
     * 原按CMD首次观察时间续期；现按eabc876使用接收层同帧HAL时间戳。 */
    Vision_Recv_Data_s vision_frame = {0};
    uint32_t frame_id = 0u;
    uint32_t rx_tick_ms = 0u;
    /* 旧调用：VisionGetSnapshot(&vision_frame, &frame_id)；兼容接口仍保留。 */
    /* 来源d27cb77：VisionGetTimedSnapshot(&vision_frame, &frame_id, &rx_tick_ms)。
     * 当前读取同帧事件，避免CMD周期之间的1->2->1丢失开火请求。 */
    uint8_t snapshot_ok = VisionGetFireSnapshot(&vision_frame, &frame_id, &rx_tick_ms, &vision_fire_snapshot);
    float current_yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    float current_pitch = gimbal_fetch_data.gimbal_imu_data.Roll * GYRO2GIMBAL_DIR_PITCH;
    /* 旧值：float now_ms = DWT_GetTimeline_ms(); 现与接收时间戳使用同一HAL时基。 */
    uint32_t now_ms = HAL_GetTick();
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
        /* 来源0cd590d旧实现：last_frame_ms = now_ms; 观察旧帧不能延长其有效期。 */
        frame_seen = 1u;
    }
    uint8_t control_active =
        snapshot_ok && frame_seen && VisionIsOnline() &&
        /* 原条件：now_ms - last_frame_ms <= VISION_CONTROL_TIMEOUT_MS */
        now_ms - rx_tick_ms <= VISION_CONTROL_TIMEOUT_MS &&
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
    gimbal_cmd_send.pitch_speed_feedforward = 0.0f;
    gimbal_cmd_send.vision_control_valid = 0u;
    gimbal_cmd_send.yaw_target_acceleration = 0.0f;
    gimbal_cmd_send.pitch_target_acceleration = 0.0f;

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
        /* 来源外部eabc876：yaw_vel接收时已由rad/s转成deg/s。
         * 直接使用视觉目标速度；合法0保持0，不回退到位置差分。
         * 当前IMU速度内环使用rad/s，因此方向/增益/限幅后再换算。 */
        if (isfinite(vision_frame.yaw_vel))
        {
            /* 来源ef61d93旧式独立限幅保留对照；当前仅在显式开关开启时限速。 */
#if 0 /* NSE_YAW_FF_LIMIT_180_EF61D93 */
            float ff_deg_s = LimitFloat(vision_frame.yaw_vel * VISION_YAW_FF_DIR * VISION_YAW_FF_K,
                                       -VISION_YAW_FF_MAX, VISION_YAW_FF_MAX);
#else
            float ff_deg_s = vision_frame.yaw_vel * VISION_YAW_FF_DIR * VISION_YAW_FF_K;
#if VISION_YAW_FF_LIMIT_ENABLE
            ff_deg_s = LimitFloat(ff_deg_s, -VISION_YAW_FF_MAX, VISION_YAW_FF_MAX);
#endif
#endif
            float ff_rad_s = ff_deg_s * 0.01745329252f;
            if (isfinite(ff_rad_s))
                gimbal_cmd_send.yaw_speed_feedforward = ff_rad_s;
        }
        if (isfinite(vision_frame.pitch_vel))
        {
            float ff_rad_s = vision_frame.pitch_vel * VISION_PITCH_DIR * 0.01745329252f;
            if (isfinite(ff_rad_s))
                gimbal_cmd_send.pitch_speed_feedforward = ff_rad_s;
        }
        gimbal_cmd_send.yaw_target_acceleration = isfinite(vision_frame.yaw_acc) ?
            vision_frame.yaw_acc * VISION_YAW_DIR * 0.01745329252f : 0.0f;
        gimbal_cmd_send.pitch_target_acceleration = isfinite(vision_frame.pitch_acc) ?
            vision_frame.pitch_acc * VISION_PITCH_DIR * 0.01745329252f : 0.0f;
        gimbal_cmd_send.vision_rx_tick_ms = rx_tick_ms;
        gimbal_cmd_send.vision_control_valid = 1u;
        scan_pitch = current_pitch;

        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        /* 新增可选策略：control_active已限定mode=1/2，两者都走原连发调度。
         * 来源4da5a4e的三发映射保留在#else，仍为默认生效实现。 */
#if VISION_SHOOT_POLICY == VISION_SHOOT_MODE12_BURST
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
#else /* VISION_SHOOT_MODE2_THREE_SHOT */
        /* 有效mode=1允许已接收的三槽动作继续；是否启动由新事件token决定。
         * mode=0/超时仍走下方LOAD_STOP，不放宽实际停止语义。 */
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
#endif
        shoot_cmd_send.shoot_rate = SHOOT_DEFAULT_RATE;
#if 0 /* NSE_VISION_LEVEL_FIRE_D27CB77：旧持续连发映射，现生效实现见上方。 */
        if (vision_frame.mode == VISION_RX_MODE_CONTROL_AND_FIRE)
        {
            shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
            shoot_cmd_send.shoot_rate = 8.0f;
        }
        else
        {
            shoot_cmd_send.load_mode = LOAD_STOP;
            shoot_cmd_send.shoot_rate = 0.0f;
        }
#endif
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
        shoot_cmd_send.friction_mode = FRICTION_ON;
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

/* 只消费事件，不积压。失效/恢复/换会话/动作完成时同步基线，旧事件不得补射。 */
static uint8_t VisionFireRequest(uint8_t permitted, uint32_t now)
{
    static uint32_t seen_sequence, last_cycles, source_boot;
    static uint8_t ready;
    uint32_t cycles = ShootCompletedCycles();
    uint8_t valid = permitted && gimbal_cmd_send.vision_control_valid &&
                    shoot_cmd_send.load_mode == LOAD_3_BULLET;
    if (!valid || !ready || source_boot != shoot_cmd_send.source_boot || cycles != last_cycles)
    {
        seen_sequence = vision_fire_snapshot.sequence;
        source_boot = shoot_cmd_send.source_boot;
        last_cycles = cycles;
        ready = valid;
        return 0;
    }
    if (vision_fire_snapshot.sequence == seen_sequence)
        return 0;
    seen_sequence = vision_fire_snapshot.sequence;
    return now - vision_fire_snapshot.rx_tick_ms <= VISION_CONTROL_TIMEOUT_MS && ShootCanAccept();
}

static void RemoteControlSet()
{
    /* 整车模式来自下板，不能再用右开关把导航中位解释成另一个底盘模式。 */
    /* 来源3719544：gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
     * 原模式保持上次归中捕获的IMU方向，底盘转动/IMU漂移后会离开机械中心。
     * 当前左下只切换小Yaw机械保持，原摇杆/Pitch/发射映射继续在本函数执行。 */
    gimbal_cmd_send.gimbal_mode = GIMBAL_MECHANICAL_MODE;
    gimbal_cmd_send.yaw_speed_feedforward = 0.0f;
    // 云台参数,确定云台控制数据
    // 注意:本函数仅在左开关[下]时被调用,视觉自瞄(左开关[中])已在 RobotCMDTask 顶层分发,不在此处理
    { // 配置的机械归中位置统一为0°，不再另取首次手动控制时的IMU角度作为零位。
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
    /* 来源d27cb77：shoot_cmd_send.shoot_rate = 8；现按用户要求7槽/秒。 */
    shoot_cmd_send.shoot_rate = SHOOT_DEFAULT_RATE;
}

void RobotCMDInit(void)
{
    /* USB视觉保留本地，CAN转发遥控不经过虚构的UART/DMA回调。 */
    (void)VisionInit(NULL);
    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    NSECheckTask(gimbal_cmd_pub);
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    NSECheckTask(gimbal_feed_sub);
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    NSECheckTask(shoot_cmd_pub);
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
/* 预转许可独立于归中/开火/热预算，但保留总急停、控制失联和台架禁发。
 * 上电收到有效手动/视觉控制后可预转；不要求拨轮或开火授权。 */
static uint8_t FrictionRunAllowed(const BPLower *input, int link, uint32_t age)
{
    return link && BPRemoteUsable(input, age) &&
           (input->mode == BP_MODE_MANUAL || input->mode == BP_MODE_VISION) &&
           !(input->flags & (BP_ESTOP | BP_LOWER_FAULT)) && !GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE;
}

void RobotCMDTask(void)
{
    BPLower input = {0};
    BPUpper out = {0};
    uint32_t age = 0, now = HAL_GetTick();
    BoardLinkPoll();
    int link = BoardLinkLower(&input, &age);
#if !DISABLE_LOG_SYSTEM
    /* 以主控任务的观察周期计数，区分板间快照缺失与快照中的遥控数据失效。 */
    static uint32_t health_log_ms, link_missing_polls, remote_invalid_polls;
    if (!link)
        ++link_missing_polls;
    else if (!BPRemoteUsable(&input, age))
        ++remote_invalid_polls;
    if (now - health_log_ms >= 1000u)
    {
        LOGINFO("[RC_HEALTH] t=%u link=%u seq=%u rc_age_ms=%u link_miss=%u rc_bad=%u",
                (unsigned int)now, (unsigned int)link, (unsigned int)input.remote_seq,
                (unsigned int)input.remote_age, (unsigned int)link_missing_polls,
                (unsigned int)remote_invalid_polls);
        /* 四项均为开机以来相邻两次任务开始的最大间隔，单位 us。 */
        LOGINFO("[TASK_HEALTH] t=%u gap_us=%u/%u/%u/%u exec_max_us=%u/%u/%u/%u overrun=%u/%u/%u/%u stack_free_words=%u/%u/%u/%u heap=%u heap_min=%u fault=%08x/%u",
                (unsigned int)now, (unsigned int)nse_task_metrics[0].max_period_us,
                (unsigned int)nse_task_metrics[1].max_period_us,
                (unsigned int)nse_task_metrics[2].max_period_us,
                (unsigned int)nse_task_metrics[3].max_period_us,
                (unsigned int)nse_task_metrics[0].max_execution_us,
                (unsigned int)nse_task_metrics[1].max_execution_us,
                (unsigned int)nse_task_metrics[2].max_execution_us,
                (unsigned int)nse_task_metrics[3].max_execution_us,
                (unsigned int)nse_task_metrics[0].overruns,
                (unsigned int)nse_task_metrics[1].overruns,
                (unsigned int)nse_task_metrics[2].overruns,
                (unsigned int)nse_task_metrics[3].overruns,
                (unsigned int)nse_task_metrics[0].stack_free_words,
                (unsigned int)nse_task_metrics[1].stack_free_words,
                (unsigned int)nse_task_metrics[2].stack_free_words,
                (unsigned int)nse_task_metrics[3].stack_free_words,
                (unsigned int)nse_heap_free, (unsigned int)nse_heap_min,
                (unsigned int)nse_fault_record.magic, (unsigned int)nse_fault_record.fault_kind);
        health_log_ms = now;
        link_missing_polls = 0;
        remote_invalid_polls = 0;
    }
#endif
    if (link)
        AdaptRemote(&input);
    else
        rc_data[TEMP].mouse.x = rc_data[TEMP].mouse.y = 0;
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    int motors_ok = GimbalFeedbackOnline();
    int shooter_ok = ShootFeedbackOnline() && !ShootFault();
    int local_ok = motors_ok; // output_flags只转发/观察，本轮不接入启停。
    NSERezeroAxes rezero_axes = {
        .valid = (uint8_t)(motors_ok && INS_IsValid()),
        .home = (uint8_t)(rezero.id && gimbal_fetch_data.rezero_home_id == rezero.id),
        .still = (uint8_t)(isfinite(gimbal_fetch_data.yaw_vel) &&
                           fabsf(gimbal_fetch_data.yaw_vel) < RZ_AXIS_SPEED_RAD_S * 57.2957795f &&
                           isfinite(gimbal_fetch_data.pitch_vel) &&
                           fabsf(gimbal_fetch_data.pitch_vel) < RZ_AXIS_SPEED_RAD_S * 57.2957795f &&
                           isfinite(gimbal_fetch_data.gimbal_imu_data.Gyro[1]) &&
                           fabsf(gimbal_fetch_data.gimbal_imu_data.Gyro[1]) < RZ_AXIS_SPEED_RAD_S &&
                           isfinite(gimbal_fetch_data.gimbal_imu_data.Gyro[2]) &&
                           fabsf(gimbal_fetch_data.gimbal_imu_data.Gyro[2]) < RZ_AXIS_SPEED_RAD_S),
        .fault = (uint8_t)(!motors_ok || !INS_IsValid() || gimbal_fetch_data.rezero_fault),
    };
    int rezero_safe = link && BPRemoteUsable(&input, age) &&
        input.switch_left == RC_SW_UP && BPRemoteNeutral(&input) &&
        !(input.flags & BP_LOWER_FAULT);
    uint32_t previous_rezero_id = rezero.id;
    uint8_t ins_rezero_failed = previous_rezero_id && INSRezeroTakeFailure(previous_rezero_id);
    INSRezeroState ins_rezero = previous_rezero_id ? INSRezeroGetState(previous_rezero_id) : INS_REZERO_IDLE;
    NSERezeroUpperStep(&rezero, now, rezero_safe, input.boot,
                       input.reset_id, input.reset_phase, rezero_axes,
                       ins_rezero_failed ? RZ_INS_FAILED : (uint8_t)ins_rezero);
    if (rezero.id && rezero.phase >= RZ_SAMPLE && rezero.phase <= RZ_RELEASE)
        INSRezeroRequest(rezero.id);
    if (rezero.id && rezero.phase == RZ_RELEASE)
        INSRezeroCommit(rezero.id);
    if (previous_rezero_id && rezero.id != previous_rezero_id)
        INSRezeroCancel(previous_rezero_id);
    int enabled = BPUpperArmStep(&arm, &input, link, age, local_ok);
    /* 来源a61df64：原实现在link==0时仍传全零input调用BPThermalUpdate，会清零本地估算热量并改写source_boot；
     * 当前仅在链路有效时更新热量，见#else。 */
#if 0
    BPThermalUpdate(&heat_budget, &input, now);
#else
    if (link)
        BPThermalUpdate(&heat_budget, &input, now);
#endif

    /* 每周期先撤销发射意图，防止切模式后遗留上一帧的LOAD_BURSTFIRE/摩擦轮请求。 */
    memset(&shoot_cmd_send, 0, sizeof(shoot_cmd_send));
    /* 诊断有效位每周期重置，只有同周期有效视觉分支能置位。 */
    gimbal_cmd_send.vision_control_valid = 0u;
    gimbal_cmd_send.pitch_speed_feedforward = 0.0f;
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
        /* 来源d27cb77原默认NSE_MAX_SHOOT_RATE；只调整本次两种发射入口的名义射频。 */
        shoot_cmd_send.shoot_rate = SHOOT_DEFAULT_RATE;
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
        gimbal_cmd_send.pitch_speed_feedforward = 0.0f;
        memset(remote_copy, 0, sizeof(remote_copy));
        remote_seen = 0;
    }
    if (NSERezeroActive(rezero.phase))
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_REZERO_MODE;
        gimbal_cmd_send.reset_id = rezero.id;
        gimbal_cmd_send.reset_phase = rezero.phase;
        gimbal_cmd_send.yaw_speed_feedforward = 0.0f;
        gimbal_cmd_send.pitch_speed_feedforward = 0.0f;
        gimbal_cmd_send.yaw_target_acceleration = 0.0f;
        gimbal_cmd_send.pitch_target_acceleration = 0.0f;
    }
    else
    {
        gimbal_cmd_send.reset_id = 0;
        gimbal_cmd_send.reset_phase = RZ_IDLE;
    }
    was_enabled = (uint8_t)enabled;
#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
    int fire_ok = 0; // 台架固件统一走已有发射失能路径。
#else /* 来源04a05d5：普通固件沿用原授权。 */
    int fire_ok = enabled && shooter_ok && gimbal_fetch_data.yaw_homed && (input.flags & BP_FIRE_PERMIT) &&
                  BPRemoteUsable(&input, age) &&
                  ((input.ref_valid & (BP_REF_STATE | BP_REF_HEAT)) == (BP_REF_STATE | BP_REF_HEAT));
#endif
    uint16_t fire_inhibit = 0u;
    if (!enabled) fire_inhibit |= 1u;
    if (!shooter_ok) fire_inhibit |= 2u;
    if (!gimbal_fetch_data.yaw_homed) fire_inhibit |= 4u;
    if (!(input.flags & BP_FIRE_PERMIT)) fire_inhibit |= 8u;
    if (!BPRemoteUsable(&input, age)) fire_inhibit |= 16u;
    if (!(input.ref_valid & BP_REF_STATE)) fire_inhibit |= 32u;
    if (!(input.ref_valid & BP_REF_HEAT)) fire_inhibit |= 64u;
    if (GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE) fire_inhibit |= 128u;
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
        /* 视觉预转不依赖开火许可；拨盘仍由fire_authorized独立禁止。 */
        uint8_t vision_friction = enabled && input.mode == BP_MODE_VISION &&
                                  gimbal_fetch_data.yaw_homed && shooter_ok &&
                                  !GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE;
        shoot_cmd_send.shoot_mode = vision_friction ? SHOOT_ON : SHOOT_OFF;
        shoot_cmd_send.friction_mode = vision_friction ? FRICTION_ON : FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    /* 来源d27cb77：三连发仍不执行、连发按8槽换算。
     * 当前视觉事件一次预留三发再发位置token；遥控连发逐周期预留一发，
     * 令牌仍只允许对应周期的速度动作，实际机械换算见ShootTask。 */
    uint8_t count = 0;
    static uint32_t thermal_reserve_attempts, thermal_reserve_rejects;
    int thermal_reserved = 0;
    if (VisionFireRequest((uint8_t)fire_ok, now))
    {
        ++thermal_reserve_attempts;
        thermal_reserved = BPThermalReserve(&heat_budget, &input, NSE_HEAT_PER_SHOT, 3);
        if (!thermal_reserved)
            ++thermal_reserve_rejects;
    }
    if (thermal_reserved)
        count = 3;
    if (link && input.event_kind && input.fire_event != seen_event)
    {
        seen_event = input.fire_event;
        event_result = 2;
        if (fire_ok && shoot_cmd_send.load_mode == LOAD_1_BULLET && ShootCanAccept())
        {
            ++thermal_reserve_attempts;
            if (BPThermalReserve(&heat_budget, &input, NSE_HEAT_PER_SHOT, 1))
            {
                count = 1;
                event_result = 1;
            }
            else
                ++thermal_reserve_rejects;
        }
    }
    float rate = shoot_cmd_send.shoot_rate;
    if (rate > NSE_MAX_SHOOT_RATE)
        rate = NSE_MAX_SHOOT_RATE;
    if (fire_ok && shoot_cmd_send.load_mode == LOAD_BURSTFIRE && rate > 0 &&
        now - last_burst_ms >= (uint32_t)(1000.0f / rate) && ShootCanAccept())
    {
        ++thermal_reserve_attempts;
        if (BPThermalReserve(&heat_budget, &input, NSE_HEAT_PER_SHOT, 1))
        {
            count = 1;
            last_burst_ms = now;
        }
        else
            ++thermal_reserve_rejects;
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
    /* 来源9567be1：friction_mode继承拨轮/视觉/禁火分支，拨盘故障会联停摩擦轮。
     * 当前仅在此处最终决定预转；上方shoot_mode/fire_authorized仍只约束拨盘。 */
    shoot_cmd_send.friction_mode = FrictionRunAllowed(&input, link, age) ? FRICTION_ON : FRICTION_OFF;
    /* 2026-11-28新增发射许可诊断；只观察最终命令，不改变授权/热量/归中条件。 */
#if !DISABLE_LOG_SYSTEM
    /* 在发布点记录最终 STOP 的来源；公共保护可能覆盖本轮模式命令。 */
    static uint8_t previous_stop_mode;
    static const char *previous_stop_reason;
    static uint32_t last_stop_log_ms;
    const char *stop_reason = NULL;
    if (shoot_cmd_send.load_mode == LOAD_STOP)
    {
        if (!enabled)
            stop_reason = "board_disabled";
        else if (!fire_ok)
            stop_reason = "protection_stop";
        else if (input.mode == BP_MODE_MANUAL)
            stop_reason = "manual_stop_request";
        else if (input.mode == BP_MODE_VISION)
            stop_reason = "vision_stop_request";
        else
            stop_reason = "default_stop";
    }
    /* 来源：上一版工作区仅在 stop_reason 或 mode 变化时打印：
     * if (stop_reason && (stop_reason != previous_stop_reason || input.mode != previous_stop_mode))
     * 持续停止时接入 RTT 会错过原因，现由下方条件每 500 ms 补报。 */
    if (stop_reason && (stop_reason != previous_stop_reason || input.mode != previous_stop_mode ||
                        now - last_stop_log_ms >= 500u))
    {
        last_stop_log_ms = now;
        LOGINFO("[LOAD_STOP] t=%u reason=%s mode=%u en=%u link=%u rc=%u",
                (unsigned int)now, stop_reason, (unsigned int)input.mode,
                (unsigned int)enabled, (unsigned int)link, (unsigned int)(link && BPRemoteUsable(&input, age)));
    }
    previous_stop_reason = stop_reason;
    previous_stop_mode = input.mode;
    static uint32_t shoot_gate_log_ms;
    if (now - shoot_gate_log_ms >= 500u)
    {
        shoot_gate_log_ms = now;
        LOGINFO("[SHOOT_GATE] t=%u mode=%u en=%u link=%u age=%u rc=%u home=%u ready=%u permit=%u ref=%u inhibit=%u fire=%u heat=%u lim=%u est=%u margin=%d reserve=%u reject=%u dial=%d bench=%u",
                (unsigned int)now, (unsigned int)input.mode, (unsigned int)enabled,
                (unsigned int)link, (unsigned int)age, (unsigned int)BPRemoteUsable(&input, age),
                (unsigned int)gimbal_fetch_data.yaw_homed, (unsigned int)shooter_ok,
                (unsigned int)!!(input.flags & BP_FIRE_PERMIT), (unsigned int)input.ref_valid,
                (unsigned int)fire_inhibit, (unsigned int)fire_ok, (unsigned int)input.heat,
                (unsigned int)input.heat_limit, (unsigned int)heat_budget.estimated,
                (int)input.heat_limit - (int)heat_budget.estimated,
                (unsigned int)thermal_reserve_attempts, (unsigned int)thermal_reserve_rejects,
                (int)rc_data[TEMP].rc.dial,
                (unsigned int)GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE);
        LOGINFO("[LOAD_CMD] t=%u dial=%d sw=%u/%u rc_seq=%u rc_age=%u link_age=%u mode=%u cmd=%u/%u/%u auth=%u token=%u count=%u home=%u/%u rz=%u:%u fault=%u reset=%u:%u heat_seq=%u ref=%u",
                (unsigned int)now, (int)input.channel[4], (unsigned int)input.switch_left,
                (unsigned int)input.switch_right, (unsigned int)input.remote_seq,
                (unsigned int)input.remote_age, (unsigned int)age, (unsigned int)input.mode,
                (unsigned int)shoot_cmd_send.shoot_mode, (unsigned int)shoot_cmd_send.friction_mode,
                (unsigned int)shoot_cmd_send.load_mode, (unsigned int)shoot_cmd_send.fire_authorized,
                (unsigned int)shoot_cmd_send.fire_id, (unsigned int)shoot_cmd_send.fire_count,
                (unsigned int)gimbal_fetch_data.yaw_homed, (unsigned int)gimbal_fetch_data.yaw_home_state,
                (unsigned int)gimbal_fetch_data.rezero_home_id, (unsigned int)rezero.id,
                (unsigned int)gimbal_fetch_data.rezero_fault, (unsigned int)rezero.phase,
                (unsigned int)input.reset_phase, (unsigned int)input.heat_seq,
                (unsigned int)input.ref_valid);
    }
#endif
    /* 底座牵连角速度前馈：下板上报大Yaw平台IMU Gyro[2]（mdeg/s），换算rad/s后写入既有字段。 */
    gimbal_cmd_send.chassis_rotate_wz = 0.0f;
#if GIMBAL_BASE_WZ_FF_ENABLE
    if (link && enabled && !NSERezeroActive(rezero.phase))
    {
        float base_wz_rad_s = (float)input.base_wz_mdeg_s * (0.01745329252f * 0.001f) *
                              GIMBAL_BASE_WZ_FF_DIR * GIMBAL_BASE_WZ_FF_K;
        if (isfinite(base_wz_rad_s))
            gimbal_cmd_send.chassis_rotate_wz =
                LimitFloat(base_wz_rad_s, -GIMBAL_BASE_WZ_FF_MAX_RAD_S, GIMBAL_BASE_WZ_FF_MAX_RAD_S);
    }
#endif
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
    if (!shooter_ok)
    {
        out.fault |= BP_FAULT_SHOOTER; // 发射故障只禁火，下板不得据此停止整车。
    }
    if (!motors_ok) {out.fault |= BP_FAULT_GIMBAL;out.status |= BP_U_STOP;}
    nse_health.tick=now;nse_health.link_age_ms=age;
    nse_health.gimbal_ready=(uint8_t)motors_ok;nse_health.shooter_ready=(uint8_t)shooter_ok;
    nse_health.enabled=(uint8_t)enabled;nse_health.faults=out.fault;
    nse_health.inhibit=(!link?NSE_INHIBIT_LINK:0u)|(!BPRemoteUsable(&input,age)?NSE_INHIBIT_REMOTE:0u)|
        (!motors_ok?NSE_INHIBIT_GIMBAL:0u)|(!shooter_ok?NSE_INHIBIT_SHOOTER:0u)|
        (!gimbal_fetch_data.yaw_homed?NSE_INHIBIT_HOME:0u)|(!enabled?NSE_INHIBIT_AUTH:0u)|
        ((input.ref_valid&3u)!=3u?NSE_INHIBIT_HEAT:0u);
    if(nse_health.mode!=input.mode){nse_health.previous_mode=nse_health.mode;nse_health.transitions++;}
    nse_health.mode=input.mode;nse_health.pitch_target=gimbal_cmd_send.pitch;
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
    if (enabled && input.mode == BP_MODE_VISION && gimbal_fetch_data.yaw_homed &&
        gimbal_cmd_send.vision_control_valid)
        out.status |= BP_U_VISION_TARGET;
    out.small_yaw_cdeg = (int16_t)(GimbalYawWrapDegrees(gimbal_fetch_data.yaw_motor_single_round_angle -
                                                        GIMBAL_YAW_CENTER_ECD * (360.0f / 8192.0f)) *
                                   100.0f);
    out.pitch_cdeg = (int16_t)(LimitFloat(gimbal_fetch_data.gimbal_imu_data.Roll, -180, 180) * 100.0f);
    out.mode = enabled ? input.mode : BP_MODE_STOP;
    out.ack_fire_event = seen_event;
    out.event_result = event_result;
    out.loader_cycles = ShootCompletedCycles();
    out.reset_id = rezero.id;
    out.reset_phase = rezero.phase;
    /* 大Yaw自动协作尚未启用；request_valid/速度请求始终为0，对端也拒收非0。 */
    BoardLinkSendUpper(&out);
}


/* =============================================================================
 * 历史完整源码留存（只供对照，不参与当前编译）
 * 来源：CAN2改造前提交6d6860f，原路径：NSEonLu/application/cmd/robot_cmd.c
 * 当前生效实现位于本文件上方。按用户要求保留过去代码，不用删除代替停用。
 * 该区是历史快照；若要恢复旧方案，需要同时核对协议、角色、接口和构建，不能单独启用。
 * ============================================================================= */
#if 0 /* NSE_LEGACY_SNAPSHOT_6D6860F_BEGIN */
// app
#include "robot_def.h"
#include "robot_cmd.h"
#include "gimbal.h" // 与gimbal共享JScope输出选择，避免视觉/电机波形混发
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_jscope.h"

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360
#define RC_ROCKER_VALUE_MAX 660.0f
#define GIMBAL_YAW_ABS_RANGE 60.0f // 遥控目标映射范围；最终仍受robot_def.h中的yaw软件限位约束
// yaw/pitch软件限位统一在robot_def.h调整，由GimbalLimitCommand发布前执行。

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

static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
static Vision_Recv_Data_s *vision_recv_data; // 视觉接收数据指针,初始化时返回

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

static float LimitFloat(float value, float min, float max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

/**
 * @brief 对所有输入来源执行目标角软件限位，防止键鼠累加或其他输入绕过边界。
 * yaw必须在与PID反馈一致的多圈坐标中钳位，不能先转换成[-180,180]单圈角。
 * 到达yaw目标边界时，禁止继续向边界外叠加速度前馈，保留向内返回的前馈。
 * 本函数不修改反馈、PID参数或急停模式；软件目标限位不能代替机械限位。
 */
static void GimbalLimitCommand(void)
{
    gimbal_cmd_send.yaw = LimitFloat(gimbal_cmd_send.yaw,
                                    GIMBAL_YAW_ABS_MIN_ANGLE,
                                    GIMBAL_YAW_ABS_MAX_ANGLE);
    gimbal_cmd_send.pitch = LimitFloat(gimbal_cmd_send.pitch,
                                      GIMBAL_PITCH_ABS_MIN_ANGLE,
                                      GIMBAL_PITCH_ABS_MAX_ANGLE);

    if ((gimbal_cmd_send.yaw >= GIMBAL_YAW_ABS_MAX_ANGLE &&
         gimbal_cmd_send.yaw_speed_feedforward > 0.0f) ||
        (gimbal_cmd_send.yaw <= GIMBAL_YAW_ABS_MIN_ANGLE &&
         gimbal_cmd_send.yaw_speed_feedforward < 0.0f))
        gimbal_cmd_send.yaw_speed_feedforward = 0.0f;
    if ((gimbal_cmd_send.pitch >= GIMBAL_PITCH_ABS_MAX_ANGLE &&
         gimbal_cmd_send.pitch_speed_feedforward > 0.0f) ||
        (gimbal_cmd_send.pitch <= GIMBAL_PITCH_ABS_MIN_ANGLE &&
         gimbal_cmd_send.pitch_speed_feedforward < 0.0f))
        gimbal_cmd_send.pitch_speed_feedforward = 0.0f;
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
            (unsigned int)snapshot_ok,
            (unsigned int)VisionIsOnline(),
            (unsigned int)frame->mode,
            yaw_str, yaw_vel_str, yaw_acc_str,
            pitch_str, pitch_vel_str, pitch_acc_str);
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
    uint8_t control_active = snapshot_ok && frame_seen && VisionIsOnline() &&
        now_ms - last_frame_ms <= VISION_CONTROL_TIMEOUT_MS &&
        (vision_frame.mode == VISION_RX_MODE_CONTROL ||
         vision_frame.mode == VISION_RX_MODE_CONTROL_AND_FIRE);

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
    gimbal_cmd_send.pitch_speed_feedforward = 0.0f;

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

    gimbal_cmd_send.pitch = LimitFloat(gimbal_cmd_send.pitch,
                                       GIMBAL_PITCH_ABS_MIN_ANGLE,
                                       GIMBAL_PITCH_ABS_MAX_ANGLE);
    // 通道0/1为视觉目标(deg)，2/3为电控反馈(deg)。pitch 符号相反，
    // 比较通道1和3时需将通道1乘 VISION_PITCH_DIR(-1)。yaw 单/多圈边界需 wrap。
#if GIMBAL_JSCOPE_AXIS == GIMBAL_JSCOPE_OFF
    JScopeSend4(vision_frame.yaw, vision_frame.pitch, current_yaw, current_pitch);
#endif
}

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
    rc_data = RemoteControlInit(&huart3); // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
#if defined(VISION_USE_VCP)
    /*
     * 视觉通信使用USB CDC，不再占用USART1。使用支持数据传输的USB线
     * 连接MCU USB Device/OTG接口即可：PA11为USB D-，PA12为USB D+。
     * 详细接线和电脑端使用说明见 bsp/usb/bsp_usb.md。
     */
    vision_recv_data = VisionInit(NULL);
#else
    vision_recv_data = VisionInit(&huart1); // UART视觉通信
#endif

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

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
    angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
#if YAW_ECD_GREATER_THAN_4096                               // 如果大于180度
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
#else // 小于180度
    if (angle > YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
#endif
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{
    // 控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?
    if (switch_is_down(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[下],底盘跟随云台
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        gimbal_cmd_send.yaw_speed_feedforward = 0.0f;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[中],底盘和云台分离,底盘保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
        gimbal_cmd_send.yaw_speed_feedforward = 0.0f;
    }
    else if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        // 右上用于解除急停时也明确选自由模式，不能继续沿用ZERO_FORCE。
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
        gimbal_cmd_send.yaw_speed_feedforward = 0.0f;
    }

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
        gimbal_cmd_send.pitch = RCChannelToAngle(rc_data[TEMP].rc.rocker_l1,
                                                 GIMBAL_PITCH_ABS_MIN_ANGLE,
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

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    // 键鼠入口也必须选择闭环模式，不能继承上次急停的零力矩状态。
    gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    gimbal_cmd_send.yaw_speed_feedforward = 0.0f;

    chassis_cmd_send.vx = rc_data[TEMP].key[KEY_PRESS].w * 300 - rc_data[TEMP].key[KEY_PRESS].s * 300; // 系数待测
    chassis_cmd_send.vy = rc_data[TEMP].key[KEY_PRESS].s * 300 - rc_data[TEMP].key[KEY_PRESS].d * 300;

    // 只在键鼠入口抑制归中期间的累加，不能在发布前清掉遥控器摇杆目标。
    if (gimbal_fetch_data.yaw_homed)
        gimbal_cmd_send.yaw += (float)rc_data[TEMP].mouse.x / 660 * 10; // 系数待测
    else
        gimbal_cmd_send.yaw = 0.0f;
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
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    // 遥控器右侧开关为[上],恢复正常运行
    if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
    }
}

/* 机器人核心控制任务约200Hz；读取最新完整帧，视觉500Hz时允许覆盖中间帧。 */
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
    // 纯底盘调试：没有云台反馈时，底盘坐标系和遥控坐标系直接对齐
    // chassis_cmd_send.offset_angle = 0.0f;
    CalcOffsetAngle();
    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试/键鼠/视觉自瞄
    if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下],遥控器控制
        RemoteControlSet();
    else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
        MouseKeySet();
    else if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[中],视觉自瞄
    {
        if (gimbal_fetch_data.yaw_homed)
            VisionAutoAimSet();
        else
            // 保持使能以完成归中；完成后首次进入VISION会等待一帧新目标。
            gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况
    if (!gimbal_fetch_data.yaw_homed)
    {
        // 归中期间固定底盘、禁止发射；保留摇杆yaw目标，便于观察输入。
        // gimbal应用负责归中时接管电机目标，READY后立即执行请求。
        // 不覆盖gimbal_mode，ZERO_FORCE急停仍优先。
        gimbal_cmd_send.yaw_speed_feedforward = 0.0f;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        shoot_cmd_send.shoot_rate = 0.0f;
    }
    GimbalLimitCommand(); // 所有输入共用yaw/pitch边界，避免绕过某个输入分支的局部限位

    // 原始INS q/gyro使用同一采样快照；先对齐2600零位，再由发送接口完成安装坐标转换。
    // 上行 yaw 左正、pitch 抬枪为负，与转换后的 q 一致；速度来自 INS(rad/s)，
    // 不使用方向未标定的编码器速度。禁止用欧拉角重建 q 或直接访问 packed float。
    float vision_quaternion[4], vision_gyro[3];
    INS_GetSnapshot(vision_quaternion, vision_gyro);
    GimbalYawCenterQuaternion(vision_quaternion, gimbal_fetch_data.yaw_imu_zero);
    VisionSetIMUAltitude(vision_quaternion, vision_gyro);
    float vision_bullet_speed = (float)chassis_fetch_data.bullet_speed;
    if (vision_bullet_speed < 1.0f)
        vision_bullet_speed = (float)shoot_cmd_send.bullet_speed;
    VisionSetFlag(chassis_fetch_data.enemy_color, VISION_MODE_AIM, vision_bullet_speed);
    VisionSend();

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
}

#endif /* NSE_LEGACY_SNAPSHOT_6D6860F_END */

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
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
#endif
