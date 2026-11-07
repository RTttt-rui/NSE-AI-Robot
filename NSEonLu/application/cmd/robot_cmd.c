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
