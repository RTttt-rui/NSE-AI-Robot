// app
#include "robot_def.h"
#include "robot_cmd.h"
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
#include <math.h>

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360
#define RC_ROCKER_VALUE_MAX 660.0f
#define GIMBAL_YAW_ABS_RANGE 180.0f     // 左摇杆水平打满对应归中点左右各180度,覆盖单圈
#define RAD_TO_DEG 57.295779513f
#define VISION_TRACK_YAW_RATIO 1.0f    // yaw 跟随比例,过大容易过度和来回摆,减小后会更稳
#define VISION_TRACK_PITCH_RATIO 0.30f  // pitch 跟进比例,值越小越慢
#define VISION_TRACK_YAW_STEP_MAX 3.0f // 每个控制周期 yaw 最大改变量(度),进一步限制突兀修正
#define VISION_TRACK_PITCH_STEP_MAX 1.5f // 每个控制周期 pitch 最大改变量(度),200Hz 下约 300deg/s
// GIMBAL_PITCH_ABS_MIN/MAX_ANGLE 已移至 robot_def.h,与其他视觉自瞄参数集中管理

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
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
static Vision_Send_s vision_send_data;  // 视觉发送数据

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

static float RCChannelToAngle(int16_t channel, float min_angle, float max_angle)
{
    float ratio = LimitFloat((float)channel / RC_ROCKER_VALUE_MAX, -1.0f, 1.0f);
    return min_angle + (ratio + 1.0f) * 0.5f * (max_angle - min_angle);
}

static float LimitStep(float error, float ratio, float step_max)
{
    float step = error * ratio;
    return LimitFloat(step, -step_max, step_max);
}

static float WrapAngle180(float angle)
{
    while (angle > 180.0f)
        angle -= 360.0f;
    while (angle < -180.0f)
        angle += 360.0f;
    return angle;
}

static void VisionYawDebugLog(float x, float y, float target_yaw_abs, float yaw_error, float current_yaw_abs, float cmd_yaw)
{
    static uint16_t log_div = 0;
    char x_str[24];
    char y_str[24];
    char target_yaw_abs_str[24];
    char yaw_error_str[24];
    char current_yaw_abs_str[24];
    char cmd_yaw_str[24];
    const char *side = "C";

    if (++log_div < 40)
        return;
    log_div = 0;

    if (y > 0.001f)
        side = "L";
    else if (y < -0.001f)
        side = "R";

    Float2Str(x_str, x);
    Float2Str(y_str, y);
    Float2Str(target_yaw_abs_str, target_yaw_abs);
    Float2Str(yaw_error_str, yaw_error);
    Float2Str(current_yaw_abs_str, current_yaw_abs);
    Float2Str(cmd_yaw_str, cmd_yaw);
    LOGINFO("[vision_yaw] side=%s x=%s y=%s target=%s err=%s cur=%s cmd=%s",
            side,
            x_str,
            y_str,
            target_yaw_abs_str,
            yaw_error_str,
            current_yaw_abs_str,
            cmd_yaw_str);
}

/**
 * @brief 视觉自瞄目标解算
 *        有目标时按视觉误差闭环跟踪;无目标时仅 pitch 在限位内扫描,yaw 保持当前方向
 *        本函数只生成 gimbal_cmd_send.yaw/pitch 与模式,具体电机控制由 gimbal 应用执行
 * @note  当前按视觉坐标定义使用位置:
 *        x 为前后,y 为左右,z 为上下;
 *        因此 yaw 误差由 atan2(y, x) 解算,pitch 误差由 atan2(z, sqrt(x^2+y^2)) 解算
 *        vision_recv_data->yaw 是目标自身朝向,这里不直接用于云台瞄准
 *        若目标左右方向相反,调整 VISION_YAW_DIR;若目标整体指向背面,调整 VISION_XY_VECTOR_DIR.
 *
 */
static void VisionAutoAimSet()
{
    static float scan_pitch = 0.0f; // 扫描累积的 pitch 目标(度)
    static int8_t scan_dir = 1;     // 扫描方向,1 上 / -1 下
    float current_yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    float current_yaw_abs = gimbal_fetch_data.gimbal_imu_data.Yaw;
    float current_pitch = gimbal_fetch_data.gimbal_imu_data.Roll; // 在单片机中roll和pitch的定义是相反的,所以这里用roll代替pitch

    gimbal_cmd_send.gimbal_mode = GIMBAL_VISION_MODE;
    gimbal_cmd_send.yaw_speed_feedforward = 0.0f;

    // 仅在视觉在线且抓到目标时跟踪,否则回退到哨兵扫描(避免离线/坏帧导致自转)
    //if (vision_recv_data->tracking && VisionIsOnline())
    if (vision_recv_data->tracking)
    {
        // 当前默认按“视觉已做 IMU 补偿”的坐标使用:
        // x=前后,y=左右,atan2(y, x) 得到目标在稳定系下的绝对方位角(单圈),
        // 再减去当前 IMU 单圈 yaw 得最短误差,最后把误差叠加到多圈 yaw 目标上.
        // z=上下,所以俯仰角用 atan2(z, sqrt(x^2+y^2)).
        // 协议里的 yaw 是目标自身姿态,不是云台误差,这里不直接使用.
        // The received horizontal vector currently points 180 degrees away from the aiming direction.
        // Flip both components first; VISION_YAW_DIR only selects the yaw sign convention.
        float target_x = vision_recv_data->x * VISION_XY_VECTOR_DIR;
        float target_y = vision_recv_data->y * VISION_XY_VECTOR_DIR;
        float target_yaw_abs = atan2f(target_y * VISION_YAW_DIR, target_x) * RAD_TO_DEG;
        float vis_yaw = WrapAngle180(target_yaw_abs - current_yaw_abs);
        float dist_xy = sqrtf(vision_recv_data->x * vision_recv_data->x +
                              vision_recv_data->y * vision_recv_data->y);
        float vis_pitch = gimbal_fetch_data.gimbal_imu_data.Roll; // 在单片机中roll和pitch的定义是相反的,所以这里用roll代替pitch

        if (dist_xy > 0.001f)
            vis_pitch = atan2f(vision_recv_data->z, dist_xy) * RAD_TO_DEG;

        if (vis_yaw > VISION_YAW_ERR_MAX)
            vis_yaw = VISION_YAW_ERR_MAX;
        else if (vis_yaw < -VISION_YAW_ERR_MAX)
            vis_yaw = -VISION_YAW_ERR_MAX;
        //if (vis_yaw > -VISION_YAW_DEADBAND && vis_yaw < VISION_YAW_DEADBAND)
            //vis_yaw = 0.0f;

        // yaw 用“目标绝对方位 - 当前单圈 yaw”的最短误差驱动,
        // 最终参考值仍落在多圈 yaw 链路上,与 gimbal 的 IMU 反馈保持一致.
        gimbal_cmd_send.yaw = current_yaw + LimitStep(vis_yaw, VISION_TRACK_YAW_RATIO, VISION_TRACK_YAW_STEP_MAX);
        VisionYawDebugLog(target_x,
                          target_y,
                          target_yaw_abs,
                          vis_yaw,
                          current_yaw_abs,
                          gimbal_cmd_send.yaw);

        // pitch 同样由位置解算得到,再做限步平滑.
        float pitch_error = vis_pitch - current_pitch;
        gimbal_cmd_send.pitch = current_pitch + LimitStep(pitch_error, VISION_TRACK_PITCH_RATIO, VISION_TRACK_PITCH_STEP_MAX);
        // 复位扫描基准,使丢失目标后从当前位置继续扫描
        scan_pitch = current_pitch;
    }
    else
    {
        // 无目标/视觉离线:哨兵自瞄扫描,pitch 在限位间往复,直到视觉再次抓到目标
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
        gimbal_cmd_send.pitch = scan_pitch;
        // 无目标时 yaw 保持当前指向,不旋转
        gimbal_cmd_send.yaw = current_yaw;
    }

    // pitch 软件限位,防止超出机械行程
    gimbal_cmd_send.pitch = LimitFloat(gimbal_cmd_send.pitch, GIMBAL_PITCH_ABS_MIN_ANGLE, GIMBAL_PITCH_ABS_MAX_ANGLE);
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
   rc_data = RemoteControlInit(&huart3);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    vision_recv_data = VisionInit(&huart1); // 视觉通信串口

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

    // 云台参数,确定云台控制数据
    // 注意:本函数仅在左开关[下]时被调用,视觉自瞄(左开关[中])已在 RobotCMDTask 顶层分发,不在此处理
    // 左侧开关状态为[下],或视觉未识别到目标,纯遥控器拨杆控制
    if (switch_is_down(rc_data[TEMP].rc.switch_left) || !vision_recv_data->tracking)
    { // 左摇杆绝对角度控制: 以初始化时IMU陀螺仪角度为零点,通道值直接映射到云台目标角度
        static uint8_t yaw_imu_zero_inited = 0;
        static float yaw_imu_zero;

        if (!yaw_imu_zero_inited)
        {
            yaw_imu_zero = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
            yaw_imu_zero_inited = 1;
        }

        float yaw_target = yaw_imu_zero +
                           GIMBAL_YAW_ABS_RANGE * LimitFloat((float)rc_data[TEMP].rc.rocker_l_ / RC_ROCKER_VALUE_MAX, -1.0f, 1.0f);

        gimbal_cmd_send.yaw = yaw_target;
        gimbal_cmd_send.pitch = RCChannelToAngle(rc_data[TEMP].rc.rocker_l1,
                                                 GIMBAL_PITCH_ABS_MIN_ANGLE,
                                                 GIMBAL_PITCH_ABS_MAX_ANGLE);
    }
    // 云台软件限位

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
    gimbal_cmd_send.yaw_speed_feedforward = 0.0f;

    chassis_cmd_send.vx = rc_data[TEMP].key[KEY_PRESS].w * 300 - rc_data[TEMP].key[KEY_PRESS].s * 300; // 系数待测
    chassis_cmd_send.vy = rc_data[TEMP].key[KEY_PRESS].s * 300 - rc_data[TEMP].key[KEY_PRESS].d * 300;

    gimbal_cmd_send.yaw += (float)rc_data[TEMP].mouse.x / 660 * 10; // 系数待测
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
    // 纯底盘调试：没有云台反馈时，底盘坐标系和遥控坐标系直接对齐
    // chassis_cmd_send.offset_angle = 0.0f;
    CalcOffsetAngle();
    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试/键鼠/视觉自瞄
    if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下],遥控器控制
        RemoteControlSet();
    else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
        MouseKeySet();
    else if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[中],视觉自瞄
        VisionAutoAimSet();

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    // 设置视觉发送数据,将云台 IMU 姿态与敌方颜色/弹速发给小电脑(对应 COD 的 MiniPC_Task 发送)
    // VisionSetAltitude() 内部负责 deg->rad 以及本板 IMU roll/pitch 与视觉协议字段对调.
    // 注意:发给小电脑的 yaw 用单圈有界 Yaw(对应 COD 的 INS_Info.Yaw_Angle),不能用多圈 YawTotalAngle,
    // 否则小电脑算出的 yaw 误差不收敛,会导致云台持续自转
    VisionSetAltitude(gimbal_fetch_data.gimbal_imu_data.Yaw,
                      gimbal_fetch_data.gimbal_imu_data.Pitch,
                      gimbal_fetch_data.gimbal_imu_data.Roll);
    VisionSetFlag(chassis_fetch_data.enemy_color, VISION_MODE_AIM, chassis_fetch_data.bullet_speed);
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

    /*
     * J-Scope RTT channel order:
     *   signal0: yaw target (deg, multi-turn)
     *   signal1: yaw feedback (deg, multi-turn)
     *   signal2: pitch target (deg)
     *   signal3: pitch feedback (deg; MCU Roll is the gimbal pitch axis)
     */
    JScopeSend4(gimbal_cmd_send.yaw,
                gimbal_fetch_data.gimbal_imu_data.YawTotalAngle,
                gimbal_cmd_send.pitch,
                gimbal_fetch_data.gimbal_imu_data.Roll);
}
