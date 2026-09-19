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
#define VISION_TRACK_PITCH_RATIO 1.0f  // pitch 跟进比例,值越小越慢
#define VISION_TRACK_YAW_STEP_MAX 3.0f // 每个控制周期 yaw 最大改变量(度),进一步限制突兀修正
#define VISION_TRACK_PITCH_STEP_MAX 3.0f // 每个控制周期 pitch 最大改变量(度),200Hz 下约 300deg/s
/*
 * 视觉目标 α-β 滤波器参数：
 *
 * 小电脑通常只以 30~60Hz 发送目标，而 RobotCMDTask 约以 200Hz 运行。
 * 如果每收到一帧就直接改变目标角，电机会按照视觉帧率一级一级地移动，看起来像“卡顿”。
 * 这里在新视觉帧到来时校正目标角和目标角速度，在两帧之间利用角速度连续预测目标角。
 */
#define VISION_FILTER_ALPHA 0.55f // 位置校正强度：越大越紧跟测量值，越小越平滑但延迟越大
#define VISION_FILTER_BETA 0.10f  // 速度校正强度：越大越容易跟上运动目标，但过大会超前或摆动
#define VISION_FILTER_DT_MIN 0.005f // 视觉帧间隔下限(s)，防止间隔异常小时速度估计被放大
#define VISION_FILTER_DT_MAX 0.10f  // 视觉帧间隔上限(s)，防止长时间丢帧污染速度估计
#define VISION_FILTER_SPEED_MAX 500.0f // 滤波器估计角速度限幅(deg/s)，防止坏帧让云台突然抽动
#define VISION_FILTER_PREDICT_MAX 0.08f // 最多向前预测80ms，超过后不再继续外推

/*
 * 视觉滤波 J-Scope 调试视图，修改下面的数字后重新编译：
 *
 * 1：yaw跟踪总览（手持装甲板左右摆动优先看这个）
 *    signal0 = 视觉原始yaw目标角(deg，多圈化后与IMU处于同一坐标系)
 *    signal1 = α-β滤波并进行帧间预测后的yaw目标角(deg)
 *    signal2 = cmd实际下发给云台的yaw命令(deg，包含单周期限步)
 *    signal3 = 云台IMU实际yaw反馈(deg)
 *
 * 2：yaw滤波器内部状态（总览调不明白时再看）
 *    signal0 = 视觉原始yaw目标角(deg)
 *    signal1 = α校正后、尚未进行帧间外推的yaw状态(deg)
 *    signal2 = 滤波器估计的目标yaw角速度(deg/s)
 *    signal3 = 最近两帧视觉数据的间隔(ms)
 *
 * 3：pitch跟踪总览（手持装甲板上下摆动时看）
 *    signal0 = 视觉原始pitch目标角(deg)
 *    signal1 = α-β滤波并进行帧间预测后的pitch目标角(deg)
 *    signal2 = cmd实际下发给云台的pitch命令(deg)
 *    signal3 = 云台IMU实际pitch反馈(deg)
 *
 * 注意：J-Scope RTT通道只能有一个发送方。启用这里以后，motor_task中的PID波形发送必须关闭。
 */
#define VISION_FILTER_JSCOPE_VIEW 1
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

/**
 * @brief 视觉自瞄目标解算
 *        有目标时按视觉误差闭环跟踪;无目标时仅 pitch 在限位内扫描,yaw 保持当前方向
 *        本函数只生成 gimbal_cmd_send.yaw/pitch 与模式,具体电机控制由 gimbal 应用执行
 * @note  新版 SP 协议直接提供目标 yaw/pitch 角度，模块层已经从弧度转换为角度。
 *
 */
static void VisionAutoAimSet()
{
    static float scan_pitch = 0.0f; // 扫描累积的 pitch 目标(度)
    static int8_t scan_dir = 1;     // 扫描方向,1 上 / -1 下
    static uint8_t filter_inited = 0; // 0表示刚进入自瞄/刚重新识别目标，需要初始化滤波器
    static uint32_t last_frame_id = 0; // 上一次处理过的视觉帧编号，用于判断是否来了新帧
    static float last_frame_time = 0.0f; // 上一帧被滤波器处理时的时间(s)
    static float yaw_filtered = 0.0f;   // 滤波器保存的目标yaw单圈绝对角(deg)
    static float pitch_filtered = 0.0f; // 滤波器保存的目标pitch绝对角(deg)
    static float yaw_velocity = 0.0f;   // 根据多帧目标位置估计的yaw角速度(deg/s)
    static float pitch_velocity = 0.0f; // 根据多帧目标位置估计的pitch角速度(deg/s)
    static float vision_frame_dt = 0.0f; // 最近两帧有效视觉数据的间隔(s)，仅用于调试观察

    /*
     * 串口回调可能随时更新视觉数据，不能在下面的计算中一直读取共享结构体。
     * VisionGetSnapshot 会复制出一份完整且前后一致的本地数据，避免读到一半旧、一半新的帧。
     */
    Vision_Recv_s vision_frame; // 当前控制周期使用的视觉数据副本
    uint32_t frame_id = 0;      // 该数据副本对应的视觉帧编号
    uint8_t snapshot_ok = VisionGetSnapshot(&vision_frame, &frame_id); // 1表示快照读取成功
    float now = DWT_GetTimeline_s(); // 当前时间，用来计算真实视觉帧间隔
    float current_yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    float current_yaw_abs = gimbal_fetch_data.gimbal_imu_data.Yaw;
    // pitch 命令必须与 GimbalTask 中 pitch_angle_feed 使用同一坐标系。
    // 当前反馈为 Roll * GYRO2GIMBAL_DIR_PITCH（机械向上为正），不能直接使用原始 Roll。
    float current_pitch = gimbal_fetch_data.gimbal_imu_data.Roll * GYRO2GIMBAL_DIR_PITCH;

    gimbal_cmd_send.gimbal_mode = GIMBAL_VISION_MODE;
    gimbal_cmd_send.yaw_speed_feedforward = 0.0f;

    // 仅在视觉在线且抓到目标时跟踪,否则回退到哨兵扫描(避免离线/坏帧导致自转)
    if (snapshot_ok &&
        (vision_frame.mode == VISION_RX_MODE_CONTROL ||
         vision_frame.mode == VISION_RX_MODE_CONTROL_AND_FIRE) &&
        VisionIsOnline())
    {
        // SP 回传的是绝对目标角；角速度用于补偿当前控制周期的通信延迟。
        float target_yaw_abs = vision_frame.yaw +
                               vision_frame.yaw_vel * VISION_YAW_LEAD_TIME;
        float vis_pitch = vision_frame.pitch +
                          vision_frame.pitch_vel * VISION_YAW_LEAD_TIME;
        // 原始误差不做角度环绕和最大误差限幅，仅用于 J-Scope 观察。
        float vis_yaw_raw = target_yaw_abs - current_yaw_abs;
        // 控制误差先环绕到 [-180, 180]，随后再执行 VISION_YAW_ERR_MAX 限幅。
        float vis_yaw = WrapAngle180(vis_yaw_raw * VISION_YAW_DIR);

        /* 原始单圈yaw转换到当前IMU多圈角附近，避免J-Scope曲线在±180°处跳变360°。 */
        float target_yaw_multiturn = current_yaw + WrapAngle180(target_yaw_abs - current_yaw_abs);

        /*
         * α-β 滤波分为三步：
         * 1. 按上一帧估计的角速度，预测目标现在应该到达的角度；
         * 2. 用视觉实测角度减去预测角度，得到预测残差；
         * 3. 用 α 修正目标角，用 β 修正目标角速度。
         *
         * 注意：只有 frame_id 改变时才进行校正，确保同一视觉帧不会被200Hz任务重复使用。
         */
        if (!filter_inited)
        {
            // 第一次识别到目标时直接使用测量角，速度从0开始，避免旧目标的滤波状态残留。
            yaw_filtered = target_yaw_abs;
            pitch_filtered = vis_pitch;
            yaw_velocity = 0.0f;
            pitch_velocity = 0.0f;
            last_frame_time = now;
            last_frame_id = frame_id;
            filter_inited = 1;
        }
        else if (frame_id != last_frame_id)
        {
            // 新视觉帧距离上一帧的实际时间。异常的过短/过长间隔会被限制。
            float dt = LimitFloat(now - last_frame_time, VISION_FILTER_DT_MIN, VISION_FILTER_DT_MAX);
            vision_frame_dt = dt;

            // 预测：预测角 = 上一帧滤波角 + 估计角速度 × 帧间隔。
            float yaw_prediction = yaw_filtered + yaw_velocity * dt;
            float pitch_prediction = pitch_filtered + pitch_velocity * dt;

            // 残差 = 视觉测量角 - 预测角。yaw必须处理±180°边界，避免过零时误判为跳变360°。
            float yaw_residual = WrapAngle180(target_yaw_abs - yaw_prediction);
            float pitch_residual = vis_pitch - pitch_prediction;

            // α校正角度：保留一部分预测值，同时吸收一部分最新视觉测量。
            yaw_filtered = yaw_prediction + VISION_FILTER_ALPHA * yaw_residual;
            pitch_filtered = pitch_prediction + VISION_FILTER_ALPHA * pitch_residual;

            // β校正速度：如果测量总在预测前方，就逐渐提高估计速度；反之逐渐降低。
            yaw_velocity += VISION_FILTER_BETA * yaw_residual / dt;
            pitch_velocity += VISION_FILTER_BETA * pitch_residual / dt;

            // 坏帧会产生很大的残差，因此必须限制估计角速度。
            yaw_velocity = LimitFloat(yaw_velocity, -VISION_FILTER_SPEED_MAX, VISION_FILTER_SPEED_MAX);
            pitch_velocity = LimitFloat(pitch_velocity, -VISION_FILTER_SPEED_MAX, VISION_FILTER_SPEED_MAX);

            // 保存本帧编号和时间，使这一帧不会在下个200Hz控制周期被重复校正。
            last_frame_time = now;
            last_frame_id = frame_id;
        }

        /*
         * RobotCMDTask 比视觉帧率高，所以多数控制周期不会收到新帧。
         * 此时根据估计速度在两帧之间连续外推目标角，使下发目标不再呈阶梯状。
         * predict_dt 最大限制为80ms，丢帧太久后保持最后预测位置，不让目标无限跑远。
         */
        float predict_dt = LimitFloat(now - last_frame_time, 0.0f, VISION_FILTER_PREDICT_MAX);
        float target_yaw_filtered = yaw_filtered + yaw_velocity * predict_dt;
        float target_pitch_filtered = pitch_filtered + pitch_velocity * predict_dt;

        // 把滤波、预测后的目标yaw重新换算为相对当前云台的最短控制误差。
        vis_yaw_raw = target_yaw_filtered - current_yaw_abs;
        vis_yaw = WrapAngle180(vis_yaw_raw * VISION_YAW_DIR);

        if (vis_yaw > VISION_YAW_ERR_MAX)
            vis_yaw = VISION_YAW_ERR_MAX;
        else if (vis_yaw < -VISION_YAW_ERR_MAX)
            vis_yaw = -VISION_YAW_ERR_MAX;
        //if (vis_yaw > -VISION_YAW_DEADBAND && vis_yaw < VISION_YAW_DEADBAND)
            //vis_yaw = 0.0f;

        // yaw 用“目标绝对方位 - 当前单圈 yaw”的最短误差驱动,
        // 最终参考值仍落在多圈 yaw 链路上,与 gimbal 的 IMU 反馈保持一致.
        gimbal_cmd_send.yaw = current_yaw + LimitStep(vis_yaw, VISION_TRACK_YAW_RATIO, VISION_TRACK_YAW_STEP_MAX);
         /*
         * J-Scope RTT channel order:
         *   signal0: target_yaw_abs (deg, single-turn)
         *   signal1: current_yaw_abs (deg, single-turn)
         *   signal2: vis_yaw (deg, limited by VISION_YAW_ERR_MAX)
         *   signal3: vis_yaw_raw (deg, before angle wrapping and all limiting)
         */
        // JScopeSend4(target_yaw_abs,
        //             current_yaw_abs,
        //             vis_yaw,
        //             vis_yaw_raw);

        // pitch 同样由位置解算得到,再做限步平滑.
        float pitch_error = target_pitch_filtered - current_pitch;
        gimbal_cmd_send.pitch = current_pitch + LimitStep(pitch_error, VISION_TRACK_PITCH_RATIO, VISION_TRACK_PITCH_STEP_MAX);

        /*
         * 在cmd的200Hz控制周期中发送视觉跟踪波形。
         * 预测yaw也转换到当前多圈角附近，这样四条曲线可以直接叠加比较。
         */
        float target_yaw_filtered_multiturn = current_yaw + WrapAngle180(target_yaw_filtered - current_yaw_abs);
#if VISION_FILTER_JSCOPE_VIEW == 1
        JScopeSend4(target_yaw_multiturn,
                    target_yaw_filtered_multiturn,
                    gimbal_cmd_send.yaw,
                    current_yaw);
#elif VISION_FILTER_JSCOPE_VIEW == 2
        JScopeSend4(target_yaw_multiturn,
                    current_yaw + WrapAngle180(yaw_filtered - current_yaw_abs),
                    yaw_velocity,
                    vision_frame_dt * 1000.0f);
#elif VISION_FILTER_JSCOPE_VIEW == 3
        JScopeSend4(vis_pitch,
                    target_pitch_filtered,
                    gimbal_cmd_send.pitch,
                    current_pitch);
#endif

        /*
         * 临时切换为 pitch 调试波形，确认视觉目标、控制反馈和命令是否一致：
         *   signal0: vis_pitch（视觉解算目标角，deg）
         *   signal1: current_pitch（PID 实际坐标系反馈，deg）
         *   signal2: pitch_error（限步前误差，deg）
         *   signal3: pitch command（限步后的命令，deg）
         */
        // 视觉解算调试暂时关闭；当前由 MotorControlTask 发送 pitch 串级 PID 波形。
        // JScopeSend4(vis_pitch,
        //             current_pitch,
        //             pitch_error,
        //             gimbal_cmd_send.pitch);
        // 复位扫描基准,使丢失目标后从当前位置继续扫描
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
        // 丢失目标或视觉离线后清除滤波器；下一次抓到目标时从新目标重新初始化。
        filter_inited = 0;
        yaw_velocity = 0.0f;
        pitch_velocity = 0.0f;
        vision_frame_dt = 0.0f;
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
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        shoot_cmd_send.shoot_rate = 0.0f;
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

    // 云台参数,确定云台控制数据
    // 注意:本函数仅在左开关[下]时被调用,视觉自瞄(左开关[中])已在 RobotCMDTask 顶层分发,不在此处理
    // 左侧开关状态为[下],或视觉未识别到目标,纯遥控器拨杆控制
    if (switch_is_down(rc_data[TEMP].rc.switch_left) ||
        vision_recv_data->mode == VISION_RX_MODE_IDLE)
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
    // 控制链路把 -Roll 定义为机械 pitch 正方向；发给视觉的 pitch 必须使用同一符号，
    // 否则上位机姿态补偿方向相反，目标到达画面中心后 z 误差仍不能正确收敛。
    // 注意:发给小电脑的 yaw 用单圈有界 Yaw(对应 COD 的 INS_Info.Yaw_Angle),不能用多圈 YawTotalAngle,
    // 否则小电脑算出的 yaw 误差不收敛,会导致云台持续自转
    VisionSetAltitude(gimbal_fetch_data.gimbal_imu_data.Yaw,
                      gimbal_fetch_data.gimbal_imu_data.Pitch,
                      gimbal_fetch_data.gimbal_imu_data.Roll * GYRO2GIMBAL_DIR_PITCH,
                      gimbal_fetch_data.yaw_vel,
                      gimbal_fetch_data.pitch_vel);//有些时候roll和pitch的相反的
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
}
