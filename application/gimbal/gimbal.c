#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "motor_task.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_jscope.h"
#include "arm_math.h"

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DJIMotorInstance *yaw_motor, *pitch_motor;

static float yaw_speed_feedforward = 0.0f; // yaw 速度前馈,视觉模式下由小电脑 v_yaw 回传注入
static float pitch_gravity_comp = 0.0f; // pitch 重力补偿前馈量,每周期由 GimbalPitchGravityComp 更新
static float pitch_angle_feed = 0.0f;   // pitch 角度反馈镜像,乘 GYRO2GIMBAL_DIR_PITCH 修正方向
static float pitch_speed_feed = 0.0f;   // pitch 角速度反馈镜像,乘 GYRO2GIMBAL_DIR_PITCH 修正方向

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

// static BMI088Instance *bmi088; // 云台IMU

/**
 * @brief pitch串级PID波形；在电机任务完成PID计算后采样。
 * signal0/1：角度环目标/反馈(deg)，当前反馈为INS.Roll，抬枪正。
 * signal2/3：速度环目标/反馈(rad/s)，当前反馈为带方向系数的Gyro[1]。
 * 使用PID内部Ref/Measure，观察实际闭环输入，不使用视觉原始pitch或编码器速度。
 * 这里不输出电流；pitch最终输出反向不改变这些目标/反馈的符号。
 */
void GimbalJScopeSendPitch(void)
{
    if (pitch_motor == NULL)
        return;
    JScopeSend4(pitch_motor->motor_controller.angle_PID.Ref,
                pitch_motor->motor_controller.angle_PID.Measure,
                pitch_motor->motor_controller.speed_PID.Ref,
                pitch_motor->motor_controller.speed_PID.Measure);
}

/**
 * @brief yaw串级PID波形，通道顺序与pitch相同，便于切轴后沿用JScope配置。
 * signal0/1：角度环目标/反馈(deg)，使用IMU多圈YawTotalAngle，左转正。
 * signal2/3：速度环目标/反馈(rad/s)，当前反馈为Gyro[2]；目标包含已启用的速度前馈。
 * 一次只注册一个轴，禁止与pitch函数或CMD视觉波形同时向RTT通道1发送。
 */
void GimbalJScopeSendYaw(void)
{
    if (yaw_motor == NULL)
        return;
    JScopeSend4(yaw_motor->motor_controller.angle_PID.Ref,
                yaw_motor->motor_controller.angle_PID.Measure,
                yaw_motor->motor_controller.speed_PID.Ref,
                yaw_motor->motor_controller.speed_PID.Measure);
}

/**
 * @brief pitch 重力补偿前馈,由 COD 哨兵自瞄的 Compensation 移植
 *        公式 t = m*g*r*cos(theta+phi),theta 为当前 pitch 角,phi 为水平零位偏置
 *        标定前 GIMBAL_WEIGHT 等为 0,等效关闭;标定后填入实测值
 *        结果写入 pitch_gravity_comp,经 current_feedforward_ptr 注入 pitch 电机电流前馈通道
 *
 */
static void GimbalPitchGravityComp()
{
    // pitch 角度转弧度,IMU 反馈单位为度
    float pitch_rad = gimba_IMU_data->Roll * 0.01745329f;
    pitch_gravity_comp = GIMBAL_WEIGHT * 9.8f * GIMBAL_MOMENT_ARM * arm_cos_f32(GIMBAL_OFFSET_ANGLE + pitch_rad);
}

/**
 * @brief 低频打印云台任务实际交给 DJI 电机控制器的数据。
 *
 * gimbal_cmd_recv 是 cmd 应用发布、云台任务订阅到的目标；
 * motor_controller.pid_ref 是 DJIMotorSetRef() 写入的最终外环参考值。
 * 两者和 IMU/编码器反馈同时打印，可直接判断视觉指令在哪一层发生了
 * 符号、单位或限幅变化。Float2Str() 避免 LOGINFO 使用不支持的 %f，
 * 静态字符串缓冲区避免额外占用实时任务栈；日志频率限制为 10 Hz。
 */
static void GimbalDebugLogControl()
{
    static float last_log_ms;
    static char cmd_yaw_str[16], cmd_pitch_str[16], yaw_ff_str[16];
    static char pid_yaw_str[16], pid_pitch_str[16];
    static char yaw_meas_str[16], pitch_meas_str[16];
    static char yaw_speed_str[16], pitch_speed_str[16];
    float now_ms = DWT_GetTimeline_ms();

    if (now_ms - last_log_ms < 100.0f)
        return;
    last_log_ms = now_ms;

    Float2Str(cmd_yaw_str, gimbal_cmd_recv.yaw);
    Float2Str(cmd_pitch_str, gimbal_cmd_recv.pitch);
    Float2Str(yaw_ff_str, gimbal_cmd_recv.yaw_speed_feedforward);
    Float2Str(pid_yaw_str, yaw_motor->motor_controller.pid_ref);
    Float2Str(pid_pitch_str, pitch_motor->motor_controller.pid_ref);
    Float2Str(yaw_meas_str, gimba_IMU_data->YawTotalAngle);
    Float2Str(pitch_meas_str, pitch_angle_feed);
    Float2Str(yaw_speed_str, yaw_motor->measure.speed_aps);
    Float2Str(pitch_speed_str, pitch_motor->measure.speed_aps);
    LOGINFO("[MOTOR_REF] mode=%u active=%u cmd_yaw=%s cmd_pitch=%s yaw_ff=%s "
            "pid_yaw=%s pid_pitch=%s fb_yaw=%s fb_pitch=%s "
            "speed_yaw=%s speed_pitch=%s",
            (unsigned int)gimbal_cmd_recv.gimbal_mode,
            (unsigned int)(gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE),
            cmd_yaw_str, cmd_pitch_str, yaw_ff_str,
            pid_yaw_str, pid_pitch_str,
            yaw_meas_str, pitch_meas_str,
            yaw_speed_str, pitch_speed_str);
}

void GimbalInit()
{   
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 5, // 输入deg、输出按现有内环rad/s解释；增益单位(rad/s)/deg
                .Ki = 0,
                .Kd = 0.03,
                .DeadBand = 0.1,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,

                .MaxOut = 1000,
            },
            .speed_PID = {
                // JScope yaw 跟踪显示反馈约滞后 50 ms 且幅值放大约 19%，
                // 先提高速度环比例项增加阻尼；Ki 保持不变，便于单变量复测。
                .Kp = 50,
                .Ki = 0, // 200
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3000,
                .MaxOut = GIMBAL_YAW_TORQUE_LIMIT, // 力矩限幅,3D打印小云台需取小值
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            // 保留已调内环的 rad/s 尺度，不能直接换成 deg/s 后沿用原 PID 参数。
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2],
            .speed_feedforward_ptr = &yaw_speed_feedforward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = SPEED_FEEDFORWARD,
        },
        .motor_type = GM6020};
    // PITCH
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 2,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 20, // 输入deg、输出按现有内环rad/s解释；与yaw同样保留调参尺度
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 70,
                .Ki = 200, // 增加积分，消除数据中约 1.5deg 的静态下垂误差
                .Kd = 0,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2500,
                .MaxOut = GIMBAL_PITCH_TORQUE_LIMIT, // 力矩限幅,3D打印小云台需取小值
            },
            // 电控pitch反馈：INS.Roll(实际绕Y)，抬枪正；速度为原机体系Gyro[1](rad/s)。
            .other_angle_feedback_ptr = &pitch_angle_feed,
            .other_speed_feedback_ptr = &pitch_speed_feed,
            // 重力补偿电流前馈,由 GimbalPitchGravityComp 每周期更新 pitch_gravity_comp
            .current_feedforward_ptr = &pitch_gravity_comp,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            /* IMU角度/陀螺反馈方向保持不变；只反转最终电流输出，
             * 适配本机pitch电机安装后的正负转矩方向。 */
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
            .feedforward_flag = CURRENT_FEEDFORWARD, // 启用电流前馈通道(重力补偿)
        },
        .motor_type = GM6020,
    };
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = DJIMotorInit(&yaw_config);
    pitch_motor = DJIMotorInit(&pitch_config);

    // 关闭旧的电机实例直发入口，只注册下方一个轴的函数，避免重复波形。
    // 回调由MotorControlTask在DJIMotorControl之后调用，正常约1kHz。
    MotorTaskSetJScopeMotor(NULL);
#if GIMBAL_JSCOPE_AXIS == GIMBAL_JSCOPE_PITCH
    MotorTaskSetJScopeCallback(GimbalJScopeSendPitch);
#elif GIMBAL_JSCOPE_AXIS == GIMBAL_JSCOPE_YAW
    MotorTaskSetJScopeCallback(GimbalJScopeSendYaw);
#else
    MotorTaskSetJScopeCallback(NULL);
#endif

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    // 更新 pitch 重力补偿前馈量,供 pitch 电机电流前馈通道使用
    GimbalPitchGravityComp();
    // 更新 pitch 角度/角速度反馈镜像(乘方向系数),供 pitch 电机串级环使用
    // 本车实测Roll(数学俯仰)抬枪为正，方向系数为+1，不能误用INS.Pitch。
    // Gyro[1]是机体系绕Y角速度(rad/s)，有复合转动时不严格等于Roll的导数。
    pitch_angle_feed = gimba_IMU_data->Roll * GYRO2GIMBAL_DIR_PITCH;
    pitch_speed_feed = gimba_IMU_data->Gyro[1] * GYRO2GIMBAL_DIR_PITCH;

    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        DJIMotorStop(yaw_motor);
        DJIMotorStop(pitch_motor);
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        yaw_speed_feedforward = 0.0f;
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        yaw_speed_feedforward = 0.0f;
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;
    // 视觉自瞄模式,使用IMU反馈,yaw/pitch参考值由 robot_cmd 根据视觉数据解算(有目标跟随,无目标扫描)
    case GIMBAL_VISION_MODE:
        DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        yaw_speed_feedforward = gimbal_cmd_recv.yaw_speed_feedforward;
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
        DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch); // pitch 重力补偿由电流前馈通道注入
        break;
    default:
        break;
    }

    // 编码器速度为deg/s，方向由编码器定义；视觉上行改用INS快照/投影后的速度。
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;
    gimbal_feedback_data.yaw_vel = yaw_motor->measure.speed_aps;
    gimbal_feedback_data.pitch_vel = pitch_motor->measure.speed_aps;

    // 与视觉输入同样按 10 Hz 打印，确认实际写入电机控制器的目标值。
    //GimbalDebugLogControl();

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
