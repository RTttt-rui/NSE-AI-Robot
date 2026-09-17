#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"

static attitude_t *gimba_IMU_data; // 云台IMU数据

/* 非static全局实例：可在调试器中直接监视yaw_motor及其measure/PID/output字段。 */
LKMotorInstance *yaw_motor = NULL;

/* 当前板没有PITCH电机，旧DJI YAW/PITCH实例声明仅保留作移植对照。 */
#if 0
static DJIMotorInstance *yaw_motor, *pitch_motor;
#endif

extern float chassis_wz_for_gimbal;  // 底盘角速度(°/s), 来自chassis.c, 供yaw前馈

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

/* MF9025V2首次上电采用保守参数，实机确认方向和负载后再逐步放宽。 */
#define LK_YAW_STARTUP_OUTPUT_LIMIT 400.0f
#define LK_YAW_STARTUP_SPEED_LIMIT_RAD_S 1.75f
/* 已安装滑环：0U关闭机械角度限位，允许基于IMU总角度持续多圈旋转；1U恢复限位。 */
#define LK_YAW_ANGLE_LIMIT_ENABLE 0U
#define LK_YAW_STARTUP_ANGLE_LIMIT_DEG 180.0f
/*
 * LK YAW实时遥控参数。robot_cmd只传原始控制量，不修改rc_data；
 * 这里统一做死区、限速和速度环映射。
 */
#define LK_YAW_REMOTE_INPUT_MAX 660.0f
#define LK_YAW_REMOTE_DEADBAND 30.0f
#define LK_YAW_REMOTE_MAX_SPEED_RAD_S 2.0f    /* 满杆约115deg/s */
#define LK_YAW_ANGLE_KP 3.0f
#define LK_YAW_SPEED_KP 90.0f

/*
 * 原角度增量+目标斜坡方案保留作对照；该方案目标积压时会导致摇杆回中后继续旋转。
 * 新链路使用Gimbal_Ctrl_Cmd_s::yaw_speed_cmd，不再从累计yaw目标反推速度。
 */
// #define LK_YAW_REFERENCE_RATE_LIMIT_DPS 100.0f
// #define LK_YAW_COMMAND_DELTA_SCALE (LK_YAW_REFERENCE_RATE_LIMIT_DPS / 660.0f)

static float yaw_start_angle;
static float yaw_applied_ref;
/* yaw_requested_ref保存LK电机侧的内部保持目标。 */
static float yaw_requested_ref;
static uint8_t yaw_was_online;

/*
 * 上电软件零位：IMU YAW 在 GimbalInit() 时记为 0°；LK 首次在线时，
 * 同步捕获当时的机械编码器角度。底盘跟随只使用编码器相对角，不使用固定机械 0°。
 * 这些变量保留为全局符号，便于实机调试器直接观察。
 */
float yaw_imu_zero_angle;
float yaw_imu_relative_angle;
float yaw_encoder_zero_angle;
float yaw_encoder_relative_angle;
uint8_t yaw_encoder_zero_ready;

/* 非static调试量：可直接观察当前是否处于遥控速度模式及速度目标(rad/s)。 */
float yaw_remote_input;
float yaw_remote_speed_ref;
uint8_t yaw_remote_speed_active;

static float GimbalClamp(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

/* 将机械单圈角差归一化到(-180, 180]，避免编码器跨0°时产生±360°跳变。 */
static float GimbalNormalizeAngle180(float angle)
{
    while (angle > 180.0f)
        angle -= 360.0f;
    while (angle <= -180.0f)
        angle += 360.0f;
    return angle;
}

/*
 * 统一处理YAW角度范围。当前滑环模式直接返回总角度目标；
 * 将LK_YAW_ANGLE_LIMIT_ENABLE改为1U后，恢复相对上电方向的对称限位。
 */
static float GimbalLimitYawReference(float value)
{
    if (LK_YAW_ANGLE_LIMIT_ENABLE)
    {
        return GimbalClamp(value,
                           yaw_start_angle - LK_YAW_STARTUP_ANGLE_LIMIT_DEG,
                           yaw_start_angle + LK_YAW_STARTUP_ANGLE_LIMIT_DEG);
    }
    return value;
}

/* 原角度目标斜坡限制保留作旧方案参考。实时速度控制链路不再使用它。 */
#if 0
static float GimbalSlewLimit(float target, float current, float max_step)
{
    float delta = target - current;
    if (delta > max_step)
        delta = max_step;
    else if (delta < -max_step)
        delta = -max_step;
    return current + delta;
}
#endif

// static BMI088Instance *bmi088; // 云台IMU
void GimbalInit()
{
    /* IMU必须先初始化，LK YAW角度环和速度环均使用IMU反馈。 */
    gimba_IMU_data = INS_Init();
    yaw_imu_zero_angle = gimba_IMU_data->YawTotalAngle;
    yaw_imu_relative_angle = 0.0f;
    yaw_start_angle = 0.0f;
    yaw_applied_ref = 0.0f;
    yaw_requested_ref = 0.0f;
    yaw_encoder_zero_angle = 0.0f;
    yaw_encoder_relative_angle = 0.0f;
    yaw_encoder_zero_ready = 0U;
    yaw_remote_input = 0.0f;
    yaw_remote_speed_ref = 0.0f;
    yaw_remote_speed_active = 0U;

    Motor_Init_Config_s lk_yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1, /* 物理ID=1，LK驱动会换算为收发标准帧ID 0x141。 */
        },
        .controller_param_init_config = {
            .angle_PID = {
                /* 角度误差单位deg，输出为速度目标rad/s。 */
                .Kp = LK_YAW_ANGLE_KP,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .DeadBand = 0.2f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 0.2f,
                .MaxOut = LK_YAW_STARTUP_SPEED_LIMIT_RAD_S,
            },
            .speed_PID = {
                /* 首次调试限制转矩指令，避免9025V2突然大力矩动作。 */
                .Kp = LK_YAW_SPEED_KP,
                .Ki = 20.0f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100.0f,
                .MaxOut = LK_YAW_STARTUP_OUTPUT_LIMIT,
            },
            /* 角度环以“上电IMU YAW=0°”的软件相对角作为反馈。 */
            .other_angle_feedback_ptr = &yaw_imu_relative_angle,
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2],
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = 0,
        },
        .motor_type = LK9025,
    };

    yaw_motor = LKMotorInit(&lk_yaw_config);
    LKMotorSetOutputLimit(yaw_motor, LK_YAW_STARTUP_OUTPUT_LIMIT);
    /* 收到0x141反馈且daemon在线前保持零转矩。 */
    LKMotorStop(yaw_motor);

    /*
     * 原DJI GM6020 YAW与PITCH注册代码保留，不参与当前固件编译。
     * 当前板没有PITCH电机；后续恢复硬件时可从这里重新启用并单独调参。
     */
#if 0
    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 8, // 8
                .Ki = 0,
                .Kd = 0,
                .DeadBand = 0.1,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,

                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 50,  // 50
                .Ki = 200, // 200
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3000,
                .MaxOut = 20000,
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2],
            .speed_feedforward_ptr = &chassis_wz_for_gimbal,  // 小陀螺模式下底盘转速前馈
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = SPEED_FEEDFORWARD,  // 开启速度前馈
        },
        .motor_type = GM6020};
    // PITCH
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 2,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 10, // 10
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 50,  // 50
                .Ki = 350, // 350
                .Kd = 0,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2500,
                .MaxOut = 20000,
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->Pitch,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = (&gimba_IMU_data->Gyro[0]),
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = GM6020,
    };
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = DJIMotorInit(&yaw_config);
    pitch_motor = DJIMotorInit(&pitch_config);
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

    /* 显式建立上电IMU软件零位，云台角度环不依赖IMU内部初始值是否恰好为0。 */
    yaw_imu_relative_angle = gimba_IMU_data->YawTotalAngle - yaw_imu_zero_angle;

    /*
     * 只有收到LK 0x141反馈后才使能输出。掉线时持续发送A1零转矩，
     * 重新上线时从当前IMU角度起步，防止恢复通信瞬间追赶旧目标。
     */
    uint8_t yaw_online = LKMotorIsOnline(yaw_motor);
    if (yaw_online && !yaw_encoder_zero_ready)
    {
        /*
         * 第一次有效LK反馈到达时，同步把当前IMU YAW定义为软件0°，并将
         * 此刻编码器值作为底盘与云台对齐零位；整个上电周期内不再重置。
         */
        yaw_imu_zero_angle = gimba_IMU_data->YawTotalAngle;
        yaw_imu_relative_angle = 0.0f;
        yaw_encoder_zero_angle = yaw_motor->measure.angle_single_round;
        yaw_encoder_relative_angle = 0.0f;
        yaw_encoder_zero_ready = 1U;
    }

    if (yaw_encoder_zero_ready)
    {
        yaw_encoder_relative_angle = GimbalNormalizeAngle180(
            yaw_motor->measure.angle_single_round - yaw_encoder_zero_angle);
    }
    else
    {
        yaw_encoder_relative_angle = 0.0f;
    }

    if (!yaw_online)
    {
        LKMotorStop(yaw_motor);
        yaw_requested_ref = GimbalLimitYawReference(yaw_imu_relative_angle);
        yaw_applied_ref = yaw_requested_ref;
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        yaw_was_online = 0U;
    }
    else if (!yaw_was_online)
    {
        yaw_applied_ref = GimbalLimitYawReference(yaw_imu_relative_angle);
        yaw_requested_ref = yaw_applied_ref;
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        yaw_was_online = 1U;
    }

    /* 当前板只有LK YAW；PITCH命令保留在消息结构中，但不注册也不输出。 */
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    case GIMBAL_ZERO_FORCE:
        LKMotorStop(yaw_motor);
        /* 停止期间持续同步命令，并从当前姿态重新起步，防止恢复时追赶旧目标。 */
        yaw_requested_ref = GimbalLimitYawReference(yaw_imu_relative_angle);
        yaw_applied_ref = yaw_requested_ref;
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        break;

    case GIMBAL_GYRO_MODE:
    case GIMBAL_FREE_MODE:
        if (!yaw_online)
            break;

        LKMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        LKMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);

        /*
         * 实时遥控采用“打杆速度环、回中角度保持”：
         * 1. 有摇杆输入时直接给IMU速度环目标，不累积未来角度，因此反向响应立即生效；
         * 2. 输入进入死区时，以当前IMU总角度为新的保持点，立即制动并保持当前位置；
         * 3. 只读取yaw_speed_cmd，不改rc_data中的遥控器原始通道值。
         */
        yaw_remote_input = gimbal_cmd_recv.yaw_speed_cmd;

        if (yaw_remote_input > -LK_YAW_REMOTE_DEADBAND &&
            yaw_remote_input < LK_YAW_REMOTE_DEADBAND)
        {
            if (yaw_remote_speed_active)
            {
                /* 从速度模式切换到位置保持前清空速度环积分，避免回中后残余输出。 */
                LKMotorStop(yaw_motor);
                yaw_applied_ref = GimbalLimitYawReference(yaw_imu_relative_angle);
                yaw_requested_ref = yaw_applied_ref;
                yaw_remote_speed_active = 0U;
            }

            yaw_remote_speed_ref = 0.0f;
            LKMotorOuterLoop(yaw_motor, ANGLE_LOOP);
            LKMotorEnable(yaw_motor);
            LKMotorSetRef(yaw_motor, yaw_applied_ref);
        }
        else
        {
            float new_speed_ref = yaw_remote_input *
                                  (LK_YAW_REMOTE_MAX_SPEED_RAD_S /
                                   LK_YAW_REMOTE_INPUT_MAX);
            new_speed_ref = GimbalClamp(new_speed_ref,
                                        -LK_YAW_REMOTE_MAX_SPEED_RAD_S,
                                        LK_YAW_REMOTE_MAX_SPEED_RAD_S);

            /* 第一次打杆或直接反打时清空旧积分，让方向变化实时作用到电机。 */
            if (!yaw_remote_speed_active || yaw_remote_speed_ref * new_speed_ref < 0.0f)
            {
                LKMotorStop(yaw_motor);
            }

            yaw_remote_speed_ref = new_speed_ref;
            yaw_remote_speed_active = 1U;
            yaw_requested_ref = yaw_imu_relative_angle;
            yaw_applied_ref = yaw_requested_ref;

            LKMotorOuterLoop(yaw_motor, SPEED_LOOP);
            LKMotorEnable(yaw_motor);
            LKMotorSetRef(yaw_motor, yaw_remote_speed_ref);
        }
        break;

    default:
        LKMotorStop(yaw_motor);
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        break;
    }

    /* 原DJI YAW/PITCH任务代码保留，不参与当前固件编译。 */
#if 0
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    case GIMBAL_ZERO_FORCE:
        DJIMotorStop(yaw_motor);
        DJIMotorStop(pitch_motor);
        break;
    case GIMBAL_GYRO_MODE:
        DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
        DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;
    case GIMBAL_FREE_MODE:
        DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
        DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;
    default:
        break;
    }
#endif

    // 设置反馈数据,主要是imu和yaw的ecd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle =
        (yaw_motor != NULL) ? yaw_motor->measure.angle_single_round : 0.0f;
    gimbal_feedback_data.yaw_encoder_zero_angle = yaw_encoder_zero_angle;
    gimbal_feedback_data.yaw_encoder_relative_angle = yaw_encoder_relative_angle;
    gimbal_feedback_data.yaw_imu_relative_angle = yaw_imu_relative_angle;
    gimbal_feedback_data.yaw_encoder_zero_ready = yaw_encoder_zero_ready;

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
