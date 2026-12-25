#include "runtime_support.h"
#include "nse_board_config.h"
#include "stability_control.h"
#include "rezero_control.h"
NSEHomeTiming yaw_home_timing;
/* 世界角速度(rad/s)、相对速度(rad/s)、世界角误差(deg)及最终限幅观察量。 */
float yaw_world_speed_rad_s,yaw_relative_speed_rad_s,yaw_world_error_deg;
uint8_t yaw_output_saturated;
#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "bsp_dwt.h"
#include "bsp_jscope.h"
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

typedef enum
{
    YAW_HOME_PENDING = 0U,
    YAW_HOME_ACTIVE,
    YAW_HOME_DONE,
    YAW_HOME_FAULT,
} YawHomeState_e;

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
/* 来源当前生效实现原值3.0：实机反馈保持偏松，位置误差收敛不足。
 * 调整为4.0；速度环、输出/速度限幅及其他控制条件保持不变。 */
#define LK_YAW_ANGLE_KP 3.0f
#define LK_YAW_SPEED_KP 90.0f
#define LK_YAW_IMU_HOLD_DEADBAND_DEG 0.2f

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
static float yaw_encoder_hold_ref;
static uint8_t yaw_was_online;
static uint8_t yaw_feedback_sample_seen;
static uint16_t yaw_last_feedback_ecd;
static uint32_t yaw_last_feedback_sequence;
static uint32_t yaw_feedback_stable_since_ms;
static YawHomeState_e yaw_home_state;
static float yaw_home_target_angle;
static uint32_t yaw_home_start_time_ms;
static uint16_t yaw_home_last_ecd;
static int32_t yaw_home_travel_counts;
static uint8_t yaw_last_encoder_follow_mode;
static uint32_t rezero_seen_id, rezero_home_id;
static float rezero_encoder_hold_ref;
static YawHomeState_e rezero_prior_home_state;
static float rezero_prior_home_target_angle;
static uint8_t rezero_home_started, rezero_fault;

/*
 * 普通GYRO模式直接使用IMU YawTotalAngle，不建立“上电IMU=0°”的软件零位；
 * 上电回零和随动档使用LK原始编码器值减固定机械零位YAW_CHASSIS_ALIGN_ECD。
 * 这些变量保留为全局符号，便于实机调试器直接观察。
 */
float yaw_imu_control_angle;
float yaw_encoder_relative_angle;
int32_t yaw_encoder_error_count;
uint16_t yaw_encoder_ecd;
uint8_t yaw_feedback_stable;
uint8_t yaw_follow_ready;
uint8_t yaw_home_state_debug;
int32_t yaw_home_travel_debug;

/* 非static调试量：普通IMU模式下可观察遥控速度环输入和目标(rad/s)。 */
float yaw_remote_input;
float yaw_remote_speed_ref;
uint8_t yaw_remote_speed_active;
/* 大Yaw视觉协同观测：当前模式(YAW_VISION_ASSIST_*)与实际速度环参考。 */
uint8_t yaw_vision_assist_mode_debug;
float yaw_vision_speed_ref_debug;
/* 仅切入编码器随动档后的本次机械回中使用；用于Watch观察。 */
uint8_t yaw_mode_return_active;
float yaw_mode_return_speed_limit;

static float GimbalClamp(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

/* 计算16 bit单圈编码器最短计数差，避免跨0/65535时出现整圈跳变。 */
static int32_t GimbalEncoderDelta(uint16_t current, uint16_t reference)
{
    int32_t delta = (int32_t)current - (int32_t)reference;
    if (delta >= YAW_ENCODER_HALF_RANGE)
        delta -= YAW_ENCODER_COUNTS_PER_REV;
    else if (delta < -YAW_ENCODER_HALF_RANGE)
        delta += YAW_ENCODER_COUNTS_PER_REV;
    return delta;
}

static int32_t GimbalAbsCount(int32_t value)
{
    return value < 0 ? -value : value;
}

/* 已确认现场问题是退出小陀螺后的机械回中慢，不能据此推断世界自稳失效。
 * 本函数只选择这一次机械回中的速度上限：打杆、离开随动档或到位立即退出。
 * 普通随动松杆继续用旧1rad/s；授权/反馈无效由任务中的停止路径清除此标志。
 * 位置相关的上限收缩不是加速度轨迹；实际制动与温升仍需台架确认。 */
static float GimbalModeReturnSpeed(uint8_t encoder_follow_mode, uint8_t entering_follow,
                                   float remote_input, int32_t error_counts)
{
    if (!encoder_follow_mode || !isfinite(remote_input) ||
        fabsf(remote_input) >= LK_YAW_REMOTE_DEADBAND)
        yaw_mode_return_active = 0U;
    else if (entering_follow)
        yaw_mode_return_active = 1U;

    if (GimbalAbsCount(error_counts) <= YAW_STARTUP_HOME_TOLERANCE_COUNTS)
        yaw_mode_return_active = 0U;

    yaw_mode_return_speed_limit = YAW_ENCODER_HOLD_MAX_SPEED_RAD_S;
    if (yaw_mode_return_active)
    {
        float error_deg = (float)GimbalAbsCount(error_counts) * YAW_ENCODER_DEG_PER_COUNT;
        float blend = GimbalClamp(
            (error_deg - YAW_MODE_RETURN_BASE_ZONE_DEG) /
            (YAW_MODE_RETURN_SLOW_ZONE_DEG - YAW_MODE_RETURN_BASE_ZONE_DEG), 0.0f, 1.0f);
        yaw_mode_return_speed_limit += blend *
            (YAW_MODE_RETURN_MAX_SPEED_RAD_S - YAW_ENCODER_HOLD_MAX_SPEED_RAD_S);
    }
    return yaw_mode_return_speed_limit;
}

/* 掉线或异常跳变后重新执行完整稳定等待，期间云台和底盘都不允许输出。 */
static void GimbalResetFeedbackGate(uint32_t now_ms)
{
    yaw_feedback_sample_seen = 0U;
    yaw_feedback_stable = 0U;
    yaw_follow_ready = 0U;
    yaw_feedback_stable_since_ms = now_ms;
    yaw_home_travel_counts = 0;
    yaw_home_travel_debug = 0;
    rezero_seen_id = rezero_home_id = 0;
    rezero_encoder_hold_ref = 0.0f;
    rezero_home_started = rezero_fault = 0U;
    if (yaw_home_state != YAW_HOME_FAULT)
        yaw_home_state = YAW_HOME_PENDING;
    yaw_home_state_debug = (uint8_t)yaw_home_state;
}

/* 计算当前总角度坐标系中距离最近的固定编码器零位目标。 */
static float GimbalEncoderTargetAngle(uint16_t current_ecd, float current_total_angle)
{
    int32_t error_counts = GimbalEncoderDelta(current_ecd, YAW_CHASSIS_ALIGN_ECD);
    return current_total_angle - (float)error_counts * YAW_ENCODER_DEG_PER_COUNT;
}

/* 在短关中断区内读取电机编码器与总角度快照，防止跨圈瞬间被CAN1 ISR打断造成±360°跳变。 */
static float GimbalEncoderTargetFromMotor(const LKMotorInstance *motor)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint16_t ecd = motor->measure.ecd;
    float total_angle = motor->measure.total_angle;
    __set_PRIMASK(primask);
    return GimbalEncoderTargetAngle(ecd, total_angle);
}

/* LK编码器角度/速度双环，用于上电回零和右拨杆上档的机械对齐保持。 */
static void GimbalSetEncoderAngleReference(float reference, float speed_limit)
{
    /* 来源a61df64：原实现无临界区且先Enable后SetRef，与1kHz LKMotorControl并发可产生瞬态冲击；
     * 当前在关中断内先配环与Ref再Enable，见#else。 */
#if 0
    LKMotorChangeFeed(yaw_motor, ANGLE_LOOP, MOTOR_FEED);
    LKMotorChangeFeed(yaw_motor, SPEED_LOOP, MOTOR_FEED);
    yaw_motor->angle_PID.DeadBand = YAW_ENCODER_HOLD_DEADBAND_DEG;
    yaw_motor->angle_PID.MaxOut = speed_limit;
    LKMotorOuterLoop(yaw_motor, ANGLE_LOOP);
    LKMotorEnable(yaw_motor);
    LKMotorSetRef(yaw_motor, reference);
#else
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    LKMotorChangeFeed(yaw_motor, ANGLE_LOOP, MOTOR_FEED);
    LKMotorChangeFeed(yaw_motor, SPEED_LOOP, MOTOR_FEED);
    yaw_motor->angle_PID.DeadBand = YAW_ENCODER_HOLD_DEADBAND_DEG;
    yaw_motor->angle_PID.MaxOut = speed_limit;
    LKMotorOuterLoop(yaw_motor, ANGLE_LOOP);
    LKMotorSetRef(yaw_motor, reference);
    LKMotorEnable(yaw_motor);
    __set_PRIMASK(primask);
#endif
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
    /* IMU供普通自稳模式使用；回零和随动档改用LK电机编码器反馈。 */
    gimba_IMU_data = INS_Init();
    yaw_imu_control_angle = gimba_IMU_data->YawTotalAngle;
    yaw_start_angle = yaw_imu_control_angle;
    yaw_applied_ref = yaw_imu_control_angle;
    yaw_requested_ref = yaw_imu_control_angle;
    yaw_encoder_hold_ref = 0.0f;
    yaw_was_online = 0U;
    yaw_encoder_relative_angle = 0.0f;
    yaw_encoder_error_count = 0;
    yaw_encoder_ecd = 0U;
    yaw_feedback_stable = 0U;
    yaw_follow_ready = 0U;
    yaw_feedback_sample_seen = 0U;
    yaw_last_feedback_ecd = 0U;
    yaw_last_feedback_sequence = 0U;
    yaw_feedback_stable_since_ms = 0.0f;
    yaw_home_state = YAW_STARTUP_HOME_ENABLE ? YAW_HOME_PENDING : YAW_HOME_DONE;
    yaw_home_target_angle = 0.0f;
    yaw_home_start_time_ms = 0.0f;
    yaw_home_last_ecd = 0U;
    yaw_home_travel_counts = 0;
    yaw_last_encoder_follow_mode = 0U;
    yaw_home_state_debug = (uint8_t)yaw_home_state;
    yaw_home_travel_debug = 0;
    yaw_remote_input = 0.0f;
    yaw_remote_speed_ref = 0.0f;
    yaw_remote_speed_active = 0U;
    yaw_vision_assist_mode_debug = YAW_VISION_ASSIST_OFF;
    yaw_vision_speed_ref_debug = 0.0f;
    yaw_mode_return_active = 0U;
    yaw_mode_return_speed_limit = YAW_ENCODER_HOLD_MAX_SPEED_RAD_S;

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
                .DeadBand = LK_YAW_IMU_HOLD_DEADBAND_DEG,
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
            /* 直接使用IMU总角度；使能前把目标同步到当前值，不追逐人为0点。 */
            .other_angle_feedback_ptr = &yaw_imu_control_angle,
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
    NSECheckTask(yaw_motor);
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
    NSECheckTask(yaw_motor);
    pitch_motor = DJIMotorInit(&pitch_config);
    NSECheckTask(pitch_motor);
#endif

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    NSECheckTask(gimbal_pub);
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    NSECheckTask(gimbal_sub);
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    /* IMU坐标只供普通自稳模式使用；机械回零和随动均读取LK编码器。 */
    yaw_imu_control_angle = gimba_IMU_data->YawTotalAngle;

    /*
     * LK连续在线500ms且相邻反馈无大跳变后才允许回零或控制。
     * 掉线、异常跳变会撤销使能，并在反馈重新稳定后重新回到YAW_CHASSIS_ALIGN_ECD。
     */
    uint32_t now_ms = HAL_GetTick();
    uint8_t yaw_online = LKMotorIsOnline(yaw_motor);
    if (!yaw_online)
    {
        GimbalResetFeedbackGate(now_ms);
        yaw_encoder_ecd = 0U;
        yaw_encoder_error_count = 0;
        yaw_encoder_relative_angle = 0.0f;
    }
    else if (yaw_motor->feedback_sequence != yaw_last_feedback_sequence)
    {
        uint16_t current_ecd = yaw_motor->measure.ecd;
        int32_t feedback_step = GimbalEncoderDelta(current_ecd, yaw_last_feedback_ecd);

        if (!yaw_feedback_sample_seen)
        {
            yaw_feedback_sample_seen = 1U;
            yaw_feedback_stable_since_ms = now_ms;
        }
        else if (GimbalAbsCount(feedback_step) > YAW_ENCODER_MAX_STEP_COUNTS)
        {
            /* 单帧跳变超过约22.5deg时立即撤销使能，防止错误反馈驱动执行机构。 */
            yaw_feedback_stable = 0U;
            yaw_follow_ready = 0U;
            yaw_feedback_stable_since_ms = now_ms;
            yaw_home_travel_counts = 0;
            yaw_home_travel_debug = 0;
            if (yaw_home_state != YAW_HOME_FAULT)
                yaw_home_state = YAW_HOME_PENDING;
        }

        if (yaw_home_state == YAW_HOME_ACTIVE)
        {
            yaw_home_travel_counts += GimbalAbsCount(
                GimbalEncoderDelta(current_ecd, yaw_home_last_ecd));
            yaw_home_last_ecd = current_ecd;
            yaw_home_travel_debug = yaw_home_travel_counts;
        }

        yaw_last_feedback_ecd = current_ecd;
        yaw_last_feedback_sequence = yaw_motor->feedback_sequence;
        yaw_encoder_ecd = current_ecd;
        yaw_encoder_error_count = GimbalEncoderDelta(current_ecd, YAW_CHASSIS_ALIGN_ECD);
        yaw_encoder_relative_angle = (float)yaw_encoder_error_count * YAW_ENCODER_DEG_PER_COUNT;

        if (!yaw_feedback_stable &&
            now_ms - yaw_feedback_stable_since_ms >= YAW_FOLLOW_FEEDBACK_SETTLE_MS)
        {
            yaw_feedback_stable = 1U;
        }

    }

    uint8_t rezero_mode = gimbal_cmd_recv.gimbal_mode == GIMBAL_REZERO_MODE &&
        gimbal_cmd_recv.reset_id != 0U;
    if (rezero_mode)
    {
        if (gimbal_cmd_recv.reset_id != rezero_seen_id)
        {
            rezero_seen_id = gimbal_cmd_recv.reset_id;
            rezero_home_id = 0U;
            rezero_fault = 0U;
            rezero_home_started = 0U;
            rezero_prior_home_state = yaw_home_state;
            rezero_prior_home_target_angle = yaw_home_target_angle;
            rezero_encoder_hold_ref = yaw_motor->measure.total_angle;
            yaw_home_state = YAW_HOME_PENDING;
        }
        if (gimbal_cmd_recv.reset_phase >= RZ_LARGE && !rezero_home_started)
        {
            rezero_home_started = 1U;
            yaw_home_state = YAW_HOME_PENDING;
            yaw_home_travel_counts = 0;
            yaw_home_travel_debug = 0;
        }
    }
    else
    {
        if (rezero_seen_id && !rezero_home_id)
        {
            /* 复位未回中就取消时恢复进入事务前的归中状态，避免落入启动归中失败路径。 */
            yaw_home_state = rezero_prior_home_state;
            yaw_home_target_angle = rezero_prior_home_target_angle;
        }
        rezero_seen_id = rezero_home_id = 0U;
        rezero_home_started = rezero_fault = 0U;
    }

    uint8_t yaw_control_ready = yaw_online && yaw_feedback_stable && INS_IsValid();
    if (!yaw_control_ready)
    {
        yaw_mode_return_active = 0U;
        yaw_mode_return_speed_limit = YAW_ENCODER_HOLD_MAX_SPEED_RAD_S;
        LKMotorStop(yaw_motor);
        yaw_requested_ref = GimbalLimitYawReference(yaw_imu_control_angle);
        yaw_applied_ref = yaw_requested_ref;
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        yaw_vision_assist_mode_debug = YAW_VISION_ASSIST_OFF;
        yaw_vision_speed_ref_debug = 0.0f;
        yaw_was_online = 0U;
    }

    /* 急停优先级高于自动回零；解除急停后从当前编码器位置重新规划最短回零路径。 */
    if (gimbal_cmd_recv.gimbal_mode == GIMBAL_ZERO_FORCE &&
        yaw_home_state == YAW_HOME_ACTIVE)
    {
        LKMotorStop(yaw_motor);
        yaw_home_state = YAW_HOME_PENDING;
        yaw_home_travel_counts = 0;
        yaw_home_travel_debug = 0;
    }

    uint8_t rezero_hold_only = rezero_mode && gimbal_cmd_recv.reset_phase < RZ_LARGE;
    if (yaw_control_ready && gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE &&
        !rezero_hold_only && !rezero_fault)
    {
        if (!YAW_STARTUP_HOME_ENABLE && yaw_home_state == YAW_HOME_PENDING)
            yaw_home_state = YAW_HOME_DONE;

        if (yaw_home_state == YAW_HOME_PENDING)
        {
            yaw_home_target_angle = GimbalEncoderTargetFromMotor(yaw_motor);
            yaw_home_start_time_ms = now_ms;
            yaw_home_last_ecd = yaw_motor->measure.ecd;
            yaw_home_travel_counts = 0;
            yaw_home_travel_debug = 0;
            yaw_home_state = YAW_HOME_ACTIVE;

            /* 切换反馈源前先清空两个PID，避免把IMU模式积分带入回零。 */
            LKMotorStop(yaw_motor);
        }

        if (yaw_home_state == YAW_HOME_ACTIVE)
        {
            if (GimbalAbsCount(yaw_encoder_error_count) <=
                YAW_STARTUP_HOME_TOLERANCE_COUNTS)
            {
                yaw_home_state = YAW_HOME_DONE;
                yaw_encoder_hold_ref = yaw_home_target_angle;
                if (rezero_mode && rezero_home_started)
                    rezero_home_id = gimbal_cmd_recv.reset_id;
                LKMotorStop(yaw_motor);
                yaw_was_online = 0U;
            }
            else if (now_ms - yaw_home_start_time_ms > YAW_STARTUP_HOME_TIMEOUT_MS ||
                     yaw_home_travel_counts > YAW_STARTUP_HOME_MAX_TRAVEL_COUNTS)
            {
                /* 普通上电归中保留原故障状态；人工复位只报告并取消本次事务。 */
                if (rezero_mode)
                {
                    rezero_fault = 1U;
                    yaw_home_state = YAW_HOME_PENDING;
                }
                else
                    yaw_home_state = YAW_HOME_FAULT;
                LKMotorStop(yaw_motor);
            }
            else
            {
                GimbalSetEncoderAngleReference(yaw_home_target_angle,
                                               YAW_STARTUP_HOME_SPEED_RAD_S);
            }
        }
    }

    yaw_home_state_debug = (uint8_t)yaw_home_state;
    yaw_follow_ready = yaw_control_ready && yaw_home_state == YAW_HOME_DONE;

    /* 当前板只有LK YAW；PITCH命令保留在消息结构中，但不注册也不输出。 */
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    case GIMBAL_ZERO_FORCE:
        yaw_mode_return_active = 0U;
        yaw_mode_return_speed_limit = YAW_ENCODER_HOLD_MAX_SPEED_RAD_S;
        LKMotorStop(yaw_motor);
        /* 停止期间持续同步命令，并从当前姿态重新起步，防止恢复时追赶旧目标。 */
        yaw_requested_ref = GimbalLimitYawReference(yaw_imu_control_angle);
        yaw_applied_ref = yaw_requested_ref;
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        yaw_vision_assist_mode_debug = YAW_VISION_ASSIST_OFF;
        yaw_vision_speed_ref_debug = 0.0f;
        yaw_was_online = 0U;
        break;

    case GIMBAL_REZERO_MODE:
        yaw_mode_return_active = 0U;
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        yaw_vision_assist_mode_debug = YAW_VISION_ASSIST_OFF;
        yaw_vision_speed_ref_debug = 0.0f;
        if (!yaw_control_ready || rezero_fault)
            LKMotorStop(yaw_motor);
        else if (rezero_hold_only)
            GimbalSetEncoderAngleReference(rezero_encoder_hold_ref,
                                           YAW_ENCODER_HOLD_MAX_SPEED_RAD_S);
        else if (yaw_home_state == YAW_HOME_DONE)
            GimbalSetEncoderAngleReference(yaw_home_target_angle,
                                           YAW_ENCODER_HOLD_MAX_SPEED_RAD_S);
        else if (yaw_home_state != YAW_HOME_ACTIVE)
            LKMotorStop(yaw_motor);
        break;

    case GIMBAL_GYRO_MODE:
    case GIMBAL_FREE_MODE:
        if (!yaw_control_ready || yaw_home_state != YAW_HOME_DONE)
            break;

        {
            uint8_t encoder_follow_mode =
                gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE &&
                gimbal_cmd_recv.chassis_follow_active != 0U;
            float encoder_return_speed = GimbalModeReturnSpeed(
                encoder_follow_mode, !yaw_last_encoder_follow_mode,
                gimbal_cmd_recv.yaw_speed_cmd, yaw_encoder_error_count);

            /* 反馈源切换时清积分，并从当前值生成无跳变的保持目标。 */
            if (!yaw_was_online ||
                encoder_follow_mode != yaw_last_encoder_follow_mode)
            {
                LKMotorStop(yaw_motor);
                yaw_remote_speed_ref = 0.0f;
                yaw_remote_speed_active = 0U;

                if (encoder_follow_mode)
                {
                    yaw_encoder_hold_ref = GimbalEncoderTargetFromMotor(yaw_motor);
                    yaw_requested_ref = yaw_encoder_hold_ref;
                    yaw_applied_ref = yaw_encoder_hold_ref;
                }
                else
                {
                    yaw_applied_ref = GimbalLimitYawReference(yaw_imu_control_angle);
                    yaw_requested_ref = yaw_applied_ref;
                }

                yaw_last_encoder_follow_mode = encoder_follow_mode;
                yaw_was_online = 1U;
            }

            if (encoder_follow_mode)
            {
                /*
                 * 右拨杆上档采用“打杆转速、回中机械对中”：
                 * 1. 打杆时沿用6e96341验证过的IMU角速度环，遥控器直接驱动YAW；
                 * 2. 同一个2rad/s目标前馈给底盘，编码器PD负责让底盘追上云台；
                 * 3. 回中后切回LK编码器角度环，主动回到固定机械零位YAW_CHASSIS_ALIGN_ECD。
                 * 这里只使用IMU角速度反馈，不使用IMU Yaw角度自稳。
                 */
                yaw_remote_input = gimbal_cmd_recv.yaw_speed_cmd;
                yaw_vision_assist_mode_debug = YAW_VISION_ASSIST_OFF;
                yaw_vision_speed_ref_debug = 0.0f;

                if (yaw_remote_input > -LK_YAW_REMOTE_DEADBAND &&
                    yaw_remote_input < LK_YAW_REMOTE_DEADBAND)
                {
                    if (yaw_remote_speed_active)
                    {
                        LKMotorStop(yaw_motor);
                        yaw_encoder_hold_ref = GimbalEncoderTargetFromMotor(yaw_motor);
                        yaw_remote_speed_active = 0U;
                    }

                    yaw_remote_speed_ref = 0.0f;
                    /* 027213d原固定1rad/s调用保留。切档回中完成后新路径也回到该值。 */
#if 0
                    GimbalSetEncoderAngleReference(
                        yaw_encoder_hold_ref, YAW_ENCODER_HOLD_MAX_SPEED_RAD_S);
#else
                    GimbalSetEncoderAngleReference(yaw_encoder_hold_ref, encoder_return_speed);
#endif
                }
                else
                {
                    float new_speed_ref = yaw_remote_input *
                                          (YAW_FOLLOW_MAX_SPEED_RAD_S /
                                           LK_YAW_REMOTE_INPUT_MAX);
                    new_speed_ref = GimbalClamp(new_speed_ref,
                                                -YAW_FOLLOW_MAX_SPEED_RAD_S,
                                                YAW_FOLLOW_MAX_SPEED_RAD_S);

                    if (!yaw_remote_speed_active ||
                        yaw_remote_speed_ref * new_speed_ref < 0.0f)
                        LKMotorStop(yaw_motor);

                    yaw_remote_speed_ref = new_speed_ref;
                    yaw_remote_speed_active = 1U;
                    {
                        uint32_t primask = __get_PRIMASK();
                        __disable_irq();
                        LKMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
                        yaw_motor->speed_PID.Kp = LK_YAW_SPEED_KP;
                        LKMotorOuterLoop(yaw_motor, SPEED_LOOP);
                        LKMotorSetRef(yaw_motor, yaw_remote_speed_ref);
                        LKMotorEnable(yaw_motor);
                        __set_PRIMASK(primask);
                    }
                }
                break;
            }

            LKMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
            LKMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
            yaw_motor->angle_PID.DeadBand = LK_YAW_IMU_HOLD_DEADBAND_DEG;
            yaw_motor->angle_PID.MaxOut = LK_YAW_STARTUP_SPEED_LIMIT_RAD_S;
            yaw_motor->speed_PID.Kp = LK_YAW_SPEED_KP;

            /* 其他模式保持原来的“IMU速度控制、回中后IMU角度保持”。
             * 来源bda395c：原人工摇杆/位置保持控制段保留在下方#if 0区对照；
             * 当前生效实现在#else区：人工打杆优先，其次大Yaw视觉协同速度环，最后原位置保持。 */
            yaw_remote_input = gimbal_cmd_recv.yaw_speed_cmd;
#if 0 /* bda395c */
            /* 其他模式保持原来的“IMU速度控制、回中后IMU角度保持”。 */
            yaw_remote_input = gimbal_cmd_recv.yaw_speed_cmd;

            if (yaw_remote_input > -LK_YAW_REMOTE_DEADBAND &&
                yaw_remote_input < LK_YAW_REMOTE_DEADBAND)
            {
                if (yaw_remote_speed_active)
                {
                    /* 从速度模式切换到位置保持前清空速度环积分。 */
                    LKMotorStop(yaw_motor);
                    yaw_applied_ref = GimbalLimitYawReference(yaw_imu_control_angle);
                    yaw_requested_ref = yaw_applied_ref;
                    yaw_remote_speed_active = 0U;
                }

                yaw_remote_speed_ref = 0.0f;
                {
                    uint32_t primask = __get_PRIMASK();
                    __disable_irq();
                    LKMotorOuterLoop(yaw_motor, ANGLE_LOOP);
                    LKMotorSetRef(yaw_motor, yaw_applied_ref);
                    LKMotorEnable(yaw_motor);
                    __set_PRIMASK(primask);
                }
            }
            else
            {
                float new_speed_ref = yaw_remote_input *
                                      (LK_YAW_REMOTE_MAX_SPEED_RAD_S /
                                       LK_YAW_REMOTE_INPUT_MAX);
                new_speed_ref = GimbalClamp(new_speed_ref,
                                            -LK_YAW_REMOTE_MAX_SPEED_RAD_S,
                                            LK_YAW_REMOTE_MAX_SPEED_RAD_S);

                /* 第一次打杆或直接反打时清空旧积分，让方向变化立即生效。 */
                if (!yaw_remote_speed_active ||
                    yaw_remote_speed_ref * new_speed_ref < 0.0f)
                    LKMotorStop(yaw_motor);

                yaw_remote_speed_ref = new_speed_ref;
                yaw_remote_speed_active = 1U;
                yaw_requested_ref = yaw_imu_control_angle;
                yaw_applied_ref = yaw_requested_ref;

                {
                    uint32_t primask = __get_PRIMASK();
                    __disable_irq();
                    LKMotorOuterLoop(yaw_motor, SPEED_LOOP);
                    LKMotorSetRef(yaw_motor, yaw_remote_speed_ref);
                    LKMotorEnable(yaw_motor);
                    __set_PRIMASK(primask);
                }
            }
#else
            if (yaw_remote_input <= -LK_YAW_REMOTE_DEADBAND ||
                yaw_remote_input >= LK_YAW_REMOTE_DEADBAND)
            {
                float new_speed_ref = yaw_remote_input *
                                      (LK_YAW_REMOTE_MAX_SPEED_RAD_S /
                                       LK_YAW_REMOTE_INPUT_MAX);
                new_speed_ref = GimbalClamp(new_speed_ref,
                                            -LK_YAW_REMOTE_MAX_SPEED_RAD_S,
                                            LK_YAW_REMOTE_MAX_SPEED_RAD_S);

                if (!yaw_remote_speed_active ||
                    yaw_remote_speed_ref * new_speed_ref < 0.0f)
                    LKMotorStop(yaw_motor);

                yaw_remote_speed_ref = new_speed_ref;
                yaw_remote_speed_active = 1U;
                yaw_requested_ref = yaw_imu_control_angle;
                yaw_applied_ref = yaw_requested_ref;
                yaw_vision_assist_mode_debug = YAW_VISION_ASSIST_OFF;
                yaw_vision_speed_ref_debug = 0.0f;

                {
                    uint32_t primask = __get_PRIMASK();
                    __disable_irq();
                    LKMotorOuterLoop(yaw_motor, SPEED_LOOP);
                    LKMotorSetRef(yaw_motor, yaw_remote_speed_ref);
                    LKMotorEnable(yaw_motor);
                    __set_PRIMASK(primask);
                }
            }
            else if ((gimbal_cmd_recv.vision_yaw_assist_active == YAW_VISION_ASSIST_FOLLOW
#if NSE_BIG_YAW_VISION_SCAN_ENABLE
                      || gimbal_cmd_recv.vision_yaw_assist_active == YAW_VISION_ASSIST_SCAN
#endif
                     ) &&
                     isfinite(gimbal_cmd_recv.vision_yaw_speed_rad_s))
            {
#if NSE_BIG_YAW_VISION_SCAN_ENABLE
                float max_speed = gimbal_cmd_recv.vision_yaw_assist_active == YAW_VISION_ASSIST_SCAN ?
                    YAW_VISION_SCAN_SPEED_RAD_S : YAW_VISION_FOLLOW_MAX_SPEED_RAD_S;
#else
                /* 宏0（默认）：仅接受 FOLLOW，禁止任何扫描速度进入速度环；上限保持跟随最大值。 */
                float max_speed = YAW_VISION_FOLLOW_MAX_SPEED_RAD_S;
#endif
                float new_speed_ref = GimbalClamp(gimbal_cmd_recv.vision_yaw_speed_rad_s,
                                                  -max_speed, max_speed);
                if (!yaw_remote_speed_active ||
                    yaw_remote_speed_ref * new_speed_ref < 0.0f)
                    LKMotorStop(yaw_motor);

                yaw_remote_speed_ref = new_speed_ref;
                yaw_remote_speed_active = 1U;
                yaw_requested_ref = yaw_imu_control_angle;
                yaw_applied_ref = yaw_imu_control_angle;
                yaw_vision_assist_mode_debug = gimbal_cmd_recv.vision_yaw_assist_active;
                yaw_vision_speed_ref_debug = new_speed_ref;

                {
                    uint32_t primask = __get_PRIMASK();
                    __disable_irq();
                    LKMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
                    LKMotorOuterLoop(yaw_motor, SPEED_LOOP);
                    LKMotorSetRef(yaw_motor, yaw_remote_speed_ref);
                    LKMotorEnable(yaw_motor);
                    __set_PRIMASK(primask);
                }
            }
            else
            {
                if (yaw_remote_speed_active)
                {
                    LKMotorStop(yaw_motor);
                    yaw_applied_ref = GimbalLimitYawReference(yaw_imu_control_angle);
                    yaw_requested_ref = yaw_applied_ref;
                    yaw_remote_speed_active = 0U;
                }

                yaw_remote_speed_ref = 0.0f;
                yaw_vision_assist_mode_debug = YAW_VISION_ASSIST_OFF;
                yaw_vision_speed_ref_debug = 0.0f;
                {
                    uint32_t primask = __get_PRIMASK();
                    __disable_irq();
                    LKMotorOuterLoop(yaw_motor, ANGLE_LOOP);
                    LKMotorSetRef(yaw_motor, yaw_applied_ref);
                    LKMotorEnable(yaw_motor);
                    __set_PRIMASK(primask);
                }
            }
#endif
        }
        break;

    default:
        yaw_mode_return_active = 0U;
        yaw_mode_return_speed_limit = YAW_ENCODER_HOLD_MAX_SPEED_RAD_S;
        LKMotorStop(yaw_motor);
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        yaw_vision_assist_mode_debug = YAW_VISION_ASSIST_OFF;
        yaw_vision_speed_ref_debug = 0.0f;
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

    /* 下板没有独立的“容差内持续稳定”状态：首次进入容差即DONE，
     * settling_ms通常为0，如实记录，不为缩短回中时间伪造稳定阶段。 */
    uint8_t home_phase=yaw_home_state==YAW_HOME_PENDING?0u:
        (yaw_home_state==YAW_HOME_ACTIVE?1u:(yaw_home_state==YAW_HOME_DONE?3u:4u));
    NSEHomeTimingUpdate(&yaw_home_timing,now_ms,home_phase);
    yaw_world_speed_rad_s=gimba_IMU_data->Gyro[2];
    yaw_relative_speed_rad_s=yaw_motor->measure.speed_rads;
    yaw_world_error_deg=yaw_applied_ref-yaw_imu_control_angle;
    yaw_output_saturated=yaw_motor->stop_flag!=MOTOR_STOP &&
        isfinite(yaw_motor->output_current_unlimited) && yaw_motor->output_limit>0 &&
        fabsf(yaw_motor->output_current_unlimited)>=yaw_motor->output_limit;

    // 设置反馈数据,主要是imu和yaw的ecd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle =
        (yaw_motor != NULL) ? yaw_motor->measure.angle_single_round : 0.0f;
    gimbal_feedback_data.yaw_encoder_relative_angle = yaw_encoder_relative_angle;
    gimbal_feedback_data.yaw_imu_control_angle = yaw_imu_control_angle;
    gimbal_feedback_data.yaw_encoder_error_count = yaw_encoder_error_count;
    gimbal_feedback_data.yaw_encoder_ecd = yaw_encoder_ecd;
    gimbal_feedback_data.yaw_follow_ready = yaw_follow_ready;
    gimbal_feedback_data.yaw_speed_rad_s = yaw_motor->measure.speed_rads;
    gimbal_feedback_data.yaw_feedback_online = yaw_online;
    gimbal_feedback_data.rezero_home_id = rezero_home_id;
    gimbal_feedback_data.rezero_fault = rezero_fault;

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
    /*
     * J-Scope RTT channel order — yaw 电机主要参数：
     *   signal0: 编码器原始值（计数，对中目标 YAW_CHASSIS_ALIGN_ECD）
     *   signal1: 角度环误差（deg）
     *   signal2: 电机转速（rad/s）
     *   signal3: 实际电流（原始 iq 值）
     */
    /* 原四路完整保留；底盘监控启用时由电机任务独占同一RTT通道，防止帧混发。 */
#if RTT_MONITOR_MODE == RTT_MONITOR_YAW
    /* 来源7938118：保留前四路含义，当前与视觉板统一48字节并补齐11路。 */
#if 0
    JScopeSend4((float)yaw_motor->measure.ecd,
                yaw_motor->angle_PID.Err,
                yaw_motor->measure.speed_rads,
                (float)yaw_motor->measure.real_current);
#else
    const float yaw_signals[11] = {
        (float)yaw_motor->measure.ecd, yaw_motor->angle_PID.Err,
        yaw_motor->measure.speed_rads, (float)yaw_motor->measure.real_current,
        yaw_motor->angle_PID.Ref, yaw_motor->angle_PID.Measure,
        yaw_motor->speed_PID.Ref, yaw_motor->speed_PID.Measure,
        yaw_motor->output_current_unlimited, yaw_motor->output_current, (float)yaw_follow_ready,
    };
    (void)JScopeSendSample((uint32_t)DWT_GetTimeline_us(), yaw_signals);
#endif
#endif
}


/* =============================================================================
 * 历史完整源码留存（只供对照，不参与当前编译）
 * 来源：CAN2改造前提交6d6860f，原路径：NSE-AI-Roboat/application/gimbal/gimbal.c
 * 当前生效实现位于本文件上方。按用户要求保留过去代码，不用删除代替停用。
 * 该区是历史快照；若要恢复旧方案，需要同时核对协议、角色、接口和构建，不能单独启用。
 * ============================================================================= */
#if 0 /* NSE_LEGACY_SNAPSHOT_6D6860F_BEGIN */
#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "bsp_dwt.h"
#include "bsp_jscope.h"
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

typedef enum
{
    YAW_HOME_PENDING = 0U,
    YAW_HOME_ACTIVE,
    YAW_HOME_DONE,
    YAW_HOME_FAULT,
} YawHomeState_e;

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
#define LK_YAW_IMU_HOLD_DEADBAND_DEG 0.2f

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
static float yaw_encoder_hold_ref;
static uint8_t yaw_was_online;
static uint8_t yaw_feedback_sample_seen;
static uint16_t yaw_last_feedback_ecd;
static uint32_t yaw_last_feedback_sequence;
static float yaw_feedback_stable_since_ms;
static YawHomeState_e yaw_home_state;
static float yaw_home_target_angle;
static float yaw_home_start_time_ms;
static uint16_t yaw_home_last_ecd;
static int32_t yaw_home_travel_counts;
static uint8_t yaw_last_encoder_follow_mode;

/*
 * 普通GYRO模式直接使用IMU YawTotalAngle，不建立“上电IMU=0°”的软件零位；
 * 上电回零和随动档使用LK原始编码器值减固定机械零位40280。
 * 这些变量保留为全局符号，便于实机调试器直接观察。
 */
float yaw_imu_control_angle;
float yaw_encoder_relative_angle;
int32_t yaw_encoder_error_count;
uint16_t yaw_encoder_ecd;
uint8_t yaw_feedback_stable;
uint8_t yaw_follow_ready;
uint8_t yaw_home_state_debug;
int32_t yaw_home_travel_debug;

/* 非static调试量：普通IMU模式下可观察遥控速度环输入和目标(rad/s)。 */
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

/* 计算16 bit单圈编码器最短计数差，避免跨0/65535时出现整圈跳变。 */
static int32_t GimbalEncoderDelta(uint16_t current, uint16_t reference)
{
    int32_t delta = (int32_t)current - (int32_t)reference;
    if (delta >= YAW_ENCODER_HALF_RANGE)
        delta -= YAW_ENCODER_COUNTS_PER_REV;
    else if (delta < -YAW_ENCODER_HALF_RANGE)
        delta += YAW_ENCODER_COUNTS_PER_REV;
    return delta;
}

static int32_t GimbalAbsCount(int32_t value)
{
    return value < 0 ? -value : value;
}

/* 掉线或异常跳变后重新执行完整稳定等待，期间云台和底盘都不允许输出。 */
static void GimbalResetFeedbackGate(float now_ms)
{
    yaw_feedback_sample_seen = 0U;
    yaw_feedback_stable = 0U;
    yaw_follow_ready = 0U;
    yaw_feedback_stable_since_ms = now_ms;
    yaw_home_travel_counts = 0;
    yaw_home_travel_debug = 0;
    if (yaw_home_state != YAW_HOME_FAULT)
        yaw_home_state = YAW_HOME_PENDING;
    yaw_home_state_debug = (uint8_t)yaw_home_state;
}

/* 计算当前总角度坐标系中距离最近的固定编码器零位目标。 */
static float GimbalEncoderTargetAngle(uint16_t current_ecd, float current_total_angle)
{
    int32_t error_counts = GimbalEncoderDelta(current_ecd, YAW_CHASSIS_ALIGN_ECD);
    return current_total_angle - (float)error_counts * YAW_ENCODER_DEG_PER_COUNT;
}

/* LK编码器角度/速度双环，用于上电回零和右拨杆上档的机械对齐保持。 */
static void GimbalSetEncoderAngleReference(float reference, float speed_limit)
{
    LKMotorChangeFeed(yaw_motor, ANGLE_LOOP, MOTOR_FEED);
    LKMotorChangeFeed(yaw_motor, SPEED_LOOP, MOTOR_FEED);
    yaw_motor->angle_PID.DeadBand = YAW_ENCODER_HOLD_DEADBAND_DEG;
    yaw_motor->angle_PID.MaxOut = speed_limit;
    LKMotorOuterLoop(yaw_motor, ANGLE_LOOP);
    LKMotorEnable(yaw_motor);
    LKMotorSetRef(yaw_motor, reference);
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
    /* IMU供普通自稳模式使用；回零和随动档改用LK电机编码器反馈。 */
    gimba_IMU_data = INS_Init();
    yaw_imu_control_angle = gimba_IMU_data->YawTotalAngle;
    yaw_start_angle = yaw_imu_control_angle;
    yaw_applied_ref = yaw_imu_control_angle;
    yaw_requested_ref = yaw_imu_control_angle;
    yaw_encoder_hold_ref = 0.0f;
    yaw_was_online = 0U;
    yaw_encoder_relative_angle = 0.0f;
    yaw_encoder_error_count = 0;
    yaw_encoder_ecd = 0U;
    yaw_feedback_stable = 0U;
    yaw_follow_ready = 0U;
    yaw_feedback_sample_seen = 0U;
    yaw_last_feedback_ecd = 0U;
    yaw_last_feedback_sequence = 0U;
    yaw_feedback_stable_since_ms = 0.0f;
    yaw_home_state = YAW_STARTUP_HOME_ENABLE ? YAW_HOME_PENDING : YAW_HOME_DONE;
    yaw_home_target_angle = 0.0f;
    yaw_home_start_time_ms = 0.0f;
    yaw_home_last_ecd = 0U;
    yaw_home_travel_counts = 0;
    yaw_last_encoder_follow_mode = 0U;
    yaw_home_state_debug = (uint8_t)yaw_home_state;
    yaw_home_travel_debug = 0;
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
                .DeadBand = LK_YAW_IMU_HOLD_DEADBAND_DEG,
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
            /* 直接使用IMU总角度；使能前把目标同步到当前值，不追逐人为0点。 */
            .other_angle_feedback_ptr = &yaw_imu_control_angle,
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

    /* IMU坐标只供普通自稳模式使用；机械回零和随动均读取LK编码器。 */
    yaw_imu_control_angle = gimba_IMU_data->YawTotalAngle;

    /*
     * LK连续在线500ms且相邻反馈无大跳变后才允许回零或控制。
     * 掉线、异常跳变会撤销使能，并在反馈重新稳定后重新回到40280。
     */
    float now_ms = DWT_GetTimeline_ms();
    uint8_t yaw_online = LKMotorIsOnline(yaw_motor);
    if (!yaw_online)
    {
        GimbalResetFeedbackGate(now_ms);
        yaw_encoder_ecd = 0U;
        yaw_encoder_error_count = 0;
        yaw_encoder_relative_angle = 0.0f;
    }
    else if (yaw_motor->feedback_sequence != yaw_last_feedback_sequence)
    {
        uint16_t current_ecd = yaw_motor->measure.ecd;
        int32_t feedback_step = GimbalEncoderDelta(current_ecd, yaw_last_feedback_ecd);

        if (!yaw_feedback_sample_seen)
        {
            yaw_feedback_sample_seen = 1U;
            yaw_feedback_stable_since_ms = now_ms;
        }
        else if (GimbalAbsCount(feedback_step) > YAW_ENCODER_MAX_STEP_COUNTS)
        {
            /* 单帧跳变超过约22.5deg时立即撤销使能，防止错误反馈驱动执行机构。 */
            yaw_feedback_stable = 0U;
            yaw_follow_ready = 0U;
            yaw_feedback_stable_since_ms = now_ms;
            yaw_home_travel_counts = 0;
            yaw_home_travel_debug = 0;
            if (yaw_home_state != YAW_HOME_FAULT)
                yaw_home_state = YAW_HOME_PENDING;
        }

        if (yaw_home_state == YAW_HOME_ACTIVE)
        {
            yaw_home_travel_counts += GimbalAbsCount(
                GimbalEncoderDelta(current_ecd, yaw_home_last_ecd));
            yaw_home_last_ecd = current_ecd;
            yaw_home_travel_debug = yaw_home_travel_counts;
        }

        yaw_last_feedback_ecd = current_ecd;
        yaw_last_feedback_sequence = yaw_motor->feedback_sequence;
        yaw_encoder_ecd = current_ecd;
        yaw_encoder_error_count = GimbalEncoderDelta(current_ecd, YAW_CHASSIS_ALIGN_ECD);
        yaw_encoder_relative_angle = (float)yaw_encoder_error_count * YAW_ENCODER_DEG_PER_COUNT;

        if (!yaw_feedback_stable &&
            now_ms - yaw_feedback_stable_since_ms >= YAW_FOLLOW_FEEDBACK_SETTLE_MS)
        {
            yaw_feedback_stable = 1U;
        }

    }

    uint8_t yaw_control_ready = yaw_online && yaw_feedback_stable;
    if (!yaw_control_ready)
    {
        LKMotorStop(yaw_motor);
        yaw_requested_ref = GimbalLimitYawReference(yaw_imu_control_angle);
        yaw_applied_ref = yaw_requested_ref;
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        yaw_was_online = 0U;
    }

    /* 急停优先级高于自动回零；解除急停后从当前编码器位置重新规划最短回零路径。 */
    if (gimbal_cmd_recv.gimbal_mode == GIMBAL_ZERO_FORCE &&
        yaw_home_state == YAW_HOME_ACTIVE)
    {
        LKMotorStop(yaw_motor);
        yaw_home_state = YAW_HOME_PENDING;
        yaw_home_travel_counts = 0;
        yaw_home_travel_debug = 0;
    }

    if (yaw_control_ready && gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE)
    {
        if (!YAW_STARTUP_HOME_ENABLE && yaw_home_state == YAW_HOME_PENDING)
            yaw_home_state = YAW_HOME_DONE;

        if (yaw_home_state == YAW_HOME_PENDING)
        {
            yaw_home_target_angle = GimbalEncoderTargetAngle(
                yaw_motor->measure.ecd, yaw_motor->measure.total_angle);
            yaw_home_start_time_ms = now_ms;
            yaw_home_last_ecd = yaw_motor->measure.ecd;
            yaw_home_travel_counts = 0;
            yaw_home_travel_debug = 0;
            yaw_home_state = YAW_HOME_ACTIVE;

            /* 切换反馈源前先清空两个PID，避免把IMU模式积分带入回零。 */
            LKMotorStop(yaw_motor);
        }

        if (yaw_home_state == YAW_HOME_ACTIVE)
        {
            if (GimbalAbsCount(yaw_encoder_error_count) <=
                YAW_STARTUP_HOME_TOLERANCE_COUNTS)
            {
                yaw_home_state = YAW_HOME_DONE;
                yaw_encoder_hold_ref = yaw_home_target_angle;
                LKMotorStop(yaw_motor);
                yaw_was_online = 0U;
            }
            else if (now_ms - yaw_home_start_time_ms > YAW_STARTUP_HOME_TIMEOUT_MS ||
                     yaw_home_travel_counts > YAW_STARTUP_HOME_MAX_TRAVEL_COUNTS)
            {
                /* 方向错误、机械卡死或反馈异常时锁止到下次重新上电。 */
                yaw_home_state = YAW_HOME_FAULT;
                LKMotorStop(yaw_motor);
            }
            else
            {
                GimbalSetEncoderAngleReference(yaw_home_target_angle,
                                               YAW_STARTUP_HOME_SPEED_RAD_S);
            }
        }
    }

    yaw_home_state_debug = (uint8_t)yaw_home_state;
    yaw_follow_ready = yaw_control_ready && yaw_home_state == YAW_HOME_DONE;

    /* 当前板只有LK YAW；PITCH命令保留在消息结构中，但不注册也不输出。 */
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    case GIMBAL_ZERO_FORCE:
        LKMotorStop(yaw_motor);
        /* 停止期间持续同步命令，并从当前姿态重新起步，防止恢复时追赶旧目标。 */
        yaw_requested_ref = GimbalLimitYawReference(yaw_imu_control_angle);
        yaw_applied_ref = yaw_requested_ref;
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        yaw_was_online = 0U;
        break;

    case GIMBAL_GYRO_MODE:
    case GIMBAL_FREE_MODE:
        if (!yaw_control_ready || yaw_home_state != YAW_HOME_DONE)
            break;

        {
            uint8_t encoder_follow_mode =
                gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE &&
                gimbal_cmd_recv.chassis_follow_active != 0U;

            /* 反馈源切换时清积分，并从当前值生成无跳变的保持目标。 */
            if (!yaw_was_online ||
                encoder_follow_mode != yaw_last_encoder_follow_mode)
            {
                LKMotorStop(yaw_motor);
                yaw_remote_speed_ref = 0.0f;
                yaw_remote_speed_active = 0U;

                if (encoder_follow_mode)
                {
                    yaw_encoder_hold_ref = GimbalEncoderTargetAngle(
                        yaw_motor->measure.ecd, yaw_motor->measure.total_angle);
                    yaw_requested_ref = yaw_encoder_hold_ref;
                    yaw_applied_ref = yaw_encoder_hold_ref;
                }
                else
                {
                    yaw_applied_ref = GimbalLimitYawReference(yaw_imu_control_angle);
                    yaw_requested_ref = yaw_applied_ref;
                }

                yaw_last_encoder_follow_mode = encoder_follow_mode;
                yaw_was_online = 1U;
            }

            if (encoder_follow_mode)
            {
                /*
                 * 右拨杆上档采用“打杆转速、回中机械对中”：
                 * 1. 打杆时沿用6e96341验证过的IMU角速度环，遥控器直接驱动YAW；
                 * 2. 同一个2rad/s目标前馈给底盘，编码器PD负责让底盘追上云台；
                 * 3. 回中后切回LK编码器角度环，主动回到固定机械零位40280。
                 * 这里只使用IMU角速度反馈，不使用IMU Yaw角度自稳。
                 */
                yaw_remote_input = gimbal_cmd_recv.yaw_speed_cmd;

                if (yaw_remote_input > -LK_YAW_REMOTE_DEADBAND &&
                    yaw_remote_input < LK_YAW_REMOTE_DEADBAND)
                {
                    if (yaw_remote_speed_active)
                    {
                        LKMotorStop(yaw_motor);
                        yaw_encoder_hold_ref = GimbalEncoderTargetAngle(
                            yaw_motor->measure.ecd, yaw_motor->measure.total_angle);
                        yaw_remote_speed_active = 0U;
                    }

                    yaw_remote_speed_ref = 0.0f;
                    GimbalSetEncoderAngleReference(
                        yaw_encoder_hold_ref, YAW_ENCODER_HOLD_MAX_SPEED_RAD_S);
                }
                else
                {
                    float new_speed_ref = yaw_remote_input *
                                          (YAW_FOLLOW_MAX_SPEED_RAD_S /
                                           LK_YAW_REMOTE_INPUT_MAX);
                    new_speed_ref = GimbalClamp(new_speed_ref,
                                                -YAW_FOLLOW_MAX_SPEED_RAD_S,
                                                YAW_FOLLOW_MAX_SPEED_RAD_S);

                    if (!yaw_remote_speed_active ||
                        yaw_remote_speed_ref * new_speed_ref < 0.0f)
                        LKMotorStop(yaw_motor);

                    yaw_remote_speed_ref = new_speed_ref;
                    yaw_remote_speed_active = 1U;
                    LKMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
                    yaw_motor->speed_PID.Kp = LK_YAW_SPEED_KP;
                    LKMotorOuterLoop(yaw_motor, SPEED_LOOP);
                    LKMotorEnable(yaw_motor);
                    LKMotorSetRef(yaw_motor, yaw_remote_speed_ref);
                }
                break;
            }

            LKMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
            LKMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
            yaw_motor->angle_PID.DeadBand = LK_YAW_IMU_HOLD_DEADBAND_DEG;
            yaw_motor->angle_PID.MaxOut = LK_YAW_STARTUP_SPEED_LIMIT_RAD_S;
            yaw_motor->speed_PID.Kp = LK_YAW_SPEED_KP;

            /* 其他模式保持原来的“IMU速度控制、回中后IMU角度保持”。 */
            yaw_remote_input = gimbal_cmd_recv.yaw_speed_cmd;

            if (yaw_remote_input > -LK_YAW_REMOTE_DEADBAND &&
                yaw_remote_input < LK_YAW_REMOTE_DEADBAND)
            {
                if (yaw_remote_speed_active)
                {
                    /* 从速度模式切换到位置保持前清空速度环积分。 */
                    LKMotorStop(yaw_motor);
                    yaw_applied_ref = GimbalLimitYawReference(yaw_imu_control_angle);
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

                /* 第一次打杆或直接反打时清空旧积分，让方向变化立即生效。 */
                if (!yaw_remote_speed_active ||
                    yaw_remote_speed_ref * new_speed_ref < 0.0f)
                    LKMotorStop(yaw_motor);

                yaw_remote_speed_ref = new_speed_ref;
                yaw_remote_speed_active = 1U;
                yaw_requested_ref = yaw_imu_control_angle;
                yaw_applied_ref = yaw_requested_ref;

                LKMotorOuterLoop(yaw_motor, SPEED_LOOP);
                LKMotorEnable(yaw_motor);
                LKMotorSetRef(yaw_motor, yaw_remote_speed_ref);
            }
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
    gimbal_feedback_data.yaw_encoder_relative_angle = yaw_encoder_relative_angle;
    gimbal_feedback_data.yaw_imu_control_angle = yaw_imu_control_angle;
    gimbal_feedback_data.yaw_encoder_error_count = yaw_encoder_error_count;
    gimbal_feedback_data.yaw_encoder_ecd = yaw_encoder_ecd;
    gimbal_feedback_data.yaw_follow_ready = yaw_follow_ready;

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
    /*
     * J-Scope RTT channel order — yaw 电机主要参数：
     *   signal0: 编码器原始值（计数，对中目标 YAW_CHASSIS_ALIGN_ECD）
     *   signal1: 角度环误差（deg）
     *   signal2: 电机转速（rad/s）
     *   signal3: 实际电流（原始 iq 值）
     */
    JScopeSend4((float)yaw_motor->measure.ecd,
                yaw_motor->angle_PID.Err,
                yaw_motor->measure.speed_rads,
                (float)yaw_motor->measure.real_current);
}

#endif /* NSE_LEGACY_SNAPSHOT_6D6860F_END */

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "bsp_dwt.h"
#include "bsp_jscope.h"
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

typedef enum
{
    YAW_HOME_PENDING = 0U,
    YAW_HOME_ACTIVE,
    YAW_HOME_DONE,
    YAW_HOME_FAULT,
} YawHomeState_e;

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
#define LK_YAW_IMU_HOLD_DEADBAND_DEG 0.2f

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
static float yaw_encoder_hold_ref;
static uint8_t yaw_was_online;
static uint8_t yaw_feedback_sample_seen;
static uint16_t yaw_last_feedback_ecd;
static uint32_t yaw_last_feedback_sequence;
static float yaw_feedback_stable_since_ms;
static YawHomeState_e yaw_home_state;
static float yaw_home_target_angle;
static float yaw_home_start_time_ms;
static uint16_t yaw_home_last_ecd;
static int32_t yaw_home_travel_counts;
static uint8_t yaw_last_encoder_follow_mode;

/*
 * 普通GYRO模式直接使用IMU YawTotalAngle，不建立“上电IMU=0°”的软件零位；
 * 上电回零和随动档使用LK原始编码器值减固定机械零位YAW_CHASSIS_ALIGN_ECD。
 * 这些变量保留为全局符号，便于实机调试器直接观察。
 */
float yaw_imu_control_angle;
float yaw_encoder_relative_angle;
int32_t yaw_encoder_error_count;
uint16_t yaw_encoder_ecd;
uint8_t yaw_feedback_stable;
uint8_t yaw_follow_ready;
uint8_t yaw_home_state_debug;
int32_t yaw_home_travel_debug;

/* 非static调试量：普通IMU模式下可观察遥控速度环输入和目标(rad/s)。 */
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

/* 计算16 bit单圈编码器最短计数差，避免跨0/65535时出现整圈跳变。 */
static int32_t GimbalEncoderDelta(uint16_t current, uint16_t reference)
{
    int32_t delta = (int32_t)current - (int32_t)reference;
    if (delta >= YAW_ENCODER_HALF_RANGE)
        delta -= YAW_ENCODER_COUNTS_PER_REV;
    else if (delta < -YAW_ENCODER_HALF_RANGE)
        delta += YAW_ENCODER_COUNTS_PER_REV;
    return delta;
}

static int32_t GimbalAbsCount(int32_t value)
{
    return value < 0 ? -value : value;
}

/* 掉线或异常跳变后重新执行完整稳定等待，期间云台和底盘都不允许输出。 */
static void GimbalResetFeedbackGate(float now_ms)
{
    yaw_feedback_sample_seen = 0U;
    yaw_feedback_stable = 0U;
    yaw_follow_ready = 0U;
    yaw_feedback_stable_since_ms = now_ms;
    yaw_home_travel_counts = 0;
    yaw_home_travel_debug = 0;
    if (yaw_home_state != YAW_HOME_FAULT)
        yaw_home_state = YAW_HOME_PENDING;
    yaw_home_state_debug = (uint8_t)yaw_home_state;
}

/* 计算当前总角度坐标系中距离最近的固定编码器零位目标。 */
static float GimbalEncoderTargetAngle(uint16_t current_ecd, float current_total_angle)
{
    int32_t error_counts = GimbalEncoderDelta(current_ecd, YAW_CHASSIS_ALIGN_ECD);
    return current_total_angle - (float)error_counts * YAW_ENCODER_DEG_PER_COUNT;
}

/* LK编码器角度/速度双环，用于上电回零和右拨杆上档的机械对齐保持。 */
static void GimbalSetEncoderAngleReference(float reference, float speed_limit)
{
    LKMotorChangeFeed(yaw_motor, ANGLE_LOOP, MOTOR_FEED);
    LKMotorChangeFeed(yaw_motor, SPEED_LOOP, MOTOR_FEED);
    yaw_motor->angle_PID.DeadBand = YAW_ENCODER_HOLD_DEADBAND_DEG;
    yaw_motor->angle_PID.MaxOut = speed_limit;
    LKMotorOuterLoop(yaw_motor, ANGLE_LOOP);
    LKMotorEnable(yaw_motor);
    LKMotorSetRef(yaw_motor, reference);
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
    /* IMU供普通自稳模式使用；回零和随动档改用LK电机编码器反馈。 */
    gimba_IMU_data = INS_Init();
    yaw_imu_control_angle = gimba_IMU_data->YawTotalAngle;
    yaw_start_angle = yaw_imu_control_angle;
    yaw_applied_ref = yaw_imu_control_angle;
    yaw_requested_ref = yaw_imu_control_angle;
    yaw_encoder_hold_ref = 0.0f;
    yaw_was_online = 0U;
    yaw_encoder_relative_angle = 0.0f;
    yaw_encoder_error_count = 0;
    yaw_encoder_ecd = 0U;
    yaw_feedback_stable = 0U;
    yaw_follow_ready = 0U;
    yaw_feedback_sample_seen = 0U;
    yaw_last_feedback_ecd = 0U;
    yaw_last_feedback_sequence = 0U;
    yaw_feedback_stable_since_ms = 0.0f;
    yaw_home_state = YAW_STARTUP_HOME_ENABLE ? YAW_HOME_PENDING : YAW_HOME_DONE;
    yaw_home_target_angle = 0.0f;
    yaw_home_start_time_ms = 0.0f;
    yaw_home_last_ecd = 0U;
    yaw_home_travel_counts = 0;
    yaw_last_encoder_follow_mode = 0U;
    yaw_home_state_debug = (uint8_t)yaw_home_state;
    yaw_home_travel_debug = 0;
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
                .DeadBand = LK_YAW_IMU_HOLD_DEADBAND_DEG,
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
            /* 直接使用IMU总角度；使能前把目标同步到当前值，不追逐人为0点。 */
            .other_angle_feedback_ptr = &yaw_imu_control_angle,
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

    /* IMU坐标只供普通自稳模式使用；机械回零和随动均读取LK编码器。 */
    yaw_imu_control_angle = gimba_IMU_data->YawTotalAngle;

    /*
     * LK连续在线500ms且相邻反馈无大跳变后才允许回零或控制。
     * 掉线、异常跳变会撤销使能，并在反馈重新稳定后重新回到YAW_CHASSIS_ALIGN_ECD。
     */
    float now_ms = DWT_GetTimeline_ms();
    uint8_t yaw_online = LKMotorIsOnline(yaw_motor);
    if (!yaw_online)
    {
        GimbalResetFeedbackGate(now_ms);
        yaw_encoder_ecd = 0U;
        yaw_encoder_error_count = 0;
        yaw_encoder_relative_angle = 0.0f;
    }
    else if (yaw_motor->feedback_sequence != yaw_last_feedback_sequence)
    {
        uint16_t current_ecd = yaw_motor->measure.ecd;
        int32_t feedback_step = GimbalEncoderDelta(current_ecd, yaw_last_feedback_ecd);

        if (!yaw_feedback_sample_seen)
        {
            yaw_feedback_sample_seen = 1U;
            yaw_feedback_stable_since_ms = now_ms;
        }
        else if (GimbalAbsCount(feedback_step) > YAW_ENCODER_MAX_STEP_COUNTS)
        {
            /* 单帧跳变超过约22.5deg时立即撤销使能，防止错误反馈驱动执行机构。 */
            yaw_feedback_stable = 0U;
            yaw_follow_ready = 0U;
            yaw_feedback_stable_since_ms = now_ms;
            yaw_home_travel_counts = 0;
            yaw_home_travel_debug = 0;
            if (yaw_home_state != YAW_HOME_FAULT)
                yaw_home_state = YAW_HOME_PENDING;
        }

        if (yaw_home_state == YAW_HOME_ACTIVE)
        {
            yaw_home_travel_counts += GimbalAbsCount(
                GimbalEncoderDelta(current_ecd, yaw_home_last_ecd));
            yaw_home_last_ecd = current_ecd;
            yaw_home_travel_debug = yaw_home_travel_counts;
        }

        yaw_last_feedback_ecd = current_ecd;
        yaw_last_feedback_sequence = yaw_motor->feedback_sequence;
        yaw_encoder_ecd = current_ecd;
        yaw_encoder_error_count = GimbalEncoderDelta(current_ecd, YAW_CHASSIS_ALIGN_ECD);
        yaw_encoder_relative_angle = (float)yaw_encoder_error_count * YAW_ENCODER_DEG_PER_COUNT;

        if (!yaw_feedback_stable &&
            now_ms - yaw_feedback_stable_since_ms >= YAW_FOLLOW_FEEDBACK_SETTLE_MS)
        {
            yaw_feedback_stable = 1U;
        }

    }

    uint8_t yaw_control_ready = yaw_online && yaw_feedback_stable;
    if (!yaw_control_ready)
    {
        LKMotorStop(yaw_motor);
        yaw_requested_ref = GimbalLimitYawReference(yaw_imu_control_angle);
        yaw_applied_ref = yaw_requested_ref;
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        yaw_was_online = 0U;
    }

    /* 急停优先级高于自动回零；解除急停后从当前编码器位置重新规划最短回零路径。 */
    if (gimbal_cmd_recv.gimbal_mode == GIMBAL_ZERO_FORCE &&
        yaw_home_state == YAW_HOME_ACTIVE)
    {
        LKMotorStop(yaw_motor);
        yaw_home_state = YAW_HOME_PENDING;
        yaw_home_travel_counts = 0;
        yaw_home_travel_debug = 0;
    }

    if (yaw_control_ready && gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE)
    {
        if (!YAW_STARTUP_HOME_ENABLE && yaw_home_state == YAW_HOME_PENDING)
            yaw_home_state = YAW_HOME_DONE;

        if (yaw_home_state == YAW_HOME_PENDING)
        {
            yaw_home_target_angle = GimbalEncoderTargetAngle(
                yaw_motor->measure.ecd, yaw_motor->measure.total_angle);
            yaw_home_start_time_ms = now_ms;
            yaw_home_last_ecd = yaw_motor->measure.ecd;
            yaw_home_travel_counts = 0;
            yaw_home_travel_debug = 0;
            yaw_home_state = YAW_HOME_ACTIVE;

            /* 切换反馈源前先清空两个PID，避免把IMU模式积分带入回零。 */
            LKMotorStop(yaw_motor);
        }

        if (yaw_home_state == YAW_HOME_ACTIVE)
        {
            if (GimbalAbsCount(yaw_encoder_error_count) <=
                YAW_STARTUP_HOME_TOLERANCE_COUNTS)
            {
                yaw_home_state = YAW_HOME_DONE;
                yaw_encoder_hold_ref = yaw_home_target_angle;
                LKMotorStop(yaw_motor);
                yaw_was_online = 0U;
            }
            else if (now_ms - yaw_home_start_time_ms > YAW_STARTUP_HOME_TIMEOUT_MS ||
                     yaw_home_travel_counts > YAW_STARTUP_HOME_MAX_TRAVEL_COUNTS)
            {
                /* 方向错误、机械卡死或反馈异常时锁止到下次重新上电。 */
                yaw_home_state = YAW_HOME_FAULT;
                LKMotorStop(yaw_motor);
            }
            else
            {
                GimbalSetEncoderAngleReference(yaw_home_target_angle,
                                               YAW_STARTUP_HOME_SPEED_RAD_S);
            }
        }
    }

    yaw_home_state_debug = (uint8_t)yaw_home_state;
    yaw_follow_ready = yaw_control_ready && yaw_home_state == YAW_HOME_DONE;

    /* 当前板只有LK YAW；PITCH命令保留在消息结构中，但不注册也不输出。 */
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    case GIMBAL_ZERO_FORCE:
        LKMotorStop(yaw_motor);
        /* 停止期间持续同步命令，并从当前姿态重新起步，防止恢复时追赶旧目标。 */
        yaw_requested_ref = GimbalLimitYawReference(yaw_imu_control_angle);
        yaw_applied_ref = yaw_requested_ref;
        yaw_remote_input = 0.0f;
        yaw_remote_speed_ref = 0.0f;
        yaw_remote_speed_active = 0U;
        yaw_was_online = 0U;
        break;

    case GIMBAL_GYRO_MODE:
    case GIMBAL_FREE_MODE:
        if (!yaw_control_ready || yaw_home_state != YAW_HOME_DONE)
            break;

        {
            uint8_t encoder_follow_mode =
                gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE &&
                gimbal_cmd_recv.chassis_follow_active != 0U;

            /* 反馈源切换时清积分，并从当前值生成无跳变的保持目标。 */
            if (!yaw_was_online ||
                encoder_follow_mode != yaw_last_encoder_follow_mode)
            {
                LKMotorStop(yaw_motor);
                yaw_remote_speed_ref = 0.0f;
                yaw_remote_speed_active = 0U;

                if (encoder_follow_mode)
                {
                    yaw_encoder_hold_ref = GimbalEncoderTargetAngle(
                        yaw_motor->measure.ecd, yaw_motor->measure.total_angle);
                    yaw_requested_ref = yaw_encoder_hold_ref;
                    yaw_applied_ref = yaw_encoder_hold_ref;
                }
                else
                {
                    yaw_applied_ref = GimbalLimitYawReference(yaw_imu_control_angle);
                    yaw_requested_ref = yaw_applied_ref;
                }

                yaw_last_encoder_follow_mode = encoder_follow_mode;
                yaw_was_online = 1U;
            }

            if (encoder_follow_mode)
            {
                /*
                 * 右拨杆上档采用“打杆转速、回中机械对中”：
                 * 1. 打杆时沿用6e96341验证过的IMU角速度环，遥控器直接驱动YAW；
                 * 2. 同一个2rad/s目标前馈给底盘，编码器PD负责让底盘追上云台；
                 * 3. 回中后切回LK编码器角度环，主动回到固定机械零位YAW_CHASSIS_ALIGN_ECD。
                 * 这里只使用IMU角速度反馈，不使用IMU Yaw角度自稳。
                 */
                yaw_remote_input = gimbal_cmd_recv.yaw_speed_cmd;

                if (yaw_remote_input > -LK_YAW_REMOTE_DEADBAND &&
                    yaw_remote_input < LK_YAW_REMOTE_DEADBAND)
                {
                    if (yaw_remote_speed_active)
                    {
                        LKMotorStop(yaw_motor);
                        yaw_encoder_hold_ref = GimbalEncoderTargetAngle(
                            yaw_motor->measure.ecd, yaw_motor->measure.total_angle);
                        yaw_remote_speed_active = 0U;
                    }

                    yaw_remote_speed_ref = 0.0f;
                    GimbalSetEncoderAngleReference(
                        yaw_encoder_hold_ref, YAW_ENCODER_HOLD_MAX_SPEED_RAD_S);
                }
                else
                {
                    float new_speed_ref = yaw_remote_input *
                                          (YAW_FOLLOW_MAX_SPEED_RAD_S /
                                           LK_YAW_REMOTE_INPUT_MAX);
                    new_speed_ref = GimbalClamp(new_speed_ref,
                                                -YAW_FOLLOW_MAX_SPEED_RAD_S,
                                                YAW_FOLLOW_MAX_SPEED_RAD_S);

                    if (!yaw_remote_speed_active ||
                        yaw_remote_speed_ref * new_speed_ref < 0.0f)
                        LKMotorStop(yaw_motor);

                    yaw_remote_speed_ref = new_speed_ref;
                    yaw_remote_speed_active = 1U;
                    LKMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
                    yaw_motor->speed_PID.Kp = LK_YAW_SPEED_KP;
                    LKMotorOuterLoop(yaw_motor, SPEED_LOOP);
                    LKMotorEnable(yaw_motor);
                    LKMotorSetRef(yaw_motor, yaw_remote_speed_ref);
                }
                break;
            }

            LKMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
            LKMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
            yaw_motor->angle_PID.DeadBand = LK_YAW_IMU_HOLD_DEADBAND_DEG;
            yaw_motor->angle_PID.MaxOut = LK_YAW_STARTUP_SPEED_LIMIT_RAD_S;
            yaw_motor->speed_PID.Kp = LK_YAW_SPEED_KP;

            /* 其他模式保持原来的“IMU速度控制、回中后IMU角度保持”。 */
            yaw_remote_input = gimbal_cmd_recv.yaw_speed_cmd;

            if (yaw_remote_input > -LK_YAW_REMOTE_DEADBAND &&
                yaw_remote_input < LK_YAW_REMOTE_DEADBAND)
            {
                if (yaw_remote_speed_active)
                {
                    /* 从速度模式切换到位置保持前清空速度环积分。 */
                    LKMotorStop(yaw_motor);
                    yaw_applied_ref = GimbalLimitYawReference(yaw_imu_control_angle);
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

                /* 第一次打杆或直接反打时清空旧积分，让方向变化立即生效。 */
                if (!yaw_remote_speed_active ||
                    yaw_remote_speed_ref * new_speed_ref < 0.0f)
                    LKMotorStop(yaw_motor);

                yaw_remote_speed_ref = new_speed_ref;
                yaw_remote_speed_active = 1U;
                yaw_requested_ref = yaw_imu_control_angle;
                yaw_applied_ref = yaw_requested_ref;

                LKMotorOuterLoop(yaw_motor, SPEED_LOOP);
                LKMotorEnable(yaw_motor);
                LKMotorSetRef(yaw_motor, yaw_remote_speed_ref);
            }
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
    gimbal_feedback_data.yaw_encoder_relative_angle = yaw_encoder_relative_angle;
    gimbal_feedback_data.yaw_imu_control_angle = yaw_imu_control_angle;
    gimbal_feedback_data.yaw_encoder_error_count = yaw_encoder_error_count;
    gimbal_feedback_data.yaw_encoder_ecd = yaw_encoder_ecd;
    gimbal_feedback_data.yaw_follow_ready = yaw_follow_ready;

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
    /*
     * J-Scope RTT channel order — yaw 电机主要参数：
     *   signal0: 编码器原始值（计数，对中目标 YAW_CHASSIS_ALIGN_ECD）
     *   signal1: 角度环误差（deg）
     *   signal2: 电机转速（rad/s）
     *   signal3: 实际电流（原始 iq 值）
     */
    JScopeSend4((float)yaw_motor->measure.ecd,
                yaw_motor->angle_PID.Err,
                yaw_motor->measure.speed_rads,
                (float)yaw_motor->measure.real_current);
}
#endif
