#include "runtime_support.h"
/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "stability_control.h"
#include "robot_def.h"

#include "chassis_power_adapter.h"
#include "rtt_monitor_config.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"
#include "bsp_usart.h"

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

/* 底盘类型: 0=麦轮(Mecanum), 1=全向轮(Omni X型) */
#define OMNI_DRIVE (CHASSIS_DRIVE_TYPE == CHASSIS_DRIVE_OMNI_X)

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据
static PIDInstance buffer_PID;             // 用于底盘的缓冲能量PID
static referee_info_t *referee_data;       // 用于获取裁判系统的数据
#if !defined(NSE_LOWER_BOARD)
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI
#endif
#if defined(NAVIGATION_USE_USART6)
static referee_info_t navigation_default_referee_data; // 导航模式下使用默认功率限制
#endif
float chassis_wz_for_gimbal = 0;            // 底盘当前实际角速度(°/s), 由offset_angle微分得到, 供云台yaw前馈

static SuperCapInstance *cap;                                       // 超级电容
DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back

// 底盘功率信息，每次 ChassisTask 末尾更新，调试时在这里看
ChassisPowerInfo chassis_power_info = {0};

/* 用于自旋变速策略的时间变量 */
// static float t;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;                      // 将云台系的速度投影到底盘
static float vt_lf, vt_rf, vt_lb, vt_rb;                  // 轮缘线速度解算结果,单位 mm/s
static float chassis_motor_ref_lf, chassis_motor_ref_rf;  // 电机转子目标角速度,单位 deg/s
#if !CHASSIS_ROTATE_USE_RELATIVE_PI
static NSERamp spin_ramp; /* 942a506斜坡方案留存，默认不启用。 */
#endif
/* 四轮逆解继续只作观测；当前自旋恢复用户确认有效的相对角差分PI。 */
float chassis_spin_command_deg_s, chassis_observed_wz_deg_s;
uint8_t chassis_observer_valid;
ChassisVelocityDebug_s chassis_velocity_debug;
static float chassis_motor_ref_lb, chassis_motor_ref_rb;  // 电机转子目标角速度,单位 deg/s

/* 随动调试量：角度误差、误差变化率、目标/输出速度和保护状态。 */
float chassis_follow_error_deg;
float chassis_follow_error_rate_deg_s;
float chassis_follow_target_wz;
float chassis_follow_output_wz;
uint8_t chassis_follow_holding;
uint8_t chassis_follow_fault;
static float chassis_follow_last_time_ms;
static float chassis_follow_last_error_deg;
static uint8_t chassis_follow_initialized;

static float ChassisClamp(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

static void ChassisFollowReset(void)
{
    chassis_follow_error_deg = 0.0f;
    chassis_follow_error_rate_deg_s = 0.0f;
    chassis_follow_target_wz = 0.0f;
    chassis_follow_output_wz = 0.0f;
    chassis_follow_holding = 1U;
    chassis_follow_fault = 0U;
    chassis_follow_last_error_deg = 0.0f;
    chassis_follow_initialized = 0U;
    chassis_follow_last_time_ms = DWT_GetTimeline_ms();
}

/**
 * @brief 根据云台相对固定编码器零位40280的角度生成底盘跟随速度。
 *
 * 目标offset_angle固定为0（即YAW编码器40280）。左摇杆目标速度作为前馈，
 * 相对编码器误差使用PD校正，再经过速度和加减速度限制。四个3508仍由各自
 * 的速度/电流内环跟踪运动学输出，不在单轮电机上重复叠加YAW位置PID。
 */
static float ChassisFollowCalculate(float offset_angle, float yaw_feedforward,
                                    uint8_t feedback_ready)
{
    float now_ms = DWT_GetTimeline_ms();

    if (!feedback_ready || !isfinite(offset_angle) || !isfinite(yaw_feedforward))
    {
        ChassisFollowReset();
        return 0.0f;
    }

    float dt_s = (now_ms - chassis_follow_last_time_ms) * 0.001f;
    if (chassis_follow_last_time_ms <= 0.0f || dt_s <= 0.0f || dt_s > 0.1f)
        dt_s = 0.005f;
    chassis_follow_last_time_ms = now_ms;

    chassis_follow_error_deg = offset_angle;
    float abs_error = fabsf(chassis_follow_error_deg);

    /*
     * 2rad/s打杆时偏角超过旧20deg阈值属于正常瞬态，不能因此永久停掉底盘。
     * 仅在接近四分之一圈时锁止；摇杆回中、YAW重新对中后自动恢复。
     */
    if (abs_error > CHASSIS_FOLLOW_ABORT_ERROR_DEG)
    {
        chassis_follow_fault = 1U;
        chassis_follow_target_wz = 0.0f;
        chassis_follow_output_wz = 0.0f;
        return 0.0f;
    }

    if (chassis_follow_fault)
    {
        if (abs_error <= CHASSIS_FOLLOW_FAULT_RECOVER_ERROR_DEG)
        {
            chassis_follow_fault = 0U;
            chassis_follow_initialized = 0U;
            chassis_follow_holding = 1U;
            chassis_follow_last_error_deg = chassis_follow_error_deg;
            chassis_follow_error_rate_deg_s = 0.0f;
        }
        else
        {
            chassis_follow_target_wz = 0.0f;
            chassis_follow_output_wz = 0.0f;
            return 0.0f;
        }
    }

    if (!chassis_follow_initialized)
    {
        chassis_follow_last_error_deg = chassis_follow_error_deg;
        chassis_follow_error_rate_deg_s = 0.0f;
        chassis_follow_initialized = 1U;
        chassis_follow_holding = abs_error <= CHASSIS_FOLLOW_RESUME_ERROR_DEG;
        return 0.0f;
    }

    float previous_error = chassis_follow_last_error_deg;
    float raw_error_rate = (chassis_follow_error_deg - previous_error) / dt_s;
    raw_error_rate = ChassisClamp(raw_error_rate,
                                  -CHASSIS_FOLLOW_MAX_ERROR_RATE_DEG_S,
                                  CHASSIS_FOLLOW_MAX_ERROR_RATE_DEG_S);
    chassis_follow_error_rate_deg_s += CHASSIS_FOLLOW_D_FILTER *
                                       (raw_error_rate - chassis_follow_error_rate_deg_s);
    chassis_follow_last_error_deg = chassis_follow_error_deg;

    uint8_t crossed_zero = 0U;
    /* 穿过零点时撤销角度校正量；共同角速度前馈仍可继续，保持云台和底盘同速。 */
    if ((previous_error > 0.0f && chassis_follow_error_deg <= 0.0f) ||
        (previous_error < 0.0f && chassis_follow_error_deg >= 0.0f))
    {
        chassis_follow_holding = 1U;
        crossed_zero = 1U;
    }

    /*
     * 死区（带迟滞）：|offset_angle| 落入 DEADBAND 内时底盘停止纠偏，直到误差
     * 重新超过 RESUME 才恢复。云台回中后会用自己的编码器角度环保持 40280，
     * 若底盘仍按同一个 encoder 误差去追，两套回路会围绕机械齿隙反复对顶，
     * 云台电机因此来回微振、加速磨损。给底盘留这段静区，把精对中交给云台，
     * 底盘只在明显偏离时追一次；打杆时的角速度前馈不受死区影响，仍照常输出。
     */
    float control = 0.0f;
    if (chassis_follow_holding)
    {
        if (!crossed_zero && abs_error > CHASSIS_FOLLOW_RESUME_ERROR_DEG)
            chassis_follow_holding = 0U;
    }
    else if (abs_error <= CHASSIS_FOLLOW_DEADBAND_DEG)
    {
        chassis_follow_holding = 1U;
    }

    /*
     * 编码器纠偏只在打杆时有效：打杆时云台走 IMU 世界角速度环，底盘转才能改变
     * 相对角、追平漂移。摇杆回中后云台切回编码器角度环自己回中，此时 ecd 只有
     * 云台电机能改，底盘再追只是围绕同一个误差对顶，故直接停 PD。
     * 前馈项不受影响：回中时 yaw_feedforward 本身为 0。
     */
    uint8_t stick_active = fabsf(yaw_feedforward) > 0.5f;

    if (!chassis_follow_holding && stick_active)
    {
        control = CHASSIS_FOLLOW_KP * chassis_follow_error_deg +
                  CHASSIS_FOLLOW_KD * chassis_follow_error_rate_deg_s;
        /* 微分项不能单独把底盘推离零点。 */
        if (control * chassis_follow_error_deg < 0.0f)
            control = 0.0f;
    }

    chassis_follow_target_wz =
        CHASSIS_FOLLOW_FEEDFORWARD_DIRECTION * yaw_feedforward +
        CHASSIS_FOLLOW_DIRECTION * control;
    chassis_follow_target_wz = ChassisClamp(chassis_follow_target_wz,
                                             -CHASSIS_FOLLOW_MAX_WZ_DEG_S,
                                             CHASSIS_FOLLOW_MAX_WZ_DEG_S);

    uint8_t decelerating = chassis_follow_target_wz * chassis_follow_output_wz <= 0.0f ||
                           fabsf(chassis_follow_target_wz) < fabsf(chassis_follow_output_wz);
    float max_step = (decelerating ? CHASSIS_FOLLOW_MAX_DECEL_DEG_S2 :
                                     CHASSIS_FOLLOW_MAX_ACCEL_DEG_S2) * dt_s;
    float speed_delta = ChassisClamp(chassis_follow_target_wz - chassis_follow_output_wz,
                                     -max_step,
                                     max_step);
    chassis_follow_output_wz += speed_delta;
    return chassis_follow_output_wz;
}

static void ChassisSetPowerLimit(void)
{
    /* 用户2026-11-15指定固定100W；功率模型和限流继续执行，裁判功率不覆盖该联调值。 */
    ChassisPowerAdapter_SetLimit(NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT);
    chassis_velocity_debug.power_limit_from_referee = 0;
}

void ChassisInit()
{
    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 4.5, // 4.5
                .Ki = 0.5,   // 0
                .Kd = 0,   // 0
                .IntegralLimit = 3000,// 积分限幅
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,// PID优化选项
                /* 来源7938118：.MaxOut = 15000；当前四轮降额限幅见robot_def.h。 */
                .MaxOut = CHASSIS_MOTOR_CURRENT_LIMIT_RAW,
                .Output_LPF_RC = 0.3,// 输出滤波器RC
            },
             .current_PID = {
                .Kp = 1,
                .Ki = 0,   // 0
                .Kd = 0,   // 0
                /* 来源7938118：.MaxOut = 15000；当前与速度环共用降额限幅。 */
                .MaxOut = CHASSIS_MOTOR_CURRENT_LIMIT_RAW,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 速度环输出电流目标，功率管理在PID之后限流
            .close_loop_type = SPEED_LOOP|CURRENT_LOOP, // 速度环+电流环 双环串级
        },
        .motor_type = M3508,
    };
    //  @todo: 当前还没有设置电机的正反转,仍然需要手动添加reference的正负号,需要电机module的支持,待修改.
    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_LF_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_LF_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_lf = DJIMotorInit(&chassis_motor_config);
    NSECheckTask(motor_lf);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_RF_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_RF_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_rf = DJIMotorInit(&chassis_motor_config);
    NSECheckTask(motor_rf);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_LB_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_LB_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_lb = DJIMotorInit(&chassis_motor_config);
    NSECheckTask(motor_lb);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_RB_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_RB_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_rb =DJIMotorInit(&chassis_motor_config);
    NSECheckTask(motor_rb);
#if defined(NAVIGATION_USE_USART6)
    navigation_default_referee_data.GameRobotState.chassis_power_limit = NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT;
    referee_data = &navigation_default_referee_data;
#else
    referee_data = UITaskInit(&huart6, &ui_data); // 裁判系统初始化,会同时初始化UI
#endif

/* Buffer环暂未测试，逻辑是计算期望buffer与实际buffer的差值，转换为冗余的功率，todo：输入给功率控制部分，待完善 */
    PID_Init_Config_s Buffer_pid_conf = {
        .Kp = 0.1,
        .Ki = 0,
        .Kd = 0,
        .IntegralLimit = 1000,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = 1000,
    };
    PIDInit(&buffer_PID, &Buffer_pid_conf); // 缓冲能量PID初始化
    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x302, // 超级电容默认接收id
            .rx_id = 0x301, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化

    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif                                          // CHASSIS_BOARD

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    NSECheckTask(chassis_sub);
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
    NSECheckTask(chassis_pub);
#endif // ONE_BOARD

    // 初始化底盘功率适配层,迁移底盘时优先检查此模块的电机绑定和功率配置.
    ChassisPowerAdapter_Init(motor_lf, motor_rf, motor_lb, motor_rb);
    ChassisSetPowerLimit(); // 机器人初始化结束前即设置100W，不等待首个应用周期。

}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
/**
 * @brief 计算每个轮毂电机的输出,正运动学解算
 *        用宏进行预替换减小开销,运动解算具体过程参考教程
 */
#if !OMNI_DRIVE
static void MecanumCalculate()
{
    vt_lf = -chassis_vx - chassis_vy - chassis_cmd_recv.wz * LF_CENTER;
    vt_rf = -chassis_vx + chassis_vy - chassis_cmd_recv.wz * RF_CENTER;
    vt_lb = chassis_vx - chassis_vy - chassis_cmd_recv.wz * LB_CENTER;
    vt_rb = chassis_vx + chassis_vy - chassis_cmd_recv.wz * RB_CENTER;
}
#endif /* !OMNI_DRIVE */

#if OMNI_DRIVE
#define COS45 0.70710678f
// 来源7938118：旧麦轮力臂325mm不适用于本车465mm平行轮间距。
#if 0
#define OMNI_L (LF_CENTER)
#else
#define OMNI_L (CHASSIS_OMNI_LEVER_MM * DEGREE_2_RAD) // mm/(deg/s)
#endif

/**
 * @brief 四轮全向轮运动学解算 (X 型排列, 轮子互成 90°)
 *
 * 轮子布局:  RF=45°, LF=135°, LB=225°, RB=315°
 * 公式: v_i = vx*cos(θ) + vy*sin(θ) + wz*L
 */
static void OmniCalculate()
{
    /* 来源7938118：旧内联投影保留；当前使用可回归的正逆解，平动符号不变。 */
#if 0
    // 当前实车前后、左右方向均与命令相反，因此反转 vx 和 vy 投影项；wz 保持不变。
    vt_rf =  chassis_vy * COS45 + chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
    vt_lf = -chassis_vy * COS45 + chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
    vt_lb = -chassis_vy * COS45 - chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
    vt_rb =  chassis_vy * COS45 - chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
#else
    ChassisBodyVelocity_s body = {chassis_vx, chassis_vy, chassis_cmd_recv.wz};
    float wheel[4];
    (void)ChassisOmniInverse(&body, CHASSIS_OMNI_LEVER_MM, wheel);
    vt_lf = wheel[0]; vt_rf = wheel[1]; vt_lb = wheel[2]; vt_rb = wheel[3];
#endif
}
#endif /* OMNI_DRIVE */

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
    // 将轮缘线速度(mm/s)换算为 C620 反馈同单位的电机转子角速度(deg/s).
    chassis_motor_ref_lf = vt_lf * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;
    chassis_motor_ref_rf = vt_rf * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;
    chassis_motor_ref_lb = vt_lb * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;
    chassis_motor_ref_rb = vt_rb * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;

    ChassisPowerAdapter_SetMotorRef(chassis_motor_ref_lf,
                                    chassis_motor_ref_rf,
                                    chassis_motor_ref_lb,
                                    chassis_motor_ref_rb);
    /* 来源d8132b8旧调用：ChassisPowerAdapter_UpdateError();
     * 当前权重只在1kHz LimitCurrent中更新，避免200Hz/1kHz跨任务半组double误差。 */
}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
    /* 来源7938118空估速函数保留作对照，当前实现见下方。 */
#if 0
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    // chassis_feedback_data.vx vy wz =
    //  ...
#else
    chassis_velocity_debug.tick_ms = HAL_GetTick();
    chassis_velocity_debug.body = (ChassisBodyVelocity_s){0};
    chassis_observer_valid = chassis_velocity_debug.valid = 0;
    chassis_observed_wz_deg_s = 0;
#if OMNI_DRIVE
    DJIMotorInstance *wheels[4] = {motor_lf, motor_rf, motor_lb, motor_rb};
    float linear[4];
    for (unsigned i = 0; i < 4; ++i)
    {
        if (!wheels[i] || !wheels[i]->feed_cnt || !DaemonIsOnline(wheels[i]->daemon)) return;
        float speed = wheels[i]->measure.speed_aps;
        if (wheels[i]->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE) speed = -speed;
        if (!isfinite(speed)) return;
        linear[i] = speed / CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;
    }
    chassis_observer_valid = chassis_velocity_debug.valid =
        ChassisOmniForward(linear, CHASSIS_OMNI_LEVER_MM, &chassis_velocity_debug.body);
    chassis_observed_wz_deg_s = chassis_velocity_debug.body.wz_deg_s;
#endif
#endif
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
#endif // CHASSIS_BOARD

#if CHASSIS_WHEEL_TEST_MODE == CHASSIS_WHEEL_TEST_ENABLE
    chassis_cmd_recv.chassis_mode = CHASSIS_NO_FOLLOW;
    chassis_cmd_recv.vx = 0.0f;
    chassis_cmd_recv.vy = 0.0f;
    chassis_cmd_recv.wz = 0.0f;
    chassis_cmd_recv.offset_angle = 0.0f;
#endif

    /* 来源7938118：旧裁判优先/80W降级保留。用户现要求固定100W，生效实现见#else。 */
#if 0
    RefereeBoardStatus live_referee;
    RefereeGetBoardStatus(&live_referee);
    chassis_velocity_debug.power_limit_from_referee = !!(live_referee.valid & BP_REF_STATE);
    /* 缺失数据时保留明确的80W降级配置；有效裁判值优先，不能一直使用初始化假数据。 */
    ChassisPowerAdapter_SetLimit((live_referee.valid&BP_REF_STATE)?
        live_referee.chassis_power_limit_w:NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT);
#else
    ChassisSetPowerLimit();
#endif
    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
    }
    else
    { // 正常工作
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
    }

    // 根据 offset_angle 变化率估算底盘实际角速度, 供云台 yaw 前馈
    {
        static float last_wz_offset = 0, last_wz_time = 0;
        float now = DWT_GetTimeline_ms();
        float dt = now - last_wz_time;
        if (dt > 1.0f)
        {
            float delta = chassis_cmd_recv.offset_angle - last_wz_offset;
            if (delta > 180.0f)  delta -= 360.0f;
            if (delta < -180.0f) delta += 360.0f;
            chassis_wz_for_gimbal = delta / dt * 1000.0f;
        }
        last_wz_offset = chassis_cmd_recv.offset_angle;
        last_wz_time = now;
    }

#if CHASSIS_ROTATE_USE_RELATIVE_PI
    /* 小陀螺相对角PI状态：切出模式时必须复位，避免再次切入时把非小陀螺时长计入dt导致积分打满爆冲。 */
    static float rot_last_offset = 0.0f, rot_last_time = 0.0f, rot_iout = 0.0f;
    static float rot_last_actual_wz = 0.0f;
    static uint8_t rot_active = 0U;
#endif
    if(chassis_cmd_recv.chassis_mode!=CHASSIS_ROTATE) {
#if !CHASSIS_ROTATE_USE_RELATIVE_PI
        (void)NSERampStep(&spin_ramp,0,1000,300,500,HAL_GetTick(),0);
#else
        rot_active = 0U;
        rot_iout = 0.0f;
        rot_last_actual_wz = 0.0f;
#endif
        chassis_spin_command_deg_s=0;
    }
    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_ZERO_FORCE:
        chassis_cmd_recv.wz = 0.0f;
        ChassisFollowReset();
        break;
    case CHASSIS_NO_FOLLOW: // 不跟随云台,保留上层遥控器传入的 wz,允许左摇杆控制旋转
        // chassis_cmd_recv.wz 已由 robot_cmd.c 根据左摇杆写入，此处不能再清零。
        ChassisFollowReset();
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW:
        chassis_cmd_recv.wz = ChassisFollowCalculate(
            chassis_cmd_recv.offset_angle, chassis_cmd_recv.follow_wz_feedforward,
            chassis_cmd_recv.gimbal_yaw_follow_ready);
        break;
    case CHASSIS_ROTATE: // 小陀螺：底盘自旋，云台用IMU反向转保持世界指向
    {
        ChassisFollowReset();
#if CHASSIS_ROTATE_USE_RELATIVE_PI
        /* 来源a61df64：原e563b96恢复段不复位时间/积分状态且输出无限幅，切出再切入首帧dt可达数分钟、
         * 瞬间打满rot_iout并使wz冲至~2500 deg/s；旧实现保留于#if 0，当前增加模式复位、dt钳位与wz限幅。 */
#if 0 /* NSE_SPIN_LEGACY_NO_RESET_A61DF64 */
        static float last_offset = 0, last_time = 0, rot_iout = 0;
        float now = DWT_GetTimeline_ms();
        float dt = now - last_time;

        float actual_wz = 0;
        if (dt > 1.0f)
        {
            float delta = chassis_cmd_recv.offset_angle - last_offset;
            if (delta > 180.0f)  delta -= 360.0f;   // 处理 ±180° 跳变
            if (delta < -180.0f) delta += 360.0f;
            actual_wz = delta / dt * 1000.0f;        // °/s
        }

        // PI 闭环：目标自旋速度，实际不够就加输出，超了就减
        float error = CHASSIS_ROTATE_TARGET_WZ_DEG_S + actual_wz;
        float kp = 3.0f, ki = 0.3f;
        rot_iout += error * dt * ki * 0.001f;
        LIMIT_MIN_MAX(rot_iout, -500, 500);

        chassis_cmd_recv.wz = CHASSIS_ROTATE_TARGET_WZ_DEG_S + kp * error + rot_iout;

        last_offset = chassis_cmd_recv.offset_angle;
        last_time = now;
#else
        float now = DWT_GetTimeline_ms();
        float dt = 0.0f;
        float actual_wz = 0.0f;
        if (!rot_active)
        {
            rot_last_offset = chassis_cmd_recv.offset_angle;
            rot_last_time = now;
            rot_iout = 0.0f;
            rot_last_actual_wz = 0.0f;
            rot_active = 1U;
        }
        else
        {
            dt = now - rot_last_time;
            if (!isfinite(dt) || dt < 0.0f)
                dt = 0.0f;
            if (dt > 50.0f)
                dt = 50.0f;
            /*
             * offset_angle 是云台相对底盘的夹角。云台被IMU锁在世界系时，底盘正转会让
             * 该夹角减小，所以 offset_angle 变化率 = 底盘真实转速的相反数。因此闭环用
             * 「目标 + actual_wz」，不能用「目标 - actual_wz」，后者是正反馈会疯转。
             */
#if 0 /* 7e38d39 */
            if (dt > 1.0f)
            {
                float delta = chassis_cmd_recv.offset_angle - rot_last_offset;
                if (delta > 180.0f)  delta -= 360.0f;   // 处理 ±180° 跳变
                if (delta < -180.0f) delta += 360.0f;
                actual_wz = delta / dt * 1000.0f;        // °/s
            }
#else
            /* T6-gimbal-500hz：500 Hz(2 ms) 周期下偶发 dt<=1 ms 短拍(如上一拍刚执行 CAN2 发包)时，
             * offset_angle 未更新，沿用上一拍 actual_wz 且不推进基准时刻，避免 actual_wz 归零使 wz 突跳至限幅。 */
            if (dt > 1.0f)
            {
                float delta = chassis_cmd_recv.offset_angle - rot_last_offset;
                if (delta > 180.0f)  delta -= 360.0f;   // 处理 ±180° 跳变
                if (delta < -180.0f) delta += 360.0f;
                actual_wz = delta / dt * 1000.0f;        // °/s
                rot_last_actual_wz = actual_wz;
                rot_last_offset = chassis_cmd_recv.offset_angle;
                rot_last_time = now;
            }
            else
            {
                actual_wz = rot_last_actual_wz;
            }
#endif
        }

        // PI 闭环：目标自旋速度，实际不够就加输出，超了就减
#if 0 /* bb4dc53 */
        float error = CHASSIS_ROTATE_TARGET_WZ_DEG_S + actual_wz;
#else
        float gimbal_wz = isfinite(chassis_cmd_recv.gimbal_wz_deg_s) ?
            chassis_cmd_recv.gimbal_wz_deg_s * CHASSIS_ROTATE_GIMBAL_WZ_DIR : 0.0f;
        float error = CHASSIS_ROTATE_TARGET_WZ_DEG_S + (actual_wz - gimbal_wz);
#endif
        float kp = 3.0f, ki = 0.3f;
#if 0 /* 7e38d39 */
        rot_iout += error * dt * ki * 0.001f;
        LIMIT_MIN_MAX(rot_iout, -500.0f, 500.0f);

        chassis_cmd_recv.wz = CHASSIS_ROTATE_TARGET_WZ_DEG_S + kp * error + rot_iout;
        LIMIT_MIN_MAX(chassis_cmd_recv.wz, -CHASSIS_ROTATE_MAX_WZ_DEG_S, CHASSIS_ROTATE_MAX_WZ_DEG_S);

        rot_last_offset = chassis_cmd_recv.offset_angle;
        rot_last_time = now;
#else
        /* T6-gimbal-500hz：积分仅在 dt>1 ms 的有效微分拍按 dt 推进，避免短拍重复累加同一 dt；
         * rot_last_offset/rot_last_time 已在有效微分拍同步更新，不再无条件覆盖。 */
        if (dt > 1.0f)
        {
            rot_iout += error * dt * ki * 0.001f;
            LIMIT_MIN_MAX(rot_iout, -500.0f, 500.0f);
        }

        chassis_cmd_recv.wz = CHASSIS_ROTATE_TARGET_WZ_DEG_S + kp * error + rot_iout;
        LIMIT_MIN_MAX(chassis_cmd_recv.wz, -CHASSIS_ROTATE_MAX_WZ_DEG_S, CHASSIS_ROTATE_MAX_WZ_DEG_S);
#endif
#endif
#else
        /* 942a506方案默认停用留存；不叠加到恢复后的PI上。 */
        chassis_cmd_recv.wz=NSERampStep(&spin_ramp,CHASSIS_ROTATE_TARGET_WZ_DEG_S,
            CHASSIS_ROTATE_MAX_WZ_DEG_S,CHASSIS_ROTATE_ACCEL_DEG_S2,CHASSIS_ROTATE_DECEL_DEG_S2,HAL_GetTick(),1);
#endif
        chassis_spin_command_deg_s=chassis_cmd_recv.wz;

        break;
    }
    default:
        chassis_cmd_recv.wz = 0.0f;
        ChassisFollowReset();
        break;
    }

    /* 逆解当前X型全向轮；必须先恢复各电机安装反向，统一到运动学轮缘坐标。 */
    /* 来源7938118：旧观测只求wz；当前完整正解位于EstimateSpeed。 */
#if 0
    chassis_observer_valid=0;
#if OMNI_DRIVE
    DJIMotorInstance *wheels[4]={motor_lf,motor_rf,motor_lb,motor_rb};
    float sum=0;uint8_t valid=1;
    for(unsigned i=0;i<4;i++) {
        if(!wheels[i]||!wheels[i]->feed_cnt||!DaemonIsOnline(wheels[i]->daemon)){valid=0;break;}
        float speed=wheels[i]->measure.speed_aps;
        if(wheels[i]->motor_settings.motor_reverse_flag==MOTOR_DIRECTION_REVERSE)speed=-speed;
        if(!isfinite(speed)){valid=0;break;}sum+=speed/CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;
    }
    chassis_observed_wz_deg_s=valid?sum/(4.0f*OMNI_L):0;
    chassis_observer_valid=valid;
#endif
#endif
    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)
    static float sin_theta, cos_theta;
    float motion_angle = CHASSIS_CMD_DIR_TRIM_DEG * DEGREE_2_RAD;
    if (chassis_cmd_recv.chassis_mode != CHASSIS_NO_FOLLOW)
    {
        motion_angle = (chassis_cmd_recv.offset_angle + CHASSIS_CMD_DIR_TRIM_DEG) * DEGREE_2_RAD;
    }
    /*当底盘需要跟随云台时，用云台与底盘的夹角来旋转速度向量，实现“前进方向始终以云台指向为准”；
    当底盘不跟随时，则不叠加 offset 角度，直接用默认方向角进行解算。*/
    cos_theta = arm_cos_f32(motion_angle);
    sin_theta = arm_sin_f32(motion_angle);
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;

    // 根据控制模式进行正运动学解算,计算底盘输出
#if OMNI_DRIVE
    OmniCalculate();
#else
    MecanumCalculate();
#endif

#if CHASSIS_WHEEL_TEST_MODE == CHASSIS_WHEEL_TEST_ENABLE
    vt_lf = 0.0f;
    vt_rf = 0.0f;
    vt_lb = 0.0f;
    vt_rb = 0.0f;
#if CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_LF
    vt_lf = CHASSIS_WHEEL_TEST_SPEED;
#elif CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_RF
    vt_rf = CHASSIS_WHEEL_TEST_SPEED;
#elif CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_LB
    vt_lb = CHASSIS_WHEEL_TEST_SPEED;
#elif CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_RB
    vt_rb = CHASSIS_WHEEL_TEST_SPEED;
#endif
#endif


    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    LimitChassisOutput();

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
    // chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
    // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
    // chassis_feedback_data.bullet_speed = referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
    // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_heat0;

    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD

    // 更新底盘功率信息结构体（调试用）
    chassis_power_info.predict_power_w = ChassisPowerAdapter_GetPredictPower();
    chassis_power_info.actual_power_w  = ChassisPowerAdapter_GetActualPower();
    chassis_power_info.power_limit_w   = ChassisPowerAdapter_GetLimit();

    /* 来源7938118：旧LF文本保留对照；当前由统一单轮11通道模式显示，避免格式化文本干扰控制。 */
#if 0
    {
        static int log_cnt = 0;
        if (++log_cnt >= 100)
        {
            log_cnt = 0;
            char spd[16], cur[16], pwr[16];
            Float2Str(spd, motor_lf->measure.speed_aps);
            Float2Str(cur, (float)motor_lf->measure.real_current);
            Float2Str(pwr, motor_lf->power_data.electrical_power_w);
            LOG("LF 速度=%s °/s  电流=%s  功率=%s W", spd, cur, pwr);
        }
    }
#endif
}


/* =============================================================================
 * 历史完整源码留存（只供对照，不参与当前编译）
 * 来源：CAN2改造前提交6d6860f，原路径：NSE-AI-Roboat/application/chassis/chassis.c
 * 当前生效实现位于本文件上方。按用户要求保留过去代码，不用删除代替停用。
 * 该区是历史快照；若要恢复旧方案，需要同时核对协议、角色、接口和构建，不能单独启用。
 * ============================================================================= */
#if 0 /* NSE_LEGACY_SNAPSHOT_6D6860F_BEGIN */
/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "robot_def.h"

#include "chassis_power_adapter.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"
#include "bsp_usart.h"

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

/* 底盘类型: 0=麦轮(Mecanum), 1=全向轮(Omni X型) */
#define OMNI_DRIVE (CHASSIS_DRIVE_TYPE == CHASSIS_DRIVE_OMNI_X)

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据
static PIDInstance buffer_PID;             // 用于底盘的缓冲能量PID
static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI
#if defined(NAVIGATION_USE_USART6)
static referee_info_t navigation_default_referee_data; // 导航模式下使用默认功率限制
#endif
float chassis_wz_for_gimbal = 0;            // 底盘当前实际角速度(°/s), 由offset_angle微分得到, 供云台yaw前馈

static SuperCapInstance *cap;                                       // 超级电容
DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back

// 底盘功率信息，每次 ChassisTask 末尾更新，调试时在这里看
ChassisPowerInfo chassis_power_info = {0};

/* 用于自旋变速策略的时间变量 */
// static float t;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;                      // 将云台系的速度投影到底盘
static float vt_lf, vt_rf, vt_lb, vt_rb;                  // 轮缘线速度解算结果,单位 mm/s
static float chassis_motor_ref_lf, chassis_motor_ref_rf;  // 电机转子目标角速度,单位 deg/s
static float chassis_motor_ref_lb, chassis_motor_ref_rb;  // 电机转子目标角速度,单位 deg/s

/* 随动调试量：角度误差、误差变化率、目标/输出速度和保护状态。 */
float chassis_follow_error_deg;
float chassis_follow_error_rate_deg_s;
float chassis_follow_target_wz;
float chassis_follow_output_wz;
uint8_t chassis_follow_holding;
uint8_t chassis_follow_fault;
static float chassis_follow_last_time_ms;
static float chassis_follow_last_error_deg;
static uint8_t chassis_follow_initialized;

static float ChassisClamp(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

static void ChassisFollowReset(void)
{
    chassis_follow_error_deg = 0.0f;
    chassis_follow_error_rate_deg_s = 0.0f;
    chassis_follow_target_wz = 0.0f;
    chassis_follow_output_wz = 0.0f;
    chassis_follow_holding = 1U;
    chassis_follow_fault = 0U;
    chassis_follow_last_error_deg = 0.0f;
    chassis_follow_initialized = 0U;
    chassis_follow_last_time_ms = DWT_GetTimeline_ms();
}

/**
 * @brief 根据云台相对固定编码器零位40280的角度生成底盘跟随速度。
 *
 * 目标offset_angle固定为0（即YAW编码器40280）。左摇杆目标速度作为前馈，
 * 相对编码器误差使用PD校正，再经过速度和加减速度限制。四个3508仍由各自
 * 的速度/电流内环跟踪运动学输出，不在单轮电机上重复叠加YAW位置PID。
 */
static float ChassisFollowCalculate(float offset_angle, float yaw_feedforward,
                                    uint8_t feedback_ready)
{
    float now_ms = DWT_GetTimeline_ms();

    if (!feedback_ready || !isfinite(offset_angle) || !isfinite(yaw_feedforward))
    {
        ChassisFollowReset();
        return 0.0f;
    }

    float dt_s = (now_ms - chassis_follow_last_time_ms) * 0.001f;
    if (chassis_follow_last_time_ms <= 0.0f || dt_s <= 0.0f || dt_s > 0.1f)
        dt_s = 0.005f;
    chassis_follow_last_time_ms = now_ms;

    chassis_follow_error_deg = offset_angle;
    float abs_error = fabsf(chassis_follow_error_deg);

    /*
     * 2rad/s打杆时偏角超过旧20deg阈值属于正常瞬态，不能因此永久停掉底盘。
     * 仅在接近四分之一圈时锁止；摇杆回中、YAW重新对中后自动恢复。
     */
    if (abs_error > CHASSIS_FOLLOW_ABORT_ERROR_DEG)
    {
        chassis_follow_fault = 1U;
        chassis_follow_target_wz = 0.0f;
        chassis_follow_output_wz = 0.0f;
        return 0.0f;
    }

    if (chassis_follow_fault)
    {
        if (abs_error <= CHASSIS_FOLLOW_FAULT_RECOVER_ERROR_DEG)
        {
            chassis_follow_fault = 0U;
            chassis_follow_initialized = 0U;
            chassis_follow_holding = 1U;
            chassis_follow_last_error_deg = chassis_follow_error_deg;
            chassis_follow_error_rate_deg_s = 0.0f;
        }
        else
        {
            chassis_follow_target_wz = 0.0f;
            chassis_follow_output_wz = 0.0f;
            return 0.0f;
        }
    }

    if (!chassis_follow_initialized)
    {
        chassis_follow_last_error_deg = chassis_follow_error_deg;
        chassis_follow_error_rate_deg_s = 0.0f;
        chassis_follow_initialized = 1U;
        chassis_follow_holding = abs_error <= CHASSIS_FOLLOW_RESUME_ERROR_DEG;
        return 0.0f;
    }

    float previous_error = chassis_follow_last_error_deg;
    float raw_error_rate = (chassis_follow_error_deg - previous_error) / dt_s;
    raw_error_rate = ChassisClamp(raw_error_rate,
                                  -CHASSIS_FOLLOW_MAX_ERROR_RATE_DEG_S,
                                  CHASSIS_FOLLOW_MAX_ERROR_RATE_DEG_S);
    chassis_follow_error_rate_deg_s += CHASSIS_FOLLOW_D_FILTER *
                                       (raw_error_rate - chassis_follow_error_rate_deg_s);
    chassis_follow_last_error_deg = chassis_follow_error_deg;

    uint8_t crossed_zero = 0U;
    /* 穿过零点时撤销角度校正量；共同角速度前馈仍可继续，保持云台和底盘同速。 */
    if ((previous_error > 0.0f && chassis_follow_error_deg <= 0.0f) ||
        (previous_error < 0.0f && chassis_follow_error_deg >= 0.0f))
    {
        chassis_follow_holding = 1U;
        crossed_zero = 1U;
    }

    /*
     * 死区（带迟滞）：|offset_angle| 落入 DEADBAND 内时底盘停止纠偏，直到误差
     * 重新超过 RESUME 才恢复。云台回中后会用自己的编码器角度环保持 40280，
     * 若底盘仍按同一个 encoder 误差去追，两套回路会围绕机械齿隙反复对顶，
     * 云台电机因此来回微振、加速磨损。给底盘留这段静区，把精对中交给云台，
     * 底盘只在明显偏离时追一次；打杆时的角速度前馈不受死区影响，仍照常输出。
     */
    float control = 0.0f;
    if (chassis_follow_holding)
    {
        if (!crossed_zero && abs_error > CHASSIS_FOLLOW_RESUME_ERROR_DEG)
            chassis_follow_holding = 0U;
    }
    else if (abs_error <= CHASSIS_FOLLOW_DEADBAND_DEG)
    {
        chassis_follow_holding = 1U;
    }

    /*
     * 编码器纠偏只在打杆时有效：打杆时云台走 IMU 世界角速度环，底盘转才能改变
     * 相对角、追平漂移。摇杆回中后云台切回编码器角度环自己回中，此时 ecd 只有
     * 云台电机能改，底盘再追只是围绕同一个误差对顶，故直接停 PD。
     * 前馈项不受影响：回中时 yaw_feedforward 本身为 0。
     */
    uint8_t stick_active = fabsf(yaw_feedforward) > 0.5f;

    if (!chassis_follow_holding && stick_active)
    {
        control = CHASSIS_FOLLOW_KP * chassis_follow_error_deg +
                  CHASSIS_FOLLOW_KD * chassis_follow_error_rate_deg_s;
        /* 微分项不能单独把底盘推离零点。 */
        if (control * chassis_follow_error_deg < 0.0f)
            control = 0.0f;
    }

    chassis_follow_target_wz =
        CHASSIS_FOLLOW_FEEDFORWARD_DIRECTION * yaw_feedforward +
        CHASSIS_FOLLOW_DIRECTION * control;
    chassis_follow_target_wz = ChassisClamp(chassis_follow_target_wz,
                                             -CHASSIS_FOLLOW_MAX_WZ_DEG_S,
                                             CHASSIS_FOLLOW_MAX_WZ_DEG_S);

    uint8_t decelerating = chassis_follow_target_wz * chassis_follow_output_wz <= 0.0f ||
                           fabsf(chassis_follow_target_wz) < fabsf(chassis_follow_output_wz);
    float max_step = (decelerating ? CHASSIS_FOLLOW_MAX_DECEL_DEG_S2 :
                                     CHASSIS_FOLLOW_MAX_ACCEL_DEG_S2) * dt_s;
    float speed_delta = ChassisClamp(chassis_follow_target_wz - chassis_follow_output_wz,
                                     -max_step,
                                     max_step);
    chassis_follow_output_wz += speed_delta;
    return chassis_follow_output_wz;
}

void ChassisInit()
{
    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 4.5, // 4.5
                .Ki = 0.5,   // 0
                .Kd = 0,   // 0
                .IntegralLimit = 3000,// 积分限幅
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,// PID优化选项
                .MaxOut = 15000,// 输出限幅
                .Output_LPF_RC = 0.3,// 输出滤波器RC
            },
             .current_PID = {
                .Kp = 1,
                .Ki = 0,   // 0
                .Kd = 0,   // 0
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 设置为开环，电机设定值由下面的功率控制设定，不走普通的pid
            .close_loop_type = SPEED_LOOP|CURRENT_LOOP, // 速度环+电流环 双环串级
        },
        .motor_type = M3508,
    };
    //  @todo: 当前还没有设置电机的正反转,仍然需要手动添加reference的正负号,需要电机module的支持,待修改.
    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_LF_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_LF_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_lf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_RF_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_RF_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_rf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_LB_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_LB_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_lb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_RB_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_RB_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_rb =DJIMotorInit(&chassis_motor_config);
#if defined(NAVIGATION_USE_USART6)
    navigation_default_referee_data.GameRobotState.chassis_power_limit = NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT;
    referee_data = &navigation_default_referee_data;
#else
    referee_data = UITaskInit(&huart6, &ui_data); // 裁判系统初始化,会同时初始化UI
#endif

/* Buffer环暂未测试，逻辑是计算期望buffer与实际buffer的差值，转换为冗余的功率，todo：输入给功率控制部分，待完善 */
    PID_Init_Config_s Buffer_pid_conf = {
        .Kp = 0.1,
        .Ki = 0,
        .Kd = 0,
        .IntegralLimit = 1000,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = 1000,
    };
    PIDInit(&buffer_PID, &Buffer_pid_conf); // 缓冲能量PID初始化
    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x302, // 超级电容默认接收id
            .rx_id = 0x301, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化

    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif                                          // CHASSIS_BOARD

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD

    // 初始化底盘功率适配层,迁移底盘时优先检查此模块的电机绑定和功率配置.
    ChassisPowerAdapter_Init(motor_lf, motor_rf, motor_lb, motor_rb);

}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
/**
 * @brief 计算每个轮毂电机的输出,正运动学解算
 *        用宏进行预替换减小开销,运动解算具体过程参考教程
 */
//#if !OMNI_DRIVE
static void MecanumCalculate()
{
    vt_lf = -chassis_vx - chassis_vy - chassis_cmd_recv.wz * LF_CENTER;
    vt_rf = -chassis_vx + chassis_vy - chassis_cmd_recv.wz * RF_CENTER;
    vt_lb = chassis_vx - chassis_vy - chassis_cmd_recv.wz * LB_CENTER;
    vt_rb = chassis_vx + chassis_vy - chassis_cmd_recv.wz * RB_CENTER;
}
//#endif /* !OMNI_DRIVE */

//#if OMNI_DRIVE
#define COS45 0.70710678f
// 全向轮 X 型排列: 四个轮子距中心等距 (用 LF_CENTER 近似, 四个 CENTER 宏值相等时成立)
#define OMNI_L (LF_CENTER)

/**
 * @brief 四轮全向轮运动学解算 (X 型排列, 轮子互成 90°)
 *
 * 轮子布局:  RF=45°, LF=135°, LB=225°, RB=315°
 * 公式: v_i = vx*cos(θ) + vy*sin(θ) + wz*L
 */
static void OmniCalculate()
{
    // 当前实车前后、左右方向均与命令相反，因此反转 vx 和 vy 投影项；wz 保持不变。
    vt_rf =  chassis_vy * COS45 + chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
    vt_lf = -chassis_vy * COS45 + chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
    vt_lb = -chassis_vy * COS45 - chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
    vt_rb =  chassis_vy * COS45 - chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
}
//#endif /* OMNI_DRIVE */

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
    // 将轮缘线速度(mm/s)换算为 C620 反馈同单位的电机转子角速度(deg/s).
    chassis_motor_ref_lf = vt_lf * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;
    chassis_motor_ref_rf = vt_rf * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;
    chassis_motor_ref_lb = vt_lb * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;
    chassis_motor_ref_rb = vt_rb * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;

    ChassisPowerAdapter_SetMotorRef(chassis_motor_ref_lf,
                                    chassis_motor_ref_rf,
                                    chassis_motor_ref_lb,
                                    chassis_motor_ref_rb);
    ChassisPowerAdapter_UpdateError();
}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    // chassis_feedback_data.vx vy wz =
    //  ...
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
#endif // CHASSIS_BOARD

#if CHASSIS_WHEEL_TEST_MODE == CHASSIS_WHEEL_TEST_ENABLE
    chassis_cmd_recv.chassis_mode = CHASSIS_NO_FOLLOW;
    chassis_cmd_recv.vx = 0.0f;
    chassis_cmd_recv.vy = 0.0f;
    chassis_cmd_recv.wz = 0.0f;
    chassis_cmd_recv.offset_angle = 0.0f;
#endif

    // 设置功率上限（从裁判系统获取，若裁判系统未就绪则用默认80W）
    ChassisPowerAdapter_SetLimit(referee_data->GameRobotState.chassis_power_limit);
    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
    }
    else
    { // 正常工作
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
    }

    // 根据 offset_angle 变化率估算底盘实际角速度, 供云台 yaw 前馈
    {
        static float last_wz_offset = 0, last_wz_time = 0;
        float now = DWT_GetTimeline_ms();
        float dt = now - last_wz_time;
        if (dt > 1.0f)
        {
            float delta = chassis_cmd_recv.offset_angle - last_wz_offset;
            if (delta > 180.0f)  delta -= 360.0f;
            if (delta < -180.0f) delta += 360.0f;
            chassis_wz_for_gimbal = delta / dt * 1000.0f;
        }
        last_wz_offset = chassis_cmd_recv.offset_angle;
        last_wz_time = now;
    }

    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_ZERO_FORCE:
        chassis_cmd_recv.wz = 0.0f;
        ChassisFollowReset();
        break;
    case CHASSIS_NO_FOLLOW: // 不跟随云台,保留上层遥控器传入的 wz,允许左摇杆控制旋转
        // chassis_cmd_recv.wz 已由 robot_cmd.c 根据左摇杆写入，此处不能再清零。
        ChassisFollowReset();
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW:
        chassis_cmd_recv.wz = ChassisFollowCalculate(
            chassis_cmd_recv.offset_angle, chassis_cmd_recv.follow_wz_feedforward,
            chassis_cmd_recv.gimbal_yaw_follow_ready);
        break;
    case CHASSIS_ROTATE: // 小陀螺：底盘自旋，云台用IMU反向转保持世界指向
    {
        ChassisFollowReset();
        static float last_offset = 0, last_time = 0, rot_iout = 0;
        float now = DWT_GetTimeline_ms();
        float dt = now - last_time;

        /*
         * offset_angle 是云台相对底盘的夹角。云台被IMU锁在世界系时，底盘正转会让
         * 该夹角减小，所以 offset_angle 变化率 = 底盘真实转速的相反数。因此闭环用
         * 「目标 + actual_wz」，不能用「目标 - actual_wz」，后者是正反馈会疯转。
         */
        float actual_wz = 0;
        if (dt > 1.0f)
        {
            float delta = chassis_cmd_recv.offset_angle - last_offset;
            if (delta > 180.0f)  delta -= 360.0f;   // 处理 ±180° 跳变
            if (delta < -180.0f) delta += 360.0f;
            actual_wz = delta / dt * 1000.0f;        // °/s
        }

        // PI 闭环：目标自旋速度，实际不够就加输出，超了就减
        float error = CHASSIS_ROTATE_TARGET_WZ_DEG_S + actual_wz;
        float kp = 3.0f, ki = 0.3f;
        rot_iout += error * dt * ki * 0.001f;
        LIMIT_MIN_MAX(rot_iout, -500, 500);

        chassis_cmd_recv.wz = CHASSIS_ROTATE_TARGET_WZ_DEG_S + kp * error + rot_iout;

        last_offset = chassis_cmd_recv.offset_angle;
        last_time = now;
        break;
    }
    default:
        chassis_cmd_recv.wz = 0.0f;
        ChassisFollowReset();
        break;
    }

    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)
    static float sin_theta, cos_theta;
    float motion_angle = CHASSIS_CMD_DIR_TRIM_DEG * DEGREE_2_RAD;
    if (chassis_cmd_recv.chassis_mode != CHASSIS_NO_FOLLOW)
    {
        motion_angle = (chassis_cmd_recv.offset_angle + CHASSIS_CMD_DIR_TRIM_DEG) * DEGREE_2_RAD;
    }
    /*当底盘需要跟随云台时，用云台与底盘的夹角来旋转速度向量，实现“前进方向始终以云台指向为准”；
    当底盘不跟随时，则不叠加 offset 角度，直接用默认方向角进行解算。*/
    cos_theta = arm_cos_f32(motion_angle);
    sin_theta = arm_sin_f32(motion_angle);
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;

    // 根据控制模式进行正运动学解算,计算底盘输出
#if OMNI_DRIVE
    OmniCalculate();
#else
    MecanumCalculate();
#endif

#if CHASSIS_WHEEL_TEST_MODE == CHASSIS_WHEEL_TEST_ENABLE
    vt_lf = 0.0f;
    vt_rf = 0.0f;
    vt_lb = 0.0f;
    vt_rb = 0.0f;
#if CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_LF
    vt_lf = CHASSIS_WHEEL_TEST_SPEED;
#elif CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_RF
    vt_rf = CHASSIS_WHEEL_TEST_SPEED;
#elif CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_LB
    vt_lb = CHASSIS_WHEEL_TEST_SPEED;
#elif CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_RB
    vt_rb = CHASSIS_WHEEL_TEST_SPEED;
#endif
#endif


    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    LimitChassisOutput();

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
    // chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
    // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
    // chassis_feedback_data.bullet_speed = referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
    // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_heat0;

    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD

    // 更新底盘功率信息结构体（调试用）
    chassis_power_info.predict_power_w = ChassisPowerAdapter_GetPredictPower();
    chassis_power_info.actual_power_w  = ChassisPowerAdapter_GetActualPower();
    chassis_power_info.power_limit_w   = ChassisPowerAdapter_GetLimit();

    // RTT 日志: 每秒打印 motor_lf 速度和电流
    {
        static int log_cnt = 0;
        if (++log_cnt >= 100)
        {
            log_cnt = 0;
            char spd[16], cur[16], pwr[16];
            Float2Str(spd, motor_lf->measure.speed_aps);
            Float2Str(cur, (float)motor_lf->measure.real_current);
            Float2Str(pwr, motor_lf->power_data.electrical_power_w);
            LOG("LF 速度=%s °/s  电流=%s  功率=%s W", spd, cur, pwr);
        }
    }
}

#endif /* NSE_LEGACY_SNAPSHOT_6D6860F_END */

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "robot_def.h"

#include "chassis_power_adapter.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"
#include "bsp_usart.h"

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

/* 底盘类型: 0=麦轮(Mecanum), 1=全向轮(Omni X型) */
#define OMNI_DRIVE (CHASSIS_DRIVE_TYPE == CHASSIS_DRIVE_OMNI_X)

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据
static PIDInstance buffer_PID;             // 用于底盘的缓冲能量PID
static referee_info_t *referee_data;       // 用于获取裁判系统的数据
#if !defined(NSE_LOWER_BOARD)
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI
#endif
#if defined(NAVIGATION_USE_USART6)
static referee_info_t navigation_default_referee_data; // 导航模式下使用默认功率限制
#endif
float chassis_wz_for_gimbal = 0;            // 底盘当前实际角速度(°/s), 由offset_angle微分得到, 供云台yaw前馈

static SuperCapInstance *cap;                                       // 超级电容
DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back

// 底盘功率信息，每次 ChassisTask 末尾更新，调试时在这里看
ChassisPowerInfo chassis_power_info = {0};

/* 用于自旋变速策略的时间变量 */
// static float t;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;                      // 将云台系的速度投影到底盘
static float vt_lf, vt_rf, vt_lb, vt_rb;                  // 轮缘线速度解算结果,单位 mm/s
static float chassis_motor_ref_lf, chassis_motor_ref_rf;  // 电机转子目标角速度,单位 deg/s
static float chassis_motor_ref_lb, chassis_motor_ref_rb;  // 电机转子目标角速度,单位 deg/s

/* 随动调试量：角度误差、误差变化率、目标/输出速度和保护状态。 */
float chassis_follow_error_deg;
float chassis_follow_error_rate_deg_s;
float chassis_follow_target_wz;
float chassis_follow_output_wz;
uint8_t chassis_follow_holding;
uint8_t chassis_follow_fault;
static float chassis_follow_last_time_ms;
static float chassis_follow_last_error_deg;
static uint8_t chassis_follow_initialized;

static float ChassisClamp(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

static void ChassisFollowReset(void)
{
    chassis_follow_error_deg = 0.0f;
    chassis_follow_error_rate_deg_s = 0.0f;
    chassis_follow_target_wz = 0.0f;
    chassis_follow_output_wz = 0.0f;
    chassis_follow_holding = 1U;
    chassis_follow_fault = 0U;
    chassis_follow_last_error_deg = 0.0f;
    chassis_follow_initialized = 0U;
    chassis_follow_last_time_ms = DWT_GetTimeline_ms();
}

/**
 * @brief 根据云台相对固定编码器零位40280的角度生成底盘跟随速度。
 *
 * 目标offset_angle固定为0（即YAW编码器40280）。左摇杆目标速度作为前馈，
 * 相对编码器误差使用PD校正，再经过速度和加减速度限制。四个3508仍由各自
 * 的速度/电流内环跟踪运动学输出，不在单轮电机上重复叠加YAW位置PID。
 */
static float ChassisFollowCalculate(float offset_angle, float yaw_feedforward,
                                    uint8_t feedback_ready)
{
    float now_ms = DWT_GetTimeline_ms();

    if (!feedback_ready || !isfinite(offset_angle) || !isfinite(yaw_feedforward))
    {
        ChassisFollowReset();
        return 0.0f;
    }

    float dt_s = (now_ms - chassis_follow_last_time_ms) * 0.001f;
    if (chassis_follow_last_time_ms <= 0.0f || dt_s <= 0.0f || dt_s > 0.1f)
        dt_s = 0.005f;
    chassis_follow_last_time_ms = now_ms;

    chassis_follow_error_deg = offset_angle;
    float abs_error = fabsf(chassis_follow_error_deg);

    /*
     * 2rad/s打杆时偏角超过旧20deg阈值属于正常瞬态，不能因此永久停掉底盘。
     * 仅在接近四分之一圈时锁止；摇杆回中、YAW重新对中后自动恢复。
     */
    if (abs_error > CHASSIS_FOLLOW_ABORT_ERROR_DEG)
    {
        chassis_follow_fault = 1U;
        chassis_follow_target_wz = 0.0f;
        chassis_follow_output_wz = 0.0f;
        return 0.0f;
    }

    if (chassis_follow_fault)
    {
        if (abs_error <= CHASSIS_FOLLOW_FAULT_RECOVER_ERROR_DEG)
        {
            chassis_follow_fault = 0U;
            chassis_follow_initialized = 0U;
            chassis_follow_holding = 1U;
            chassis_follow_last_error_deg = chassis_follow_error_deg;
            chassis_follow_error_rate_deg_s = 0.0f;
        }
        else
        {
            chassis_follow_target_wz = 0.0f;
            chassis_follow_output_wz = 0.0f;
            return 0.0f;
        }
    }

    if (!chassis_follow_initialized)
    {
        chassis_follow_last_error_deg = chassis_follow_error_deg;
        chassis_follow_error_rate_deg_s = 0.0f;
        chassis_follow_initialized = 1U;
        chassis_follow_holding = abs_error <= CHASSIS_FOLLOW_RESUME_ERROR_DEG;
        return 0.0f;
    }

    float previous_error = chassis_follow_last_error_deg;
    float raw_error_rate = (chassis_follow_error_deg - previous_error) / dt_s;
    raw_error_rate = ChassisClamp(raw_error_rate,
                                  -CHASSIS_FOLLOW_MAX_ERROR_RATE_DEG_S,
                                  CHASSIS_FOLLOW_MAX_ERROR_RATE_DEG_S);
    chassis_follow_error_rate_deg_s += CHASSIS_FOLLOW_D_FILTER *
                                       (raw_error_rate - chassis_follow_error_rate_deg_s);
    chassis_follow_last_error_deg = chassis_follow_error_deg;

    uint8_t crossed_zero = 0U;
    /* 穿过零点时撤销角度校正量；共同角速度前馈仍可继续，保持云台和底盘同速。 */
    if ((previous_error > 0.0f && chassis_follow_error_deg <= 0.0f) ||
        (previous_error < 0.0f && chassis_follow_error_deg >= 0.0f))
    {
        chassis_follow_holding = 1U;
        crossed_zero = 1U;
    }

    /*
     * 死区（带迟滞）：|offset_angle| 落入 DEADBAND 内时底盘停止纠偏，直到误差
     * 重新超过 RESUME 才恢复。云台回中后会用自己的编码器角度环保持 40280，
     * 若底盘仍按同一个 encoder 误差去追，两套回路会围绕机械齿隙反复对顶，
     * 云台电机因此来回微振、加速磨损。给底盘留这段静区，把精对中交给云台，
     * 底盘只在明显偏离时追一次；打杆时的角速度前馈不受死区影响，仍照常输出。
     */
    float control = 0.0f;
    if (chassis_follow_holding)
    {
        if (!crossed_zero && abs_error > CHASSIS_FOLLOW_RESUME_ERROR_DEG)
            chassis_follow_holding = 0U;
    }
    else if (abs_error <= CHASSIS_FOLLOW_DEADBAND_DEG)
    {
        chassis_follow_holding = 1U;
    }

    /*
     * 编码器纠偏只在打杆时有效：打杆时云台走 IMU 世界角速度环，底盘转才能改变
     * 相对角、追平漂移。摇杆回中后云台切回编码器角度环自己回中，此时 ecd 只有
     * 云台电机能改，底盘再追只是围绕同一个误差对顶，故直接停 PD。
     * 前馈项不受影响：回中时 yaw_feedforward 本身为 0。
     */
    uint8_t stick_active = fabsf(yaw_feedforward) > 0.5f;

    if (!chassis_follow_holding && stick_active)
    {
        control = CHASSIS_FOLLOW_KP * chassis_follow_error_deg +
                  CHASSIS_FOLLOW_KD * chassis_follow_error_rate_deg_s;
        /* 微分项不能单独把底盘推离零点。 */
        if (control * chassis_follow_error_deg < 0.0f)
            control = 0.0f;
    }

    chassis_follow_target_wz =
        CHASSIS_FOLLOW_FEEDFORWARD_DIRECTION * yaw_feedforward +
        CHASSIS_FOLLOW_DIRECTION * control;
    chassis_follow_target_wz = ChassisClamp(chassis_follow_target_wz,
                                             -CHASSIS_FOLLOW_MAX_WZ_DEG_S,
                                             CHASSIS_FOLLOW_MAX_WZ_DEG_S);

    uint8_t decelerating = chassis_follow_target_wz * chassis_follow_output_wz <= 0.0f ||
                           fabsf(chassis_follow_target_wz) < fabsf(chassis_follow_output_wz);
    float max_step = (decelerating ? CHASSIS_FOLLOW_MAX_DECEL_DEG_S2 :
                                     CHASSIS_FOLLOW_MAX_ACCEL_DEG_S2) * dt_s;
    float speed_delta = ChassisClamp(chassis_follow_target_wz - chassis_follow_output_wz,
                                     -max_step,
                                     max_step);
    chassis_follow_output_wz += speed_delta;
    return chassis_follow_output_wz;
}

void ChassisInit()
{
    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 4.5, // 4.5
                .Ki = 0.5,   // 0
                .Kd = 0,   // 0
                .IntegralLimit = 3000,// 积分限幅
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,// PID优化选项
                .MaxOut = 15000,// 输出限幅
                .Output_LPF_RC = 0.3,// 输出滤波器RC
            },
             .current_PID = {
                .Kp = 1,
                .Ki = 0,   // 0
                .Kd = 0,   // 0
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 设置为开环，电机设定值由下面的功率控制设定，不走普通的pid
            .close_loop_type = SPEED_LOOP|CURRENT_LOOP, // 速度环+电流环 双环串级
        },
        .motor_type = M3508,
    };
    //  @todo: 当前还没有设置电机的正反转,仍然需要手动添加reference的正负号,需要电机module的支持,待修改.
    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_LF_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_LF_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_lf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_RF_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_RF_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_rf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_LB_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_LB_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_lb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_MOTOR_RB_ID;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag =
        CHASSIS_MOTOR_RB_REVERSE ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
    motor_rb =DJIMotorInit(&chassis_motor_config);
#if defined(NAVIGATION_USE_USART6)
    navigation_default_referee_data.GameRobotState.chassis_power_limit = NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT;
    referee_data = &navigation_default_referee_data;
#else
    referee_data = UITaskInit(&huart6, &ui_data); // 裁判系统初始化,会同时初始化UI
#endif

/* Buffer环暂未测试，逻辑是计算期望buffer与实际buffer的差值，转换为冗余的功率，todo：输入给功率控制部分，待完善 */
    PID_Init_Config_s Buffer_pid_conf = {
        .Kp = 0.1,
        .Ki = 0,
        .Kd = 0,
        .IntegralLimit = 1000,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = 1000,
    };
    PIDInit(&buffer_PID, &Buffer_pid_conf); // 缓冲能量PID初始化
    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x302, // 超级电容默认接收id
            .rx_id = 0x301, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化

    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif                                          // CHASSIS_BOARD

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD

    // 初始化底盘功率适配层,迁移底盘时优先检查此模块的电机绑定和功率配置.
    ChassisPowerAdapter_Init(motor_lf, motor_rf, motor_lb, motor_rb);

}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
/**
 * @brief 计算每个轮毂电机的输出,正运动学解算
 *        用宏进行预替换减小开销,运动解算具体过程参考教程
 */
#if !OMNI_DRIVE
static void MecanumCalculate()
{
    vt_lf = -chassis_vx - chassis_vy - chassis_cmd_recv.wz * LF_CENTER;
    vt_rf = -chassis_vx + chassis_vy - chassis_cmd_recv.wz * RF_CENTER;
    vt_lb = chassis_vx - chassis_vy - chassis_cmd_recv.wz * LB_CENTER;
    vt_rb = chassis_vx + chassis_vy - chassis_cmd_recv.wz * RB_CENTER;
}
#endif /* !OMNI_DRIVE */

#if OMNI_DRIVE
#define COS45 0.70710678f
// 全向轮 X 型排列: 四个轮子距中心等距 (用 LF_CENTER 近似, 四个 CENTER 宏值相等时成立)
#define OMNI_L (LF_CENTER)

/**
 * @brief 四轮全向轮运动学解算 (X 型排列, 轮子互成 90°)
 *
 * 轮子布局:  RF=45°, LF=135°, LB=225°, RB=315°
 * 公式: v_i = vx*cos(θ) + vy*sin(θ) + wz*L
 */
static void OmniCalculate()
{
    // 当前实车前后、左右方向均与命令相反，因此反转 vx 和 vy 投影项；wz 保持不变。
    vt_rf =  chassis_vy * COS45 + chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
    vt_lf = -chassis_vy * COS45 + chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
    vt_lb = -chassis_vy * COS45 - chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
    vt_rb =  chassis_vy * COS45 - chassis_vx * COS45 + chassis_cmd_recv.wz * OMNI_L;
}
#endif /* OMNI_DRIVE */

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
    // 将轮缘线速度(mm/s)换算为 C620 反馈同单位的电机转子角速度(deg/s).
    chassis_motor_ref_lf = vt_lf * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;
    chassis_motor_ref_rf = vt_rf * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;
    chassis_motor_ref_lb = vt_lb * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;
    chassis_motor_ref_rb = vt_rb * CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS;

    ChassisPowerAdapter_SetMotorRef(chassis_motor_ref_lf,
                                    chassis_motor_ref_rf,
                                    chassis_motor_ref_lb,
                                    chassis_motor_ref_rb);
    ChassisPowerAdapter_UpdateError();
}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    // chassis_feedback_data.vx vy wz =
    //  ...
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
#endif // CHASSIS_BOARD

#if CHASSIS_WHEEL_TEST_MODE == CHASSIS_WHEEL_TEST_ENABLE
    chassis_cmd_recv.chassis_mode = CHASSIS_NO_FOLLOW;
    chassis_cmd_recv.vx = 0.0f;
    chassis_cmd_recv.vy = 0.0f;
    chassis_cmd_recv.wz = 0.0f;
    chassis_cmd_recv.offset_angle = 0.0f;
#endif

    // 设置功率上限（从裁判系统获取，若裁判系统未就绪则用默认80W）
    RefereeBoardStatus live_referee;
    RefereeGetBoardStatus(&live_referee);
    /* 缺失数据时保留明确的80W降级配置；有效裁判值优先，不能一直使用初始化假数据。 */
    ChassisPowerAdapter_SetLimit((live_referee.valid&BP_REF_STATE)?
        live_referee.chassis_power_limit_w:NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT);
    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
    }
    else
    { // 正常工作
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
    }

    // 根据 offset_angle 变化率估算底盘实际角速度, 供云台 yaw 前馈
    {
        static float last_wz_offset = 0, last_wz_time = 0;
        float now = DWT_GetTimeline_ms();
        float dt = now - last_wz_time;
        if (dt > 1.0f)
        {
            float delta = chassis_cmd_recv.offset_angle - last_wz_offset;
            if (delta > 180.0f)  delta -= 360.0f;
            if (delta < -180.0f) delta += 360.0f;
            chassis_wz_for_gimbal = delta / dt * 1000.0f;
        }
        last_wz_offset = chassis_cmd_recv.offset_angle;
        last_wz_time = now;
    }

    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_ZERO_FORCE:
        chassis_cmd_recv.wz = 0.0f;
        ChassisFollowReset();
        break;
    case CHASSIS_NO_FOLLOW: // 不跟随云台,保留上层遥控器传入的 wz,允许左摇杆控制旋转
        // chassis_cmd_recv.wz 已由 robot_cmd.c 根据左摇杆写入，此处不能再清零。
        ChassisFollowReset();
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW:
        chassis_cmd_recv.wz = ChassisFollowCalculate(
            chassis_cmd_recv.offset_angle, chassis_cmd_recv.follow_wz_feedforward,
            chassis_cmd_recv.gimbal_yaw_follow_ready);
        break;
    case CHASSIS_ROTATE: // 小陀螺：底盘自旋，云台用IMU反向转保持世界指向
    {
        ChassisFollowReset();
        static float last_offset = 0, last_time = 0, rot_iout = 0;
        float now = DWT_GetTimeline_ms();
        float dt = now - last_time;

        /*
         * offset_angle 是云台相对底盘的夹角。云台被IMU锁在世界系时，底盘正转会让
         * 该夹角减小，所以 offset_angle 变化率 = 底盘真实转速的相反数。因此闭环用
         * 「目标 + actual_wz」，不能用「目标 - actual_wz」，后者是正反馈会疯转。
         */
        float actual_wz = 0;
        if (dt > 1.0f)
        {
            float delta = chassis_cmd_recv.offset_angle - last_offset;
            if (delta > 180.0f)  delta -= 360.0f;   // 处理 ±180° 跳变
            if (delta < -180.0f) delta += 360.0f;
            actual_wz = delta / dt * 1000.0f;        // °/s
        }

        // PI 闭环：目标自旋速度，实际不够就加输出，超了就减
        float error = CHASSIS_ROTATE_TARGET_WZ_DEG_S + actual_wz;
        float kp = 3.0f, ki = 0.3f;
        rot_iout += error * dt * ki * 0.001f;
        LIMIT_MIN_MAX(rot_iout, -500, 500);

        chassis_cmd_recv.wz = CHASSIS_ROTATE_TARGET_WZ_DEG_S + kp * error + rot_iout;

        last_offset = chassis_cmd_recv.offset_angle;
        last_time = now;
        break;
    }
    default:
        chassis_cmd_recv.wz = 0.0f;
        ChassisFollowReset();
        break;
    }

    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)
    static float sin_theta, cos_theta;
    float motion_angle = CHASSIS_CMD_DIR_TRIM_DEG * DEGREE_2_RAD;
    if (chassis_cmd_recv.chassis_mode != CHASSIS_NO_FOLLOW)
    {
        motion_angle = (chassis_cmd_recv.offset_angle + CHASSIS_CMD_DIR_TRIM_DEG) * DEGREE_2_RAD;
    }
    /*当底盘需要跟随云台时，用云台与底盘的夹角来旋转速度向量，实现“前进方向始终以云台指向为准”；
    当底盘不跟随时，则不叠加 offset 角度，直接用默认方向角进行解算。*/
    cos_theta = arm_cos_f32(motion_angle);
    sin_theta = arm_sin_f32(motion_angle);
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;

    // 根据控制模式进行正运动学解算,计算底盘输出
#if OMNI_DRIVE
    OmniCalculate();
#else
    MecanumCalculate();
#endif

#if CHASSIS_WHEEL_TEST_MODE == CHASSIS_WHEEL_TEST_ENABLE
    vt_lf = 0.0f;
    vt_rf = 0.0f;
    vt_lb = 0.0f;
    vt_rb = 0.0f;
#if CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_LF
    vt_lf = CHASSIS_WHEEL_TEST_SPEED;
#elif CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_RF
    vt_rf = CHASSIS_WHEEL_TEST_SPEED;
#elif CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_LB
    vt_lb = CHASSIS_WHEEL_TEST_SPEED;
#elif CHASSIS_WHEEL_TEST_TARGET == CHASSIS_WHEEL_TEST_RB
    vt_rb = CHASSIS_WHEEL_TEST_SPEED;
#endif
#endif


    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    LimitChassisOutput();

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
    // chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
    // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
    // chassis_feedback_data.bullet_speed = referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
    // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_heat0;

    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD

    // 更新底盘功率信息结构体（调试用）
    chassis_power_info.predict_power_w = ChassisPowerAdapter_GetPredictPower();
    chassis_power_info.actual_power_w  = ChassisPowerAdapter_GetActualPower();
    chassis_power_info.power_limit_w   = ChassisPowerAdapter_GetLimit();

    // RTT 日志: 每秒打印 motor_lf 速度和电流
    {
        static int log_cnt = 0;
        if (++log_cnt >= 100)
        {
            log_cnt = 0;
            char spd[16], cur[16], pwr[16];
            Float2Str(spd, motor_lf->measure.speed_aps);
            Float2Str(cur, (float)motor_lf->measure.real_current);
            Float2Str(pwr, motor_lf->power_data.electrical_power_w);
            LOG("LF 速度=%s °/s  电流=%s  功率=%s W", spd, cur, pwr);
        }
    }
}
#endif
