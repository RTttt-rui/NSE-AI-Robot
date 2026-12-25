#include "runtime_support.h"
#include "nse_board_config.h"
#include "gimbal.h"
#include "stability_control.h"
#include "rezero_control.h"
extern NSEHealthSnapshot nse_health;
NSEPositionTrajectory pitch_trajectory;
NSEHomeTiming yaw_home_timing;
NSELinkageTable pitch_linkage_table;
uint8_t pitch_linkage_valid;
static float pitch_linkage_hold_command;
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
#include "FreeRTOS.h"
#include "task.h"
#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
#include "pitch_open_loop_test.h"
#endif

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DJIMotorInstance *yaw_motor, *pitch_motor;
static GimbalYawHome yaw_home;
static float yaw_angle_feed;
static float yaw_normal_max_out;
static PID_Init_Config_s yaw_normal_angle_config, yaw_normal_speed_config;
static uint32_t rezero_seen_id, rezero_home_id;
static float rezero_yaw_hold_ref, rezero_yaw_hold_raw, rezero_pitch_hold_ref;
static GimbalYawHome rezero_prior_yaw_home;
static uint8_t rezero_small_home_started, rezero_yaw_hold_raw_mode, rezero_ins_rebased;
static const GimbalYawHomeConfig yaw_home_config = {
    .center_ecd = GIMBAL_YAW_CENTER_ECD,
    .encoder_to_imu_dir = GIMBAL_YAW_ENCODER_TO_IMU_DIR,
    .tolerance_ecd = GIMBAL_YAW_HOME_TOLERANCE_ECD,
    .start_delay_ms = GIMBAL_YAW_HOME_START_DELAY_MS,
    .settle_ms = GIMBAL_YAW_HOME_SETTLE_MS,
};

static float yaw_speed_feedforward = 0.0f; // rad/s，视觉yaw_vel经方向/增益/限幅后注入
static float yaw_acceleration_feedforward = 0.0f; // 速度PID后的驱动命令码，正常最终限±10000
static float yaw_velocity_voltage_feedforward = 0.0f;
static float yaw_model_feedforward = 0.0f; // Kv*目标速度+Ka*目标加速度+平滑运动摩擦
static float yaw_friction_feedforward = 0.0f;
volatile float gimbal_yaw_acc_ff_k = VISION_YAW_ACC_FF_K; // 无量纲，乘150 code/(rad/s^2)
volatile float gimbal_yaw_voltage_ff_k = VISION_YAW_VOLTAGE_FF_K; // 无量纲，乘1700 code/(rad/s)
volatile float gimbal_yaw_friction_ff_k = VISION_YAW_FRICTION_FF_K;
static float pitch_gravity_comp = 0.0f; // pitch 重力补偿前馈量,每周期由 GimbalPitchGravityComp 更新
static float pitch_angle_feed = 0.0f;   // pitch 角度反馈镜像,乘 GYRO2GIMBAL_DIR_PITCH 修正方向
static float pitch_speed_feed = 0.0f;   // pitch 角速度反馈镜像,乘 GYRO2GIMBAL_DIR_PITCH 修正方向
volatile float gimbal_pitch_kv_code_per_rad_s = GIMBAL_PITCH_KV_CODE_PER_RAD_S;
volatile float gimbal_pitch_ka_code_per_rad_s2 = GIMBAL_PITCH_KA_CODE_PER_RAD_S2;
volatile uint8_t gimbal_pitch_test_aborted;
volatile GimbalPitchTestDebug gimbal_pitch_test_debug;
#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
static PitchOpenLoopTest pitch_open_loop_test;
static uint32_t pitch_open_loop_trace_us, pitch_open_loop_trace_ms;
static float pitch_open_loop_trace[11];
static uint32_t pitch_open_loop_closed_ms;
static float pitch_open_loop_closed_code = NAN;

static float GimbalPitchOutputDirection(void)
{
    return pitch_motor->motor_settings.feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE ? -1.0f : 1.0f;
}

/* 电机任务在参考锁存临界区内调用。遥测元数据和本周期的命令一起锁存。 */
uint8_t GimbalPitchOpenLoopCommand(DJIMotorInstance *motor, uint32_t now, uint32_t sample_us, float *command)
{
    if (motor != pitch_motor)
        return 0u;

    const float radians_per_degree = 0.01745329252f;
    float angle = gimba_IMU_data->Roll * GYRO2GIMBAL_DIR_PITCH;
    float speed = gimba_IMU_data->Gyro[1] * GYRO2GIMBAL_DIR_PITCH;
    float motor_speed = motor->measure.speed_aps * radians_per_degree * GIMBAL_PITCH_IDENTIFY_MOTOR_DIR;
    uint8_t online = GimbalFeedbackOnline() && isfinite(motor_speed);
    uint8_t direct = PitchOpenLoopMotorStep(&pitch_open_loop_test, now, online,
        angle, speed / radians_per_degree, GIMBAL_PITCH_OPEN_LOOP_AMPLITUDE_CODE, command,
        &pitch_open_loop_trace[3], &pitch_open_loop_trace[7]);

    uint8_t in_test = pitch_open_loop_test.phase != PITCH_OPEN_LOOP_IDLE;
    pitch_open_loop_trace_us = sample_us;
    pitch_open_loop_trace_ms = now;
    pitch_open_loop_trace[1] = motor_speed;
    pitch_open_loop_trace[2] = speed;
    pitch_open_loop_trace[4] = in_test ? PitchOpenLoopTarget(&pitch_open_loop_test) : NAN;
    pitch_open_loop_trace[5] = angle;
    pitch_open_loop_trace[6] = pitch_open_loop_test.baseline_code;
    pitch_open_loop_trace[10] = in_test ? (float)pitch_open_loop_test.position_index : -1.0f;
    return direct;
}
#endif
#if GIMBAL_PITCH_FF_ENABLE
static float pitch_speed_feedforward;
static float pitch_model_feedforward; // 原重力补偿 + Kv*速度 + Ka*加速度，方向映射前命令码
#endif
#if GIMBAL_PITCH_PID_TEST_ENABLE
static uint8_t pitch_test_active;
static uint32_t pitch_test_start_ms, pitch_test_last_ms;
static float pitch_test_target_deg;
#if GIMBAL_PITCH_IDENTIFY_ENABLE && GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
/* 来源04a05d5后的工作区分姿态表：原七个角度现与开环共用定义。 */
static const float pitch_identify_position_center_deg[] = GIMBAL_PITCH_IDENTIFY_POSITIONS_DEG;
static const uint16_t pitch_identify_period_ms[] = {4000u, 2000u, 1000u, 500u};
static const float pitch_identify_amplitude_deg[] = {2.0f, 2.0f, 1.0f, 0.5f};
#define PITCH_IDENTIFY_POSITION_COUNT \
    (sizeof(pitch_identify_position_center_deg) / sizeof(pitch_identify_position_center_deg[0]))
#else
static const uint16_t pitch_identify_period_ms[] = {4000u, 2000u, 1000u, 500u, 250u, 167u, 125u};
/* 来源2026-11-27辨识固件：旧幅值信噪比不足；保留旧版供对照。 */
#if 0
static const float pitch_identify_amplitude_deg[] = {2.0f, 2.0f, 1.0f, 0.3f, 0.1f};
#endif
static const float pitch_identify_amplitude_deg[] = {15.0f, 15.0f, 4.0f, 1.0f, 0.25f, 0.10f, 0.05f};
#endif
#define PITCH_IDENTIFY_FREQUENCY_COUNT \
    (sizeof(pitch_identify_period_ms) / sizeof(pitch_identify_period_ms[0]))
#endif
#endif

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
 * 扩展列包含输出前馈/命令/帧龄；pitch最终输出反向不改变这些目标/反馈的符号。
 */
void GimbalJScopeSendPitch(void)
{
    if (pitch_motor == NULL)
        return;
    /* 来源ef61d93旧四路读取见文件末；当前发送驱动本周期锁存的11路。 */
#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
    float sample[11] = {0.0f, NAN, NAN, 0.0f, NAN, NAN, 0.0f, 0.0f, 0.0f, 0.0f, -1.0f};
    float closed_code = NAN;
    if (pitch_open_loop_trace_us == pitch_motor->trace.timestamp_us && pitch_motor->stop_flag != MOTOR_STOP)
    {
        memcpy(sample, pitch_open_loop_trace, sizeof(sample));
        sample[8] = pitch_motor->trace.signal[8];
        sample[9] = pitch_motor->trace.signal[9];
        sample[0] = GimbalPitchOutputDirection() * sample[9];
        if (isfinite(pitch_motor->trace.signal[1]))
            closed_code = sample[0];
    }
    taskENTER_CRITICAL();
    pitch_open_loop_closed_ms = pitch_open_loop_trace_ms;
    pitch_open_loop_closed_code = closed_code;
    taskEXIT_CRITICAL();
    JScopeSendSample(pitch_motor->trace.timestamp_us, sample);
#elif GIMBAL_PITCH_IDENTIFY_ENABLE /* 来源04a05d5及当前工作区闭环辨识布局。 */
    /* 闭环辨识采用实际总命令，不把位置目标到速度的闭环传递函数当成电机对象。
     * 前四路兼容identify_feedforward.py；4/5保留实际目标/角度以检查±30°。
     * 输入先撤销最终方向映射，与抬枪正的IMU反馈配对，拟合出的Kv/Ka无需再反号。 */
    float sample[11];
    memcpy(sample, pitch_motor->trace.signal, sizeof(sample));
    float output_dir = pitch_motor->motor_settings.feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE ? -1.0f : 1.0f;
    sample[0] = output_dir * pitch_motor->trace.signal[9];
    sample[1] = pitch_motor->measure.speed_aps * 0.01745329252f * GIMBAL_PITCH_IDENTIFY_MOTOR_DIR;
    sample[2] = pitch_motor->trace.signal[3];
    sample[3] = pitch_test_active && !gimbal_pitch_test_aborted &&
        pitch_motor->stop_flag != MOTOR_STOP ? gimbal_pitch_test_debug.frequency_hz : 0.0f;
    sample[4] = pitch_motor->trace.signal[0];
    sample[5] = pitch_motor->trace.signal[1];
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
    /* 本地机械测试没有视觉帧龄；专用模式用Data10标记姿态序号，便于一条CSV分段。 */
    sample[10] = pitch_test_active && !gimbal_pitch_test_aborted ?
        (float)gimbal_pitch_test_debug.position_index : -1.0f;
#endif
    JScopeSendSample(pitch_motor->trace.timestamp_us, sample);
#else /* 来源2183549：默认仍发送原11路PID布局。 */
    JScopeSendSample(pitch_motor->trace.timestamp_us, pitch_motor->trace.signal);
#endif
}

/**
 * @brief yaw串级PID波形，通道顺序与pitch相同，便于切轴后沿用JScope配置。
 * signal0/1：角度环目标/反馈(deg)，使用相对配置机械零位的IMU多圈角，左转正。
 * signal2/3：速度环目标/反馈(rad/s)，当前反馈为Gyro[2]；目标包含已启用的速度前馈。
 * 默认11路（前四路兼容原格式），一次只注册一个轴，禁止混发。
 */
void GimbalJScopeSendYaw(void)
{
    if (yaw_motor == NULL)
        return;
    /* 偏置已随本周期参考值锁存，不能发送时再减可能更新的归中零点。 */
    JScopeSendSample(yaw_motor->trace.timestamp_us, yaw_motor->trace.signal);
}

/**
 * @brief pitch 重力补偿前馈,由 COD 哨兵自瞄的 Compensation 移植
 *        公式 t = m*g*r*cos(theta+phi),theta 为当前 pitch 角,phi 为水平零位偏置
 *        标定前 GIMBAL_WEIGHT 等为 0,等效关闭;标定后填入实测值
 *        结果写入 pitch_gravity_comp,经 current_feedforward_ptr 注入 pitch 电机电流前馈通道
 *
 */
/* 表必须为静态存储，单位rad/驱动命令；没有表时保持关闭，不猜测连杆关系。 */
int GimbalConfigurePitchLinkage(const NSELinkageTable *table)
{
    if(!table||!table->enabled){
        uint32_t mask=__get_PRIMASK();__disable_irq();
        pitch_linkage_table=(NSELinkageTable){0};__set_PRIMASK(mask);return 1;
    }
    float q,j,u;
    if(!table->points||!NSELinkageLookup(table,table->points[0].motor_rad,&q,&j,&u))return 0;
    uint32_t mask=__get_PRIMASK();__disable_irq();
    pitch_linkage_table=*table;__set_PRIMASK(mask);return 1;
}
#if GIMBAL_PITCH_PID_TEST_ENABLE
/* 每个任务周期调用，包括停机/切档；重新使能或长间隔后从准备段重启。 */
static void GimbalUpdatePitchTest(uint8_t active)
{
    uint32_t now = HAL_GetTick();
    if (!active)
    {
        pitch_test_active = 0u;
        gimbal_pitch_test_aborted = 0u;
        gimbal_pitch_test_debug.active = 0u;
        gimbal_pitch_test_debug.aborted = 0u;
        gimbal_pitch_test_debug.elapsed_ms = 0u;
        gimbal_pitch_test_debug.target_deg = GIMBAL_PITCH_PID_TEST_CENTER_DEG;
        gimbal_pitch_test_debug.frequency_hz = 0.0f;
        gimbal_pitch_test_debug.frequency_index = 0u;
        gimbal_pitch_test_debug.sweep_done = 0u;
        gimbal_pitch_test_debug.position_index = 0u;
        gimbal_pitch_test_debug.position_count = 0u;
        gimbal_pitch_test_debug.position_center_deg = GIMBAL_PITCH_PID_TEST_CENTER_DEG;
        return;
    }
    if (!pitch_test_active || (uint32_t)(now - pitch_test_last_ms) > 50u)
        pitch_test_start_ms = now;
    pitch_test_active = 1u;
    pitch_test_last_ms = now;
    if (!isfinite(pitch_angle_feed) || fabsf(pitch_angle_feed) >= GIMBAL_PITCH_PID_TEST_GUARD_DEG)
        gimbal_pitch_test_aborted = 1u;
    uint32_t elapsed = now - pitch_test_start_ms;
    float offset = 0.0f;
    float center_deg = GIMBAL_PITCH_PID_TEST_CENTER_DEG;
#if GIMBAL_PITCH_IDENTIFY_ENABLE && GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
    float frequency_hz = 0.0f;
    uint8_t frequency_index = 0u;
    uint8_t sweep_done = 0u;
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
    uint8_t position_index = 0u;
    uint8_t position_count = (uint8_t)PITCH_IDENTIFY_POSITION_COUNT;
    uint32_t position_block_ms = GIMBAL_PITCH_PID_TEST_SETTLE_MS;
    for (uint8_t i = 0u; i < PITCH_IDENTIFY_FREQUENCY_COUNT; ++i)
        position_block_ms += pitch_identify_period_ms[i] * GIMBAL_PITCH_IDENTIFY_CYCLES_PER_FREQUENCY;
    uint32_t position_sweep_ms = position_block_ms * PITCH_IDENTIFY_POSITION_COUNT;
    if (gimbal_pitch_test_aborted)
    {
        position_index = (uint8_t)(elapsed / position_block_ms);
        if (position_index >= PITCH_IDENTIFY_POSITION_COUNT)
            position_index = (uint8_t)(PITCH_IDENTIFY_POSITION_COUNT - 1u);
        center_deg = pitch_identify_position_center_deg[position_index];
        frequency_index = PITCH_IDENTIFY_FREQUENCY_COUNT;
        sweep_done = 1u;
    }
    else if (elapsed < position_sweep_ms)
    {
        position_index = (uint8_t)(elapsed / position_block_ms);
        center_deg = pitch_identify_position_center_deg[position_index];
        uint32_t position_elapsed = elapsed % position_block_ms;
        if (position_elapsed >= GIMBAL_PITCH_PID_TEST_SETTLE_MS)
        {
            uint32_t sweep_elapsed = position_elapsed - GIMBAL_PITCH_PID_TEST_SETTLE_MS;
            for (uint8_t i = 0u; i < PITCH_IDENTIFY_FREQUENCY_COUNT; ++i)
            {
                uint32_t period_ms = pitch_identify_period_ms[i];
                uint32_t segment_ms = period_ms * GIMBAL_PITCH_IDENTIFY_CYCLES_PER_FREQUENCY;
                if (sweep_elapsed < segment_ms)
                {
                    uint32_t phase_ms = sweep_elapsed % period_ms;
                    frequency_index = i;
                    frequency_hz = 1000.0f / period_ms;
                    offset = pitch_identify_amplitude_deg[i] *
                        sinf(6.28318530718f * (float)phase_ms / period_ms);
                    break;
                }
                sweep_elapsed -= segment_ms;
            }
        }
    }
    else
    {
        position_index = (uint8_t)(PITCH_IDENTIFY_POSITION_COUNT - 1u);
        center_deg = pitch_identify_position_center_deg[position_index];
        frequency_index = PITCH_IDENTIFY_FREQUENCY_COUNT;
        sweep_done = 1u;
    }
#else
    if (!gimbal_pitch_test_aborted && elapsed >= GIMBAL_PITCH_PID_TEST_SETTLE_MS)
    {
        uint32_t sweep_elapsed = elapsed - GIMBAL_PITCH_PID_TEST_SETTLE_MS;
        uint8_t found = 0u;
        for (uint8_t i = 0u; i < PITCH_IDENTIFY_FREQUENCY_COUNT; ++i)
        {
            uint32_t period_ms = pitch_identify_period_ms[i];
            uint32_t segment_ms = period_ms * GIMBAL_PITCH_IDENTIFY_CYCLES_PER_FREQUENCY;
            if (sweep_elapsed < segment_ms)
            {
                uint32_t phase_ms = sweep_elapsed % period_ms;
                frequency_index = i;
                frequency_hz = 1000.0f / period_ms;
                offset = pitch_identify_amplitude_deg[i] *
                    sinf(6.28318530718f * (float)phase_ms / period_ms);
                found = 1u;
                break;
            }
            sweep_elapsed -= segment_ms;
        }
        if (!found)
        {
            frequency_index = PITCH_IDENTIFY_FREQUENCY_COUNT;
            sweep_done = 1u;
        }
    }
    else if (gimbal_pitch_test_aborted)
    {
        frequency_index = PITCH_IDENTIFY_FREQUENCY_COUNT;
        sweep_done = 1u;
    }
#endif
#else /* 来源2026-11-26：原单频/阶跃测试，自动扫频关闭时保留原时序。 */
    if (!gimbal_pitch_test_aborted && elapsed >= GIMBAL_PITCH_PID_TEST_SETTLE_MS)
    {
        uint32_t phase = (elapsed - GIMBAL_PITCH_PID_TEST_SETTLE_MS) % GIMBAL_PITCH_PID_TEST_PERIOD_MS;
#if GIMBAL_PITCH_PID_TEST_WAVE == 1
        offset = phase < GIMBAL_PITCH_PID_TEST_PERIOD_MS / 2u ?
            GIMBAL_PITCH_PID_TEST_AMPLITUDE_DEG : -GIMBAL_PITCH_PID_TEST_AMPLITUDE_DEG;
#else
        offset = GIMBAL_PITCH_PID_TEST_AMPLITUDE_DEG *
            sinf(6.28318530718f * (float)phase / GIMBAL_PITCH_PID_TEST_PERIOD_MS);
#endif
    }
#endif
#if GIMBAL_PITCH_IDENTIFY_ENABLE && GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
#if !GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
    center_deg = GIMBAL_PITCH_IDENTIFY_CENTER_DEG;
#endif
#endif
    pitch_test_target_deg = NSEClamp(center_deg + offset,
        GIMBAL_PITCH_ABS_MIN_ANGLE, GIMBAL_PITCH_ABS_MAX_ANGLE);
    gimbal_pitch_test_debug.active = pitch_test_active;
    gimbal_pitch_test_debug.aborted = gimbal_pitch_test_aborted;
    gimbal_pitch_test_debug.elapsed_ms = elapsed;
    gimbal_pitch_test_debug.target_deg = pitch_test_target_deg;
#if GIMBAL_PITCH_IDENTIFY_ENABLE && GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
    gimbal_pitch_test_debug.frequency_hz = frequency_hz;
    gimbal_pitch_test_debug.frequency_index = frequency_index;
    gimbal_pitch_test_debug.sweep_done = sweep_done;
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
    gimbal_pitch_test_debug.position_index = position_index;
    gimbal_pitch_test_debug.position_count = position_count;
#else
    gimbal_pitch_test_debug.position_index = 0u;
    gimbal_pitch_test_debug.position_count = 0u;
#endif
    gimbal_pitch_test_debug.position_center_deg = center_deg;
#else
#if GIMBAL_PITCH_IDENTIFY_ENABLE
    gimbal_pitch_test_debug.frequency_hz = pitch_test_active && !gimbal_pitch_test_aborted &&
        elapsed >= GIMBAL_PITCH_PID_TEST_SETTLE_MS ?
        1000.0f / GIMBAL_PITCH_PID_TEST_PERIOD_MS : 0.0f;
#else
    gimbal_pitch_test_debug.frequency_hz = 0.0f;
#endif
    gimbal_pitch_test_debug.frequency_index = 0u;
    gimbal_pitch_test_debug.sweep_done = 0u;
    gimbal_pitch_test_debug.position_index = 0u;
    gimbal_pitch_test_debug.position_count = 0u;
    gimbal_pitch_test_debug.position_center_deg = center_deg;
#endif
}
#endif

static void GimbalSetPitchReference(float target)
{
#if GIMBAL_PITCH_PID_TEST_ENABLE
    if (pitch_test_active && gimbal_cmd_recv.gimbal_mode == GIMBAL_MECHANICAL_MODE)
        target = pitch_test_target_deg;
#endif
#if GIMBAL_PITCH_FF_ENABLE
    NSEPositionTrajectory previous = pitch_trajectory;
#endif
    float applied=NSEPositionStep(&pitch_trajectory,target,pitch_angle_feed,HAL_GetTick(),1,GIMBAL_PITCH_TRAJECTORY_SPEED_DEG_S,GIMBAL_PITCH_TRAJECTORY_ACCEL_DEG_S2);
    /* 轨迹目标仍经过既有输出角边界；参数以后依据连杆有效行程标定。 */
    applied=NSEClamp(applied,GIMBAL_PITCH_ABS_MIN_ANGLE,GIMBAL_PITCH_ABS_MAX_ANGLE);
    /* 来源ef61d93：原nse_health.pitch_applied=applied;DJIMotorSetRef(pitch_motor,applied);
     * 当前将采集上下文与同一参考一起提交。Pitch输出侧前馈仍为原重力补偿。 */
    taskENTER_CRITICAL();
    nse_health.pitch_applied=applied;
#if GIMBAL_PITCH_FF_ENABLE
    /* 来源2183549：原参考/诊断提交保留在#else。
     * 对限速后的同一参考求速度/加速度，不混用原视觉加速度或阶跃数值微分。
     * 重置/归中不启用新前馈；dt=0、长间隔、初次接入及角度钳位时本次置零。 */
    float velocity = 0.0f, acceleration = 0.0f;
    uint32_t dt_ms = pitch_trajectory.last_ms - previous.last_ms;
    uint8_t normal_mode = gimbal_cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE ||
        gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE ||
        gimbal_cmd_recv.gimbal_mode == GIMBAL_MECHANICAL_MODE ||
        gimbal_cmd_recv.gimbal_mode == GIMBAL_VISION_MODE;
    if (normal_mode && previous.active && pitch_trajectory.active && dt_ms > 0u && dt_ms <= 50u &&
        applied == pitch_trajectory.position && isfinite(pitch_angle_feed) && isfinite(pitch_speed_feed))
    {
        velocity = pitch_trajectory.velocity * 0.01745329252f;
        acceleration = (pitch_trajectory.velocity - previous.velocity) * (17.45329252f / dt_ms);
        if (!isfinite(velocity)) velocity = 0.0f;
        if (!isfinite(acceleration)) acceleration = 0.0f;
        /* 实际角到边界时不继续向外推，向内制动/返回仍放行。 */
        if ((pitch_angle_feed >= GIMBAL_PITCH_ABS_MAX_ANGLE && velocity > 0.0f) ||
            (pitch_angle_feed <= GIMBAL_PITCH_ABS_MIN_ANGLE && velocity < 0.0f)) velocity = 0.0f;
        if ((pitch_angle_feed >= GIMBAL_PITCH_ABS_MAX_ANGLE && acceleration > 0.0f) ||
            (pitch_angle_feed <= GIMBAL_PITCH_ABS_MIN_ANGLE && acceleration < 0.0f)) acceleration = 0.0f;
    }
    uint8_t vision_speed_valid =
        gimbal_cmd_recv.gimbal_mode == GIMBAL_VISION_MODE &&
        gimbal_cmd_recv.vision_control_valid &&
        isfinite(gimbal_cmd_recv.pitch_speed_feedforward);
    if (vision_speed_valid)
        velocity = gimbal_cmd_recv.pitch_speed_feedforward;
    if (((pitch_angle_feed >= GIMBAL_PITCH_ABS_MAX_ANGLE ||
          applied >= GIMBAL_PITCH_ABS_MAX_ANGLE) && velocity > 0.0f) ||
        ((pitch_angle_feed <= GIMBAL_PITCH_ABS_MIN_ANGLE ||
          applied <= GIMBAL_PITCH_ABS_MIN_ANGLE) && velocity < 0.0f))
        velocity = 0.0f;
#if GIMBAL_PITCH_PID_TEST_ENABLE
    if (pitch_test_active && gimbal_pitch_test_aborted &&
        gimbal_cmd_recv.gimbal_mode == GIMBAL_MECHANICAL_MODE)
        velocity = acceleration = 0.0f;
#endif
    float velocity_output = GIMBAL_PITCH_VOLTAGE_FF_ENABLE ? gimbal_pitch_kv_code_per_rad_s * velocity : 0.0f;
    float acceleration_output = GIMBAL_PITCH_ACC_FF_ENABLE ? gimbal_pitch_ka_code_per_rad_s2 * acceleration : 0.0f;
    if (!isfinite(velocity_output)) velocity_output = 0.0f;
    if (!isfinite(acceleration_output)) acceleration_output = 0.0f;
    pitch_speed_feedforward = GIMBAL_PITCH_SPEED_FF_ENABLE ? velocity : 0.0f;
    pitch_model_feedforward = pitch_gravity_comp + velocity_output + acceleration_output;
    pitch_motor->motor_settings.voltage_feedforward_merge = normal_mode &&
        (GIMBAL_PITCH_VOLTAGE_FF_ENABLE || GIMBAL_PITCH_ACC_FF_ENABLE);
    pitch_motor->trace_context = (DJIMotorTraceContext){
        .target_acceleration = acceleration,
        .local_trajectory_valid = normal_mode,
        .vision_rx_tick_ms = gimbal_cmd_recv.vision_rx_tick_ms,
        .vision_valid = gimbal_cmd_recv.gimbal_mode == GIMBAL_VISION_MODE &&
            gimbal_cmd_recv.vision_control_valid,
    };
#else
    pitch_motor->trace_context = (DJIMotorTraceContext){
        .target_acceleration = gimbal_cmd_recv.vision_control_valid ?
            gimbal_cmd_recv.pitch_target_acceleration : 0.0f,
        .vision_rx_tick_ms = gimbal_cmd_recv.vision_rx_tick_ms,
        .vision_valid = gimbal_cmd_recv.gimbal_mode == GIMBAL_VISION_MODE &&
            gimbal_cmd_recv.vision_control_valid,
    };
#endif
    DJIMotorSetRef(pitch_motor,applied);
    taskEXIT_CRITICAL();
}
static void GimbalPitchGravityComp()
{
    float output,j;
    pitch_linkage_valid=0;pitch_linkage_hold_command=0;
    if(pitch_motor && NSELinkageLookup(&pitch_linkage_table,pitch_motor->measure.total_angle*0.01745329252f,
        &output,&j,&pitch_linkage_hold_command) && fabsf(pitch_linkage_hold_command)<=GIMBAL_PITCH_TORQUE_LIMIT) {
        pitch_linkage_valid=1;
    }else pitch_linkage_hold_command=0;
    pitch_gravity_comp=pitch_linkage_hold_command; // 实测CAN命令单位，不是未经换算的N·m。

}

/**
 * @brief 低频打印云台任务实际交给 DJI 电机控制器的数据。
 *
 * gimbal_cmd_recv 是 cmd 应用发布、云台任务订阅到的目标；
 * yaw的pid_ref打印时减去归中偏置，与cmd使用相同的相对零位坐标。
 * 两者和 IMU/编码器反馈同时打印，可直接判断视觉指令在哪一层发生了
 * 符号、单位或限幅变化。Float2Str() 避免 LOGINFO 使用不支持的 %f，
 * 静态字符串缓冲区避免额外占用实时任务栈；日志频率限制为2Hz。
 */
static void GimbalDebugLogControl()
{
    static float last_log_ms;
    static char cmd_yaw_str[16], cmd_pitch_str[16], yaw_ff_str[16];
    static char pid_yaw_str[16], pid_pitch_str[16];
    static char yaw_meas_str[16], pitch_meas_str[16];
    static char yaw_speed_str[16], pitch_speed_str[16], yaw_output_str[16];
    static char imu_yaw_str[16], imu_speed_str[16], yaw_error_str[16], yaw_speed_ref_str[16];
    static char yaw_d_str[16], yaw_speed_meas_str[16];
    float now_ms = DWT_GetTimeline_ms();

    if (now_ms - last_log_ms < 500.0f)
        return;
    last_log_ms = now_ms;

    Float2Str(cmd_yaw_str, gimbal_cmd_recv.yaw);
    Float2Str(cmd_pitch_str, gimbal_cmd_recv.pitch);
    Float2Str(yaw_ff_str, gimbal_cmd_recv.yaw_speed_feedforward);
    Float2Str(pid_yaw_str, yaw_motor->motor_controller.pid_ref - yaw_home.imu_zero_deg);
    Float2Str(pid_pitch_str, pitch_motor->motor_controller.pid_ref);
    Float2Str(yaw_meas_str, yaw_angle_feed);
    Float2Str(pitch_meas_str, pitch_angle_feed);
    Float2Str(yaw_speed_str, yaw_motor->measure.speed_aps);
    Float2Str(pitch_speed_str, pitch_motor->measure.speed_aps);
    Float2Str(yaw_output_str, yaw_motor->motor_controller.speed_PID.Output);
    /* yaw_out仍是最终反向之前的速度PID输出，不代表CAN最终符号。
     * 新增原始IMU/内环目标，避免把speed_yaw(编码器deg/s)误当成Gyro[2](rad/s)。
     * 这些是低频诊断读数，并非同一个1kHz周期的同步采样。 */
    Float2Str(imu_yaw_str, gimba_IMU_data->YawTotalAngle);
    Float2Str(imu_speed_str, gimba_IMU_data->Gyro[2]);
    Float2Str(yaw_error_str, yaw_motor->motor_controller.angle_PID.Err);
    Float2Str(yaw_speed_ref_str, yaw_motor->motor_controller.speed_PID.Ref);
    Float2Str(yaw_d_str, yaw_motor->motor_controller.angle_PID.Dout);
    Float2Str(yaw_speed_meas_str, yaw_motor->motor_controller.speed_PID.Measure);
    LOGINFO("[MOTOR_REF] home=%u ready=%u ecd=%u mode=%u yaw_on=%u pitch_on=%u cmd_yaw=%s cmd_pitch=%s yaw_ff=%s "
            "pid_yaw=%s pid_pitch=%s fb_yaw=%s fb_pitch=%s "
            "speed_yaw=%s speed_pitch=%s yaw_out=%s",
            (unsigned int)yaw_home.state,
            (unsigned int)gimbal_feedback_data.yaw_homed,
            (unsigned int)yaw_motor->measure.ecd,
            (unsigned int)gimbal_cmd_recv.gimbal_mode,
            (unsigned int)(yaw_motor->stop_flag != MOTOR_STOP),
            (unsigned int)(pitch_motor->stop_flag != MOTOR_STOP),
            cmd_yaw_str, cmd_pitch_str, yaw_ff_str,
            pid_yaw_str, pid_pitch_str,
            yaw_meas_str, pitch_meas_str,
            yaw_speed_str, pitch_speed_str, yaw_output_str);
    if (yaw_home.state == YAW_HOME_SEEK)
        LOGINFO("[YAW_PID] ecd_err=%d imu_yaw=%s imu_w=%s angle_err=%s angle_d=%s "
                "w_ref=%s w_fb=%s out_before_rev=%s ref_rev=%u output_rev=%u",
                (int)GimbalYawEncoderDelta(yaw_motor->measure.ecd, yaw_home_config.center_ecd),
                imu_yaw_str, imu_speed_str, yaw_error_str, yaw_d_str,
                yaw_speed_ref_str, yaw_speed_meas_str, yaw_output_str,
                (unsigned int)yaw_motor->motor_settings.motor_reverse_flag,
                (unsigned int)yaw_motor->motor_settings.feedback_reverse_flag);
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
                /* 来源ec85fd7：0.4*3000=1200 code/deg；本轮速度P=4500，
                 * 位置P保持0.4，两环恢复强度1800 code/deg，原始5*60=300。 */
                /* 上述为555采集前配置；当前速度P=6500，位置P仍0.4，合成2600 code/deg。
                 * 调参依据见ai_md/自瞄555实测调参_2026-11-17.md。 */
                .Kp = GIMBAL_YAW_POSITION_KP, // 单位(rad/s)/deg
                .Ki = 0,
                /* 来源ef61d93旧D对测量求导，会在运动时抵消速度前馈。
                 * 按用户“前馈走轨迹、PID修位置误差”意图，当前外环先用纯P。 */
#if 0 /* NSE_YAW_ANGLE_D_MEASUREMENT_EF61D93 */
                .Kd = 0.05f,
#else
                .Kd = 0.0f,
#endif
                .DeadBand = 0.1,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .Derivative_LPF_RC = 0.01f,
                .IntegralLimit = 100.0f,

                .MaxOut = 1000.0f, // 正常位置环速度目标限幅；归中期间临时用独立上限
            },
            .speed_PID = {
                // JScope yaw 跟踪显示反馈约滞后 50 ms 且幅值放大约 19%，
                // 先提高速度环比例项增加阻尼；Ki 保持不变，便于单变量复测。
                /* 来源0cd590d旧Kp=50；按用户要求一并移植外部eabc876的Kp=60。 */
#if 0 /* NSE_YAW_SPEED_KP_50_0CD590D */
                .Kp = 50.0f,
#else
                /* 来源11f349a旧值.Kp=60；当前提高内环阻尼和残差修正。 */
                .Kp = GIMBAL_YAW_SPEED_KP,
#endif
                /* 来源11f349a旧值.Ki=0；恢复有限积分消除末端摩擦静差。 */
                .Ki = GIMBAL_YAW_SPEED_KI,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement|PID_DerivativeFilter,
                /* 来源11f349a旧值3000；当前限制为1500并在最终饱和时抑制积分累积。 */
                .IntegralLimit = GIMBAL_YAW_SPEED_INTEGRAL_LIMIT,
                .MaxOut = GIMBAL_YAW_TORQUE_LIMIT, // 正常电压命令码10000；归中临时恢复5000
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            // 保留已调内环的 rad/s 尺度，不能直接换成 deg/s 后沿用原 PID 参数。
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2],
            .speed_feedforward_ptr = &yaw_speed_feedforward,
            .current_feedforward_ptr = &yaw_model_feedforward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            /* 实测旧反向配置在零位两侧均向外推，构成正反馈。
             * 恢复bb44372的最终输出极性，并与编码器到IMU的+1映射配对。
             * feedback_reverse_flag在驱动中作用于PID之后，不改变传感器数据。
             * 目标仍使用原始IMU坐标；遥控左右习惯不能通过翻转最终输出调整。 */
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            /* 来源ef61d93原值SPEED_FEEDFORWARD；新增输出侧角加速度前馈。
             * GM6020当前没有软件电流环，CURRENT_FEEDFORWARD在这里是驱动命令前馈。 */
            .feedforward_flag = SPEED_FEEDFORWARD | CURRENT_FEEDFORWARD,
            .voltage_feedforward_merge = 1, // 只有Yaw启用，反馈不得先被10000钳住而无法抵消大前馈。
        },
        .motor_type = GM6020};
    // PITCH
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 2,
        },
        .controller_param_init_config = {
#if 0 /* 来源辨识前工作区配置20/0/0、70/200/0；停用原因：最终辨识报告建议成套更新。当前参数见下方NSE_PITCH_IDENTIFIED_CANDIDATE。 */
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
#else /* NSE_PITCH_IDENTIFIED_CANDIDATE：AI/辨识结果_最终辨识/report.md，等待下一轮实机复测。 */
            .angle_PID = {
                .Kp = 2.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100.0f,
                .MaxOut = 500.0f,
            },
            .speed_PID = {
                .Kp = 1800.0f,
                .Ki = 3000.0f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 6000.0f,
                .MaxOut = GIMBAL_PITCH_TORQUE_LIMIT,
            },
#endif
            // 电控pitch反馈：INS.Roll(实际绕Y)，抬枪正；速度为原机体系Gyro[1](rad/s)。
            .other_angle_feedback_ptr = &pitch_angle_feed,
            .other_speed_feedback_ptr = &pitch_speed_feed,
            // 重力补偿电流前馈,由 GimbalPitchGravityComp 每周期更新 pitch_gravity_comp
#if GIMBAL_PITCH_FF_ENABLE
            .speed_feedforward_ptr = &pitch_speed_feedforward,
            .current_feedforward_ptr = &pitch_model_feedforward,
#else /* 来源2183549：关闭全部新前馈时保留原pitch通道。 */
            .current_feedforward_ptr = &pitch_gravity_comp,
#endif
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
#if GIMBAL_PITCH_FF_ENABLE
            .feedforward_flag = SPEED_FEEDFORWARD | CURRENT_FEEDFORWARD,
            /* 正常轨迹有输出前馈时在提交参考处启用既有合成限幅/抗饱和；
             * 重置/归中保持旧算法，最终20000命令上限不变。 */
#else /* 来源2183549：原重力补偿路径，关闭新前馈后继续生效。 */
            .feedforward_flag = CURRENT_FEEDFORWARD, // 启用电流前馈通道(重力补偿)
#endif
        },
        .motor_type = GM6020,
    };
    // 初始化先停止，收到有效反馈并正常使能后执行一次2600归中。
    yaw_motor = DJIMotorInit(&yaw_config);
    NSECheckTask(yaw_motor);
    pitch_motor = DJIMotorInit(&pitch_config);
    NSECheckTask(pitch_motor);
    yaw_normal_max_out = yaw_motor->motor_controller.angle_PID.MaxOut;
    yaw_normal_angle_config = yaw_config.controller_param_init_config.angle_PID;
    yaw_normal_speed_config = yaw_config.controller_param_init_config.speed_PID;
    DJIMotorStop(yaw_motor);
    DJIMotorStop(pitch_motor);

    // 核对板上生效的安装配置；该项目GM6020仍使用0x1FF电压控制报文。
    LOGINFO("[YAW_CFG] center=%u enc_to_imu=%d ref_rev=%u output_rev=%u build=%s %s",
            (unsigned int)yaw_home_config.center_ecd,
            (int)yaw_home_config.encoder_to_imu_dir,
            (unsigned int)yaw_motor->motor_settings.motor_reverse_flag,
            (unsigned int)yaw_motor->motor_settings.feedback_reverse_flag,
            __DATE__, __TIME__);

    // 关闭旧的电机实例直发入口，只注册下方一个轴的函数，避免重复波形。
    // 回调由MotorControlTask在DJIMotorControl之后调用，正常约1kHz。
    MotorTaskSetJScopeMotor(NULL);
#if GIMBAL_JSCOPE_AXIS == GIMBAL_JSCOPE_PITCH
    MotorTaskSetJScopeCallback(GimbalJScopeSendPitch);
#elif GIMBAL_JSCOPE_AXIS == GIMBAL_JSCOPE_YAW
    MotorTaskSetJScopeCallback(GimbalJScopeSendYaw);
#elif GIMBAL_JSCOPE_AXIS == GIMBAL_JSCOPE_LOADER
    /* ShootInit在拨盘实例创建后注册ShootJScopeSendLoader。 */
    MotorTaskSetJScopeCallback(NULL);
#else
    MotorTaskSetJScopeCallback(NULL);
#endif

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    NSECheckTask(gimbal_pub);
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    NSECheckTask(gimbal_sub);
}

static void GimbalResetPIDHistory(PIDInstance *pid, float measure)
{
    PID_Init_Config_s config;
    memcpy(&config, pid, sizeof(config));
    PIDInit(pid, &config);
    pid->Measure = pid->Last_Measure = measure;
}

#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
/* 在应用任务提交本周期使能和参考之前调用，和电机任务共用短临界区。 */
static void GimbalUpdatePitchOpenLoop(uint8_t home_controls_motors)
{
    uint32_t now = HAL_GetTick();
    uint8_t mechanical = gimbal_cmd_recv.gimbal_mode == GIMBAL_MECHANICAL_MODE;
    uint8_t online = GimbalFeedbackOnline() && isfinite(pitch_motor->measure.speed_aps) &&
        isfinite(pitch_angle_feed) && isfinite(pitch_speed_feed);
    uint8_t ready = mechanical && !home_controls_motors && online;
    /* 失能或离线造成的 ZERO_FORCE 不清除故障。健康时选择其他档位才允许重新开始。 */
    uint8_t left_test_mode = !mechanical && online && gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE;
    float last_code = NAN;
    if (pitch_motor->stop_flag != MOTOR_STOP && now - pitch_open_loop_closed_ms <= 10u)
        last_code = pitch_open_loop_closed_code;

    uint8_t returning = pitch_open_loop_test.phase == PITCH_OPEN_LOOP_RECOVERING;
    float baseline = pitch_open_loop_test.baseline_code;
    PIDInstance *speed_pid = &pitch_motor->motor_controller.speed_PID;
    uint8_t reseed = PitchOpenLoopUpdate(&pitch_open_loop_test, now, ready, left_test_mode,
        pitch_angle_feed, pitch_speed_feed / 0.01745329252f, last_code,
        GIMBAL_PITCH_OPEN_LOOP_AMPLITUDE_CODE, speed_pid->MaxOut);
    if (reseed)
    {
        pitch_trajectory = (NSEPositionTrajectory){.position = pitch_angle_feed, .last_ms = now, .active = 1u};
        GimbalResetPIDHistory(&pitch_motor->motor_controller.angle_PID, pitch_angle_feed);
        GimbalResetPIDHistory(speed_pid, pitch_speed_feed);
        if (returning && ready && isfinite(pitch_gravity_comp) && speed_pid->Ki > 0.0f)
            speed_pid->Iout = NSEClamp(baseline - pitch_gravity_comp, -speed_pid->IntegralLimit, speed_pid->IntegralLimit);
    }
}
#endif

static void GimbalResetYawPID(float max_out, uint8_t home_completed)
{
    // MotorControlTask同时使用这些PID，临界区防止读取到一半重置的状态。
    taskENTER_CRITICAL();
    /* 来源11f349a仅改MaxOut并清历史；新参数只用于正常运行，归中保留原5/60纯P及5000输出。
     * 原语句：yaw_motor->motor_controller.angle_PID.MaxOut = max_out;
     * 完成归中后从初始化快照恢复新参数，避免激进跟踪参数提高上电归中驱动力。 */
    PID_Init_Config_s angle = yaw_normal_angle_config, speed = yaw_normal_speed_config;
    angle.MaxOut = max_out;
    /* 来源3719544仅在SEEK使用归中参数；左下机械保持/左上标定保持同样使用
     * 原5/60纯P及5000输出，切回视觉恢复正常跟踪参数。 */
#if 0 /* 9e40a48 */
    if (yaw_home.state == YAW_HOME_SEEK ||
        gimbal_cmd_recv.gimbal_mode == GIMBAL_MECHANICAL_MODE ||
        (gimbal_cmd_recv.gimbal_mode == GIMBAL_REZERO_MODE &&
         gimbal_cmd_recv.reset_phase >= RZ_SMALL))
#else
    /* 双Yaw协同：无目标扫描切保守机械参数，有效视觉目标恢复上方正常跟踪参数。 */
    if (yaw_home.state == YAW_HOME_SEEK ||
        gimbal_cmd_recv.gimbal_mode == GIMBAL_MECHANICAL_MODE ||
        (gimbal_cmd_recv.gimbal_mode == GIMBAL_REZERO_MODE &&
         gimbal_cmd_recv.reset_phase >= RZ_SMALL) ||
        (gimbal_cmd_recv.gimbal_mode == GIMBAL_VISION_MODE && !gimbal_cmd_recv.vision_control_valid))
#endif
    {
        #if 0 /* bb4dc53 */
        angle.MaxOut = GIMBAL_YAW_HOME_MAX_SPEED_REF;
#else
        /* 无目标扫描使用单独位置环速度上限，归中/机械保持/Rezero保持原100.0f。 */
        angle.MaxOut = (yaw_home.state != YAW_HOME_SEEK &&
            gimbal_cmd_recv.gimbal_mode == GIMBAL_VISION_MODE &&
            !gimbal_cmd_recv.vision_control_valid) ?
            GIMBAL_YAW_SCAN_MAX_SPEED_REF : GIMBAL_YAW_HOME_MAX_SPEED_REF;
#endif
        angle.Kp = 5.0f; angle.Ki = angle.Kd = 0.0f;
        speed.Kp = 60.0f; speed.Ki = speed.Kd = 0.0f;
        speed.MaxOut = GIMBAL_YAW_HOME_DRIVE_LIMIT;
    }
    PIDInit(&yaw_motor->motor_controller.angle_PID, &angle);
    PIDInit(&yaw_motor->motor_controller.speed_PID, &speed);
    GimbalResetPIDHistory(&yaw_motor->motor_controller.angle_PID, gimba_IMU_data->YawTotalAngle);
    GimbalResetPIDHistory(&yaw_motor->motor_controller.speed_PID, gimba_IMU_data->Gyro[2]);
    if (home_completed)
    {
        GimbalResetPIDHistory(&pitch_motor->motor_controller.angle_PID, pitch_angle_feed);
        GimbalResetPIDHistory(&pitch_motor->motor_controller.speed_PID, pitch_speed_feed);
    }
    taskEXIT_CRITICAL();
}

/* 机械保持/轮扫直接使用电机多圈编码器闭环，不改写视觉/IMU零位。
 * 与上电SEEK共用机械中心、最短8192格回绕；速度阻尼仍用rad/s的Gyro[2]。
 * 来源a4d5d4a旧签名：static void GimbalSetYawMechanicalRef(void)
 * 旧函数只保持中心；当前传入编码器坐标的deg偏移，原机械保持调用传0。 */
static void GimbalSetYawMechanicalRef(float relative_deg)
{
    taskENTER_CRITICAL();
    float center = yaw_motor->measure.total_angle -
        (float)GimbalYawEncoderDelta(yaw_motor->measure.ecd, yaw_home_config.center_ecd) *
        (360.0f / 8192.0f);
#if 0 /* 9e40a48 */
    yaw_speed_feedforward = yaw_velocity_voltage_feedforward = 0.0f;
    yaw_acceleration_feedforward = yaw_friction_feedforward = yaw_model_feedforward = 0.0f;
#else
    /* 双Yaw协同：仅注入底座牵连转速抵消项，不注入电压/摩擦模型前馈。 */
    float base_wz_ff = 0.0f;
#if GIMBAL_BASE_WZ_FF_ENABLE
    if (gimbal_cmd_recv.gimbal_mode != GIMBAL_REZERO_MODE &&
        isfinite(gimbal_cmd_recv.chassis_rotate_wz))
    {
        base_wz_ff = gimbal_cmd_recv.chassis_rotate_wz;
        if (base_wz_ff > GIMBAL_BASE_WZ_FF_MAX_RAD_S)
            base_wz_ff = GIMBAL_BASE_WZ_FF_MAX_RAD_S;
        else if (base_wz_ff < -GIMBAL_BASE_WZ_FF_MAX_RAD_S)
            base_wz_ff = -GIMBAL_BASE_WZ_FF_MAX_RAD_S;
    }
#endif
    yaw_speed_feedforward = base_wz_ff;
    yaw_velocity_voltage_feedforward = yaw_acceleration_feedforward =
        yaw_friction_feedforward = yaw_model_feedforward = 0.0f;
#endif
    yaw_motor->trace_context = (DJIMotorTraceContext){.angle_zero_deg = center};
    DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, MOTOR_FEED);
    DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
    /* 来源a4d5d4a：DJIMotorSetRef(yaw_motor, center); 现支持围绕相同中心轮扫。 */
    DJIMotorSetRef(yaw_motor, center + relative_deg);
    taskEXIT_CRITICAL();
}

/* 进入时从当前机械角接入；此后只按真实经过时间推进，不随IMU漂移或任务次数变化。 */
static float GimbalYawScanStep(uint32_t now_ms, uint8_t entering)
{
    static float start_phase;
    static float entry_offset_deg;
    static uint32_t last_ms, phase_ms;
    const float two_pi = 6.28318530718f;
#if 0 /* 9e40a48 */
    float left_deg = (float)GimbalYawEncoderDelta(
        GIMBAL_YAW_SCAN_LEFT_ECD, yaw_home_config.center_ecd) * (360.0f / 8192.0f);
    float right_deg = (float)GimbalYawEncoderDelta(
        GIMBAL_YAW_SCAN_RIGHT_ECD, yaw_home_config.center_ecd) * (360.0f / 8192.0f);
#else
    /* 双Yaw协同：宏1时扫描幅度收敛至±20°，并用实测物理端点兜底绝不越界；
     * 宏0（默认）时使用完整实测行程1520~3894（约-51.86°~+52.47°），仅上板小云台全行程扫描。 */
    float max_left_deg = (float)GimbalYawEncoderDelta(
        GIMBAL_YAW_SCAN_LEFT_ECD, yaw_home_config.center_ecd) * (360.0f / 8192.0f);
    float max_right_deg = (float)GimbalYawEncoderDelta(
        GIMBAL_YAW_SCAN_RIGHT_ECD, yaw_home_config.center_ecd) * (360.0f / 8192.0f);
#if NSE_BIG_YAW_VISION_SCAN_ENABLE
    float left_deg = fminf(max_left_deg, GIMBAL_YAW_SCAN_CO_RANGE_DEG);
    float right_deg = fmaxf(max_right_deg, -GIMBAL_YAW_SCAN_CO_RANGE_DEG);
#else
    float left_deg = max_left_deg;
    float right_deg = max_right_deg;
#endif
#endif
#if 0 /* bb4dc53 */
    if (entering)
    {
        float relative_deg = (float)GimbalYawEncoderDelta(
            yaw_motor->measure.ecd, yaw_home_config.center_ecd) * (360.0f / 8192.0f);
        /* 来源d97d093旧式：relative_deg / GIMBAL_YAW_SCAN_RANGE_DEG。
         * 当前以2700为过零点、左右各自幅度反算相位，仍从当前机械位置接入。 */
        float scan_range_deg = relative_deg >= 0.0f ? left_deg : -right_deg;
        float ratio = fmaxf(-1.0f, fminf(1.0f, relative_deg / scan_range_deg));
        start_phase = asinf(ratio); // 正向接入；已超出范围时从最近端点向内返回。
        phase_ms = 0U;
    }
    else
    {
        uint32_t elapsed_ms = (uint32_t)(now_ms - last_ms) % GIMBAL_YAW_SCAN_PERIOD_MS;
        phase_ms = (phase_ms + elapsed_ms) % GIMBAL_YAW_SCAN_PERIOD_MS;
    }
    last_ms = now_ms;
    /* 来源d97d093旧式：
     * return GIMBAL_YAW_SCAN_RANGE_DEG *
     *     sinf(start_phase + two_pi * (float)phase_ms / GIMBAL_YAW_SCAN_PERIOD_MS);
     * 当前左右半周按各自幅度缩放，过零点对应2700，端点仍精确为1520和3894。 */
    float sine = sinf(start_phase + two_pi * (float)phase_ms / GIMBAL_YAW_SCAN_PERIOD_MS);
    return (sine >= 0.0f ? left_deg : -right_deg) * sine;
#else
    if (entering)
    {
        float relative_deg = (float)GimbalYawEncoderDelta(
            yaw_motor->measure.ecd, yaw_home_config.center_ecd) * (360.0f / 8192.0f);
        if (relative_deg > left_deg)
        {
            start_phase = 1.57079632679f;
            entry_offset_deg = relative_deg - left_deg;
        }
        else if (relative_deg < right_deg)
        {
            start_phase = -1.57079632679f;
            entry_offset_deg = relative_deg - right_deg;
        }
        else
        {
            entry_offset_deg = 0.0f;
            float scan_range_deg = relative_deg >= 0.0f ? left_deg : -right_deg;
            float ratio = fmaxf(-1.0f, fminf(1.0f, relative_deg / scan_range_deg));
            start_phase = asinf(ratio);
        }
        phase_ms = 0U;
    }
    else
    {
        uint32_t dt_ms = (uint32_t)(now_ms - last_ms);
        if (entry_offset_deg != 0.0f)
        {
            float step = GIMBAL_YAW_SCAN_RETURN_RATE_DEG_S * ((float)dt_ms * 0.001f);
            if (fabsf(entry_offset_deg) <= step)
                entry_offset_deg = 0.0f;
            else
                entry_offset_deg -= copysignf(step, entry_offset_deg);
        }
        else
        {
            phase_ms = (phase_ms + (dt_ms % GIMBAL_YAW_SCAN_PERIOD_MS)) %
                GIMBAL_YAW_SCAN_PERIOD_MS;
        }
    }
    last_ms = now_ms;
    float sine = sinf(start_phase + two_pi * (float)phase_ms / GIMBAL_YAW_SCAN_PERIOD_MS);
    return (sine >= 0.0f ? left_deg : -right_deg) * sine + entry_offset_deg;
#endif
}

/* Pitch保持原IMU闭环，只生成无视觉扫描目标；进入时从当前Roll姿态接入。
 * 独立4秒周期，目标继续经过原GimbalSetPitchReference的速度/加速度约束。 */
static float GimbalPitchScanStep(uint32_t now_ms, uint8_t entering)
{
    static float start_phase;
    static uint32_t last_ms, phase_ms;
    const float two_pi = 6.28318530718f;
    const float center_deg = (GIMBAL_PITCH_SCAN_MIN_DEG + GIMBAL_PITCH_SCAN_MAX_DEG) * 0.5f;
    const float range_deg = (GIMBAL_PITCH_SCAN_MAX_DEG - GIMBAL_PITCH_SCAN_MIN_DEG) * 0.5f;
    if (entering)
    {
        float ratio = fmaxf(-1.0f, fminf(1.0f, (pitch_angle_feed - center_deg) / range_deg));
        start_phase = asinf(ratio);
        phase_ms = 0U;
    }
    else
    {
        uint32_t elapsed_ms = (uint32_t)(now_ms - last_ms) % GIMBAL_PITCH_SCAN_PERIOD_MS;
        phase_ms = (phase_ms + elapsed_ms) % GIMBAL_PITCH_SCAN_PERIOD_MS;
    }
    last_ms = now_ms;
    return center_deg + range_deg * sinf(start_phase + two_pi * (float)phase_ms / GIMBAL_PITCH_SCAN_PERIOD_MS);
}

/* 轮扫转视觉仅一周期：当前IMU姿态接管，不能混用编码器参考或沿用轮扫速度。
 * 后续周期仍调用原GimbalSetYawRelativeRef，不重定义视觉/IMU零位。 */
static void GimbalSetYawIMUTakeoverRef(void)
{
    taskENTER_CRITICAL();
    yaw_speed_feedforward = yaw_velocity_voltage_feedforward = 0.0f;
    yaw_acceleration_feedforward = yaw_friction_feedforward = yaw_model_feedforward = 0.0f;
    yaw_motor->trace_context = (DJIMotorTraceContext){
        .angle_zero_deg = yaw_home.imu_zero_deg,
        .vision_rx_tick_ms = gimbal_cmd_recv.vision_rx_tick_ms,
        .vision_valid = 1U,
    };
    DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
    DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
    DJIMotorSetRef(yaw_motor, gimba_IMU_data->YawTotalAngle);
    taskEXIT_CRITICAL();
}

/* 平移目标而非降频复制反馈，电机仍直接读取1kHz原始IMU。 */
static void GimbalSetYawRelativeRef(float relative_deg)
{
    /* 来源ef61d93原实现仅下一行：
     * DJIMotorSetRef(yaw_motor, relative_deg + yaw_home.imu_zero_deg);
     * 当前统一提交位置、两种前馈与诊断帧龄，禁止电机周期读到跨帧组合。 */
    uint8_t valid = yaw_home.state == YAW_HOME_READY &&
        gimbal_cmd_recv.gimbal_mode == GIMBAL_VISION_MODE && gimbal_cmd_recv.vision_control_valid;
    float speed_ff = valid && isfinite(gimbal_cmd_recv.yaw_speed_feedforward) ?
        gimbal_cmd_recv.yaw_speed_feedforward : 0.0f;
    float acceleration = valid && isfinite(gimbal_cmd_recv.yaw_target_acceleration) ?
        gimbal_cmd_recv.yaw_target_acceleration : 0.0f;
    /* 来源3c0948f：原路径在上面取出目标速度/加速度后直接进入下方模型公式，
     * 只按CMD目标角切前馈；实际已越界而目标仍在限位内时，向外前馈仍会助推。
     * 原取值及模型公式保留在本函数上下方；新增同归中零位的实际角边界检查。
     * 仅在实际到达/越过边界后去掉向外项，向内返回项保留，不设置额外转速上限。
     * 这不能消除已有惯性，也不能保证实际角度完全没有超调，后续仍需制动轨迹复测。 */
    if (valid)
    {
        taskENTER_CRITICAL();
        /* 来源bda395c：原取值仅按IMU多圈相对角：
         *   float actual_relative_deg = gimba_IMU_data->YawTotalAngle - yaw_home.imu_zero_deg;
         * 停用原因：大Yaw任意多圈旋转后IMU相对角不再对应小Yaw真实机械边界；
         * 当前优先在临界区内读取小Yaw电机编码器相对机械中心的真实机械角，无效时退回原取值。 */
#if 0 /* bda395c */
        float actual_relative_deg = gimba_IMU_data->YawTotalAngle - yaw_home.imu_zero_deg;
#else
        float actual_relative_deg =
            (yaw_motor != NULL && yaw_motor->feed_cnt != 0u && yaw_motor->measure.ecd < 8192u) ?
            (float)GimbalYawEncoderDelta(yaw_motor->measure.ecd, yaw_home_config.center_ecd) *
                (360.0f / 8192.0f) * yaw_home_config.encoder_to_imu_dir :
            gimba_IMU_data->YawTotalAngle - yaw_home.imu_zero_deg;
#endif
        taskEXIT_CRITICAL();
        if (!isfinite(actual_relative_deg))
        {
            // 不用无效反馈判断边界；本周期前馈归零，实际反馈及模式处理保持原路径。
            speed_ff = acceleration = 0.0f;
        }
        else
        {
            if ((actual_relative_deg >= GIMBAL_YAW_ABS_MAX_ANGLE && speed_ff > 0.0f) ||
                (actual_relative_deg <= GIMBAL_YAW_ABS_MIN_ANGLE && speed_ff < 0.0f))
                speed_ff = 0.0f;
            if ((actual_relative_deg >= GIMBAL_YAW_ABS_MAX_ANGLE && acceleration > 0.0f) ||
                (actual_relative_deg <= GIMBAL_YAW_ABS_MIN_ANGLE && acceleration < 0.0f))
                acceleration = 0.0f;
        }
    }
    /* 本轮初版仅acceleration_ff=k*acceleration，现按先辨识后调整的结果
     * 补齐维持转速与克服惯量的电压项：Kv*ω_ref+Ka*α_ref。
     * 使用同一轨迹的目标量，不把实际速度当成前馈输入。 */
    float velocity_ff = gimbal_yaw_voltage_ff_k * VISION_YAW_SPEED_FF_CODE_PER_RAD_S * speed_ff;
    float acceleration_ff = gimbal_yaw_acc_ff_k * VISION_YAW_ACC_FF_CODE_PER_RAD_S2 * acceleration;
    if (!valid || !isfinite(velocity_ff)) velocity_ff = 0.0f;
    if (!valid || !isfinite(acceleration_ff)) acceleration_ff = 0.0f;
    /* 摩擦项按目标速度平滑取方向；零目标速度不加恒定推力，静态残差由PI处理。
     * 这是运动摩擦估计，不能声称已经测得静止起动门槛。 */
    float friction_magnitude = speed_ff >= 0.0f ? VISION_YAW_FRICTION_POS_CODE : VISION_YAW_FRICTION_NEG_CODE;
    float friction_ff = gimbal_yaw_friction_ff_k * friction_magnitude *
        tanhf(speed_ff / VISION_YAW_FRICTION_TRANSITION_RAD_S);
    if (!valid || !isfinite(friction_ff)) friction_ff = 0.0f;
    taskENTER_CRITICAL();
    yaw_speed_feedforward = speed_ff;
    yaw_velocity_voltage_feedforward = velocity_ff;
    yaw_acceleration_feedforward = acceleration_ff;
    yaw_friction_feedforward = friction_ff;
    /* 来源11f349a原式velocity_ff+acceleration_ff；本轮增加平滑的非对称运动摩擦项。 */
    yaw_model_feedforward = velocity_ff + acceleration_ff + friction_ff;
    yaw_motor->trace_context = (DJIMotorTraceContext){
        .angle_zero_deg = yaw_home.imu_zero_deg,
        .target_acceleration = acceleration,
        .vision_rx_tick_ms = gimbal_cmd_recv.vision_rx_tick_ms,
        .vision_valid = valid,
    };
    DJIMotorSetRef(yaw_motor, relative_deg + yaw_home.imu_zero_deg);
    taskEXIT_CRITICAL();
}

/* 归中接管只放在电机应用：CMD保留摇杆目标，SEEK期间暂不执行。
 * 必须持续发布yaw_homed，否则CMD/视觉始终认为归中未完成。 */
static uint8_t GimbalUpdateYawHome(void)
{
    float q[4];
    INS_GetSnapshot(q, NULL);
    float norm2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    uint8_t valid = yaw_motor->feed_cnt != 0u && DaemonIsOnline(yaw_motor->daemon) &&
        yaw_motor->measure.ecd < 8192u && isfinite(norm2) && norm2 > 0.5f && norm2 < 1.5f &&
        isfinite(gimba_IMU_data->YawTotalAngle) && isfinite(gimba_IMU_data->Gyro[2]);
    uint8_t active = gimbal_cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE ||
        gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE ||
        gimbal_cmd_recv.gimbal_mode == GIMBAL_MECHANICAL_MODE ||
        gimbal_cmd_recv.gimbal_mode == GIMBAL_VISION_MODE ||
        (gimbal_cmd_recv.gimbal_mode == GIMBAL_REZERO_MODE &&
         gimbal_cmd_recv.reset_phase >= RZ_SMALL);
    GimbalYawHomeState previous = yaw_home.state;
    GimbalYawHomeUpdate(&yaw_home, &yaw_home_config, HAL_GetTick(), active, valid,
                        yaw_motor->measure.ecd, gimba_IMU_data->YawTotalAngle,
                        gimba_IMU_data->Gyro[2]);
    uint8_t home_phase=yaw_home.state==YAW_HOME_WAIT?0u:
        (yaw_home.state==YAW_HOME_READY?3u:(yaw_home.settling?2u:1u));
    NSEHomeTimingUpdate(&yaw_home_timing,HAL_GetTick(),home_phase);
    yaw_angle_feed = yaw_home.feedback_deg;
    gimbal_feedback_data.yaw_homed = yaw_home.state == YAW_HOME_READY && valid;
    gimbal_feedback_data.yaw_home_state = (uint8_t)yaw_home.state;
    gimbal_feedback_data.yaw_imu_zero = yaw_home.imu_zero_deg;

    if (yaw_home.state != previous)
    {
        GimbalResetYawPID(yaw_home.state == YAW_HOME_SEEK ?
                          GIMBAL_YAW_HOME_MAX_SPEED_REF : yaw_normal_max_out,
                          yaw_home.state == YAW_HOME_READY);
        if (yaw_home.state == YAW_HOME_SEEK)
            LOGINFO("[YAW_HOME] start, ecd=%u target=%u", (unsigned int)yaw_motor->measure.ecd,
                    (unsigned int)GIMBAL_YAW_CENTER_ECD);
        else if (yaw_home.state == YAW_HOME_READY)
            LOGINFO("[YAW_HOME] ready, ecd=%u, IMU zero captured", (unsigned int)yaw_motor->measure.ecd);
    }

    if (yaw_home.state == YAW_HOME_READY && valid)
        return 0u; // 同周期交还正常IMU闭环，不再覆盖遥控目标。

    yaw_speed_feedforward = 0.0f;
    pitch_speed_feedforward = 0.0f;
    if (gimbal_cmd_recv.gimbal_mode == GIMBAL_REZERO_MODE &&
        gimbal_cmd_recv.reset_phase >= RZ_SMALL)
    {
        DJIMotorEnable(pitch_motor);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        GimbalSetPitchReference(rezero_pitch_hold_ref);
    }
    else
        DJIMotorStop(pitch_motor);
    if (active && valid && yaw_home.state == YAW_HOME_SEEK)
    {
        /* 机械保持切回IMU归中时，反馈源、参考和使能必须在同一次提交中更新。 */
        taskENTER_CRITICAL();
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        /* 相对目标0会加上imu_zero，编码器方向已在GimbalYawHomeUpdate中转换。
         * 不能再把imu_zero或原始IMU反馈取反；二者处于同一原始IMU坐标。
         * 归中也经过DJIMotorControl的统一输出极性处理，没有独立的发送分支。 */
        GimbalSetYawRelativeRef(0.0f);
        DJIMotorEnable(yaw_motor);
        taskEXIT_CRITICAL();
    }
    else
        DJIMotorStop(yaw_motor);
    return 1u;
}

/* 来源3719544：上电归中只执行一次，完成后所有模式统一用固定IMU零位。
 * 当前左下及左上归中后持续使用机械编码器；左中无视觉用编码器轮扫，
 * 有视觉从接管时IMU姿态接入，后续继续使用原冻结零位下的视觉跟随。 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    pitch_speed_feedforward = 0.0f;

    // 更新 pitch 重力补偿前馈量,供 pitch 电机电流前馈通道使用
    GimbalPitchGravityComp();
    // 更新 pitch 角度/角速度反馈镜像(乘方向系数),供 pitch 电机串级环使用
    // 本车实测Roll(数学俯仰)抬枪为正，方向系数为+1，不能误用INS.Pitch。
    // Gyro[1]是机体系绕Y角速度(rad/s)，有复合转动时不严格等于Roll的导数。
    pitch_angle_feed = gimba_IMU_data->Roll * GYRO2GIMBAL_DIR_PITCH;
    pitch_speed_feed = gimba_IMU_data->Gyro[1] * GYRO2GIMBAL_DIR_PITCH;

    uint8_t rezero_mode = gimbal_cmd_recv.gimbal_mode == GIMBAL_REZERO_MODE &&
        gimbal_cmd_recv.reset_id != 0U;
    if (rezero_mode)
    {
        if (gimbal_cmd_recv.reset_id != rezero_seen_id)
        {
            rezero_seen_id = gimbal_cmd_recv.reset_id;
            rezero_home_id = 0U;
            rezero_prior_yaw_home = yaw_home;
            rezero_small_home_started = 0U;
            rezero_yaw_hold_raw_mode = yaw_home.state != YAW_HOME_READY;
            rezero_yaw_hold_raw = gimba_IMU_data->YawTotalAngle;
            rezero_yaw_hold_ref = rezero_yaw_hold_raw_mode ? rezero_yaw_hold_raw :
                rezero_yaw_hold_raw - yaw_home.imu_zero_deg;
            rezero_pitch_hold_ref = pitch_angle_feed;
            rezero_ins_rebased = 0U;
            pitch_trajectory = (NSEPositionTrajectory){
                .position = pitch_angle_feed,
                .velocity = 0.0f,
                .last_ms = HAL_GetTick(),
                .active = 1U,
            };
        }
        if (gimbal_cmd_recv.reset_phase >= RZ_SMALL && !rezero_small_home_started)
        {
            rezero_small_home_started = 1U;
            yaw_home.state = YAW_HOME_WAIT;
            yaw_home.waiting = yaw_home.settling = 0U;
        }
#if 0 /* 来源3719544：仅在事务活跃且DONE可读时重建零位；快速退出上档可能错过。 */
        if (rezero_small_home_started &&
            INSRezeroGetState(gimbal_cmd_recv.reset_id) == INS_REZERO_DONE && !rezero_ins_rebased)
        {
            yaw_home.imu_zero_deg = gimba_IMU_data->YawTotalAngle;
            yaw_home.feedback_deg = 0.0f;
            yaw_angle_feed = 0.0f;
            rezero_ins_rebased = 1U;
            GimbalResetYawPID(yaw_normal_max_out, 1U);
        }
#endif
    }
    else
    {
        if (rezero_seen_id && !rezero_home_id)
        {
            /* 复位未完成就取消时恢复原IMU零位和Yaw归中状态。 */
            yaw_home = rezero_prior_yaw_home;
        }
        rezero_seen_id = rezero_home_id = 0U;
        rezero_small_home_started = rezero_yaw_hold_raw_mode = rezero_ins_rebased = 0U;
    }

    /* 提交代次与事务取消解耦，即使CMD已切档/取消，也必须采用新INS坐标。 */
    static uint32_t seen_ins_generation;
    uint32_t ins_generation = INSRezeroGetGeneration();
    if (ins_generation != seen_ins_generation)
    {
        seen_ins_generation = ins_generation;
        yaw_home.feedback_deg = (float)GimbalYawEncoderDelta(
            yaw_motor->measure.ecd, yaw_home_config.center_ecd) *
            (360.0f / 8192.0f) * yaw_home_config.encoder_to_imu_dir;
        yaw_home.imu_zero_deg = gimba_IMU_data->YawTotalAngle - yaw_home.feedback_deg;
        yaw_angle_feed = yaw_home.feedback_deg;
        rezero_ins_rebased = 1U;
        GimbalResetYawPID(yaw_normal_max_out, 1U);
    }

    uint8_t home_controls_motors;
    if (rezero_mode && gimbal_cmd_recv.reset_phase < RZ_SMALL)
    {
        uint8_t valid = GimbalFeedbackOnline() && isfinite(gimba_IMU_data->YawTotalAngle);
        if (yaw_home.state == YAW_HOME_READY)
            yaw_angle_feed = gimba_IMU_data->YawTotalAngle - yaw_home.imu_zero_deg;
        else
            yaw_angle_feed = gimba_IMU_data->YawTotalAngle;
        gimbal_feedback_data.yaw_homed = yaw_home.state == YAW_HOME_READY && valid;
        gimbal_feedback_data.yaw_home_state = (uint8_t)yaw_home.state;
        gimbal_feedback_data.yaw_imu_zero = yaw_home.imu_zero_deg;
        home_controls_motors = 0U;
    }
    else
        home_controls_motors = GimbalUpdateYawHome();

#if GIMBAL_PITCH_PID_TEST_ENABLE
    uint8_t pitch_feedback_online = GimbalFeedbackOnline();
    uint8_t pitch_test_request = !home_controls_motors &&
        gimbal_cmd_recv.gimbal_mode == GIMBAL_MECHANICAL_MODE && pitch_feedback_online;
    gimbal_pitch_test_debug.requested = pitch_test_request;
    gimbal_pitch_test_debug.mode = (uint8_t)gimbal_cmd_recv.gimbal_mode;
    gimbal_pitch_test_debug.home_controls_motors = home_controls_motors;
    gimbal_pitch_test_debug.feedback_online = pitch_feedback_online;
    gimbal_pitch_test_debug.yaw_home_state = (uint8_t)yaw_home.state;
    gimbal_pitch_test_debug.angle_deg = pitch_angle_feed;
    GimbalUpdatePitchTest(pitch_test_request);
#endif

    static uint8_t was_mechanical;
    static uint8_t was_scanning;
    uint8_t mechanical = gimbal_cmd_recv.gimbal_mode == GIMBAL_MECHANICAL_MODE ||
        (rezero_mode && gimbal_cmd_recv.reset_phase >= RZ_SMALL);
#if 0 /* 来源a4d5d4a：只处理机械保持切换，缺少轮扫坐标切换；当前统一在下方临界区重置。 */
    if (mechanical != was_mechanical && !home_controls_motors)
        GimbalResetYawPID(yaw_normal_max_out, 0U);
#endif
    uint8_t scanning = !home_controls_motors &&
        gimbal_cmd_recv.gimbal_mode == GIMBAL_VISION_MODE && !gimbal_cmd_recv.vision_control_valid;
    uint8_t scan_entering = scanning && !was_scanning;
    uint8_t vision_takeover = was_scanning && !home_controls_motors &&
        gimbal_cmd_recv.gimbal_mode == GIMBAL_VISION_MODE && gimbal_cmd_recv.vision_control_valid;
    uint8_t reset_yaw = mechanical != was_mechanical || scanning != was_scanning;
    was_mechanical = mechanical;
    was_scanning = scanning;

    if (rezero_mode && rezero_small_home_started && yaw_home.state == YAW_HOME_READY)
        rezero_home_id = gimbal_cmd_recv.reset_id;
    if(home_controls_motors||gimbal_cmd_recv.gimbal_mode==GIMBAL_ZERO_FORCE){
        (void)NSEPositionStep(&pitch_trajectory,0,pitch_angle_feed,HAL_GetTick(),0,60,180);
        nse_health.pitch_applied=pitch_angle_feed;
    }
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    if (!home_controls_motors)
    {
        /* 新增机械/IMU两种位置坐标，不能让电机任务在切换反馈源后读到旧坐标参考。
         * 临界区仅包围本周期电机设置与目标提交，不包含通信、日志或等待。 */
        taskENTER_CRITICAL();
#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
        GimbalUpdatePitchOpenLoop(home_controls_motors);
#endif
        if (reset_yaw)
        {
            GimbalResetYawPID(yaw_normal_max_out, 0U);
            if (scanning)
                GimbalResetPIDHistory(&yaw_motor->motor_controller.angle_PID, yaw_motor->measure.total_angle);
        }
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
            /* 来源ef61d93旧赋值yaw_speed_feedforward=0；现由GimbalSetYawRelativeRef原子提交。 */
            DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
            GimbalSetYawRelativeRef(gimbal_cmd_recv.yaw);
            GimbalSetPitchReference(gimbal_cmd_recv.pitch);
            break;
        // 云台自由模式：底盘和云台分离，两轴仍使用IMU反馈；编码器仅用于上电归中
        case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
            DJIMotorEnable(yaw_motor);
            DJIMotorEnable(pitch_motor);
            /* 来源ef61d93旧赋值yaw_speed_feedforward=0；现由GimbalSetYawRelativeRef原子提交。 */
            DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
            GimbalSetYawRelativeRef(gimbal_cmd_recv.yaw);
            GimbalSetPitchReference(gimbal_cmd_recv.pitch);
            break;
        // 视觉自瞄模式,使用IMU反馈,yaw/pitch参考值由 robot_cmd 根据视觉数据解算(有目标跟随,无目标扫描)
        case GIMBAL_VISION_MODE:
            DJIMotorEnable(yaw_motor);
            DJIMotorEnable(pitch_motor);
            /* 来源ef61d93旧赋值yaw_speed_feedforward=gimbal_cmd_recv.yaw_speed_feedforward；
             * 现由GimbalSetYawRelativeRef同时提交位置、速度/加速度前馈。 */
#if 0 /* 来源a4d5d4a：无视觉也执行冻结IMU参考，可能被旧中心限位回拉；当前分支见下方。 */
            DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
            GimbalSetYawRelativeRef(gimbal_cmd_recv.yaw);
#endif
            DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
            if (scanning)
                GimbalSetYawMechanicalRef(GimbalYawScanStep(HAL_GetTick(), scan_entering));
            else if (vision_takeover)
                GimbalSetYawIMUTakeoverRef();
            else
            {
                DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
                DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
                GimbalSetYawRelativeRef(gimbal_cmd_recv.yaw);
            }
            /* 来源63ec93d旧式：GimbalSetPitchReference(gimbal_cmd_recv.pitch);
             * 原无视觉Pitch只保持CMD捕获姿态；现仅在无视觉分支加入时间正弦。
             * 有视觉继续执行原目标与轨迹，重力补偿仍由原电流前馈通道注入。 */
            GimbalSetPitchReference(scanning ?
                GimbalPitchScanStep(HAL_GetTick(), scan_entering) : gimbal_cmd_recv.pitch);
            break;
        case GIMBAL_MECHANICAL_MODE:
            DJIMotorEnable(yaw_motor);
            GimbalSetYawMechanicalRef(0.0f); // 来源a4d5d4a旧调用GimbalSetYawMechanicalRef(); 保持相同中心。
#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
            if (pitch_open_loop_test.phase == PITCH_OPEN_LOOP_ABORTED || pitch_open_loop_test.phase == PITCH_OPEN_LOOP_IDLE)
            {
                DJIMotorStop(pitch_motor);
                break;
            }
            DJIMotorEnable(pitch_motor);
            DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
            if (pitch_open_loop_test.phase == PITCH_OPEN_LOOP_SETTLING || pitch_open_loop_test.phase == PITCH_OPEN_LOOP_DONE)
                GimbalSetPitchReference(PitchOpenLoopTarget(&pitch_open_loop_test));
#else /* 来源04a05d5：开环宏关闭时继续处理原闭环或摇杆参考。 */
            DJIMotorEnable(pitch_motor);
            DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
            GimbalSetPitchReference(gimbal_cmd_recv.pitch);
#endif
            break;
        case GIMBAL_REZERO_MODE:
            if (!GimbalFeedbackOnline())
            {
                DJIMotorStop(yaw_motor);
                DJIMotorStop(pitch_motor);
                break;
            }
            DJIMotorEnable(yaw_motor);
            DJIMotorEnable(pitch_motor);
            DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
            if (gimbal_cmd_recv.reset_phase < RZ_SMALL)
            {
                if (rezero_yaw_hold_raw_mode)
                    DJIMotorSetRef(yaw_motor, rezero_yaw_hold_ref);
                else
                    GimbalSetYawRelativeRef(rezero_yaw_hold_ref);
            }
            else if (yaw_home.state == YAW_HOME_READY)
                /* 来源3719544：GimbalSetYawRelativeRef(0.0f);
                 * 采样/提交直至离开左上都保持机械中心，避免基座转动后采样位置失真。 */
                GimbalSetYawMechanicalRef(0.0f); // 来源a4d5d4a旧调用无参数，仍保持相同中心。
            GimbalSetPitchReference(rezero_pitch_hold_ref);
            break;
        default:
            break;
        }
        taskEXIT_CRITICAL();
    }
#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
    else
    {
        taskENTER_CRITICAL();
        GimbalUpdatePitchOpenLoop(home_controls_motors);
        taskEXIT_CRITICAL();
    }
#endif

    // 编码器速度为deg/s，方向由编码器定义；视觉上行改用INS快照/投影后的速度。
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.gimbal_imu_data.YawTotalAngle = yaw_angle_feed;
    gimbal_feedback_data.gimbal_imu_data.Yaw = GimbalYawWrapDegrees(
        gimba_IMU_data->Yaw - yaw_home.imu_zero_deg);
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;
    gimbal_feedback_data.yaw_vel = yaw_motor->measure.speed_aps;
    gimbal_feedback_data.pitch_vel = pitch_motor->measure.speed_aps;
    /* 来源3719544：直接上报rezero_home_id只表示曾经归中过，离开中心仍会被当作可采样。
     * 内部保留完成历史用于取消恢复，对外仅在当前仍位于机械容差内时确认。 */
    int32_t home_delta = GimbalYawEncoderDelta(yaw_motor->measure.ecd, yaw_home_config.center_ecd);
    gimbal_feedback_data.rezero_home_id =
        home_delta >= -(int32_t)yaw_home_config.tolerance_ecd &&
        home_delta <= (int32_t)yaw_home_config.tolerance_ecd ? rezero_home_id : 0U;
    gimbal_feedback_data.rezero_fault = 0U;

#if GIMBAL_CONTROL_DEBUG_LOG
    GimbalDebugLogControl();
#endif

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}

uint8_t GimbalFeedbackOnline(void)
{
    return CANBusReady(&hcan1)&&INS_IsValid()&&yaw_motor&&pitch_motor&&yaw_motor->feed_cnt&&pitch_motor->feed_cnt&&
        DaemonIsOnline(yaw_motor->daemon)&&DaemonIsOnline(pitch_motor->daemon);
}

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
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
#include "FreeRTOS.h"
#include "task.h"

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DJIMotorInstance *yaw_motor, *pitch_motor;
static GimbalYawHome yaw_home;
static float yaw_angle_feed;
static float yaw_normal_max_out;
static const GimbalYawHomeConfig yaw_home_config = {
    .center_ecd = GIMBAL_YAW_CENTER_ECD,
    .encoder_to_imu_dir = GIMBAL_YAW_ENCODER_TO_IMU_DIR,
    .tolerance_ecd = GIMBAL_YAW_HOME_TOLERANCE_ECD,
    .start_delay_ms = GIMBAL_YAW_HOME_START_DELAY_MS,
    .settle_ms = GIMBAL_YAW_HOME_SETTLE_MS,
};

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
 * signal0/1：角度环目标/反馈(deg)，使用相对编码器2600零位的IMU多圈角，左转正。
 * signal2/3：速度环目标/反馈(rad/s)，当前反馈为Gyro[2]；目标包含已启用的速度前馈。
 * 一次只注册一个轴，禁止与pitch函数或CMD视觉波形同时向RTT通道1发送。
 */
void GimbalJScopeSendYaw(void)
{
    if (yaw_motor == NULL)
        return;
    JScopeSend4(yaw_motor->motor_controller.angle_PID.Ref - yaw_home.imu_zero_deg,
                yaw_motor->motor_controller.angle_PID.Measure - yaw_home.imu_zero_deg,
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
 * yaw的pid_ref打印时减去归中偏置，与cmd使用相同的相对零位坐标。
 * 两者和 IMU/编码器反馈同时打印，可直接判断视觉指令在哪一层发生了
 * 符号、单位或限幅变化。Float2Str() 避免 LOGINFO 使用不支持的 %f，
 * 静态字符串缓冲区避免额外占用实时任务栈；日志频率限制为2Hz。
 */
static void GimbalDebugLogControl()
{
    static float last_log_ms;
    static char cmd_yaw_str[16], cmd_pitch_str[16], yaw_ff_str[16];
    static char pid_yaw_str[16], pid_pitch_str[16];
    static char yaw_meas_str[16], pitch_meas_str[16];
    static char yaw_speed_str[16], pitch_speed_str[16], yaw_output_str[16];
    static char imu_yaw_str[16], imu_speed_str[16], yaw_error_str[16], yaw_speed_ref_str[16];
    static char yaw_d_str[16], yaw_speed_meas_str[16];
    float now_ms = DWT_GetTimeline_ms();

    if (now_ms - last_log_ms < 500.0f)
        return;
    last_log_ms = now_ms;

    Float2Str(cmd_yaw_str, gimbal_cmd_recv.yaw);
    Float2Str(cmd_pitch_str, gimbal_cmd_recv.pitch);
    Float2Str(yaw_ff_str, gimbal_cmd_recv.yaw_speed_feedforward);
    Float2Str(pid_yaw_str, yaw_motor->motor_controller.pid_ref - yaw_home.imu_zero_deg);
    Float2Str(pid_pitch_str, pitch_motor->motor_controller.pid_ref);
    Float2Str(yaw_meas_str, yaw_angle_feed);
    Float2Str(pitch_meas_str, pitch_angle_feed);
    Float2Str(yaw_speed_str, yaw_motor->measure.speed_aps);
    Float2Str(pitch_speed_str, pitch_motor->measure.speed_aps);
    Float2Str(yaw_output_str, yaw_motor->motor_controller.speed_PID.Output);
    /* yaw_out仍是最终反向之前的速度PID输出，不代表CAN最终符号。
     * 新增原始IMU/内环目标，避免把speed_yaw(编码器deg/s)误当成Gyro[2](rad/s)。
     * 这些是低频诊断读数，并非同一个1kHz周期的同步采样。 */
    Float2Str(imu_yaw_str, gimba_IMU_data->YawTotalAngle);
    Float2Str(imu_speed_str, gimba_IMU_data->Gyro[2]);
    Float2Str(yaw_error_str, yaw_motor->motor_controller.angle_PID.Err);
    Float2Str(yaw_speed_ref_str, yaw_motor->motor_controller.speed_PID.Ref);
    Float2Str(yaw_d_str, yaw_motor->motor_controller.angle_PID.Dout);
    Float2Str(yaw_speed_meas_str, yaw_motor->motor_controller.speed_PID.Measure);
    LOGINFO("[MOTOR_REF] home=%u ready=%u ecd=%u mode=%u yaw_on=%u pitch_on=%u cmd_yaw=%s cmd_pitch=%s yaw_ff=%s "
            "pid_yaw=%s pid_pitch=%s fb_yaw=%s fb_pitch=%s "
            "speed_yaw=%s speed_pitch=%s yaw_out=%s",
            (unsigned int)yaw_home.state,
            (unsigned int)gimbal_feedback_data.yaw_homed,
            (unsigned int)yaw_motor->measure.ecd,
            (unsigned int)gimbal_cmd_recv.gimbal_mode,
            (unsigned int)(yaw_motor->stop_flag != MOTOR_STOP),
            (unsigned int)(pitch_motor->stop_flag != MOTOR_STOP),
            cmd_yaw_str, cmd_pitch_str, yaw_ff_str,
            pid_yaw_str, pid_pitch_str,
            yaw_meas_str, pitch_meas_str,
            yaw_speed_str, pitch_speed_str, yaw_output_str);
    if (yaw_home.state == YAW_HOME_SEEK)
        LOGINFO("[YAW_PID] ecd_err=%d imu_yaw=%s imu_w=%s angle_err=%s angle_d=%s "
                "w_ref=%s w_fb=%s out_before_rev=%s ref_rev=%u output_rev=%u",
                (int)GimbalYawEncoderDelta(yaw_motor->measure.ecd, yaw_home_config.center_ecd),
                imu_yaw_str, imu_speed_str, yaw_error_str, yaw_d_str,
                yaw_speed_ref_str, yaw_speed_meas_str, yaw_output_str,
                (unsigned int)yaw_motor->motor_settings.motor_reverse_flag,
                (unsigned int)yaw_motor->motor_settings.feedback_reverse_flag);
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
                .Kd = 0.05f,
                .DeadBand = 0.1,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .Derivative_LPF_RC = 0.01f,
                .IntegralLimit = 100.0f,

                .MaxOut = 1000.0f, // 正常位置环速度目标限幅；归中期间临时用独立上限
            },
            .speed_PID = {
                // JScope yaw 跟踪显示反馈约滞后 50 ms 且幅值放大约 19%，
                // 先提高速度环比例项增加阻尼；Ki 保持不变，便于单变量复测。
                .Kp = 50.0f,
                .Ki = 0, // 200
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement|PID_DerivativeFilter,
                .IntegralLimit = 3000.0f,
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
            /* 实测旧反向配置在零位两侧均向外推，构成正反馈。
             * 恢复bb44372的最终输出极性，并与编码器到IMU的+1映射配对。
             * feedback_reverse_flag在驱动中作用于PID之后，不改变传感器数据。
             * 目标仍使用原始IMU坐标；遥控左右习惯不能通过翻转最终输出调整。 */
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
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
    // 初始化先停止，收到有效反馈并正常使能后执行一次2600归中。
    yaw_motor = DJIMotorInit(&yaw_config);
    pitch_motor = DJIMotorInit(&pitch_config);
    yaw_normal_max_out = yaw_motor->motor_controller.angle_PID.MaxOut;
    DJIMotorStop(yaw_motor);
    DJIMotorStop(pitch_motor);

    // 核对板上生效的安装配置；该项目GM6020仍使用0x1FF电压控制报文。
    LOGINFO("[YAW_CFG] center=%u enc_to_imu=%d ref_rev=%u output_rev=%u build=%s %s",
            (unsigned int)yaw_home_config.center_ecd,
            (int)yaw_home_config.encoder_to_imu_dir,
            (unsigned int)yaw_motor->motor_settings.motor_reverse_flag,
            (unsigned int)yaw_motor->motor_settings.feedback_reverse_flag,
            __DATE__, __TIME__);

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

static void GimbalResetPIDHistory(PIDInstance *pid, float measure)
{
    PID_Init_Config_s config;
    memcpy(&config, pid, sizeof(config));
    PIDInit(pid, &config);
    pid->Measure = pid->Last_Measure = measure;
}

static void GimbalResetYawPID(float max_out, uint8_t home_completed)
{
    // MotorControlTask同时使用这些PID，临界区防止读取到一半重置的状态。
    taskENTER_CRITICAL();
    yaw_motor->motor_controller.angle_PID.MaxOut = max_out;
    GimbalResetPIDHistory(&yaw_motor->motor_controller.angle_PID, gimba_IMU_data->YawTotalAngle);
    GimbalResetPIDHistory(&yaw_motor->motor_controller.speed_PID, gimba_IMU_data->Gyro[2]);
    if (home_completed)
    {
        GimbalResetPIDHistory(&pitch_motor->motor_controller.angle_PID, pitch_angle_feed);
        GimbalResetPIDHistory(&pitch_motor->motor_controller.speed_PID, pitch_speed_feed);
    }
    taskEXIT_CRITICAL();
}

/* 平移目标而非降频复制反馈，电机仍直接读取1kHz原始IMU。 */
static void GimbalSetYawRelativeRef(float relative_deg)
{
    DJIMotorSetRef(yaw_motor, relative_deg + yaw_home.imu_zero_deg);
}

/* 归中接管只放在电机应用：CMD保留摇杆目标，SEEK期间暂不执行。
 * 必须持续发布yaw_homed，否则CMD/视觉始终认为归中未完成。 */
static uint8_t GimbalUpdateYawHome(void)
{
    float q[4];
    INS_GetSnapshot(q, NULL);
    float norm2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    uint8_t valid = yaw_motor->feed_cnt != 0u && DaemonIsOnline(yaw_motor->daemon) &&
        yaw_motor->measure.ecd < 8192u && isfinite(norm2) && norm2 > 0.5f && norm2 < 1.5f &&
        isfinite(gimba_IMU_data->YawTotalAngle) && isfinite(gimba_IMU_data->Gyro[2]);
    uint8_t active = gimbal_cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE ||
        gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE ||
        gimbal_cmd_recv.gimbal_mode == GIMBAL_VISION_MODE;
    GimbalYawHomeState previous = yaw_home.state;
    GimbalYawHomeUpdate(&yaw_home, &yaw_home_config, DWT_GetTimeline_ms(), active, valid,
                        yaw_motor->measure.ecd, gimba_IMU_data->YawTotalAngle,
                        gimba_IMU_data->Gyro[2]);
    yaw_angle_feed = yaw_home.feedback_deg;
    gimbal_feedback_data.yaw_homed = yaw_home.state == YAW_HOME_READY && valid;
    gimbal_feedback_data.yaw_home_state = (uint8_t)yaw_home.state;
    gimbal_feedback_data.yaw_imu_zero = yaw_home.imu_zero_deg;

    if (yaw_home.state != previous)
    {
        GimbalResetYawPID(yaw_home.state == YAW_HOME_SEEK ?
                          GIMBAL_YAW_HOME_MAX_SPEED_REF : yaw_normal_max_out,
                          yaw_home.state == YAW_HOME_READY);
        if (yaw_home.state == YAW_HOME_SEEK)
            LOGINFO("[YAW_HOME] start, ecd=%u target=%u", (unsigned int)yaw_motor->measure.ecd,
                    (unsigned int)GIMBAL_YAW_CENTER_ECD);
        else if (yaw_home.state == YAW_HOME_READY)
            LOGINFO("[YAW_HOME] ready, ecd=%u, IMU zero captured", (unsigned int)yaw_motor->measure.ecd);
    }

    if (yaw_home.state == YAW_HOME_READY && valid)
        return 0u; // 同周期交还正常IMU闭环，不再覆盖遥控目标。

    yaw_speed_feedforward = 0.0f;
    DJIMotorStop(pitch_motor);
    if (active && valid && yaw_home.state == YAW_HOME_SEEK)
    {
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        /* 相对目标0会加上imu_zero，编码器方向已在GimbalYawHomeUpdate中转换。
         * 不能再把imu_zero或原始IMU反馈取反；二者处于同一原始IMU坐标。
         * 归中也经过DJIMotorControl的统一输出极性处理，没有独立的发送分支。 */
        GimbalSetYawRelativeRef(0.0f);
        DJIMotorEnable(yaw_motor);
    }
    else
        DJIMotorStop(yaw_motor);
    return 1u;
}

/* 上电归中只执行一次，完成后自由/陀螺仪/视觉统一用固定IMU零位。 */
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

    uint8_t home_controls_motors = GimbalUpdateYawHome();
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    if (!home_controls_motors)
    {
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
            GimbalSetYawRelativeRef(gimbal_cmd_recv.yaw);
            DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
            break;
        // 云台自由模式：底盘和云台分离，两轴仍使用IMU反馈；编码器仅用于上电归中
        case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
            DJIMotorEnable(yaw_motor);
            DJIMotorEnable(pitch_motor);
            yaw_speed_feedforward = 0.0f;
            DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
            GimbalSetYawRelativeRef(gimbal_cmd_recv.yaw);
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
            GimbalSetYawRelativeRef(gimbal_cmd_recv.yaw);
            DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch); // pitch 重力补偿由电流前馈通道注入
            break;
        default:
            break;
        }
    }

    // 编码器速度为deg/s，方向由编码器定义；视觉上行改用INS快照/投影后的速度。
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.gimbal_imu_data.YawTotalAngle = yaw_angle_feed;
    gimbal_feedback_data.gimbal_imu_data.Yaw = GimbalYawWrapDegrees(
        gimba_IMU_data->Yaw - yaw_home.imu_zero_deg);
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;
    gimbal_feedback_data.yaw_vel = yaw_motor->measure.speed_aps;
    gimbal_feedback_data.pitch_vel = pitch_motor->measure.speed_aps;

#if GIMBAL_CONTROL_DEBUG_LOG
    GimbalDebugLogControl();
#endif

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}

uint8_t GimbalFeedbackOnline(void)
{
    return yaw_motor&&pitch_motor&&yaw_motor->feed_cnt&&pitch_motor->feed_cnt&&
        DaemonIsOnline(yaw_motor->daemon)&&DaemonIsOnline(pitch_motor->daemon);
}
#endif

/* 来源ef61d93：旧四路发送仅作对照；当前发送上方驱动锁存的扩展帧。 */
#if 0 /* NSE_GIMBAL_JSCOPE_LEGACY_EF61D93 */
void GimbalJScopeSendPitch(void)
{
    if (pitch_motor == NULL)
        return;
    JScopeSend4(pitch_motor->motor_controller.angle_PID.Ref,
                pitch_motor->motor_controller.angle_PID.Measure,
                pitch_motor->motor_controller.speed_PID.Ref,
                pitch_motor->motor_controller.speed_PID.Measure);
}
void GimbalJScopeSendYaw(void)
{
    if (yaw_motor == NULL)
        return;
    JScopeSend4(yaw_motor->motor_controller.angle_PID.Ref - yaw_home.imu_zero_deg,
                yaw_motor->motor_controller.angle_PID.Measure - yaw_home.imu_zero_deg,
                yaw_motor->motor_controller.speed_PID.Ref,
                yaw_motor->motor_controller.speed_PID.Measure);
}
#endif
