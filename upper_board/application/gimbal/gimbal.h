#ifndef GIMBAL_H
#define GIMBAL_H

#include <math.h>
#include <stdint.h>
#include "../../../common/board_link/stability_control.h"
int GimbalConfigurePitchLinkage(const NSELinkageTable *table);

/* Yaw上电归中状态。READY后编码器不再更新零位，转为IMU自稳。
 * 不设置超时故障：电机晚于开发板上电会停留WAIT，有反馈后继续。
 * 急停/电机离线的停止由gimbal.c处理，不受取消超时的影响。 */
typedef enum
{
    YAW_HOME_WAIT = 0, // 未使能、反馈未就绪，或正在等待反馈稳定
    YAW_HOME_SEEK,     // 朝配置的机械中心归中，暂时屏蔽正常摇杆/视觉目标
    YAW_HOME_READY,    // 归中完成，冻结IMU零位并放行正常控制
} GimbalYawHomeState;

typedef struct
{
    uint16_t center_ecd;          // 机械零位编码器值，由robot_def.h配置
    float encoder_to_imu_dir;     // 编码器递增与IMU yaw递增同向为+1，否则-1
    uint16_t tolerance_ecd;       // 归中完成容差，直接用编码器格数比较，不转角度
    float start_delay_ms;         // 有效反馈和正常使能持续多久后开始归中
    float settle_ms;              // 编码器进入容差范围的连续保持时间
} GimbalYawHomeConfig;

typedef struct
{
    GimbalYawHomeState state;
    float imu_zero_deg;           // 原始IMU中对应机械中心的角度；READY后冻结
    float feedback_deg;           // 上报的相对零位角度，不替代电机1kHz原始IMU反馈
    uint32_t wait_since_ms;
    uint32_t settled_since_ms;
    uint8_t waiting;
    uint8_t settling;
} GimbalYawHome;

/* 单圈显示/视觉角差转换；正常电机位置闭环仍保留多圈角度。 */
static inline float GimbalYawWrapDegrees(float angle)
{
    angle = fmodf(angle, 360.0f);
    if (angle > 180.0f) angle -= 360.0f;
    if (angle < -180.0f) angle += 360.0f;
    return angle;
}

/* 从center指向ecd的最短单圈差值，正确处理8191/0边界。
 * 正差表示编码器在零位正方向；实际IMU方向另乘encoder_to_imu_dir。 */
static inline int32_t GimbalYawEncoderDelta(uint16_t ecd, uint16_t center)
{
    int32_t delta = (int32_t)ecd - (int32_t)center;
    if (delta > 4096) delta -= 8192;
    if (delta < -4096) delta += 8192;
    return delta;
}

/* 只更新状态和坐标，不直接启停电机，便于主机回归测试。
 * SEEK时imu_zero跟随编码器误差，用原有IMU串级环完成机械归中。
 * READY后必须先返回，禁止再次用编码器改写imu_zero，否则底盘转动时
 * 目标会跟着IMU一起变，造成“没有自稳”。 */
static inline void GimbalYawHomeUpdate(GimbalYawHome *home,
                                       const GimbalYawHomeConfig *config,
                                       uint32_t now_ms, uint8_t active,
                                       uint8_t feedback_valid, uint16_t ecd,
                                       float imu_yaw_deg, float gyro_rad_s)
{
    if (home->state == YAW_HOME_READY)
    {
        home->feedback_deg = imu_yaw_deg - home->imu_zero_deg;
        return;
    }

    if (!active || !feedback_valid || ecd >= 8192u ||
        !isfinite(imu_yaw_deg) || !isfinite(gyro_rad_s))
    {
        home->state = YAW_HOME_WAIT;
        home->waiting = home->settling = 0u;
        return;
    }

    int32_t delta = GimbalYawEncoderDelta(ecd, config->center_ecd);
    /* delta始终是电机原始编码器坐标，只在这里乘一次encoder_to_imu_dir。
     * SEEK目标为imu_zero，故本次更新时位置误差为：
     *   imu_zero - imu_yaw = -delta * (360/8192) * encoder_to_imu_dir。
     * 原始IMU反馈、下方对称容差及机械中心都不再取反；否则重复改变归中方向。
     * 最终驱动符号由gimbal.c的电机配置在PID之后处理。
     * 注意：此等式只说明更新瞬间的位置误差，运动中的陀螺反馈和微分项仍参与控制。 */
    home->feedback_deg = (float)delta * (360.0f / 8192.0f) * config->encoder_to_imu_dir;
    home->imu_zero_deg = imu_yaw_deg - home->feedback_deg;

    if (home->state == YAW_HOME_WAIT)
    {
        if (!home->waiting)
        {
            home->waiting = 1u;
            home->wait_since_ms = now_ms;
        }
        if (now_ms - home->wait_since_ms < config->start_delay_ms)
            return;
        home->state = YAW_HOME_SEEK;
    }

    if (delta >= -(int32_t)config->tolerance_ecd &&
        delta <= (int32_t)config->tolerance_ecd)
    {
        if (!home->settling)
        {
            home->settling = 1u;
            home->settled_since_ms = now_ms;
        }
        if (now_ms - home->settled_since_ms >= config->settle_ms)
        {
            /* 保留残余编码器误差补偿：零位仍严格对应配置的机械中心，
             * 不能把容差内当前任意一格直接重新定义为0度。 */
            home->state = YAW_HOME_READY;
        }
    }
    else
        home->settling = 0u;

    // 按要求取消超时停止。未达标继续归中，急停/离线仍会由调用方停止电机。
}

/* 世界系yaw零点平移：q_centered = Rz(-zero) * q_raw。
 * 支持原地运算，保持pitch/roll和四元数模长；机体系gyro不用旋转。 */
static inline void GimbalYawCenterQuaternion(float q[4], float zero_deg)
{
    float half = GimbalYawWrapDegrees(zero_deg) * (0.017453292519943295f * 0.5f);
    float c = cosf(half), s = sinf(half);
    float w = q[0], x = q[1], y = q[2], z = q[3];
    q[0] = c * w + s * z;
    q[1] = c * x + s * y;
    q[2] = c * y - s * x;
    q[3] = c * z - s * w;
}

/* 来源ef61d93原为一组四路；现默认11路，前四路定义保持一致。
 * 一次选择一个轴，不可同时调用两个发送函数。
 * 0=关闭电机PID波形(恢复CMD原视觉波形)，1=pitch，2=yaw。
 * 修改后重新编译；两个轴均输出：位置目标deg、位置反馈deg、
 * 速度目标rad/s、速度反馈rad/s；拨盘模式和通道表见JScope_RTT_使用说明.md。
 * 默认选择拨盘，Pitch辨识宏打开时仍自动选择Pitch。 */
#define GIMBAL_JSCOPE_OFF   0
#define GIMBAL_JSCOPE_PITCH 1
#define GIMBAL_JSCOPE_YAW   2
/* Pitch台架/辨识测试默认关闭，恢复遥控器左下档的正常pitch控制。 */
#ifndef GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
#if 0 /* 来源2026-11-28台架测试配置：原默认开启开环扫频，测试结束后停用。 */
#define GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE 1
#endif
/* 来源2026-11-28台架测试配置：测试结束后关闭，左下档回到遥控器pitch目标。 */
#define GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE 0
#endif
#ifndef GIMBAL_PITCH_OPEN_LOOP_AMPLITUDE_CODE
#define GIMBAL_PITCH_OPEN_LOOP_AMPLITUDE_CODE 1500.0f
#endif
/* Pitch闭环测试只覆盖左下机械保持模式的pitch目标。
 * 前馈独立开关作用于正常pitch轨迹，归中/重置保持原路径；详见同目录测试说明。 */
#ifndef GIMBAL_PITCH_IDENTIFY_ENABLE
#if 0 /* 来源04a05d5：旧默认在开环关闭时自动启用闭环正弦辨识，测试结束后停用。 */
#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
#define GIMBAL_PITCH_IDENTIFY_ENABLE 0
#else
#define GIMBAL_PITCH_IDENTIFY_ENABLE 1 // 闭环正弦辨识，输出兼容yaw辨识的前四路
#endif
#endif
#define GIMBAL_PITCH_IDENTIFY_ENABLE 0
#endif
#ifndef GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
#if 0 /* 来源2026-11-28辨识配置：原默认自动扫频，辨识结束后停用。 */
#define GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE 1
#endif
#define GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE 0 // 测试结束后关闭自动扫频
#endif
#ifndef GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
#if !GIMBAL_PITCH_IDENTIFY_ENABLE || !GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
#define GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE 0
#else /* 来源04a05d5后的工作区默认开启分姿态，仅在闭环扫频有入口时生效。 */
#define GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE 1 // 默认一次完成下20..上10度的分姿态辨识
#endif
#endif
#ifndef GIMBAL_PITCH_PID_TEST_ENABLE
#if 0 /* 来源04a05d5：旧默认在开环关闭时自动启用闭环PID测试，测试结束后停用。 */
#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
#define GIMBAL_PITCH_PID_TEST_ENABLE 0
#else
#define GIMBAL_PITCH_PID_TEST_ENABLE 1
#endif
#endif
#define GIMBAL_PITCH_PID_TEST_ENABLE 0
#endif
#ifndef GIMBAL_PITCH_SPEED_FF_ENABLE
#define GIMBAL_PITCH_SPEED_FF_ENABLE 1 // 阶段一启用目标速度(rad/s)直通速度环参考
#endif
#ifndef GIMBAL_PITCH_VOLTAGE_FF_ENABLE
#define GIMBAL_PITCH_VOLTAGE_FF_ENABLE 1 // 输出侧Kv*目标速度
#endif
#ifndef GIMBAL_PITCH_ACC_FF_ENABLE
#define GIMBAL_PITCH_ACC_FF_ENABLE 0 // 输出侧Ka*目标加速度
#endif
#ifndef GIMBAL_PITCH_PID_TEST_WAVE
#if GIMBAL_PITCH_IDENTIFY_ENABLE
#define GIMBAL_PITCH_PID_TEST_WAVE 2
#else
#define GIMBAL_PITCH_PID_TEST_WAVE 1 // 1=往复阶跃(仍限速/限加速度)，2=正弦
#endif
#endif
#define GIMBAL_PITCH_PID_TEST_CENTER_DEG 0.0f
#define GIMBAL_PITCH_IDENTIFY_CENTER_DEG -5.0f // 辨识中心；低频覆盖-20..+10deg
#define GIMBAL_PITCH_PID_TEST_AMPLITUDE_DEG 2.0f
#define GIMBAL_PITCH_PID_TEST_PERIOD_MS 4000u
#define GIMBAL_PITCH_PID_TEST_SETTLE_MS 2000u
/* 来源2026-11-27辨识固件：旧版13周期数据有效周期偏少，保留供对照。 */
#if 0
#define GIMBAL_PITCH_IDENTIFY_CYCLES_PER_FREQUENCY 13u
#endif
#define GIMBAL_PITCH_IDENTIFY_CYCLES_PER_FREQUENCY 20u // 前2周期稳定，分析剔除首2尾1后保留17周期
#define GIMBAL_PITCH_PID_TEST_GUARD_DEG 28.0f // 实际角接近±30°前锁存退出激励并回中心
#define GIMBAL_PITCH_IDENTIFY_POSITIONS_DEG {-20.0f, -15.0f, -10.0f, -5.0f, 0.0f, 5.0f, 10.0f}
#define GIMBAL_PITCH_IDENTIFY_MOTOR_DIR 1.0f // 编码器速度符号需现场核对，仅用于诊断
/* 2026-11-28按用户指定启用输出侧Kv；单位code/(rad/s)，Ka仍保持关闭。 */
#define GIMBAL_PITCH_KV_CODE_PER_RAD_S 5300.0f
#define GIMBAL_PITCH_KA_CODE_PER_RAD_S2 0.0f
#define GIMBAL_PITCH_FF_ENABLE (GIMBAL_PITCH_SPEED_FF_ENABLE || \
    GIMBAL_PITCH_VOLTAGE_FF_ENABLE || GIMBAL_PITCH_ACC_FF_ENABLE)
#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE && (GIMBAL_PITCH_PID_TEST_ENABLE || GIMBAL_PITCH_IDENTIFY_ENABLE)
#error Pitch_open_loop_and_closed_loop_tests_are_mutually_exclusive
#endif
#if GIMBAL_PITCH_PID_TEST_WAVE != 1 && GIMBAL_PITCH_PID_TEST_WAVE != 2
#error Invalid_GIMBAL_PITCH_PID_TEST_WAVE
#endif
#if GIMBAL_PITCH_PID_TEST_PERIOD_MS < 2
#error GIMBAL_PITCH_PID_TEST_PERIOD_MS_must_be_at_least_2
#endif
#if GIMBAL_PITCH_IDENTIFY_ENABLE && (!GIMBAL_PITCH_PID_TEST_ENABLE || GIMBAL_PITCH_PID_TEST_WAVE != 2)
#error Pitch_identification_requires_sine_test
#endif
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE && \
    (!GIMBAL_PITCH_IDENTIFY_ENABLE || !GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE)
#error Pitch_position_identification_requires_identification
#endif
extern volatile float gimbal_pitch_kv_code_per_rad_s;
extern volatile float gimbal_pitch_ka_code_per_rad_s2;
extern volatile uint8_t gimbal_pitch_test_aborted;
/* 调试器观察用：辨识保持中位时可直接判断是哪一层条件未满足。 */
typedef struct
{
    uint8_t requested;             // 1=归中完成、机械模式、反馈在线
    uint8_t active;                // 1=测试时序正在运行
    uint8_t aborted;               // 1=实际角达到±28°保护阈值
    uint8_t mode;                  // 当前 gimbal_mode，GIMBAL_MECHANICAL_MODE 通常为2
    uint8_t home_controls_motors;  // 1=Yaw仍在上电归中，Pitch不会激励
    uint8_t feedback_online;       // Pitch反馈在线
    uint8_t yaw_home_state;        // 0 WAIT，1 SEEK，2 READY
    uint8_t frequency_index;       // 当前频点0..4，完成时为5
    uint8_t sweep_done;            // 1=全部频点已完成，保持中心
    uint8_t position_index;        // 分姿态辨识：0..6对应下20..上10度
    uint8_t position_count;        // 分姿态辨识总姿态数；普通辨识为0
    uint8_t reserved[1];
    uint32_t elapsed_ms;           // 本次测试进入后的经过时间
    float frequency_hz;            // 当前辨识频率；0表示准备、完成或中止
    float position_center_deg;     // 当前分姿态中心；普通辨识为原中心
    float target_deg;               // 当前辨识目标
    float angle_deg;                // 当前Pitch角度反馈
} GimbalPitchTestDebug;
extern volatile GimbalPitchTestDebug gimbal_pitch_test_debug;

/* 来源2183549：原固定选择yaw；测试宏打开时自动选择pitch，关闭恢复原选择。
 * LOADER由ShootInit在拨盘电机初始化后注册采样回调。 */
#define GIMBAL_JSCOPE_LOADER 3
#ifndef GIMBAL_JSCOPE_AXIS
#if GIMBAL_PITCH_PID_TEST_ENABLE || GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE
#define GIMBAL_JSCOPE_AXIS GIMBAL_JSCOPE_PITCH
#else
#define GIMBAL_JSCOPE_AXIS GIMBAL_JSCOPE_LOADER
#endif
#endif
#if GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE && GIMBAL_JSCOPE_AXIS != GIMBAL_JSCOPE_PITCH
#error Pitch_open_loop_test_requires_Pitch_JScope
#endif

/* Yaw角加速度前馈：速度PID输出之后相加，最终仍服从原驱动命令上限。
 * 当前倍率无量纲，名义换算系数见robot_def.h，调试器可写。
 * 速度目标的1倍直通与电压域的Kv换算是不同的注入位置。 */
extern volatile float gimbal_yaw_acc_ff_k;
extern volatile float gimbal_yaw_voltage_ff_k;
extern volatile float gimbal_yaw_friction_ff_k;

#if GIMBAL_JSCOPE_AXIS != GIMBAL_JSCOPE_OFF && \
    GIMBAL_JSCOPE_AXIS != GIMBAL_JSCOPE_PITCH && \
    GIMBAL_JSCOPE_AXIS != GIMBAL_JSCOPE_YAW && \
    GIMBAL_JSCOPE_AXIS != GIMBAL_JSCOPE_LOADER
#error Invalid GIMBAL_JSCOPE_AXIS
#endif

/* 供电机任务在DJIMotorControl之后调用，读取最近计算的PID Ref/Measure。
 * GimbalInit按GIMBAL_JSCOPE_AXIS注册其中一个，其他任务不要重复调用。 */
void GimbalJScopeSendPitch(void);
void GimbalJScopeSendYaw(void);

/**
 * @brief 初始化云台,会被RobotInit()调用
 *
 */
void GimbalInit();

/**
 * @brief 云台任务
 *
 */
void GimbalTask();

uint8_t GimbalFeedbackOnline(void); // 本地电机反馈是否真实在线，与归中状态分开。
#endif // GIMBAL_H

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#ifndef GIMBAL_H
#define GIMBAL_H

#include <math.h>
#include <stdint.h>

/* Yaw上电归中状态。READY后编码器不再更新零位，转为IMU自稳。
 * 不设置超时故障：电机晚于开发板上电会停留WAIT，有反馈后继续。
 * 急停/电机离线的停止由gimbal.c处理，不受取消超时的影响。 */
typedef enum
{
    YAW_HOME_WAIT = 0, // 未使能、反馈未就绪，或正在等待反馈稳定
    YAW_HOME_SEEK,     // 朝编码器2600归中，暂时屏蔽正常摇杆/视觉目标
    YAW_HOME_READY,    // 归中完成，冻结IMU零位并放行正常控制
} GimbalYawHomeState;

typedef struct
{
    uint16_t center_ecd;          // 机械零位编码器值，当前2600
    float encoder_to_imu_dir;     // 编码器递增与IMU yaw递增同向为+1，否则-1
    uint16_t tolerance_ecd;       // 归中完成容差，直接用编码器格数比较，不转角度
    float start_delay_ms;         // 有效反馈和正常使能持续多久后开始归中
    float settle_ms;              // 编码器进入容差范围的连续保持时间
} GimbalYawHomeConfig;

typedef struct
{
    GimbalYawHomeState state;
    float imu_zero_deg;           // 原始IMU中对应编码器2600的角度；READY后冻结
    float feedback_deg;           // 上报的相对零位角度，不替代电机1kHz原始IMU反馈
    float wait_since_ms;
    float settled_since_ms;
    uint8_t waiting;
    uint8_t settling;
} GimbalYawHome;

/* 单圈显示/视觉角差转换；正常电机位置闭环仍保留多圈角度。 */
static inline float GimbalYawWrapDegrees(float angle)
{
    angle = fmodf(angle, 360.0f);
    if (angle > 180.0f) angle -= 360.0f;
    if (angle < -180.0f) angle += 360.0f;
    return angle;
}

/* 从center指向ecd的最短单圈差值，正确处理8191/0边界。
 * 正差表示编码器在零位正方向；实际IMU方向另乘encoder_to_imu_dir。 */
static inline int32_t GimbalYawEncoderDelta(uint16_t ecd, uint16_t center)
{
    int32_t delta = (int32_t)ecd - (int32_t)center;
    if (delta > 4096) delta -= 8192;
    if (delta < -4096) delta += 8192;
    return delta;
}

/* 只更新状态和坐标，不直接启停电机，便于主机回归测试。
 * SEEK时imu_zero跟随编码器误差，用原有IMU串级环完成机械归中。
 * READY后必须先返回，禁止再次用编码器改写imu_zero，否则底盘转动时
 * 目标会跟着IMU一起变，造成“没有自稳”。 */
static inline void GimbalYawHomeUpdate(GimbalYawHome *home,
                                       const GimbalYawHomeConfig *config,
                                       float now_ms, uint8_t active,
                                       uint8_t feedback_valid, uint16_t ecd,
                                       float imu_yaw_deg, float gyro_rad_s)
{
    if (home->state == YAW_HOME_READY)
    {
        home->feedback_deg = imu_yaw_deg - home->imu_zero_deg;
        return;
    }

    if (!active || !feedback_valid || ecd >= 8192u ||
        !isfinite(imu_yaw_deg) || !isfinite(gyro_rad_s))
    {
        home->state = YAW_HOME_WAIT;
        home->waiting = home->settling = 0u;
        return;
    }

    int32_t delta = GimbalYawEncoderDelta(ecd, config->center_ecd);
    /* delta始终是电机原始编码器坐标，只在这里乘一次encoder_to_imu_dir。
     * SEEK目标为imu_zero，故本次更新时位置误差为：
     *   imu_zero - imu_yaw = -delta * (360/8192) * encoder_to_imu_dir。
     * 原始IMU反馈、下方对称容差及2600中心都不再取反；否则重复改变归中方向。
     * 最终驱动符号由gimbal.c的电机配置在PID之后处理。
     * 注意：此等式只说明更新瞬间的位置误差，运动中的陀螺反馈和微分项仍参与控制。 */
    home->feedback_deg = (float)delta * (360.0f / 8192.0f) * config->encoder_to_imu_dir;
    home->imu_zero_deg = imu_yaw_deg - home->feedback_deg;

    if (home->state == YAW_HOME_WAIT)
    {
        if (!home->waiting)
        {
            home->waiting = 1u;
            home->wait_since_ms = now_ms;
        }
        if (now_ms - home->wait_since_ms < config->start_delay_ms)
            return;
        home->state = YAW_HOME_SEEK;
    }

    if (delta >= -(int32_t)config->tolerance_ecd &&
        delta <= (int32_t)config->tolerance_ecd)
    {
        if (!home->settling)
        {
            home->settling = 1u;
            home->settled_since_ms = now_ms;
        }
        if (now_ms - home->settled_since_ms >= config->settle_ms)
        {
            /* 保留残余编码器误差补偿：零位仍严格对应2600，
             * 不能把容差内当前任意一格直接重新定义为0度。 */
            home->state = YAW_HOME_READY;
        }
    }
    else
        home->settling = 0u;

    // 按要求取消超时停止。未达标继续归中，急停/离线仍会由调用方停止电机。
}

/* 世界系yaw零点平移：q_centered = Rz(-zero) * q_raw。
 * 支持原地运算，保持pitch/roll和四元数模长；机体系gyro不用旋转。 */
static inline void GimbalYawCenterQuaternion(float q[4], float zero_deg)
{
    float half = GimbalYawWrapDegrees(zero_deg) * (0.017453292519943295f * 0.5f);
    float c = cosf(half), s = sinf(half);
    float w = q[0], x = q[1], y = q[2], z = q[3];
    q[0] = c * w + s * z;
    q[1] = c * x + s * y;
    q[2] = c * y - s * x;
    q[3] = c * z - s * w;
}

/* JScope只有一组四通道：一次选择一个轴，不可同时调用两个发送函数。
 * 0=关闭电机PID波形(恢复CMD原视觉波形)，1=pitch，2=yaw。
 * 修改后重新编译；两个轴均输出：位置目标deg、位置反馈deg、
 * 速度目标rad/s、速度反馈rad/s。当前选择yaw。 */
#define GIMBAL_JSCOPE_OFF   0
#define GIMBAL_JSCOPE_PITCH 1
#define GIMBAL_JSCOPE_YAW   2
#define GIMBAL_JSCOPE_AXIS GIMBAL_JSCOPE_YAW

#if GIMBAL_JSCOPE_AXIS != GIMBAL_JSCOPE_OFF && \
    GIMBAL_JSCOPE_AXIS != GIMBAL_JSCOPE_PITCH && \
    GIMBAL_JSCOPE_AXIS != GIMBAL_JSCOPE_YAW
#error Invalid GIMBAL_JSCOPE_AXIS
#endif

/* 供电机任务在DJIMotorControl之后调用，读取最近计算的PID Ref/Measure。
 * GimbalInit按GIMBAL_JSCOPE_AXIS注册其中一个，其他任务不要重复调用。 */
void GimbalJScopeSendPitch(void);
void GimbalJScopeSendYaw(void);

/**
 * @brief 初始化云台,会被RobotInit()调用
 *
 */
void GimbalInit();

/**
 * @brief 云台任务
 *
 */
void GimbalTask();

uint8_t GimbalFeedbackOnline(void); // 本地电机反馈是否真实在线，与归中状态分开。
#endif // GIMBAL_H
#endif
