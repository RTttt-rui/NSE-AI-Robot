#include "chassis_jscope.h"

#if CHASSIS_JSCOPE_ENABLE
#include "chassis.h"
#include "chassis_power_adapter.h"
#include "navigation_usart.h"
#include "bsp_jscope.h"
#include "bsp_dwt.h"
#include "FreeRTOS.h"
#include "task.h"

extern DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;

static ChassisJScopeCommand_s observed_command = {.zero_force = 1};

void ChassisJScopeUpdateCommand(const ChassisJScopeCommand_s *command)
{
    if (!command) return;
    taskENTER_CRITICAL();
    observed_command = *command;
    taskEXIT_CRITICAL();
}

void ChassisJScopeSample(void)
{
    static unsigned divider;
    if (++divider < RTT_MONITOR_SAMPLE_DIVIDER) return;
    divider = 0;
    uint32_t timestamp_us = (uint32_t)DWT_GetTimeline_us();
    Navigation_Debug_s navigation;
    NavigationUSARTGetDebug(&navigation);
    ChassisJScopeCommand_s command;
    ChassisVelocityDebug_s velocity;
    taskENTER_CRITICAL();
    command = observed_command;
    velocity = chassis_velocity_debug;
    taskEXIT_CRITICAL();

    uint32_t status = (uint32_t)navigation.command.status & 15u;
    if (navigation.online) status |= 1u << 4;
    if (command.navigation_selected) status |= 1u << 5;
    if (command.zero_force) status |= 1u << 6;
    if (command.remote_online) status |= 1u << 7;
    if (command.local_enabled) status |= 1u << 8;
    if (command.yaw_ready) status |= 1u << 9;
    if (velocity.valid) status |= 1u << 10;

    ChassisPowerAdapterDebug_s power_snapshot;
    ChassisPowerAdapter_GetSnapshot(&power_snapshot);
    const ChassisPowerAdapterDebug_s *power = &power_snapshot;
    /* vx/vy统一成与ROS导航输入可直接比较的符号；只对显示副本取反。 */
#if RTT_MONITOR_MODE == RTT_MONITOR_NAVIGATION
    const float signals[11] = {
        navigation.command.vx, navigation.command.vy,
        command.zero_force ? 0.0f : -command.vx_mm_s * 0.001f,
        command.zero_force ? 0.0f : -command.vy_mm_s * 0.001f,
        velocity.valid ? -velocity.body.vx_mm_s * 0.001f : 0.0f,
        velocity.valid ? -velocity.body.vy_mm_s * 0.001f : 0.0f,
        navigation.has_valid_frame ? (float)navigation.age_ms : -1.0f,
        (float)navigation.interval_ms,
        (float)navigation.command.error_count,
        power->predict_power_w,
        (float)status,
    };
#elif RTT_MONITOR_MODE == RTT_MONITOR_CHASSIS_WHEEL
    DJIMotorInstance *wheels[4] = {motor_lf, motor_rf, motor_lb, motor_rb};
    DJIMotorInstance *motor = wheels[RTT_MONITOR_WHEEL];
    if (!motor) return;
    const ChassisPowerMotorDebug_s *wheel = &power->motor[RTT_MONITOR_WHEEL];
    const float signals[11] = {
        wheel->motor_target_speed_aps, wheel->actual_speed_aps,
        motor->motor_controller.speed_PID.Err, motor->motor_controller.speed_PID.Output,
        motor->runtime.target_current, motor->output_current, (float)motor->measure.real_current,
        wheel->power_budget_w, wheel->predict_power_w, wheel->predict_power_after_w, (float)status,
    };
#elif RTT_MONITOR_MODE == RTT_MONITOR_CHASSIS_ALL
    float signals[11];
    for (unsigned i = 0; i < 4; ++i)
    {
        signals[2*i] = power->motor[i].motor_target_speed_aps;
        signals[2*i+1] = power->motor[i].actual_speed_aps;
    }
    signals[8] = power->predict_power_w;
    signals[9] = power->power_limit_w;
    signals[10] = (float)status;
#else /* RTT_MONITOR_NAVIGATION_LINK：把11路全部用于导航接收/授权诊断 */
    const float signals[11] = {
        navigation.command.vx, navigation.command.vy,
        command.zero_force ? 0.0f : -command.vx_mm_s * 0.001f,
        command.zero_force ? 0.0f : -command.vy_mm_s * 0.001f,
        navigation.has_valid_frame ? (float)navigation.age_ms : -1.0f,
        (float)navigation.interval_ms,
        (float)navigation.command.frame_count,
        (float)navigation.command.error_count,
        (float)navigation.command.status, (float)navigation.online, (float)status,
    };
    (void)power; // 接收链路模式不占通道显示功率，但快照仍由同一采样入口获取。
#endif
    (void)JScopeSendSample(timestamp_us, signals);
}
#endif
