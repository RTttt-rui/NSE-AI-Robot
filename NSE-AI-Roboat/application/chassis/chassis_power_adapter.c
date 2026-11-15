#include "chassis_power_adapter.h"
#include "power_manager_api.h"
#include "string.h"

static DJIMotorInstance *chassis_power_motor[CHASSIS_POWER_MOTOR_COUNT] = {0};
static float chassis_power_ref_aps[CHASSIS_POWER_MOTOR_COUNT] = {0};
static ChassisPowerAdapterDebug_s chassis_power_debug = {0};
static uint8_t chassis_power_ready = 0;

static float ChassisPowerAdapter_MotorRef(uint8_t index)
{
    DJIMotorInstance *motor = chassis_power_motor[index];
    float ref = chassis_power_ref_aps[index];
    if (motor && motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE) ref = -ref;
    return ref;
}

static void ChassisPowerAdapter_UpdateDebug(void)
{
    float actual_power_w = 0.0f;

    for (uint8_t i = 0; i < CHASSIS_POWER_MOTOR_COUNT; i++)
    {
        DJIMotorInstance *motor = chassis_power_motor[i];
        ChassisPowerMotorDebug_s *debug = &chassis_power_debug.motor[i];

        debug->target_speed_aps = chassis_power_ref_aps[i];

        if (motor == 0)
            continue;

        debug->actual_speed_aps = motor->measure.speed_aps;
        /* 来源7938118旧误差停用；当前和速度PID采用同一转子坐标。 */
#if 0
        debug->speed_error_aps = chassis_power_ref_aps[i] - motor->measure.speed_aps;
#else
        debug->motor_target_speed_aps = ChassisPowerAdapter_MotorRef(i);
        debug->speed_error_aps = debug->motor_target_speed_aps - motor->measure.speed_aps;
#endif
        debug->actual_current_raw = (float)motor->measure.real_current;
        debug->actual_current_a = motor->power_data.current_a;
        debug->electrical_power_w = motor->power_data.electrical_power_w;
        debug->predict_power_w = motor->power_data.predict_power_w;
        debug->predict_power_after_w = motor->power_data.predict_power_after_w;
        debug->power_budget_w = motor->power_data.power_budget_w;

        actual_power_w += motor->power_data.electrical_power_w;
    }

    chassis_power_debug.predict_power_w = ChassisPower_GetPredictPower();
    chassis_power_debug.actual_power_w = actual_power_w;
    chassis_power_debug.power_limit_w = ChassisPower_GetLimit();
}

void ChassisPowerAdapter_Init(DJIMotorInstance *motor_lf,
                              DJIMotorInstance *motor_rf,
                              DJIMotorInstance *motor_lb,
                              DJIMotorInstance *motor_rb)
{
    memset(chassis_power_ref_aps, 0, sizeof(chassis_power_ref_aps));
    memset(&chassis_power_debug, 0, sizeof(chassis_power_debug));

    chassis_power_motor[CHASSIS_POWER_LF] = motor_lf;
    chassis_power_motor[CHASSIS_POWER_RF] = motor_rf;
    chassis_power_motor[CHASSIS_POWER_LB] = motor_lb;
    chassis_power_motor[CHASSIS_POWER_RB] = motor_rb;

    ChassisPower_Init(motor_lf, motor_rf, motor_lb, motor_rb);
    chassis_power_ready = 1;
    ChassisPowerAdapter_UpdateDebug();
}

void ChassisPowerAdapter_SetLimit(float power_limit_w)
{
    if (!chassis_power_ready)
        return;

    ChassisPower_SetLimit(power_limit_w);
    ChassisPowerAdapter_UpdateDebug();
}

void ChassisPowerAdapter_SetMotorRef(float ref_lf_aps,
                                     float ref_rf_aps,
                                     float ref_lb_aps,
                                     float ref_rb_aps)
{
    chassis_power_ref_aps[CHASSIS_POWER_LF] = ref_lf_aps;
    chassis_power_ref_aps[CHASSIS_POWER_RF] = ref_rf_aps;
    chassis_power_ref_aps[CHASSIS_POWER_LB] = ref_lb_aps;
    chassis_power_ref_aps[CHASSIS_POWER_RB] = ref_rb_aps;

    if (chassis_power_motor[CHASSIS_POWER_LF] != 0)
        DJIMotorSetRef(chassis_power_motor[CHASSIS_POWER_LF], ref_lf_aps);
    if (chassis_power_motor[CHASSIS_POWER_RF] != 0)
        DJIMotorSetRef(chassis_power_motor[CHASSIS_POWER_RF], ref_rf_aps);
    if (chassis_power_motor[CHASSIS_POWER_LB] != 0)
        DJIMotorSetRef(chassis_power_motor[CHASSIS_POWER_LB], ref_lb_aps);
    if (chassis_power_motor[CHASSIS_POWER_RB] != 0)
        DJIMotorSetRef(chassis_power_motor[CHASSIS_POWER_RB], ref_rb_aps);

    ChassisPowerAdapter_UpdateDebug();
}

void ChassisPowerAdapter_UpdateError(void)
{
    if (!chassis_power_ready)
        return;

    for (uint8_t i = 0; i < CHASSIS_POWER_MOTOR_COUNT; i++)
    {
        DJIMotorInstance *motor = chassis_power_motor[i];
        if (motor == 0)
            continue;

        /* 来源7938118旧权重输入保留；避免反向电机到达目标仍分配虚假的大误差预算。 */
#if 0
        ChassisPower_UpdateError(i, chassis_power_ref_aps[i] - motor->measure.speed_aps);
#else
        ChassisPower_UpdateError(i, ChassisPowerAdapter_MotorRef(i) - motor->measure.speed_aps);
#endif
    }

    ChassisPowerAdapter_UpdateDebug();
}

void ChassisPowerAdapter_LimitCurrent(void)
{
    if (!chassis_power_ready)
        return;

    ChassisPower_Update();
    ChassisPowerAdapter_UpdateDebug();
}

float ChassisPowerAdapter_GetPredictPower(void)
{
    ChassisPowerAdapter_UpdateDebug();
    return chassis_power_debug.predict_power_w;
}

float ChassisPowerAdapter_GetActualPower(void)
{
    ChassisPowerAdapter_UpdateDebug();
    return chassis_power_debug.actual_power_w;
}

float ChassisPowerAdapter_GetLimit(void)
{
    ChassisPowerAdapter_UpdateDebug();
    return chassis_power_debug.power_limit_w;
}

uint8_t ChassisPowerAdapter_IsReady(void)
{
    return chassis_power_ready;
}

const ChassisPowerAdapterDebug_s *ChassisPowerAdapter_GetDebug(void)
{
    ChassisPowerAdapter_UpdateDebug();
    return &chassis_power_debug;
}
