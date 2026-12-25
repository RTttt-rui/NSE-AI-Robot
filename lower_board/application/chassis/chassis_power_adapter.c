#include "chassis_power_adapter.h"
#include "power_manager_api.h"
#include "string.h"
#include "FreeRTOS.h"
#include "task.h"

static DJIMotorInstance *chassis_power_motor[CHASSIS_POWER_MOTOR_COUNT] = {0};
static float chassis_power_ref_aps[CHASSIS_POWER_MOTOR_COUNT] = {0};
static ChassisPowerAdapterDebug_s chassis_power_debug = {0};
static uint8_t chassis_power_ready = 0;

static float ChassisPowerAdapter_MotorRef(uint8_t index)
{
    DJIMotorInstance *motor = chassis_power_motor[index];
    /* 来源d8132b8旧值是最新发布引用；PID计算后若CMD再次更新，它尚未在本周期执行。
     * 当前按速度PID实际Ref分配功率，与本周期电流输出对应。四轮没有额外速度前馈。 */
#if 0
    float ref = chassis_power_ref_aps[index];
    if (motor && motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE) ref = -ref;
    return ref;
#else
    return motor ? motor->motor_controller.speed_PID.Ref : 0.0f;
#endif
}

static void ChassisPowerAdapter_UpdateDebug(void)
{
    /* 发布侧也必须互斥：只锁读取不能防止发布中途被切走后复制到半帧。
     * PRIMASK同样适用于RobotInit内全局关中断阶段，并完整恢复进入时状态。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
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
    __set_PRIMASK(mask);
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
    /* d8132b8旧调用：ChassisPowerAdapter_UpdateDebug(); 现仅在电机周期末发布完整快照。 */
}

void ChassisPowerAdapter_SetMotorRef(float ref_lf_aps,
                                     float ref_rf_aps,
                                     float ref_lb_aps,
                                     float ref_rb_aps)
{
    taskENTER_CRITICAL(); // 四轮目标作为一组更新，禁止电机任务在半组引用上执行PID。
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

    taskEXIT_CRITICAL();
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
        /* 来源a61df64：掉线或已停机的电机不再向功率分配器上报误差，避免抢占在线轮子预算。 */
        if (motor->stop_flag == MOTOR_STOP || (motor->daemon != 0 && !DaemonIsOnline(motor->daemon)))
            ChassisPower_UpdateError(i, 0.0f);
        else
            ChassisPower_UpdateError(i, ChassisPowerAdapter_MotorRef(i) - motor->measure.speed_aps);
#endif
    }

    /* d8132b8旧调用：ChassisPowerAdapter_UpdateDebug(); 当前统一由LimitCurrent发布。 */
}

void ChassisPowerAdapter_LimitCurrent(void)
{
    if (!chassis_power_ready)
        return;

    ChassisPowerAdapter_UpdateError(); // 唯一运行时权重写入点，与1kHz功率分配同周期。
    ChassisPower_Update();
    ChassisPowerAdapter_UpdateDebug();
}

float ChassisPowerAdapter_GetPredictPower(void)
{
    /* d8132b8旧调用：ChassisPowerAdapter_UpdateDebug(); getter现只读最近完整周期。 */
    return chassis_power_debug.predict_power_w;
}

float ChassisPowerAdapter_GetActualPower(void)
{
    return chassis_power_debug.actual_power_w;
}

float ChassisPowerAdapter_GetLimit(void)
{
    /* 来源d8132b8：刷新全快照后读取缓存值；现直接读取原子float总限额，避免多写者。 */
#if 0
    ChassisPowerAdapter_UpdateDebug();
    return chassis_power_debug.power_limit_w;
#else
    return ChassisPower_GetLimit();
#endif
}

uint8_t ChassisPowerAdapter_IsReady(void)
{
    return chassis_power_ready;
}

const ChassisPowerAdapterDebug_s *ChassisPowerAdapter_GetDebug(void)
{
    return &chassis_power_debug;
}

void ChassisPowerAdapter_GetSnapshot(ChassisPowerAdapterDebug_s *snapshot)
{
    if (!snapshot) return;
    taskENTER_CRITICAL();
    *snapshot = chassis_power_debug;
    taskEXIT_CRITICAL();
}

/* 来源d8132b8旧getter：读取时重写全局调试结构。停用原因：跨任务多写者与半帧观测。
 * 当前实现位于上方，周期发布并通过GetSnapshot复制。 */
#if 0 /* CHASSIS_POWER_DEBUG_GETTERS_D8132B8 */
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

const ChassisPowerAdapterDebug_s *ChassisPowerAdapter_GetDebug(void)
{
    ChassisPowerAdapter_UpdateDebug();
    return &chassis_power_debug;
}
#endif
