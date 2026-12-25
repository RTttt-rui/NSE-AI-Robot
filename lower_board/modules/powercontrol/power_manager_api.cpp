/**
 * @file power_manager_api.cpp
 * @brief C++桥接实现 — 将power_manager的MotorPower/ChassisPowerManager适配到C框架
 *
 * M3508电机模型参数来自Fitting.py拟合,原始电流换算比例 = 16384/20 = 819.2
 * 如果你对M3508重新拟合了数据,请更新下面m3508_fitting中的6个k值
 */

#include "power_manager_api.h"
#include "power_manager.h"
#include <cmath>
#include "runtime_support.h"
#include "FreeRTOS.h"           // pvPortMalloc / vPortFree

// ==================== M3508 电机功率模型拟合参数 ====================
// Fitting.py 实测最小二乘拟合，R²=0.999
// 模型: P = k0 + k1*I + k2*W + k3*I*W + k4*I² + k5*W²  (I=A, W=RPM)
static const motor_power_init_t m3508_fitting = {
    .k0 = 0.396020,         // 静态偏置(电调+电机待机)
    .k1 =  -0.876695,        // 电流线性项
    .k2 =  0.000658,           // 转速线性项(≈0)
    .k3 = 0.002544,       // I*W 机械输出功率
    .k4 = 0.285062,         // I² 铜损（绕组发热）
    .k5 = -0.000000,           // W² 铁损+摩擦(≈0)
    .real_current_conversion = 819.2  // M3508: 16384映射20A
};

// ==================== 全局实例 ====================
static MotorPower *motor_power[4] = {nullptr};
static ChassisPowerManager *chassis_pm = nullptr;
static DJIMotorInstance *chassis_motors[4] = {nullptr};

// 默认功率上限80W（裁判系统未就绪时使用）
static float total_power_limit_w = 80.0f;

// ==================== C接口实现 ====================

void ChassisPower_Init(DJIMotorInstance *motor_lf, DJIMotorInstance *motor_rf,
                       DJIMotorInstance *motor_lb, DJIMotorInstance *motor_rb)
{
    chassis_motors[0] = motor_lf;
    chassis_motors[1] = motor_rf;
    chassis_motors[2] = motor_lb;
    chassis_motors[3] = motor_rb;

    for (int i = 0; i < 4; i++)
        motor_power[i] = new MotorPower(m3508_fitting);

    chassis_pm = new ChassisPowerManager(
        motor_power[0], motor_power[1],
        motor_power[2], motor_power[3]);
}

void ChassisPower_UpdateError(int index, float error)
{
    if (index < 0 || index > 3 || !chassis_pm) return;
    chassis_pm->updateMotorError(index, (double)error);
}

void ChassisPower_Update(void)
{
    if (!chassis_pm) return;

    // ① 用实时电流+转速更新每个电机的功率模型
    for (int i = 0; i < 4; i++)
    {
        DJIMotorInstance *m = chassis_motors[i];
        if (!m) continue;

        // 获取实际电流(原始值)和转速(°/s)
        float raw_current = (float)m->measure.real_current;
        float speed_aps   = m->measure.speed_aps;

        // 转为RPM供功率模型使用（与Fitting.py单位对齐）
        float speed_rpm = speed_aps / 6.0f;

        // 更新功率模型（用反馈数据）
        motor_power[i]->update(raw_current, speed_rpm,
                               E_disabled_predict,       // 存入feedback_power
                               E_enable_negative);       // 允许负功率
    }

    // ② 按误差比例分配功率预算
    chassis_pm->allocatePower((double)total_power_limit_w);

    // ③ 对每个电机执行功率限幅
    for (int i = 0; i < 4; i++)
    {
        DJIMotorInstance *m = chassis_motors[i];
        if (!m) continue;

        float speed_rpm = m->measure.speed_aps / 6.0f;
        double desired_current = (double)m->output_current;
        double power_limit_for_motor = motor_power[i]->power_limit;

        // limiter()会修改desired_current以遵守功率限制
        motor_power[i]->limiter(&desired_current, speed_rpm, power_limit_for_motor);

        // 写回限幅后的电流值
        m->output_current = (float)desired_current;

        // 更新电功率数据，供调试/拟合使用
        m->power_data.current_a          = m->measure.real_current / 819.2f;
        m->power_data.speed_rpm          = speed_rpm;
        m->power_data.electrical_power_w      = (float)motor_power[i]->feedback_power;
        m->power_data.predict_power_w         = (float)motor_power[i]->predict_not_limit_power;
        m->power_data.predict_power_after_w   = (float)motor_power[i]->predict_power;
        m->power_data.power_budget_w          = (float)power_limit_for_motor;
    }
}

void ChassisPower_SetLimit(float power_limit)
{
    /* 有效裁判0W也是真实限制，不能沿用上一个80W；无效输入由应用选择降级值。 */
    if (std::isfinite(power_limit) && power_limit >= 0)
        total_power_limit_w = power_limit;
}

float ChassisPower_GetPredictPower(void)
{
    if (!chassis_pm) return 0.0f;
    return (float)chassis_pm->getTotalPredictNotLimitPower();
}

float ChassisPower_GetLimit(void)
{
    return total_power_limit_w;
}

// ==================== 单电机功率控制 ====================
// 不经过 ChassisPowerManager 分配，直接对单个电机限幅
// 适用于摩擦轮、拨盘等独立电机，每个有自己的功率预算

static MotorPower *single_motor_power[4] = {nullptr};

void SingleMotorPower_Init(int slot)
{
    if (slot < 0 || slot > 3) return;
    if (single_motor_power[slot]) return;  // 已初始化
    single_motor_power[slot] = new MotorPower(m3508_fitting);
}

void SingleMotorPower_Limit(DJIMotorInstance *motor, int slot, float power_budget_w)
{
    if (!motor) return;
    if (slot < 0 || slot > 3) return;
    MotorPower *pm = single_motor_power[slot];
    if (!pm) return;

    float speed_rpm   = motor->measure.speed_aps / 6.0f;
    float raw_current = (float)motor->measure.real_current;

    // ① 用反馈数据更新功率模型
    pm->update(raw_current, speed_rpm,
               E_disabled_predict,   // 存为 feedback_power
               E_enable_negative);   // 允许负功率（刹车回收）

    // ② 对 PID 输出的目标电流做功率限幅
    double desired = (double)motor->output_current;
    pm->limiter(&desired, speed_rpm, (double)power_budget_w);
    motor->output_current = (float)desired;

    // ③ 更新功率数据，供调试查看
    motor->power_data.current_a          = raw_current / 819.2f;
    motor->power_data.speed_rpm          = speed_rpm;
    motor->power_data.electrical_power_w      = (float)pm->feedback_power;
    motor->power_data.predict_power_w         = (float)pm->predict_not_limit_power;
    motor->power_data.predict_power_after_w   = (float)pm->predict_power;
    motor->power_data.power_budget_w          = power_budget_w;
}

// ==================== 嵌入式C++桩函数 ====================
// arm-none-eabi-g++ 裸机环境需要手动提供

void *operator new(size_t size)
{
    void *p=pvPortMalloc(size);if(!p)NSEFaultCapture(nullptr,0,3);return p;
}

void *operator new[](size_t size)
{
    void *p=pvPortMalloc(size);if(!p)NSEFaultCapture(nullptr,0,3);return p;
}

void operator delete(void *ptr) noexcept
{
    vPortFree(ptr);
}

void operator delete(void *ptr, size_t) noexcept
{
    vPortFree(ptr);
}

void operator delete[](void *ptr) noexcept
{
    vPortFree(ptr);
}

void operator delete[](void *ptr, size_t) noexcept
{
    vPortFree(ptr);
}

// 纯虚函数桩（如果意外调用则死循环，方便调试定位）
extern "C" void __cxa_pure_virtual()
{
    while (1);
}

// libstdc++ 需要的系统调用桩
extern "C" int _kill(int pid, int sig)
{
    (void)pid; (void)sig;
    return -1;
}

extern "C" int _getpid(void)
{
    return 1;
}


/* =============================================================================
 * 历史完整源码留存（只供对照，不参与当前编译）
 * 来源：CAN2改造前提交6d6860f，原路径：NSE-AI-Roboat/modules/powercontrol/power_manager_api.cpp
 * 当前生效实现位于本文件上方。按用户要求保留过去代码，不用删除代替停用。
 * 该区是历史快照；若要恢复旧方案，需要同时核对协议、角色、接口和构建，不能单独启用。
 * ============================================================================= */
#if 0 /* NSE_LEGACY_SNAPSHOT_6D6860F_BEGIN */
/**
 * @file power_manager_api.cpp
 * @brief C++桥接实现 — 将power_manager的MotorPower/ChassisPowerManager适配到C框架
 *
 * M3508电机模型参数来自Fitting.py拟合,原始电流换算比例 = 16384/20 = 819.2
 * 如果你对M3508重新拟合了数据,请更新下面m3508_fitting中的6个k值
 */

#include "power_manager_api.h"
#include "power_manager.h"
#include "FreeRTOS.h"           // pvPortMalloc / vPortFree

// ==================== M3508 电机功率模型拟合参数 ====================
// Fitting.py 实测最小二乘拟合，R²=0.999
// 模型: P = k0 + k1*I + k2*W + k3*I*W + k4*I² + k5*W²  (I=A, W=RPM)
static const motor_power_init_t m3508_fitting = {
    .k0 = 0.396020,         // 静态偏置(电调+电机待机)
    .k1 =  -0.876695,        // 电流线性项
    .k2 =  0.000658,           // 转速线性项(≈0)
    .k3 = 0.002544,       // I*W 机械输出功率
    .k4 = 0.285062,         // I² 铜损（绕组发热）
    .k5 = -0.000000,           // W² 铁损+摩擦(≈0)
    .real_current_conversion = 819.2  // M3508: 16384映射20A
};

// ==================== 全局实例 ====================
static MotorPower *motor_power[4] = {nullptr};
static ChassisPowerManager *chassis_pm = nullptr;
static DJIMotorInstance *chassis_motors[4] = {nullptr};

// 默认功率上限80W（裁判系统未就绪时使用）
static float total_power_limit_w = 80.0f;

// ==================== C接口实现 ====================

void ChassisPower_Init(DJIMotorInstance *motor_lf, DJIMotorInstance *motor_rf,
                       DJIMotorInstance *motor_lb, DJIMotorInstance *motor_rb)
{
    chassis_motors[0] = motor_lf;
    chassis_motors[1] = motor_rf;
    chassis_motors[2] = motor_lb;
    chassis_motors[3] = motor_rb;

    for (int i = 0; i < 4; i++)
        motor_power[i] = new MotorPower(m3508_fitting);

    chassis_pm = new ChassisPowerManager(
        motor_power[0], motor_power[1],
        motor_power[2], motor_power[3]);
}

void ChassisPower_UpdateError(int index, float error)
{
    if (index < 0 || index > 3 || !chassis_pm) return;
    chassis_pm->updateMotorError(index, (double)error);
}

void ChassisPower_Update(void)
{
    if (!chassis_pm) return;

    // ① 用实时电流+转速更新每个电机的功率模型
    for (int i = 0; i < 4; i++)
    {
        DJIMotorInstance *m = chassis_motors[i];
        if (!m) continue;

        // 获取实际电流(原始值)和转速(°/s)
        float raw_current = (float)m->measure.real_current;
        float speed_aps   = m->measure.speed_aps;

        // 转为RPM供功率模型使用（与Fitting.py单位对齐）
        float speed_rpm = speed_aps / 6.0f;

        // 更新功率模型（用反馈数据）
        motor_power[i]->update(raw_current, speed_rpm,
                               E_disabled_predict,       // 存入feedback_power
                               E_enable_negative);       // 允许负功率
    }

    // ② 按误差比例分配功率预算
    chassis_pm->allocatePower((double)total_power_limit_w);

    // ③ 对每个电机执行功率限幅
    for (int i = 0; i < 4; i++)
    {
        DJIMotorInstance *m = chassis_motors[i];
        if (!m) continue;

        float speed_rpm = m->measure.speed_aps / 6.0f;
        double desired_current = (double)m->output_current;
        double power_limit_for_motor = motor_power[i]->power_limit;

        // limiter()会修改desired_current以遵守功率限制
        motor_power[i]->limiter(&desired_current, speed_rpm, power_limit_for_motor);

        // 写回限幅后的电流值
        m->output_current = (float)desired_current;

        // 更新电功率数据，供调试/拟合使用
        m->power_data.current_a          = m->measure.real_current / 819.2f;
        m->power_data.speed_rpm          = speed_rpm;
        m->power_data.electrical_power_w      = (float)motor_power[i]->feedback_power;
        m->power_data.predict_power_w         = (float)motor_power[i]->predict_not_limit_power;
        m->power_data.predict_power_after_w   = (float)motor_power[i]->predict_power;
        m->power_data.power_budget_w          = (float)power_limit_for_motor;
    }
}

void ChassisPower_SetLimit(float power_limit)
{
    if (power_limit > 0)
        total_power_limit_w = power_limit;
}

float ChassisPower_GetPredictPower(void)
{
    if (!chassis_pm) return 0.0f;
    return (float)chassis_pm->getTotalPredictNotLimitPower();
}

float ChassisPower_GetLimit(void)
{
    return total_power_limit_w;
}

// ==================== 单电机功率控制 ====================
// 不经过 ChassisPowerManager 分配，直接对单个电机限幅
// 适用于摩擦轮、拨盘等独立电机，每个有自己的功率预算

static MotorPower *single_motor_power[4] = {nullptr};

void SingleMotorPower_Init(int slot)
{
    if (slot < 0 || slot > 3) return;
    if (single_motor_power[slot]) return;  // 已初始化
    single_motor_power[slot] = new MotorPower(m3508_fitting);
}

void SingleMotorPower_Limit(DJIMotorInstance *motor, int slot, float power_budget_w)
{
    if (!motor) return;
    if (slot < 0 || slot > 3) return;
    MotorPower *pm = single_motor_power[slot];
    if (!pm) return;

    float speed_rpm   = motor->measure.speed_aps / 6.0f;
    float raw_current = (float)motor->measure.real_current;

    // ① 用反馈数据更新功率模型
    pm->update(raw_current, speed_rpm,
               E_disabled_predict,   // 存为 feedback_power
               E_enable_negative);   // 允许负功率（刹车回收）

    // ② 对 PID 输出的目标电流做功率限幅
    double desired = (double)motor->output_current;
    pm->limiter(&desired, speed_rpm, (double)power_budget_w);
    motor->output_current = (float)desired;

    // ③ 更新功率数据，供调试查看
    motor->power_data.current_a          = raw_current / 8192.0f;
    motor->power_data.speed_rpm          = speed_rpm;
    motor->power_data.electrical_power_w      = (float)pm->feedback_power;
    motor->power_data.predict_power_w         = (float)pm->predict_not_limit_power;
    motor->power_data.predict_power_after_w   = (float)pm->predict_power;
    motor->power_data.power_budget_w          = power_budget_w;
}

// ==================== 嵌入式C++桩函数 ====================
// arm-none-eabi-g++ 裸机环境需要手动提供

void *operator new(size_t size)
{
    return pvPortMalloc(size);
}

void *operator new[](size_t size)
{
    return pvPortMalloc(size);
}

void operator delete(void *ptr)
{
    vPortFree(ptr);
}

void operator delete[](void *ptr)
{
    vPortFree(ptr);
}

// 纯虚函数桩（如果意外调用则死循环，方便调试定位）
extern "C" void __cxa_pure_virtual()
{
    while (1);
}

// libstdc++ 需要的系统调用桩
extern "C" int _kill(int pid, int sig)
{
    (void)pid; (void)sig;
    return -1;
}

extern "C" int _getpid(void)
{
    return 1;
}

#endif /* NSE_LEGACY_SNAPSHOT_6D6860F_END */

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
/**
 * @file power_manager_api.cpp
 * @brief C++桥接实现 — 将power_manager的MotorPower/ChassisPowerManager适配到C框架
 *
 * M3508电机模型参数来自Fitting.py拟合,原始电流换算比例 = 16384/20 = 819.2
 * 如果你对M3508重新拟合了数据,请更新下面m3508_fitting中的6个k值
 */

#include "power_manager_api.h"
#include "power_manager.h"
#include <cmath>
#include "FreeRTOS.h"           // pvPortMalloc / vPortFree

// ==================== M3508 电机功率模型拟合参数 ====================
// Fitting.py 实测最小二乘拟合，R²=0.999
// 模型: P = k0 + k1*I + k2*W + k3*I*W + k4*I² + k5*W²  (I=A, W=RPM)
static const motor_power_init_t m3508_fitting = {
    .k0 = 0.396020,         // 静态偏置(电调+电机待机)
    .k1 =  -0.876695,        // 电流线性项
    .k2 =  0.000658,           // 转速线性项(≈0)
    .k3 = 0.002544,       // I*W 机械输出功率
    .k4 = 0.285062,         // I² 铜损（绕组发热）
    .k5 = -0.000000,           // W² 铁损+摩擦(≈0)
    .real_current_conversion = 819.2  // M3508: 16384映射20A
};

// ==================== 全局实例 ====================
static MotorPower *motor_power[4] = {nullptr};
static ChassisPowerManager *chassis_pm = nullptr;
static DJIMotorInstance *chassis_motors[4] = {nullptr};

// 默认功率上限80W（裁判系统未就绪时使用）
static float total_power_limit_w = 80.0f;

// ==================== C接口实现 ====================

void ChassisPower_Init(DJIMotorInstance *motor_lf, DJIMotorInstance *motor_rf,
                       DJIMotorInstance *motor_lb, DJIMotorInstance *motor_rb)
{
    chassis_motors[0] = motor_lf;
    chassis_motors[1] = motor_rf;
    chassis_motors[2] = motor_lb;
    chassis_motors[3] = motor_rb;

    for (int i = 0; i < 4; i++)
        motor_power[i] = new MotorPower(m3508_fitting);

    chassis_pm = new ChassisPowerManager(
        motor_power[0], motor_power[1],
        motor_power[2], motor_power[3]);
}

void ChassisPower_UpdateError(int index, float error)
{
    if (index < 0 || index > 3 || !chassis_pm) return;
    chassis_pm->updateMotorError(index, (double)error);
}

void ChassisPower_Update(void)
{
    if (!chassis_pm) return;

    // ① 用实时电流+转速更新每个电机的功率模型
    for (int i = 0; i < 4; i++)
    {
        DJIMotorInstance *m = chassis_motors[i];
        if (!m) continue;

        // 获取实际电流(原始值)和转速(°/s)
        float raw_current = (float)m->measure.real_current;
        float speed_aps   = m->measure.speed_aps;

        // 转为RPM供功率模型使用（与Fitting.py单位对齐）
        float speed_rpm = speed_aps / 6.0f;

        // 更新功率模型（用反馈数据）
        motor_power[i]->update(raw_current, speed_rpm,
                               E_disabled_predict,       // 存入feedback_power
                               E_enable_negative);       // 允许负功率
    }

    // ② 按误差比例分配功率预算
    chassis_pm->allocatePower((double)total_power_limit_w);

    // ③ 对每个电机执行功率限幅
    for (int i = 0; i < 4; i++)
    {
        DJIMotorInstance *m = chassis_motors[i];
        if (!m) continue;

        float speed_rpm = m->measure.speed_aps / 6.0f;
        double desired_current = (double)m->output_current;
        double power_limit_for_motor = motor_power[i]->power_limit;

        // limiter()会修改desired_current以遵守功率限制
        motor_power[i]->limiter(&desired_current, speed_rpm, power_limit_for_motor);

        // 写回限幅后的电流值
        m->output_current = (float)desired_current;

        // 更新电功率数据，供调试/拟合使用
        m->power_data.current_a          = m->measure.real_current / 819.2f;
        m->power_data.speed_rpm          = speed_rpm;
        m->power_data.electrical_power_w      = (float)motor_power[i]->feedback_power;
        m->power_data.predict_power_w         = (float)motor_power[i]->predict_not_limit_power;
        m->power_data.predict_power_after_w   = (float)motor_power[i]->predict_power;
        m->power_data.power_budget_w          = (float)power_limit_for_motor;
    }
}

void ChassisPower_SetLimit(float power_limit)
{
    /* 有效裁判0W也是真实限制，不能沿用上一个80W；无效输入由应用选择降级值。 */
    if (std::isfinite(power_limit) && power_limit >= 0)
        total_power_limit_w = power_limit;
}

float ChassisPower_GetPredictPower(void)
{
    if (!chassis_pm) return 0.0f;
    return (float)chassis_pm->getTotalPredictNotLimitPower();
}

float ChassisPower_GetLimit(void)
{
    return total_power_limit_w;
}

// ==================== 单电机功率控制 ====================
// 不经过 ChassisPowerManager 分配，直接对单个电机限幅
// 适用于摩擦轮、拨盘等独立电机，每个有自己的功率预算

static MotorPower *single_motor_power[4] = {nullptr};

void SingleMotorPower_Init(int slot)
{
    if (slot < 0 || slot > 3) return;
    if (single_motor_power[slot]) return;  // 已初始化
    single_motor_power[slot] = new MotorPower(m3508_fitting);
}

void SingleMotorPower_Limit(DJIMotorInstance *motor, int slot, float power_budget_w)
{
    if (!motor) return;
    if (slot < 0 || slot > 3) return;
    MotorPower *pm = single_motor_power[slot];
    if (!pm) return;

    float speed_rpm   = motor->measure.speed_aps / 6.0f;
    float raw_current = (float)motor->measure.real_current;

    // ① 用反馈数据更新功率模型
    pm->update(raw_current, speed_rpm,
               E_disabled_predict,   // 存为 feedback_power
               E_enable_negative);   // 允许负功率（刹车回收）

    // ② 对 PID 输出的目标电流做功率限幅
    double desired = (double)motor->output_current;
    pm->limiter(&desired, speed_rpm, (double)power_budget_w);
    motor->output_current = (float)desired;

    // ③ 更新功率数据，供调试查看
    motor->power_data.current_a          = raw_current / 8192.0f;
    motor->power_data.speed_rpm          = speed_rpm;
    motor->power_data.electrical_power_w      = (float)pm->feedback_power;
    motor->power_data.predict_power_w         = (float)pm->predict_not_limit_power;
    motor->power_data.predict_power_after_w   = (float)pm->predict_power;
    motor->power_data.power_budget_w          = power_budget_w;
}

// ==================== 嵌入式C++桩函数 ====================
// arm-none-eabi-g++ 裸机环境需要手动提供

void *operator new(size_t size)
{
    return pvPortMalloc(size);
}

void *operator new[](size_t size)
{
    return pvPortMalloc(size);
}

void operator delete(void *ptr)
{
    vPortFree(ptr);
}

void operator delete[](void *ptr)
{
    vPortFree(ptr);
}

// 纯虚函数桩（如果意外调用则死循环，方便调试定位）
extern "C" void __cxa_pure_virtual()
{
    while (1);
}

// libstdc++ 需要的系统调用桩
extern "C" int _kill(int pid, int sig)
{
    (void)pid; (void)sig;
    return -1;
}

extern "C" int _getpid(void)
{
    return 1;
}
#endif
