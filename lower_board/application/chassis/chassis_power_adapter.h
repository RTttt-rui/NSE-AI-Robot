#ifndef CHASSIS_POWER_ADAPTER_H
#define CHASSIS_POWER_ADAPTER_H

#include "dji_motor.h"
#include "stdint.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CHASSIS_POWER_MOTOR_COUNT 4

typedef enum
{
    CHASSIS_POWER_LF = 0,
    CHASSIS_POWER_RF,
    CHASSIS_POWER_LB,
    CHASSIS_POWER_RB,
} ChassisPowerMotorIndex_e;

typedef struct
{
    float target_speed_aps;          // 电机转子目标角速度,单位 deg/s
    float motor_target_speed_aps;    // 本电机周期速度PID实际Ref，已按安装反向映射
    float actual_speed_aps;          // 电机转子反馈角速度,单位 deg/s
    // 来源7938118旧误差混用了运动学/电机坐标；当前先按安装反向转换目标。
    float speed_error_aps;           // motor_target_speed_aps - actual_speed_aps, deg/s
    float actual_current_raw;        // C620反馈原始电流值
    float actual_current_a;          // 换算后的实际电流,单位 A
    float electrical_power_w;        // 反馈电功率,单位 W
    float predict_power_w;           // 限幅前预测功率,单位 W
    float predict_power_after_w;     // 限幅后预测功率,单位 W
    float power_budget_w;            // 当前电机分配到的功率预算,单位 W
} ChassisPowerMotorDebug_s;

typedef struct
{
    float predict_power_w;           // 四轮限幅前预测总功率,单位 W
    float actual_power_w;            // 四轮反馈总功率,单位 W
    float power_limit_w;             // 当前底盘总功率上限,单位 W
    ChassisPowerMotorDebug_s motor[CHASSIS_POWER_MOTOR_COUNT];
} ChassisPowerAdapterDebug_s;

/**
 * @brief 绑定四个底盘电机并初始化底盘功率控制模块.
 *
 * @attention 四个电机必须已经通过 DJIMotorInit() 完成注册.
 */
void ChassisPowerAdapter_Init(DJIMotorInstance *motor_lf,
                              DJIMotorInstance *motor_rf,
                              DJIMotorInstance *motor_lb,
                              DJIMotorInstance *motor_rb);

/**
 * @brief 设置底盘总功率上限.
 */
void ChassisPowerAdapter_SetLimit(float power_limit_w);

/**
 * @brief 设置四个底盘电机的目标速度.
 *
 * @note 输入单位必须与 C620 反馈速度一致,即电机转子角速度 deg/s.
 */
void ChassisPowerAdapter_SetMotorRef(float ref_lf_aps,
                                     float ref_rf_aps,
                                     float ref_lb_aps,
                                     float ref_rb_aps);

/**
 * @brief 根据当前目标速度和反馈速度更新功率分配误差.
 *
 * @note 来源d8132b8原在ChassisTask调用；当前只由1kHz LimitCurrent在分配前调用.
 */
void ChassisPowerAdapter_UpdateError(void);

/**
 * @brief 执行功率限流,会修改底盘电机 output_current.
 *
 * @attention 必须在 DJIMotorControl() 之后、DJIMotorTransmit() 之前调用.
 */
void ChassisPowerAdapter_LimitCurrent(void);

float ChassisPowerAdapter_GetPredictPower(void);
float ChassisPowerAdapter_GetActualPower(void);
float ChassisPowerAdapter_GetLimit(void);
uint8_t ChassisPowerAdapter_IsReady(void);

/**
 * @brief 获取调试数据快照.
 */
const ChassisPowerAdapterDebug_s *ChassisPowerAdapter_GetDebug(void);
/* 跨任务读取时使用原子复制；GetDebug指针仅供调试/同电机任务内观察。 */
void ChassisPowerAdapter_GetSnapshot(ChassisPowerAdapterDebug_s *snapshot);

#ifdef __cplusplus
}
#endif

#endif // CHASSIS_POWER_ADAPTER_H
