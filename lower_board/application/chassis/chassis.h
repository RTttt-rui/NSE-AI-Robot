#ifndef CHASSIS_H
#define CHASSIS_H

#include "chassis_kinematics.h"

typedef struct
{
    ChassisBodyVelocity_s body;    // 车体命令坐标，mm/s、deg/s；不积分位置
    uint32_t tick_ms;
    uint8_t valid, power_limit_from_referee;
} ChassisVelocityDebug_s;

extern ChassisVelocityDebug_s chassis_velocity_debug;

/* 底盘功率信息结构体，供调试查看 */
typedef struct
{
    float predict_power_w;   // 预测总功率（限幅前）
    float actual_power_w;    // 实际总功率（四轮电功率之和）
    float power_limit_w;     // 功率上限（裁判系统设定）
} ChassisPowerInfo;

/**
 * @brief 底盘应用初始化,请在开启rtos之前调用(目前会被RobotInit()调用)
 *
 */
void ChassisInit();

/**
 * @brief 底盘应用任务,放入实时系统以一定频率运行
 *
 */
void ChassisTask();

#endif // CHASSIS_H
