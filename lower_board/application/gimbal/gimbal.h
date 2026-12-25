#ifndef GIMBAL_H
#define GIMBAL_H

#include "LK9025.h"

/* LK MF9025V2 YAW实例保留为全局符号，方便调试器监视反馈、PID和输出限幅。 */
extern LKMotorInstance *yaw_motor;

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

#endif // GIMBAL_H
