/**
 * @file motor_task.h
 * @author neozng
 * @brief  对所有电机,舵机等控制任务的进一步封装,MotorControlTask()将在操作系统中按一定频率调用
 * @version beta
 * @date 2022-11-01
 * 
 * @copyright Copyright (c) 2022
 * 
 */
#ifndef MOTOR_TASK_H
#define MOTOR_TASK_H

#include "dji_motor.h"


/**
 * @brief 电机控制闭环任务,在RTOS中应该设定为1Khz运行
 *        舵机控制任务的频率设定为20Hz或更低
 * 
 * @note 好无语,就一个函数罢了,干脆全部放到头文件里好了.
 * 
 */
void MotorControlTask();

/**
 * @brief 选择一个 DJI 电机，由 1kHz 电机任务发送其串级 PID 波形。
 *
 * J-Scope 四通道依次为：角度目标、角度反馈、速度目标、速度反馈。
 * 传入 NULL 可关闭发送。
 */
void MotorTaskSetJScopeMotor(DJIMotorInstance *motor);

#endif // !MOTOR_TASK_H
